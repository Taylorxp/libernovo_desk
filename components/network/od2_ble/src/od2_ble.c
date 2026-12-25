/**
 * @file od2_ble.c
 * @brief 创建唯一 NimBLE Host，注册直连 GATT 并启动 Mesh 与统一广播。
 */
#include "od2_ble.h"

#include <stdio.h>
#include <string.h>
#include <strings.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_mac.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "host/ble_att.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "host/ble_hs.h"
#include "host/ble_hs_adv.h"
#include "host/ble_hs_mbuf.h"
#include "host/ble_sm.h"
#include "host/ble_store.h"
#include "host/util/util.h"
#include "nvs.h"
#include "nimble/ble.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "os/os_mbuf.h"
#include "ble_hs_priv.h"
#include "sdkconfig.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

#include "desk_ble_frame.h"
#include "od2_ble_internal.h"
#include "od2_ble_jobs.h"
#include "od2_ble_ota_internal.h"
#include <stdatomic.h>
#include "od2_console.h"
#include "od2_supervisor.h"

void ble_store_config_init(void);
#if CONFIG_APP_ENABLE_BLE_MESH && CONFIG_BLE_MESH_USE_BLE_50
void bt_mesh_gatts_svcs_add(void);
#endif

enum {
    BLE_ADV_INSTANCE = 2U,
    BLE_HOST_SYNC_TIMEOUT_MS = 5000U,
    BLE_FRAME_LIMIT = 509U,
    BLE_IDENTITY_LIMIT = 512U,
    BLE_MTU_RETRY_MS = 500U,
    /* 直连广播请求功率，实际生效值由控制器能力决定，单位 dBm。 */
    BLE_DIRECT_ADV_TX_POWER_DBM = 12,
#if CONFIG_APP_ENABLE_BLE_MESH
    /* 共存时以 60～100 ms 随机间隔增强直连曝光，单位为 0.625 ms。 */
    BLE_DIRECT_ADV_INTERVAL_MIN = 96U,
    BLE_DIRECT_ADV_INTERVAL_MAX = 160U,
#else
    BLE_DIRECT_ADV_INTERVAL_MIN = 0U,
    BLE_DIRECT_ADV_INTERVAL_MAX = 0U,
#endif
};

_Static_assert(BLE_ADV_INSTANCE < CONFIG_BT_NIMBLE_MAX_EXT_ADV_INSTANCES,
               "OD2 direct advertising instance exceeds NimBLE capacity");
_Static_assert(BLE_ADV_INSTANCE != CONFIG_BLE_MESH_ADV_INST_ID &&
                   BLE_ADV_INSTANCE != CONFIG_BLE_MESH_PROXY_ADV_INST_ID,
               "OD2 direct advertising instance conflicts with BLE Mesh");

static const char *TAG = "od2_ble";
static const ble_uuid128_t s_service_uuid =
    BLE_UUID128_INIT(0x7c, 0x11, 0x4a, 0xea, 0x77, 0x00, 0x92, 0xa2,
                     0x0e, 0x48, 0x90, 0xd7, 0xd2, 0x66, 0x9e, 0x92);
static const ble_uuid128_t s_identity_uuid =
    BLE_UUID128_INIT(0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80,
                     0x6b, 0x73, 0x65, 0x64, 0x6f, 0x76, 0x6f, 0x6e);
static const ble_uuid128_t s_request_uuid =
    BLE_UUID128_INIT(0x7c, 0x67, 0x14, 0x3e, 0xfc, 0xaf, 0x0f, 0x9a,
                     0x0c, 0x4c, 0x98, 0x14, 0xd4, 0x3e, 0x75, 0xbe);
static const ble_uuid128_t s_response_uuid =
    BLE_UUID128_INIT(0xbf, 0xdd, 0xa5, 0x84, 0xc0, 0xda, 0x8e, 0xb4,
                     0xae, 0x4c, 0x07, 0x04, 0x99, 0xe6, 0xa6, 0xb0);
static StaticSemaphore_t s_sync_storage;
static SemaphoreHandle_t s_sync_signal;
static uint16_t s_identity_handle;
static uint16_t s_request_handle;
static uint16_t s_response_handle;
static uint16_t s_connection = BLE_HS_CONN_HANDLE_NONE;
static atomic_uint_least32_t session_generation_;
/** GAP 所有者在连接边界推进代次；协议任务用它识别排队期间的旧连接。 */
uint32_t od2_ble_session_generation(void)
{
    return atomic_load(&session_generation_);
}
/** 唯一 Host 生命周期写点：在传播新代次时使所有未领取的旧作业失效。 */
static void advance_session(void)
{
    const uint32_t next = atomic_fetch_add(&session_generation_, 1U) + 1U;
    od2_ble_jobs_session_changed(next);
}
static bool s_notify_exhaustion_logged;
static uint16_t s_mtu;
static bool s_response_subscribed;
static bool s_advertising_configured;
static bool s_mtu_exchange_requested;
/* MTU 延迟重试由现有维护事件推进，不新增任务或队列。 */
static uint32_t s_mtu_retry_due_ms;
static bool s_mtu_retry_pending;
static bool s_started;
static char s_device_name[16];
static uint8_t s_identity_buffer[BLE_IDENTITY_LIMIT];
static uint8_t s_request_buffer[BLE_FRAME_LIMIT];
/* Host 事件串行执行断线和存储删除，临界区仅保护跨任务阶段。 */
static struct ble_npl_event s_unpair_event;
static portMUX_TYPE s_unpair_lock = portMUX_INITIALIZER_UNLOCKED;
static od2_ble_unpair_phase_t s_unpair_phase;
static uint32_t s_unpair_generation;
static bool s_unpair_success_pending;

/* 查询阶段时不持有 Host 锁，避免协议任务与 GAP 回调交叉阻塞。 */
od2_ble_unpair_phase_t od2_ble_unpair_phase(uint32_t *generation)
{
    portENTER_CRITICAL(&s_unpair_lock);
    const od2_ble_unpair_phase_t phase = s_unpair_phase;
    if (generation != NULL) {
        *generation = s_unpair_generation;
    }
    portEXIT_CRITICAL(&s_unpair_lock);
    return phase;
}

/* 只在短临界区修改阶段，底层 BLE 和 NVS 操作在区外执行。 */
static void set_unpair_phase(od2_ble_unpair_phase_t phase)
{
    portENTER_CRITICAL(&s_unpair_lock);
    s_unpair_phase = phase;
    portEXIT_CRITICAL(&s_unpair_lock);
}

/* 用 NimBLE 连接通道实际 MTU 修正本地缓存，避免 GAP 更新事件丢失后永久停在 23。 */
static uint16_t prv_sync_negotiated_mtu(uint16_t connection)
{
    uint16_t host_mtu = BLE_ATT_MTU_DFLT;
    if (connection != BLE_HS_CONN_HANDLE_NONE) {
        host_mtu = ble_att_mtu(connection);
    }
    if (host_mtu < BLE_ATT_MTU_DFLT) {
        host_mtu = BLE_ATT_MTU_DFLT;
    }
    portENTER_CRITICAL(&s_unpair_lock);
    const uint16_t cached_mtu = s_mtu;
    if (host_mtu > s_mtu) {
        s_mtu = host_mtu;
    }
    const uint16_t negotiated_mtu = s_mtu;
    portEXIT_CRITICAL(&s_unpair_lock);
    if (host_mtu > cached_mtu) {
        ESP_LOGI(TAG, "BLE MTU synchronized conn=%u mtu=%u cached=%u", (unsigned)connection,
                 (unsigned)negotiated_mtu, (unsigned)cached_mtu);
    }
    return negotiated_mtu;
}

/* 读取身份特征，协议编码失败时返回 ATT 错误。 */
static int identity_access(uint16_t connection, uint16_t attribute,
                           struct ble_gatt_access_ctxt *context, void *argument)
{
    (void)attribute;
    (void)argument;
    if (connection != s_connection || context->op != BLE_GATT_ACCESS_OP_READ_CHR) {
        return BLE_ATT_ERR_READ_NOT_PERMITTED;
    }
    size_t length = 0U;
    if (od2_ble_protocol_encode_identity(s_identity_buffer, sizeof(s_identity_buffer), &length) != ESP_OK ||
        context->offset > length ||
        os_mbuf_append(context->om, s_identity_buffer + context->offset, length - context->offset) != 0) {
        return BLE_ATT_ERR_UNLIKELY;
    }
    return 0;
}

/* 写入特征只复制完整分片到协议队列，不解析协议。 */
static int request_access(uint16_t connection, uint16_t attribute, struct ble_gatt_access_ctxt *context, void *argument)
{
    (void)attribute;
    (void)argument;
    if (connection != s_connection || !s_response_subscribed ||
        context->op != BLE_GATT_ACCESS_OP_WRITE_CHR) {
        return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
    }
    const uint16_t mtu = prv_sync_negotiated_mtu(connection);
    if (mtu < DESK_BLE_ATT_MTU_MIN_BYTES) {
        return BLE_ATT_ERR_INSUFFICIENT_RES;
    }
    const uint16_t length = OS_MBUF_PKTLEN(context->om);
    if (length == 0U || length > sizeof(s_request_buffer) ||
        os_mbuf_copydata(context->om, 0, length, s_request_buffer) != 0) {
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }
    return od2_ble_protocol_submit_frame(s_request_buffer, length) == ESP_OK ? 0
                                                                            : BLE_ATT_ERR_INSUFFICIENT_RES;
}

static const struct ble_gatt_svc_def s_services[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &s_service_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]){
            {
                .uuid = &s_identity_uuid.u,
                .access_cb = identity_access,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC,
                .val_handle = &s_identity_handle,
            },
            {
                .uuid = &s_request_uuid.u,
                .access_cb = request_access,
                .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_ENC,
                .val_handle = &s_request_handle,
            },
            {
                .uuid = &s_response_uuid.u,
                .access_cb = request_access,
                .flags = BLE_GATT_CHR_F_NOTIFY | BLE_GATT_CHR_F_NOTIFY_INDICATE_ENC,
                .val_handle = &s_response_handle,
            },
            { 0 },
        },
    },
    { 0 },
};

/* 主广播携带完整设备名，扫描响应携带服务 UUID。 */
static int set_advertising_data(bool scan_response)
{
    struct ble_hs_adv_fields fields = { 0 };
    if (scan_response) {
        fields.uuids128 = &s_service_uuid;
        fields.num_uuids128 = 1U;
        fields.uuids128_is_complete = 1U;
    } else {
        fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
        fields.name = (const uint8_t *)s_device_name;
        fields.name_len = (uint8_t)strlen(s_device_name);
        fields.name_is_complete = 1U;
    }
    struct os_mbuf *data = os_msys_get_pkthdr(0, 0);
    if (data == NULL) {
        return BLE_HS_ENOMEM;
    }
    int result = ble_hs_adv_set_fields_mbuf(&fields, data);
    if (result == 0) {
        result = scan_response ? ble_gap_ext_adv_rsp_set_data(BLE_ADV_INSTANCE, data)
                               : ble_gap_ext_adv_set_data(BLE_ADV_INSTANCE, data);
    }
    if (result != 0) {
        os_mbuf_free_chain(data);
    }
    return result;
}

static int gap_event(struct ble_gap_event *event, void *argument);

/* 输出连接地址、断开原因和安全状态，便于定位重启后的自动回连差异。 */
static void prv_log_connection_state(const char *stage, const struct ble_gap_conn_desc *connection, int detail)
{
    ESP_LOGI(TAG, "%s conn=%u peer_id=%02x%02x%02x%02x%02x%02x type=%u peer_ota=%02x%02x%02x%02x%02x%02x "
                  "interval=%u latency=%u timeout=%u encrypted=%u authenticated=%u bonded=%u detail=%d",
             stage, (unsigned)connection->conn_handle, connection->peer_id_addr.val[5],
             connection->peer_id_addr.val[4], connection->peer_id_addr.val[3],
             connection->peer_id_addr.val[2], connection->peer_id_addr.val[1],
             connection->peer_id_addr.val[0], (unsigned)connection->peer_id_addr.type,
             connection->peer_ota_addr.val[5], connection->peer_ota_addr.val[4],
             connection->peer_ota_addr.val[3], connection->peer_ota_addr.val[2],
             connection->peer_ota_addr.val[1], connection->peer_ota_addr.val[0],
             (unsigned)connection->conn_itvl, (unsigned)connection->conn_latency,
             (unsigned)connection->supervision_timeout,
             (unsigned)connection->sec_state.encrypted, (unsigned)connection->sec_state.authenticated,
             (unsigned)connection->sec_state.bonded, detail);
}

/* 建链后发起配对或加密恢复，复用适配器已保存的 bond。 */
static void prv_start_security(uint16_t connection)
{
    struct ble_gap_conn_desc description = { 0 };
    int status = ble_gap_conn_find(connection, &description);
    if (status == 0 && !description.sec_state.encrypted) {
        status = ble_gap_security_initiate(connection);
    }
    ESP_LOGI(TAG, "BLE security request conn=%u status=%d encrypted=%u", (unsigned)connection, status,
             (unsigned)description.sec_state.encrypted);
}

/* MTU 结果同步 Host 实际值；EALREADY 表示请求已发送，不能再次发起。 */
static int prv_on_mtu_exchange(uint16_t connection, const struct ble_gatt_error *error, uint16_t mtu, void *argument)
{
    (void)argument;
    if (connection != s_connection) {
        return 0;
    }
    const int status = error != NULL ? error->status : 0;
    s_mtu_exchange_requested = status == BLE_HS_EALREADY;
    if (status == 0 && mtu >= DESK_BLE_ATT_MTU_MIN_BYTES) {
        portENTER_CRITICAL(&s_unpair_lock);
        s_mtu = mtu;
        s_mtu_retry_pending = false;
        portEXIT_CRITICAL(&s_unpair_lock);
    } else if (status != BLE_HS_EALREADY) {
        /* 交换失败只记录结果，交回订阅或后续维护路径重新尝试。 */
        ESP_LOGW(TAG, "BLE MTU exchange failed without retry request conn=%u status=%d mtu=%u",
                 (unsigned)connection, status, (unsigned)mtu);
    }
    ESP_LOGI(TAG, "BLE MTU exchange result conn=%u status=%d mtu=%u", (unsigned)connection, status,
             (unsigned)mtu);
    return 0;
}

/* 安全握手完成后再请求协议最小 MTU；已发送的请求不能重复发起。 */
static void prv_request_mtu_exchange(uint16_t connection)
{
    if (connection != s_connection || s_mtu_exchange_requested ||
        prv_sync_negotiated_mtu(connection) >= DESK_BLE_ATT_MTU_MIN_BYTES) {
        return;
    }
    struct ble_gap_conn_desc description = { 0 };
    const int find_status = ble_gap_conn_find(connection, &description);
    if (find_status != 0 || !description.sec_state.encrypted) {
        ESP_LOGI(TAG, "BLE MTU exchange waiting encryption conn=%u status=%d encrypted=%u",
                 (unsigned)connection, find_status, (unsigned)description.sec_state.encrypted);
        return;
    }
    const int status = ble_gattc_exchange_mtu(connection, prv_on_mtu_exchange, NULL);
    s_mtu_exchange_requested = status == 0 || status == BLE_HS_EALREADY;
    portENTER_CRITICAL(&s_unpair_lock);
    s_mtu_retry_pending = status != 0 && status != BLE_HS_EALREADY;
    if (s_mtu_retry_pending) {
        s_mtu_retry_due_ms = (uint32_t)(esp_timer_get_time() / 1000) + BLE_MTU_RETRY_MS;
    }
    portEXIT_CRITICAL(&s_unpair_lock);
    ESP_LOGI(TAG, "BLE MTU exchange requested conn=%u status=%d mtu=%u", (unsigned)connection,
             status, (unsigned)prv_sync_negotiated_mtu(connection));
}

/* 提高大状态帧的链路吞吐，避免按连接间隔逐小包积压。 */
static void prv_optimize_link(uint16_t connection)
{
    if (connection != s_connection) {
        return;
    }
    const int data_len_status = ble_gap_set_data_len(connection, 251U, 0x0848U);
    const uint8_t phys = BLE_GAP_LE_PHY_2M_MASK | BLE_GAP_LE_PHY_1M_MASK;
    const int phy_status = ble_gap_set_prefered_le_phy(connection, phys, phys, 0U);
    const struct ble_gap_upd_params params = {
        .itvl_min = 12U,
        .itvl_max = 24U,
        .latency = 0U,
        .supervision_timeout = 400U,
        .min_ce_len = 6U,
        .max_ce_len = 12U,
    };
    const int interval_status = ble_gap_update_params(connection, &params);
    ESP_LOGI(TAG, "BLE link optimization conn=%u data_len_status=%d phy_status=%d interval_status=%d",
             (unsigned)connection, data_len_status, phy_status, interval_status);
}

/* 加密失败时清理失配 bond 并断开，让适配器用下一次连接重新配对。 */
static void prv_recover_security_failure(uint16_t connection)
{
    struct ble_gap_conn_desc description = { 0 };
    int delete_status = ble_gap_conn_find(connection, &description);
    if (delete_status == 0) {
        delete_status = ble_store_util_delete_peer(&description.peer_id_addr);
    }
    const int terminate_status = ble_gap_terminate(connection, BLE_ERR_AUTH_FAIL);
    ESP_LOGW(TAG, "BLE security recovery conn=%u delete_status=%d terminate_status=%d", (unsigned)connection,
             delete_status, terminate_status);
}

/* 配置单一可连接广播；Mesh 协议栈广播在同一 Host 内独立运行。 */
static int start_advertising(void)
{
    // 清配对或已有活动连接时禁止开启直连广播，Mesh 广播实例不受影响。
    if (od2_ble_unpair_phase(NULL) != OD2_BLE_UNPAIR_IDLE || s_connection != BLE_HS_CONN_HANDLE_NONE) {
        return 0;
    }
    if (ble_gap_ext_adv_active(BLE_ADV_INSTANCE)) {
        return 0;
    }
    int result = 0;
    if (!s_advertising_configured) {
        int8_t selected_tx_power = 0;
        const struct ble_gap_ext_adv_params params = {
            .legacy_pdu = 1,
            .connectable = 1,
            .scannable = 1,
            .own_addr_type = BLE_OWN_ADDR_PUBLIC,
            .primary_phy = BLE_HCI_LE_PHY_1M,
            .secondary_phy = BLE_HCI_LE_PHY_1M,
            /* 只提升直连广播发射功率，Mesh 仍使用控制器默认功率。 */
            .tx_power = (int8_t)BLE_DIRECT_ADV_TX_POWER_DBM,
            .itvl_min = BLE_DIRECT_ADV_INTERVAL_MIN,
            .itvl_max = BLE_DIRECT_ADV_INTERVAL_MAX,
        };
        result = ble_gap_ext_adv_configure(BLE_ADV_INSTANCE, &params, &selected_tx_power, gap_event, NULL);
        if (result == 0) {
            ESP_LOGI(TAG, "BLE direct advertising power requested=%d selected=%d",
                     BLE_DIRECT_ADV_TX_POWER_DBM, (int)selected_tx_power);
            result = set_advertising_data(false);
        }
        if (result == 0) {
            result = set_advertising_data(true);
        }
        s_advertising_configured = result == 0;
    }
    if (result == 0) {
        result = ble_gap_ext_adv_start(BLE_ADV_INSTANCE, 0, 0);
    }
    if (result != 0 && s_advertising_configured) {
        (void)ble_gap_ext_adv_remove(BLE_ADV_INSTANCE);
        s_advertising_configured = false;
    }
    if (result != 0) {
        ESP_LOGW(TAG, "BLE advertising start failed result=%d", result);
    }
    return result;
}

/* 逐条删除电脑记录，仅保留本机 IRK 和业务 NVS；Mesh 数据由退网流程独立清理。 */
static int clear_computer_bonds(void)
{
    union ble_store_key key = { 0 };
    union ble_store_value value = { 0 };
    key.sec.peer_addr = *BLE_ADDR_ANY;
    int status = ble_store_read(BLE_STORE_OBJ_TYPE_OUR_SEC, &key, &value);
    while (status == 0) {
        status = ble_store_util_delete_peer(&value.sec.peer_addr);
        if (status != 0) {
            return status;
        }
        status = ble_store_read(BLE_STORE_OBJ_TYPE_OUR_SEC, &key, &value);
    }
    if (status != BLE_HS_ENOENT) {
        return status;
    }
    // 清除无对应本地安全记录的残留订阅、远端安全和地址缓存。
    const int types[] = { BLE_STORE_OBJ_TYPE_PEER_SEC, BLE_STORE_OBJ_TYPE_CCCD,
                          BLE_STORE_OBJ_TYPE_CSFC, BLE_STORE_OBJ_TYPE_PEER_ADDR };
    for (size_t index = 0U; index < sizeof(types) / sizeof(types[0]); ++index) {
        status = ble_store_util_delete_all(types[index], &key);
        if (status != 0) {
            return status;
        }
    }
    return 0;
}

/* 只在 NimBLE Host 事件线程执行；断线回调完成后再删除，防止旧连接重新存入密钥。 */
static void unpair_host_event(struct ble_npl_event *event)
{
    (void)event;
    portENTER_CRITICAL(&s_unpair_lock);
    const bool started = s_started;
    portEXIT_CRITICAL(&s_unpair_lock);
    if (!started) {
        return;
    }
    ESP_LOGD(TAG, "Resources heap=%u min_heap=%u stack_hwm=%u buffers_free=%d buffers_total=%d",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT),
             (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_8BIT),
             (unsigned)uxTaskGetStackHighWaterMark(NULL), os_msys_num_free(), os_msys_count());
    const od2_ble_unpair_phase_t phase = od2_ble_unpair_phase(NULL);
    /* 只有空闲和准备阶段补发 MTU，排空及删除阶段不得再新增传输。 */
    if (phase == OD2_BLE_UNPAIR_IDLE || phase == OD2_BLE_UNPAIR_PREPARING) {
        if (s_connection != BLE_HS_CONN_HANDLE_NONE && s_mtu < DESK_BLE_ATT_MTU_MIN_BYTES) {
            prv_request_mtu_exchange(s_connection);
        }
    }
    if (phase == OD2_BLE_UNPAIR_IDLE) {
        /* 发送失败或排空超时取消后恢复已停止的广播，确保用户能重新触发。 */
        (void)start_advertising();
        return;
    }
    if (!ble_hs_synced()) {
        ESP_LOGW(TAG, "BLE unpair waiting for host sync phase=%u", (unsigned)phase);
        return;
    }
    if (phase == OD2_BLE_UNPAIR_PREPARING) {
        const int status = ble_gap_ext_adv_active(BLE_ADV_INSTANCE) ?
            ble_gap_ext_adv_stop(BLE_ADV_INSTANCE) : 0;
        ESP_LOGI(TAG, "BLE unpair prepared advertising_status=%d", status);
        if (status == 0) {
            set_unpair_phase(OD2_BLE_UNPAIR_READY);
            // 无在线连接时没有 GATT 发送通道，直接转入本地电脑配对记录清理。
            if (s_connection == BLE_HS_CONN_HANDLE_NONE) {
                set_unpair_phase(OD2_BLE_UNPAIR_CLEARING);
                ble_npl_eventq_put(nimble_port_get_dflt_eventq(), &s_unpair_event);
                ESP_LOGW(TAG, "BLE unpair no connection; clearing local bonds");
            }
        }
        return;
    }
    if (phase != OD2_BLE_UNPAIR_CLEARING) {
        return;
    }
    if (s_connection != BLE_HS_CONN_HANDLE_NONE) {
        const int status = ble_gap_terminate(s_connection, BLE_ERR_REM_USER_CONN_TERM);
        ESP_LOGI(TAG, "BLE unpair disconnect status=%d", status);
        return;
    }
    const int status = clear_computer_bonds();
    ESP_LOGI(TAG, "BLE unpair local clear status=%d", status);
    if (status == 0) {
        set_unpair_phase(OD2_BLE_UNPAIR_SETTLING);
        /* 数码管只以本机密钥删除成功作为成功提示。 */
        portENTER_CRITICAL(&s_unpair_lock);
        s_unpair_success_pending = true;
        portEXIT_CRITICAL(&s_unpair_lock);
        ESP_LOGI(TAG, "BLE direct advertising delayed after local clear");
    }
}

/* 手控器仅排队请求，已有请求合并；Host 未启动时明确拒绝。 */
esp_err_t od2_ble_request_unpair(void)
{
    portENTER_CRITICAL(&s_unpair_lock);
    const bool started = s_started;
    if (started && s_unpair_phase == OD2_BLE_UNPAIR_IDLE) {
        ++s_unpair_generation;
        s_unpair_phase = OD2_BLE_UNPAIR_PREPARING;
    }
    portEXIT_CRITICAL(&s_unpair_lock);
    if (!started) {
        return ESP_ERR_INVALID_STATE;
    }
    /* 仅协议任务向 Host 入队，避免两个线程同时操作同一 NPL 事件的 queued 标志。 */
    ESP_LOGI(TAG, "BLE unpair request queued phase=%u", (unsigned)od2_ble_unpair_phase(NULL));
    return ESP_OK;
}

/* 单次通知入队成功后等待协议栈发送队列排空；发送失败由协议任务取消。 */
/* 协议任务仅投递 Host 事件，准备广播、断线和删除均由 Host 串行执行。 */
void od2_ble_unpair_kick(uint32_t generation)
{
    bool pending = false;
    portENTER_CRITICAL(&s_unpair_lock);
    pending = s_started && generation == s_unpair_generation && s_unpair_phase != OD2_BLE_UNPAIR_IDLE;
    portEXIT_CRITICAL(&s_unpair_lock);
    if (pending) ble_npl_eventq_put(nimble_port_get_dflt_eventq(), &s_unpair_event);
}
void od2_ble_unpair_notification_sent(uint32_t generation)
{
    portENTER_CRITICAL(&s_unpair_lock);
    if (generation == s_unpair_generation && s_unpair_phase == OD2_BLE_UNPAIR_READY) {
        s_unpair_phase = OD2_BLE_UNPAIR_DRAINING;
    }
    portEXIT_CRITICAL(&s_unpair_lock);
    ESP_LOGI(TAG, "BLE unpair waiting tx drain generation=%lu", (unsigned long)generation);
}

/* 在 Host 锁内核对 ATT、主机及控制器队列，确保断线前没有在途数据。 */
bool od2_ble_unpair_tx_idle(void)
{
    bool is_idle = false;
    const uint16_t connection = s_connection;
    ble_hs_lock();
    struct ble_hs_conn* host_connection = ble_hs_conn_find(connection);
    if (host_connection != NULL) {
        is_idle = host_connection->bhc_outstanding_pkts == 0U &&
                  STAILQ_EMPTY(&host_connection->bhc_tx_q) &&
                  STAILQ_EMPTY(&host_connection->att_tx_q) && !host_connection->client_att_busy &&
                  (host_connection->bhc_flags & BLE_HS_CONN_F_TX_FRAG) == 0U;
    }
    ble_hs_unlock();
    return is_idle;
}

/* 发送前 MTU 不足时保留本轮维护状态，达到可发送阈值后由协议任务继续。 */
void od2_ble_unpair_defer(uint32_t generation)
{
    bool pending = false;
    portENTER_CRITICAL(&s_unpair_lock);
    if (generation == s_unpair_generation && s_unpair_phase != OD2_BLE_UNPAIR_IDLE) {
        pending = true;
    }
    portEXIT_CRITICAL(&s_unpair_lock);
    ESP_LOGW(TAG, "BLE unpair deferred for MTU generation=%lu pending=%u", (unsigned long)generation,
             (unsigned)pending);
}

/* 只有当前连接的全部发送队列清空后才允许断线删除本机密钥。 */
void od2_ble_unpair_tx_drained(uint32_t generation)
{
    bool pending = false;
    portENTER_CRITICAL(&s_unpair_lock);
    if (generation == s_unpair_generation && s_unpair_phase == OD2_BLE_UNPAIR_DRAINING) {
        s_unpair_phase = OD2_BLE_UNPAIR_CLEARING;
        pending = s_started;
    }
    portEXIT_CRITICAL(&s_unpair_lock);
    ESP_LOGI(TAG, "BLE unpair tx queue empty generation=%lu pending=%u", (unsigned long)generation,
             (unsigned)pending);
    if (pending) {
        ble_npl_eventq_put(nimble_port_get_dflt_eventq(), &s_unpair_event);
    }
}

/* 静默窗口结束后由 Host 事件恢复直连广播，协议任务不直接操作 NimBLE。 */
void od2_ble_unpair_advertising_resume(uint32_t generation)
{
    bool resume = false;
    portENTER_CRITICAL(&s_unpair_lock);
    if (generation == s_unpair_generation && s_unpair_phase == OD2_BLE_UNPAIR_SETTLING) {
        s_unpair_phase = OD2_BLE_UNPAIR_IDLE;
        resume = s_started;
    }
    portEXIT_CRITICAL(&s_unpair_lock);
    ESP_LOGI(TAG, "BLE advertising settle complete generation=%lu resume=%u",
             (unsigned long)generation, (unsigned)resume);
    if (resume) {
        ble_npl_eventq_put(nimble_port_get_dflt_eventq(), &s_unpair_event);
    }
}

/* 通知失败或队列排空超时恢复广播；本地密钥保持，等待下一次用户触发。 */
void od2_ble_unpair_cancel(uint32_t generation)
{
    bool restore = false;
    portENTER_CRITICAL(&s_unpair_lock);
    if (generation == s_unpair_generation && s_unpair_phase != OD2_BLE_UNPAIR_IDLE) {
        s_unpair_phase = OD2_BLE_UNPAIR_IDLE;
        restore = s_started;
    }
    portEXIT_CRITICAL(&s_unpair_lock);
    ESP_LOGW(TAG, "BLE unpair cancelled generation=%lu restore=%u", (unsigned long)generation, (unsigned)restore);
    if (restore) {
        /* 恢复广播必须回到 Host 事件线程执行。 */
        ble_npl_eventq_put(nimble_port_get_dflt_eventq(), &s_unpair_event);
    }
}
/* 手控器消费一次直连电脑密钥删除成功状态，再与 Mesh 退网结果组合提示。 */
uint32_t od2_ble_take_unpair_success(void)
{
    bool pending = false;
    portENTER_CRITICAL(&s_unpair_lock);
    pending = s_unpair_success_pending;
    s_unpair_success_pending = false;
    portEXIT_CRITICAL(&s_unpair_lock);
    return pending ? 1U : 0U;
}
/* 仅协议任务调用，复用 Host 事件以获得该任务自身的栈高水位。 */
/* 资源统计复用同一 Host 事件，不启动额外重试任务。 */
void od2_ble_log_host_resources(void)
{
    portENTER_CRITICAL(&s_unpair_lock);
    const bool started = s_started;
    portEXIT_CRITICAL(&s_unpair_lock);
    if (started) {
        ble_npl_eventq_put(nimble_port_get_dflt_eventq(), &s_unpair_event);
    }
}

/* 协议任务按截止时间投递既有 Host 事件，执行 MTU 交换重试。 */
void od2_ble_mtu_poll(uint32_t now_ms)
{
    bool post = false;
    portENTER_CRITICAL(&s_unpair_lock);
    if (s_started && s_mtu_retry_pending && (int32_t)(now_ms - s_mtu_retry_due_ms) >= 0) {
        s_mtu_retry_pending = false;
        post = true;
    }
    portEXIT_CRITICAL(&s_unpair_lock);
    if (post) {
        ble_npl_eventq_put(nimble_port_get_dflt_eventq(), &s_unpair_event);
    }
}

/** @brief 清除与当前连接冲突的旧 bond，并决定是否继续新的配对流程。 */
static int handle_repeat_pairing(const struct ble_gap_repeat_pairing *pairing)
{
    struct ble_gap_conn_desc connection;
    const char *reason = "accepted";
    int action = BLE_GAP_REPEAT_PAIRING_RETRY;
    int status = 0;
    if (pairing == NULL || !pairing->new_bonding) {
        action = BLE_GAP_REPEAT_PAIRING_IGNORE;
        reason = "new_bonding_disabled";
    } else if (pairing->new_key_size < pairing->cur_key_size || (pairing->cur_sc && !pairing->new_sc) ||
               (pairing->cur_authenticated && !pairing->new_authenticated)) {
        action = BLE_GAP_REPEAT_PAIRING_IGNORE;
        reason = "security_downgrade";
    } else {
        status = ble_gap_conn_find(pairing->conn_handle, &connection);
        if (status == 0) {
            status = ble_store_util_delete_peer(&connection.peer_id_addr);
        }
        if (status != 0) {
            action = BLE_GAP_REPEAT_PAIRING_IGNORE;
            reason = "bond_delete_failed";
        }
    }
    ESP_LOGI(TAG, "BLE repeat pairing conn=%u action=%d status=%d reason=%s",
             (unsigned)(pairing != NULL ? pairing->conn_handle : 0U), action, status, reason);
    return action;
}

/* 管理连接代次、MTU 和断开后的统一广播恢复。 */
static int gap_event(struct ble_gap_event *event, void *argument)
{
    (void)argument;
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            const uint16_t incoming_connection = event->connect.conn_handle;
            const int advertising_stop_status = ble_gap_ext_adv_active(BLE_ADV_INSTANCE) ?
                ble_gap_ext_adv_stop(BLE_ADV_INSTANCE) : 0;
            /* 连接成功后立即关闭可连接广播，避免其它中心设备抢占连接。 */
            if (s_connection != BLE_HS_CONN_HANDLE_NONE) {
                const int terminate_status = ble_gap_terminate(incoming_connection, BLE_ERR_REM_USER_CONN_TERM);
                ESP_LOGW(TAG, "BLE concurrent connection rejected conn=%u active=%u adv_stop=%d terminate=%d",
                         (unsigned)incoming_connection, (unsigned)s_connection, advertising_stop_status,
                         terminate_status);
                break;
            }
            ESP_LOGI(TAG, "BLE direct advertising stopped conn=%u status=%d", (unsigned)incoming_connection,
                     advertising_stop_status);
            advance_session();
            s_connection = incoming_connection;
            s_notify_exhaustion_logged = false;
            // 停广播前已经在途的新连接不进入配对，等待本轮解绑完成。
            if (od2_ble_unpair_phase(NULL) != OD2_BLE_UNPAIR_IDLE) {
                const int status = ble_gap_terminate(s_connection, BLE_ERR_REM_USER_CONN_TERM);
                ESP_LOGI(TAG, "BLE unpair rejected incoming connection status=%d", status);
                break;
            }
            s_mtu = BLE_ATT_MTU_DFLT;
            s_response_subscribed = false;
            s_mtu_exchange_requested = false;
            portENTER_CRITICAL(&s_unpair_lock);
            s_mtu_retry_pending = false;
            portEXIT_CRITICAL(&s_unpair_lock);
            struct ble_gap_conn_desc description = { 0 };
            if (ble_gap_conn_find(s_connection, &description) == 0) {
                prv_log_connection_state("BLE connected", &description, 0);
            }
#if CONFIG_APP_ENABLE_BLE_MESH
            od2_ble_mesh_set_direct_connection(true);
#endif
            prv_start_security(s_connection);
            prv_request_mtu_exchange(s_connection);
        } else if (ble_hs_synced()) {
            ESP_LOGW(TAG, "BLE connect failed status=%d", event->connect.status);
            (void)start_advertising();
        }
        break;
    case BLE_GAP_EVENT_DISCONNECT: {
        const bool is_active_connection = event->disconnect.conn.conn_handle == s_connection;
        prv_log_connection_state("BLE disconnected", &event->disconnect.conn, event->disconnect.reason);
        if (is_active_connection) {
            advance_session();
            s_connection = BLE_HS_CONN_HANDLE_NONE;
            s_mtu = BLE_ATT_MTU_DFLT;
            s_response_subscribed = false;
            s_mtu_exchange_requested = false;
            portENTER_CRITICAL(&s_unpair_lock);
            s_mtu_retry_pending = false;
            portEXIT_CRITICAL(&s_unpair_lock);
#if CONFIG_APP_ENABLE_BLE_MESH
            od2_ble_mesh_set_direct_connection(false);
#endif
        }
        const od2_ble_unpair_phase_t unpair_phase = od2_ble_unpair_phase(NULL);
        // 排空前主动断线或对端提前断链都会取消本轮，避免在途数据尚未完成时删除密钥。
        if (is_active_connection &&
            (unpair_phase == OD2_BLE_UNPAIR_PREPARING || unpair_phase == OD2_BLE_UNPAIR_READY ||
             unpair_phase == OD2_BLE_UNPAIR_DRAINING)) {
            ESP_LOGW(TAG, "BLE unpair connection lost before drain phase=%u reason=%d", (unsigned)unpair_phase,
                     event->disconnect.reason);
            od2_ble_unpair_cancel(od2_ble_unpair_phase(NULL));
        }
        if (is_active_connection && ble_hs_synced() && unpair_phase != OD2_BLE_UNPAIR_CLEARING) {
            (void)start_advertising();
        }
        // 删除必须晚于断线后的协议栈存储收尾，由协议任务重试时投递 Host 事件。
        if (unpair_phase == OD2_BLE_UNPAIR_CLEARING) {
            /* 断线回调结束后立即调度删除，避免等待下一轮维护事件。 */
            ble_npl_eventq_put(nimble_port_get_dflt_eventq(), &s_unpair_event);
            ESP_LOGI(TAG, "BLE unpair cleanup scheduled after disconnect reason=%d", event->disconnect.reason);
        }
        break;
    }
    case BLE_GAP_EVENT_REPEAT_PAIRING:
        return handle_repeat_pairing(&event->repeat_pairing);
    case BLE_GAP_EVENT_MTU:
        if (event->mtu.conn_handle == s_connection) {
            portENTER_CRITICAL(&s_unpair_lock);
            if (event->mtu.value > s_mtu) {
                s_mtu = event->mtu.value;
            }
            s_mtu_exchange_requested = false;
            s_mtu_retry_pending = false;
            const uint16_t mtu = s_mtu;
            portEXIT_CRITICAL(&s_unpair_lock);
            ESP_LOGI(TAG, "BLE MTU updated conn=%u mtu=%u", (unsigned)s_connection, (unsigned)mtu);
        }
        break;
    case BLE_GAP_EVENT_ENC_CHANGE:
        if (event->enc_change.conn_handle == s_connection) {
            if (event->enc_change.status == 0) {
                ESP_LOGI(TAG, "BLE encryption established conn=%u", (unsigned)s_connection);
                /* 加密完成后再发 MTU 请求，避免安全流程占用导致 EALREADY。 */
                prv_optimize_link(event->enc_change.conn_handle);
                prv_request_mtu_exchange(event->enc_change.conn_handle);
            } else {
                prv_recover_security_failure(event->enc_change.conn_handle);
            }
        }
        break;
    case BLE_GAP_EVENT_DATA_LEN_CHG:
        if (event->data_len_chg.conn_handle == s_connection) {
            ESP_LOGI(TAG, "BLE data length updated tx=%u/%u rx=%u/%u",
                     (unsigned)event->data_len_chg.max_tx_octets,
                     (unsigned)event->data_len_chg.max_tx_time,
                     (unsigned)event->data_len_chg.max_rx_octets,
                     (unsigned)event->data_len_chg.max_rx_time);
        }
        break;
    case BLE_GAP_EVENT_PHY_UPDATE_COMPLETE:
        if (event->phy_updated.conn_handle == s_connection) {
            ESP_LOGI(TAG, "BLE PHY updated status=%d tx=%u rx=%u", event->phy_updated.status,
                     (unsigned)event->phy_updated.tx_phy, (unsigned)event->phy_updated.rx_phy);
        }
        break;
    case BLE_GAP_EVENT_CONN_UPDATE:
        if (event->conn_update.conn_handle == s_connection) {
            struct ble_gap_conn_desc description = { 0 };
            const int find_status = ble_gap_conn_find(s_connection, &description);
            ESP_LOGI(TAG, "BLE connection update status=%d find_status=%d interval=%u latency=%u timeout=%u",
                     event->conn_update.status, find_status, (unsigned)description.conn_itvl,
                     (unsigned)description.conn_latency, (unsigned)description.supervision_timeout);
        }
        break;
    case BLE_GAP_EVENT_SUBSCRIBE:
        if (event->subscribe.conn_handle == s_connection &&
            event->subscribe.attr_handle == s_response_handle) {
            s_response_subscribed = event->subscribe.cur_notify;
            const uint16_t mtu = prv_sync_negotiated_mtu(s_connection);
            ESP_LOGI(TAG, "BLE response subscription conn=%u enabled=%u mtu=%u",
                     (unsigned)s_connection, (unsigned)s_response_subscribed, (unsigned)mtu);
            if (s_response_subscribed) {
                od2_ble_protocol_request_state();
                prv_request_mtu_exchange(s_connection);
            }
        }
        break;
    default:
        break;
    }
    return 0;
}

/* Host 同步后释放启动时序信号。 */
static void host_sync(void)
{
    if (s_sync_signal != NULL) {
        xSemaphoreGive(s_sync_signal);
    }
}

/* Host 复位时关闭旧连接并记录原因。 */
static void host_reset(int reason)
{
    advance_session();
    s_connection = BLE_HS_CONN_HANDLE_NONE;
    s_mtu = BLE_ATT_MTU_DFLT;
    s_response_subscribed = false;
    s_mtu_exchange_requested = false;
    portENTER_CRITICAL(&s_unpair_lock);
    s_mtu_retry_pending = false;
    portEXIT_CRITICAL(&s_unpair_lock);
    ESP_LOGW(TAG, "NimBLE Host reset reason=%d", reason);
}

static void host_task(void *argument)
{
    (void)argument;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

esp_err_t od2_ble_notify(const uint8_t *bytes, size_t length)
{
    const uint16_t mtu = prv_sync_negotiated_mtu(s_connection);
    if (bytes == NULL || length == 0U || s_connection == BLE_HS_CONN_HANDLE_NONE ||
        !s_response_subscribed || mtu < DESK_BLE_ATT_MTU_MIN_BYTES || length > (size_t)(mtu - 3U)) {
        return ESP_ERR_INVALID_STATE;
    }
    struct os_mbuf *packet = ble_hs_mbuf_from_flat(bytes, (uint16_t)length);
    int status = packet != NULL ? ble_gatts_notify_custom(s_connection, s_response_handle, packet) : BLE_HS_ENOMEM;
    // 缓冲不足由上层在本条消息的有限预算内重试，避免把半条分片消息提交给对端。
    if (status == BLE_HS_ENOMEM) {
        if (!s_notify_exhaustion_logged) {
            s_notify_exhaustion_logged = true;
            ESP_LOGW(TAG, "BLE notify buffers exhausted length=%u mtu=%u buffers_free=%d buffers_total=%d",
                     (unsigned)length, (unsigned)mtu, os_msys_num_free(), os_msys_count());
        }
        return ESP_ERR_NO_MEM;
    }
    s_notify_exhaustion_logged = false;
    if (status != 0) {
        ESP_LOGW(TAG, "BLE notify failed status=%d length=%u mtu=%u buffers_free=%d buffers_total=%d", status,
                 (unsigned)length, (unsigned)mtu, os_msys_num_free(), os_msys_count());
        return ESP_FAIL;
    }
    return ESP_OK;
}

uint16_t od2_ble_negotiated_mtu(void)
{
    return prv_sync_negotiated_mtu(s_connection);
}

bool od2_ble_can_notify(void)
{
    // 清配对维护阶段禁止周期状态和业务通知继续进入发送队列。
    if (od2_ble_unpair_phase(NULL) != OD2_BLE_UNPAIR_IDLE) {
        return false;
    }
    const uint16_t mtu = prv_sync_negotiated_mtu(s_connection);
    return s_connection != BLE_HS_CONN_HANDLE_NONE && s_response_subscribed &&
           mtu >= DESK_BLE_ATT_MTU_MIN_BYTES;
}

bool od2_ble_can_queue_state(void)
{
    return od2_ble_can_notify() &&
           os_msys_num_free() > (int)(CONFIG_BT_NIMBLE_MSYS_2_BLOCK_COUNT + 16U);
}

const char *od2_ble_device_name(void)
{
    return s_device_name;
}

#if CONFIG_APP_ENABLE_BLE_MESH
/* 加载工厂 Mesh 地址并设为随机身份，再启动 Mesh；直连公共地址不受影响。 */
static esp_err_t prv_start_mesh(void)
{
    uint8_t address[OD2_BLE_MESH_ADDRESS_LENGTH] = { 0 };
    const esp_err_t load_error = od2_ble_mesh_address_load(address);
    if (load_error != ESP_OK) {
        ESP_LOGW(TAG, "BLE Mesh disabled: factory address unavailable error=%s", esp_err_to_name(load_error));
        return load_error;
    }

    const int address_status = ble_hs_id_set_rnd(address);
    if (address_status != 0) {
        ESP_LOGW(TAG, "BLE Mesh disabled: static random address set failed status=%d", address_status);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "BLE Mesh static random address=%02X:%02X:%02X:%02X:%02X:%02X", (unsigned)address[5],
             (unsigned)address[4], (unsigned)address[3], (unsigned)address[2], (unsigned)address[1],
             (unsigned)address[0]);
    return od2_ble_mesh_start();
}
#endif

esp_err_t od2_ble_start(void)
{
    if (s_started) {
        return ESP_OK;
    }
    bool is_mesh_ready = false;
    // 重启不继承上次维护阶段，NPL 事件必须在 nimble_port_init 后才可初始化。
    set_unpair_phase(OD2_BLE_UNPAIR_IDLE);
    /* 重启后不继承旧成功提示，必须由新会话重新完成删除。 */
    s_unpair_success_pending = false;
    uint8_t mac[6];
    if (esp_read_mac(mac, ESP_MAC_BT) != ESP_OK) {
        return ESP_FAIL;
    }
    const int name_length = snprintf(s_device_name, sizeof(s_device_name),
                                     "OD_%02X%02X%02X%02X%02X%02X", (unsigned)mac[0],
                                     (unsigned)mac[1], (unsigned)mac[2], (unsigned)mac[3],
                                     (unsigned)mac[4], (unsigned)mac[5]);
    if (name_length < 0 || (size_t)name_length >= sizeof(s_device_name)) {
        ESP_LOGE(TAG, "Device name formatting failed length=%d capacity=%u", name_length,
                 (unsigned)sizeof(s_device_name));
        return ESP_FAIL;
    }
    s_sync_signal = xSemaphoreCreateBinaryStatic(&s_sync_storage);
    if (s_sync_signal == NULL || nimble_port_init() != ESP_OK) {
        return ESP_FAIL;
    }
#if CONFIG_APP_ENABLE_BLE_MESH && CONFIG_BLE_MESH_USE_BLE_50
    bt_mesh_gatts_svcs_add();
    ESP_LOGI(TAG, "BLE Mesh GATT services registered before host start");
#else
    ble_svc_gap_init();
    ble_svc_gatt_init();
#endif
    if (ble_svc_gap_device_name_set(s_device_name) != 0) {
        nimble_port_deinit();
        return ESP_FAIL;
    }
    ble_att_set_preferred_mtu(512U);
    ble_hs_cfg.sync_cb = host_sync;
    ble_hs_cfg.reset_cb = host_reset;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_sc = 1;
    ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    if (ble_gatts_count_cfg(s_services) != 0 || ble_gatts_add_svcs(s_services) != 0) {
        nimble_port_deinit();
        return ESP_FAIL;
    }
    if (od2_ble_protocol_start() != ESP_OK) {
        nimble_port_deinit();
        return ESP_FAIL;
    }
    ble_store_config_init();
    ble_npl_event_init(&s_unpair_event, unpair_host_event, NULL);
    ESP_LOGD(TAG, "BLE unpair state initialized event_bytes=%u", (unsigned)sizeof(s_unpair_event));
    nimble_port_freertos_init(host_task);
    if (xSemaphoreTake(s_sync_signal, pdMS_TO_TICKS(BLE_HOST_SYNC_TIMEOUT_MS)) != pdTRUE) {
        od2_ble_protocol_stop();
        (void)nimble_port_stop();
        ble_npl_event_deinit(&s_unpair_event);
        nimble_port_deinit();
        return ESP_ERR_TIMEOUT;
    }
#if CONFIG_APP_ENABLE_BLE_MESH
    const uint16_t direct_preferred_mtu = ble_att_preferred_mtu();
    const esp_err_t mesh_error = prv_start_mesh();
    od2_supervisor_record(OD2_COMPONENT_MESH, mesh_error);
    const int mtu_result = ble_att_set_preferred_mtu(direct_preferred_mtu);
    if (mtu_result != 0) {
        ESP_LOGW(TAG, "BLE preferred MTU restore failed result=%d mtu=%u", mtu_result,
                 (unsigned)direct_preferred_mtu);
    }
    is_mesh_ready = mesh_error == ESP_OK;
    if (!is_mesh_ready) {
        ESP_LOGW(TAG, "BLE Mesh startup failed; direct GATT remains available");
    }
#else
    ESP_LOGI(TAG, "BLE Mesh disabled by build configuration");
#endif
    if (start_advertising() != 0) {
#if CONFIG_APP_ENABLE_BLE_MESH
        od2_ble_mesh_stop();
#endif
        od2_ble_protocol_stop();
        // 先等 Host 退出，再释放新增的 NPL 事件；失败回滚与正常停止保持对称。
        (void)nimble_port_stop();
        ble_npl_event_deinit(&s_unpair_event);
        ESP_LOGW(TAG, "BLE unpair event released after advertising failure status=%d", ESP_FAIL);
        nimble_port_deinit();
        return ESP_FAIL;
    }
    portENTER_CRITICAL(&s_unpair_lock);
    s_started = true;
    portEXIT_CRITICAL(&s_unpair_lock);
#if CONFIG_APP_ENABLE_BLE_MESH
    ESP_LOGI(TAG, "BLE started name=%s mode=%s", s_device_name,
             is_mesh_ready ? "direct+mesh" : "direct");
#else
    ESP_LOGI(TAG, "BLE started name=%s direct", s_device_name);
#endif
    return ESP_OK;
}

void od2_ble_stop(void)
{
    if (!s_started) {
        return;
    }
    // 先拒绝新手势，Host 停止后再复位维护状态。
    portENTER_CRITICAL(&s_unpair_lock);
    s_started = false;
    portEXIT_CRITICAL(&s_unpair_lock);
#if CONFIG_APP_ENABLE_BLE_MESH
    od2_ble_mesh_stop();
#endif
    od2_ble_protocol_stop();
    (void)nimble_port_stop();
    advance_session();
    s_connection = BLE_HS_CONN_HANDLE_NONE;
    s_mtu = BLE_ATT_MTU_DFLT;
    s_response_subscribed = false;
    s_advertising_configured = false;
    s_mtu_exchange_requested = false;
    portENTER_CRITICAL(&s_unpair_lock);
    s_mtu_retry_pending = false;
    portEXIT_CRITICAL(&s_unpair_lock);
    ble_npl_event_deinit(&s_unpair_event);
    nimble_port_deinit();
    set_unpair_phase(OD2_BLE_UNPAIR_IDLE);
    /* 停止后清除成功提示，重新启动必须由新会话重新完成删除。 */
    s_unpair_success_pending = false;
    ESP_LOGD(TAG, "BLE unpair state stopped phase=%u", (unsigned)od2_ble_unpair_phase(NULL));
}

/* 同步输出调试命令受理结果，实际退网由 BLE 协议任务异步完成。 */
static void prv_handle_mesh_command(char *line)
{
    char action[8] = { 0 };
    char extra[2] = { 0 };
    const int field_count = line != NULL ? sscanf(line, "%*s %7s %1s", action, extra) : 0;

    if (field_count != 1 || strcasecmp(action, "reset") != 0) {
        puts("usage: mesh reset");
        return;
    }
    const esp_err_t error = od2_ble_request_mesh_reset();
    if (error == ESP_OK) {
        puts("mesh reset: accepted; Mesh leave runs asynchronously");
    } else {
        printf("mesh reset: rejected (%s)\r\n", esp_err_to_name(error));
    }
}

static const od2_console_command_t s_mesh_console_command = {
    .name = "mesh",
    .help = "reset BLE Mesh network state only",
    .handler = prv_handle_mesh_command,
};

/* 将单字节十六进制字符转换为数值，非法字符返回 -1。 */
static int prv_hex_digit_value(char value)
{
    if (value >= '0' && value <= '9') {
        return value - '0';
    }
    if (value >= 'a' && value <= 'f') {
        return value - 'a' + 10;
    }
    if (value >= 'A' && value <= 'F') {
        return value - 'A' + 10;
    }
    return -1;
}

/* 解析冒号分隔或连续十二位十六进制地址，输入按高位到低位写入蓝牙地址数组。 */
static bool prv_parse_mesh_address(const char *text, uint8_t *address)
{
    if (text == NULL || address == NULL) {
        return false;
    }
    const size_t length = strlen(text);
    const size_t step = length == 17U ? 3U : 2U;
    if (length != 12U && length != 17U) {
        return false;
    }

    uint8_t parsed[OD2_BLE_MESH_ADDRESS_LENGTH] = { 0 };
    for (size_t index = 0U; index < OD2_BLE_MESH_ADDRESS_LENGTH; ++index) {
        const size_t offset = index * step;
        const int high = prv_hex_digit_value(text[offset]);
        const int low = prv_hex_digit_value(text[offset + 1U]);
        if (high < 0 || low < 0 || (step == 3U && index + 1U < OD2_BLE_MESH_ADDRESS_LENGTH &&
                                    text[offset + 2U] != ':')) {
            return false;
        }
        parsed[OD2_BLE_MESH_ADDRESS_LENGTH - 1U - index] = (uint8_t)((high << 4) | low);
    }
    memcpy(address, parsed, sizeof(parsed));
    return true;
}

/* 将蓝牙地址数组格式化为高位在前的冒号分隔文本。 */
static bool prv_format_mesh_address(const uint8_t *address, char *text, size_t capacity)
{
    const int length = snprintf(text, capacity, "%02X:%02X:%02X:%02X:%02X:%02X", (unsigned)address[5],
                                (unsigned)address[4], (unsigned)address[3], (unsigned)address[2],
                                (unsigned)address[1], (unsigned)address[0]);
    return length >= 0 && (size_t)length < capacity;
}

/* 展示持久化的 Mesh 地址，或校验后写入工厂分配的新地址。 */
static void prv_handle_mesh_address_command(char *line)
{
    char action[8] = { 0 };
    char value[32] = { 0 };
    char extra[2] = { 0 };
    const int field_count =
        line != NULL ? sscanf(line, "%*s %7s %31s %1s", action, value, extra) : 0;
    if (field_count == 1 && strcasecmp(action, "show") == 0) {
        uint8_t address[OD2_BLE_MESH_ADDRESS_LENGTH] = { 0 };
        const esp_err_t error = od2_ble_mesh_address_load(address);
        if (error == ESP_OK) {
            char text[18] = { 0 };
            if (prv_format_mesh_address(address, text, sizeof(text))) {
                printf("meshaddr: %s (persisted; reboot required if changed)\r\n", text);
            } else {
                puts("meshaddr: format failed");
            }
        } else if (error == ESP_ERR_NVS_NOT_FOUND) {
            puts("meshaddr: not configured");
        } else {
            printf("meshaddr: invalid (%s)\r\n", esp_err_to_name(error));
        }
        fflush(stdout);
        return;
    }
    if (field_count == 2 && strcasecmp(action, "set") == 0) {
        uint8_t address[OD2_BLE_MESH_ADDRESS_LENGTH] = { 0 };
        if (!prv_parse_mesh_address(value, address)) {
            puts("meshaddr: rejected (format)");
            fflush(stdout);
            return;
        }
        const esp_err_t error = od2_ble_mesh_address_save(address);
        if (error == ESP_OK) {
            char text[18] = { 0 };
            if (prv_format_mesh_address(address, text, sizeof(text))) {
                printf("meshaddr: set %s; reboot required\r\n", text);
            } else {
                puts("meshaddr: set; reboot required");
            }
        } else if (error == ESP_ERR_INVALID_ARG) {
            puts("meshaddr: rejected (static random address required)");
        } else {
            printf("meshaddr: rejected (%s)\r\n", esp_err_to_name(error));
        }
        fflush(stdout);
        return;
    }
    puts("usage: meshaddr show | meshaddr set XX:XX:XX:XX:XX:XX");
    fflush(stdout);
}

static const od2_console_command_t s_mesh_address_console_command = {
    .name = "meshaddr",
    .help = "show or set persisted Mesh static random address",
    .handler = prv_handle_mesh_address_command,
};

/* 在终端启动前登记 Mesh 命令，保证通用终端只依赖命令表而不依赖 BLE 业务。 */
esp_err_t od2_ble_register_console_commands(void)
{
    const esp_err_t error = od2_console_register_command(&s_mesh_console_command);
    if (error != ESP_OK) {
        return error;
    }
    return od2_console_register_command(&s_mesh_address_console_command);
}

esp_err_t od2_ble_request_mesh_reset(void)
{
#if CONFIG_APP_ENABLE_BLE_MESH
    return od2_ble_mesh_request_reset();
#else
    return ESP_ERR_NOT_SUPPORTED;
#endif
}

uint32_t od2_ble_take_mesh_reset_success(void)
{
#if CONFIG_APP_ENABLE_BLE_MESH
    return od2_ble_mesh_take_reset_success();
#else
    return 0U;
#endif
}

void od2_ble_confirm_running_image(void)
{
    if (!od2_ble_jobs_confirm()) {
        /* 未启动 BLE 后台时仍保留原机型的降级启动确认策略。 */
        od2_ble_ota_confirm_running();
    }
}
