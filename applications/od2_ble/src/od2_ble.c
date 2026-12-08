/**
 * @file od2_ble.c
 * @brief 创建唯一 NimBLE Host，注册直连 GATT 并启动 Mesh 与统一广播。
 */
#include "od2_ble.h"

#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "esp_mac.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "host/ble_att.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "host/ble_hs.h"
#include "host/ble_hs_adv.h"
#include "host/ble_hs_mbuf.h"
#include "host/ble_sm.h"
#include "host/ble_store.h"
#include "host/util/util.h"
#include "nimble/ble.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "os/os_mbuf.h"
#include "sdkconfig.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

#include "desk_ble_frame.h"
#include "od2_ble_internal.h"
#include "od2_ble_ota_internal.h"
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
static uint16_t s_mtu;
static bool s_response_subscribed;
static bool s_advertising_configured;
static bool s_mtu_exchange_requested;
static bool s_started;
static char s_device_name[16];
static uint8_t s_identity_buffer[BLE_IDENTITY_LIMIT];
static uint8_t s_request_buffer[BLE_FRAME_LIMIT];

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
    if (s_mtu < DESK_BLE_ATT_MTU_MIN_BYTES) {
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

/* 按旧工程布局在主广播携带服务 UUID，在扫描响应中携带设备名。 */
static int set_advertising_data(bool scan_response)
{
    struct ble_hs_adv_fields fields = { 0 };
    if (scan_response) {
        fields.name = (const uint8_t *)s_device_name;
        fields.name_len = (uint8_t)strlen(s_device_name);
        fields.name_is_complete = 1U;
    } else {
        fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
        fields.uuids128 = &s_service_uuid;
        fields.num_uuids128 = 1U;
        fields.uuids128_is_complete = 1U;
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
                  "encrypted=%u authenticated=%u bonded=%u detail=%d",
             stage, (unsigned)connection->conn_handle, connection->peer_id_addr.val[5],
             connection->peer_id_addr.val[4], connection->peer_id_addr.val[3],
             connection->peer_id_addr.val[2], connection->peer_id_addr.val[1],
             connection->peer_id_addr.val[0], (unsigned)connection->peer_id_addr.type,
             connection->peer_ota_addr.val[5], connection->peer_ota_addr.val[4],
             connection->peer_ota_addr.val[3], connection->peer_ota_addr.val[2],
             connection->peer_ota_addr.val[1], connection->peer_ota_addr.val[0],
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

/* MTU 交换失败时释放重试门禁，订阅完成后可再次发起。 */
static int prv_on_mtu_exchange(uint16_t connection, const struct ble_gatt_error *error, uint16_t mtu, void *argument)
{
    (void)mtu;
    (void)argument;
    if (connection == s_connection && error != NULL && error->status != 0) {
        s_mtu_exchange_requested = false;
        ESP_LOGW(TAG, "BLE MTU exchange failed conn=%u status=%d", (unsigned)connection, error->status);
    }
    return 0;
}

/* 主动请求协议要求的最小 MTU，失败时在订阅阶段再次尝试。 */
static void prv_request_mtu_exchange(uint16_t connection)
{
    if (s_mtu_exchange_requested || s_mtu >= DESK_BLE_ATT_MTU_MIN_BYTES) {
        return;
    }
    const int status = ble_gattc_exchange_mtu(connection, prv_on_mtu_exchange, NULL);
    s_mtu_exchange_requested = status == 0;
    ESP_LOGI(TAG, "BLE MTU exchange requested conn=%u status=%d mtu=%u", (unsigned)connection, status,
             (unsigned)s_mtu);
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
    if (ble_gap_ext_adv_active(BLE_ADV_INSTANCE)) {
        return 0;
    }
    int result = 0;
    if (!s_advertising_configured) {
        uint8_t address_type = 0U;
        if (ble_hs_id_infer_auto(0, &address_type) != 0) {
            return BLE_HS_EUNKNOWN;
        }
        const struct ble_gap_ext_adv_params params = {
            .legacy_pdu = 1,
            .connectable = 1,
            .scannable = 1,
            .own_addr_type = address_type,
            .primary_phy = BLE_HCI_LE_PHY_1M,
            .secondary_phy = BLE_HCI_LE_PHY_1M,
        };
        result = ble_gap_ext_adv_configure(BLE_ADV_INSTANCE, &params, NULL, gap_event, NULL);
        if (result == 0) {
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
            s_connection = event->connect.conn_handle;
            s_mtu = BLE_ATT_MTU_DFLT;
            s_response_subscribed = false;
            s_mtu_exchange_requested = false;
            struct ble_gap_conn_desc description = { 0 };
            if (ble_gap_conn_find(s_connection, &description) == 0) {
                prv_log_connection_state("BLE connected", &description, 0);
            }
            prv_start_security(s_connection);
            prv_request_mtu_exchange(s_connection);
        } else if (ble_hs_synced()) {
            ESP_LOGW(TAG, "BLE connect failed status=%d", event->connect.status);
            (void)start_advertising();
        }
        break;
    case BLE_GAP_EVENT_DISCONNECT:
        prv_log_connection_state("BLE disconnected", &event->disconnect.conn, event->disconnect.reason);
        if (event->disconnect.conn.conn_handle == s_connection) {
            s_connection = BLE_HS_CONN_HANDLE_NONE;
            s_mtu = BLE_ATT_MTU_DFLT;
            s_response_subscribed = false;
            s_mtu_exchange_requested = false;
        }
        if (ble_hs_synced()) {
            (void)start_advertising();
        }
        break;
    case BLE_GAP_EVENT_REPEAT_PAIRING:
        return handle_repeat_pairing(&event->repeat_pairing);
    case BLE_GAP_EVENT_MTU:
        if (event->mtu.conn_handle == s_connection) {
            s_mtu = event->mtu.value;
            s_mtu_exchange_requested = false;
            ESP_LOGI(TAG, "BLE MTU updated conn=%u mtu=%u", (unsigned)s_connection, (unsigned)s_mtu);
        }
        break;
    case BLE_GAP_EVENT_ENC_CHANGE:
        if (event->enc_change.conn_handle == s_connection) {
            if (event->enc_change.status == 0) {
                ESP_LOGI(TAG, "BLE encryption established conn=%u", (unsigned)s_connection);
            } else {
                prv_recover_security_failure(event->enc_change.conn_handle);
            }
        }
        break;
    case BLE_GAP_EVENT_SUBSCRIBE:
        if (event->subscribe.conn_handle == s_connection &&
            event->subscribe.attr_handle == s_response_handle) {
            s_response_subscribed = event->subscribe.cur_notify;
            ESP_LOGI(TAG, "BLE response subscription conn=%u enabled=%u mtu=%u",
                     (unsigned)s_connection, (unsigned)s_response_subscribed, (unsigned)s_mtu);
            if (s_response_subscribed) {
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
    s_connection = BLE_HS_CONN_HANDLE_NONE;
    s_mtu = BLE_ATT_MTU_DFLT;
    s_response_subscribed = false;
    s_mtu_exchange_requested = false;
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
    if (bytes == NULL || length == 0U || s_connection == BLE_HS_CONN_HANDLE_NONE ||
        !s_response_subscribed || s_mtu < DESK_BLE_ATT_MTU_MIN_BYTES ||
        length > (size_t)(s_mtu - 3U)) {
        return ESP_ERR_INVALID_STATE;
    }
    struct os_mbuf *packet = ble_hs_mbuf_from_flat(bytes, (uint16_t)length);
    return packet != NULL && ble_gatts_notify_custom(s_connection, s_response_handle, packet) == 0
               ? ESP_OK
               : ESP_FAIL;
}

uint16_t od2_ble_negotiated_mtu(void)
{
    return s_mtu;
}

bool od2_ble_can_notify(void)
{
    return s_connection != BLE_HS_CONN_HANDLE_NONE && s_response_subscribed &&
           s_mtu >= DESK_BLE_ATT_MTU_MIN_BYTES;
}

const char *od2_ble_device_name(void)
{
    return s_device_name;
}

esp_err_t od2_ble_start(void)
{
    if (s_started) {
        return ESP_OK;
    }
    uint8_t mac[6];
    if (esp_read_mac(mac, ESP_MAC_BT) != ESP_OK) {
        return ESP_FAIL;
    }
    (void)snprintf(s_device_name, sizeof(s_device_name), "OD_%02X%02X%02X",
                   (unsigned)mac[3], (unsigned)mac[4], (unsigned)mac[5]);
    s_sync_signal = xSemaphoreCreateBinaryStatic(&s_sync_storage);
    if (s_sync_signal == NULL || nimble_port_init() != ESP_OK) {
        return ESP_FAIL;
    }
    ble_svc_gap_init();
    ble_svc_gatt_init();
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
#if CONFIG_APP_ENABLE_BLE_MESH && CONFIG_BLE_MESH_USE_BLE_50
    bt_mesh_gatts_svcs_add();
    ESP_LOGI(TAG, "BLE Mesh GATT services registered before host start");
#endif
    nimble_port_freertos_init(host_task);
    if (xSemaphoreTake(s_sync_signal, pdMS_TO_TICKS(BLE_HOST_SYNC_TIMEOUT_MS)) != pdTRUE) {
        od2_ble_protocol_stop();
        (void)nimble_port_stop();
        nimble_port_deinit();
        return ESP_ERR_TIMEOUT;
    }
#if CONFIG_APP_ENABLE_BLE_MESH
    const esp_err_t mesh_error = od2_ble_mesh_start();
    od2_supervisor_record(OD2_COMPONENT_MESH, mesh_error);
    if (mesh_error != ESP_OK) {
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
        nimble_port_deinit();
        return ESP_FAIL;
    }
    s_started = true;
#if CONFIG_APP_ENABLE_BLE_MESH
    ESP_LOGI(TAG, "BLE started name=%s direct+mesh", s_device_name);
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
    s_started = false;
    s_connection = BLE_HS_CONN_HANDLE_NONE;
    s_mtu = BLE_ATT_MTU_DFLT;
    s_response_subscribed = false;
    s_advertising_configured = false;
    s_mtu_exchange_requested = false;
#if CONFIG_APP_ENABLE_BLE_MESH
    od2_ble_mesh_stop();
#endif
    od2_ble_protocol_stop();
    (void)nimble_port_stop();
    nimble_port_deinit();
}

esp_err_t od2_ble_mesh_reset(void)
{
#if CONFIG_APP_ENABLE_BLE_MESH
    return od2_ble_mesh_reset_node();
#else
    return ESP_ERR_NOT_SUPPORTED;
#endif
}

void od2_ble_confirm_running_image(void)
{
    od2_ble_ota_confirm_running();
}
