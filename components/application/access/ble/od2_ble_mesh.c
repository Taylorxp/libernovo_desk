/**
 * @file od2_ble_mesh.c
 * @brief 在统一 NimBLE Host 上运行 BLE Mesh Node 与档位 Vendor Model。
 */
#include "od2_ble_internal.h"
#include "od2_work_pool.h"
#include "osal_api.h"

#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "app_log.h"
#include "ble_mesh_protocol.h"
#include "mesh_port.h"
#include "mesh_uuid.h"
#include "od2_contracts.h"
#include "od2_events.h"
#include "od2_exchange.h"
#include "od2_supervisor.h"
#include "platform.h"

/* 编译期关闭 Mesh 时提供安全空实现。 */
#if !CONFIG_APP_ENABLE_BLE_MESH
od2_status_t od2_ble_mesh_start(void)
{
    return OD2_ERR_NOT_SUPPORTED;
}

void od2_ble_mesh_stop(void)
{
}

od2_status_t od2_ble_mesh_request_reset(void)
{
    return OD2_ERR_NOT_SUPPORTED;
}

uint32_t od2_ble_mesh_take_reset_success(void)
{
    return 0U;
}

/** @brief Direct 保留统一 Host 回调，关闭 Mesh 时不操作任何配网资源。 */
void od2_ble_mesh_set_direct_connection(bool connected)
{
    (void)connected;
}

void od2_ble_mesh_tick(uint32_t now_ms)
{
    (void)now_ms;
}
#else
_Static_assert(BLE_MESH_GEAR_PAYLOAD_LEN == MESH_PORT_SET_MIN_LENGTH, "Mesh wire contract");
#define MESH_RECENT_COUNT          16U
#define MESH_PROVISION_RETRY_MS    10000U
#define MESH_PROVISION_SETTLE_MS   2000U
#define MESH_BROADCAST_ATTEMPTS    5U
#define MESH_BROADCAST_INTERVAL_MS 200U

typedef struct mesh_recent_entry {
    uint16_t source;
    uint32_t tid;
} mesh_recent_entry_t;

typedef struct mesh_broadcast_state {
    uint8_t  payload[BLE_MESH_GEAR_PAYLOAD_LEN];
    uint32_t tid;
    uint32_t due_ms;
    uint16_t app_idx;
    uint8_t  remaining;
} mesh_broadcast_state_t;

typedef enum mesh_reset_phase {
    MESH_RESET_IDLE = 0,
    MESH_RESET_REQUESTED,
    MESH_RESET_WAITING,
} mesh_reset_phase_t;

static const char *TAG = "od2_mesh";
static bool        s_initialized;
static uint8_t     s_uuid[OD2_MESH_UUID_LENGTH] = { 0x32U, 0x10U };
/* Mesh 配网名称使用独立前缀，缓冲区容纳 "ODM_"、12 位 MAC 和终止符。 */
static char                   s_mesh_device_name[17];
static uint8_t                s_static_oob[OD2_MESH_STATIC_OOB_LENGTH];
static mesh_recent_entry_t    s_recent[MESH_RECENT_COUNT];
static uint8_t                s_recent_next;
static uint32_t               s_tx_tid;
static uint32_t               s_last_prov_retry_ms;
static uint32_t               s_provisioning_due_ms;
static bool                   s_provisioning_pending;
static bool                   s_direct_connection_active;
static osal_critical_t        s_reset_lock = OSAL_CRITICAL_INITIALIZER;
static mesh_reset_phase_t     s_reset_phase;
static bool                   s_reset_success_pending;
static mesh_broadcast_state_t s_broadcast;

/* 按源地址和 TID 去重，重复消息只回状态而不再次执行。 */
static bool accept_tid(uint16_t source, uint32_t tid)
{
    for (size_t index = 0U; index < MESH_RECENT_COUNT; ++index) {
        if (s_recent[index].source == source && s_recent[index].tid == tid) {
            return false;
        }
    }
    s_recent[s_recent_next] = (mesh_recent_entry_t){ .source = source, .tid = tid };
    s_recent_next           = (uint8_t)((s_recent_next + 1U) % MESH_RECENT_COUNT);
    return true;
}

/* 返回档位状态给发送方，表示命令已进入本地控制队列。 */
static void send_status(const mesh_port_packet_t *context, uint32_t tid, uint8_t gear)
{
    uint8_t payload[BLE_MESH_GEAR_PAYLOAD_LEN];
    if (context == NULL || !ble_mesh_gear_encode(BLE_MESH_GEAR_PACKET_STATUS, tid, gear, payload, sizeof(payload))) {
        APP_LOGW(
            TAG, "Mesh gear status skipped gear=%u tid=%lu reason=%s", (unsigned)gear, (unsigned long)tid,
            context == NULL ? "context" : "encode");
        return;
    }
    const od2_status_t error = mesh_port_reply(context, payload, sizeof(payload));
    if (error != OD2_OK) {
        APP_LOGW(
            TAG, "Mesh gear status send failed source=0x%04x gear=%u tid=%lu error=%s", (unsigned)context->source,
            (unsigned)gear, (unsigned long)tid, od2_status_name(error));
    }
}

/* 清空尚待发送的档位广播，配网复位时同时复位 RAM TID。 */
static void clear_broadcast_state(bool reset_tid)
{
    osal_critical_enter(&s_reset_lock);
    memset(&s_broadcast, 0, sizeof(s_broadcast));
    if (reset_tid) {
        s_tx_tid = 0U;
    }
    osal_critical_exit(&s_reset_lock);
}

/* 发送一次已缓存的档位广播，并为下一次重发建立 200 ms 截止时刻。 */
static void transmit_gear_broadcast(uint8_t attempt)
{
    uint8_t  payload[BLE_MESH_GEAR_PAYLOAD_LEN];
    uint32_t tid     = 0U;
    uint16_t app_idx = 0U;

    osal_critical_enter(&s_reset_lock);
    if (s_broadcast.remaining == 0U) {
        osal_critical_exit(&s_reset_lock);
        return;
    }
    memcpy(payload, s_broadcast.payload, sizeof(payload));
    tid     = s_broadcast.tid;
    app_idx = s_broadcast.app_idx;
    osal_critical_exit(&s_reset_lock);

    const od2_status_t error = mesh_port_broadcast(app_idx, payload, sizeof(payload));
    APP_LOGI(
        TAG, "Mesh gear broadcast attempt=%u/%u gear=%u tid=%lu result=%s", (unsigned)attempt,
        (unsigned)MESH_BROADCAST_ATTEMPTS, (unsigned)payload[6], (unsigned long)tid, od2_status_name(error));

    const uint32_t now_ms = (uint32_t)(osal_now_us() / 1000);
    osal_critical_enter(&s_reset_lock);
    /* 发送期间若被新档位或复位替换，不能修改新事务的剩余次数。 */
    if (s_broadcast.remaining != 0U && memcmp(s_broadcast.payload, payload, sizeof(payload)) == 0) {
        --s_broadcast.remaining;
        s_broadcast.due_ms = s_broadcast.remaining != 0U ? now_ms + MESH_BROADCAST_INTERVAL_MS : 0U;
    }
    osal_critical_exit(&s_reset_lock);
}

/* 将本机档位变化编码一次，并启动同一载荷和 TID 的五次广播事务。 */
static void gear_event_callback(const od2_mesh_gear_event_t *gear_event)
{
    if (!s_initialized || !mesh_port_provisioned()) {
        APP_LOGW(TAG, "Mesh gear broadcast skipped gear=%u reason=not_ready", (unsigned)gear_event->gear);
        return;
    }
    uint16_t bound_key;
    if (!mesh_port_app_key(&bound_key)) {
        APP_LOGW(TAG, "Mesh gear broadcast skipped gear=%u reason=key_unbound", (unsigned)gear_event->gear);
        return;
    }
    uint32_t tid = 0U;
    uint8_t  encoded[BLE_MESH_GEAR_PAYLOAD_LEN];
    bool     encoded_ok = false;

    osal_critical_enter(&s_reset_lock);
    if (++s_tx_tid == 0U) {
        ++s_tx_tid;
    }
    tid        = s_tx_tid;
    encoded_ok = ble_mesh_gear_encode(BLE_MESH_GEAR_PACKET_SET, tid, gear_event->gear, encoded, sizeof(encoded));
    if (encoded_ok) {
        s_broadcast = (mesh_broadcast_state_t){
            .tid       = tid,
            .due_ms    = 0U,
            .app_idx   = bound_key,
            .remaining = MESH_BROADCAST_ATTEMPTS,
        };
        memcpy(s_broadcast.payload, encoded, sizeof(encoded));
    }
    osal_critical_exit(&s_reset_lock);
    if (!encoded_ok) {
        APP_LOGW(
            TAG, "Mesh gear broadcast skipped gear=%u tid=%lu reason=encode", (unsigned)gear_event->gear,
            (unsigned long)tid);
        return;
    }
    APP_LOGI(
        TAG, "Mesh gear broadcast scheduled gear=%u tid=%lu attempts=%u interval_ms=%u", (unsigned)gear_event->gear,
        (unsigned long)tid, (unsigned)MESH_BROADCAST_ATTEMPTS, (unsigned)MESH_BROADCAST_INTERVAL_MS);
    transmit_gear_broadcast(1U);
}

/* 处理 Vendor Model 下行档位命令。 */
static void model_callback(const mesh_port_packet_t *packet_view)
{
    if (packet_view == NULL || packet_view->source == 0U) {
        APP_LOGW(TAG, "Mesh gear RX ignored reason=missing_context");
        return;
    }
    if (packet_view->local) {
        return;
    }
    ble_mesh_gear_packet_t packet = { 0 };
    if (!ble_mesh_gear_decode(packet_view->data, packet_view->length, &packet) ||
        packet.kind != BLE_MESH_GEAR_PACKET_SET) {
        APP_LOGW(
            TAG, "Mesh gear RX ignored source=0x%04x length=%u reason=decode", (unsigned)packet_view->source,
            (unsigned)packet_view->length);
        return;
    }
    if (!accept_tid(packet_view->source, packet.tid)) {
        APP_LOGW(
            TAG, "Mesh gear RX duplicate source=0x%04x tid=%lu gear=%u", (unsigned)packet_view->source,
            (unsigned long)packet.tid, (unsigned)packet.gear);
        send_status(packet_view, packet.tid, packet.gear);
        return;
    }
    APP_LOGI(
        TAG, "Mesh gear RX source=0x%04x tid=%lu gear=%u", (unsigned)packet_view->source, (unsigned long)packet.tid,
        (unsigned)packet.gear);
    od2_command_t command = {
        .type       = OD2_CMD_DESK_GEAR_RUN,
        .source     = OD2_SOURCE_BLE_MESH,
        .int_value  = packet.gear,
        .request_id = packet.tid,
    };
    const bool routed = od2_exchange_command(&command);
    if (!routed) {
        APP_LOGW(
            TAG, "Mesh gear command queue failed source=0x%04x gear=%u tid=%lu result=%d",
            (unsigned)packet_view->source, (unsigned)packet.gear, (unsigned long)packet.tid, (int)routed);
        return;
    }
    APP_LOGI(
        TAG, "Mesh gear command queued source=0x%04x gear=%u tid=%lu", (unsigned)packet_view->source,
        (unsigned)packet.gear, (unsigned long)packet.tid);
    send_status(packet_view, packet.tid, packet.gear);
}

/* 配网事件仅记录状态，不阻塞协议栈回调。 */
static void prov_callback(mesh_port_event_t event)
{
    if (event == MESH_PORT_PROVISIONED) {
        s_provisioning_pending = false;
        od2_supervisor_record(OD2_COMPONENT_MESH, OD2_OK);
        APP_LOGI(TAG, "Mesh provisioning complete");
    } else if (event == MESH_PORT_RESET) {
        clear_broadcast_state(true);
        memset(s_recent, 0, sizeof(s_recent));
        s_recent_next          = 0U;
        s_provisioning_pending = true;
        const uint32_t now_ms  = (uint32_t)(osal_now_us() / 1000);
        s_last_prov_retry_ms   = now_ms;
        s_provisioning_due_ms  = now_ms + MESH_PROVISION_SETTLE_MS;
        bool requested         = false;
        osal_critical_enter(&s_reset_lock);
        requested     = s_reset_phase != MESH_RESET_IDLE;
        s_reset_phase = MESH_RESET_IDLE;
        if (requested) {
            s_reset_success_pending = true;
        }
        osal_critical_exit(&s_reset_lock);
        od2_supervisor_record(OD2_COMPONENT_MESH, OD2_OK);
        APP_LOGI(
            TAG, "Mesh network reset complete requested=%u provisioning_delay_ms=%u", (unsigned)requested,
            (unsigned)MESH_PROVISION_SETTLE_MS);
    }
}

/* 配置服务回调用于观察 AppKey 和模型绑定结果。 */
static void config_callback(void)
{
    APP_LOGI(TAG, "Mesh configuration updated");
}

/* 手控器任务仅登记退网请求，由 BLE 协议任务执行协议栈操作。 */
od2_status_t od2_ble_mesh_request_reset(void)
{
    if (!s_initialized) {
        return OD2_ERR_INVALID_STATE;
    }
    bool accepted = false;
    osal_critical_enter(&s_reset_lock);
    if (s_reset_phase == MESH_RESET_IDLE) {
        s_reset_phase           = MESH_RESET_REQUESTED;
        s_reset_success_pending = false;
        accepted                = true;
    }
    osal_critical_exit(&s_reset_lock);
    APP_LOGI(TAG, "Mesh leave request queued accepted=%u", (unsigned)accepted);
    return OD2_OK;
}

/* 手控器只在两项蓝牙清理都完成后消费一次组合成功提示。 */
uint32_t od2_ble_mesh_take_reset_success(void)
{
    bool pending = false;
    osal_critical_enter(&s_reset_lock);
    pending                 = s_reset_success_pending;
    s_reset_success_pending = false;
    osal_critical_exit(&s_reset_lock);
    return pending ? 1U : 0U;
}

/* 在 BLE 协议任务推进本地退网，避免从手控器任务直接操作 Mesh 状态。 */
static void service_mesh_reset(void)
{
    osal_critical_enter(&s_reset_lock);
    const mesh_reset_phase_t phase = s_reset_phase;
    osal_critical_exit(&s_reset_lock);
    if (phase != MESH_RESET_REQUESTED) {
        return;
    }
    if (!mesh_port_provisioned()) {
        osal_critical_enter(&s_reset_lock);
        s_reset_phase           = MESH_RESET_IDLE;
        s_reset_success_pending = true;
        osal_critical_exit(&s_reset_lock);
        APP_LOGI(TAG, "Mesh leave skipped; node already unprovisioned");
        return;
    }
    clear_broadcast_state(true);
    osal_critical_enter(&s_reset_lock);
    s_reset_phase = MESH_RESET_WAITING;
    osal_critical_exit(&s_reset_lock);
    const od2_status_t error = mesh_port_reset();
    if (error != OD2_OK) {
        osal_critical_enter(&s_reset_lock);
        s_reset_phase = MESH_RESET_IDLE;
        osal_critical_exit(&s_reset_lock);
        APP_LOGW(TAG, "Mesh leave reset submit failed error=%s", od2_status_name(error));
        return;
    }
    APP_LOGI(TAG, "Mesh leave reset submitted");
}

od2_status_t od2_ble_mesh_start(void)
{
    if (s_initialized) {
        return OD2_OK;
    }
    uint8_t mac[6];
    if (!platform_bt_address(mac)) {
        return OD2_FAIL;
    }
    memcpy(&s_uuid[OD2_MESH_UUID_PREFIX_LENGTH], mac, sizeof(mac));
    /* Mesh PB-GATT 使用 ODM_ 前缀，避免与直连 OD_ 广播名称相同。 */
    const int name_length = snprintf(
        s_mesh_device_name, sizeof(s_mesh_device_name), "ODM_%02X%02X%02X%02X%02X%02X", (unsigned)mac[0],
        (unsigned)mac[1], (unsigned)mac[2], (unsigned)mac[3], (unsigned)mac[4], (unsigned)mac[5]);
    if (name_length < 0 || (size_t)name_length >= sizeof(s_mesh_device_name)) {
        APP_LOGE(
            TAG, "Mesh device name format failed length=%d capacity=%u", name_length,
            (unsigned)sizeof(s_mesh_device_name));
        return OD2_FAIL;
    }
    APP_LOGI(TAG, "Mesh device name ready name=%s", s_mesh_device_name);
    if (!od2_mesh_derive_static_oob(s_uuid, s_static_oob)) {
        APP_LOGE(TAG, "Mesh Static OOB derive failed");
        return OD2_FAIL;
    }
    APP_LOGI(TAG, "Mesh Static OOB ready prefix=3210 oob_len=%u", (unsigned)OD2_MESH_STATIC_OOB_LENGTH);
    od2_exchange_open(OD2_ENDPOINT_MESH, true);
    static const mesh_port_callbacks_t handlers = { model_callback, prov_callback, config_callback };
    if (mesh_port_start(s_uuid, s_static_oob, &handlers) != OD2_OK) {
        od2_exchange_open(OD2_ENDPOINT_MESH, false);
        return OD2_FAIL;
    }
    /* 只修改 Mesh 未配网名称，直连 GAP 与广播名称保持原值。 */
    if (mesh_port_set_name(s_mesh_device_name) != OD2_OK) {
        APP_LOGW(TAG, "Mesh device name setup failed");
    }
    s_initialized              = true;
    s_direct_connection_active = false;
    od2_status_t prov_error    = OD2_OK;
    if (!mesh_port_provisioned()) {
        prov_error             = mesh_port_enable_provisioning();
        s_provisioning_pending = prov_error != OD2_OK;
        s_last_prov_retry_ms   = (uint32_t)(osal_now_us() / 1000);
    }
    if (!od2_work_pool_bind(OD2_WORK_MESH, od2_ble_mesh_tick)) {
        od2_ble_mesh_stop();
        return OD2_ERR_INVALID_STATE;
    }
    return prov_error;
}

void od2_ble_mesh_stop(void)
{
    if (!s_initialized) {
        return;
    }
    od2_work_pool_unbind(OD2_WORK_MESH);
    mesh_port_stop();
    s_initialized = false;
    clear_broadcast_state(false);
    s_provisioning_pending     = false;
    s_direct_connection_active = false;
    s_provisioning_due_ms      = 0U;
    osal_critical_enter(&s_reset_lock);
    s_reset_phase           = MESH_RESET_IDLE;
    s_reset_success_pending = false;
    osal_critical_exit(&s_reset_lock);
    od2_exchange_open(OD2_ENDPOINT_MESH, false);
}

/* 由现有协议任务推进到期重发，避免阻塞任务或新增定时任务。 */
static void service_gear_broadcast(uint32_t now_ms)
{
    bool    due     = false;
    uint8_t attempt = 0U;

    osal_critical_enter(&s_reset_lock);
    if (s_broadcast.remaining != 0U && (int32_t)(now_ms - s_broadcast.due_ms) >= 0) {
        due     = true;
        attempt = (uint8_t)(MESH_BROADCAST_ATTEMPTS - s_broadcast.remaining + 1U);
    }
    osal_critical_exit(&s_reset_lock);
    if (due) {
        transmit_gear_broadcast(attempt);
    }
}

void od2_ble_mesh_set_direct_connection(bool connected)
{
    if (!s_initialized) {
        return;
    }
    osal_critical_enter(&s_reset_lock);
    const bool changed         = s_direct_connection_active != connected;
    s_direct_connection_active = connected;
    osal_critical_exit(&s_reset_lock);
    if (!changed || mesh_port_provisioned()) {
        return;
    }
    if (connected) {
        const od2_status_t error = mesh_port_pause_adv();
        APP_LOGI(TAG, "Mesh PB-ADV paused while direct BLE connected result=%s", od2_status_name(error));
        return;
    }
    const od2_status_t error = mesh_port_enable_provisioning();
    s_provisioning_pending   = error != OD2_OK;
    APP_LOGI(TAG, "Mesh PB-ADV resumed after direct BLE disconnect result=%s", od2_status_name(error));
}

void od2_ble_mesh_tick(uint32_t now_ms)
{
    if (!s_initialized) {
        return;
    }
    od2_mesh_gear_event_t event;
    if (od2_exchange_take_gear(&event)) {
        gear_event_callback(&event);
    }
    service_gear_broadcast(now_ms);
    service_mesh_reset();
    osal_critical_enter(&s_reset_lock);
    const bool direct_connected = s_direct_connection_active;
    osal_critical_exit(&s_reset_lock);
    if (direct_connected) {
        return;
    }
    if (!s_provisioning_pending || mesh_port_provisioned()) {
        return;
    }
    if (s_provisioning_due_ms != 0U) {
        if ((int32_t)(now_ms - s_provisioning_due_ms) < 0) {
            return;
        }
    } else if (now_ms - s_last_prov_retry_ms < MESH_PROVISION_RETRY_MS) {
        return;
    }
    s_last_prov_retry_ms     = now_ms;
    s_provisioning_due_ms    = 0U;
    const od2_status_t error = mesh_port_enable_provisioning();
    s_provisioning_pending   = error != OD2_OK;
    if (error != OD2_OK) {
        APP_LOGW(TAG, "Mesh provisioning retry failed");
    } else {
        APP_LOGI(TAG, "Mesh provisioning enabled after reset");
    }
}
#endif /* !CONFIG_APP_ENABLE_BLE_MESH */
