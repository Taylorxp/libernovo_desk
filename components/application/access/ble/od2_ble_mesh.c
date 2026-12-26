/**
 * @file od2_ble_mesh.c
 * @brief 在统一 NimBLE Host 上运行 BLE Mesh Node 与档位 Vendor Model。
 */
#include "od2_access_executor.h"
#include "od2_ble_internal.h"
#include "osal_api.h"

#include <stdatomic.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "app_log.h"
#include "ble_mesh_protocol.h"
#include "mesh_port.h"
#include "mesh_uuid.h"
#include "od2_command_contract.h"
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
    uint8_t  gear;
    uint32_t tid;
} mesh_recent_entry_t;

typedef struct mesh_broadcast_state {
    uint8_t  payload[BLE_MESH_GEAR_PAYLOAD_LEN];
    uint32_t tid;
    uint32_t due_ms;
    uint32_t generation;
    uint16_t app_idx;
    uint8_t  remaining;
} mesh_broadcast_state_t;

typedef enum mesh_reset_phase {
    MESH_RESET_IDLE = 0,
    MESH_RESET_REQUESTED,
    MESH_RESET_WAITING,
} mesh_reset_phase_t;

static const char *TAG = "od2_mesh";
static atomic_bool initialized_;
static uint8_t     uuid_[OD2_MESH_UUID_LENGTH] = { 0x32U, 0x10U };
/* Mesh 配网名称使用独立前缀，缓冲区容纳 "ODM_"、12 位 MAC 和终止符。 */
static char                   mesh_device_name_[17];
static uint8_t                static_oob_[OD2_MESH_STATIC_OOB_LENGTH];
static mesh_recent_entry_t    recent_[MESH_RECENT_COUNT];
static uint8_t                recent_next_;
static uint32_t               tx_tid_;
static uint32_t               last_prov_retry_ms_;
static uint32_t               provisioning_due_ms_;
static bool                   provisioning_pending_;
static bool                   direct_connection_active_;
static bool                   direct_applied_;
static bool                   reset_event_pending_;
static bool                   provision_event_pending_;
static bool                   latest_provisioned_;
static uint32_t               reset_event_ms_;
static uint32_t               mesh_generation_;
static osal_critical_t        reset_lock_ = OSAL_CRITICAL_INITIALIZER;
static mesh_reset_phase_t     reset_phase_;
static bool                   reset_success_pending_;
static mesh_broadcast_state_t broadcast_;

/** @brief SDK 接收回调查询已进入本地队列的 TID；不会记录拒绝。 */
static const mesh_recent_entry_t *seen_tid(uint16_t source, uint32_t tid)
{
    for (size_t index = 0U; index < MESH_RECENT_COUNT; ++index) {
        if (recent_[index].source == source && recent_[index].tid == tid)
            return &recent_[index];
    }
    return NULL;
}

/** @brief 只在实际 Exchange 接纳后记录去重标记；SDK 回调是唯一 owner。 */
static void remember_tid(uint16_t source, uint32_t tid, uint8_t gear)
{
    recent_[recent_next_] = (mesh_recent_entry_t){ .source = source, .tid = tid, .gear = gear };
    recent_next_          = (uint8_t)((recent_next_ + 1U) % MESH_RECENT_COUNT);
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
    osal_critical_enter(&reset_lock_);
    memset(&broadcast_, 0, sizeof(broadcast_));
    if (reset_tid) {
        tx_tid_ = 0U;
    }
    osal_critical_exit(&reset_lock_);
}

/* 发送一次已缓存的档位广播，并为下一次重发建立 200 ms 截止时刻。 */
static void transmit_gear_broadcast(uint8_t attempt)
{
    uint8_t  payload[BLE_MESH_GEAR_PAYLOAD_LEN];
    uint32_t tid        = 0U;
    uint32_t generation = 0U;
    uint16_t app_idx    = 0U;

    osal_critical_enter(&reset_lock_);
    if (broadcast_.remaining == 0U || broadcast_.generation != mesh_generation_ || reset_event_pending_ ||
        reset_phase_ != MESH_RESET_IDLE) {
        osal_critical_exit(&reset_lock_);
        return;
    }
    memcpy(payload, broadcast_.payload, sizeof(payload));
    tid        = broadcast_.tid;
    generation = broadcast_.generation;
    app_idx    = broadcast_.app_idx;
    osal_critical_exit(&reset_lock_);

    const od2_status_t error = mesh_port_broadcast(app_idx, payload, sizeof(payload));
    APP_LOGI(
        TAG, "Mesh gear broadcast attempt=%u/%u gear=%u tid=%lu result=%s", (unsigned)attempt,
        (unsigned)MESH_BROADCAST_ATTEMPTS, (unsigned)payload[6], (unsigned long)tid, od2_status_name(error));

    const uint32_t now_ms = (uint32_t)(osal_now_us() / 1000);
    osal_critical_enter(&reset_lock_);
    /* 发送期间若被新档位或复位替换，不能修改新事务的剩余次数。 */
    if (broadcast_.remaining != 0U && broadcast_.generation == generation && mesh_generation_ == generation &&
        memcmp(broadcast_.payload, payload, sizeof(payload)) == 0) {
        --broadcast_.remaining;
        broadcast_.due_ms = broadcast_.remaining != 0U ? now_ms + MESH_BROADCAST_INTERVAL_MS : 0U;
    }
    osal_critical_exit(&reset_lock_);
}

/* 将本机档位变化编码一次，并启动同一载荷和 TID 的五次广播事务。 */
static void gear_event_callback(const od2_mesh_gear_event_t *gear_event)
{
    if (!initialized_ || !mesh_port_provisioned()) {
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

    osal_critical_enter(&reset_lock_);
    if (reset_event_pending_ || reset_phase_ != MESH_RESET_IDLE) {
        osal_critical_exit(&reset_lock_);
        return;
    }
    if (++tx_tid_ == 0U) {
        ++tx_tid_;
    }
    tid        = tx_tid_;
    encoded_ok = ble_mesh_gear_encode(BLE_MESH_GEAR_PACKET_SET, tid, gear_event->gear, encoded, sizeof(encoded));
    if (encoded_ok) {
        broadcast_ = (mesh_broadcast_state_t){
            .tid        = tid,
            .due_ms     = 0U,
            .generation = mesh_generation_,
            .app_idx    = bound_key,
            .remaining  = MESH_BROADCAST_ATTEMPTS,
        };
        memcpy(broadcast_.payload, encoded, sizeof(encoded));
    }
    osal_critical_exit(&reset_lock_);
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
    if (!initialized_)
        return;
    osal_critical_enter(&reset_lock_);
    const bool closing = reset_event_pending_ || reset_phase_ != MESH_RESET_IDLE;
    osal_critical_exit(&reset_lock_);
    if (closing)
        return;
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
    const mesh_recent_entry_t *prior = seen_tid(packet_view->source, packet.tid);
    if (prior != NULL) {
        if (prior->gear != packet.gear) {
            APP_LOGW(TAG, "Mesh gear RX conflicting TID");
            return;
        }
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
        .type         = OD2_CMD_DESK_GEAR_RUN,
        .source       = OD2_SOURCE_BLE_MESH,
        .intent_flags = OD2_INTENT_SUPPRESS_REBROADCAST,
        .int_value    = packet.gear,
        .request_id   = packet.tid,
    };
    const bool routed = od2_exchange_command(&command);
    if (!routed) {
        APP_LOGW(
            TAG, "Mesh gear command queue failed source=0x%04x gear=%u tid=%lu result=%d",
            (unsigned)packet_view->source, (unsigned)packet.gear, (unsigned long)packet.tid, (int)routed);
        return;
    }
    remember_tid(packet_view->source, packet.tid, packet.gear);
    APP_LOGI(
        TAG, "Mesh gear command queued source=0x%04x gear=%u tid=%lu", (unsigned)packet_view->source,
        (unsigned)packet.gear, (unsigned long)packet.tid);
    send_status(packet_view, packet.tid, packet.gear);
}

/** @brief SDK 回调只提交事件和代次，新网络立即作废旧广播。 */
static void prov_callback(mesh_port_event_t event)
{
    if (!initialized_)
        return;
    const uint32_t now_ms = (uint32_t)(osal_now_us() / 1000);
    osal_critical_enter(&reset_lock_);
    if (event == MESH_PORT_PROVISIONED) {
        provision_event_pending_ = true;
        latest_provisioned_      = true;
    } else if (event == MESH_PORT_RESET) {
        ++mesh_generation_;
        reset_event_pending_ = true;
        reset_event_ms_      = now_ms;
        latest_provisioned_  = false;
        /* 同一 SDK BTC 回调域拥有入站去重，复位不由慢池清理该历史。 */
        memset(recent_, 0, sizeof(recent_));
        recent_next_ = 0U;
    }
    osal_critical_exit(&reset_lock_);
    od2_access_work_kick(OD2_ACCESS_MESH);
}

/** @brief 慢执行成员消费事件并更新配网、复位与广播业务状态。 */
static void service_provision_events(void)
{
    osal_critical_enter(&reset_lock_);
    const bool     reset       = reset_event_pending_;
    const bool     provisioned = provision_event_pending_ && latest_provisioned_;
    const uint32_t reset_ms    = reset_event_ms_;
    reset_event_pending_       = false;
    provision_event_pending_   = false;
    bool requested             = false;
    if (reset) {
        requested    = reset_phase_ != MESH_RESET_IDLE;
        reset_phase_ = MESH_RESET_IDLE;
        if (requested)
            reset_success_pending_ = true;
    }
    osal_critical_exit(&reset_lock_);
    if (reset) {
        clear_broadcast_state(true);
        provisioning_pending_ = true;
        last_prov_retry_ms_   = reset_ms;
        provisioning_due_ms_  = reset_ms + MESH_PROVISION_SETTLE_MS;
        od2_supervisor_record(OD2_COMPONENT_MESH, OD2_OK);
        APP_LOGI(
            TAG, "Mesh network reset complete requested=%u provisioning_delay_ms=%u", (unsigned)requested,
            (unsigned)MESH_PROVISION_SETTLE_MS);
    }
    if (provisioned) {
        provisioning_pending_ = false;
        provisioning_due_ms_  = 0U;
        od2_supervisor_record(OD2_COMPONENT_MESH, OD2_OK);
        APP_LOGI(TAG, "Mesh provisioning complete");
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
    if (!initialized_) {
        return OD2_ERR_INVALID_STATE;
    }
    bool accepted = false;
    osal_critical_enter(&reset_lock_);
    if (reset_phase_ == MESH_RESET_IDLE) {
        reset_phase_           = MESH_RESET_REQUESTED;
        reset_success_pending_ = false;
        accepted               = true;
    }
    osal_critical_exit(&reset_lock_);
    if (accepted)
        od2_access_work_kick(OD2_ACCESS_MESH);
    APP_LOGI(TAG, "Mesh leave request queued accepted=%u", (unsigned)accepted);
    return OD2_OK;
}

/* 手控器只在两项蓝牙清理都完成后消费一次组合成功提示。 */
uint32_t od2_ble_mesh_take_reset_success(void)
{
    bool pending = false;
    osal_critical_enter(&reset_lock_);
    pending                = reset_success_pending_;
    reset_success_pending_ = false;
    osal_critical_exit(&reset_lock_);
    return pending ? 1U : 0U;
}

/* 在 BLE 协议任务推进本地退网，避免从手控器任务直接操作 Mesh 状态。 */
static void service_mesh_reset(void)
{
    osal_critical_enter(&reset_lock_);
    const mesh_reset_phase_t phase = reset_phase_;
    osal_critical_exit(&reset_lock_);
    if (phase != MESH_RESET_REQUESTED) {
        return;
    }
    if (!mesh_port_provisioned()) {
        osal_critical_enter(&reset_lock_);
        reset_phase_           = MESH_RESET_IDLE;
        reset_success_pending_ = true;
        osal_critical_exit(&reset_lock_);
        APP_LOGI(TAG, "Mesh leave skipped; node already unprovisioned");
        return;
    }
    clear_broadcast_state(true);
    osal_critical_enter(&reset_lock_);
    reset_phase_ = MESH_RESET_WAITING;
    osal_critical_exit(&reset_lock_);
    const od2_status_t error = mesh_port_reset();
    if (error != OD2_OK) {
        osal_critical_enter(&reset_lock_);
        reset_phase_ = MESH_RESET_IDLE;
        osal_critical_exit(&reset_lock_);
        APP_LOGW(TAG, "Mesh leave reset submit failed error=%s", od2_status_name(error));
        return;
    }
    APP_LOGI(TAG, "Mesh leave reset submitted");
}

od2_status_t od2_ble_mesh_start(void)
{
    if (initialized_) {
        return OD2_OK;
    }
    uint8_t mac[6];
    if (!platform_bt_address(mac)) {
        return OD2_FAIL;
    }
    memcpy(&uuid_[OD2_MESH_UUID_PREFIX_LENGTH], mac, sizeof(mac));
    /* Mesh PB-GATT 使用 ODM_ 前缀，避免与直连 OD_ 广播名称相同。 */
    const int name_length = snprintf(
        mesh_device_name_, sizeof(mesh_device_name_), "ODM_%02X%02X%02X%02X%02X%02X", (unsigned)mac[0],
        (unsigned)mac[1], (unsigned)mac[2], (unsigned)mac[3], (unsigned)mac[4], (unsigned)mac[5]);
    if (name_length < 0 || (size_t)name_length >= sizeof(mesh_device_name_)) {
        APP_LOGE(
            TAG, "Mesh device name format failed length=%d capacity=%u", name_length,
            (unsigned)sizeof(mesh_device_name_));
        return OD2_FAIL;
    }
    APP_LOGI(TAG, "Mesh device name ready name=%s", mesh_device_name_);
    if (!od2_mesh_derive_static_oob(uuid_, static_oob_)) {
        APP_LOGE(TAG, "Mesh Static OOB derive failed");
        return OD2_FAIL;
    }
    APP_LOGI(TAG, "Mesh Static OOB ready prefix=3210 oob_len=%u", (unsigned)OD2_MESH_STATIC_OOB_LENGTH);
    od2_exchange_open(OD2_ENDPOINT_MESH, true);
    static const mesh_port_callbacks_t handlers = { model_callback, prov_callback, config_callback };
    if (mesh_port_start(uuid_, static_oob_, &handlers) != OD2_OK) {
        od2_exchange_open(OD2_ENDPOINT_MESH, false);
        return OD2_FAIL;
    }
    /* 只修改 Mesh 未配网名称，直连 GAP 与广播名称保持原值。 */
    if (mesh_port_set_name(mesh_device_name_) != OD2_OK) {
        APP_LOGW(TAG, "Mesh device name setup failed");
    }
    osal_critical_enter(&reset_lock_);
    direct_connection_active_ = false;
    direct_applied_           = false;
    reset_event_pending_      = false;
    provision_event_pending_  = false;
    ++mesh_generation_;
    osal_critical_exit(&reset_lock_);
    initialized_            = true;
    od2_status_t prov_error = OD2_OK;
    if (!mesh_port_provisioned()) {
        prov_error            = mesh_port_enable_provisioning();
        provisioning_pending_ = prov_error != OD2_OK;
        last_prov_retry_ms_   = (uint32_t)(osal_now_us() / 1000);
    }
    if (!od2_access_work_enable(OD2_ACCESS_MESH)) {
        od2_ble_mesh_stop();
        return OD2_ERR_INVALID_STATE;
    }
    return prov_error;
}

void od2_ble_mesh_stop(void)
{
    if (!initialized_) {
        return;
    }
    initialized_ = false;
    od2_access_work_disable(OD2_ACCESS_MESH);
    mesh_port_stop();
    clear_broadcast_state(false);
    provisioning_pending_ = false;
    provisioning_due_ms_  = 0U;
    osal_critical_enter(&reset_lock_);
    direct_connection_active_ = false;
    direct_applied_           = false;
    reset_event_pending_      = false;
    provision_event_pending_  = false;
    ++mesh_generation_;
    reset_phase_           = MESH_RESET_IDLE;
    reset_success_pending_ = false;
    osal_critical_exit(&reset_lock_);
    od2_exchange_open(OD2_ENDPOINT_MESH, false);
}

/* 由现有协议任务推进到期重发，避免阻塞任务或新增定时任务。 */
static void service_gear_broadcast(uint32_t now_ms)
{
    bool    due     = false;
    uint8_t attempt = 0U;

    osal_critical_enter(&reset_lock_);
    if (broadcast_.remaining != 0U && (int32_t)(now_ms - broadcast_.due_ms) >= 0) {
        due     = true;
        attempt = (uint8_t)(MESH_BROADCAST_ATTEMPTS - broadcast_.remaining + 1U);
    }
    osal_critical_exit(&reset_lock_);
    if (due) {
        transmit_gear_broadcast(attempt);
    }
}

/** @brief Direct 回调只发布最新连接状态；不得直接调用 Mesh SDK。 */
void od2_ble_mesh_set_direct_connection(bool connected)
{
    if (!initialized_)
        return;
    osal_critical_enter(&reset_lock_);
    const bool changed        = direct_connection_active_ != connected;
    direct_connection_active_ = connected;
    osal_critical_exit(&reset_lock_);
    if (changed)
        od2_access_work_kick(OD2_ACCESS_MESH);
}

/** @brief 慢池推进 Direct/Mesh 共存。退网后的静默期不被断连绕过。 */
static void service_direct_link(void)
{
    osal_critical_enter(&reset_lock_);
    const bool connected = direct_connection_active_;
    const bool resetting = reset_event_pending_ || reset_phase_ != MESH_RESET_IDLE;
    osal_critical_exit(&reset_lock_);
    if (resetting || connected == direct_applied_)
        return;
    direct_applied_ = connected;
    if (mesh_port_provisioned())
        return;
    if (connected) {
        const od2_status_t error = mesh_port_pause_adv();
        APP_LOGI(TAG, "Mesh PB-ADV paused while direct BLE connected result=%s", od2_status_name(error));
        return;
    }
    if (provisioning_due_ms_ != 0U)
        return;
    const od2_status_t error = mesh_port_enable_provisioning();
    provisioning_pending_    = error != OD2_OK;
    APP_LOGI(TAG, "Mesh PB-ADV resumed after direct BLE disconnect result=%s", od2_status_name(error));
}

void od2_ble_mesh_tick(uint32_t now_ms)
{
    if (!initialized_) {
        return;
    }
    service_provision_events();
    service_direct_link();
    od2_mesh_gear_event_t event;
    if (od2_exchange_take_gear(&event)) {
        gear_event_callback(&event);
    }
    service_gear_broadcast(now_ms);
    service_mesh_reset();
    osal_critical_enter(&reset_lock_);
    const bool direct_connected = direct_connection_active_;
    osal_critical_exit(&reset_lock_);
    if (direct_connected) {
        return;
    }
    if (!provisioning_pending_ || mesh_port_provisioned()) {
        return;
    }
    if (provisioning_due_ms_ != 0U) {
        if ((int32_t)(now_ms - provisioning_due_ms_) < 0) {
            return;
        }
    } else if (now_ms - last_prov_retry_ms_ < MESH_PROVISION_RETRY_MS) {
        return;
    }
    last_prov_retry_ms_      = now_ms;
    provisioning_due_ms_     = 0U;
    const od2_status_t error = mesh_port_enable_provisioning();
    provisioning_pending_    = error != OD2_OK;
    if (error != OD2_OK) {
        APP_LOGW(TAG, "Mesh provisioning retry failed");
    } else {
        APP_LOGI(TAG, "Mesh provisioning enabled after reset");
    }
}
#endif /* !CONFIG_APP_ENABLE_BLE_MESH */
