/**
 * @file ble_mesh.c
 * @brief 在统一 NimBLE Host 上运行 BLE Mesh Node 与档位 Vendor Model。
 */
#include "app_access_executor.h"
#include "ble_access_internal.h"
#include "osal_api.h"

#include <stdatomic.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "app_command_contract.h"
#include "app_events.h"
#include "app_exchange.h"
#include "app_log.h"
#include "app_supervisor.h"
#include "ble_mesh_protocol.h"
#include "mesh_port.h"
#include "mesh_uuid.h"
#include "platform.h"

/* 编译期关闭 Mesh 时提供安全空实现。 */
#if !CONFIG_APP_ENABLE_BLE_MESH
app_status_t ble_mesh_start(void)
{
    return APP_ERR_NOT_SUPPORTED;
}

void ble_mesh_stop(void)
{
}

app_status_t ble_mesh_request_reset(void)
{
    return APP_ERR_NOT_SUPPORTED;
}

uint32_t ble_mesh_take_reset_success(void)
{
    return 0U;
}

/** @brief Direct 保留统一 Host 回调，关闭 Mesh 时不操作任何配网资源。 */
void ble_mesh_set_direct_connection(bool connected)
{
    (void)connected;
}

void ble_mesh_tick(uint32_t now_ms)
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

static const char *const TAG = "app_mesh";
/** @brief Mesh 启停、UUID、配网名称和 OOB 固定资源。 */
typedef struct mesh_lifecycle_context {
    atomic_bool initialized;
    uint8_t     uuid[APP_MESH_UUID_LENGTH];
    /* Mesh 配网名称使用独立前缀，缓冲区容纳 "ODM_"、12 位 MAC 和终止符。 */
    char    mesh_device_name[17];
    uint8_t static_oob[APP_MESH_STATIC_OOB_LENGTH];
} mesh_lifecycle_context_t;

static mesh_lifecycle_context_t mesh_lifecycle_ = {
    .uuid = { 0x32U, 0x10U },
};
/** @brief SDK 入站回调独占的 TID 历史。 */
typedef struct mesh_dedup_context {
    mesh_recent_entry_t recent[MESH_RECENT_COUNT];
    uint8_t             recent_next;
} mesh_dedup_context_t;

static mesh_dedup_context_t mesh_dedup_;
/** @brief 慢池档位广播重发事务；原 reset lock 管理代次与在途状态。 */
typedef struct mesh_tx_context {
    mesh_broadcast_state_t broadcast;
    uint32_t               tx_tid;
} mesh_tx_context_t;

static mesh_tx_context_t mesh_tx_;
/** @brief Mesh 配网重试和 Direct 共存推进。 */
typedef struct mesh_provision_context {
    uint32_t last_prov_retry_ms;
    uint32_t provisioning_due_ms;
    bool     provisioning_pending;
    bool     direct_connection_active;
    bool     direct_applied;
} mesh_provision_context_t;

static mesh_provision_context_t mesh_provision_;
/** @brief Mesh 回调和慢池共享的复位/配网事实与原锁。 */
typedef struct mesh_reset_context {
    osal_critical_t    reset_lock;
    uint32_t           reset_event_ms;
    uint32_t           mesh_generation;
    mesh_reset_phase_t reset_phase;
    bool               reset_event_pending;
    bool               provision_event_pending;
    bool               latest_provisioned;
    bool               reset_success_pending;
} mesh_reset_context_t;

static mesh_reset_context_t mesh_reset_ = {
    .reset_lock = OSAL_CRITICAL_INITIALIZER,
};

/** @brief SDK 接收回调查询已进入本地队列的 TID；不会记录拒绝。 */
static const mesh_recent_entry_t *seen_tid(uint16_t source, uint32_t tid)
{
    for (size_t index = 0U; index < MESH_RECENT_COUNT; ++index) {
        if (mesh_dedup_.recent[index].source == source && mesh_dedup_.recent[index].tid == tid)
            return &mesh_dedup_.recent[index];
    }
    return NULL;
}

/** @brief 只在实际 Exchange 接纳后记录去重标记；SDK 回调是唯一 owner。 */
static void remember_tid(uint16_t source, uint32_t tid, uint8_t gear)
{
    mesh_dedup_.recent[mesh_dedup_.recent_next] = (mesh_recent_entry_t){ .source = source, .tid = tid, .gear = gear };
    mesh_dedup_.recent_next                     = (uint8_t)((mesh_dedup_.recent_next + 1U) % MESH_RECENT_COUNT);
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
    const app_status_t error = mesh_port_reply(context, payload, sizeof(payload));
    if (error != APP_OK) {
        APP_LOGW(
            TAG, "Mesh gear status send failed source=0x%04x gear=%u tid=%lu error=%s", (unsigned)context->source,
            (unsigned)gear, (unsigned long)tid, app_status_name(error));
    }
}

/* 清空尚待发送的档位广播，配网复位时同时复位 RAM TID。 */
static void clear_broadcast_state(bool reset_tid)
{
    osal_critical_enter(&mesh_reset_.reset_lock);
    memset(&mesh_tx_.broadcast, 0, sizeof(mesh_tx_.broadcast));
    if (reset_tid) {
        mesh_tx_.tx_tid = 0U;
    }
    osal_critical_exit(&mesh_reset_.reset_lock);
}

/* 发送一次已缓存的档位广播，并为下一次重发建立 200 ms 截止时刻。 */
static void transmit_gear_broadcast(uint8_t attempt)
{
    uint8_t  payload[BLE_MESH_GEAR_PAYLOAD_LEN];
    uint32_t tid        = 0U;
    uint32_t generation = 0U;
    uint16_t app_idx    = 0U;

    osal_critical_enter(&mesh_reset_.reset_lock);
    if (mesh_tx_.broadcast.remaining == 0U || mesh_tx_.broadcast.generation != mesh_reset_.mesh_generation ||
        mesh_reset_.reset_event_pending || mesh_reset_.reset_phase != MESH_RESET_IDLE) {
        osal_critical_exit(&mesh_reset_.reset_lock);
        return;
    }
    memcpy(payload, mesh_tx_.broadcast.payload, sizeof(payload));
    tid        = mesh_tx_.broadcast.tid;
    generation = mesh_tx_.broadcast.generation;
    app_idx    = mesh_tx_.broadcast.app_idx;
    osal_critical_exit(&mesh_reset_.reset_lock);

    const app_status_t error = mesh_port_broadcast(app_idx, payload, sizeof(payload));
    APP_LOGI(
        TAG, "Mesh gear broadcast attempt=%u/%u gear=%u tid=%lu result=%s", (unsigned)attempt,
        (unsigned)MESH_BROADCAST_ATTEMPTS, (unsigned)payload[6], (unsigned long)tid, app_status_name(error));

    const uint32_t now_ms = (uint32_t)(osal_now_us() / 1000);
    osal_critical_enter(&mesh_reset_.reset_lock);
    /* 发送期间若被新档位或复位替换，不能修改新事务的剩余次数。 */
    if (mesh_tx_.broadcast.remaining != 0U && mesh_tx_.broadcast.generation == generation &&
        mesh_reset_.mesh_generation == generation &&
        memcmp(mesh_tx_.broadcast.payload, payload, sizeof(payload)) == 0) {
        --mesh_tx_.broadcast.remaining;
        mesh_tx_.broadcast.due_ms = mesh_tx_.broadcast.remaining != 0U ? now_ms + MESH_BROADCAST_INTERVAL_MS : 0U;
    }
    osal_critical_exit(&mesh_reset_.reset_lock);
}

/* 将本机档位变化编码一次，并启动同一载荷和 TID 的五次广播事务。 */
static void gear_event_callback(const app_mesh_gear_event_t *gear_event)
{
    if (!mesh_lifecycle_.initialized || !mesh_port_provisioned()) {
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

    osal_critical_enter(&mesh_reset_.reset_lock);
    if (mesh_reset_.reset_event_pending || mesh_reset_.reset_phase != MESH_RESET_IDLE) {
        osal_critical_exit(&mesh_reset_.reset_lock);
        return;
    }
    if (++mesh_tx_.tx_tid == 0U) {
        ++mesh_tx_.tx_tid;
    }
    tid        = mesh_tx_.tx_tid;
    encoded_ok = ble_mesh_gear_encode(BLE_MESH_GEAR_PACKET_SET, tid, gear_event->gear, encoded, sizeof(encoded));
    if (encoded_ok) {
        mesh_tx_.broadcast = (mesh_broadcast_state_t){
            .tid        = tid,
            .due_ms     = 0U,
            .generation = mesh_reset_.mesh_generation,
            .app_idx    = bound_key,
            .remaining  = MESH_BROADCAST_ATTEMPTS,
        };
        memcpy(mesh_tx_.broadcast.payload, encoded, sizeof(encoded));
    }
    osal_critical_exit(&mesh_reset_.reset_lock);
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
    if (!mesh_lifecycle_.initialized)
        return;
    osal_critical_enter(&mesh_reset_.reset_lock);
    const bool closing = mesh_reset_.reset_event_pending || mesh_reset_.reset_phase != MESH_RESET_IDLE;
    osal_critical_exit(&mesh_reset_.reset_lock);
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
    app_command_t command = {
        .type         = APP_CMD_DESK_GEAR_RUN,
        .source       = APP_SOURCE_BLE_MESH,
        .intent_flags = APP_INTENT_SUPPRESS_REBROADCAST,
        .int_value    = packet.gear,
        .request_id   = packet.tid,
    };
    const bool routed = app_exchange_command(&command);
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
    if (!mesh_lifecycle_.initialized)
        return;
    const uint32_t now_ms = (uint32_t)(osal_now_us() / 1000);
    osal_critical_enter(&mesh_reset_.reset_lock);
    if (event == MESH_PORT_PROVISIONED) {
        mesh_reset_.provision_event_pending = true;
        mesh_reset_.latest_provisioned      = true;
    } else if (event == MESH_PORT_RESET) {
        ++mesh_reset_.mesh_generation;
        mesh_reset_.reset_event_pending = true;
        mesh_reset_.reset_event_ms      = now_ms;
        mesh_reset_.latest_provisioned  = false;
        /* 同一 SDK BTC 回调域拥有入站去重，复位不由慢池清理该历史。 */
        memset(mesh_dedup_.recent, 0, sizeof(mesh_dedup_.recent));
        mesh_dedup_.recent_next = 0U;
    }
    osal_critical_exit(&mesh_reset_.reset_lock);
    app_access_work_kick(APP_ACCESS_MESH);
}

/** @brief 慢执行成员消费事件并更新配网、复位与广播业务状态。 */
static void service_provision_events(void)
{
    osal_critical_enter(&mesh_reset_.reset_lock);
    const bool     reset                = mesh_reset_.reset_event_pending;
    const bool     provisioned          = mesh_reset_.provision_event_pending && mesh_reset_.latest_provisioned;
    const uint32_t reset_ms             = mesh_reset_.reset_event_ms;
    mesh_reset_.reset_event_pending     = false;
    mesh_reset_.provision_event_pending = false;
    bool requested                      = false;
    if (reset) {
        requested               = mesh_reset_.reset_phase != MESH_RESET_IDLE;
        mesh_reset_.reset_phase = MESH_RESET_IDLE;
        if (requested)
            mesh_reset_.reset_success_pending = true;
    }
    osal_critical_exit(&mesh_reset_.reset_lock);
    if (reset) {
        clear_broadcast_state(true);
        mesh_provision_.provisioning_pending = true;
        mesh_provision_.last_prov_retry_ms   = reset_ms;
        mesh_provision_.provisioning_due_ms  = reset_ms + MESH_PROVISION_SETTLE_MS;
        app_supervisor_record(APP_COMPONENT_MESH, APP_OK);
        APP_LOGI(
            TAG, "Mesh network reset complete requested=%u provisioning_delay_ms=%u", (unsigned)requested,
            (unsigned)MESH_PROVISION_SETTLE_MS);
    }
    if (provisioned) {
        mesh_provision_.provisioning_pending = false;
        mesh_provision_.provisioning_due_ms  = 0U;
        app_supervisor_record(APP_COMPONENT_MESH, APP_OK);
        APP_LOGI(TAG, "Mesh provisioning complete");
    }
}

/* 配置服务回调用于观察 AppKey 和模型绑定结果。 */
static void config_callback(void)
{
    APP_LOGI(TAG, "Mesh configuration updated");
}

/* 手控器任务仅登记退网请求，由 BLE 协议任务执行协议栈操作。 */
app_status_t ble_mesh_request_reset(void)
{
    if (!mesh_lifecycle_.initialized) {
        return APP_ERR_INVALID_STATE;
    }
    bool accepted = false;
    osal_critical_enter(&mesh_reset_.reset_lock);
    if (mesh_reset_.reset_phase == MESH_RESET_IDLE) {
        mesh_reset_.reset_phase           = MESH_RESET_REQUESTED;
        mesh_reset_.reset_success_pending = false;
        accepted                          = true;
    }
    osal_critical_exit(&mesh_reset_.reset_lock);
    if (accepted)
        app_access_work_kick(APP_ACCESS_MESH);
    APP_LOGI(TAG, "Mesh leave request queued accepted=%u", (unsigned)accepted);
    return APP_OK;
}

/* 手控器只在两项蓝牙清理都完成后消费一次组合成功提示。 */
uint32_t ble_mesh_take_reset_success(void)
{
    bool pending = false;
    osal_critical_enter(&mesh_reset_.reset_lock);
    pending                           = mesh_reset_.reset_success_pending;
    mesh_reset_.reset_success_pending = false;
    osal_critical_exit(&mesh_reset_.reset_lock);
    return pending ? 1U : 0U;
}

/* 在 BLE 协议任务推进本地退网，避免从手控器任务直接操作 Mesh 状态。 */
static void service_mesh_reset(void)
{
    osal_critical_enter(&mesh_reset_.reset_lock);
    const mesh_reset_phase_t phase = mesh_reset_.reset_phase;
    osal_critical_exit(&mesh_reset_.reset_lock);
    if (phase != MESH_RESET_REQUESTED) {
        return;
    }
    if (!mesh_port_provisioned()) {
        osal_critical_enter(&mesh_reset_.reset_lock);
        mesh_reset_.reset_phase           = MESH_RESET_IDLE;
        mesh_reset_.reset_success_pending = true;
        osal_critical_exit(&mesh_reset_.reset_lock);
        APP_LOGI(TAG, "Mesh leave skipped; node already unprovisioned");
        return;
    }
    clear_broadcast_state(true);
    osal_critical_enter(&mesh_reset_.reset_lock);
    mesh_reset_.reset_phase = MESH_RESET_WAITING;
    osal_critical_exit(&mesh_reset_.reset_lock);
    const app_status_t error = mesh_port_reset();
    if (error != APP_OK) {
        osal_critical_enter(&mesh_reset_.reset_lock);
        mesh_reset_.reset_phase = MESH_RESET_IDLE;
        osal_critical_exit(&mesh_reset_.reset_lock);
        APP_LOGW(TAG, "Mesh leave reset submit failed error=%s", app_status_name(error));
        return;
    }
    APP_LOGI(TAG, "Mesh leave reset submitted");
}

app_status_t ble_mesh_start(void)
{
    if (mesh_lifecycle_.initialized) {
        return APP_OK;
    }
    uint8_t mac[6];
    if (!platform_bt_address(mac)) {
        return APP_FAIL;
    }
    memcpy(&mesh_lifecycle_.uuid[APP_MESH_UUID_PREFIX_LENGTH], mac, sizeof(mac));
    /* Mesh PB-GATT 使用 ODM_ 前缀，避免与直连 OD_ 广播名称相同。 */
    const int name_length = snprintf(
        mesh_lifecycle_.mesh_device_name, sizeof(mesh_lifecycle_.mesh_device_name), "ODM_%02X%02X%02X%02X%02X%02X",
        (unsigned)mac[0], (unsigned)mac[1], (unsigned)mac[2], (unsigned)mac[3], (unsigned)mac[4], (unsigned)mac[5]);
    if (name_length < 0 || (size_t)name_length >= sizeof(mesh_lifecycle_.mesh_device_name)) {
        APP_LOGE(
            TAG, "Mesh device name format failed length=%d capacity=%u", name_length,
            (unsigned)sizeof(mesh_lifecycle_.mesh_device_name));
        return APP_FAIL;
    }
    APP_LOGI(TAG, "Mesh device name ready name=%s", mesh_lifecycle_.mesh_device_name);
    if (!app_mesh_derive_static_oob(mesh_lifecycle_.uuid, mesh_lifecycle_.static_oob)) {
        APP_LOGE(TAG, "Mesh Static OOB derive failed");
        return APP_FAIL;
    }
    APP_LOGI(TAG, "Mesh Static OOB ready prefix=3210 oob_len=%u", (unsigned)APP_MESH_STATIC_OOB_LENGTH);
    app_exchange_open(APP_ENDPOINT_MESH, true);
    static const mesh_port_callbacks_t handlers = { model_callback, prov_callback, config_callback };
    if (mesh_port_start(mesh_lifecycle_.uuid, mesh_lifecycle_.static_oob, &handlers) != APP_OK) {
        app_exchange_open(APP_ENDPOINT_MESH, false);
        return APP_FAIL;
    }
    /* 只修改 Mesh 未配网名称，直连 GAP 与广播名称保持原值。 */
    if (mesh_port_set_name(mesh_lifecycle_.mesh_device_name) != APP_OK) {
        APP_LOGW(TAG, "Mesh device name setup failed");
    }
    osal_critical_enter(&mesh_reset_.reset_lock);
    mesh_provision_.direct_connection_active = false;
    mesh_provision_.direct_applied           = false;
    mesh_reset_.reset_event_pending          = false;
    mesh_reset_.provision_event_pending      = false;
    ++mesh_reset_.mesh_generation;
    osal_critical_exit(&mesh_reset_.reset_lock);
    mesh_lifecycle_.initialized = true;
    app_status_t prov_error     = APP_OK;
    if (!mesh_port_provisioned()) {
        prov_error                           = mesh_port_enable_provisioning();
        mesh_provision_.provisioning_pending = prov_error != APP_OK;
        mesh_provision_.last_prov_retry_ms   = (uint32_t)(osal_now_us() / 1000);
    }
    if (!app_access_work_enable(APP_ACCESS_MESH)) {
        ble_mesh_stop();
        return APP_ERR_INVALID_STATE;
    }
    return prov_error;
}

void ble_mesh_stop(void)
{
    if (!mesh_lifecycle_.initialized) {
        return;
    }
    mesh_lifecycle_.initialized = false;
    app_access_work_disable(APP_ACCESS_MESH);
    mesh_port_stop();
    clear_broadcast_state(false);
    mesh_provision_.provisioning_pending = false;
    mesh_provision_.provisioning_due_ms  = 0U;
    osal_critical_enter(&mesh_reset_.reset_lock);
    mesh_provision_.direct_connection_active = false;
    mesh_provision_.direct_applied           = false;
    mesh_reset_.reset_event_pending          = false;
    mesh_reset_.provision_event_pending      = false;
    ++mesh_reset_.mesh_generation;
    mesh_reset_.reset_phase           = MESH_RESET_IDLE;
    mesh_reset_.reset_success_pending = false;
    osal_critical_exit(&mesh_reset_.reset_lock);
    app_exchange_open(APP_ENDPOINT_MESH, false);
}

/* 由现有协议任务推进到期重发，避免阻塞任务或新增定时任务。 */
static void service_gear_broadcast(uint32_t now_ms)
{
    bool    due     = false;
    uint8_t attempt = 0U;

    osal_critical_enter(&mesh_reset_.reset_lock);
    if (mesh_tx_.broadcast.remaining != 0U && (int32_t)(now_ms - mesh_tx_.broadcast.due_ms) >= 0) {
        due     = true;
        attempt = (uint8_t)(MESH_BROADCAST_ATTEMPTS - mesh_tx_.broadcast.remaining + 1U);
    }
    osal_critical_exit(&mesh_reset_.reset_lock);
    if (due) {
        transmit_gear_broadcast(attempt);
    }
}

/** @brief Direct 回调只发布最新连接状态；不得直接调用 Mesh SDK。 */
void ble_mesh_set_direct_connection(bool connected)
{
    if (!mesh_lifecycle_.initialized)
        return;
    osal_critical_enter(&mesh_reset_.reset_lock);
    const bool changed                       = mesh_provision_.direct_connection_active != connected;
    mesh_provision_.direct_connection_active = connected;
    osal_critical_exit(&mesh_reset_.reset_lock);
    if (changed)
        app_access_work_kick(APP_ACCESS_MESH);
}

/** @brief 慢池推进 Direct/Mesh 共存。退网后的静默期不被断连绕过。 */
static void service_direct_link(void)
{
    osal_critical_enter(&mesh_reset_.reset_lock);
    const bool connected = mesh_provision_.direct_connection_active;
    const bool resetting = mesh_reset_.reset_event_pending || mesh_reset_.reset_phase != MESH_RESET_IDLE;
    osal_critical_exit(&mesh_reset_.reset_lock);
    if (resetting || connected == mesh_provision_.direct_applied)
        return;
    mesh_provision_.direct_applied = connected;
    if (mesh_port_provisioned())
        return;
    if (connected) {
        const app_status_t error = mesh_port_pause_adv();
        APP_LOGI(TAG, "Mesh PB-ADV paused while direct BLE connected result=%s", app_status_name(error));
        return;
    }
    if (mesh_provision_.provisioning_due_ms != 0U)
        return;
    const app_status_t error             = mesh_port_enable_provisioning();
    mesh_provision_.provisioning_pending = error != APP_OK;
    APP_LOGI(TAG, "Mesh PB-ADV resumed after direct BLE disconnect result=%s", app_status_name(error));
}

void ble_mesh_tick(uint32_t now_ms)
{
    if (!mesh_lifecycle_.initialized) {
        return;
    }
    service_provision_events();
    service_direct_link();
    app_mesh_gear_event_t event;
    if (app_exchange_take_gear(&event)) {
        gear_event_callback(&event);
    }
    service_gear_broadcast(now_ms);
    service_mesh_reset();
    osal_critical_enter(&mesh_reset_.reset_lock);
    const bool direct_connected = mesh_provision_.direct_connection_active;
    osal_critical_exit(&mesh_reset_.reset_lock);
    if (direct_connected) {
        return;
    }
    if (!mesh_provision_.provisioning_pending || mesh_port_provisioned()) {
        return;
    }
    if (mesh_provision_.provisioning_due_ms != 0U) {
        if ((int32_t)(now_ms - mesh_provision_.provisioning_due_ms) < 0) {
            return;
        }
    } else if (now_ms - mesh_provision_.last_prov_retry_ms < MESH_PROVISION_RETRY_MS) {
        return;
    }
    mesh_provision_.last_prov_retry_ms   = now_ms;
    mesh_provision_.provisioning_due_ms  = 0U;
    const app_status_t error             = mesh_port_enable_provisioning();
    mesh_provision_.provisioning_pending = error != APP_OK;
    if (error != APP_OK) {
        APP_LOGW(TAG, "Mesh provisioning retry failed");
    } else {
        APP_LOGI(TAG, "Mesh provisioning enabled after reset");
    }
}
#endif /* !CONFIG_APP_ENABLE_BLE_MESH */
