/**
 * @file od2_ble_mesh.c
 * @brief 在统一 NimBLE Host 上运行 BLE Mesh Node 与档位 Vendor Model。
 */
#include "od2_ble_internal.h"

#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "ble_mesh_protocol.h"
#include "esp_ble_mesh_common_api.h"
#include "esp_ble_mesh_config_model_api.h"
#include "esp_ble_mesh_local_data_operation_api.h"
#include "esp_ble_mesh_networking_api.h"
#include "esp_ble_mesh_provisioning_api.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "mesh_uuid.h"
#include "od2_contracts.h"
#include "od2_events.h"
#include "od2_supervisor.h"
#include "sys_notify.h"

/* 编译期关闭 Mesh 时提供安全空实现。 */
#if !CONFIG_APP_ENABLE_BLE_MESH
esp_err_t od2_ble_mesh_start(void)
{
    return ESP_ERR_NOT_SUPPORTED;
}

void od2_ble_mesh_stop(void)
{
}

esp_err_t od2_ble_mesh_request_reset(void)
{
    return ESP_ERR_NOT_SUPPORTED;
}

uint32_t od2_ble_mesh_take_reset_success(void)
{
    return 0U;
}

void od2_ble_mesh_tick(uint32_t now_ms)
{
    (void)now_ms;
}
#else
#define MESH_CID 0x02E5
#define MESH_MODEL_ID 0x0001
#define MESH_SET_OPCODE ESP_BLE_MESH_MODEL_OP_3(0x00, MESH_CID)
#define MESH_STATUS_OPCODE ESP_BLE_MESH_MODEL_OP_3(0x01, MESH_CID)
#define MESH_RECENT_COUNT 16U
#define MESH_PROVISION_RETRY_MS 10000U
#define MESH_PROVISION_SETTLE_MS 2000U
#define MESH_NOTIFY_QUEUE_LENGTH 4U
#define MESH_OOB_TYPE_STATIC (1U << 0)
#define MESH_BROADCAST_ATTEMPTS 5U
#define MESH_BROADCAST_INTERVAL_MS 200U

typedef struct mesh_recent_entry {
    uint16_t source;
    uint32_t tid;
} mesh_recent_entry_t;

typedef struct mesh_broadcast_state {
    uint8_t payload[BLE_MESH_GEAR_PAYLOAD_LEN];
    uint32_t tid;
    uint32_t due_ms;
    uint16_t app_idx;
    uint8_t remaining;
} mesh_broadcast_state_t;

typedef enum mesh_reset_phase {
    MESH_RESET_IDLE = 0,
    MESH_RESET_REQUESTED,
    MESH_RESET_WAITING,
} mesh_reset_phase_t;

static const char *TAG = "od2_mesh";
static bool s_initialized;
static uint8_t s_uuid[OD2_MESH_UUID_LENGTH] = { 0x32U, 0x10U };
/* Mesh 配网名称使用独立前缀，缓冲区容纳 "ODM_"、12 位 MAC 和终止符。 */
static char s_mesh_device_name[17];
static uint8_t s_static_oob[OD2_MESH_STATIC_OOB_LENGTH];
static mesh_recent_entry_t s_recent[MESH_RECENT_COUNT];
static uint8_t s_recent_next;
static uint32_t s_tx_tid;
static uint32_t s_last_prov_retry_ms;
static uint32_t s_provisioning_due_ms;
static bool s_provisioning_pending;
static bool s_direct_connection_active;
static StaticQueue_t s_notify_queue_control;
static uint8_t s_notify_queue_storage[MESH_NOTIFY_QUEUE_LENGTH * sizeof(sys_notify_message_t)];
static QueueHandle_t s_notify_queue;
static bool s_notify_bound;
static bool s_notify_subscribed;
static portMUX_TYPE s_reset_lock = portMUX_INITIALIZER_UNLOCKED;
static mesh_reset_phase_t s_reset_phase;
static bool s_reset_success_pending;
static mesh_broadcast_state_t s_broadcast;

static esp_ble_mesh_cfg_srv_t s_config_server = {
    /* 档位由应用层重发，网络层单发以降低 Mesh 空口占用并让出控制器活动。 */
    .net_transmit = ESP_BLE_MESH_TRANSMIT(0, 20),
    .relay = ESP_BLE_MESH_RELAY_DISABLED,
    .relay_retransmit = ESP_BLE_MESH_TRANSMIT(2, 20),
    .beacon = ESP_BLE_MESH_BEACON_ENABLED,
    .gatt_proxy = ESP_BLE_MESH_GATT_PROXY_ENABLED,
    .friend_state = ESP_BLE_MESH_FRIEND_NOT_SUPPORTED,
    .default_ttl = 7,
};

static esp_ble_mesh_model_t s_root_models[] = { ESP_BLE_MESH_MODEL_CFG_SRV(&s_config_server) };
static esp_ble_mesh_model_op_t s_vendor_ops[] = {
    ESP_BLE_MESH_MODEL_OP(MESH_SET_OPCODE, BLE_MESH_GEAR_PAYLOAD_LEN),
    ESP_BLE_MESH_MODEL_OP_END,
};
static esp_ble_mesh_model_t s_vendor_models[] = {
    ESP_BLE_MESH_VENDOR_MODEL(MESH_CID, MESH_MODEL_ID, s_vendor_ops, NULL, NULL),
};
static esp_ble_mesh_elem_t s_elements[] = {
    ESP_BLE_MESH_ELEMENT(0, s_root_models, s_vendor_models),
};
static esp_ble_mesh_comp_t s_composition = {
    .cid = MESH_CID,
    .element_count = 1U,
    .elements = s_elements,
};
static esp_ble_mesh_prov_t s_provisioning = {
    .uuid = s_uuid,
    .oob_type = MESH_OOB_TYPE_STATIC,
    .static_val = s_static_oob,
    .static_val_len = sizeof(s_static_oob),
};

/* 判断消息是否来源于本节点，避免广播回环重复执行。 */
static bool is_local_source(uint16_t source)
{
    const uint16_t local = esp_ble_mesh_get_primary_element_address();
    return local != ESP_BLE_MESH_ADDR_UNASSIGNED && source == local;
}

/* 按源地址和 TID 去重，重复消息只回状态而不再次执行。 */
static bool accept_tid(uint16_t source, uint32_t tid)
{
    for (size_t index = 0U; index < MESH_RECENT_COUNT; ++index) {
        if (s_recent[index].source == source && s_recent[index].tid == tid) {
            return false;
        }
    }
    s_recent[s_recent_next] = (mesh_recent_entry_t){ .source = source, .tid = tid };
    s_recent_next = (uint8_t)((s_recent_next + 1U) % MESH_RECENT_COUNT);
    return true;
}

/* 返回档位状态给发送方，表示命令已进入本地控制队列。 */
static void send_status(esp_ble_mesh_msg_ctx_t *context, uint32_t tid, uint8_t gear)
{
    uint8_t payload[BLE_MESH_GEAR_PAYLOAD_LEN];
    if (context == NULL ||
        !ble_mesh_gear_encode(BLE_MESH_GEAR_PACKET_STATUS, tid, gear, payload, sizeof(payload))) {
        ESP_LOGW(TAG, "Mesh gear status skipped gear=%u tid=%lu reason=%s", (unsigned)gear,
                 (unsigned long)tid, context == NULL ? "context" : "encode");
        return;
    }
    const esp_err_t error = esp_ble_mesh_server_model_send_msg(
        &s_vendor_models[0], context, MESH_STATUS_OPCODE, sizeof(payload), payload);
    if (error != ESP_OK) {
        ESP_LOGW(TAG, "Mesh gear status send failed source=0x%04x gear=%u tid=%lu error=%s",
                 (unsigned)context->addr, (unsigned)gear, (unsigned long)tid, esp_err_to_name(error));
    }
}

/* 清空尚待发送的档位广播，配网复位时同时复位 RAM TID。 */
static void clear_broadcast_state(bool reset_tid)
{
    portENTER_CRITICAL(&s_reset_lock);
    memset(&s_broadcast, 0, sizeof(s_broadcast));
    if (reset_tid) {
        s_tx_tid = 0U;
    }
    portEXIT_CRITICAL(&s_reset_lock);
}

/* 发送一次已缓存的档位广播，并为下一次重发建立 200 ms 截止时刻。 */
static void transmit_gear_broadcast(uint8_t attempt)
{
    uint8_t payload[BLE_MESH_GEAR_PAYLOAD_LEN];
    uint32_t tid = 0U;
    uint16_t app_idx = 0U;

    portENTER_CRITICAL(&s_reset_lock);
    if (s_broadcast.remaining == 0U) {
        portEXIT_CRITICAL(&s_reset_lock);
        return;
    }
    memcpy(payload, s_broadcast.payload, sizeof(payload));
    tid = s_broadcast.tid;
    app_idx = s_broadcast.app_idx;
    portEXIT_CRITICAL(&s_reset_lock);

    esp_ble_mesh_msg_ctx_t send_context = {
        .net_idx = ESP_BLE_MESH_KEY_PRIMARY,
        .app_idx = app_idx,
        .addr = 0xFFFFU,
        .send_ttl = 3U,
    };
    const esp_err_t error = esp_ble_mesh_server_model_send_msg(
        &s_vendor_models[0], &send_context, MESH_SET_OPCODE, sizeof(payload), payload);
    ESP_LOGI(TAG, "Mesh gear broadcast attempt=%u/%u gear=%u tid=%lu result=%s", (unsigned)attempt,
             (unsigned)MESH_BROADCAST_ATTEMPTS, (unsigned)payload[6],
             (unsigned long)tid, esp_err_to_name(error));

    const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
    portENTER_CRITICAL(&s_reset_lock);
    /* 发送期间若被新档位或复位替换，不能修改新事务的剩余次数。 */
    if (s_broadcast.remaining != 0U &&
        memcmp(s_broadcast.payload, payload, sizeof(payload)) == 0) {
        --s_broadcast.remaining;
        s_broadcast.due_ms =
            s_broadcast.remaining != 0U ? now_ms + MESH_BROADCAST_INTERVAL_MS : 0U;
    }
    portEXIT_CRITICAL(&s_reset_lock);
}

/* 将本机档位变化编码一次，并启动同一载荷和 TID 的五次广播事务。 */
static void gear_event_callback(const sys_notify_event_t *event, void *context)
{
    (void)context;
    if (event == NULL || event->payload == NULL || event->payload_length != sizeof(od2_mesh_gear_event_t)) {
        ESP_LOGW(TAG, "Mesh gear broadcast skipped reason=invalid_event");
        return;
    }
    const od2_mesh_gear_event_t *gear_event = event->payload;
    if (!s_initialized || !esp_ble_mesh_node_is_provisioned()) {
        ESP_LOGW(TAG, "Mesh gear broadcast skipped gear=%u reason=not_ready", (unsigned)gear_event->gear);
        return;
    }
    if (s_vendor_models[0].keys[0] == ESP_BLE_MESH_KEY_UNUSED) {
        ESP_LOGW(TAG, "Mesh gear broadcast skipped gear=%u reason=key_unbound", (unsigned)gear_event->gear);
        return;
    }
    uint32_t tid = 0U;
    uint8_t encoded[BLE_MESH_GEAR_PAYLOAD_LEN];
    bool encoded_ok = false;

    portENTER_CRITICAL(&s_reset_lock);
    if (++s_tx_tid == 0U) {
        ++s_tx_tid;
    }
    tid = s_tx_tid;
    encoded_ok =
        ble_mesh_gear_encode(BLE_MESH_GEAR_PACKET_SET, tid, gear_event->gear, encoded, sizeof(encoded));
    if (encoded_ok) {
        s_broadcast = (mesh_broadcast_state_t){
            .tid = tid,
            .due_ms = 0U,
            .app_idx = s_vendor_models[0].keys[0],
            .remaining = MESH_BROADCAST_ATTEMPTS,
        };
        memcpy(s_broadcast.payload, encoded, sizeof(encoded));
    }
    portEXIT_CRITICAL(&s_reset_lock);
    if (!encoded_ok) {
        ESP_LOGW(TAG, "Mesh gear broadcast skipped gear=%u tid=%lu reason=encode",
                 (unsigned)gear_event->gear, (unsigned long)tid);
        return;
    }
    ESP_LOGI(TAG, "Mesh gear broadcast scheduled gear=%u tid=%lu attempts=%u interval_ms=%u",
             (unsigned)gear_event->gear, (unsigned long)tid, (unsigned)MESH_BROADCAST_ATTEMPTS,
             (unsigned)MESH_BROADCAST_INTERVAL_MS);
    transmit_gear_broadcast(1U);
}

/* 处理 Vendor Model 下行档位命令。 */
static void model_callback(esp_ble_mesh_model_cb_event_t event, esp_ble_mesh_model_cb_param_t *param)
{
    if (event != ESP_BLE_MESH_MODEL_OPERATION_EVT || param == NULL) {
        return;
    }
    if (param->model_operation.ctx == NULL || param->model_operation.ctx->addr == 0U) {
        ESP_LOGW(TAG, "Mesh gear RX ignored reason=missing_context");
        return;
    }
    if (is_local_source(param->model_operation.ctx->addr)) {
        return;
    }
    ble_mesh_gear_packet_t packet = { 0 };
    if (!ble_mesh_gear_decode(param->model_operation.msg, param->model_operation.length, &packet) ||
        packet.kind != BLE_MESH_GEAR_PACKET_SET) {
        ESP_LOGW(TAG, "Mesh gear RX ignored source=0x%04x length=%u reason=decode",
                 (unsigned)param->model_operation.ctx->addr, (unsigned)param->model_operation.length);
        return;
    }
    if (!accept_tid(param->model_operation.ctx->addr, packet.tid)) {
        ESP_LOGW(TAG, "Mesh gear RX duplicate source=0x%04x tid=%lu gear=%u",
                 (unsigned)param->model_operation.ctx->addr, (unsigned long)packet.tid,
                 (unsigned)packet.gear);
        send_status(param->model_operation.ctx, packet.tid, packet.gear);
        return;
    }
    ESP_LOGI(TAG, "Mesh gear RX source=0x%04x tid=%lu gear=%u",
             (unsigned)param->model_operation.ctx->addr, (unsigned long)packet.tid, (unsigned)packet.gear);
    od2_command_t command = {
        .type = OD2_CMD_DESK_GEAR_RUN,
        .source = OD2_SOURCE_BLE_MESH,
        .int_value = packet.gear,
        .request_id = packet.tid,
    };
    const sys_notify_publish_t publish = {
        .event_key = { SYS_NOTIFY_COMPONENT_CONTROL, OD2_EVENT_COMMAND },
        .source_component = SYS_NOTIFY_COMPONENT_MESH,
        .payload = &command,
        .payload_length = sizeof(command),
    };
    const sys_notify_result_t result = sys_notify_publish(&publish);
    if (result != SYS_NOTIFY_RESULT_OK) {
        ESP_LOGW(TAG, "Mesh gear command queue failed source=0x%04x gear=%u tid=%lu result=%d",
                 (unsigned)param->model_operation.ctx->addr, (unsigned)packet.gear,
                 (unsigned long)packet.tid, (int)result);
        return;
    }
    ESP_LOGI(TAG, "Mesh gear command queued source=0x%04x gear=%u tid=%lu",
             (unsigned)param->model_operation.ctx->addr, (unsigned)packet.gear,
             (unsigned long)packet.tid);
    send_status(param->model_operation.ctx, packet.tid, packet.gear);
}

/* 配网事件仅记录状态，不阻塞协议栈回调。 */
static void prov_callback(esp_ble_mesh_prov_cb_event_t event, esp_ble_mesh_prov_cb_param_t *param)
{
    (void)param;
    if (event == ESP_BLE_MESH_NODE_PROV_COMPLETE_EVT) {
        s_provisioning_pending = false;
        od2_supervisor_record(OD2_COMPONENT_MESH, ESP_OK);
        ESP_LOGI(TAG, "Mesh provisioning complete");
    } else if (event == ESP_BLE_MESH_NODE_PROV_RESET_EVT) {
        clear_broadcast_state(true);
        memset(s_recent, 0, sizeof(s_recent));
        s_recent_next = 0U;
        s_provisioning_pending = true;
        const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
        s_last_prov_retry_ms = now_ms;
        s_provisioning_due_ms = now_ms + MESH_PROVISION_SETTLE_MS;
        bool requested = false;
        portENTER_CRITICAL(&s_reset_lock);
        requested = s_reset_phase != MESH_RESET_IDLE;
        s_reset_phase = MESH_RESET_IDLE;
        if (requested) {
            s_reset_success_pending = true;
        }
        portEXIT_CRITICAL(&s_reset_lock);
        od2_supervisor_record(OD2_COMPONENT_MESH, ESP_OK);
        ESP_LOGI(TAG, "Mesh network reset complete requested=%u provisioning_delay_ms=%u",
                 (unsigned)requested, (unsigned)MESH_PROVISION_SETTLE_MS);
    }
}

/* 配置服务回调用于观察 AppKey 和模型绑定结果。 */
static void config_callback(esp_ble_mesh_cfg_server_cb_event_t event, esp_ble_mesh_cfg_server_cb_param_t *param)
{
    (void)param;
    if (event == ESP_BLE_MESH_CFG_SERVER_STATE_CHANGE_EVT) {
        ESP_LOGI(TAG, "Mesh configuration updated");
    }
}

/* 对称释放 Mesh 组件的通知订阅和队列资源。 */
static void release_notify_resources(void)
{
    if (s_notify_subscribed) {
        (void)sys_notify_unsubscribe(
            (sys_notify_event_key_t){ SYS_NOTIFY_COMPONENT_CONTROL, OD2_EVENT_MESH_GEAR },
            SYS_NOTIFY_COMPONENT_MESH);
        s_notify_subscribed = false;
    }
    if (s_notify_queue == NULL) {
        return;
    }
    while (uxQueueMessagesWaiting(s_notify_queue) > 0U) {
        (void)sys_notify_process_next(SYS_NOTIFY_COMPONENT_MESH, 0U);
    }
    if (s_notify_bound) {
        (void)sys_notify_unbind_queue(SYS_NOTIFY_COMPONENT_MESH, s_notify_queue);
        s_notify_bound = false;
    }
    vQueueDelete(s_notify_queue);
    s_notify_queue = NULL;
}

/* 手控器任务仅登记退网请求，由 BLE 协议任务执行协议栈操作。 */
esp_err_t od2_ble_mesh_request_reset(void)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    bool accepted = false;
    portENTER_CRITICAL(&s_reset_lock);
    if (s_reset_phase == MESH_RESET_IDLE) {
        s_reset_phase = MESH_RESET_REQUESTED;
        s_reset_success_pending = false;
        accepted = true;
    }
    portEXIT_CRITICAL(&s_reset_lock);
    ESP_LOGI(TAG, "Mesh leave request queued accepted=%u", (unsigned)accepted);
    return ESP_OK;
}

/* 手控器只在两项蓝牙清理都完成后消费一次组合成功提示。 */
uint32_t od2_ble_mesh_take_reset_success(void)
{
    bool pending = false;
    portENTER_CRITICAL(&s_reset_lock);
    pending = s_reset_success_pending;
    s_reset_success_pending = false;
    portEXIT_CRITICAL(&s_reset_lock);
    return pending ? 1U : 0U;
}

/* 在 BLE 协议任务推进本地退网，避免从手控器任务直接操作 Mesh 状态。 */
static void service_mesh_reset(void)
{
    portENTER_CRITICAL(&s_reset_lock);
    const mesh_reset_phase_t phase = s_reset_phase;
    portEXIT_CRITICAL(&s_reset_lock);
    if (phase != MESH_RESET_REQUESTED) {
        return;
    }
    if (!esp_ble_mesh_node_is_provisioned()) {
        portENTER_CRITICAL(&s_reset_lock);
        s_reset_phase = MESH_RESET_IDLE;
        s_reset_success_pending = true;
        portEXIT_CRITICAL(&s_reset_lock);
        ESP_LOGI(TAG, "Mesh leave skipped; node already unprovisioned");
        return;
    }
    clear_broadcast_state(true);
    portENTER_CRITICAL(&s_reset_lock);
    s_reset_phase = MESH_RESET_WAITING;
    portEXIT_CRITICAL(&s_reset_lock);
    const esp_err_t error = esp_ble_mesh_node_local_reset();
    if (error != ESP_OK) {
        portENTER_CRITICAL(&s_reset_lock);
        s_reset_phase = MESH_RESET_IDLE;
        portEXIT_CRITICAL(&s_reset_lock);
        ESP_LOGW(TAG, "Mesh leave reset submit failed error=%s", esp_err_to_name(error));
        return;
    }
    ESP_LOGI(TAG, "Mesh leave reset submitted");
}

esp_err_t od2_ble_mesh_start(void)
{
    if (s_initialized) {
        return ESP_OK;
    }
    uint8_t mac[6];
    if (esp_read_mac(mac, ESP_MAC_BT) != ESP_OK) {
        return ESP_FAIL;
    }
    memcpy(&s_uuid[OD2_MESH_UUID_PREFIX_LENGTH], mac, sizeof(mac));
    /* Mesh PB-GATT 使用 ODM_ 前缀，避免与直连 OD_ 广播名称相同。 */
    const int name_length = snprintf(s_mesh_device_name, sizeof(s_mesh_device_name),
                                     "ODM_%02X%02X%02X%02X%02X%02X", (unsigned)mac[0], (unsigned)mac[1],
                                     (unsigned)mac[2], (unsigned)mac[3], (unsigned)mac[4], (unsigned)mac[5]);
    if (name_length < 0 || (size_t)name_length >= sizeof(s_mesh_device_name)) {
        ESP_LOGE(TAG, "Mesh device name format failed length=%d capacity=%u", name_length,
                 (unsigned)sizeof(s_mesh_device_name));
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "Mesh device name ready name=%s", s_mesh_device_name);
    if (!od2_mesh_derive_static_oob(s_uuid, s_static_oob)) {
        ESP_LOGE(TAG, "Mesh Static OOB derive failed");
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "Mesh Static OOB ready prefix=3210 oob_len=%u",
             (unsigned)OD2_MESH_STATIC_OOB_LENGTH);
    s_notify_queue = xQueueCreateStatic(MESH_NOTIFY_QUEUE_LENGTH, sizeof(sys_notify_message_t),
                                        s_notify_queue_storage, &s_notify_queue_control);
    if (s_notify_queue == NULL) {
        return ESP_ERR_NO_MEM;
    }
    if (sys_notify_bind_queue(SYS_NOTIFY_COMPONENT_MESH, s_notify_queue) != SYS_NOTIFY_RESULT_OK) {
        release_notify_resources();
        return ESP_ERR_NO_MEM;
    }
    s_notify_bound = true;
    const sys_notify_subscription_t gear_subscription = {
        .event_key = { SYS_NOTIFY_COMPONENT_CONTROL, OD2_EVENT_MESH_GEAR },
        .subscriber_component = SYS_NOTIFY_COMPONENT_MESH,
        .callback = gear_event_callback,
    };
    if (sys_notify_subscribe(&gear_subscription) != SYS_NOTIFY_RESULT_OK) {
        release_notify_resources();
        return ESP_FAIL;
    }
    s_notify_subscribed = true;
    if (esp_ble_mesh_register_prov_callback(prov_callback) != ESP_OK ||
        esp_ble_mesh_register_config_server_callback(config_callback) != ESP_OK ||
        esp_ble_mesh_register_custom_model_callback(model_callback) != ESP_OK ||
        esp_ble_mesh_init(&s_provisioning, &s_composition) != ESP_OK) {
        release_notify_resources();
        return ESP_FAIL;
    }
    /* 只修改 Mesh 未配网名称，直连 GAP 与广播名称保持原值。 */
    if (esp_ble_mesh_set_unprovisioned_device_name(s_mesh_device_name) != ESP_OK) {
        ESP_LOGW(TAG, "Mesh device name setup failed");
    }
    s_initialized = true;
    s_direct_connection_active = false;
    esp_err_t prov_error = ESP_OK;
    if (!esp_ble_mesh_node_is_provisioned()) {
        prov_error = esp_ble_mesh_node_prov_enable(ESP_BLE_MESH_PROV_ADV | ESP_BLE_MESH_PROV_GATT);
        s_provisioning_pending = prov_error != ESP_OK;
        s_last_prov_retry_ms = (uint32_t)(esp_timer_get_time() / 1000);
    }
    return prov_error;
}

void od2_ble_mesh_stop(void)
{
    if (!s_initialized) {
        return;
    }
    esp_ble_mesh_deinit_param_t params = { .erase_flash = false };
    (void)esp_ble_mesh_deinit(&params);
    s_initialized = false;
    clear_broadcast_state(false);
    s_provisioning_pending = false;
    s_direct_connection_active = false;
    s_provisioning_due_ms = 0U;
    portENTER_CRITICAL(&s_reset_lock);
    s_reset_phase = MESH_RESET_IDLE;
    s_reset_success_pending = false;
    portEXIT_CRITICAL(&s_reset_lock);
    release_notify_resources();
}

/* 由现有协议任务推进到期重发，避免阻塞任务或新增定时任务。 */
static void service_gear_broadcast(uint32_t now_ms)
{
    bool due = false;
    uint8_t attempt = 0U;

    portENTER_CRITICAL(&s_reset_lock);
    if (s_broadcast.remaining != 0U && (int32_t)(now_ms - s_broadcast.due_ms) >= 0) {
        due = true;
        attempt = (uint8_t)(MESH_BROADCAST_ATTEMPTS - s_broadcast.remaining + 1U);
    }
    portEXIT_CRITICAL(&s_reset_lock);
    if (due) {
        transmit_gear_broadcast(attempt);
    }
}

void od2_ble_mesh_set_direct_connection(bool connected)
{
    if (!s_initialized) {
        return;
    }
    portENTER_CRITICAL(&s_reset_lock);
    const bool changed = s_direct_connection_active != connected;
    s_direct_connection_active = connected;
    portEXIT_CRITICAL(&s_reset_lock);
    if (!changed || esp_ble_mesh_node_is_provisioned()) {
        return;
    }
    if (connected) {
        const esp_err_t error = esp_ble_mesh_node_prov_disable(ESP_BLE_MESH_PROV_ADV);
        ESP_LOGI(TAG, "Mesh PB-ADV paused while direct BLE connected result=%s", esp_err_to_name(error));
        return;
    }
    const esp_err_t error = esp_ble_mesh_node_prov_enable(ESP_BLE_MESH_PROV_ADV | ESP_BLE_MESH_PROV_GATT);
    s_provisioning_pending = error != ESP_OK;
    ESP_LOGI(TAG, "Mesh PB-ADV resumed after direct BLE disconnect result=%s", esp_err_to_name(error));
}

void od2_ble_mesh_tick(uint32_t now_ms)
{
    if (!s_initialized) {
        return;
    }
    (void)sys_notify_process_next(SYS_NOTIFY_COMPONENT_MESH, 0U);
    service_gear_broadcast(now_ms);
    service_mesh_reset();
    portENTER_CRITICAL(&s_reset_lock);
    const bool direct_connected = s_direct_connection_active;
    portEXIT_CRITICAL(&s_reset_lock);
    if (direct_connected) {
        return;
    }
    if (!s_provisioning_pending || esp_ble_mesh_node_is_provisioned()) {
        return;
    }
    if (s_provisioning_due_ms != 0U) {
        if ((int32_t)(now_ms - s_provisioning_due_ms) < 0) {
            return;
        }
    } else if (now_ms - s_last_prov_retry_ms < MESH_PROVISION_RETRY_MS) {
        return;
    }
    s_last_prov_retry_ms = now_ms;
    s_provisioning_due_ms = 0U;
    const esp_err_t error = esp_ble_mesh_node_prov_enable(ESP_BLE_MESH_PROV_ADV | ESP_BLE_MESH_PROV_GATT);
    s_provisioning_pending = error != ESP_OK;
    if (error != ESP_OK) {
        ESP_LOGW(TAG, "Mesh provisioning retry failed");
    } else {
        ESP_LOGI(TAG, "Mesh provisioning enabled after reset");
    }
}
#endif
