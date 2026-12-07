/**
 * @file od2_ble_mesh.c
 * @brief 在统一 NimBLE Host 上运行 BLE Mesh Node 与档位 Vendor Model。
 */
#include "od2_ble_internal.h"

#include <stdbool.h>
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

esp_err_t od2_ble_mesh_reset_node(void)
{
    return ESP_ERR_NOT_SUPPORTED;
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
#define MESH_NOTIFY_QUEUE_LENGTH 4U

typedef struct mesh_recent_entry {
    uint16_t source;
    uint32_t tid;
} mesh_recent_entry_t;

static const char *TAG = "od2_mesh";
static bool s_initialized;
static uint8_t s_uuid[16] = { 0x32U, 0x10U };
static mesh_recent_entry_t s_recent[MESH_RECENT_COUNT];
static uint8_t s_recent_next;
static uint32_t s_tx_tid;
static uint32_t s_last_prov_retry_ms;
static bool s_provisioning_pending;
static StaticQueue_t s_notify_queue_control;
static uint8_t s_notify_queue_storage[MESH_NOTIFY_QUEUE_LENGTH * sizeof(sys_notify_message_t)];
static QueueHandle_t s_notify_queue;
static bool s_notify_bound;
static bool s_notify_subscribed;

static esp_ble_mesh_cfg_srv_t s_config_server = {
    .net_transmit = ESP_BLE_MESH_TRANSMIT(2, 20),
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
    if (context != NULL && ble_mesh_gear_encode(BLE_MESH_GEAR_PACKET_STATUS, tid, gear, payload, sizeof(payload))) {
        (void)esp_ble_mesh_server_model_send_msg(&s_vendor_models[0], context, MESH_STATUS_OPCODE,
                                                  sizeof(payload), payload);
    }
}

/* 将本机档位变化以 SET 消息广播到同一 Mesh 网络。 */
static void gear_event_callback(const sys_notify_event_t *event, void *context)
{
    (void)context;
    if (event == NULL || event->payload == NULL || event->payload_length != sizeof(od2_mesh_gear_event_t) ||
        !s_initialized ||
        !esp_ble_mesh_node_is_provisioned() ||
        s_vendor_models[0].keys[0] == ESP_BLE_MESH_KEY_UNUSED) {
        return;
    }
    const od2_mesh_gear_event_t *gear_event = event->payload;
    uint8_t encoded[BLE_MESH_GEAR_PAYLOAD_LEN];
    if (++s_tx_tid == 0U) {
        ++s_tx_tid;
    }
    if (!ble_mesh_gear_encode(BLE_MESH_GEAR_PACKET_SET, s_tx_tid, gear_event->gear,
                              encoded, sizeof(encoded))) {
        return;
    }
    esp_ble_mesh_msg_ctx_t send_context = {
        .net_idx = ESP_BLE_MESH_KEY_PRIMARY,
        .app_idx = s_vendor_models[0].keys[0],
        .addr = 0xFFFFU,
        .send_ttl = 3U,
    };
    const esp_err_t error = esp_ble_mesh_server_model_send_msg(
        &s_vendor_models[0], &send_context, MESH_SET_OPCODE, sizeof(encoded), encoded);
    if (error != ESP_OK) {
        ESP_LOGW(TAG, "Mesh gear broadcast failed gear=%u error=%s",
                 (unsigned)gear_event->gear, esp_err_to_name(error));
    }
}

/* 处理 Vendor Model 下行档位命令。 */
static void model_callback(esp_ble_mesh_model_cb_event_t event, esp_ble_mesh_model_cb_param_t *param)
{
    if (event != ESP_BLE_MESH_MODEL_OPERATION_EVT || param == NULL ||
        param->model_operation.ctx == NULL || param->model_operation.ctx->addr == 0U ||
        is_local_source(param->model_operation.ctx->addr)) {
        return;
    }
    ble_mesh_gear_packet_t packet = { 0 };
    if (!ble_mesh_gear_decode(param->model_operation.msg, param->model_operation.length, &packet) ||
        packet.kind != BLE_MESH_GEAR_PACKET_SET) {
        return;
    }
    if (!accept_tid(param->model_operation.ctx->addr, packet.tid)) {
        send_status(param->model_operation.ctx, packet.tid, packet.gear);
        return;
    }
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
    if (sys_notify_publish(&publish) == SYS_NOTIFY_RESULT_OK) {
        send_status(param->model_operation.ctx, packet.tid, packet.gear);
    }
}

/* 配网事件仅记录状态，不阻塞协议栈回调。 */
static void prov_callback(esp_ble_mesh_prov_cb_event_t event, esp_ble_mesh_prov_cb_param_t *param)
{
    (void)param;
    if (event == ESP_BLE_MESH_NODE_PROV_COMPLETE_EVT) {
        s_provisioning_pending = false;
        od2_supervisor_record(OD2_COMPONENT_MESH, ESP_OK);
        ESP_LOGI(TAG, "Mesh provisioning complete");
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

esp_err_t od2_ble_mesh_start(void)
{
    if (s_initialized) {
        return ESP_OK;
    }
    uint8_t mac[6];
    if (esp_read_mac(mac, ESP_MAC_BT) != ESP_OK) {
        return ESP_FAIL;
    }
    memcpy(&s_uuid[2], mac, sizeof(mac));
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
    if (esp_ble_mesh_set_unprovisioned_device_name(od2_ble_device_name()) != ESP_OK) {
        ESP_LOGW(TAG, "Mesh device name setup failed");
    }
    s_initialized = true;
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
    s_provisioning_pending = false;
    release_notify_resources();
}

esp_err_t od2_ble_mesh_reset_node(void)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    return esp_ble_mesh_node_local_reset();
}

void od2_ble_mesh_tick(uint32_t now_ms)
{
    if (!s_initialized) {
        return;
    }
    (void)sys_notify_process_next(SYS_NOTIFY_COMPONENT_MESH, 0U);
    if (!s_provisioning_pending ||
        esp_ble_mesh_node_is_provisioned() ||
        now_ms - s_last_prov_retry_ms < MESH_PROVISION_RETRY_MS) {
        return;
    }
    s_last_prov_retry_ms = now_ms;
    const esp_err_t error = esp_ble_mesh_node_prov_enable(ESP_BLE_MESH_PROV_ADV | ESP_BLE_MESH_PROV_GATT);
    s_provisioning_pending = error != ESP_OK;
    if (error != ESP_OK) {
        ESP_LOGW(TAG, "Mesh provisioning retry failed");
    }
}
#endif
