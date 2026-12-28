/** @file mesh_port_esp_idf.c @brief OD2 单元素 Mesh 节点的 ESP-IDF 适配，仅转换原生事件/帧。 */
#include "mesh_port.h"
#if CONFIG_APP_ENABLE_BLE_MESH
#include "esp_ble_mesh_common_api.h"
#include "esp_ble_mesh_config_model_api.h"
#include "esp_ble_mesh_local_data_operation_api.h"
#include "esp_ble_mesh_networking_api.h"
#include "esp_ble_mesh_provisioning_api.h"
#define MESH_CID           0x02E5
#define MESH_MODEL_ID      0x0001
#define MESH_SET_OPCODE    ESP_BLE_MESH_MODEL_OP_3(0x00, MESH_CID)
#define MESH_STATUS_OPCODE ESP_BLE_MESH_MODEL_OP_3(0x01, MESH_CID)
/** @brief ESP-IDF 原生组成描述图；各固定数组地址与元素数保持稳定。 */
typedef struct mesh_composition_context {
    esp_ble_mesh_cfg_srv_t  config_server;
    esp_ble_mesh_model_t    root_models[1];
    esp_ble_mesh_model_op_t vendor_ops[2];
    esp_ble_mesh_model_t    vendor_models[1];
    esp_ble_mesh_elem_t     elements[1];
    esp_ble_mesh_comp_t     composition;
} mesh_composition_context_t;

static mesh_composition_context_t mesh_composition_ = {
    .config_server = {
    /* 档位由应用层重发，网络层单发以降低 Mesh 空口占用并让出控制器活动。 */
    .net_transmit     = ESP_BLE_MESH_TRANSMIT(0, 20),
    .relay            = ESP_BLE_MESH_RELAY_DISABLED,
    .relay_retransmit = ESP_BLE_MESH_TRANSMIT(2, 20),
    .beacon           = ESP_BLE_MESH_BEACON_ENABLED,
    .gatt_proxy       = ESP_BLE_MESH_GATT_PROXY_ENABLED,
    .friend_state     = ESP_BLE_MESH_FRIEND_NOT_SUPPORTED,
    .default_ttl      = 7,
},
    .root_models = { ESP_BLE_MESH_MODEL_CFG_SRV(&mesh_composition_.config_server) },
    .vendor_ops = {
    ESP_BLE_MESH_MODEL_OP(MESH_SET_OPCODE, MESH_PORT_SET_MIN_LENGTH),
    ESP_BLE_MESH_MODEL_OP_END,
},
    .vendor_models = {
    ESP_BLE_MESH_VENDOR_MODEL(MESH_CID, MESH_MODEL_ID, mesh_composition_.vendor_ops, NULL, NULL),
},
    .elements = {
    ESP_BLE_MESH_ELEMENT(0, mesh_composition_.root_models, mesh_composition_.vendor_models),
},
    .composition = {
    .cid           = MESH_CID,
    .element_count = 1U,
    .elements      = mesh_composition_.elements,
},
};

/** @brief SDK 配网描述以及注册回调端口。 */
typedef struct mesh_port_runtime_context {
    esp_ble_mesh_prov_t          provisioning;
    const mesh_port_callbacks_t *handlers;
} mesh_port_runtime_context_t;

static mesh_port_runtime_context_t mesh_port_runtime_;

struct mesh_port_reply_token {
    esp_ble_mesh_msg_ctx_t *ctx;
};

static void model(esp_ble_mesh_model_cb_event_t event, esp_ble_mesh_model_cb_param_t *param)
{
    if (event != ESP_BLE_MESH_MODEL_OPERATION_EVT || param == NULL)
        return;
    esp_ble_mesh_msg_ctx_t *ctx = param->model_operation.ctx;
    if (ctx == NULL || ctx->addr == 0U) {
        mesh_port_runtime_.handlers->received(NULL);
        return;
    }
    const uint16_t                own    = esp_ble_mesh_get_primary_element_address();
    const mesh_port_reply_token_t token  = { ctx };
    const mesh_port_packet_t      packet = {
             .source = ctx->addr,
             .local  = own != ESP_BLE_MESH_ADDR_UNASSIGNED && own == ctx->addr,
             .data   = param->model_operation.msg,
             .length = param->model_operation.length,
             .reply  = &token,
    };
    mesh_port_runtime_.handlers->received(&packet);
}

static void provision(esp_ble_mesh_prov_cb_event_t event, esp_ble_mesh_prov_cb_param_t *param)
{
    (void)param;
    if (event == ESP_BLE_MESH_NODE_PROV_COMPLETE_EVT)
        mesh_port_runtime_.handlers->provisioning(MESH_PORT_PROVISIONED);
    else if (event == ESP_BLE_MESH_NODE_PROV_RESET_EVT)
        mesh_port_runtime_.handlers->provisioning(MESH_PORT_RESET);
}

static void config(esp_ble_mesh_cfg_server_cb_event_t event, esp_ble_mesh_cfg_server_cb_param_t *param)
{
    (void)param;
    if (event == ESP_BLE_MESH_CFG_SERVER_STATE_CHANGE_EVT)
        mesh_port_runtime_.handlers->configured();
}

int mesh_port_start(uint8_t uuid[16], uint8_t oob[16], const mesh_port_callbacks_t *handlers)
{
    if (uuid == NULL || oob == NULL || handlers == NULL || handlers->received == NULL ||
        handlers->provisioning == NULL || handlers->configured == NULL)
        return ESP_ERR_INVALID_ARG;
    mesh_port_runtime_.handlers                    = handlers;
    mesh_port_runtime_.provisioning.uuid           = uuid;
    mesh_port_runtime_.provisioning.oob_type       = 1U;
    mesh_port_runtime_.provisioning.static_val     = oob;
    mesh_port_runtime_.provisioning.static_val_len = 16U;
    int err                                        = esp_ble_mesh_register_prov_callback(provision);
    if (err == 0)
        err = esp_ble_mesh_register_config_server_callback(config);
    if (err == 0)
        err = esp_ble_mesh_register_custom_model_callback(model);
    if (err == 0)
        err = esp_ble_mesh_init(&mesh_port_runtime_.provisioning, &mesh_composition_.composition);
    return err;
}

void mesh_port_stop(void)
{
    esp_ble_mesh_deinit_param_t params = { .erase_flash = false };
    (void)esp_ble_mesh_deinit(&params);
}

bool mesh_port_provisioned(void)
{
    return esp_ble_mesh_node_is_provisioned();
}
bool mesh_port_app_key(uint16_t *index)
{
    const uint16_t key = mesh_composition_.vendor_models[0].keys[0];
    if (index == NULL || key == ESP_BLE_MESH_KEY_UNUSED)
        return false;
    *index = key;
    return true;
}
int mesh_port_set_name(const char *name)
{
    return esp_ble_mesh_set_unprovisioned_device_name(name);
}
int mesh_port_enable_provisioning(void)
{
    return esp_ble_mesh_node_prov_enable(ESP_BLE_MESH_PROV_ADV | ESP_BLE_MESH_PROV_GATT);
}
int mesh_port_pause_adv(void)
{
    return esp_ble_mesh_node_prov_disable(ESP_BLE_MESH_PROV_ADV);
}
int mesh_port_reset(void)
{
    return esp_ble_mesh_node_local_reset();
}
int mesh_port_reply(const mesh_port_packet_t *rx, uint8_t *data, size_t length)
{
    if (rx == NULL || rx->reply == NULL || data == NULL || length > UINT16_MAX)
        return ESP_ERR_INVALID_ARG;
    return esp_ble_mesh_server_model_send_msg(
        &mesh_composition_.vendor_models[0], rx->reply->ctx, MESH_STATUS_OPCODE, (uint16_t)length, data);
}
int mesh_port_broadcast(uint16_t app_index, uint8_t *data, size_t length)
{
    esp_ble_mesh_msg_ctx_t ctx = {
        .net_idx = ESP_BLE_MESH_KEY_PRIMARY, .app_idx = app_index, .addr = 0xFFFFU, .send_ttl = 3U
    };
    if (data == NULL || length > UINT16_MAX)
        return ESP_ERR_INVALID_ARG;
    return esp_ble_mesh_server_model_send_msg(
        &mesh_composition_.vendor_models[0], &ctx, MESH_SET_OPCODE, (uint16_t)length, data);
}
#endif /* CONFIG_APP_ENABLE_BLE_MESH */
