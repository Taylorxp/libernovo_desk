/** @file net_ble_gatt.c @brief 固定 GATT UUID、特征权限、静态缓冲和 ATT 接入。 */
#include "net_ble_gatt.h"

#include "desk_ble_frame.h"
#include "host/ble_att.h"
#include "host/ble_gatt.h"
#include "os/os_mbuf.h"

enum {
    BLE_IDENTITY_LIMIT = 512U,
    BLE_FRAME_LIMIT    = 509U
};
/** @brief GATT 固定注册句柄及受 Host 所有的收发缓冲。 */
typedef struct gatt_context {
    const net_ble_gatt_port_t *port;
    uint16_t                   identity_handle;
    uint16_t                   request_handle;
    uint16_t                   response_handle;
    uint8_t                    identity_buffer[BLE_IDENTITY_LIMIT];
    uint8_t                    request_buffer[BLE_FRAME_LIMIT];
} gatt_context_t;

static gatt_context_t gatt_context_;

static const ble_uuid128_t service_uuid_ =
    BLE_UUID128_INIT(0x7c, 0x11, 0x4a, 0xea, 0x77, 0x00, 0x92, 0xa2, 0x0e, 0x48, 0x90, 0xd7, 0xd2, 0x66, 0x9e, 0x92);
static const ble_uuid128_t identity_uuid_ =
    BLE_UUID128_INIT(0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80, 0x6b, 0x73, 0x65, 0x64, 0x6f, 0x76, 0x6f, 0x6e);
static const ble_uuid128_t request_uuid_ =
    BLE_UUID128_INIT(0x7c, 0x67, 0x14, 0x3e, 0xfc, 0xaf, 0x0f, 0x9a, 0x0c, 0x4c, 0x98, 0x14, 0xd4, 0x3e, 0x75, 0xbe);
static const ble_uuid128_t response_uuid_ =
    BLE_UUID128_INIT(0xbf, 0xdd, 0xa5, 0x84, 0xc0, 0xda, 0x8e, 0xb4, 0xae, 0x4c, 0x07, 0x04, 0x99, 0xe6, 0xa6, 0xb0);

/* 读取身份特征，协议编码失败时返回 ATT 错误。 */
static int
identity_access(uint16_t connection, uint16_t attribute, struct ble_gatt_access_ctxt *context, void *argument)
{
    (void)attribute;
    (void)argument;
    if (!gatt_context_.port->connection_matches(connection) || context->op != BLE_GATT_ACCESS_OP_READ_CHR) {
        return BLE_ATT_ERR_READ_NOT_PERMITTED;
    }
    size_t length = 0U;
    if (gatt_context_.port->identity(gatt_context_.identity_buffer, sizeof(gatt_context_.identity_buffer), &length) !=
            APP_OK ||
        context->offset > length ||
        os_mbuf_append(context->om, gatt_context_.identity_buffer + context->offset, length - context->offset) != 0) {
        return BLE_ATT_ERR_UNLIKELY;
    }
    return 0;
}

/* 写入特征只复制完整分片到协议队列，不解析协议。 */
static int request_access(uint16_t connection, uint16_t attribute, struct ble_gatt_access_ctxt *context, void *argument)
{
    (void)attribute;
    (void)argument;
    if (!gatt_context_.port->connection_matches(connection) || !gatt_context_.port->subscribed() ||
        context->op != BLE_GATT_ACCESS_OP_WRITE_CHR) {
        return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
    }
    const uint16_t mtu = gatt_context_.port->mtu(connection);
    if (mtu < DESK_BLE_ATT_MTU_MIN_BYTES) {
        return BLE_ATT_ERR_INSUFFICIENT_RES;
    }
    const uint16_t length = OS_MBUF_PKTLEN(context->om);
    if (length == 0U || length > sizeof(gatt_context_.request_buffer) ||
        os_mbuf_copydata(context->om, 0, length, gatt_context_.request_buffer) != 0) {
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }
    return gatt_context_.port->receive(gatt_context_.request_buffer, length) == APP_OK ? 0
                                                                                       : BLE_ATT_ERR_INSUFFICIENT_RES;
}

static const struct ble_gatt_svc_def services_[] = {
    {
     .type = BLE_GATT_SVC_TYPE_PRIMARY,
     .uuid = &service_uuid_.u,
     .characteristics =
            (struct ble_gatt_chr_def[]){
                {
                    .uuid       = &identity_uuid_.u,
                    .access_cb  = identity_access,
                    .flags      = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC,
                    .val_handle = &gatt_context_.identity_handle,
                },
                {
                    .uuid       = &request_uuid_.u,
                    .access_cb  = request_access,
                    .flags      = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_ENC,
                    .val_handle = &gatt_context_.request_handle,
                },
                {
                    .uuid       = &response_uuid_.u,
                    .access_cb  = request_access,
                    .flags      = BLE_GATT_CHR_F_NOTIFY | BLE_GATT_CHR_F_NOTIFY_INDICATE_ENC,
                    .val_handle = &gatt_context_.response_handle,
                },
                { 0 },
            }, },
    { 0 },
};

bool net_ble_gatt_register(const net_ble_gatt_port_t *port)
{
    if (!port || !port->connection_matches || !port->subscribed || !port->mtu || !port->identity || !port->receive ||
        (gatt_context_.port && gatt_context_.port != port))
        return false;
    gatt_context_.port = port;
    return ble_gatts_count_cfg(services_) == 0 && ble_gatts_add_svcs(services_) == 0;
}

const ble_uuid128_t *net_ble_gatt_service_uuid(void)
{
    return &service_uuid_;
}

uint16_t net_ble_gatt_response_handle(void)
{
    return gatt_context_.response_handle;
}
