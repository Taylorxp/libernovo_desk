/** @file od2_ble_gatt.h @brief Direct GATT 的私有注册、服务 UUID 与响应句柄接口。 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "host/ble_uuid.h"
#include "od2_status.h"

/** GATT 只通过 Host 会话端口判断连接、订阅和 MTU；身份、请求按原回调同步复制。 */
typedef struct od2_ble_gatt_port {
    bool (*connection_matches)(uint16_t connection);
    bool (*subscribed)(void);
    uint16_t (*mtu)(uint16_t connection);
    od2_status_t (*identity)(uint8_t *bytes, size_t capacity, size_t *length);
    od2_status_t (*receive)(const uint8_t *bytes, size_t length);
} od2_ble_gatt_port_t;

bool                 od2_ble_gatt_register(const od2_ble_gatt_port_t *port);
const ble_uuid128_t *od2_ble_gatt_service_uuid(void);
uint16_t             od2_ble_gatt_response_handle(void);
