/**
 * @file od2_ble_internal.h
 * @brief BLE 直连、协议和 Mesh 子模块的内部接口。
 */
#ifndef OD2_BLE_INTERNAL_H
#define OD2_BLE_INTERNAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

esp_err_t od2_ble_protocol_start(void);
void od2_ble_protocol_stop(void);
esp_err_t od2_ble_protocol_submit_frame(const uint8_t *frame, size_t length);
esp_err_t od2_ble_protocol_encode_identity(uint8_t *bytes, size_t capacity, size_t *length);
esp_err_t od2_ble_notify(const uint8_t *bytes, size_t length);
uint16_t od2_ble_negotiated_mtu(void);
bool od2_ble_can_notify(void);
const char *od2_ble_device_name(void);

esp_err_t od2_ble_mesh_start(void);
void od2_ble_mesh_stop(void);
esp_err_t od2_ble_mesh_reset_node(void);
void od2_ble_mesh_tick(uint32_t now_ms);

bool od2_ble_ota_active(void);

#endif /* OD2_BLE_INTERNAL_H */
