/**
 * @file od2_ble_internal.h
 * @brief BLE 直连、协议和 Mesh 子模块的内部接口。
 */
#ifndef OD2_BLE_INTERNAL_H
#define OD2_BLE_INTERNAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "od2_status.h"

#include "od2_ble_host.h"
od2_status_t od2_ble_protocol_start(void);
void         od2_ble_protocol_stop(void);
void         od2_ble_protocol_request_state(void);
od2_status_t od2_ble_protocol_submit_frame(const uint8_t *frame, size_t length);
od2_status_t od2_ble_protocol_encode_identity(uint8_t *bytes, size_t capacity, size_t *length);
od2_status_t od2_ble_mesh_start(void);
void         od2_ble_mesh_stop(void);
/** 直连占用唯一 GATT 连接时暂停未配网 PB-ADV，避免与通知并发触发控制器断言。 */
void         od2_ble_mesh_set_direct_connection(bool connected);
od2_status_t od2_ble_mesh_request_reset(void);
uint32_t     od2_ble_mesh_take_reset_success(void);
void         od2_ble_mesh_tick(uint32_t now_ms);
#endif /* !OD2_BLE_INTERNAL_H */
