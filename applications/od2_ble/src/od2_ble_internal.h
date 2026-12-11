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
/** 临界区保护阶段与代次，协议任务推进通知，Host 执行断线和删除。 */
typedef enum {
    OD2_BLE_UNPAIR_IDLE,
    OD2_BLE_UNPAIR_PREPARING,
    OD2_BLE_UNPAIR_READY,
    OD2_BLE_UNPAIR_WAITING_ACK,
    OD2_BLE_UNPAIR_CLEARING,
} od2_ble_unpair_phase_t;
/** 原子读取阶段与可选代次输出，generation 可为 NULL。 */
od2_ble_unpair_phase_t od2_ble_unpair_phase(uint32_t *generation);
/** 单次通知入队后将进入等待 ACK；准备失败可重复投递同一 Host 事件。 */
void od2_ble_unpair_notification_sent(uint32_t generation);
/** 仅协议任务投递 Host 维护事件，用于准备广播和断线删除重试。 */
void od2_ble_unpair_kick(uint32_t generation);
void od2_ble_unpair_acknowledge(uint32_t generation);
/** MTU 尚不足以发送时保留本轮状态，由协议任务稍后重试。 */
void od2_ble_unpair_defer(uint32_t generation);
/** 通知失败或 ACK 超时恢复广播并保留两端密钥。 */
void od2_ble_unpair_cancel(uint32_t generation);
/** 由手控器原子消费一次本地密钥删除成功提示。 */
uint32_t od2_ble_take_unpair_success(void);
/** Host 维护事件同时处理准备、超时恢复和资源统计。 */
void od2_ble_log_host_resources(void);
/** 协议任务按截止时间触发已加密连接的 MTU 重试。 */
void od2_ble_mtu_poll(uint32_t now_ms);
const char *od2_ble_device_name(void);

esp_err_t od2_ble_mesh_start(void);
void od2_ble_mesh_stop(void);
esp_err_t od2_ble_mesh_reset_node(void);
void od2_ble_mesh_tick(uint32_t now_ms);

bool od2_ble_ota_active(void);

#endif /* OD2_BLE_INTERNAL_H */
