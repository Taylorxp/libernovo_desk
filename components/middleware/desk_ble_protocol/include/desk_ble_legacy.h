/**
 * @file desk_ble_legacy.h
 * @brief 旧业务状态与命令的 Protobuf 值对象转换接口。
 */
#ifndef DESK_BLE_LEGACY_H
#define DESK_BLE_LEGACY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "cJSON.h"

/* 保留旧 App 线协议字段，应用层只引用无语义型号的常量名。 */
#define DESK_BLE_FIELD_KEYBOARD_CURRENT_MA        "keyboard_motor_bus_current_ma"
#define DESK_BLE_FIELD_KEYBOARD_IQ_CURRENT_RAW    "keyboard_motor_iq_current_raw"
#define DESK_BLE_FIELD_KEYBOARD_IQ_CURRENT_VALID  "keyboard_motor_iq_current_valid"
#define DESK_BLE_FIELD_KEYBOARD_STALL_CURRENT_RAW "keyboard_speed_loop_stall_current_raw"
#define DESK_BLE_FIELD_KEYBOARD_STALL_LEVEL       "keyboard_speed_loop_stall_level"
#define DESK_BLE_FIELD_KEYBOARD_ONLINE            "keyboard_motor_online"
#define DESK_BLE_FIELD_KEYBOARD_SPEED_RPM         "keyboard_speed_rpm"
#define DESK_BLE_FIELD_KEYBOARD_LEGACY_SPEED_RPM  "keyboard_motor_target_speed_rpm"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 有界编码输出。 */
typedef struct desk_ble_legacy_output {
    uint8_t *bytes;    /**< 调用方提供的输出缓冲。 */
    size_t   capacity; /**< 缓冲容量，单位字节。 */
    size_t   size;     /**< 成功时写入的字节数。 */
} desk_ble_legacy_output_t;

/** @brief 解码输入和复用字符串缓冲，避免递归时增长大栈帧。 */
typedef struct desk_ble_legacy_input {
    const uint8_t *bytes;        /**< 完整 LegacyObject 编码。 */
    size_t         size;         /**< 输入字节数。 */
    char           scratch[513]; /**< 短时字符串复制缓冲。 */
} desk_ble_legacy_input_t;

/** @brief 将 cJSON 对象编码为 LegacyObject；不包含 JSON 文本。 */
bool desk_ble_legacy_encode(const cJSON *object, desk_ble_legacy_output_t *output);
/** @brief 将 LegacyObject 解码为 cJSON 对象；调用方持有并释放返回对象。 */
bool desk_ble_legacy_decode(desk_ble_legacy_input_t *input, cJSON **object);

#ifdef __cplusplus
}
#endif

#endif /* !DESK_BLE_LEGACY_H */
