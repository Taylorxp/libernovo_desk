/**
 * @file desk_ble_identity.h
 * @brief 桌面 BLE DeviceIdentity 的有界 Protobuf 解码与校验接口。
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DESK_BLE_IDENTITY_MAX_BYTES         512U
#define DESK_BLE_IDENTITY_PROTOCOL_MAJOR    1U
#define DESK_BLE_IDENTITY_MAX_MESSAGE_BYTES 8192U
#define DESK_BLE_IDENTITY_MINIMUM_ATT_MTU   512U
#define DESK_BLE_IDENTITY_MAX_STRING_BYTES  64U
#define DESK_BLE_IDENTITY_MAX_CAPABILITIES  17U
#define DESK_BLE_IDENTITY_EXPECTED_MODEL    "liber_od2"
#define DESK_BLE_IDENTITY_HARDWARE_REVISION "OD2_KEYBOARD"
#define DESK_BLE_IDENTITY_DEVICE_ID_FORMAT  DESK_BLE_IDENTITY_EXPECTED_MODEL "_%02X%02X%02X%02X%02X%02X"

typedef enum desk_ble_identity_capability {
    DESK_BLE_IDENTITY_CAPABILITY_DESK_HEIGHT           = 1U,
    DESK_BLE_IDENTITY_CAPABILITY_KEYBOARD_POSITION     = 2U,
    DESK_BLE_IDENTITY_CAPABILITY_KEYBOARD_MOTION       = 3U,
    DESK_BLE_IDENTITY_CAPABILITY_KEYBOARD_FOLLOW       = 4U,
    DESK_BLE_IDENTITY_CAPABILITY_STEPPER_PARAMETERS    = 5U,
    DESK_BLE_IDENTITY_CAPABILITY_STEPPER_RELATIVE_MOVE = 6U,
    DESK_BLE_IDENTITY_CAPABILITY_STEPPER_SAFETY        = 7U,
    DESK_BLE_IDENTITY_CAPABILITY_MEMORY_SAVE           = 8U,
    DESK_BLE_IDENTITY_CAPABILITY_MEMORY_RUN            = 9U,
    DESK_BLE_IDENTITY_CAPABILITY_GEAR_RUN              = 10U,
    DESK_BLE_IDENTITY_CAPABILITY_FAN                   = 11U,
    DESK_BLE_IDENTITY_CAPABILITY_AMBIENT_LIGHT         = 12U,
    DESK_BLE_IDENTITY_CAPABILITY_WELCOME_LIGHT         = 13U,
    DESK_BLE_IDENTITY_CAPABILITY_PERFUME               = 14U,
    DESK_BLE_IDENTITY_CAPABILITY_OCCUPANCY             = 15U,
    DESK_BLE_IDENTITY_CAPABILITY_DIAGNOSTICS           = 16U,
    DESK_BLE_IDENTITY_CAPABILITY_FIRMWARE_UPDATE       = 17U,
} desk_ble_identity_capability_t;

typedef struct desk_ble_identity {
    uint32_t protocol_major;
    uint32_t protocol_minor;
    char     device_id[DESK_BLE_IDENTITY_MAX_STRING_BYTES + 1U];
    size_t   device_id_size;
    char     model[DESK_BLE_IDENTITY_MAX_STRING_BYTES + 1U];
    size_t   model_size;
    char     firmware_version[DESK_BLE_IDENTITY_MAX_STRING_BYTES + 1U];
    size_t   firmware_version_size;
    char     hardware_revision[DESK_BLE_IDENTITY_MAX_STRING_BYTES + 1U];
    size_t   hardware_revision_size;
    uint32_t capabilities[DESK_BLE_IDENTITY_MAX_CAPABILITIES];
    size_t   capability_count;
    char     boot_id[DESK_BLE_IDENTITY_MAX_STRING_BYTES + 1U];
    size_t   boot_id_size;
    uint32_t max_message_bytes;
    uint32_t minimum_att_mtu;
} desk_ble_identity_t;

/** @brief 解码并校验一个 DeviceIdentity，成功后输出不依赖输入缓冲的身份副本。 */
bool desk_ble_identity_decode(const uint8_t *bytes, size_t size, desk_ble_identity_t *identity);
/** @brief 判断已校验身份是否声明了指定的已知能力。 */
bool desk_ble_identity_has_capability(const desk_ble_identity_t *identity, uint32_t capability);

#ifdef __cplusplus
}
#endif
