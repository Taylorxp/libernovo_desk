/** @file od2_ble_legacy_command.h @brief LegacyObject 到统一命令的映射，不拥有队列或 BLE 会话。 */
#pragma once

#include "desk_ble_message.h"
#include "od2_command_contract.h"
#include "od2_status.h"

typedef struct direct_command_request {
    od2_command_type_t type;
    const char        *request_id;
    const char        *action_id;
    int32_t            int_value;
    float              float_value;
    bool               bool_value;
} direct_command_request_t;

typedef struct od2_ble_legacy_io {
    od2_status_t (*submit)(const direct_command_request_t *request);
    void (*reply)(const char *request_id, uint32_t result, const char *error);
    void (*request_state)(void);
    float (*keyboard_max_mm)(void);
} od2_ble_legacy_io_t;

/** @brief 同步映射一个 LegacyObject，字符串借用仅在本次回调有效。 */
bool od2_ble_legacy_dispatch(const desk_ble_message_t *message, const od2_ble_legacy_io_t *io);
