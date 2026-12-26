/** @file od2_ble_state_codec.h @brief BLE 状态值投影与 Native/Legacy 增量编码。 */
#pragma once

#include "cJSON.h"
#include "desk_ble_message.h"
#include "od2_observation.h"

/** 调用方在本次编码期间持有 JSON 和 packed 数组缓冲；不拥有 TX 生命周期。 */
typedef struct state_native_builder {
    const cJSON        *current;
    const cJSON        *previous;
    desk_ble_message_t *message;
    bool                full;
    bool                changed;
    uint8_t             gear_heights[20];
    uint8_t             keyboard_positions[20];
} state_native_builder_t;

cJSON *od2_ble_state_build_json(const od2_observation_t *observation, const od2_system_snapshot_t *system);
bool   od2_ble_state_fill_native(state_native_builder_t *builder);
