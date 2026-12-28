/** @file ble_direct_state_codec.h @brief BLE 状态值投影与 Native/Legacy 增量编码。 */
#pragma once

#include "app_observation.h"
#include "cJSON.h"
#include "desk_ble_message.h"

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

cJSON *ble_direct_state_build_json(const app_observation_t *observation, const app_system_snapshot_t *system);
bool   ble_direct_state_fill_native(state_native_builder_t *builder);
