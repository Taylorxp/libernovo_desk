/** @file ble_direct_legacy_command.c @brief 固定字段优先级、兼容键、动作与回执映射。 */
#include "ble_direct_legacy_command.h"

#include <stdio.h>
#include <string.h>

#include "app_log.h"
#include "app_product_limits.h"
#include "desk_ble_legacy.h"

static const char *const TAG = "ble_access_proto";

/* 严格解析桌面运动字符串，未知值不得降级为停止或运动命令。 */
static bool parse_desk_motion(const char *text, app_command_type_t *type)
{
    if (text == NULL || type == NULL) {
        return false;
    }
    if (strcmp(text, "up") == 0) {
        *type = APP_CMD_DESK_UP;
    } else if (strcmp(text, "down") == 0) {
        *type = APP_CMD_DESK_DOWN;
    } else if (strcmp(text, "stop") == 0) {
        *type = APP_CMD_DESK_STOP;
    } else if (strcmp(text, "emergency_stop") == 0) {
        *type = APP_CMD_DESK_EMERGENCY_STOP;
    } else {
        return false;
    }
    return true;
}

/* 严格解析小桌板运动字符串，并将 zero 直接映射为物理回零。 */
static bool
parse_keyboard_motion(const char *text, app_command_type_t *type, float *target_mm, const ble_direct_legacy_io_t *io)
{
    if (text == NULL || type == NULL || target_mm == NULL) {
        return false;
    }
    if (strcmp(text, "forward") == 0) {
        *type      = APP_CMD_KEYBOARD_POSITION;
        *target_mm = io->keyboard_max_mm();
    } else if (strcmp(text, "reverse") == 0) {
        *type      = APP_CMD_KEYBOARD_POSITION;
        *target_mm = 1.0F;
    } else if (strcmp(text, "stop") == 0) {
        *type = APP_CMD_KEYBOARD_STOP;
    } else if (strcmp(text, "emergency_stop") == 0) {
        *type = APP_CMD_KEYBOARD_EMERGENCY_STOP;
    } else if (strcmp(text, "zero") == 0) {
        *type = APP_CMD_KEYBOARD_HOME;
    } else {
        return false;
    }
    return true;
}

/* 解析当前产品支持的 LegacyObject 字段并发布统一命令。 */
bool ble_direct_legacy_dispatch(const desk_ble_message_t *message, const ble_direct_legacy_io_t *io)
{
    desk_ble_legacy_input_t input = {
        .bytes = message->legacy_object.data,
        .size  = message->legacy_object.size,
    };
    cJSON *root = NULL;
    if (!desk_ble_legacy_decode(&input, &root) || !cJSON_IsObject(root)) {
        cJSON_Delete(root);
        return false;
    }
    char         request_id[65];
    const size_t request_length =
        message->request_id.size < sizeof(request_id) - 1U ? message->request_id.size : sizeof(request_id) - 1U;
    memcpy(request_id, message->request_id.data, request_length);
    request_id[request_length]   = '\0';
    char         action_id[65]   = { 0 };
    const cJSON *action_id_field = cJSON_GetObjectItemCaseSensitive(root, "action_id");
    if (cJSON_IsString(action_id_field) && strlen(action_id_field->valuestring) < sizeof(action_id)) {
        (void)snprintf(action_id, sizeof(action_id), "%s", action_id_field->valuestring);
    } else if (cJSON_IsString(action_id_field)) {
        APP_LOGW(TAG, "BLE action_id too long request_id=%s", request_id);
    }
    const cJSON *height         = cJSON_GetObjectItemCaseSensitive(root, "desk_height_mm");
    const cJSON *desk_motion    = cJSON_GetObjectItemCaseSensitive(root, "desk_motion");
    const cJSON *keyboard_pos   = cJSON_GetObjectItemCaseSensitive(root, "keyboard_position_mm");
    const cJSON *keyboard_speed = cJSON_GetObjectItemCaseSensitive(root, DESK_BLE_FIELD_KEYBOARD_SPEED_RPM);
    if (!cJSON_IsNumber(keyboard_speed)) {
        keyboard_speed = cJSON_GetObjectItemCaseSensitive(root, DESK_BLE_FIELD_KEYBOARD_LEGACY_SPEED_RPM);
    }
    const cJSON *keyboard_motion = cJSON_GetObjectItemCaseSensitive(root, "keyboard_motion");
    const cJSON *keyboard_acceleration =
        cJSON_GetObjectItemCaseSensitive(root, "keyboard_stepper_acceleration_ms_per_rpm");
    const cJSON *keyboard_stall_current =
        cJSON_GetObjectItemCaseSensitive(root, DESK_BLE_FIELD_KEYBOARD_STALL_CURRENT_RAW);
    const cJSON *keyboard_stall_level   = cJSON_GetObjectItemCaseSensitive(root, DESK_BLE_FIELD_KEYBOARD_STALL_LEVEL);
    const cJSON *keyboard_clear_fault   = cJSON_GetObjectItemCaseSensitive(root, "keyboard_stepper_clear_fault");
    const cJSON *follow_start           = cJSON_GetObjectItemCaseSensitive(root, "keyboard_follow_start");
    const cJSON *follow_legacy          = cJSON_GetObjectItemCaseSensitive(root, "keyboard_follow_mode");
    const cJSON *follow_enabled         = cJSON_GetObjectItemCaseSensitive(root, "keyboard_follow_enabled");
    const cJSON *follow_height_delta    = cJSON_GetObjectItemCaseSensitive(root, "keyboard_follow_height_delta_mm");
    const cJSON *follow_safe_distance   = cJSON_GetObjectItemCaseSensitive(root, "keyboard_follow_safe_distance_mm");
    const cJSON *desk_emergency         = cJSON_GetObjectItemCaseSensitive(root, "desk_emergency_stop");
    const cJSON *desk_memory_run        = cJSON_GetObjectItemCaseSensitive(root, "desk_memory_run");
    const cJSON *desk_memory_save       = cJSON_GetObjectItemCaseSensitive(root, "desk_memory_save");
    const cJSON *desk_speed_limit       = cJSON_GetObjectItemCaseSensitive(root, "desk_speed_limit");
    const cJSON *desk_run_speed         = cJSON_GetObjectItemCaseSensitive(root, "desk_run_speed");
    const cJSON *gear_run               = cJSON_GetObjectItemCaseSensitive(root, "gear_run");
    const cJSON *gear_request_id        = cJSON_GetObjectItemCaseSensitive(root, "gear_request_id");
    const cJSON *gear_cancel_request_id = cJSON_GetObjectItemCaseSensitive(root, "gear_cancel_request_id");
    const cJSON *gear                   = cJSON_GetObjectItemCaseSensitive(root, "gear");
    const cJSON *action                 = cJSON_GetObjectItemCaseSensitive(root, "action");
    app_status_t result                 = APP_ERR_NOT_SUPPORTED;
    if (cJSON_IsString(keyboard_motion) && strcmp(keyboard_motion->valuestring, "query") == 0) {
        io->reply(request_id, 1U, "");
        io->request_state();
        cJSON_Delete(root);
        return true;
    }
    if (cJSON_IsNumber(height)) {
        const direct_command_request_t command = {
            .type       = APP_CMD_DESK_HEIGHT,
            .request_id = request_id,
            .action_id  = action_id[0] != '\0' ? action_id : NULL,
            .int_value  = (int32_t)height->valuedouble,
        };
        result = io->submit(&command);
    } else if (cJSON_IsString(desk_motion)) {
        app_command_type_t type;
        if (parse_desk_motion(desk_motion->valuestring, &type)) {
            const direct_command_request_t command = {
                .type       = type,
                .request_id = request_id,
                .action_id  = action_id[0] != '\0' ? action_id : NULL,
                .bool_value = true,
            };
            result = io->submit(&command);
        }
    } else if (cJSON_IsNumber(keyboard_pos)) {
        const direct_command_request_t command = {
            .type        = APP_CMD_KEYBOARD_POSITION,
            .request_id  = request_id,
            .action_id   = action_id[0] != '\0' ? action_id : NULL,
            .float_value = (float)keyboard_pos->valuedouble,
            .bool_value  = false,
        };
        result = io->submit(&command);
    } else if (cJSON_IsNumber(keyboard_speed)) {
        const direct_command_request_t command = {
            .type       = APP_CMD_KEYBOARD_SPEED,
            .request_id = request_id,
            .action_id  = action_id[0] != '\0' ? action_id : NULL,
            .int_value  = (int32_t)keyboard_speed->valuedouble,
        };
        result = io->submit(&command);
    } else if (cJSON_IsNumber(keyboard_acceleration)) {
        const direct_command_request_t command = {
            .type       = APP_CMD_KEYBOARD_ACCELERATION,
            .request_id = request_id,
            .action_id  = action_id[0] != '\0' ? action_id : NULL,
            .int_value  = (int32_t)keyboard_acceleration->valuedouble,
        };
        result = io->submit(&command);
    } else if (cJSON_IsNumber(keyboard_stall_current)) {
        const direct_command_request_t command = {
            .type       = APP_CMD_KEYBOARD_SPEED_LOOP_STALL_CURRENT,
            .request_id = request_id,
            .action_id  = action_id[0] != '\0' ? action_id : NULL,
            .int_value  = (int32_t)keyboard_stall_current->valuedouble,
        };
        result = io->submit(&command);
    } else if (cJSON_IsNumber(keyboard_stall_level)) {
        /* 档位与 raw 阈值同帧出现时保留 raw 优先级，兼容旧上位机回写状态字段。 */
        const direct_command_request_t command = {
            .type       = APP_CMD_KEYBOARD_STALL_LEVEL,
            .request_id = request_id,
            .action_id  = action_id[0] != '\0' ? action_id : NULL,
            .int_value  = (int32_t)keyboard_stall_level->valuedouble,
        };
        result = io->submit(&command);
    } else if (cJSON_IsNumber(follow_safe_distance)) {
        const direct_command_request_t command = {
            .type       = APP_CMD_FOLLOW_SAFE_DISTANCE,
            .request_id = request_id,
            .action_id  = action_id[0] != '\0' ? action_id : NULL,
            .int_value  = (int32_t)follow_safe_distance->valuedouble,
        };
        result = io->submit(&command);
    } else if (cJSON_IsNumber(follow_height_delta)) {
        const direct_command_request_t command = {
            .type       = APP_CMD_FOLLOW_HEIGHT_DELTA,
            .request_id = request_id,
            .action_id  = action_id[0] != '\0' ? action_id : NULL,
            .int_value  = (int32_t)follow_height_delta->valuedouble,
        };
        result = io->submit(&command);
    } else if (cJSON_IsTrue(keyboard_clear_fault)) {
        const direct_command_request_t command = {
            .type       = APP_CMD_KEYBOARD_CLEAR_FAULT,
            .request_id = request_id,
            .action_id  = action_id[0] != '\0' ? action_id : NULL,
        };
        result = io->submit(&command);
    } else if (cJSON_IsString(keyboard_motion)) {
        app_command_type_t type;
        float              target_mm = 0.0F;
        if (parse_keyboard_motion(keyboard_motion->valuestring, &type, &target_mm, io)) {
            const direct_command_request_t command = {
                .type        = type,
                .request_id  = request_id,
                .action_id   = action_id[0] != '\0' ? action_id : NULL,
                .float_value = target_mm,
            };
            result = io->submit(&command);
        }
    } else if (cJSON_IsBool(follow_enabled) || cJSON_IsBool(follow_legacy) || cJSON_IsTrue(follow_start)) {
        const direct_command_request_t command = {
            .type       = APP_CMD_FOLLOW_SET,
            .request_id = request_id,
            .action_id  = action_id[0] != '\0' ? action_id : NULL,
            .bool_value = cJSON_IsBool(follow_enabled)
                              ? cJSON_IsTrue(follow_enabled)
                              : (cJSON_IsBool(follow_legacy) ? cJSON_IsTrue(follow_legacy) : true),
        };
        result = io->submit(&command);
    } else if (cJSON_IsBool(desk_emergency) && cJSON_IsTrue(desk_emergency)) {
        const direct_command_request_t command = {
            .type       = APP_CMD_DESK_EMERGENCY_STOP,
            .request_id = request_id,
            .action_id  = action_id[0] != '\0' ? action_id : NULL,
        };
        result = io->submit(&command);
    } else if (cJSON_IsNumber(desk_memory_run)) {
        const direct_command_request_t command = {
            .type       = APP_CMD_DESK_MEMORY_RUN,
            .request_id = request_id,
            .action_id  = action_id[0] != '\0' ? action_id : NULL,
            .int_value  = (int32_t)desk_memory_run->valuedouble,
        };
        result = io->submit(&command);
    } else if (cJSON_IsNumber(desk_memory_save)) {
        const direct_command_request_t command = {
            .type       = APP_CMD_DESK_MEMORY_SAVE,
            .request_id = request_id,
            .action_id  = action_id[0] != '\0' ? action_id : NULL,
            .int_value  = (int32_t)desk_memory_save->valuedouble,
        };
        result = io->submit(&command);
    } else if (cJSON_IsNumber(desk_speed_limit)) {
        const direct_command_request_t command = {
            .type       = APP_CMD_DESK_SPEED_LIMIT,
            .request_id = request_id,
            .action_id  = action_id[0] != '\0' ? action_id : NULL,
            .int_value  = (int32_t)desk_speed_limit->valuedouble,
        };
        result = io->submit(&command);
    } else if (cJSON_IsNumber(desk_run_speed)) {
        const direct_command_request_t command = {
            .type       = APP_CMD_DESK_RUN_SPEED,
            .request_id = request_id,
            .action_id  = action_id[0] != '\0' ? action_id : NULL,
            .int_value  = (int32_t)desk_run_speed->valuedouble,
        };
        result = io->submit(&command);
    } else if (cJSON_IsNumber(gear_run)) {
        const direct_command_request_t command = {
            .type       = APP_CMD_DESK_GEAR_RUN,
            .request_id = request_id,
            .action_id  = cJSON_IsString(gear_request_id) ? gear_request_id->valuestring : NULL,
            .int_value  = (int32_t)gear_run->valuedouble,
        };
        result = io->submit(&command);
    } else if (cJSON_IsString(gear_cancel_request_id)) {
        const direct_command_request_t command = {
            .type       = APP_CMD_DESK_GEAR_CANCEL,
            .request_id = request_id,
            .action_id  = gear_cancel_request_id->valuestring,
        };
        result = io->submit(&command);
    } else if (cJSON_IsString(action) && strcmp(action->valuestring, "save") == 0 && cJSON_IsNumber(gear)) {
        const direct_command_request_t command = {
            .type       = APP_CMD_DESK_GEAR_SAVE,
            .request_id = request_id,
            .action_id  = action_id[0] != '\0' ? action_id : NULL,
            .int_value  = (int32_t)gear->valuedouble,
        };
        result = io->submit(&command);
    }
    cJSON_Delete(root);
    if (result != APP_OK) {
        APP_LOGW(TAG, "Unsupported BLE command request_id=%s", request_id);
        io->reply(request_id, 4U, "UNSUPPORTED_FIELD");
        return true;
    }
    return true;
}
