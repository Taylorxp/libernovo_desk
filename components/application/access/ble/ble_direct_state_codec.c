/** @file ble_direct_state_codec.c @brief 只读观察值生成稳定协议字段及 Native 全量和增量。 */
#include "ble_direct_state_codec.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "app_log.h"
#include "app_product_limits.h"
#include "desk_ble_legacy.h"

static const char *const TAG = "ble_access_proto";

static const char *desk_motion_text(const desk_snapshot_t *desk)
{
    if (desk->error_valid && desk->error_code != 0U) {
        return "emergency_stop";
    }
    return desk->moving ? "moving" : "idle";
}

/* 将小桌板快照映射为 adapter 使用的稳定运动文字。 */
static const char *keyboard_motion_text(const keyboard_service_snapshot_t *keyboard)
{
    if (keyboard->outer_limit_reached || keyboard->fault) {
        return "emergency_stop";
    }
    if (keyboard->state == APP_KEYBOARD_HOMING) {
        return "zero";
    }
    return keyboard->moving ? "forward" : "idle";
}

/* 将小桌板执行阶段映射为稳定文字。 */
static const char *keyboard_motion_phase_text(keyboard_service_motion_phase_t phase)
{
    return phase == APP_KEYBOARD_MOTION_HOMING ? "homing" : phase == APP_KEYBOARD_MOTION_MOVING ? "moving" : "stopped";
}

/* 将小桌板健康分类映射为稳定文字。 */
static const char *keyboard_health_text(keyboard_service_health_t health)
{
    return health == APP_KEYBOARD_HEALTH_HOMING_FAILED    ? "homing_failed"
           : health == APP_KEYBOARD_HEALTH_HARDWARE_FAULT ? "hardware_fault"
                                                          : "none";
}

/* 将命令终态映射为稳定文字。 */
static const char *command_outcome_text(app_command_outcome_t outcome)
{
    switch (outcome) {
    case APP_COMMAND_OUTCOME_COMPLETED:
        return "completed";
    case APP_COMMAND_OUTCOME_CANCELED_BY_STOP:
        return "canceled_by_stop";
    case APP_COMMAND_OUTCOME_SUPERSEDED:
        return "superseded";
    case APP_COMMAND_OUTCOME_REJECTED:
        return "rejected";
    case APP_COMMAND_OUTCOME_FAULTED:
        return "faulted";
    case APP_COMMAND_OUTCOME_NONE:
    default:
        return "none";
    }
}

/* 将持续随动状态映射为 adapter 可解析的稳定文字。 */
static const char *follow_status_text(follow_state_t state)
{
    switch (state) {
    case APP_FOLLOW_PRECHECK:
        return "precheck";
    case APP_FOLLOW_WAIT_DESK_ACTIVITY:
        return "waiting_desk_activity";
    case APP_FOLLOW_RETRACTING:
        return "retracting";
    case APP_FOLLOW_WAIT_DESK_STABLE:
        return "waiting_desk_stable";
    case APP_FOLLOW_EXTENDING:
        return "extending";
    case APP_FOLLOW_ACTIVE:
        return "active";
    case APP_FOLLOW_STOPPING:
        return "stopping";
    case APP_FOLLOW_FAULT:
        return "fault";
    case APP_FOLLOW_COMPLETED:
        return "completed";
    default:
        return "idle";
    }
}

/* 将档位终态映射为 adapter 可解析文字。 */
static const char *gear_action_status_text(gear_action_status_t status)
{
    switch (status) {
    case APP_GEAR_ACTION_RUNNING:
        return "running";
    case APP_GEAR_ACTION_SUCCEEDED:
        return "succeeded";
    case APP_GEAR_ACTION_FAILED:
        return "failed";
    case APP_GEAR_ACTION_CANCELED:
        return "canceled";
    default:
        return "not_started";
    }
}

/* 组装增量状态时同时保存上次已上报值、全量标志和档位数组的临时编码。 */

/* 有界写入 packed repeated int32。 */
typedef struct packed_i32_writer {
    uint8_t *bytes;
    size_t   capacity;
    size_t   size;
} packed_i32_writer_t;

static bool state_diff_i32(const state_native_builder_t *builder, const char *key, int32_t *value)
{
    const cJSON *current = cJSON_GetObjectItemCaseSensitive(builder->current, key);
    if (!cJSON_IsNumber(current)) {
        return false;
    }
    const double rounded = round(current->valuedouble);
    *value = rounded > (double)INT32_MAX ? INT32_MAX : rounded < (double)INT32_MIN ? INT32_MIN : (int32_t)rounded;
    if (builder->full) {
        return true;
    }
    const cJSON *previous = cJSON_GetObjectItemCaseSensitive(builder->previous, key);
    if (!cJSON_IsNumber(previous)) {
        return true;
    }
    const double  old_rounded = round(previous->valuedouble);
    const int32_t old_value   = old_rounded > (double)INT32_MAX   ? INT32_MAX
                                : old_rounded < (double)INT32_MIN ? INT32_MIN
                                                                  : (int32_t)old_rounded;
    return old_value != *value;
}

static bool state_diff_u32(const state_native_builder_t *builder, const char *key, uint32_t *value)
{
    const cJSON *current = cJSON_GetObjectItemCaseSensitive(builder->current, key);
    if (!cJSON_IsNumber(current)) {
        return false;
    }
    const double rounded = round(current->valuedouble);
    *value               = rounded <= 0.0 ? 0U : rounded >= (double)UINT32_MAX ? UINT32_MAX : (uint32_t)rounded;
    if (builder->full) {
        return true;
    }
    const cJSON *previous = cJSON_GetObjectItemCaseSensitive(builder->previous, key);
    if (!cJSON_IsNumber(previous)) {
        return true;
    }
    const double   old_rounded = round(previous->valuedouble);
    const uint32_t old_value   = old_rounded <= 0.0                  ? 0U
                                 : old_rounded >= (double)UINT32_MAX ? UINT32_MAX
                                                                     : (uint32_t)old_rounded;
    return old_value != *value;
}

static bool state_diff_bool(const state_native_builder_t *builder, const char *key, bool *value)
{
    const cJSON *current = cJSON_GetObjectItemCaseSensitive(builder->current, key);
    if (!cJSON_IsBool(current)) {
        return false;
    }
    *value = cJSON_IsTrue(current);
    if (builder->full) {
        return true;
    }
    const cJSON *previous = cJSON_GetObjectItemCaseSensitive(builder->previous, key);
    return !cJSON_IsBool(previous) || cJSON_IsTrue(previous) != *value;
}

static bool state_diff_double(const state_native_builder_t *builder, const char *key, double *value)
{
    const cJSON *current = cJSON_GetObjectItemCaseSensitive(builder->current, key);
    if (!cJSON_IsNumber(current) || !isfinite(current->valuedouble)) {
        return false;
    }
    *value = current->valuedouble;
    if (builder->full) {
        return true;
    }
    const cJSON *previous = cJSON_GetObjectItemCaseSensitive(builder->previous, key);
    return !cJSON_IsNumber(previous) || previous->valuedouble != *value;
}

static bool state_diff_text(const state_native_builder_t *builder, const char *key, desk_ble_optional_text_t *value)
{
    const cJSON *current = cJSON_GetObjectItemCaseSensitive(builder->current, key);
    const char  *text    = cJSON_GetStringValue(current);
    if (text == NULL) {
        return false;
    }
    value->value   = (desk_ble_bytes_t){ (const uint8_t *)text, strlen(text) };
    value->present = true;
    if (builder->full) {
        return true;
    }
    const char *previous = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(builder->previous, key));
    return previous == NULL || strcmp(previous, text) != 0;
}

static bool packed_write_i32(packed_i32_writer_t *writer, int32_t value)
{
    uint32_t remaining = (uint32_t)value;
    do {
        if (writer->size >= writer->capacity) {
            return false;
        }
        uint8_t byte = (uint8_t)(remaining & 0x7fU);
        remaining >>= 7U;
        writer->bytes[writer->size++] = (uint8_t)(byte | (remaining != 0U ? 0x80U : 0U));
    } while (remaining != 0U);
    return true;
}

static uint32_t desk_motion_wire_value(const char *text)
{
    if (strcmp(text, "up") == 0)
        return 2U;
    if (strcmp(text, "down") == 0)
        return 3U;
    if (strcmp(text, "moving") == 0)
        return 4U;
    if (strcmp(text, "emergency_stop") == 0)
        return 5U;
    return 1U;
}

static uint32_t keyboard_motion_wire_value(const char *text)
{
    if (strcmp(text, "stop") == 0)
        return 2U;
    if (strcmp(text, "forward") == 0)
        return 3U;
    if (strcmp(text, "reverse") == 0)
        return 4U;
    if (strcmp(text, "zero") == 0)
        return 5U;
    if (strcmp(text, "emergency_stop") == 0)
        return 6U;
    return 1U;
}

static void fill_native_desk(state_native_builder_t *builder)
{
    desk_ble_message_t      *message = builder->message;
    int32_t                  value_i32;
    uint32_t                 value_u32;
    bool                     value_bool;
    desk_ble_optional_text_t text;
    if (state_diff_i32(builder, "desk_height_mm", &value_i32)) {
        message->desk.position_mm = (desk_ble_optional_i32_t){ value_i32, true };
        builder->changed          = true;
    }
    if (state_diff_i32(builder, "desk_target_height_mm", &value_i32)) {
        message->desk.target_mm = (desk_ble_optional_i32_t){ value_i32, true };
        builder->changed        = true;
    }
    if (state_diff_text(builder, "desk_motion", &text)) {
        message->desk.motion = (desk_ble_optional_u32_t){ desk_motion_wire_value((const char *)text.value.data), true };
        builder->changed     = true;
    }
    if (state_diff_bool(builder, "desk_moving", &value_bool)) {
        message->desk.moving = (desk_ble_optional_bool_t){ value_bool, true };
        builder->changed     = true;
    }
    if (state_diff_u32(builder, "desk_error_code", &value_u32)) {
        message->desk.error_code = (desk_ble_optional_u32_t){ value_u32, true };
        builder->changed         = true;
    }
    if (state_diff_u32(builder, "desk_speed_limit", &value_u32)) {
        message->desk.speed_limit = (desk_ble_optional_u32_t){ value_u32, true };
        builder->changed          = true;
    }
    if (state_diff_u32(builder, "desk_run_speed", &value_u32)) {
        message->desk.run_speed = (desk_ble_optional_u32_t){ value_u32, true };
        builder->changed        = true;
    }
    if (state_diff_u32(builder, "keyboard_gear", &value_u32)) {
        message->desk.current_gear = (desk_ble_optional_u32_t){ value_u32, true };
        builder->changed           = true;
    }
    if (state_diff_text(builder, "desk_error", &text)) {
        message->desk.error_text = text;
        builder->changed         = true;
    }
}

static void fill_native_keyboard(state_native_builder_t *builder)
{
    desk_ble_message_t      *message = builder->message;
    int32_t                  value_i32;
    uint32_t                 value_u32;
    bool                     value_bool;
    desk_ble_optional_text_t text;
    if (state_diff_i32(builder, "keyboard_position_mm", &value_i32)) {
        message->keyboard.position_mm = (desk_ble_optional_i32_t){ value_i32, true };
        builder->changed              = true;
    }
    if (state_diff_text(builder, "keyboard_motion", &text)) {
        message->keyboard.motion =
            (desk_ble_optional_u32_t){ keyboard_motion_wire_value((const char *)text.value.data), true };
        builder->changed = true;
    }
    if (state_diff_bool(builder, "keyboard_moving", &value_bool)) {
        message->keyboard.moving = (desk_ble_optional_bool_t){ value_bool, true };
        builder->changed         = true;
    }
    if (state_diff_bool(builder, "keyboard_follow_origin_confirmed", &value_bool)) {
        message->keyboard.follow_origin_confirmed = (desk_ble_optional_bool_t){ value_bool, true };
        builder->changed                          = true;
    }
    if (state_diff_u32(builder, "keyboard_follow_safe_distance_mm", &value_u32)) {
        message->keyboard.follow_safe_distance_mm = (desk_ble_optional_u32_t){ value_u32, true };
        builder->changed                          = true;
    }
    if (state_diff_u32(builder, DESK_BLE_FIELD_KEYBOARD_SPEED_RPM, &value_u32)) {
        message->keyboard.target_speed_rpm = (desk_ble_optional_u32_t){ value_u32, true };
        builder->changed                   = true;
    }
    if (state_diff_text(builder, "keyboard_motor_model", &text)) {
        message->keyboard.motor_model = text;
        builder->changed              = true;
    }
    if (state_diff_text(builder, "keyboard_follow_status", &text)) {
        message->keyboard.follow_status = text;
        builder->changed                = true;
    }
    if (state_diff_text(builder, "keyboard_move_error", &text)) {
        message->keyboard.move_error = text;
        builder->changed             = true;
    }
}

static void fill_native_stepper(state_native_builder_t *builder)
{
    desk_ble_message_t      *message = builder->message;
    uint32_t                 value_u32;
    desk_ble_optional_text_t text;
    if (state_diff_u32(builder, DESK_BLE_FIELD_KEYBOARD_SPEED_RPM, &value_u32)) {
        message->stepper.speed_rpm = (desk_ble_optional_u32_t){ value_u32, true };
        builder->changed           = true;
    }
    if (state_diff_u32(builder, "keyboard_stepper_acceleration_ms_per_rpm", &value_u32)) {
        message->stepper.acceleration_ms_per_rpm = (desk_ble_optional_u32_t){ value_u32, true };
        builder->changed                         = true;
    }
    if (state_diff_text(builder, "keyboard_stepper_fault", &text)) {
        const bool fault            = strcmp((const char *)text.value.data, "fault") == 0;
        message->stepper.fault      = (desk_ble_optional_bool_t){ fault, true };
        message->stepper.fault_text = text;
        builder->changed            = true;
    }
    if (state_diff_u32(builder, "keyboard_motor_error_code", &value_u32)) {
        message->stepper.error_code = (desk_ble_optional_u32_t){ value_u32, true };
        builder->changed            = true;
    }
}

static void fill_native_gear(state_native_builder_t *builder)
{
    desk_ble_message_t *message = builder->message;
    bool                value_bool;
    uint32_t            value_u32;
    if (state_diff_bool(builder, "gear_sequence_active", &value_bool)) {
        message->gear.sequence_active = (desk_ble_optional_bool_t){ value_bool, true };
        builder->changed              = true;
    }
    if (state_diff_u32(builder, "gear_sequence_phase", &value_u32)) {
        message->gear.sequence_phase = (desk_ble_optional_u32_t){ value_u32, true };
        builder->changed             = true;
    }
    int32_t values[3]     = { 0 };
    bool    array_changed = builder->full;
    for (size_t index = 0U; index < 3U; ++index) {
        char field[40];
        (void)snprintf(field, sizeof(field), "desk_gear_%u_height_mm", (unsigned)(index + 1U));
        const bool changed = state_diff_i32(builder, field, &values[index]);
        array_changed      = array_changed || changed;
    }
    if (array_changed) {
        packed_i32_writer_t writer = { builder->gear_heights, sizeof(builder->gear_heights), 0U };
        for (size_t index = 0U; index < 3U; ++index) {
            (void)packed_write_i32(&writer, values[index]);
        }
        message->gear.gear_heights_mm = (desk_ble_bytes_t){ builder->gear_heights, writer.size };
        builder->changed              = true;
    }
    array_changed = builder->full;
    for (size_t index = 0U; index < 3U; ++index) {
        char field[48];
        (void)snprintf(field, sizeof(field), "keyboard_gear_%u_position_mm", (unsigned)(index + 1U));
        const bool changed = state_diff_i32(builder, field, &values[index]);
        array_changed      = array_changed || changed;
    }
    if (array_changed) {
        packed_i32_writer_t writer = { builder->keyboard_positions, sizeof(builder->keyboard_positions), 0U };
        for (size_t index = 0U; index < 3U; ++index) {
            (void)packed_write_i32(&writer, values[index]);
        }
        message->gear.keyboard_positions_mm = (desk_ble_bytes_t){ builder->keyboard_positions, writer.size };
        builder->changed                    = true;
    }
}

static void fill_native_gear_action(state_native_builder_t *builder)
{
    desk_ble_message_t *message = builder->message;
    const cJSON        *action  = cJSON_GetObjectItemCaseSensitive(builder->current, "gear_action");
    const cJSON        *previous =
        builder->previous != NULL ? cJSON_GetObjectItemCaseSensitive(builder->previous, "gear_action") : NULL;
    state_native_builder_t nested = *builder;
    nested.current                = action;
    nested.previous               = previous;
    int32_t                  value_i32;
    uint32_t                 value_u32;
    double                   value_double;
    desk_ble_optional_text_t text;
    if (action == NULL) {
        return;
    }
    if (state_diff_u32(&nested, "protocol", &value_u32)) {
        message->gear_action.protocol = (desk_ble_optional_u32_t){ value_u32, true };
        builder->changed              = true;
    }
    if (state_diff_i32(&nested, "target_height_mm", &value_i32)) {
        message->gear_action.target_height_mm = (desk_ble_optional_i32_t){ value_i32, true };
        builder->changed                      = true;
    }
    if (state_diff_u32(&nested, "gear", &value_u32)) {
        message->gear_action.gear = (desk_ble_optional_u32_t){ value_u32, true };
        builder->changed          = true;
    }
    if (state_diff_double(&nested, "target_keyboard_mm", &value_double)) {
        message->gear_action.target_keyboard_mm = (desk_ble_optional_double_t){ value_double, true };
        builder->changed                        = true;
    }
    if (state_diff_text(&nested, "request_id", &text)) {
        message->gear_action.request_id = text;
        builder->changed                = true;
    }
    if (state_diff_text(&nested, "status", &text)) {
        message->gear_action.status = text;
        builder->changed            = true;
    }
    if (state_diff_text(&nested, "error", &text)) {
        message->gear_action.error = text;
        builder->changed           = true;
    }
    if (state_diff_text(&nested, "initial_error", &text)) {
        message->gear_action.initial_error = text;
        builder->changed                   = true;
    }
}

bool ble_direct_state_fill_native(state_native_builder_t *builder)
{
    builder->message->has_native_state = true;
    fill_native_desk(builder);
    fill_native_keyboard(builder);
    fill_native_stepper(builder);
    fill_native_gear(builder);
    fill_native_gear_action(builder);
    return true;
}

cJSON *ble_direct_state_build_json(const app_observation_t *observation, const app_system_snapshot_t *system)
{
    const desk_snapshot_t             desk                  = observation->desk;
    const keyboard_service_snapshot_t keyboard              = observation->keyboard;
    const follow_service_status_t     follow                = observation->follow;
    const tof_status_t                tof                   = observation->tof;
    const app_control_snapshot_t      control               = observation->control;
    int32_t                           first_component_error = 0;
    for (size_t index = 0U; index < APP_COMPONENT_COUNT; ++index) {
        if (system->component_error[index] != APP_OK) {
            first_component_error = system->component_error[index];
            break;
        }
    }
    cJSON *root = cJSON_CreateObject();
    if (root == NULL) {
        APP_LOGE(TAG, "State JSON allocation failed");
        return NULL;
    }
    (void)cJSON_AddNumberToObject(root, "desk_height_mm", desk.height_mm);
    (void)cJSON_AddBoolToObject(root, "desk_moving", desk.moving);
    (void)cJSON_AddStringToObject(root, "desk_motion", desk_motion_text(&desk));
    /* 未建立目标时使用 null，区分无目标与非法高度值。 */
    if (desk.target_valid) {
        (void)cJSON_AddNumberToObject(root, "desk_target_height_mm", desk.target_mm);
    } else {
        (void)cJSON_AddNullToObject(root, "desk_target_height_mm");
    }
    (void)cJSON_AddStringToObject(
        root, "desk_error", desk.error_valid && desk.error_code != 0U ? "desk fault" : "none");
    (void)cJSON_AddNumberToObject(root, "desk_error_code", desk.error_code);
    const float keyboard_max_mm = observation->keyboard_max_mm;
    const float keyboard_position_mm =
        keyboard_max_mm > 0.0F && keyboard.position_mm > keyboard_max_mm ? keyboard_max_mm : keyboard.position_mm;
    (void)cJSON_AddNumberToObject(root, "keyboard_position_mm", keyboard_position_mm);
    (void)cJSON_AddBoolToObject(root, "keyboard_moving", keyboard.moving);
    (void)cJSON_AddStringToObject(root, "keyboard_motion", keyboard_motion_text(&keyboard));
    (void)cJSON_AddStringToObject(root, "keyboard_motion_phase", keyboard_motion_phase_text(keyboard.motion_phase));
    (void)cJSON_AddBoolToObject(root, "keyboard_origin_valid", keyboard.origin_valid);
    (void)cJSON_AddBoolToObject(root, "keyboard_position_valid", keyboard.position_valid);
    (void)cJSON_AddStringToObject(root, "keyboard_health", keyboard_health_text(keyboard.health));
    (void)cJSON_AddBoolToObject(root, "command_active", control.command_active);
    (void)cJSON_AddNumberToObject(root, "active_command_type", control.active_command_type);
    (void)cJSON_AddStringToObject(root, "active_command_id", control.active_command_id);
    (void)cJSON_AddStringToObject(root, "last_command_outcome", command_outcome_text(control.last_command_outcome));
    // 合并 origin/main：速度环/电流环状态字段与手控器童锁字段同时上报。
    (void)cJSON_AddBoolToObject(root, "keyboard_speed_loop_active", keyboard.speed_loop_active);
    (void)cJSON_AddBoolToObject(root, "keyboard_current_loop_active", keyboard.current_loop_active);
    // 手控器童锁只限制本地按键，字段名与参考工程 od2 保持一致。
    (void)cJSON_AddBoolToObject(root, "keypad_child_lock", control.hand_child_lock);
    (void)cJSON_AddNumberToObject(root, DESK_BLE_FIELD_KEYBOARD_SPEED_RPM, control.keyboard_speed_rpm);
    (void)cJSON_AddNumberToObject(root, "keyboard_stepper_acceleration_ms_per_rpm", keyboard.acceleration_ms_per_rpm);
    if (control.desk_speed_limit_valid) {
        (void)cJSON_AddNumberToObject(root, "desk_speed_limit", control.desk_speed_limit);
    }
    if (control.desk_run_speed_valid) {
        (void)cJSON_AddNumberToObject(root, "desk_run_speed", control.desk_run_speed);
    }
    (void)cJSON_AddStringToObject(
        root, "keyboard_move_error",
        keyboard.homing_failed ? "HOMING_FAILED" : (keyboard.fault ? "keyboard fault" : "none"));
    (void)cJSON_AddStringToObject(root, "keyboard_stepper_fault", keyboard.fault ? "fault" : "none");
    (void)cJSON_AddBoolToObject(root, "keyboard_fault_latched", keyboard.fault_latched);
    (void)cJSON_AddBoolToObject(root, "keyboard_control_mode_failed", keyboard.mode_failed);
    (void)cJSON_AddStringToObject(root, "keyboard_motor_model", observation->keyboard_model);
    (void)cJSON_AddNumberToObject(root, "keyboard_motor_error_code", keyboard.fault_code);
    (void)cJSON_AddStringToObject(root, "keyboard_follow_status", follow_status_text(follow.state));
    (void)cJSON_AddBoolToObject(root, "keyboard_follow_enabled", follow.follow_enabled);
    (void)cJSON_AddNumberToObject(root, "keyboard_follow_safe_distance_mm", follow.follow_safe_distance_mm);
    (void)cJSON_AddNumberToObject(root, "keyboard_follow_height_delta_mm", follow.follow_height_delta_mm);
    for (size_t index = 0U; index < 3U; ++index) {
        const bool     present     = index < tof.slot_count;
        const float    distance_mm = present && tof.slots[index].distance_valid ? tof.slots[index].distance_mm : -1.0F;
        const uint32_t error_code  = present ? tof.slots[index].error_code : UINT16_MAX;
        char           distance_field[40];
        char           error_field[40];
        if (index == 0U) {
            (void)snprintf(distance_field, sizeof(distance_field), "keyboard_tof_distance_mm");
        } else {
            (void)snprintf(distance_field, sizeof(distance_field), "keyboard_tof_distance%umm", (unsigned)(index + 1U));
        }
        (void)snprintf(error_field, sizeof(error_field), "keyboard_tof_%u_error_code", (unsigned)(index + 1U));
        (void)cJSON_AddNumberToObject(root, distance_field, distance_mm);
        (void)cJSON_AddNumberToObject(root, error_field, error_code);
    }
    (void)cJSON_AddBoolToObject(root, "keyboard_follow_origin_confirmed", keyboard.origin_valid);
    (void)cJSON_AddNumberToObject(root, DESK_BLE_FIELD_KEYBOARD_CURRENT_MA, keyboard.current_ma);
    (void)cJSON_AddNumberToObject(root, DESK_BLE_FIELD_KEYBOARD_IQ_CURRENT_RAW, keyboard.iq_current_raw);
    (void)cJSON_AddBoolToObject(root, DESK_BLE_FIELD_KEYBOARD_IQ_CURRENT_VALID, keyboard.iq_current_valid);
    /* BLE 字段名沿用旧协议，数值改为当前母线电流遇阻阈值。 */
    (void)cJSON_AddNumberToObject(
        root, DESK_BLE_FIELD_KEYBOARD_STALL_CURRENT_RAW, keyboard.speed_loop_stall_bus_current_raw);
    (void)cJSON_AddNumberToObject(root, DESK_BLE_FIELD_KEYBOARD_STALL_LEVEL, keyboard.speed_loop_stall_level);
    (void)cJSON_AddBoolToObject(root, DESK_BLE_FIELD_KEYBOARD_ONLINE, keyboard.online);
    (void)cJSON_AddBoolToObject(root, "keyboard_limit_active", keyboard.limit_active);
    (void)cJSON_AddBoolToObject(root, "keyboard_outer_limit_reached", keyboard.outer_limit_reached);
    (void)cJSON_AddNumberToObject(root, "component_failed_mask", system->failed_mask);
    (void)cJSON_AddNumberToObject(root, "component_error", first_component_error);
    (void)cJSON_AddBoolToObject(root, "gear_sequence_active", control.gear_sequence_active);
    (void)cJSON_AddNumberToObject(root, "gear_sequence_phase", control.gear_phase);
    (void)cJSON_AddNumberToObject(root, "keyboard_gear", control.gear_action.gear);
    for (size_t index = 0U; index < APP_GEAR_COUNT; ++index) {
        char field[40];
        (void)snprintf(field, sizeof(field), "desk_gear_%u_height_mm", (unsigned)(index + 1U));
        (void)cJSON_AddNumberToObject(root, field, control.gear_heights_mm[index]);
        (void)snprintf(field, sizeof(field), "keyboard_gear_%u_position_mm", (unsigned)(index + 1U));
        (void)cJSON_AddNumberToObject(root, field, control.gear_keyboard_mm[index]);
    }
    cJSON *gear_action = cJSON_AddObjectToObject(root, "gear_action");
    if (gear_action != NULL) {
        (void)cJSON_AddNumberToObject(gear_action, "protocol", 1U);
        (void)cJSON_AddNumberToObject(gear_action, "gear", control.gear_action.gear);
        (void)cJSON_AddNumberToObject(gear_action, "target_height_mm", control.gear_action.target_height_mm);
        (void)cJSON_AddNumberToObject(gear_action, "target_keyboard_mm", control.gear_action.target_keyboard_mm);
        (void)cJSON_AddStringToObject(gear_action, "status", gear_action_status_text(control.gear_action.status));
        const char *gear_error = control.gear_action.status == APP_GEAR_ACTION_FAILED     ? "operation failed"
                                 : control.gear_action.status == APP_GEAR_ACTION_CANCELED ? "operation canceled"
                                                                                          : "none";
        (void)cJSON_AddStringToObject(gear_action, "error", gear_error);
        (void)cJSON_AddStringToObject(gear_action, "initial_error", "none");
        if (control.gear_action.request_id[0] != '\0') {
            (void)cJSON_AddStringToObject(gear_action, "request_id", control.gear_action.request_id);
        }
    }
    return root;
}
