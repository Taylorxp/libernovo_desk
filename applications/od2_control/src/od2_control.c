/**
 * @file od2_control.c
 * @brief 消费所有输入源命令并编排桌面、小桌板、TOF 和随动模块。
 */
#include "od2_control.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "app_log.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "od2_contracts.h"
#include "od2_desk_service.h"
#include "od2_events.h"
#include "od2_follow_service.h"
#include "od2_keyboard.h"
#include "od2_app_stored.h"
#include "od2_control_console.h"
#include "od2_sys_notify_bridge.h"
#include "od2_tof_service.h"
#include "sys_notify.h"

enum {
    CONTROL_EVENT_QUEUE_LENGTH = 8U,
    CONTROL_TASK_STACK_BYTES = 6144U,
    CONTROL_TASK_PRIORITY = 6U,
    CONTROL_TICK_MS = 10U,
    CONTROL_STARTUP_GUARD_MS = 5000U,
    CONTROL_DESK_OPERATION_TIMEOUT_MS = 65000U,
    CONTROL_KEYBOARD_OPERATION_TIMEOUT_MS = 140000U,
    CONTROL_GEAR_TIMEOUT_MS = 300000U,
    CONTROL_GEAR_STALL_CONFIRM_MS = 3000U,
    CONTROL_FOLLOW_RESUME_DELAY_MS = 2000U,
};

typedef enum gear_phase {
    GEAR_IDLE = 0,
    GEAR_RETRACT_HOME,
    GEAR_KEYBOARD_FIRST,
    GEAR_DESK_MOVE,
    GEAR_KEYBOARD_LAST,
    GEAR_COMPLETE,
    GEAR_FAULT,
} gear_phase_t;

typedef struct control_operation {
    bool active;
    bool saw_motion;
    od2_command_source_t source;
    uint32_t request_id;
    od2_command_type_t command_type;
    od2_gear_action_status_t result;
    uint32_t os_error;
    uint32_t started_ms;
    uint32_t last_motion_ms;
    float target_mm;
    int32_t target_height_mm;
    char action_id[OD2_REQUEST_ID_BYTES];
} control_operation_t;

static const char *TAG = "od2_control";
static StaticQueue_t s_event_queue_control;
static uint8_t s_event_queue_storage[CONTROL_EVENT_QUEUE_LENGTH * sizeof(sys_notify_message_t)];
static QueueHandle_t s_event_queue;
static bool s_notify_bound;
static bool s_notify_subscribed;
static StaticTask_t s_task_control;
static StackType_t s_task_stack[CONTROL_TASK_STACK_BYTES / sizeof(StackType_t)];
static TaskHandle_t s_task;
static bool s_started;
static uint32_t s_start_guard_until_ms;
static gear_phase_t s_gear_phase;
static uint8_t s_gear_target;
static bool s_gear_long_move;
static bool s_gear_follow_owns_keyboard;
static uint32_t s_gear_phase_started_ms;
static uint16_t s_gear_height_mm[OD2_GEAR_COUNT] = { 650U, 1030U, 770U, 800U };
static float s_gear_keyboard_mm[OD2_GEAR_COUNT] = { 0.0F, 80.0F, 160.0F, 225.0F };
static od2_app_stored_t s_app_stored;
static od2_command_t s_pending_desk_command;
static bool s_has_pending_desk_command;
static uint32_t s_pending_desk_since_ms;
static bool s_last_dispatch_deferred;
static control_operation_t s_desk_operation;
static control_operation_t s_keyboard_operation;
static control_operation_t s_gear_operation;
static uint8_t s_last_hand_saved_gear;
static uint32_t s_hand_gear_save_sequence;
static bool s_hand_child_lock;
static uint32_t s_follow_resume_after_ms;
static uint32_t s_gear_stall_since_ms;
static uint32_t s_last_follow_desk_sample_ms;
static uint32_t s_last_follow_service_ms;
static uint32_t s_state_change_sequence;
static od2_control_snapshot_t s_control_snapshot;
static portMUX_TYPE s_control_snapshot_lock = portMUX_INITIALIZER_UNLOCKED;

static void execute_command(const od2_command_t *command, bool publish);
static void cancel_gear_sequence(void);

/* 仅在随动需要运行时刷新 TOF 快照，避免关闭模式周期复制。 */
static void refresh_follow_tof_snapshot(void)
{
    od2_tof_status_t tof = { 0 };
    if (!od2_tof_service_get_status(&tof)) {
        return;
    }
    od2_follow_service_set_tof_count(tof.slot_count);
    for (size_t index = 0U; index < tof.slot_count; ++index) {
        od2_follow_service_set_tof(&tof.slots[index], index);
    }
}

/* 档位 4 当前为保留空操作，不启动运动或修改正在执行的档位。 */
static bool is_reserved_gear_command(const od2_command_t *command)
{
    return command != NULL &&
           (command->type == OD2_CMD_DESK_GEAR_RUN || command->type == OD2_CMD_DESK_GEAR_SAVE) &&
           command->int_value == 4;
}

/* 由控制组件发布一项小型状态或结果事件。 */
static void publish_control_event(uint16_t event_id, const void *payload, size_t length)
{
    const sys_notify_publish_t publish = {
        .event_key = { SYS_NOTIFY_COMPONENT_CONTROL, event_id },
        .source_component = SYS_NOTIFY_COMPONENT_CONTROL,
        .payload = payload,
        .payload_length = length,
    };
    (void)sys_notify_publish(&publish);
}

/* 把已受理的配置命令映射为统一状态变化位。 */
static uint32_t prv_state_change_mask(od2_command_type_t type)
{
    switch (type) {
    case OD2_CMD_FOLLOW_SET:
        return OD2_STATE_CHANGE_FOLLOW_ENABLED;
    case OD2_CMD_LIFT_COORDINATION_SET:
        return OD2_STATE_CHANGE_LIFT_COORDINATION;
    case OD2_CMD_FOLLOW_SAFE_DISTANCE:
        return OD2_STATE_CHANGE_FOLLOW_SAFE_DISTANCE;
    case OD2_CMD_FOLLOW_HEIGHT_DELTA:
        return OD2_STATE_CHANGE_FOLLOW_HEIGHT_DELTA;
    case OD2_CMD_KEYBOARD_SPEED:
        return OD2_STATE_CHANGE_KEYBOARD_SPEED;
    case OD2_CMD_KEYBOARD_ACCELERATION:
        return OD2_STATE_CHANGE_KEYBOARD_ACCELERATION;
    case OD2_CMD_KEYBOARD_SPEED_LOOP_STALL_CURRENT:
        return OD2_STATE_CHANGE_KEYBOARD_STALL_CURRENT;
    case OD2_CMD_DESK_SPEED_LIMIT:
        return OD2_STATE_CHANGE_DESK_SPEED_LIMIT;
    case OD2_CMD_DESK_RUN_SPEED:
        return OD2_STATE_CHANGE_DESK_RUN_SPEED;
    case OD2_CMD_DESK_GEAR_SAVE:
        return OD2_STATE_CHANGE_GEAR_SETTINGS;
    default:
        return 0U;
    }
}

/* 广播已统一写入服务层的状态变化，供 BLE 和 adapter 立即刷新。 */
static void publish_state_changed(uint32_t changed_mask)
{
    if (changed_mask == 0U) {
        return;
    }
    const od2_state_changed_event_t event = {
        .changed_mask = changed_mask,
        .sequence = ++s_state_change_sequence,
    };
    publish_control_event(OD2_EVENT_STATE_CHANGED, &event, sizeof(event));
}

/* 将控制任务内的档位和速度配置复制为 BLE 可安全读取的快照。 */
static void refresh_control_snapshot(void)
{
    od2_control_snapshot_t next;

    portENTER_CRITICAL(&s_control_snapshot_lock);
    next = s_control_snapshot;
    portEXIT_CRITICAL(&s_control_snapshot_lock);
    next.keyboard_speed_rpm = s_app_stored.keyboard_speed_rpm;
    next.desk_speed_limit = s_app_stored.desk_speed_limit;
    next.desk_run_speed = s_app_stored.desk_run_speed;
    next.desk_speed_limit_valid = s_app_stored.desk_speed_limit_valid;
    next.desk_run_speed_valid = s_app_stored.desk_run_speed_valid;
    next.gear_sequence_active =
        s_gear_phase != GEAR_IDLE && s_gear_phase != GEAR_COMPLETE && s_gear_phase != GEAR_FAULT;
    next.gear_phase = (uint8_t)s_gear_phase;
    next.gear_action.status = s_gear_operation.active ? OD2_GEAR_ACTION_RUNNING : s_gear_operation.result;
    next.gear_action.gear = s_gear_target;
    next.gear_action.os_error = s_gear_operation.os_error;
    next.gear_action.target_height_mm =
        s_gear_target >= 1U && s_gear_target <= OD2_GEAR_COUNT ? s_gear_height_mm[s_gear_target - 1U] : 0;
    next.gear_action.target_keyboard_mm =
        s_gear_target >= 1U && s_gear_target <= OD2_GEAR_COUNT ? s_gear_keyboard_mm[s_gear_target - 1U] : 0.0F;
    (void)snprintf(next.gear_action.request_id, sizeof(next.gear_action.request_id), "%s",
                   s_gear_operation.action_id);
    memcpy(next.gear_heights_mm, s_gear_height_mm, sizeof(next.gear_heights_mm));
    memcpy(next.gear_keyboard_mm, s_gear_keyboard_mm, sizeof(next.gear_keyboard_mm));
    portENTER_CRITICAL(&s_control_snapshot_lock);
    s_control_snapshot = next;
    // 在同一个临界区内取最新童锁状态，避免整份快照回写覆盖手控器的并发更新。
    s_control_snapshot.hand_child_lock = s_hand_child_lock;
    portEXIT_CRITICAL(&s_control_snapshot_lock);
}

/* 记录手控器档位保存成功，供本机数码管显示反馈。 */
static void note_hand_gear_save(uint8_t gear)
{
    portENTER_CRITICAL(&s_control_snapshot_lock);
    s_last_hand_saved_gear = gear;
    ++s_hand_gear_save_sequence;
    portEXIT_CRITICAL(&s_control_snapshot_lock);
    APP_LOGD(TAG, "Hand gear save notified gear=%u", (unsigned)gear);
}

/* 发布命令执行结果，BLE 协议层按 request_id 关联回执。 */
static void publish_result(const od2_command_t *command, esp_err_t error, uint32_t os_error)
{
    const od2_command_result_t result = {
        .source = command->source,
        .request_id = command->request_id,
        .command_type = command->type,
        .error = error,
        .os_error = os_error,
    };
    publish_control_event(OD2_EVENT_COMMAND_RESULT, &result, sizeof(result));
}

/* 发布已受理动作的最终执行结果，供 adapter 关联原请求。 */
static void publish_operation_outcome(const control_operation_t *operation,
                                      esp_err_t error,
                                      uint32_t os_error)
{
    if (operation == NULL || !operation->active) {
        return;
    }
    od2_operation_outcome_t outcome = {
        .source = operation->source,
        .request_id = operation->request_id,
        .command_type = operation->command_type,
        .error = error,
        .os_error = os_error,
    };
    (void)snprintf(outcome.action_id, sizeof(outcome.action_id), "%s", operation->action_id);
    publish_control_event(OD2_EVENT_OPERATION_OUTCOME, &outcome, sizeof(outcome));
}

/* 结束一次动作记录并发送终态；重复调用不会重复报告。 */
static void finish_operation(control_operation_t *operation,
                             esp_err_t error,
                             uint32_t os_error)
{
    if (operation == NULL || !operation->active) {
        return;
    }
    publish_operation_outcome(operation, error, os_error);
    operation->active = false;
    operation->os_error = os_error;
    operation->result = error == ESP_OK ? OD2_GEAR_ACTION_SUCCEEDED
                        : os_error == OD2_ERROR_SUPERSEDED ? OD2_GEAR_ACTION_CANCELED
                                                          : OD2_GEAR_ACTION_FAILED;
    if (operation == &s_gear_operation) {
        refresh_control_snapshot();
        APP_LOGI(TAG, "Gear operation finished status=%u os_error=0x%08lx", (unsigned)operation->result,
                 (unsigned long)os_error);
    }
}

/* 记录一条已成功下发的运动命令及其超时截止时间。 */
static void begin_operation(control_operation_t *operation,
                            const od2_command_t *command,
                            uint32_t now_ms)
{
    if (operation == NULL || command == NULL) {
        return;
    }
    *operation = (control_operation_t){
        .active = true,
        .source = command->source,
        .request_id = command->request_id,
        .command_type = command->type,
        .result = OD2_GEAR_ACTION_RUNNING,
        .started_ms = now_ms,
        .target_mm = command->float_value,
        .target_height_mm = command->int_value,
    };
    (void)snprintf(operation->action_id, sizeof(operation->action_id), "%s", command->request_text);
    if (operation == &s_gear_operation) {
        refresh_control_snapshot();
        APP_LOGI(TAG, "Gear action started action_id=%s", operation->action_id);
    }
}

/* 发布跟随与联动开关变化，供 BLE 和诊断模块同步。 */
static void publish_follow_event(void)
{
    od2_follow_status_t status = { 0 };
    if (!od2_follow_service_get_status(&status)) {
        return;
    }
    const od2_follow_event_t event = {
        .follow_enabled = status.follow_enabled,
        .lift_coordination_enabled = status.coordination_enabled,
        .state = status.state,
    };
    publish_control_event(OD2_EVENT_FOLLOW_CHANGED, &event, sizeof(event));
}

/* 更新跟随和联动两个独立开关，失败时保持原值。 */
static esp_err_t set_follow_flags(bool follow_enabled, bool coordination_enabled)
{
    const esp_err_t error = od2_follow_service_set_enabled(follow_enabled, coordination_enabled);
    if (error == ESP_OK) {
        publish_follow_event();
    }
    return error;
}

/* 从随动服务读取唯一的随动模式状态。 */
static bool prv_is_follow_enabled(void)
{
    od2_follow_status_t status = { 0 };
    return od2_follow_service_get_status(&status) && status.follow_enabled;
}

/* 从随动服务读取唯一的升降联动状态。 */
static bool prv_is_coordination_enabled(void)
{
    od2_follow_status_t status = { 0 };
    return od2_follow_service_get_status(&status) && status.coordination_enabled;
}

/* 取消当前自动随动周期，但保留随动模式开关状态。 */
static void cancel_follow_cycle(void)
{
    od2_follow_service_cancel_cycle();
}

/* 在控制任务上下文消费一条统一命令。 */
static void command_event_callback(const sys_notify_event_t *event, void *context)
{
    (void)context;
    if (!s_started || event == NULL || event->payload == NULL ||
        event->payload_length != sizeof(od2_command_t)) {
        return;
    }
    execute_command((const od2_command_t *)event->payload, true);
}

/* 执行档位保存，保存当前桌面高度和小桌板位置。 */
static esp_err_t save_gear(uint8_t gear)
{
    if (gear < 1U || gear > OD2_GEAR_COUNT) {
        return ESP_ERR_INVALID_ARG;
    }
    od2_desk_snapshot_t desk = { 0 };
    od2_keyboard_snapshot_t keyboard = { 0 };
    if (!od2_desk_service_snapshot(&desk) || !desk.height_valid ||
        !od2_keyboard_snapshot(&keyboard) || !keyboard.origin_valid || keyboard.position_mm < 0.0F) {
        return ESP_ERR_INVALID_STATE;
    }
    const uint16_t previous_height_mm = s_gear_height_mm[gear - 1U];
    const float previous_keyboard_mm = s_gear_keyboard_mm[gear - 1U];
    s_gear_height_mm[gear - 1U] = (uint16_t)desk.height_mm;
    s_gear_keyboard_mm[gear - 1U] = fminf(keyboard.position_mm, od2_keyboard_command_max_mm());
    const esp_err_t error = od2_app_stored_save_gears(s_gear_height_mm, s_gear_keyboard_mm);
    if (error != ESP_OK) {
        s_gear_height_mm[gear - 1U] = previous_height_mm;
        s_gear_keyboard_mm[gear - 1U] = previous_keyboard_mm;
        refresh_control_snapshot();
        return error;
    }
    refresh_control_snapshot();
    APP_LOGI(TAG, "Gear saved index=%u height=%u keyboard=%.1f", (unsigned)gear,
             (unsigned)s_gear_height_mm[gear - 1U], (double)s_gear_keyboard_mm[gear - 1U]);
    return ESP_OK;
}

/* 提交小桌板目标；零点目标必须走物理回零流程。 */
static esp_err_t send_keyboard_target(float target_mm)
{
    const od2_command_t command = {
        .type = target_mm <= 0.5F ? OD2_CMD_KEYBOARD_HOME : OD2_CMD_KEYBOARD_POSITION,
        .source = OD2_SOURCE_HAND_CONTROLLER,
        .float_value = target_mm,
    };
    return od2_keyboard_handle(&command);
}

/* 判断小桌板是否已到达普通目标或限位原点。 */
static bool keyboard_reached_target(const od2_keyboard_snapshot_t *keyboard, float target_mm)
{
    if (keyboard == NULL || keyboard->moving || keyboard->fault || !keyboard->origin_valid) {
        return false;
    }
    if (target_mm <= 0.5F) {
        return keyboard->limit_active && keyboard->position_mm >= -0.5F &&
               keyboard->position_mm <= 2.0F;
    }
    return fabsf(keyboard->position_mm - target_mm) <= 2.0F;
}

/* 判断桌面命令是否需要等待执行终态。 */
static bool is_tracked_desk_command(od2_command_type_t type)
{
    return type == OD2_CMD_DESK_UP || type == OD2_CMD_DESK_DOWN ||
           type == OD2_CMD_DESK_HEIGHT || type == OD2_CMD_DESK_MEMORY_RUN;
}

/* 判断键盘命令是否需要等待执行终态。 */
static bool is_tracked_keyboard_command(od2_command_type_t type)
{
    return type == OD2_CMD_KEYBOARD_POSITION || type == OD2_CMD_KEYBOARD_HOME;
}

/* 根据桌面反馈完成目标、故障或超时判定。 */
static void service_desk_operation(uint32_t now_ms, const od2_desk_snapshot_t *desk)
{
    if (!s_desk_operation.active || desk == NULL) {
        return;
    }
    if (desk->moving) {
        s_desk_operation.saw_motion = true;
        s_desk_operation.last_motion_ms = now_ms;
    }
    if (now_ms - s_desk_operation.started_ms < 200U) {
        return;
    }
    if (desk->error_valid && desk->error_code != 0U) {
        finish_operation(&s_desk_operation, ESP_FAIL, OD2_ERROR_DESK_FAULT);
        return;
    }
    if (now_ms - s_desk_operation.started_ms >= CONTROL_DESK_OPERATION_TIMEOUT_MS) {
        finish_operation(&s_desk_operation, ESP_ERR_TIMEOUT, OD2_ERROR_TIMEOUT);
        return;
    }
    if (desk->moving) {
        return;
    }
    bool completed = false;
    if (s_desk_operation.command_type == OD2_CMD_DESK_HEIGHT) {
        completed = desk->height_valid &&
                    abs(desk->height_mm - s_desk_operation.target_height_mm) <= 3;
    } else {
        completed = s_desk_operation.saw_motion;
    }
    if (completed) {
        finish_operation(&s_desk_operation, ESP_OK, OD2_ERROR_NONE);
    } else if (!s_desk_operation.saw_motion &&
               now_ms - s_desk_operation.started_ms >= 3000U) {
        finish_operation(&s_desk_operation, ESP_ERR_INVALID_STATE, OD2_ERROR_POSITION_NOT_REACHED);
    } else if (s_desk_operation.saw_motion &&
               now_ms - s_desk_operation.last_motion_ms >= 1000U &&
               s_desk_operation.command_type == OD2_CMD_DESK_HEIGHT) {
        finish_operation(&s_desk_operation, ESP_ERR_INVALID_STATE, OD2_ERROR_POSITION_NOT_REACHED);
    }
}

/* 根据键盘反馈完成目标、阻挡或超时判定。 */
static void service_keyboard_operation(uint32_t now_ms,
                                       const od2_keyboard_snapshot_t *keyboard)
{
    if (!s_keyboard_operation.active || keyboard == NULL) {
        return;
    }
    if (keyboard->moving) {
        s_keyboard_operation.saw_motion = true;
        s_keyboard_operation.last_motion_ms = now_ms;
    }
    if (now_ms - s_keyboard_operation.started_ms < 200U) {
        return;
    }
    if (keyboard->outer_limit_reached) {
        finish_operation(&s_keyboard_operation, ESP_FAIL, OD2_ERROR_KEYBOARD_OUTER_STALL);
        return;
    }
    if (keyboard->fault) {
        finish_operation(&s_keyboard_operation, ESP_FAIL, OD2_ERROR_KEYBOARD_FAULT);
        return;
    }
    if (now_ms - s_keyboard_operation.started_ms >= CONTROL_KEYBOARD_OPERATION_TIMEOUT_MS) {
        finish_operation(&s_keyboard_operation, ESP_ERR_TIMEOUT, OD2_ERROR_TIMEOUT);
        return;
    }
    if (keyboard_reached_target(keyboard, s_keyboard_operation.target_mm)) {
        finish_operation(&s_keyboard_operation, ESP_OK, OD2_ERROR_NONE);
    } else if (!s_keyboard_operation.saw_motion &&
               now_ms - s_keyboard_operation.started_ms >= 3000U) {
        finish_operation(&s_keyboard_operation, ESP_ERR_INVALID_STATE, OD2_ERROR_POSITION_NOT_REACHED);
    } else if (s_keyboard_operation.saw_motion &&
               now_ms - s_keyboard_operation.last_motion_ms >= 1000U) {
        finish_operation(&s_keyboard_operation, ESP_ERR_INVALID_STATE, OD2_ERROR_POSITION_NOT_REACHED);
    }
}

/* 切换档位阶段并记录阶段超时起点。 */
static void enter_gear_phase(gear_phase_t phase)
{
    s_gear_phase = phase;
    s_gear_phase_started_ms = (uint32_t)(esp_timer_get_time() / 1000);
    s_gear_stall_since_ms = 0U;
    refresh_control_snapshot();
    APP_LOGI(TAG, "Gear phase changed phase=%u", (unsigned)phase);
}

/* 启动档位联动；长行程先回零，再升降，最后恢复小桌板目标。 */
static esp_err_t start_gear(uint8_t gear)
{
    if (gear < 1U || gear > OD2_GEAR_COUNT) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!prv_is_follow_enabled() && !od2_keyboard_is_ready()) {
        return ESP_ERR_INVALID_STATE;
    }
    od2_desk_snapshot_t desk = { 0 };
    if (!od2_desk_service_snapshot(&desk) || !desk.height_valid) {
        return ESP_ERR_INVALID_STATE;
    }
    cancel_gear_sequence();
    s_gear_target = gear;
    s_gear_long_move = abs(desk.height_mm - (int32_t)s_gear_height_mm[gear - 1U]) > 50;
    s_gear_follow_owns_keyboard = prv_is_follow_enabled();
    if (s_gear_follow_owns_keyboard) {
        const od2_command_t command = {
            .type = OD2_CMD_DESK_HEIGHT,
            .source = OD2_SOURCE_HAND_CONTROLLER,
            .int_value = s_gear_height_mm[gear - 1U],
        };
        const esp_err_t error = od2_desk_service_handle(&command);
        if (error == ESP_OK) {
            enter_gear_phase(GEAR_DESK_MOVE);
        }
        return error;
    }
    const esp_err_t error =
        send_keyboard_target(s_gear_long_move ? 0.0F : s_gear_keyboard_mm[gear - 1U]);
    if (error == ESP_OK) {
        enter_gear_phase(s_gear_long_move ? GEAR_RETRACT_HOME : GEAR_KEYBOARD_FIRST);
    }
    return error;
}

/* 小桌板到位后启动桌面，最后阶段则结束档位流程。 */
static esp_err_t advance_gear_after_keyboard(bool is_final_keyboard_stage)
{
    if (is_final_keyboard_stage) {
        enter_gear_phase(GEAR_COMPLETE);
        return ESP_OK;
    }
    const od2_command_t command = {
        .type = OD2_CMD_DESK_HEIGHT,
        .source = OD2_SOURCE_HAND_CONTROLLER,
        .int_value = s_gear_height_mm[s_gear_target - 1U],
    };
    const esp_err_t error = od2_desk_service_handle(&command);
    if (error == ESP_OK) {
        enter_gear_phase(GEAR_DESK_MOVE);
    }
    return error;
}

/* 推进档位联动阶段，使用真实反馈而不是固定延时。 */
static void tick_gear(void)
{
    if (s_gear_phase == GEAR_IDLE || s_gear_phase == GEAR_COMPLETE ||
        s_gear_phase == GEAR_FAULT) {
        return;
    }
    const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
    od2_desk_snapshot_t desk = { 0 };
    od2_keyboard_snapshot_t keyboard = { 0 };
    (void)od2_desk_service_snapshot(&desk);
    (void)od2_keyboard_snapshot(&keyboard);
    const float keyboard_target_mm = s_gear_keyboard_mm[s_gear_target - 1U];
    bool phase_reached = false;
    if (s_gear_phase == GEAR_RETRACT_HOME) {
        phase_reached = keyboard_reached_target(&keyboard, 0.0F);
    } else if (s_gear_phase == GEAR_KEYBOARD_FIRST || s_gear_phase == GEAR_KEYBOARD_LAST) {
        phase_reached = keyboard_reached_target(&keyboard, keyboard_target_mm);
    } else if (s_gear_phase == GEAR_DESK_MOVE) {
        phase_reached = !desk.moving && desk.height_valid &&
                        abs(desk.height_mm - (int32_t)s_gear_height_mm[s_gear_target - 1U]) <= 3;
    }
    if (desk.moving || (!s_gear_follow_owns_keyboard && keyboard.moving)) {
        s_gear_stall_since_ms = 0U;
    } else if (s_gear_stall_since_ms == 0U && now_ms - s_gear_phase_started_ms >= 200U) {
        s_gear_stall_since_ms = now_ms;
    }
    const bool stalled = !phase_reached && s_gear_stall_since_ms != 0U &&
                         now_ms - s_gear_stall_since_ms >= CONTROL_GEAR_STALL_CONFIRM_MS;
    const bool timed_out = s_gear_operation.active &&
                           now_ms - s_gear_operation.started_ms >= CONTROL_GEAR_TIMEOUT_MS;
    if (!timed_out && now_ms - s_gear_phase_started_ms < 200U) {
        return;
    }
    const bool keyboard_fault =
        !s_gear_follow_owns_keyboard && (keyboard.fault || keyboard.outer_limit_reached);
    if (timed_out || keyboard_fault || (desk.error_valid && desk.error_code != 0U) || stalled) {
        if (!s_gear_follow_owns_keyboard) {
            (void)od2_keyboard_handle(&(od2_command_t){
                .type = OD2_CMD_KEYBOARD_EMERGENCY_STOP,
                .source = OD2_SOURCE_HAND_CONTROLLER,
            });
        }
        const od2_command_t stop = {
            .type = OD2_CMD_DESK_EMERGENCY_STOP,
            .source = OD2_SOURCE_HAND_CONTROLLER,
        };
        (void)od2_desk_service_handle(&stop);
        enter_gear_phase(GEAR_FAULT);
        esp_err_t failure = ESP_FAIL;
        uint32_t os_error = OD2_ERROR_DESK_FAULT;
        if (!s_gear_follow_owns_keyboard && keyboard.outer_limit_reached) {
            os_error = OD2_ERROR_KEYBOARD_OUTER_STALL;
        } else if (!s_gear_follow_owns_keyboard && keyboard.fault) {
            os_error = OD2_ERROR_KEYBOARD_FAULT;
        } else if (timed_out) {
            failure = ESP_ERR_TIMEOUT;
            os_error = OD2_ERROR_TIMEOUT;
        } else if (stalled) {
            os_error = OD2_ERROR_POSITION_NOT_REACHED;
        }
        finish_operation(&s_gear_operation, failure, os_error);
        APP_LOGE(TAG, "Gear sequence fault index=%u", (unsigned)s_gear_target);
        return;
    }
    if (s_gear_phase == GEAR_RETRACT_HOME) {
        if (keyboard_reached_target(&keyboard, 0.0F)) {
            (void)advance_gear_after_keyboard(false);
        } else if (!keyboard.moving && now_ms - s_gear_phase_started_ms >= 1000U) {
            (void)send_keyboard_target(0.0F);
            s_gear_phase_started_ms = now_ms;
        }
    } else if (s_gear_phase == GEAR_KEYBOARD_FIRST) {
        const float target_mm = s_gear_keyboard_mm[s_gear_target - 1U];
        if (keyboard_reached_target(&keyboard, target_mm)) {
            (void)advance_gear_after_keyboard(false);
        } else if (!keyboard.moving && now_ms - s_gear_phase_started_ms >= 1000U) {
            (void)send_keyboard_target(target_mm);
            s_gear_phase_started_ms = now_ms;
        }
    } else if (s_gear_phase == GEAR_DESK_MOVE) {
        if (!desk.moving && desk.height_valid &&
            abs(desk.height_mm - (int32_t)s_gear_height_mm[s_gear_target - 1U]) <= 3) {
            if (s_gear_follow_owns_keyboard) {
                enter_gear_phase(GEAR_COMPLETE);
                return;
            }
            const float target_mm = s_gear_keyboard_mm[s_gear_target - 1U];
            if (s_gear_long_move && target_mm > 0.5F) {
                const esp_err_t error = send_keyboard_target(target_mm);
                if (error == ESP_OK) {
                    enter_gear_phase(GEAR_KEYBOARD_LAST);
                }
            } else {
                enter_gear_phase(GEAR_COMPLETE);
            }
        }
    } else if (s_gear_phase == GEAR_KEYBOARD_LAST &&
               keyboard_reached_target(&keyboard, s_gear_keyboard_mm[s_gear_target - 1U])) {
        (void)advance_gear_after_keyboard(true);
    }
    if (s_gear_phase == GEAR_COMPLETE) {
        finish_operation(&s_gear_operation, ESP_OK, OD2_ERROR_NONE);
        APP_LOGI(TAG, "Gear completed index=%u", (unsigned)s_gear_target);
        s_gear_follow_owns_keyboard = false;
        enter_gear_phase(GEAR_IDLE);
    }
}

/* 停止当前档位流程，避免人工操作与后台联动争抢键盘驱动。 */
static void cancel_gear_sequence(void)
{
    finish_operation(&s_gear_operation, ESP_ERR_INVALID_STATE, OD2_ERROR_SUPERSEDED);
    if (s_gear_phase != GEAR_IDLE && s_gear_phase != GEAR_COMPLETE &&
        s_gear_phase != GEAR_FAULT) {
        if (!s_gear_follow_owns_keyboard) {
            (void)od2_keyboard_handle(&(od2_command_t){
                .type = OD2_CMD_KEYBOARD_STOP,
                .source = OD2_SOURCE_HAND_CONTROLLER,
            });
        }
        const od2_command_t stop = {
            .type = OD2_CMD_DESK_STOP,
            .source = OD2_SOURCE_HAND_CONTROLLER,
        };
        (void)od2_desk_service_handle(&stop);
        APP_LOGW(TAG, "Gear sequence cancelled by manual command");
    }
    s_gear_follow_owns_keyboard = false;
    enter_gear_phase(GEAR_IDLE);
}

/* 判断命令是否属于桌面运动入口。 */
static bool is_desk_motion(od2_command_type_t type)
{
    return type == OD2_CMD_DESK_UP || type == OD2_CMD_DESK_DOWN ||
           type == OD2_CMD_DESK_HEIGHT || type == OD2_CMD_DESK_MEMORY_RUN;
}

/* 判断命令是否属于桌面模块处理范围。 */
static bool is_desk_command(od2_command_type_t type)
{
    return type >= OD2_CMD_DESK_UP && type <= OD2_CMD_DESK_RUN_SPEED;
}

/* 判断命令是否会抢占档位流程或待执行桌面动作。 */
static bool is_manual_motion(od2_command_type_t type)
{
    return is_desk_motion(type) || type == OD2_CMD_DESK_STOP ||
           type == OD2_CMD_DESK_EMERGENCY_STOP || type == OD2_CMD_KEYBOARD_POSITION ||
           type == OD2_CMD_KEYBOARD_HOME || type == OD2_CMD_KEYBOARD_STOP ||
           type == OD2_CMD_KEYBOARD_EMERGENCY_STOP;
}

/* 仅允许取消当前活动档位的同一请求。 */
static esp_err_t cancel_gear_request(const char *action_id)
{
    if (!s_gear_operation.active || action_id == NULL || action_id[0] == '\0' ||
        strcmp(action_id, s_gear_operation.action_id) != 0) {
        APP_LOGW(TAG, "Gear cancel ignored request_id=%s", action_id != NULL ? action_id : "");
        return ESP_ERR_INVALID_STATE;
    }
    cancel_gear_sequence();
    return ESP_OK;
}

/* 清理被人工操作覆盖的待执行桌面命令。 */
static void cancel_pending_desk_command(void)
{
    if (s_has_pending_desk_command) {
        control_operation_t pending = {
            .active = true,
            .source = s_pending_desk_command.source,
            .request_id = s_pending_desk_command.request_id,
            .command_type = s_pending_desk_command.type,
        };
        (void)snprintf(pending.action_id, sizeof(pending.action_id), "%s", s_pending_desk_command.request_text);
        finish_operation(&pending, ESP_ERR_INVALID_STATE, OD2_ERROR_SUPERSEDED);
        s_has_pending_desk_command = false;
    }
}

/* 结束因安全收回失败而无法继续的待执行桌面命令。 */
static void fail_pending_desk_command(esp_err_t error, uint32_t os_error)
{
    if (!s_has_pending_desk_command) {
        return;
    }
    control_operation_t pending = {
        .active = true,
        .source = s_pending_desk_command.source,
        .request_id = s_pending_desk_command.request_id,
        .command_type = s_pending_desk_command.type,
    };
    (void)snprintf(pending.action_id, sizeof(pending.action_id), "%s", s_pending_desk_command.request_text);
    finish_operation(&pending, error, os_error);
    s_has_pending_desk_command = false;
}

/* 桌面动作前按联动约束先收回小桌板到 150 mm 安全端。 */
static esp_err_t prepare_desk_motion(const od2_command_t *command, bool *is_deferred)
{
    if (is_deferred == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    *is_deferred = false;
    if (!prv_is_coordination_enabled() || prv_is_follow_enabled()) {
        return ESP_OK;
    }
    od2_keyboard_snapshot_t keyboard = { 0 };
    if (!od2_keyboard_snapshot(&keyboard) || !keyboard.origin_valid || keyboard.fault ||
        keyboard.position_mm <= 150.0F) {
        return ESP_OK;
    }
    s_pending_desk_command = *command;
    s_has_pending_desk_command = true;
    s_pending_desk_since_ms = (uint32_t)(esp_timer_get_time() / 1000);
    const esp_err_t error = send_keyboard_target(150.0F);
    if (error != ESP_OK) {
        s_has_pending_desk_command = false;
    } else {
        *is_deferred = true;
    }
    return error;
}

/* 小桌板到达安全端后执行被暂存的桌面动作。 */
static void service_pending_desk_command(void)
{
    if (!s_has_pending_desk_command) {
        return;
    }
    const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
    if (now_ms - s_pending_desk_since_ms > 30000U) {
        fail_pending_desk_command(ESP_ERR_TIMEOUT, OD2_ERROR_TIMEOUT);
        return;
    }
    od2_keyboard_snapshot_t keyboard = { 0 };
    if (!od2_keyboard_snapshot(&keyboard)) {
        return;
    }
    if (keyboard.fault) {
        fail_pending_desk_command(ESP_ERR_INVALID_STATE, OD2_ERROR_KEYBOARD_NOT_HOMED);
    } else if (!keyboard.moving && keyboard.position_mm <= 151.5F) {
        const od2_command_t command = s_pending_desk_command;
        s_has_pending_desk_command = false;
        execute_command(&command, false);
    }
}

/* 转发桌面动作，必要时先完成小桌板收回。 */
static esp_err_t execute_desk_command(const od2_command_t *command)
{
    if (is_desk_motion(command->type)) {
        bool is_deferred = false;
        const esp_err_t error = prepare_desk_motion(command, &is_deferred);
        s_last_dispatch_deferred = is_deferred;
        if (error != ESP_OK || is_deferred) {
            return error;
        }
    }
    return od2_desk_service_handle(command);
}

/* 处理持续随动模式命令和独立升降联动开关。 */
static esp_err_t execute_follow_command(const od2_command_t *command)
{
    if (command->type == OD2_CMD_FOLLOW_SET) {
        if (!command->bool_value) {
            cancel_follow_cycle();
        } else if (!s_gear_follow_owns_keyboard &&
                   s_gear_phase != GEAR_IDLE && s_gear_phase != GEAR_COMPLETE &&
                   s_gear_phase != GEAR_FAULT) {
            cancel_gear_sequence();
        }
        APP_LOGI(TAG, "Follow mode changed enabled=%u request_id=%lu",
                 (unsigned)command->bool_value, (unsigned long)command->request_id);
        return set_follow_flags(command->bool_value, prv_is_coordination_enabled());
    }
    return set_follow_flags(prv_is_follow_enabled(), command->bool_value);
}

/* 判断命令是否改变跟随控制输出。 */
static bool is_follow_command(od2_command_type_t type)
{
    return type == OD2_CMD_FOLLOW_SET || type == OD2_CMD_LIFT_COORDINATION_SET;
}

/* 分发命令到对应应用状态机。 */
static esp_err_t dispatch_command(const od2_command_t *command)
{
    if (is_desk_command(command->type)) {
        return execute_desk_command(command);
    }
    if (is_follow_command(command->type)) {
        return execute_follow_command(command);
    }
    if (command->type == OD2_CMD_FOLLOW_SAFE_DISTANCE) {
        if (command->int_value < 0 || command->int_value > UINT8_MAX) {
            return ESP_ERR_INVALID_ARG;
        }
        return od2_follow_service_set_safe_distance((uint8_t)command->int_value);
    }
    if (command->type == OD2_CMD_FOLLOW_HEIGHT_DELTA) {
        if (command->int_value < (int32_t)OD2_KEYBOARD_FOLLOW_HEIGHT_DELTA_MIN_MM ||
            command->int_value > (int32_t)OD2_KEYBOARD_FOLLOW_HEIGHT_DELTA_MAX_MM) {
            return ESP_ERR_INVALID_ARG;
        }
        return od2_follow_service_set_height_delta((uint16_t)command->int_value);
    }
    if (command->type == OD2_CMD_DESK_GEAR_SAVE) {
        return save_gear((uint8_t)command->int_value);
    }
    if (command->type == OD2_CMD_DESK_GEAR_RUN) {
        return start_gear((uint8_t)command->int_value);
    }
    if (command->type == OD2_CMD_DESK_GEAR_CANCEL) {
        return cancel_gear_request(command->request_text);
    }
    switch (command->type) {
    case OD2_CMD_KEYBOARD_POSITION:
    case OD2_CMD_KEYBOARD_SPEED:
    case OD2_CMD_KEYBOARD_STOP:
    case OD2_CMD_KEYBOARD_EMERGENCY_STOP:
    case OD2_CMD_KEYBOARD_HOME:
    case OD2_CMD_KEYBOARD_ACCELERATION:
    case OD2_CMD_KEYBOARD_SPEED_LOOP_STALL_CURRENT:
    case OD2_CMD_KEYBOARD_CLEAR_FAULT:
        return od2_keyboard_handle(command);
    default:
        return ESP_ERR_NOT_SUPPORTED;
    }
}

/* 执行命令并完成状态变化、持久化、广播和统一回执。 */
static void execute_command(const od2_command_t *command, bool publish)
{
    if (command == NULL) {
        return;
    }
    s_last_dispatch_deferred = false;
    const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
    if (is_reserved_gear_command(command)) {
        control_operation_t noop = { 0 };
        begin_operation(&noop, command, now_ms);
        finish_operation(&noop, ESP_OK, OD2_ERROR_NONE);
        if (publish) {
            publish_result(command, ESP_OK, OD2_ERROR_NONE);
        }
        APP_LOGD(TAG, "Gear 4 reserved no-op");
        return;
    }
    const bool is_motion = is_desk_motion(command->type) ||
                           command->type == OD2_CMD_DESK_GEAR_RUN ||
                           command->type == OD2_CMD_KEYBOARD_POSITION ||
                           command->type == OD2_CMD_KEYBOARD_HOME;
    if (is_motion && (int32_t)(now_ms - s_start_guard_until_ms) < 0) {
        if (publish) {
            publish_result(command, ESP_ERR_INVALID_STATE, OD2_ERROR_BUSY);
        }
        return;
    }
    if (command->type == OD2_CMD_DESK_GEAR_RUN) {
        cancel_pending_desk_command();
        finish_operation(&s_desk_operation, ESP_ERR_INVALID_STATE, OD2_ERROR_SUPERSEDED);
        finish_operation(&s_keyboard_operation, ESP_ERR_INVALID_STATE, OD2_ERROR_SUPERSEDED);
    }
    if (is_manual_motion(command->type)) {
        cancel_pending_desk_command();
        cancel_gear_sequence();
        const bool cancels_automatic_cycle =
            command->type == OD2_CMD_DESK_EMERGENCY_STOP ||
            command->type == OD2_CMD_KEYBOARD_POSITION ||
            command->type == OD2_CMD_KEYBOARD_HOME ||
            command->type == OD2_CMD_KEYBOARD_STOP ||
            command->type == OD2_CMD_KEYBOARD_EMERGENCY_STOP;
        if (cancels_automatic_cycle) {
            cancel_follow_cycle();
            s_follow_resume_after_ms = now_ms + CONTROL_FOLLOW_RESUME_DELAY_MS;
        }
    }
    if (is_tracked_desk_command(command->type) || command->type == OD2_CMD_DESK_STOP ||
        command->type == OD2_CMD_DESK_EMERGENCY_STOP) {
        finish_operation(&s_desk_operation, ESP_ERR_INVALID_STATE, OD2_ERROR_SUPERSEDED);
    }
    if (is_tracked_keyboard_command(command->type) || command->type == OD2_CMD_KEYBOARD_STOP ||
        command->type == OD2_CMD_KEYBOARD_EMERGENCY_STOP) {
        finish_operation(&s_keyboard_operation, ESP_ERR_INVALID_STATE, OD2_ERROR_SUPERSEDED);
    }
    const uint32_t state_change_mask = prv_state_change_mask(command->type);
    esp_err_t error = dispatch_command(command);
    const bool state_write_accepted = error == ESP_OK;
    uint32_t os_error = error == ESP_OK ? OD2_ERROR_NONE : OD2_ERROR_UNSUPPORTED;
    if (command->type == OD2_CMD_KEYBOARD_SPEED && error == ESP_OK) {
        s_app_stored.keyboard_speed_rpm = (uint16_t)command->int_value;
        error = od2_app_stored_save_speed((uint16_t)command->int_value);
    } else if (command->type == OD2_CMD_FOLLOW_SAFE_DISTANCE && error == ESP_OK) {
        s_app_stored.keyboard_follow_safe_distance_mm = (uint8_t)command->int_value;
        error = od2_app_stored_save_follow_safe_distance((uint8_t)command->int_value);
    } else if (command->type == OD2_CMD_FOLLOW_HEIGHT_DELTA && error == ESP_OK) {
        s_app_stored.keyboard_follow_height_delta_mm = (uint16_t)command->int_value;
        error = od2_app_stored_save_follow_height_delta((uint16_t)command->int_value);
    } else if (command->type == OD2_CMD_DESK_SPEED_LIMIT && error == ESP_OK) {
        s_app_stored.desk_speed_limit = (uint8_t)command->int_value;
        s_app_stored.desk_speed_limit_valid = true;
        error = od2_app_stored_save_desk_speed_limit((uint8_t)command->int_value);
    } else if (command->type == OD2_CMD_DESK_RUN_SPEED && error == ESP_OK) {
        s_app_stored.desk_run_speed = (uint8_t)command->int_value;
        s_app_stored.desk_run_speed_valid = true;
        error = od2_app_stored_save_desk_run_speed((uint8_t)command->int_value);
    } else if (command->type == OD2_CMD_DESK_GEAR_RUN && error == ESP_OK &&
               command->source != OD2_SOURCE_BLE_MESH) {
        const od2_mesh_gear_event_t gear_event = { .gear = (uint8_t)command->int_value };
        publish_control_event(OD2_EVENT_MESH_GEAR, &gear_event, sizeof(gear_event));
    } else if (is_follow_command(command->type) && error != ESP_OK) {
        os_error = OD2_ERROR_BUSY;
    }
    refresh_control_snapshot();
    if (state_write_accepted && state_change_mask != 0U) {
        publish_state_changed(state_change_mask);
    }
    if (error != ESP_OK) {
        APP_LOGW(TAG, "Command rejected type=%u error=%s", (unsigned)command->type,
                 esp_err_to_name(error));
    } else if (command->type == OD2_CMD_DESK_GEAR_SAVE &&
               command->source == OD2_SOURCE_HAND_CONTROLLER) {
        note_hand_gear_save((uint8_t)command->int_value);
    }
    if (publish) {
        publish_result(command, error, os_error);
    }
    if (error != ESP_OK) {
        if (!publish) {
            control_operation_t failed = { 0 };
            begin_operation(&failed, command, now_ms);
            finish_operation(&failed, error, os_error);
        }
        return;
    }
    if (s_last_dispatch_deferred) {
        return;
    }
    if (is_tracked_desk_command(command->type)) {
        begin_operation(&s_desk_operation, command, now_ms);
    } else if (is_tracked_keyboard_command(command->type)) {
        begin_operation(&s_keyboard_operation, command, now_ms);
        if (command->type == OD2_CMD_KEYBOARD_HOME) {
            s_keyboard_operation.target_mm = 0.0F;
        } else {
            s_keyboard_operation.target_mm = fminf(command->float_value, od2_keyboard_command_max_mm());
        }
    } else if (command->type == OD2_CMD_DESK_GEAR_RUN) {
        begin_operation(&s_gear_operation, command, now_ms);
    } else {
        control_operation_t immediate = { 0 };
        begin_operation(&immediate, command, now_ms);
        finish_operation(&immediate, ESP_OK, OD2_ERROR_NONE);
    }
}

/* 控制任务消费命令、推进状态机和联动反馈。 */
static void control_task(void *context)
{
    (void)context;
    uint32_t last_resource_ms = 0U;
    while (s_started) {
        (void)sys_notify_process_next(SYS_NOTIFY_COMPONENT_CONTROL, pdMS_TO_TICKS(CONTROL_TICK_MS));
        const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
        od2_desk_service_tick(now_ms);
        od2_keyboard_tick(now_ms);
        od2_desk_snapshot_t desk = { 0 };
        od2_keyboard_snapshot_t keyboard = { 0 };
        (void)od2_desk_service_snapshot(&desk);
        (void)od2_keyboard_snapshot(&keyboard);
        service_desk_operation(now_ms, &desk);
        service_keyboard_operation(now_ms, &keyboard);
        const bool keyboard_manual_active = s_keyboard_operation.active;
        const od2_follow_schedule_mode_t follow_schedule = od2_follow_service_schedule_mode();
        const bool follow_resumed = (int32_t)(now_ms - s_follow_resume_after_ms) >= 0;
        const bool immediate_follow_update = od2_follow_service_has_immediate_update();
        const bool desk_sample_changed =
            desk.height_valid && desk.sampled_ms != s_last_follow_desk_sample_ms;
        const bool active_follow_due =
            follow_schedule == OD2_FOLLOW_SCHEDULE_ACTIVE &&
            (s_last_follow_service_ms == 0U ||
             now_ms - s_last_follow_service_ms >= OD2_FOLLOW_ACTIVE_TICK_MS);
        const bool service_follow =
            follow_schedule != OD2_FOLLOW_SCHEDULE_OFF && !keyboard_manual_active && follow_resumed &&
            (immediate_follow_update ||
             (follow_schedule == OD2_FOLLOW_SCHEDULE_WAIT_DESK_SAMPLE && desk_sample_changed) ||
             active_follow_due);
        if (service_follow) {
            refresh_follow_tof_snapshot();
            s_last_follow_desk_sample_ms = desk.sampled_ms;
            s_last_follow_service_ms = now_ms;
            od2_follow_service_update(&desk, &keyboard, now_ms);
        }
        tick_gear();
        service_pending_desk_command();
        if (last_resource_ms == 0U || now_ms - last_resource_ms >= 30000U) {
            last_resource_ms = now_ms;
            APP_LOGD(TAG, "Resource heap=%lu min_heap=%lu stack_hwm=%u",
                     (unsigned long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                     (unsigned long)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
                     (unsigned)uxTaskGetStackHighWaterMark(NULL));
        }
    }
    vTaskSuspend(NULL);
}

/* 对称释放控制组件的通知订阅和队列资源。 */
static void release_notify_resources(void)
{
    if (s_event_queue == NULL) {
        return;
    }
    if (s_notify_subscribed) {
        (void)sys_notify_unsubscribe(
            (sys_notify_event_key_t){ SYS_NOTIFY_COMPONENT_CONTROL, OD2_EVENT_COMMAND },
            SYS_NOTIFY_COMPONENT_CONTROL);
        s_notify_subscribed = false;
    }
    while (uxQueueMessagesWaiting(s_event_queue) > 0U) {
        (void)sys_notify_process_next(SYS_NOTIFY_COMPONENT_CONTROL, 0U);
    }
    if (s_notify_bound) {
        (void)sys_notify_unbind_queue(SYS_NOTIFY_COMPONENT_CONTROL, s_event_queue);
        s_notify_bound = false;
    }
    vQueueDelete(s_event_queue);
    s_event_queue = NULL;
}

esp_err_t od2_control_start(void)
{
    if (s_started) {
        return ESP_OK;
    }
    const esp_err_t console_error = od2_control_register_console_commands();
    if (console_error != ESP_OK) {
        return console_error;
    }
    (void)od2_app_stored_load(&s_app_stored);
    (void)od2_follow_service_set_safe_distance(s_app_stored.keyboard_follow_safe_distance_mm);
    (void)od2_follow_service_set_height_delta(s_app_stored.keyboard_follow_height_delta_mm);
    memcpy(s_gear_height_mm, s_app_stored.gear_height_mm, sizeof(s_gear_height_mm));
    for (size_t index = 0U; index < OD2_GEAR_COUNT; ++index) {
        s_gear_keyboard_mm[index] = (float)s_app_stored.gear_keyboard_tenth_mm[index] / 10.0F;
    }
    refresh_control_snapshot();
    const od2_command_t speed_command = {
        .type = OD2_CMD_KEYBOARD_SPEED,
        .source = OD2_SOURCE_UNKNOWN,
        .int_value = s_app_stored.keyboard_speed_rpm,
    };
    (void)od2_keyboard_handle(&speed_command);
    if (s_app_stored.desk_speed_limit_valid) {
        const od2_command_t limit_command = {
            .type = OD2_CMD_DESK_SPEED_LIMIT,
            .source = OD2_SOURCE_UNKNOWN,
            .int_value = s_app_stored.desk_speed_limit,
        };
        (void)od2_desk_service_handle(&limit_command);
    }
    if (s_app_stored.desk_run_speed_valid) {
        const od2_command_t run_command = {
            .type = OD2_CMD_DESK_RUN_SPEED,
            .source = OD2_SOURCE_UNKNOWN,
            .int_value = s_app_stored.desk_run_speed,
        };
        (void)od2_desk_service_handle(&run_command);
    }
    s_event_queue = xQueueCreateStatic(CONTROL_EVENT_QUEUE_LENGTH, sizeof(sys_notify_message_t),
                                       s_event_queue_storage, &s_event_queue_control);
    if (s_event_queue == NULL) {
        return ESP_ERR_NO_MEM;
    }
    if (sys_notify_bind_queue(SYS_NOTIFY_COMPONENT_CONTROL, s_event_queue) != SYS_NOTIFY_RESULT_OK) {
        release_notify_resources();
        return ESP_ERR_NO_MEM;
    }
    s_notify_bound = true;
    const sys_notify_subscription_t subscription = {
        .event_key = { SYS_NOTIFY_COMPONENT_CONTROL, OD2_EVENT_COMMAND },
        .subscriber_component = SYS_NOTIFY_COMPONENT_CONTROL,
        .callback = command_event_callback,
    };
    if (sys_notify_subscribe(&subscription) != SYS_NOTIFY_RESULT_OK) {
        release_notify_resources();
        return ESP_ERR_NO_MEM;
    }
    s_notify_subscribed = true;
    s_started = true;
    s_start_guard_until_ms = (uint32_t)(esp_timer_get_time() / 1000) + CONTROL_STARTUP_GUARD_MS;
    s_task = xTaskCreateStatic(control_task, "od2_control", CONTROL_TASK_STACK_BYTES / sizeof(StackType_t), NULL,
                               CONTROL_TASK_PRIORITY, s_task_stack, &s_task_control);
    if (s_task == NULL) {
        s_started = false;
        release_notify_resources();
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

void od2_control_stop(void)
{
    if (!s_started) {
        return;
    }
    s_started = false;
    vTaskDelete(s_task);
    s_task = NULL;
    release_notify_resources();
}

bool od2_control_snapshot(od2_control_snapshot_t *snapshot)
{
    if (snapshot == NULL || !s_started) {
        return false;
    }
    portENTER_CRITICAL(&s_control_snapshot_lock);
    *snapshot = s_control_snapshot;
    portEXIT_CRITICAL(&s_control_snapshot_lock);
    return true;
}

bool od2_control_get_hand_gear_save(uint8_t *gear, uint32_t *sequence)
{
    if (gear == NULL || sequence == NULL || !s_started) {
        return false;
    }
    portENTER_CRITICAL(&s_control_snapshot_lock);
    *gear = s_last_hand_saved_gear;
    *sequence = s_hand_gear_save_sequence;
    portEXIT_CRITICAL(&s_control_snapshot_lock);
    return true;
}

void od2_control_set_hand_child_lock(bool locked)
{
    // 童锁只限制本地手控器按键，这里仅更新快照供 BLE 和串口回显。
    portENTER_CRITICAL(&s_control_snapshot_lock);
    s_hand_child_lock = locked;
    s_control_snapshot.hand_child_lock = locked;
    portEXIT_CRITICAL(&s_control_snapshot_lock);
    APP_LOGD(TAG, "Hand child lock updated locked=%u", (unsigned)locked);
}
