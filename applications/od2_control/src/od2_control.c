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
#include "od2_pressure_guard.h"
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
static bool s_follow_enabled;
static bool s_coordination_enabled;
static uint32_t s_start_guard_until_ms;
static gear_phase_t s_gear_phase;
static uint8_t s_gear_target;
static bool s_gear_long_move;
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
static control_operation_t s_follow_operation;
static uint32_t s_follow_completion_sequence;
static uint8_t s_last_hand_saved_gear;
static uint32_t s_hand_gear_save_sequence;
static uint32_t s_follow_resume_after_ms;
static uint32_t s_gear_stall_since_ms;
static od2_control_snapshot_t s_control_snapshot;
static portMUX_TYPE s_control_snapshot_lock = portMUX_INITIALIZER_UNLOCKED;

static void execute_command(const od2_command_t *command, bool publish);
static void cancel_gear_sequence(void);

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
        s_follow_enabled = follow_enabled;
        s_coordination_enabled = coordination_enabled;
        publish_follow_event();
    }
    return error;
}

/* 用随动服务的新完成序号结束已受理的一次性随动。 */
static void sync_follow_operation_outcome(void)
{
    od2_follow_status_t status = { 0 };
    if (!od2_follow_service_get_status(&status) ||
        status.completion_sequence == s_follow_completion_sequence) {
        return;
    }
    s_follow_completion_sequence = status.completion_sequence;
    if (s_follow_operation.active) {
        finish_operation(&s_follow_operation,
                         status.completion_success ? ESP_OK : status.completion_error,
                         status.completion_os_error);
    }
    s_follow_enabled = false;
    publish_follow_event();
}

/* 取消仍在执行的一次性随动操作。 */
static void cancel_follow_operation(uint32_t os_error)
{
    if (!s_follow_operation.active) {
        return;
    }
    finish_operation(&s_follow_operation, ESP_ERR_INVALID_STATE, os_error);
    s_follow_enabled = false;
    (void)od2_follow_service_set_enabled(false, s_coordination_enabled);
    publish_follow_event();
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
    s_gear_height_mm[gear - 1U] = (uint16_t)desk.height_mm;
    s_gear_keyboard_mm[gear - 1U] = fminf(keyboard.position_mm, od2_keyboard_command_max_mm());
    refresh_control_snapshot();
    const esp_err_t error = od2_app_stored_save_gears(s_gear_height_mm, s_gear_keyboard_mm);
    if (error != ESP_OK) {
        return error;
    }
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
    if (!od2_keyboard_is_ready()) {
        return ESP_ERR_INVALID_STATE;
    }
    od2_desk_snapshot_t desk = { 0 };
    if (!od2_desk_service_snapshot(&desk) || !desk.height_valid) {
        return ESP_ERR_INVALID_STATE;
    }
    cancel_gear_sequence();
    s_gear_target = gear;
    s_gear_long_move = abs(desk.height_mm - (int32_t)s_gear_height_mm[gear - 1U]) > 50;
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
    if (desk.moving || keyboard.moving) {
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
    if (timed_out || keyboard.fault || keyboard.outer_limit_reached ||
        (desk.error_valid && desk.error_code != 0U) || stalled) {
        (void)od2_keyboard_handle(&(od2_command_t){
            .type = OD2_CMD_KEYBOARD_EMERGENCY_STOP,
            .source = OD2_SOURCE_HAND_CONTROLLER,
        });
        const od2_command_t stop = {
            .type = OD2_CMD_DESK_EMERGENCY_STOP,
            .source = OD2_SOURCE_HAND_CONTROLLER,
        };
        (void)od2_desk_service_handle(&stop);
        enter_gear_phase(GEAR_FAULT);
        esp_err_t failure = ESP_FAIL;
        uint32_t os_error = OD2_ERROR_DESK_FAULT;
        if (keyboard.outer_limit_reached) {
            os_error = OD2_ERROR_KEYBOARD_OUTER_STALL;
        } else if (keyboard.fault) {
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
        enter_gear_phase(GEAR_IDLE);
    }
}

/* 停止当前档位流程，避免人工操作与后台联动争抢键盘驱动。 */
static void cancel_gear_sequence(void)
{
    finish_operation(&s_gear_operation, ESP_ERR_INVALID_STATE, OD2_ERROR_SUPERSEDED);
    if (s_gear_phase != GEAR_IDLE && s_gear_phase != GEAR_COMPLETE &&
        s_gear_phase != GEAR_FAULT) {
        (void)od2_keyboard_handle(&(od2_command_t){
            .type = OD2_CMD_KEYBOARD_STOP,
            .source = OD2_SOURCE_HAND_CONTROLLER,
        });
        const od2_command_t stop = {
            .type = OD2_CMD_DESK_STOP,
            .source = OD2_SOURCE_HAND_CONTROLLER,
        };
        (void)od2_desk_service_handle(&stop);
        APP_LOGW(TAG, "Gear sequence cancelled by manual command");
    }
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
    if (!s_coordination_enabled) {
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

/* 处理一次性随动命令和独立升降联动开关。 */
static esp_err_t execute_follow_command(const od2_command_t *command)
{
    if (command->type == OD2_CMD_FOLLOW_SET) {
        if (command->bool_value) {
            const bool gear_active =
                s_gear_phase != GEAR_IDLE && s_gear_phase != GEAR_COMPLETE && s_gear_phase != GEAR_FAULT;
            if (s_follow_operation.active || s_keyboard_operation.active || gear_active) {
                return ESP_ERR_INVALID_STATE;
            }
            APP_LOGI(TAG, "Follow start accepted request_id=%lu", (unsigned long)command->request_id);
        }
        if (!command->bool_value) {
            cancel_follow_operation(OD2_ERROR_SUPERSEDED);
        }
        return set_follow_flags(command->bool_value, s_coordination_enabled);
    }
    return set_follow_flags(s_follow_enabled, command->bool_value);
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
    /* 压力膜保护进行中拒绝新的运动命令；停止命令放行并请求取消回升。 */
    if (od2_pressure_guard_blocks_command(command)) {
        if (publish) {
            publish_result(command, ESP_ERR_INVALID_STATE, OD2_ERROR_PRESSURE_PROTECTION);
        }
        APP_LOGW(TAG, "Command blocked by pressure protection type=%u", (unsigned)command->type);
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
        cancel_follow_operation(OD2_ERROR_SUPERSEDED);
    }
    if (is_manual_motion(command->type)) {
        cancel_follow_operation(OD2_ERROR_SUPERSEDED);
        s_follow_resume_after_ms = now_ms + CONTROL_FOLLOW_RESUME_DELAY_MS;
        cancel_pending_desk_command();
        cancel_gear_sequence();
    }
    if (is_tracked_desk_command(command->type) || command->type == OD2_CMD_DESK_STOP ||
        command->type == OD2_CMD_DESK_EMERGENCY_STOP) {
        finish_operation(&s_desk_operation, ESP_ERR_INVALID_STATE, OD2_ERROR_SUPERSEDED);
    }
    if (is_tracked_keyboard_command(command->type) || command->type == OD2_CMD_KEYBOARD_STOP ||
        command->type == OD2_CMD_KEYBOARD_EMERGENCY_STOP) {
        finish_operation(&s_keyboard_operation, ESP_ERR_INVALID_STATE, OD2_ERROR_SUPERSEDED);
    }
    esp_err_t error = dispatch_command(command);
    uint32_t os_error = error == ESP_OK ? OD2_ERROR_NONE : OD2_ERROR_UNSUPPORTED;
    if (command->type == OD2_CMD_KEYBOARD_SPEED && error == ESP_OK) {
        s_app_stored.keyboard_speed_rpm = (uint16_t)command->int_value;
        error = od2_app_stored_save_speed((uint16_t)command->int_value);
    } else if (command->type == OD2_CMD_FOLLOW_SAFE_DISTANCE && error == ESP_OK) {
        s_app_stored.keyboard_follow_safe_distance_mm = (uint8_t)command->int_value;
        error = od2_app_stored_save_follow_safe_distance((uint8_t)command->int_value);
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
    od2_desk_snapshot_t pressure_desk = { 0 };
    (void)od2_desk_service_snapshot(&pressure_desk);
    od2_pressure_guard_note_motion(command, &pressure_desk);
    if (is_tracked_desk_command(command->type)) {
        begin_operation(&s_desk_operation, command, now_ms);
    } else if (is_tracked_keyboard_command(command->type)) {
        begin_operation(&s_keyboard_operation, command, now_ms);
        if (command->type == OD2_CMD_KEYBOARD_HOME) {
            s_keyboard_operation.target_mm = 0.0F;
        } else {
            s_keyboard_operation.target_mm = fminf(command->float_value, od2_keyboard_command_max_mm());
        }
    } else if (command->type == OD2_CMD_FOLLOW_SET && command->bool_value) {
        begin_operation(&s_follow_operation, command, now_ms);
    } else if (command->type == OD2_CMD_DESK_GEAR_RUN) {
        begin_operation(&s_gear_operation, command, now_ms);
    } else {
        control_operation_t immediate = { 0 };
        begin_operation(&immediate, command, now_ms);
        finish_operation(&immediate, ESP_OK, OD2_ERROR_NONE);
    }
}

/* 判断控制层当前没有档位、待执行命令或已受理动作，供压力膜候选窗口使用。 */
static bool pressure_controls_are_idle(void)
{
    const bool gear_active =
        s_gear_phase != GEAR_IDLE && s_gear_phase != GEAR_COMPLETE && s_gear_phase != GEAR_FAULT;

    return !gear_active && !s_gear_operation.active && !s_desk_operation.active &&
           !s_keyboard_operation.active && !s_has_pending_desk_command;
}

/* 压力膜保护接管时取消旧运动、档位和随动，停止命令仍可继续进入控制层。 */
static void takeover_by_pressure_protection(const od2_pressure_guard_action_t *action, uint32_t now_ms)
{
    cancel_pending_desk_command();
    /* 仅双轴保护需要结束桌面动作记录；桌板单独保护不改变桌面运动。 */
    if (action->stop_desk) {
        finish_operation(&s_desk_operation, ESP_ERR_INVALID_STATE, OD2_ERROR_SUPERSEDED);
    }
    finish_operation(&s_keyboard_operation, ESP_ERR_INVALID_STATE, OD2_ERROR_SUPERSEDED);
    cancel_gear_sequence();
    cancel_follow_operation(OD2_ERROR_SUPERSEDED);
    s_follow_enabled = false;
    (void)set_follow_flags(false, s_coordination_enabled);
    s_last_dispatch_deferred = false;
    APP_LOGW(TAG, "Pressure protection takeover stop_desk=%u at %lu ms", (unsigned)action->stop_desk,
             (unsigned long)now_ms);
}

/* 将压力膜保护组件本拍动作转换为桌面和小桌板服务的直接调用。 */
static void apply_pressure_action(const od2_pressure_guard_action_t *action)
{
    if (action->stop_desk) {
        const od2_command_t stop = {
            .type = OD2_CMD_DESK_EMERGENCY_STOP,
            .source = OD2_SOURCE_UNKNOWN,
        };

        (void)od2_desk_service_handle(&stop);
    }
    if (action->stop_keyboard) {
        (void)od2_keyboard_emergency_stop();
    }
    if (action->raise_valid) {
        const od2_command_t raise = {
            .type = OD2_CMD_DESK_HEIGHT,
            .source = OD2_SOURCE_UNKNOWN,
            .int_value = action->raise_target_mm,
        };

        (void)od2_desk_service_handle(&raise);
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
        od2_tof_status_t tof = { 0 };
        if (od2_tof_service_get_status(&tof)) {
            od2_follow_service_set_tof_count(tof.slot_count);
            for (size_t index = 0U; index < tof.slot_count; ++index) {
                od2_follow_service_set_tof(&tof.slots[index], index);
            }
        }
        od2_desk_snapshot_t desk = { 0 };
        od2_keyboard_snapshot_t keyboard = { 0 };
        (void)od2_desk_service_snapshot(&desk);
        (void)od2_keyboard_snapshot(&keyboard);
        /* 压力膜每 20 ms 采样一次，并在越限时要求急停或回升。 */
        const od2_pressure_guard_view_t pressure_view = {
            .desk = &desk,
            .keyboard = &keyboard,
            .controls_idle = pressure_controls_are_idle(),
            .now_ms = now_ms,
        };
        od2_pressure_guard_action_t pressure_action = { 0 };
        od2_pressure_guard_tick(&pressure_view, &pressure_action);
        if (pressure_action.takeover) {
            takeover_by_pressure_protection(&pressure_action, now_ms);
        }
        apply_pressure_action(&pressure_action);
        const bool pressure_active = pressure_action.active;
        service_desk_operation(now_ms, &desk);
        service_keyboard_operation(now_ms, &keyboard);
        const bool manual_operation_active = s_desk_operation.active || s_keyboard_operation.active;
        if (!pressure_active && !manual_operation_active && (int32_t)(now_ms - s_follow_resume_after_ms) >= 0 &&
            (s_gear_phase == GEAR_IDLE || s_gear_phase == GEAR_COMPLETE ||
             s_gear_phase == GEAR_FAULT)) {
            od2_follow_service_update(&desk, &keyboard, now_ms);
        }
        sync_follow_operation_outcome();
        /* 保护事务进行中不推进档位和待执行桌面动作，避免与急停竞争。 */
        if (!pressure_active) {
            tick_gear();
            service_pending_desk_command();
        }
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
    const esp_err_t pressure_error = od2_pressure_guard_start();
    if (pressure_error != ESP_OK) {
        APP_LOGW(TAG, "Pressure guard start failed: %s", esp_err_to_name(pressure_error));
    }
    (void)od2_follow_service_set_safe_distance(s_app_stored.keyboard_follow_safe_distance_mm);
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
    od2_pressure_guard_stop();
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
