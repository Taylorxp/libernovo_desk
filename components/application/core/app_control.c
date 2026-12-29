/**
 * @file app_control.c
 * @brief 消费所有输入源命令并编排桌面、小桌板、TOF 和随动模块。
 */
#include "app_control.h"
#include "app_control_settings.h"
#include "app_motion_rules.h"
#include "command_history.h"
#include "command_traits.h"
#include "gear.h"
#include "operation.h"
#include "tof_filter.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "app_events.h"
#include "app_log.h"
#include "app_product_limits.h"
#include "desk_service.h"
#include "follow_service.h"
#include "keyboard_service.h"
#include "pressure_guard.h"

enum {
    CONTROL_FOLLOW_RESUME_DELAY_MS = 2000U,
    CONTROL_FOLLOW_HEARTBEAT_MS    = 1000U,
};

/** @brief 有界命令历史，用于同一请求标识的幂等回执。 */

static const char *const TAG = "app_control";
/** @brief Control 单写的 IO 端口、反馈续接、保护和维护门禁。 */
typedef struct control_runtime_context {
    const app_control_io_t *io;
    tof_filter_t            tof_filter;
    uint32_t                follow_resume_after_ms;
    uint32_t                last_follow_desk_sample_ms;
    uint32_t                last_follow_service_ms;
    uint32_t                last_follow_heartbeat_ms;
    bool                    motion_ready_logged;
    bool                    pressure_protection_suppressed;
    bool                    maintenance_active; /**< Control 独占软件运动准入，撤销后仍等后台释放。 */
    bool                    tof_obstacle_triggered;
} control_runtime_context_t;

static control_runtime_context_t control_runtime_;
/* 以下状态只由 Control 读写，worker 永不访问业务命令或设备。 */
static app_control_settings_t settings_;

/** @brief 四类动作事务及跟随终态序号。 */
typedef struct control_operations_context {
    control_operation_t desk_operation;
    control_operation_t keyboard_operation;
    control_operation_t gear_operation;
    /* 保留开启请求到首轮终态，后续自动周期使用内部请求标识。 */
    control_operation_t follow_operation;
    uint32_t            follow_completion_sequence;
} control_operations_context_t;

static control_operations_context_t control_operations_;
/** @brief Control 发布状态序号与手控显示/童锁事实。 */
typedef struct control_observation_context {
    uint32_t hand_gear_save_sequence;
    uint32_t state_change_sequence;
    uint8_t  last_hand_saved_gear;
    bool     hand_child_lock;
} control_observation_context_t;

static control_observation_context_t control_observation_;

/** @brief 有界命令历史及最近一次真实执行结果。 */
typedef struct control_history_context {
    command_history_t     command_history;
    app_command_outcome_t last_command_outcome;
    uint32_t              last_command_os_error;
} control_history_context_t;

static control_history_context_t control_history_;
/* 非随动外伸 TOF 避障：三帧距离历史、触发锁存和外伸方向最小位移判定。 */
static const float tof_outward_min_delta_mm_ = 0.5F;

/** 一次 Control 续接所处理的命令和本轮单调时钟采样；同步使用，不延长命令指针寿命。 */
typedef struct control_step {
    const app_command_t *command;
    uint32_t             now_ms;
} control_step_t;

static void publish_view(void);
static bool execute_command(const app_command_t *command, bool publish);
static void after_dispatch(control_step_t step, bool publish, app_status_t error);
static void finish_effects(control_step_t step, app_status_t error, uint32_t os_error);

/* 取消路径消费随动终态，声明必须早于取消辅助函数。 */
static void prv_service_follow_outcome(void);

/* 计算命令参数指纹，用于识别同一动作标识下的重复请求与参数冲突。 */
static uint32_t prv_command_fingerprint(const app_command_t *command)
{
    return command_history_fingerprint(command);
}

/* 查找具有相同动作标识的历史命令；只有带动作标识的请求才参与全局幂等。 */
static control_command_history_entry_t *prv_find_command_history(const app_command_t *command)
{
    return command_history_find(&control_history_.command_history, command);
}

/* 记录首次收到的命令结果，后续相同标识直接复用该结果。 */
static void prv_record_command_history(const app_command_t *command, app_status_t error, uint32_t os_error)
{
    command_history_record(&control_history_.command_history, command, error, os_error);
}

/* 判断桌面服务是否已具备受理运动命令的运行时状态。 */
static bool desk_motion_ready(void)
{
    desk_snapshot_t desk = { 0 };
    return desk_service_snapshot(&desk) && desk.online;
}

/* 仅在随动需要运行时刷新 TOF 快照，避免关闭模式周期复制。 */
static void refresh_follow_tof_snapshot(void)
{
    tof_status_t tof = { 0 };
    if (!control_runtime_.io->read_tof(&tof)) {
        return;
    }
    follow_service_set_tof_count(tof.slot_count);
    for (size_t index = 0U; index < tof.slot_count; ++index) {
        follow_service_set_tof(&tof.slots[index], index);
    }
}

/* 清除非随动 TOF 三帧中值历史，外伸方向变化或目标丢失后重新积累。 */
static void prv_reset_tof_distance_history(void)
{
    tof_filter_reset(&control_runtime_.tof_filter);
}

/* 读取新鲜 TOF 样本并做三帧中值滤波；明确近障立即返回，无有效样本返回 false。 */
static bool prv_filtered_tof_distance(float *distance_mm, bool *too_close, uint32_t now_ms)
{
    tof_status_t status = { 0 };
    if (!distance_mm || !too_close || !control_runtime_.io->read_tof(&status)) {
        prv_reset_tof_distance_history();
        return false;
    }
    app_distance_sample_t    sample = { 0 };
    const tof_filter_input_t input  = { .slots = status.slots, .slot_count = status.slot_count, .now_ms = now_ms };
    if (!tof_filter_sample(&control_runtime_.tof_filter, &input, &sample))
        return false;
    *distance_mm = sample.distance_mm;
    *too_close   = sample.too_close;
    return true;
}

/* 档位 4 当前为保留空操作，不启动运动或修改正在执行的档位。 */
static bool is_reserved_gear_command(const app_command_t *command)
{
    return command != NULL && (command->type == APP_CMD_DESK_GEAR_RUN || command->type == APP_CMD_DESK_GEAR_SAVE) &&
           command->int_value == 4;
}

/* 广播已统一写入服务层的状态变化，供 BLE 和 adapter 立即刷新。 */
static void publish_state_changed(uint32_t changed_mask)
{
    if (changed_mask == 0U) {
        return;
    }
    const app_state_changed_event_t event = {
        .changed_mask = changed_mask,
        .sequence     = ++control_observation_.state_change_sequence,
    };
    publish_view();
    (void)control_runtime_.io->state(&event);
}

/* 将控制任务内的档位和速度配置复制为 BLE 可安全读取的快照。 */
static void fill_control_snapshot(app_control_snapshot_t *next)
{
    app_control_settings_fill(&settings_, next);
    gear_fill(next);
    next->gear_action.status =
        control_operations_.gear_operation.active ? APP_GEAR_ACTION_RUNNING : control_operations_.gear_operation.result;
    next->gear_action.os_error = control_operations_.gear_operation.os_error;
    (void)snprintf(
        next->gear_action.request_id, sizeof(next->gear_action.request_id), "%s",
        control_operations_.gear_operation.action_id);
    const control_operation_t *active =
        control_operations_.gear_operation.active       ? &control_operations_.gear_operation
        : control_operations_.desk_operation.active     ? &control_operations_.desk_operation
        : control_operations_.keyboard_operation.active ? &control_operations_.keyboard_operation
                                                        : NULL;
    next->command_active      = active != NULL;
    next->active_command_type = active != NULL ? active->command_type : APP_CMD_NONE;
    (void)snprintf(
        next->active_command_id, sizeof(next->active_command_id), "%s", active != NULL ? active->action_id : "");
    next->last_command_outcome  = control_history_.last_command_outcome;
    next->last_command_os_error = control_history_.last_command_os_error;
    /* 童锁由 Control 消费最近一次手控样本，快照没有第二个写者。 */
    next->hand_child_lock = control_observation_.hand_child_lock;
}

/** @brief 仅控制所有者汇总本拍观察，保留独立设备时间与有效性。 */
static void publish_view(void)
{
    app_observation_t view = { 0 };
    view.desk_valid        = desk_service_snapshot(&view.desk);
    view.keyboard_valid    = keyboard_service_snapshot(&view.keyboard);
    view.follow_valid      = follow_service_get_status(&view.follow);
    (void)control_runtime_.io->read_tof(&view.tof);
    pressure_guard_snapshot(&view.pressure);
    fill_control_snapshot(&view.control);
    app_control_settings_fill_diag(&settings_, view.config);
    const app_tray_restore_t *restore = &settings_.tray_restore;
    view.tray_restore                 = (app_tray_restore_diag_t){
                        .state           = restore->state,
                        .last_error      = restore->last_error,
                        .started_ms      = restore->started_ms,
                        .last_attempt_ms = restore->last_attempt_ms,
                        .value           = restore->value,
                        .attempts        = restore->attempts,
    };
    view.hand_saved_gear    = control_observation_.last_hand_saved_gear;
    view.hand_save_sequence = control_observation_.hand_gear_save_sequence;
    view.keyboard_max_mm    = keyboard_service_command_max_mm();
    (void)snprintf(view.keyboard_model, sizeof(view.keyboard_model), "%s", keyboard_service_driver_identifier());
    view.published_ms = control_runtime_.io->now_ms();
    control_runtime_.io->publish_view(&view);
}

/* 记录手控器档位保存成功，供本机数码管显示反馈。 */
static void note_hand_gear_save(uint8_t gear)
{
    control_observation_.last_hand_saved_gear = gear;
    ++control_observation_.hand_gear_save_sequence;
    publish_view();
    APP_LOGD(TAG, "Hand gear save notified gear=%u", (unsigned)gear);
}

/* 发布命令执行结果，BLE 协议层按 request_id 关联回执。 */
static void publish_result_value(const app_command_t *command, app_command_result_t result)
{
    const app_status_t error    = result.error;
    const uint32_t     os_error = result.os_error;
    result.source               = command->source;
    result.request_id           = command->request_id;
    result.trace_id             = command->trace_id;
    result.command_type         = command->type;
    prv_record_command_history(command, error, os_error);
    command_history_expect(&control_history_.command_history, command, result.terminal_expected);
    control_history_.last_command_os_error = os_error;
    if (error != APP_OK) {
        control_history_.last_command_outcome = APP_COMMAND_OUTCOME_REJECTED;
    } else if (
        command_traits(command->type)->operation == APP_OPERATION_IMMEDIATE &&
        (!result.terminal_expected || command_traits(command->type)->scalar == APP_SCALAR_NONE)) {
        control_history_.last_command_outcome = APP_COMMAND_OUTCOME_COMPLETED;
    } else {
        control_history_.last_command_outcome = APP_COMMAND_OUTCOME_NONE;
    }
    publish_view();
    if (!control_runtime_.io->result(&result))
        APP_LOGD(TAG, "Receipt slot closed or stale: id=%lu", (unsigned long)result.request_id);
}

/** @brief 正常实际派发的成功受理需要真实终态；拒绝只需要一份结果。 */
static void publish_result(const app_command_t *command, app_status_t error, uint32_t os_error)
{
    publish_result_value(
        command, (app_command_result_t){ .error = error, .os_error = os_error, .terminal_expected = error == APP_OK });
}

/** @brief 重复配置等未创建新动作的受理只占一个阶段。 */
static void publish_result_only(const app_command_t *command, app_status_t error, uint32_t os_error)
{
    publish_result_value(command, (app_command_result_t){ .error = error, .os_error = os_error });
}

/** @brief 同 action_id 重发仅回放；活动动作保留原请求的终态所有权。
 * 新传输编号若暂未有终态，仅回放受理并释放此次回执槽；完成后再次查询可回放真实终态。
 */
static void replay_command_result(const app_command_t *command, const control_command_history_entry_t *history)
{
    const app_command_result_t result = { .source            = command->source,
                                          .request_id        = command->request_id,
                                          .trace_id          = command->trace_id,
                                          .command_type      = command->type,
                                          .error             = history->error,
                                          .os_error          = history->os_error,
                                          .terminal_expected = history->terminal_valid };
    if (!control_runtime_.io->result(&result))
        APP_LOGD(TAG, "Replay result slot closed or stale");
    if (history->terminal_valid) {
        operation_outcome_t outcome = { .source       = command->source,
                                        .request_id   = command->request_id,
                                        .trace_id     = command->trace_id,
                                        .command_type = history->terminal.command_type,
                                        .error        = history->terminal.error,
                                        .os_error     = history->terminal.os_error,
                                        .outcome      = history->terminal.outcome };
        (void)snprintf(outcome.action_id, sizeof(outcome.action_id), "%s", history->action_id);
        if (!control_runtime_.io->outcome(&outcome))
            APP_LOGD(TAG, "Replay receipt slot closed or stale");
    }
}

/* 把内部错误组合归并为稳定的命令终态。 */

/* 发布已受理动作的最终执行结果，供 adapter 关联原请求。 */
static void publish_operation_outcome(const control_operation_t *operation, app_status_t error, uint32_t os_error)
{
    if (operation == NULL) {
        return;
    }
    const app_command_outcome_t command_outcome = operation_outcome(error, os_error);
    operation_outcome_t         outcome         = {
                        .source       = operation->source,
                        .request_id   = operation->request_id,
                        .trace_id     = operation->trace_id,
                        .command_type = operation->command_type,
                        .error =
            command_outcome == APP_COMMAND_OUTCOME_CANCELED_BY_STOP || command_outcome == APP_COMMAND_OUTCOME_SUPERSEDED
                                ? APP_OK
                                : error,
                        .os_error = os_error,
                        .outcome  = command_outcome,
    };
    (void)snprintf(outcome.action_id, sizeof(outcome.action_id), "%s", operation->action_id);
    command_history_finish(&control_history_.command_history, &outcome);
    publish_view();
    if (!control_runtime_.io->outcome(&outcome))
        APP_LOGD(TAG, "Terminal receipt slot closed or stale: id=%lu", (unsigned long)outcome.request_id);
}

/* 结束一次动作记录并发送终态；重复调用不会重复报告。 */
static void finish_operation(control_operation_t *operation, app_status_t error, uint32_t os_error)
{
    if (!operation_finish(operation, error, os_error))
        return;
    control_history_.last_command_outcome  = operation_outcome(error, os_error);
    control_history_.last_command_os_error = os_error;
    publish_operation_outcome(operation, error, os_error);
    if (operation == &control_operations_.gear_operation) {
        publish_view();
        APP_LOGI(
            TAG, "Gear operation finished status=%u os_error=0x%08lx", (unsigned)operation->result,
            (unsigned long)os_error);
    }
}

/* 记录一条已成功下发的运动命令及其超时截止时间。 */
static void begin_operation(control_operation_t *operation, const app_command_t *command, uint32_t now_ms)
{
    if (!operation || !command)
        return;
    operation_begin(operation, command, now_ms);
    if (operation == &control_operations_.gear_operation) {
        publish_view();
        APP_LOGI(TAG, "Gear action started action_id=%s", operation->action_id);
    }
}

/* 消费一次随动终态；发布后保留 ON，由下一次桌高变化触发新周期。 */
static void prv_service_follow_outcome(void)
{
    follow_service_status_t status = { 0 };
    if (!follow_service_get_status(&status) ||
        status.completion_sequence == control_operations_.follow_completion_sequence) {
        return;
    }
    control_operations_.follow_completion_sequence = status.completion_sequence;
    if (!control_operations_.follow_operation.active) {
        control_operations_.follow_operation = (control_operation_t){
            .active       = true,
            .source       = APP_SOURCE_UNKNOWN,
            .command_type = APP_CMD_FOLLOW_SET,
        };
    }
    APP_LOGI(
        TAG, "Follow outcome request_id=%lu sequence=%lu success=%u os_error=0x%08lx enabled=%u",
        (unsigned long)control_operations_.follow_operation.request_id, (unsigned long)status.completion_sequence,
        (unsigned)status.completion_success, (unsigned long)status.completion_os_error,
        (unsigned)status.follow_enabled);
    finish_operation(&control_operations_.follow_operation, status.completion_error, status.completion_os_error);
    /* 随动状态可由同一业务快照读取。 */
}

/* 更新随动开关，失败时保持原值。 */
static app_status_t set_follow_flags(bool follow_enabled)
{
    const app_status_t error = follow_service_set_enabled(follow_enabled);
    if (error == APP_OK) {
        /* 随动状态可由同一业务快照读取。 */
    }
    return error;
}

/* 取消当前自动随动周期，但保留随动模式开关状态。 */
static void cancel_follow_cycle(void)
{
    follow_service_cancel_cycle();
    prv_service_follow_outcome();
    /* 等待触发时也可能被用户接管，原开启请求必须收到取消终态。 */
    finish_operation(&control_operations_.follow_operation, APP_OK, APP_ERROR_CANCELED_BY_STOP);
}

/* 新命令受理后结束旧随动周期；仅小桌板未被接管时停止旧随动输出。 */
static void abandon_follow_after_replacement(app_command_type_t replacement)
{
    const bool keyboard_owned = replacement == APP_CMD_KEYBOARD_POSITION || replacement == APP_CMD_KEYBOARD_HOME ||
                                replacement == APP_CMD_KEYBOARD_STOP || replacement == APP_CMD_KEYBOARD_EMERGENCY_STOP;
    const bool canceled_by_stop =
        replacement == APP_CMD_DESK_STOP || replacement == APP_CMD_DESK_EMERGENCY_STOP || keyboard_owned;

    follow_service_abandon_cycle(canceled_by_stop);
    if (!keyboard_owned) {
        (void)keyboard_service_stop_motion();
    }
    prv_service_follow_outcome();
    finish_operation(
        &control_operations_.follow_operation, APP_OK,
        canceled_by_stop ? APP_ERROR_CANCELED_BY_STOP : APP_ERROR_SUPERSEDED);
}

/* 根据桌面反馈完成目标、故障或超时判定。 */
static void service_desk_operation(uint32_t now_ms, const desk_snapshot_t *desk)
{
    const operation_completion_t result = operation_desk_step(&control_operations_.desk_operation, desk, now_ms);
    if (result.done)
        finish_operation(&control_operations_.desk_operation, result.error, result.os_error);
}

/* 根据键盘反馈完成目标、阻挡或超时判定。 */
static void service_keyboard_operation(uint32_t now_ms, const keyboard_service_snapshot_t *keyboard)
{
    const operation_completion_t result =
        operation_tray_step(&control_operations_.keyboard_operation, keyboard, now_ms);
    if (result.done)
        finish_operation(&control_operations_.keyboard_operation, result.error, result.os_error);
}

/* 非随动外伸期间用 TOF 近障保护：距离不足或明确近障时停车并上报受阻，不锁存结构上限。 */
static void prv_guard_tof_outward(const keyboard_service_snapshot_t *keyboard, uint32_t now_ms)
{
    if (keyboard == NULL) {
        return;
    }
    /* 仅普通定位外伸受保护；随动自带周期标识和控距逻辑，内收与回零方向放行。 */
    const bool is_outward_motion = keyboard->online && keyboard->origin_valid && keyboard->moving && !keyboard->fault &&
                                   !keyboard->homing_failed && !keyboard->outer_limit_reached &&
                                   keyboard->state != APP_KEYBOARD_HOMING && keyboard->motion_cycle_id == 0U &&
                                   keyboard->target_mm > keyboard->position_mm + tof_outward_min_delta_mm_;
    if (!is_outward_motion) {
        if (control_runtime_.tof_obstacle_triggered) {
            control_runtime_.tof_obstacle_triggered = false;
            APP_LOGI(TAG, "TOF obstacle guard rearmed");
        }
        prv_reset_tof_distance_history();
        return;
    }
    /* 同一轮外伸只停车一次，等待驱动停稳后再重新布防。 */
    if (control_runtime_.tof_obstacle_triggered) {
        return;
    }
    follow_service_status_t follow_status = { 0 };
    if (!follow_service_get_status(&follow_status) || follow_status.follow_safe_distance_mm == 0U) {
        return;
    }
    float distance_mm = NAN;
    bool  too_close   = false;
    if (!prv_filtered_tof_distance(&distance_mm, &too_close, now_ms)) {
        return;
    }
    const float safe_distance_mm = (float)follow_status.follow_safe_distance_mm;
    if (!too_close && distance_mm > safe_distance_mm) {
        return;
    }
    control_runtime_.tof_obstacle_triggered = true;
    (void)keyboard_service_stop_motion();
    APP_LOGW(
        TAG, "TOF obstacle stop: distance_mm=%.1f too_close=%u safe_mm=%.0f target_mm=%.2f position_mm=%.2f",
        (double)distance_mm, (unsigned)too_close, (double)safe_distance_mm, (double)keyboard->target_mm,
        (double)keyboard->position_mm);
    /* 普通位置操作以受阻终态结束，障碍移除后新命令可继续控制外伸。 */
    if (control_operations_.keyboard_operation.active) {
        finish_operation(&control_operations_.keyboard_operation, APP_FAIL, APP_ERROR_TOF_OBSTACLE);
    }
    /* 档位小桌板阶段命中时复用统一故障收尾，停桌面、清档位状态并避免阶段超时后重发同一目标。 */
    if (gear_keyboard_leg()) {
        APP_LOGW(TAG, "Gear keyboard stage stopped by TOF obstacle");
        gear_fail(APP_FAIL, APP_ERROR_TOF_OBSTACLE);
    }
}

/* 取消当前活动档位，并把最近终态档位的延迟取消按幂等成功处理。 */
static app_status_t cancel_gear_request(const char *action_id)
{
    if (action_id == NULL || action_id[0] == '\0') {
        APP_LOGW(TAG, "Gear cancel ignored request_id=%s", action_id != NULL ? action_id : "");
        return APP_ERR_INVALID_STATE;
    }
    if (!control_operations_.gear_operation.active) {
        /* 同一最近终态动作的延迟取消返回成功，避免客户端保留已停止目标。 */
        if (control_operations_.gear_operation.result != APP_GEAR_ACTION_IDLE &&
            strcmp(action_id, control_operations_.gear_operation.action_id) == 0) {
            APP_LOGI(
                TAG, "Gear cancel already satisfied request_id=%s status=%u", action_id,
                (unsigned)control_operations_.gear_operation.result);
            return APP_OK;
        }
        APP_LOGW(TAG, "Gear cancel ignored request_id=%s", action_id);
        return APP_ERR_INVALID_STATE;
    }
    if (strcmp(action_id, control_operations_.gear_operation.action_id) != 0) {
        APP_LOGW(TAG, "Gear cancel ignored request_id=%s", action_id);
        return APP_ERR_INVALID_STATE;
    }
    gear_cancel();
    return APP_OK;
}

/* 处理持续随动模式命令。 */
static app_status_t execute_follow_command(const app_command_t *command)
{
    if (command->type == APP_CMD_FOLLOW_SET) {
        if (!command->bool_value) {
            cancel_follow_cycle();
        }
        const app_status_t error = set_follow_flags(command->bool_value);
        if (error == APP_OK && command->bool_value) {
            gear_abandon(APP_CMD_FOLLOW_SET);
        }
        APP_LOGI(
            TAG, "Follow mode changed enabled=%u request_id=%lu", (unsigned)command->bool_value,
            (unsigned long)command->request_id);
        return error;
    }
    return APP_ERR_INVALID_ARG;
}

/** @brief 显式业务归属，持久化先写类在准入事务处准备。 */
static app_status_t dispatch_command(const app_command_t *command)
{
    switch (command_traits(command->type)->owner) {
    case APP_OWNER_DESK:
        return desk_service_handle(command);
    case APP_OWNER_TRAY:
        return keyboard_service_handle(command);
    case APP_OWNER_FOLLOW:
        switch (command->type) {
        case APP_CMD_FOLLOW_SET:
            return execute_follow_command(command);
        case APP_CMD_FOLLOW_SAFE_DISTANCE:
            return command->int_value < 0 || command->int_value > UINT8_MAX
                       ? APP_ERR_INVALID_ARG
                       : follow_service_set_safe_distance((uint8_t)command->int_value);
        case APP_CMD_FOLLOW_HEIGHT_DELTA:
            return command->int_value < (int32_t)APP_KEYBOARD_FOLLOW_HEIGHT_DELTA_MIN_MM ||
                           command->int_value > (int32_t)APP_KEYBOARD_FOLLOW_HEIGHT_DELTA_MAX_MM
                       ? APP_ERR_INVALID_ARG
                       : follow_service_set_height_delta((uint16_t)command->int_value);
        default:
            break;
        }
        break;
    case APP_OWNER_PRESSURE:
        if (command->type == APP_CMD_PRESSURE_CALIBRATE_A)
            return pressure_guard_calibrate(0U);
        if (command->type == APP_CMD_PRESSURE_CALIBRATE_B)
            return pressure_guard_calibrate(1U);
        break;
    case APP_OWNER_GEAR:
        if (command->type == APP_CMD_DESK_GEAR_RUN)
            return gear_start((uint8_t)command->int_value);
        if (command->type == APP_CMD_DESK_GEAR_CANCEL)
            return cancel_gear_request(command->request_text);
        break;
    default:
        break;
    }
    return APP_ERR_NOT_SUPPORTED;
}

/** 准入裁决分类：隔离门禁判断与回执/分发副作用。 */
typedef struct control_admission {
    enum {
        CONTROL_ADMIT_NULL = 0,
        CONTROL_ADMIT_DISPATCH,
        CONTROL_ADMIT_HISTORY_CONFLICT,
        CONTROL_ADMIT_HISTORY_REPLAY,
        CONTROL_ADMIT_REJECT,
        CONTROL_ADMIT_SETTING_CURRENT,
        CONTROL_ADMIT_RESERVED_GEAR_NOOP,
        CONTROL_ADMIT_PREWRITE,
        CONTROL_ADMIT_SAVE_ONLY,
    } kind;
    enum {
        CONTROL_WARN_NONE = 0,
        CONTROL_WARN_HOMING,
        CONTROL_WARN_PRESSURE,
    } warn;
    app_status_t                     status;
    uint32_t                         os_error;
    control_command_history_entry_t *history;
    bool                             log_motion_ready;
} control_admission_t;

/** @brief 校验小桌板定位/回零命令所需的在线、故障与原点前提。 */
static bool admit_keyboard_ready(const app_command_t *command, uint32_t *os_error)
{
    if (command->type != APP_CMD_KEYBOARD_POSITION && command->type != APP_CMD_KEYBOARD_HOME) {
        return true;
    }
    keyboard_service_snapshot_t keyboard = { 0 };
    (void)keyboard_service_snapshot(&keyboard);
    if (!keyboard.online || keyboard.homing_failed) {
        *os_error = keyboard.homing_failed ? APP_ERROR_KEYBOARD_FAULT : APP_ERROR_KEYBOARD_NOT_HOMED;
        return false;
    }
    if (command->type == APP_CMD_KEYBOARD_POSITION && !keyboard.origin_valid) {
        *os_error = APP_ERROR_KEYBOARD_NOT_HOMED;
        return false;
    }
    return true;
}

/** @brief 查验命令历史是否命中同标识冲突或可重放记录。 */
static bool admit_history_check(const app_command_t *command, control_admission_t *out)
{
    control_command_history_entry_t *history = prv_find_command_history(command);
    if (history == NULL) {
        return false;
    }
    if (history->fingerprint != prv_command_fingerprint(command)) {
        *out = (control_admission_t){
            .kind     = CONTROL_ADMIT_HISTORY_CONFLICT,
            .status   = APP_ERR_INVALID_STATE,
            .os_error = APP_ERROR_COMMAND_ID_CONFLICT,
        };
        return true;
    }
    *out = (control_admission_t){ .kind = CONTROL_ADMIT_HISTORY_REPLAY, .history = history };
    return true;
}

/** @brief 严格按既有优先级执行命令准入校验；除首次就绪日志标记外无外部副作用。 */
static control_admission_t admit_command(const app_command_t *command)
{
    if (command == NULL) {
        return (control_admission_t){ .kind = CONTROL_ADMIT_NULL };
    }
    control_admission_t hit = { 0 };
    if (admit_history_check(command, &hit)) {
        return hit;
    }
    if (control_runtime_.maintenance_active && command->type != APP_CMD_STATE_QUERY && !app_command_is_stop(command)) {
        return (control_admission_t){ .kind     = CONTROL_ADMIT_REJECT,
                                      .status   = APP_ERR_INVALID_STATE,
                                      .os_error = APP_ERROR_BUSY };
    }
    if (command->type != APP_CMD_STATE_QUERY && !app_command_is_stop(command) && keyboard_service_is_homing()) {
        return (control_admission_t){
            .kind     = CONTROL_ADMIT_REJECT,
            .status   = APP_ERR_INVALID_STATE,
            .os_error = APP_ERROR_HOMING_IN_PROGRESS,
            .warn     = CONTROL_WARN_HOMING,
        };
    }
    const app_setting_plan_t setting_plan = app_control_settings_plan(&settings_, command);
    if (setting_plan == APP_SETTING_CURRENT) {
        return (control_admission_t){ .kind = CONTROL_ADMIT_SETTING_CURRENT };
    }
    if (is_reserved_gear_command(command)) {
        return (control_admission_t){ .kind = CONTROL_ADMIT_RESERVED_GEAR_NOOP };
    }
    /* 压力膜保护进行中拒绝新的运动命令；停止命令放行并请求取消回升。 */
    if (pressure_guard_blocks_command(command)) {
        return (control_admission_t){
            .kind     = CONTROL_ADMIT_REJECT,
            .status   = APP_ERR_INVALID_STATE,
            .os_error = APP_ERROR_PRESSURE_PROTECTION,
            .warn     = CONTROL_WARN_PRESSURE,
        };
    }
    const command_traits_t *traits = command_traits(command->type);
    const bool is_guarded_motion   = (traits->flags & APP_TRAIT_DESK_READY) != 0U && !app_command_is_stop(command);
    if (is_guarded_motion && !desk_motion_ready()) {
        return (control_admission_t){ .kind     = CONTROL_ADMIT_REJECT,
                                      .status   = APP_ERR_INVALID_STATE,
                                      .os_error = APP_ERROR_BUSY };
    }
    bool log_motion_ready = false;
    if (is_guarded_motion && (traits->flags & APP_TRAIT_DESK_MOTION) && !control_runtime_.motion_ready_logged) {
        control_runtime_.motion_ready_logged = true;
        log_motion_ready                     = true;
    }
    uint32_t keyboard_error = APP_ERROR_NONE;
    if (!admit_keyboard_ready(command, &keyboard_error)) {
        return (control_admission_t){
            .kind             = CONTROL_ADMIT_REJECT,
            .status           = APP_ERR_INVALID_STATE,
            .os_error         = keyboard_error,
            .log_motion_ready = log_motion_ready,
        };
    }
    if (traits->flags & APP_TRAIT_PREWRITE) {
        return (control_admission_t){ .kind = CONTROL_ADMIT_PREWRITE, .log_motion_ready = log_motion_ready };
    }
    if (setting_plan == APP_SETTING_SAVE_ONLY) {
        return (control_admission_t){ .kind = CONTROL_ADMIT_SAVE_ONLY, .log_motion_ready = log_motion_ready };
    }
    return (control_admission_t){ .kind = CONTROL_ADMIT_DISPATCH, .log_motion_ready = log_motion_ready };
}

/** @brief 统一处理非普通分发结果（历史重放、拒绝回执、预写持久化与补写续接）。 */
static void handle_non_dispatch_decision(
    const app_command_t *command, const control_admission_t *decision, bool publish, uint32_t now_ms)
{
    switch (decision->kind) {
    case CONTROL_ADMIT_HISTORY_CONFLICT:
        if (publish) {
            publish_result(command, decision->status, decision->os_error);
        }
        APP_LOGW(TAG, "Command rejected: request id reused with different payload type=%u", (unsigned)command->type);
        return;
    case CONTROL_ADMIT_HISTORY_REPLAY:
        if (publish) {
            replay_command_result(command, decision->history);
        }
        APP_LOGI(TAG, "Duplicate command returned from history type=%u", (unsigned)command->type);
        return;
    case CONTROL_ADMIT_SETTING_CURRENT:
        if (publish) {
            publish_result_only(command, APP_OK, APP_ERROR_NONE);
        }
        APP_LOGI(TAG, "Duplicate setting ignored type=%u value=%ld", (unsigned)command->type, (long)command->int_value);
        return;
    case CONTROL_ADMIT_RESERVED_GEAR_NOOP: {
        control_operation_t noop = { 0 };
        begin_operation(&noop, command, now_ms);
        if (publish) {
            publish_result(command, APP_OK, APP_ERROR_NONE);
        }
        finish_operation(&noop, APP_OK, APP_ERROR_NONE);
        APP_LOGD(TAG, "Gear 4 reserved no-op");
        return;
    }
    case CONTROL_ADMIT_REJECT:
        if (publish) {
            publish_result(command, decision->status, decision->os_error);
        }
        if (decision->warn == CONTROL_WARN_HOMING) {
            APP_LOGW(TAG, "Command rejected during homing calibration type=%u", (unsigned)command->type);
        } else if (decision->warn == CONTROL_WARN_PRESSURE) {
            APP_LOGW(TAG, "Command blocked by pressure protection type=%u", (unsigned)command->type);
        }
        return;
    case CONTROL_ADMIT_PREWRITE: {
        app_persist_request_t     request = { .type = command->type };
        app_status_t              error   = command->type == APP_CMD_PRESSURE_LEVEL
                                                ? pressure_guard_prepare_level((uint8_t)command->int_value, &request.value)
                                                : gear_prepare_save((uint8_t)command->int_value, &request);
        const app_setting_write_t write   = { .command = *command, .publish = publish };
        if (!(error == APP_OK && app_control_settings_submit(&settings_, &write, &request))) {
            after_dispatch(
                (control_step_t){ .command = command, .now_ms = now_ms }, publish,
                error == APP_OK ? APP_ERR_INVALID_STATE : error);
        }
        return;
    }
    case CONTROL_ADMIT_SAVE_ONLY:
        /* 新动作标识且设备已受理同值，但上次未确定落盘。只补写，无需再次驱动。 */
        after_dispatch((control_step_t){ .command = command, .now_ms = now_ms }, publish, APP_OK);
        return;
    default:
        return;
    }
}

/* 统一准入、幂等和输出续接。 */
static bool execute_command(const app_command_t *command, bool publish)
{
    if (command == NULL) {
        return false;
    }
    const control_admission_t decision = admit_command(command);
    if (decision.log_motion_ready) {
        APP_LOGI(TAG, "Desk motion input ready");
    }
    /* 历史命中路径沿用原语义，在读取时钟前直接返回。 */
    if (decision.kind == CONTROL_ADMIT_HISTORY_CONFLICT || decision.kind == CONTROL_ADMIT_HISTORY_REPLAY) {
        handle_non_dispatch_decision(command, &decision, publish, 0U);
        return false;
    }
    const uint32_t now_ms = control_runtime_.io->now_ms();
    if (decision.kind != CONTROL_ADMIT_DISPATCH) {
        handle_non_dispatch_decision(command, &decision, publish, now_ms);
        return false;
    }
    const app_status_t error = dispatch_command(command);
    after_dispatch((control_step_t){ .command = command, .now_ms = now_ms }, publish, error);
    return error == APP_OK;
}

/** 完成设备侧受理后保留 A 的 ACK 时点；档位保存、压力等级的调用点在 durable completion 之后。 */
static void after_dispatch(control_step_t step, bool publish, app_status_t error)
{
    const app_command_t *command  = step.command;
    const uint32_t       now_ms   = step.now_ms;
    uint32_t             os_error = error == APP_OK                 ? APP_ERROR_NONE
                                    : error == APP_ERR_NOT_FINISHED ? APP_ERROR_BUSY
                                                                    : APP_ERROR_UNSUPPORTED;
    if (command->type == APP_CMD_FOLLOW_SET && error != APP_OK) {
        os_error = APP_ERROR_BUSY;
    }
    if (publish) {
        /* 校验和异步提交完成后立即回执，后续接管、状态刷新和持久化不占用受理时延。 */
        publish_result(command, error, os_error);
    }
    if (error != APP_OK) {
        APP_LOGW(TAG, "Command rejected type=%u error=%s", (unsigned)command->type, app_status_name(error));
        if (!publish) {
            control_operation_t failed = { 0 };
            begin_operation(&failed, command, now_ms);
            finish_operation(&failed, error, os_error);
        }
        return;
    }
    const command_traits_t *traits = command_traits(command->type);
    if (traits->flags & APP_TRAIT_MANUAL_TAKEOVER) {
        const bool cancels_automatic_cycle = (traits->flags & APP_TRAIT_CANCEL_FOLLOW) != 0U;
        gear_abandon(command->type);
        if (cancels_automatic_cycle) {
            abandon_follow_after_replacement(command->type);
            control_runtime_.follow_resume_after_ms = now_ms + CONTROL_FOLLOW_RESUME_DELAY_MS;
        }
    }
    const uint32_t finish_error = app_command_is_stop(command) ? APP_ERROR_CANCELED_BY_STOP : APP_ERROR_SUPERSEDED;
    if (command->type == APP_CMD_DESK_GEAR_RUN) {
        finish_operation(&control_operations_.desk_operation, APP_OK, APP_ERROR_SUPERSEDED);
        finish_operation(&control_operations_.keyboard_operation, APP_OK, APP_ERROR_SUPERSEDED);
    }
    if (traits->operation == APP_OPERATION_DESK) {
        finish_operation(&control_operations_.desk_operation, APP_OK, finish_error);
    }
    if (traits->operation == APP_OPERATION_TRAY) {
        finish_operation(&control_operations_.keyboard_operation, APP_OK, finish_error);
    }
    if (command->type == APP_CMD_DESK_GEAR_RUN) {
        APP_LOGI(
            TAG, "Gear run accepted source=%u gear=%u request_id=%lu", (unsigned)command->source,
            (unsigned)command->int_value, (unsigned long)command->request_id);
        if (!(command->intent_flags & APP_INTENT_SUPPRESS_REBROADCAST)) {
            const app_mesh_gear_event_t gear_event = { .gear = (uint8_t)command->int_value };
            (void)control_runtime_.io->gear(&gear_event);
        }
    }
    if (traits->scalar != APP_SCALAR_NONE) {
        app_control_settings_applied(&settings_, command->type, (uint16_t)command->int_value);
        const app_setting_write_t   write   = { .command = *command, .publish = publish };
        const app_persist_request_t request = { .type = command->type, .value = (uint16_t)command->int_value };
        if (app_control_settings_submit(&settings_, &write, &request))
            return;
        error = APP_ERR_INVALID_STATE;
    }
    finish_effects(step, error, os_error);
}

/** 单写者消费实际结果；后台不会操作运动、保护或客户端 ACK。 */
static void finish_effects(control_step_t step, app_status_t error, uint32_t os_error)
{
    const app_command_t    *command           = step.command;
    const uint32_t          now_ms            = step.now_ms;
    const command_traits_t *traits            = command_traits(command->type);
    const uint32_t          state_change_mask = traits->changed_mask;
    publish_view();
    if (state_change_mask != 0U) {
        publish_state_changed(state_change_mask);
    }
    if (error != APP_OK) {
        APP_LOGW(TAG, "Command rejected type=%u error=%s", (unsigned)command->type, app_status_name(error));
        /* 原受理回执已发布；终态失败只写入终态，不得改写受理结果。 */
        control_operation_t failed = { 0 };
        begin_operation(&failed, command, now_ms);
        finish_operation(&failed, error, os_error);
        return;
    }
    if (command->type == APP_CMD_DESK_GEAR_SAVE && (command->intent_flags & APP_INTENT_LOCAL_SAVE_INDICATION)) {
        note_hand_gear_save((uint8_t)command->int_value);
    }
    desk_snapshot_t pressure_desk = { 0 };
    (void)desk_service_snapshot(&pressure_desk);
    pressure_guard_note_motion(command, &pressure_desk);
    if (traits->operation == APP_OPERATION_DESK) {
        begin_operation(&control_operations_.desk_operation, command, now_ms);
    } else if (traits->operation == APP_OPERATION_TRAY) {
        begin_operation(&control_operations_.keyboard_operation, command, now_ms);
        if (command->type == APP_CMD_KEYBOARD_HOME) {
            control_operations_.keyboard_operation.target_mm = 0.0F;
        } else {
            control_operations_.keyboard_operation.target_mm =
                fminf(command->float_value, keyboard_service_command_max_mm());
        }
    } else if (traits->operation == APP_OPERATION_GEAR) {
        begin_operation(&control_operations_.gear_operation, command, now_ms);
    } else if (traits->operation == APP_OPERATION_FOLLOW && command->bool_value) {
        /* 先发布受理结果，再等待本轮完成，不能立即成功并丢失原请求标识。 */
        finish_operation(&control_operations_.follow_operation, APP_OK, APP_ERROR_SUPERSEDED);
        begin_operation(&control_operations_.follow_operation, command, now_ms);
        APP_LOGI(TAG, "Follow request retained request_id=%lu", (unsigned long)command->request_id);
    } else {
        control_operation_t immediate = { 0 };
        begin_operation(&immediate, command, now_ms);
        finish_operation(&immediate, APP_OK, APP_ERROR_NONE);
    }
}

/* 判断控制层当前没有档位或已受理动作，供压力膜候选窗口使用。 */
static bool pressure_controls_are_idle(void)
{
    const bool gear_active = gear_is_active();

    return !gear_active && !control_operations_.gear_operation.active && !control_operations_.desk_operation.active &&
           !control_operations_.keyboard_operation.active;
}

/** @brief 当前控制拍首个阻止维护的原因；保持原判定及短路顺序。 */
app_maintenance_reason_t app_control_maintenance_reason(uint32_t now_ms)
{
    desk_snapshot_t             desk     = { 0 };
    keyboard_service_snapshot_t keyboard = { 0 };
    follow_service_status_t     follow   = { 0 };

    if (app_control_settings_pending(&settings_))
        return APP_MAINT_REASON_PERSISTENCE_PENDING;
    if (!pressure_controls_are_idle())
        return APP_MAINT_REASON_CONTROL_BUSY;
    if (keyboard_service_is_homing())
        return APP_MAINT_REASON_TRAY_HOMING;
    if (!pressure_guard_maintenance_safe())
        return APP_MAINT_REASON_PRESSURE_GUARD;
    if (!desk_service_snapshot(&desk))
        return APP_MAINT_REASON_DESK_SNAPSHOT;
    if (!desk.online)
        return APP_MAINT_REASON_DESK_OFFLINE;
    if (!desk.height_valid)
        return APP_MAINT_REASON_DESK_HEIGHT;
    if (desk.moving)
        return APP_MAINT_REASON_DESK_MOVING;
    if (desk.error_valid && desk.error_code != 0U)
        return APP_MAINT_REASON_DESK_FAULT;
    /* 桌面静止查询 1 s；小桌板位置/速度按短周期反馈，超过原窗口拒绝维护。 */
    if (now_ms - desk.sampled_ms > 1500U)
        return APP_MAINT_REASON_DESK_STALE;
    if (!keyboard_service_snapshot(&keyboard))
        return APP_MAINT_REASON_TRAY_SNAPSHOT;
    if (!keyboard.online)
        return APP_MAINT_REASON_TRAY_OFFLINE;
    if (!keyboard.origin_valid)
        return APP_MAINT_REASON_TRAY_ORIGIN;
    if (!keyboard.position_valid)
        return APP_MAINT_REASON_TRAY_POSITION;
    if (keyboard.fault)
        return APP_MAINT_REASON_TRAY_FAULT;
    if (keyboard.moving)
        return APP_MAINT_REASON_TRAY_MOVING;
    if (!keyboard.idle_mode_verified)
        return APP_MAINT_REASON_TRAY_IDLE_MODE;
    if (keyboard.velocity_sampled_ms == 0U)
        return APP_MAINT_REASON_TRAY_VELOCITY_MISSING;
    if (now_ms - keyboard.velocity_sampled_ms > 500U)
        return APP_MAINT_REASON_TRAY_VELOCITY_STALE;
    if (keyboard.position_sampled_ms == 0U)
        return APP_MAINT_REASON_TRAY_POSITION_MISSING;
    if (now_ms - keyboard.position_sampled_ms > 500U)
        return APP_MAINT_REASON_TRAY_POSITION_STALE;
    /* 反向比较不得把 NaN 当作已经停稳。 */
    if (!(fabsf(keyboard.velocity_rpm) <= 0.01F))
        return APP_MAINT_REASON_TRAY_NOT_STOPPED;
    if (!follow_service_get_status(&follow))
        return APP_MAINT_REASON_FOLLOW_SNAPSHOT;
    if (follow.cycle_active)
        return APP_MAINT_REASON_FOLLOW_ACTIVE;
    return APP_MAINT_REASON_NONE;
}

void app_control_maintenance_set(bool active)
{
    control_runtime_.maintenance_active = active;
    keyboard_service_suspend_auto_home(active);
}

/* 压力膜保护接管时取消旧运动、档位和当前随动周期，但不关闭随动模式开关。 */
static void takeover_by_pressure_protection(const pressure_guard_action_t *action, uint32_t now_ms)
{
    /* 急停桌面或原生回退都会终止当前桌面动作，需结束其操作记录。 */
    if (action->stop_desk || action->retract_desk) {
        finish_operation(&control_operations_.desk_operation, APP_OK, APP_ERROR_CANCELED_BY_STOP);
    }
    finish_operation(&control_operations_.keyboard_operation, APP_OK, APP_ERROR_CANCELED_BY_STOP);
    gear_cancel();
    /* 压力保护只取消当前随动周期并重置基准，跟随模式保持开启，仅用户主动操作才关闭。 */
    cancel_follow_cycle();
    APP_LOGW(
        TAG, "Pressure protection takeover stop_desk=%u retract_desk=%u follow_enabled=%u at %lu ms",
        (unsigned)action->stop_desk, (unsigned)action->retract_desk, (unsigned)prv_is_follow_enabled(),
        (unsigned long)now_ms);
}

/* 将压力膜保护组件本拍动作转换为桌面和小桌板服务的直接调用。 */
static void apply_pressure_action(const pressure_guard_action_t *action)
{
    if (action->stop_desk) {
        const app_command_t stop = {
            .type   = APP_CMD_DESK_EMERGENCY_STOP,
            .source = APP_SOURCE_UNKNOWN,
        };

        (void)desk_service_handle(&stop);
    }
    if (action->stop_keyboard) {
        (void)keyboard_service_emergency_stop();
    }
    if (action->retract_desk) {
        const app_command_t retract = {
            .type   = APP_CMD_DESK_OBSTACLE_RETRACT,
            .source = APP_SOURCE_UNKNOWN,
        };

        (void)desk_service_handle(&retract);
    }
}

/* 仅随动周期进行时临时关闭压力膜保护，桌面停止且随动周期结束后再恢复，短按微调不关闭。 */
static void prv_sync_pressure_protection(const desk_snapshot_t *desk, uint32_t now_ms)
{
    follow_service_status_t follow              = { 0 };
    const bool              follow_status_valid = follow_service_get_status(&follow);
    /* 只有桌高变化触发随动周期后才关闭，未触发随动的桌面运动全程保持压力膜防撞。 */
    const bool follow_active = follow_status_valid && follow.follow_enabled && follow.cycle_active;
    bool       suppressed    = control_runtime_.pressure_protection_suppressed;

    if (!suppressed) {
        suppressed = follow_active;
    } else if (!desk->moving && !(follow_status_valid && follow.cycle_active)) {
        /* 桌面已停且随动周期已结束，恢复越限保护并重新累计连续确认采样。 */
        suppressed = false;
    }
    if (suppressed == control_runtime_.pressure_protection_suppressed) {
        return;
    }
    control_runtime_.pressure_protection_suppressed = suppressed;
    pressure_guard_set_protection_enabled(!suppressed);
    APP_LOGI(
        TAG, "Pressure protection switch suppressed=%u follow_enabled=%u cycle=%u desk_moving=%u at %lu ms",
        (unsigned)suppressed, (unsigned)(follow_status_valid && follow.follow_enabled),
        (unsigned)(follow_status_valid && follow.cycle_active), (unsigned)desk->moving, (unsigned long)now_ms);
}

/** 取走唯一完成结果，事务令牌未回收前不消费新的普通命令。 */
void app_control_complete_persistence(const app_persist_request_t *request, app_status_t error)
{
    const app_setting_write_t *write = app_control_settings_complete(&settings_, request, error);
    if (!write)
        return;
    const uint32_t now = control_runtime_.io->now_ms();
    if (command_traits(write->command.type)->flags & APP_TRAIT_PREWRITE) {
        if (error == APP_OK && request->type == APP_CMD_DESK_GEAR_SAVE) {
            gear_apply_saved(request);
            APP_LOGI(TAG, "Gear persisted gear=%u", (unsigned)write->command.int_value);
        } else if (error == APP_OK && request->type == APP_CMD_PRESSURE_LEVEL) {
            pressure_guard_apply_saved_level(request->value);
        }
        after_dispatch((control_step_t){ .command = &write->command, .now_ms = now }, write->publish, error);
    } else {
        finish_effects((control_step_t){ .command = &write->command, .now_ms = now }, error, APP_ERROR_NONE);
    }
}

/** @copydoc app_control_pending */
bool app_control_pending(void)
{
    return app_control_settings_pending(&settings_);
}

/** @copydoc app_control_process */
bool app_control_process(const app_command_t *command, bool canceled)
{
    if (!command)
        return false;
    if (canceled && prv_find_command_history(command) == NULL) {
        publish_result(command, APP_ERR_INVALID_STATE, APP_ERROR_CANCELED_BY_STOP);
        return false;
    }
    return execute_command(command, true);
}

/** @copydoc app_control_hand_lock */
void app_control_hand_lock(bool locked)
{
    control_observation_.hand_child_lock = locked;
    publish_view();
}

/** @brief 启动恢复只走原有配置入口，不生成动作、持久化或额外执行者。 */
static app_status_t apply_restored_tray_speed(const app_command_t *command)
{
    if (pressure_guard_blocks_command(command))
        return APP_ERR_INVALID_STATE;
    return keyboard_service_handle(command);
}

/** @brief 在所有本拍保护、运动和随动工作之后处理启动配置，不抢占它们的设备邮箱。 */
static void service_startup_restore(const keyboard_service_snapshot_t *keyboard, bool pressure_active, uint32_t now_ms)
{
    if (settings_.tray_restore.state != APP_TRAY_RESTORE_PENDING)
        return;
    const bool ready = !control_runtime_.maintenance_active && !pressure_active &&
                       !app_control_settings_pending(&settings_) && pressure_controls_are_idle() &&
                       follow_service_schedule_mode() != APP_FOLLOW_SCHEDULE_ACTIVE && !keyboard_service_is_homing() &&
                       keyboard_service_is_ready() && keyboard->online && keyboard->origin_valid &&
                       keyboard->position_valid && !keyboard->moving && !keyboard->fault && !keyboard->fault_latched &&
                       !keyboard->homing_failed && !keyboard->outer_limit_reached && keyboard->idle_mode_verified &&
                       keyboard->velocity_sampled_ms != 0U && now_ms - keyboard->velocity_sampled_ms <= 500U &&
                       keyboard->position_sampled_ms != 0U && now_ms - keyboard->position_sampled_ms <= 500U &&
                       fabsf(keyboard->velocity_rpm) <= 0.01F;
    if (app_control_settings_restore_step(&settings_, now_ms, ready)) {
        const app_tray_restore_t *restore = &settings_.tray_restore;
        if (restore->state == APP_TRAY_RESTORE_APPLIED) {
            APP_LOGI(
                TAG, "Startup tray speed accepted rpm=%u attempts=%u", (unsigned)restore->value,
                (unsigned)restore->attempts);
        } else {
            APP_LOGW(
                TAG, "Startup tray speed not accepted rpm=%u state=%u attempts=%u error=%s", (unsigned)restore->value,
                (unsigned)restore->state, (unsigned)restore->attempts, app_status_name(restore->last_error));
        }
    }
}

/** @brief 汇总当前控制拍是否应推进随动：保护/手动/维护期间均暂停。 */
static bool should_service_follow(
    const desk_snapshot_t *desk, bool pressure_active, follow_schedule_mode_t follow_schedule, uint32_t now_ms)
{
    if (control_runtime_.maintenance_active || follow_schedule == APP_FOLLOW_SCHEDULE_OFF ||
        control_operations_.keyboard_operation.active || pressure_active) {
        return false;
    }
    if ((int32_t)(now_ms - control_runtime_.follow_resume_after_ms) < 0) {
        return false;
    }
    if (follow_service_has_immediate_update()) {
        return true;
    }
    const bool desk_sample_changed =
        desk->height_valid && desk->sampled_ms != control_runtime_.last_follow_desk_sample_ms;
    const bool follow_heartbeat_due =
        follow_schedule == APP_FOLLOW_SCHEDULE_WAIT_DESK_SAMPLE &&
        (control_runtime_.last_follow_heartbeat_ms == 0U ||
         now_ms - control_runtime_.last_follow_heartbeat_ms >= CONTROL_FOLLOW_HEARTBEAT_MS);
    const bool active_follow_due = follow_schedule == APP_FOLLOW_SCHEDULE_ACTIVE &&
                                   (control_runtime_.last_follow_service_ms == 0U ||
                                    now_ms - control_runtime_.last_follow_service_ms >= APP_FOLLOW_ACTIVE_TICK_MS);
    return (follow_schedule == APP_FOLLOW_SCHEDULE_WAIT_DESK_SAMPLE && desk_sample_changed) || follow_heartbeat_due ||
           active_follow_due;
}

/** @copydoc app_control_tick */
void app_control_tick(uint32_t now_ms)
{
    desk_snapshot_t             desk     = { 0 };
    keyboard_service_snapshot_t keyboard = { 0 };
    (void)desk_service_snapshot(&desk);
    (void)keyboard_service_snapshot(&keyboard);
    /* 非随动外伸用 TOF 近障保护，命中后停车并上报受阻，不锁存外端结构极限。 */
    prv_guard_tof_outward(&keyboard, now_ms);
    /* 随动周期进行期间临时关闭压力膜越限保护，避免受力变化误触发遇阻回退。 */
    prv_sync_pressure_protection(&desk, now_ms);
    /* 压力膜每 20 ms 采样一次，并在越限时要求急停或回升。 */
    const pressure_guard_view_t pressure_view = {
        .desk          = &desk,
        .keyboard      = &keyboard,
        .controls_idle = pressure_controls_are_idle(),
        .now_ms        = now_ms,
    };
    pressure_guard_action_t pressure_action = { 0 };
    pressure_guard_tick(&pressure_view, &pressure_action);
    if (pressure_action.takeover) {
        takeover_by_pressure_protection(&pressure_action, now_ms);
    }
    apply_pressure_action(&pressure_action);
    const bool pressure_active = pressure_action.active;
    service_desk_operation(now_ms, &desk);
    service_keyboard_operation(now_ms, &keyboard);
    const follow_schedule_mode_t follow_schedule = follow_service_schedule_mode();
    /* 压力膜保护接管期间暂停随动调度，避免与急停和回升竞争。 */
    const bool service_follow = should_service_follow(&desk, pressure_active, follow_schedule, now_ms);
    if (service_follow) {
        refresh_follow_tof_snapshot();
        control_runtime_.last_follow_desk_sample_ms = desk.sampled_ms;
        control_runtime_.last_follow_service_ms     = now_ms;
        control_runtime_.last_follow_heartbeat_ms   = now_ms;
        follow_service_update(&desk, &keyboard, now_ms);
    } else if (follow_schedule == APP_FOLLOW_SCHEDULE_OFF) {
        control_runtime_.last_follow_heartbeat_ms = 0U;
    }
    /* 取消路径与正常调度均经过同一终态消费入口。 */
    prv_service_follow_outcome();
    /* 保护事务进行中不推进档位，避免与急停竞争。 */
    if (!control_runtime_.maintenance_active && !pressure_active) {
        gear_tick();
    }
    service_startup_restore(&keyboard, pressure_active || desk.moving, now_ms);
    publish_view();
}

/** @brief 档位动作跟踪由统一 Control 操作记录拥有。 */
static bool gear_action_active(uint32_t *started_ms)
{
    if (started_ms)
        *started_ms = control_operations_.gear_operation.started_ms;
    return control_operations_.gear_operation.active;
}

/** @brief 档位模块只报告终态，Control 统一关联请求标识并发布。 */
static void gear_action_finish(app_status_t error, uint32_t os_error)
{
    finish_operation(&control_operations_.gear_operation, error, os_error);
}

/** @brief 档位时钟使用同一已注入的单调来源。 */
static uint32_t gear_now_ms(void)
{
    return control_runtime_.io->now_ms();
}

static const gear_io_t gear_io_ = {
    .now_ms  = gear_now_ms,
    .active  = gear_action_active,
    .finish  = gear_action_finish,
    .changed = publish_view,
};

/** @copydoc app_control_prepare */
bool app_control_prepare(const app_control_config_t *config, const app_control_io_t *io)
{
    if (!config || !io || !io->now_ms || !io->read_tof || !io->publish_view || !io->result || !io->outcome ||
        !io->state || !io->gear || !io->persist)
        return false;
    control_runtime_.io              = io;
    control_history_.command_history = (command_history_t){ 0 };
    app_control_settings_init(&settings_, config, io->persist);
    const app_status_t pressure_error =
        pressure_guard_start(config->pressure_read, config->pressure_delta_raw, config->pressure_restore_error);
    if (pressure_error != APP_OK) {
        APP_LOGW(TAG, "Pressure guard start failed: %s", app_status_name(pressure_error));
    }
    if (follow_service_set_safe_distance(config->keyboard_follow_safe_distance_mm) == APP_OK)
        app_control_settings_applied(
            &settings_, APP_CMD_FOLLOW_SAFE_DISTANCE, config->keyboard_follow_safe_distance_mm);
    if (follow_service_set_height_delta(config->keyboard_follow_height_delta_mm) == APP_OK)
        app_control_settings_applied(&settings_, APP_CMD_FOLLOW_HEIGHT_DELTA, config->keyboard_follow_height_delta_mm);
    gear_configure(config->gear_height_mm, config->gear_keyboard_tenth_mm, &gear_io_);
    control_observation_.hand_child_lock = false;
    app_control_settings_restore_begin(&settings_, io->now_ms(), apply_restored_tray_speed);
    if (settings_.tray_restore.state == APP_TRAY_RESTORE_FAILED)
        APP_LOGW(TAG, "Startup tray speed intent invalid rpm=%u", (unsigned)config->keyboard_speed_rpm);
    if (config->desk_speed_limit_valid) {
        const app_command_t limit_command = {
            .type      = APP_CMD_DESK_SPEED_LIMIT,
            .source    = APP_SOURCE_UNKNOWN,
            .int_value = config->desk_speed_limit,
        };
        if (desk_service_handle(&limit_command) == APP_OK)
            app_control_settings_applied(&settings_, limit_command.type, config->desk_speed_limit);
    }
    if (config->desk_run_speed_valid) {
        const app_command_t run_command = {
            .type      = APP_CMD_DESK_RUN_SPEED,
            .source    = APP_SOURCE_UNKNOWN,
            .int_value = config->desk_run_speed,
        };
        if (desk_service_handle(&run_command) == APP_OK)
            app_control_settings_applied(&settings_, run_command.type, config->desk_run_speed);
    }
    return true;
}

/** @copydoc app_control_activate */
void app_control_activate(bool persistence_online)
{
    control_runtime_.maintenance_active = false;
    app_control_settings_online(&settings_, persistence_online);
    control_runtime_.motion_ready_logged            = false;
    control_runtime_.pressure_protection_suppressed = false;
    /* 复位非随动 TOF 避障历史和触发锁存，重复启动不继承旧状态。 */
    control_runtime_.tof_obstacle_triggered = false;
    prv_reset_tof_distance_history();
    control_runtime_.last_follow_heartbeat_ms   = 0U;
    control_runtime_.last_follow_service_ms     = 0U;
    control_runtime_.last_follow_desk_sample_ms = 0U;
    control_runtime_.follow_resume_after_ms     = 0U;
    control_operations_.follow_operation        = (control_operation_t){ 0 };
    follow_service_status_t follow_status       = { 0 };
    if (follow_service_get_status(&follow_status)) {
        control_operations_.follow_completion_sequence = follow_status.completion_sequence;
    }
    publish_view();
    APP_LOGI(
        TAG, "Follow outcome tracking started sequence=%lu",
        (unsigned long)control_operations_.follow_completion_sequence);
}

/** @copydoc app_control_deactivate */
void app_control_deactivate(void)
{
    control_runtime_.maintenance_active = false;
    app_control_settings_online(&settings_, false);
    app_control_settings_restore_cancel(&settings_);
    pressure_guard_stop();
    control_runtime_.pressure_protection_suppressed = false;
    /* 停止控制组件时清除非随动 TOF 避障状态，避免下次启动误用旧样本。 */
    control_runtime_.tof_obstacle_triggered = false;
    prv_reset_tof_distance_history();
    /* 任务退出后取消随动并结束未完成请求，防止重复启动继承旧请求。 */
    cancel_follow_cycle();
    APP_LOGI(TAG, "Follow outcome tracking stopped");
}
