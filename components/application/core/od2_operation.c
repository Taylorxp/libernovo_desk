/** @file od2_operation.c @brief 动作受理与物理观察分离；停止由新鲜反馈判定，而不是邮箱提交成功。 */
#include "od2_operation.h"
#include "od2_motion_rules.h"
#include <stdio.h>
#include <stdlib.h>

enum {
    CONTROL_DESK_OPERATION_TIMEOUT_MS     = 65000U,
    CONTROL_KEYBOARD_OPERATION_TIMEOUT_MS = 140000U,
    CONTROL_STOP_CONFIRM_TIMEOUT_MS       = 5000U
};

od2_command_outcome_t od2_operation_outcome(od2_status_t error, uint32_t os_error)
{
    if (os_error == OD2_ERROR_CANCELED_BY_STOP)
        return OD2_COMMAND_OUTCOME_CANCELED_BY_STOP;
    if (os_error == OD2_ERROR_SUPERSEDED)
        return OD2_COMMAND_OUTCOME_SUPERSEDED;
    return error == OD2_OK ? OD2_COMMAND_OUTCOME_COMPLETED : OD2_COMMAND_OUTCOME_FAULTED;
}

void od2_operation_begin(control_operation_t *operation, const od2_command_t *command, uint32_t now_ms)
{
    *operation = (control_operation_t){ .active           = true,
                                        .stop_requested   = od2_command_is_stop(command),
                                        .source           = command->source,
                                        .request_id       = command->request_id,
                                        .trace_id         = command->trace_id,
                                        .command_type     = command->type,
                                        .result           = OD2_GEAR_ACTION_RUNNING,
                                        .started_ms       = now_ms,
                                        .target_mm        = command->float_value,
                                        .target_height_mm = command->int_value };
    (void)snprintf(operation->action_id, sizeof(operation->action_id), "%s", command->request_text);
}

bool od2_operation_finish(control_operation_t *operation, od2_status_t error, uint32_t os_error)
{
    if (!operation || !operation->active)
        return false;
    const od2_command_outcome_t outcome = od2_operation_outcome(error, os_error);
    operation->active                   = false;
    operation->os_error                 = os_error;
    operation->result                   = outcome == OD2_COMMAND_OUTCOME_COMPLETED ? OD2_GEAR_ACTION_SUCCEEDED
                                          : outcome == OD2_COMMAND_OUTCOME_CANCELED_BY_STOP || outcome == OD2_COMMAND_OUTCOME_SUPERSEDED
                                              ? OD2_GEAR_ACTION_CANCELED
                                              : OD2_GEAR_ACTION_FAILED;
    return true;
}

static od2_operation_completion_t complete(od2_status_t error, uint32_t os_error)
{
    return (od2_operation_completion_t){ .done = true, .error = error, .os_error = os_error };
}

static bool new_feedback(control_operation_t *operation, uint32_t sampled, uint32_t now, uint32_t age)
{
    return (int32_t)(sampled - operation->started_ms) > 0 && now - sampled <= age &&
           (!operation->stop_sample_seen || (int32_t)(sampled - operation->stop_sample_ms) > 0);
}

/** @brief 桌高只能证明两次反馈位置稳定，不声称已测得实体速度。 */
static od2_operation_completion_t
desk_stop(control_operation_t *operation, const od2_desk_snapshot_t *desk, uint32_t now)
{
    if (now - operation->started_ms >= CONTROL_STOP_CONFIRM_TIMEOUT_MS)
        return complete(OD2_ERR_TIMEOUT, OD2_ERROR_TIMEOUT);
    if (!desk->online || !desk->height_valid || desk->moving) {
        operation->stop_sample_seen = false;
        return (od2_operation_completion_t){ 0 };
    }
    if (operation->stop_sample_seen && now - operation->stop_sample_ms > 1500U)
        operation->stop_sample_seen = false;
    if (new_feedback(operation, desk->sampled_ms, now, 1500U)) {
        if (operation->stop_sample_seen && abs(desk->height_mm - operation->stop_reference_height) <= 1)
            return complete(OD2_OK, OD2_ERROR_NONE);
        operation->stop_sample_seen      = true;
        operation->stop_sample_ms        = desk->sampled_ms;
        operation->stop_reference_height = desk->height_mm;
    }
    return (od2_operation_completion_t){ 0 };
}

/** @brief 小桌板使用两次独立、命令后的实际零速帧；回零失败不绕过停稳反馈。 */
static od2_operation_completion_t
tray_stop(control_operation_t *operation, const od2_keyboard_snapshot_t *tray, uint32_t now)
{
    if (now - operation->started_ms >= CONTROL_STOP_CONFIRM_TIMEOUT_MS)
        return complete(OD2_ERR_TIMEOUT, OD2_ERROR_TIMEOUT);
    if (!tray->online || tray->moving || !isfinite(tray->velocity_rpm) || fabsf(tray->velocity_rpm) > 0.01F) {
        operation->stop_sample_seen = false;
        return (od2_operation_completion_t){ 0 };
    }
    if (operation->stop_sample_seen && now - operation->stop_sample_ms > 500U)
        operation->stop_sample_seen = false;
    if (new_feedback(operation, tray->velocity_sampled_ms, now, 500U)) {
        if (operation->stop_sample_seen)
            return complete(OD2_OK, OD2_ERROR_NONE);
        operation->stop_sample_seen = true;
        operation->stop_sample_ms   = tray->velocity_sampled_ms;
    }
    return (od2_operation_completion_t){ 0 };
}

od2_operation_completion_t
od2_operation_desk_step(control_operation_t *o, const od2_desk_snapshot_t *desk, uint32_t now)
{
    if (!o || !o->active || !desk)
        return (od2_operation_completion_t){ 0 };
    if (o->stop_requested)
        return desk_stop(o, desk, now);
    if (desk->moving) {
        o->saw_motion     = true;
        o->last_motion_ms = now;
    }
    if (now - o->started_ms < 200U)
        return (od2_operation_completion_t){ 0 };
    if (desk->error_valid && desk->error_code)
        return complete(OD2_FAIL, OD2_ERROR_DESK_FAULT);
    if (now - o->started_ms >= CONTROL_DESK_OPERATION_TIMEOUT_MS)
        return complete(OD2_ERR_TIMEOUT, OD2_ERROR_TIMEOUT);
    if (desk->moving)
        return (od2_operation_completion_t){ 0 };
    bool completed = o->command_type == OD2_CMD_DESK_HEIGHT
                         ? (desk->height_valid && abs(desk->height_mm - o->target_height_mm) <= 3)
                         : o->saw_motion;
    if (completed && desk->online && desk->height_valid && (int32_t)(desk->sampled_ms - o->started_ms) > 0 &&
        now - desk->sampled_ms <= 1500U)
        return complete(OD2_OK, OD2_ERROR_NONE);
    if ((!o->saw_motion && now - o->started_ms >= 3000U) ||
        (o->saw_motion && now - o->last_motion_ms >= 1000U && o->command_type == OD2_CMD_DESK_HEIGHT))
        return complete(OD2_ERR_INVALID_STATE, OD2_ERROR_POSITION_NOT_REACHED);
    return (od2_operation_completion_t){ 0 };
}

od2_operation_completion_t
od2_operation_tray_step(control_operation_t *o, const od2_keyboard_snapshot_t *tray, uint32_t now)
{
    if (!o || !o->active || !tray)
        return (od2_operation_completion_t){ 0 };
    if (o->stop_requested)
        return tray_stop(o, tray, now);
    if (tray->moving) {
        o->saw_motion     = true;
        o->last_motion_ms = now;
    }
    if (now - o->started_ms < 200U)
        return (od2_operation_completion_t){ 0 };
    if (tray->outer_limit_reached)
        return complete(OD2_FAIL, OD2_ERROR_KEYBOARD_OUTER_STALL);
    if (tray->fault)
        return complete(OD2_FAIL, OD2_ERROR_KEYBOARD_FAULT);
    if (tray->motion_failure != OD2_KEYBOARD_MOTION_OK) {
        const bool outer = tray->motion_failure == OD2_KEYBOARD_MOTION_OUTER_BLOCKED;
        return complete(
            outer ? OD2_FAIL : OD2_ERR_INVALID_STATE,
            outer ? OD2_ERROR_KEYBOARD_OUTER_STALL : OD2_ERROR_POSITION_NOT_REACHED);
    }
    if (now - o->started_ms >= CONTROL_KEYBOARD_OPERATION_TIMEOUT_MS)
        return complete(OD2_ERR_TIMEOUT, OD2_ERROR_TIMEOUT);
    if (keyboard_reached_target(tray, o->target_mm) && tray->online &&
        (int32_t)(tray->position_sampled_ms - o->started_ms) > 0 && now - tray->position_sampled_ms <= 500U)
        return complete(OD2_OK, OD2_ERROR_NONE);
    if ((!o->saw_motion && now - o->started_ms >= 3000U) || (o->saw_motion && now - o->last_motion_ms >= 1000U))
        return complete(OD2_ERR_INVALID_STATE, OD2_ERROR_POSITION_NOT_REACHED);
    return (od2_operation_completion_t){ 0 };
}
