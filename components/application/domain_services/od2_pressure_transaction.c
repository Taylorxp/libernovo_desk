/** @file od2_pressure_transaction.c @brief 双轴回退、单轴停止与故障恢复独立状态机。 */
#include "od2_pressure_transaction.h"
#include "app_log.h"
#include "od2_mechanics.h"
#include <math.h>
#include <stddef.h>

enum {
    PRESSURE_FILM_FAILED_RETRY_MS         = 1000, /**< 失败态恢复条件检查周期，单位 ms。 */
    PRESSURE_FILM_STOP_STABLE_MS          = 300,  /**< 小桌板停稳确认时间。 */
    PRESSURE_FILM_STOP_TIMEOUT_MS         = 3000, /**< 小桌板停车超时。 */
    PRESSURE_FILM_STOP_RETRY_MS           = 500,  /**< 急停输出重发周期。 */
    PRESSURE_FILM_RETRACT_TIMEOUT_MS      = 6000, /**< 原生遇阻回退总时限，单位 ms。 */
    PRESSURE_FILM_RETRACT_START_WINDOW_MS = 2500, /**< 回退生效观察窗口，超时判定指令未生效。 */
    PRESSURE_FILM_RETRACT_STABLE_MS       = 300,  /**< 回退后桌高稳定确认时间，单位 ms。 */
    PRESSURE_FILM_RETRACT_STILL_MM        = 1,    /**< 桌高变化不超过该值视为静止，单位 mm。 */
};
static const char *TAG            = "pressure_guard";
static const float tray_still_mm_ = 0.1F;
bool od2_pressure_desk_feedback_fresh(const od2_desk_snapshot_t *desk, uint32_t now_ms, uint32_t max_age_ms)
{
    if (desk == NULL || !desk->online || !desk->height_valid) {
        return false;
    }
    if (desk->height_mm < OD2_DESK_HEIGHT_MIN_MM || desk->height_mm > OD2_DESK_HEIGHT_MAX_MM) {
        return false;
    }
    /* 静止时桌高不变，放宽帧龄以避免与桌面服务 5 s 轮询周期冲突。 */
    const uint32_t allowed_age_ms = desk->moving ? max_age_ms : PRESSURE_FILM_STATIC_DESK_TIMEOUT_MS;
    return now_ms - desk->sampled_ms <= allowed_age_ms;
}

bool od2_pressure_tray_feedback_fresh(const od2_keyboard_snapshot_t *keyboard, uint32_t now_ms)
{
    if (keyboard == NULL || !keyboard->online || !keyboard->origin_valid) {
        return false;
    }
    if (!isfinite(keyboard->position_mm)) {
        return false;
    }
    const int32_t age_ms = (int32_t)(now_ms - keyboard->sampled_ms);
    /* 未来时间戳说明快照刚被另一任务刷新，按 0 年龄处理，避免无符号下溢误判断线。 */
    return age_ms < 0 || age_ms <= (int32_t)PRESSURE_FILM_FEEDBACK_TIMEOUT_MS;
}

static void update_height_trend(od2_pressure_transaction_t *state, const od2_pressure_guard_view_t *view)
{
    const od2_desk_snapshot_t *desk = view->desk;

    if (!od2_pressure_desk_feedback_fresh(desk, view->now_ms, PRESSURE_FILM_FEEDBACK_TIMEOUT_MS)) {
        return;
    }
    if (desk->sampled_ms == state->trend_sampled_ms) {
        return;
    }
    state->trend_descending = state->trend_valid && desk->height_mm < state->trend_height_mm;
    state->trend_ascending  = state->trend_valid && desk->height_mm > state->trend_height_mm;
    state->trend_sampled_ms = desk->sampled_ms;
    state->trend_height_mm  = desk->height_mm;
    state->trend_valid      = true;
}

static void rearm_stopped_axes(od2_pressure_transaction_t *state, const od2_pressure_guard_view_t *view)
{
    const od2_desk_snapshot_t     *desk     = view->desk;
    const od2_keyboard_snapshot_t *keyboard = view->keyboard;

    if ((state->rearm_mask & PRESSURE_FILM_REARM_DESK_MASK) != 0U &&
        (int32_t)(desk->sampled_ms - state->trigger_ms) > 0 &&
        od2_pressure_desk_feedback_fresh(desk, view->now_ms, PRESSURE_FILM_FEEDBACK_TIMEOUT_MS) && !desk->moving) {
        state->rearm_mask &= (uint8_t)~PRESSURE_FILM_REARM_DESK_MASK;
        APP_LOGI(TAG, "Desk axis rearmed after confirmed stop");
    }
    if ((state->rearm_mask & PRESSURE_FILM_REARM_TRAY_MASK) != 0U &&
        (int32_t)(keyboard->sampled_ms - state->trigger_ms) > 0 &&
        od2_pressure_tray_feedback_fresh(keyboard, view->now_ms) && !keyboard->moving) {
        state->rearm_mask &= (uint8_t)~PRESSURE_FILM_REARM_TRAY_MASK;
        APP_LOGI(TAG, "Tray axis rearmed after confirmed stop");
    }
}

void od2_pressure_transaction_start(
    od2_pressure_transaction_t *state, const od2_pressure_transaction_request_t *request,
    od2_pressure_guard_action_t *action)
{
    const od2_pressure_guard_view_t *view         = request->view;
    const uint8_t                    trigger_mask = request->trigger_mask;
    const bool                       stop_both    = request->stop_both;
    /* 触发拍桌面方向决定控制器回退方向：上升触发期待高度下降，其余按下降触发处理。 */
    const bool triggered_up = (state->rearm_mask & PRESSURE_FILM_REARM_DESK_MASK) == 0U && view->desk->moving &&
                              (view->desk->moving_up || (!view->desk->moving_down && state->trend_ascending));
    state->phase                 = stop_both ? OD2_PRESSURE_PHASE_RETRACTING : OD2_PRESSURE_PHASE_STOPPING_TRAY;
    state->trigger_ms            = view->now_ms;
    state->phase_started_ms      = view->now_ms;
    state->last_stop_emit_ms     = view->now_ms;
    state->stop_desk             = stop_both;
    state->retract_expected_down = triggered_up;
    state->trigger_mask          = trigger_mask;
    /* 触发保护事务时清零静止空闲计时，结束后重新累计 5 s。 */
    state->tray_still_valid = false;
    state->desk_still_valid = false;
    /* 记录触发瞬间桌高，后续用于确认控制器确实执行了反向回退。 */
    state->retract_start_valid  = view->desk->height_valid;
    state->retract_start_mm     = view->desk->height_mm;
    state->desk_still_height_mm = view->desk->height_mm;
    action->takeover            = true;
    action->active              = true;
    /* 双轴场景不再先急停再抬升，改用控制盒原生遇阻回退。 */
    action->stop_desk     = false;
    action->stop_keyboard = true;
    action->retract_desk  = stop_both;
    APP_LOGW(
        TAG, "Pressure protection triggered mask=%u stop_both=%u ascending=%u", (unsigned)trigger_mask,
        (unsigned)stop_both, (unsigned)triggered_up);
}

static void finish_transaction(od2_pressure_transaction_t *state, uint32_t now_ms)
{
    const uint8_t stopped_axes = state->stop_desk
                                     ? (uint8_t)(PRESSURE_FILM_REARM_DESK_MASK | PRESSURE_FILM_REARM_TRAY_MASK)
                                     : (uint8_t)PRESSURE_FILM_REARM_TRAY_MASK;

    state->rearm_mask |= stopped_axes;
    state->phase                 = OD2_PRESSURE_PHASE_IDLE;
    state->trigger_ms            = now_ms;
    state->stop_desk             = false;
    state->trigger_mask          = 0U;
    state->tray_still_valid      = false;
    state->desk_still_valid      = false;
    state->trend_valid           = false;
    state->trend_descending      = false;
    state->trend_ascending       = false;
    state->retract_expected_down = false;
}

static const char *failure_name(od2_pressure_failure_t failure)
{
    switch (failure) {
    case OD2_PRESSURE_FAILURE_PRESSURE_UNAVAILABLE:
        return "pressure sample unavailable during retract";
    case OD2_PRESSURE_FAILURE_DESK_FAULT:
        return "desk fault during retract";
    case OD2_PRESSURE_FAILURE_RETRACT_TIMEOUT:
        return "retract timeout";
    case OD2_PRESSURE_FAILURE_DESK_FEEDBACK:
        return "desk feedback unavailable during retract";
    case OD2_PRESSURE_FAILURE_RETRACT_INEFFECTIVE:
        return "retract command not effective";
    case OD2_PRESSURE_FAILURE_TRAY_FAULT:
        return "keyboard fault after stop";
    case OD2_PRESSURE_FAILURE_TRAY_STOP_TIMEOUT:
        return "tray stop timeout";
    case OD2_PRESSURE_FAILURE_NONE:
    default:
        return "none";
    }
}

static void fail_transaction(
    od2_pressure_transaction_t *state, uint32_t now_ms, od2_pressure_guard_action_t *action,
    od2_pressure_failure_t reason)
{
    state->phase                     = OD2_PRESSURE_PHASE_FAILED;
    state->last_failure              = reason;
    state->last_failure_ms           = now_ms;
    state->last_failure_trigger_mask = state->trigger_mask;
    /* 失败态每秒重查一次恢复条件，不再依赖应用重启。 */
    state->phase_started_ms      = now_ms;
    state->last_recover_check_ms = now_ms;
    state->last_stop_emit_ms     = now_ms;
    action->stop_desk            = state->stop_desk;
    action->stop_keyboard        = true;
    action->active               = true;
    APP_LOGE(TAG, "Pressure protection failed: %s", failure_name(reason));
}

static void handle_retracting(
    od2_pressure_transaction_t *state, const od2_pressure_transaction_input_t *input,
    od2_pressure_guard_action_t *action)
{
    const od2_pressure_guard_view_t *view       = input->view;
    const od2_desk_snapshot_t       *desk       = view->desk;
    const uint32_t                   elapsed_ms = view->now_ms - state->phase_started_ms;

    if (!input->pressure_fresh) {
        fail_transaction(state, view->now_ms, action, OD2_PRESSURE_FAILURE_PRESSURE_UNAVAILABLE);
        return;
    }
    if (desk->error_valid && desk->error_code != 0U) {
        fail_transaction(state, view->now_ms, action, OD2_PRESSURE_FAILURE_DESK_FAULT);
        return;
    }
    if (elapsed_ms >= PRESSURE_FILM_RETRACT_TIMEOUT_MS) {
        fail_transaction(state, view->now_ms, action, OD2_PRESSURE_FAILURE_RETRACT_TIMEOUT);
        return;
    }
    if (!od2_pressure_desk_feedback_fresh(desk, view->now_ms, PRESSURE_FILM_FEEDBACK_TIMEOUT_MS)) {
        /* 回退刚下发时桌面首帧尚未返回；观察窗口内继续等待，超时才判失败。 */
        if (elapsed_ms >= PRESSURE_FILM_RETRACT_START_WINDOW_MS) {
            fail_transaction(state, view->now_ms, action, OD2_PRESSURE_FAILURE_DESK_FEEDBACK);
        }
        return;
    }
    /* 回退生效按触发方向反向确认：上升触发期待桌高下降，下降触发期待桌高回升；无有效起点时退回停稳判定。 */
    const bool retract_height_ok =
        state->retract_start_valid && (state->retract_expected_down ? desk->height_mm < state->retract_start_mm
                                                                    : desk->height_mm > state->retract_start_mm);
    const bool retract_seen = retract_height_ok || (!state->retract_start_valid && !desk->moving);

    if (!retract_seen) {
        if (elapsed_ms >= PRESSURE_FILM_RETRACT_START_WINDOW_MS) {
            fail_transaction(state, view->now_ms, action, OD2_PRESSURE_FAILURE_RETRACT_INEFFECTIVE);
        }
        return;
    }
    if (desk->moving) {
        state->desk_still_valid = false;
        return;
    }
    const int32_t moved_mm = desk->height_mm - state->desk_still_height_mm;
    if (!state->desk_still_valid || moved_mm > PRESSURE_FILM_RETRACT_STILL_MM ||
        moved_mm < -PRESSURE_FILM_RETRACT_STILL_MM) {
        state->desk_still_since_ms  = view->now_ms;
        state->desk_still_height_mm = desk->height_mm;
        state->desk_still_valid     = true;
        return;
    }
    if (view->now_ms - state->desk_still_since_ms < PRESSURE_FILM_RETRACT_STABLE_MS) {
        return;
    }
    APP_LOGI(
        TAG, "Pressure protection retract finished height=%ld descending=%u", (long)desk->height_mm,
        (unsigned)state->retract_expected_down);
    action->stop_keyboard = true;
    finish_transaction(state, view->now_ms);
    action->active = false;
}

static void handle_stopping_tray(
    od2_pressure_transaction_t *state, const od2_pressure_transaction_input_t *input,
    od2_pressure_guard_action_t *action)
{
    const od2_pressure_guard_view_t *view     = input->view;
    const od2_keyboard_snapshot_t   *keyboard = view->keyboard;

    if (view->now_ms - state->last_stop_emit_ms >= PRESSURE_FILM_STOP_RETRY_MS) {
        state->last_stop_emit_ms = view->now_ms;
        action->stop_keyboard    = true;
    }
    const bool after_stop = (int32_t)(keyboard->sampled_ms - state->trigger_ms) > 0;

    if (!od2_pressure_tray_feedback_fresh(keyboard, view->now_ms) || !after_stop || keyboard->moving) {
        state->tray_still_valid = false;
    } else {
        const bool regressed =
            state->tray_still_valid && (int32_t)(keyboard->sampled_ms - state->tray_still_sampled_ms) < 0;
        if (!state->tray_still_valid || regressed ||
            fabsf(keyboard->position_mm - state->tray_still_pos_mm) > tray_still_mm_) {
            state->tray_still_since_ms = keyboard->sampled_ms;
            state->tray_still_pos_mm   = keyboard->position_mm;
            state->tray_still_valid    = true;
        }
        state->tray_still_sampled_ms = keyboard->sampled_ms;
        if (keyboard->sampled_ms - state->tray_still_since_ms >= PRESSURE_FILM_STOP_STABLE_MS) {
            if (keyboard->fault) {
                fail_transaction(state, view->now_ms, action, OD2_PRESSURE_FAILURE_TRAY_FAULT);
                return;
            }
            APP_LOGI(TAG, "Pressure protection tray stopped position=%.1f", (double)keyboard->position_mm);
            finish_transaction(state, view->now_ms);
            action->active = false;
            return;
        }
    }
    if (view->now_ms - state->phase_started_ms >= PRESSURE_FILM_STOP_TIMEOUT_MS) {
        fail_transaction(state, view->now_ms, action, OD2_PRESSURE_FAILURE_TRAY_STOP_TIMEOUT);
    }
}

static void handle_failed(
    od2_pressure_transaction_t *state, const od2_pressure_transaction_input_t *input,
    od2_pressure_guard_action_t *action)
{
    const od2_pressure_guard_view_t *view   = input->view;
    const uint32_t                   now_ms = view->now_ms;

    /* 恢复等待期间继续重发急停，避免两轴重新启动。 */
    if (now_ms - state->last_stop_emit_ms >= PRESSURE_FILM_STOP_RETRY_MS) {
        state->last_stop_emit_ms = now_ms;
        action->stop_desk        = state->stop_desk;
        action->stop_keyboard    = true;
        APP_LOGD(TAG, "Pressure protection retry stop in failed state");
    }
    if (now_ms - state->last_recover_check_ms < PRESSURE_FILM_FAILED_RETRY_MS) {
        return;
    }
    state->last_recover_check_ms               = now_ms;
    const od2_desk_snapshot_t     *desk        = view->desk;
    const od2_keyboard_snapshot_t *keyboard    = view->keyboard;
    const bool                     pressure_ok = input->pressure_fresh;
    const bool desk_ok     = od2_pressure_desk_feedback_fresh(desk, now_ms, PRESSURE_FILM_FEEDBACK_TIMEOUT_MS);
    const bool keyboard_ok = od2_pressure_tray_feedback_fresh(keyboard, now_ms);
    const bool fault_free  = !(desk->error_valid && desk->error_code != 0U) && !keyboard->fault;

    /* 采样、反馈、故障和两轴静止同时恢复才解除，避免在异常反馈下继续动作。 */
    if (pressure_ok && desk_ok && keyboard_ok && fault_free && !desk->moving && !keyboard->moving) {
        action->stop_desk     = state->stop_desk;
        action->stop_keyboard = true;
        finish_transaction(state, now_ms);
        action->active = false;
        APP_LOGI(TAG, "Pressure protection recovered from failed state");
        return;
    }
    APP_LOGD(
        TAG, "Failed recovery waiting pressure=%u desk=%u keyboard=%u fault_free=%u", (unsigned)pressure_ok,
        (unsigned)desk_ok, (unsigned)keyboard_ok, (unsigned)fault_free);
}

void od2_pressure_transaction_note_motion(od2_pressure_transaction_t *state, const od2_command_t *command)
{
    if (command == NULL || state->phase != OD2_PRESSURE_PHASE_IDLE) {
        return;
    }
    const uint8_t previous_mask = state->rearm_mask;

    /* 定高方向改由真实高度趋势判定，桌面高度快照不再参与解除屏蔽。 */
    switch (command->type) {
    case OD2_CMD_DESK_UP:
    case OD2_CMD_DESK_DOWN:
        if (command->bool_value) {
            state->rearm_mask &= (uint8_t)~PRESSURE_FILM_REARM_DESK_MASK;
        }
        break;
    /* 定高方向由真实高度趋势判定，受理即视为新的桌面运动，与手动升降对称。 */
    case OD2_CMD_DESK_HEIGHT:
        state->rearm_mask &= (uint8_t)~PRESSURE_FILM_REARM_DESK_MASK;
        break;
    case OD2_CMD_DESK_MEMORY_RUN:
        state->rearm_mask &= (uint8_t)~PRESSURE_FILM_REARM_DESK_MASK;
        break;
    case OD2_CMD_KEYBOARD_POSITION:
    case OD2_CMD_KEYBOARD_HOME:
        state->rearm_mask &= (uint8_t)~PRESSURE_FILM_REARM_TRAY_MASK;
        break;
    /* 升降联动命令已从主线移除，随动开启仍视为小桌板运动。 */
    case OD2_CMD_FOLLOW_SET:
        if (command->bool_value) {
            state->rearm_mask &= (uint8_t)~PRESSURE_FILM_REARM_TRAY_MASK;
        }
        break;
    default:
        break;
    }
    if (state->rearm_mask != previous_mask) {
        APP_LOGD(
            TAG, "Axis rearmed by new motion type=%u mask=%u", (unsigned)command->type, (unsigned)state->rearm_mask);
    }
}

void od2_pressure_transaction_step(
    od2_pressure_transaction_t *state, const od2_pressure_transaction_input_t *input,
    od2_pressure_guard_action_t *action)
{
    const uint32_t now_ms = input->view->now_ms;
    if (state->force_stop_requested) {
        state->force_stop_requested = false;
        /* 失败态也接受停止命令立即解除，避免只能断电重启。 */
        if (state->phase == OD2_PRESSURE_PHASE_FAILED) {
            action->stop_desk     = state->stop_desk;
            action->stop_keyboard = true;
            finish_transaction(state, now_ms);
            action->active = false;
            APP_LOGI(TAG, "Pressure protection failed state cleared by stop command");
            return;
        }
        if (state->stop_desk || state->phase == OD2_PRESSURE_PHASE_RETRACTING) {
            /* 原生回退同样由停止命令取消，并补发急停确保两轴停止。 */
            action->stop_desk     = true;
            action->stop_keyboard = true;
            finish_transaction(state, now_ms);
            action->active = false;
            APP_LOGI(TAG, "Pressure protection canceled by stop command");
            return;
        }
    }
    action->active = true;
    switch (state->phase) {
    case OD2_PRESSURE_PHASE_RETRACTING:
        handle_retracting(state, input, action);
        break;
    case OD2_PRESSURE_PHASE_STOPPING_TRAY:
        handle_stopping_tray(state, input, action);
        break;
    case OD2_PRESSURE_PHASE_FAILED:
        handle_failed(state, input, action);
        break;
    case OD2_PRESSURE_PHASE_IDLE:
    default:
        break;
    }
}
void od2_pressure_transaction_observe_idle(od2_pressure_transaction_t *state, const od2_pressure_guard_view_t *view)
{
    rearm_stopped_axes(state, view);
    update_height_trend(state, view);
}
