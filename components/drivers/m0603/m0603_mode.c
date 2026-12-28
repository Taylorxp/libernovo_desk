/** @file m0603_mode.c @brief 电机模式切换与失败恢复，单一状态输入和有限输出端口。 */
#include "m0603_mode.h"
#include "app_log.h"

#define CURRENT_MODE_CONFIRM_TIMEOUT_MS 200U
#define MODE_SWITCH_POWER_OFF_DELAY_MS  50U
#define MODE_FAILED_RETRY_MS            500U
#define ID_SETTLE_MS                    50U
static const char *const TAG = "m0603b223";

static bool elapsed(uint32_t now_ms, uint32_t deadline_ms)
{
    return (int32_t)(now_ms - deadline_ms) >= 0;
}

void m0603_mode_request(const m0603_mode_context_t *context, const m0603_mode_request_t *request)
{
    motor_control_t        *state  = context->state;
    const motor_loop_mode_t mode   = request->mode;
    const char             *reason = request->reason;
    const uint32_t          now_ms = request->now_ms;
    /* 失败等待阶段只能失能；限位恢复状态机负责解除该门禁。 */
    if (context->homing_failed) {
        APP_LOGW(TAG, "Motor mode request rejected: waiting for GPIO41 reason=%s", reason);
        return;
    }
    if (mode == MOTOR_LOOP_MODE_UNKNOWN) {
        return;
    }
    if (state->mode_switch_phase == MODE_SWITCH_CONFIRMED && state->confirmed_mode == mode) {
        return;
    }
    if (state->desired_mode == mode &&
        (state->mode_switch_phase == MODE_SWITCH_DISABLING || state->mode_switch_phase == MODE_SWITCH_DELAY ||
         state->mode_switch_phase == MODE_SWITCH_ENABLING || state->mode_switch_phase == MODE_SWITCH_MODE)) {
        return;
    }
    context->ops->clear_tx();
    state->desired_mode            = mode;
    state->mode_requested_ms       = now_ms;
    state->mode_switch_started_ms  = now_ms;
    state->last_mode_command_ms    = now_ms - MODE_COMMAND_RETRY_MS;
    state->mode_failed_since_ms    = now_ms;
    state->mode_retry_count        = 0U;
    state->mode_failed             = false;
    state->mode_switch_phase       = MODE_SWITCH_DISABLING;
    context->telemetry->mode_ready = false;
    if (!context->ops->action(M0603B223_PROTO_MOTOR_DISABLE)) {
        state->mode_switch_phase    = MODE_SWITCH_FAILED;
        state->mode_failed          = true;
        state->mode_failed_since_ms = now_ms;
        return;
    }
    APP_LOGI(
        TAG, "Motor mode switch start: from=%u to=%u reason=%s", (unsigned int)state->confirmed_mode,
        (unsigned int)mode, reason);
}

void m0603_mode_step(const m0603_mode_context_t *context, uint32_t now_ms)
{
    motor_control_t *state = context->state;
    /* 已失能的回零失败状态禁止自动模式重试重新使能电机。 */
    if (context->homing_failed) {
        return;
    }
    if (context->id_busy || now_ms - context->id_done_ms < ID_SETTLE_MS ||
        (context->fault_latched && state->desired_mode != MOTOR_LOOP_MODE_CURRENT)) {
        return;
    }
    const uint8_t desired_mode   = (uint8_t)state->desired_mode;
    const bool    mode_confirmed = context->telemetry->motor_enabled && context->telemetry->mode == desired_mode;
    if (state->mode_failed) {
        if (mode_confirmed) {
            state->mode_failed             = false;
            state->mode_retry_count        = 0U;
            state->confirmed_mode          = state->desired_mode;
            state->mode_switch_phase       = MODE_SWITCH_CONFIRMED;
            context->telemetry->mode_ready = true;
            return;
        }
        if (!elapsed(now_ms, state->mode_failed_since_ms + MODE_FAILED_RETRY_MS)) {
            return;
        }
        state->mode_failed            = false;
        state->mode_retry_count       = 0U;
        state->mode_requested_ms      = now_ms;
        state->mode_switch_started_ms = now_ms;
        state->last_mode_command_ms   = now_ms - MODE_COMMAND_RETRY_MS;
        state->mode_switch_phase      = MODE_SWITCH_DISABLING;
        (void)context->ops->action(M0603B223_PROTO_MOTOR_DISABLE);
        return;
    }
    if (!context->telemetry->motor_enabled && state->mode_switch_phase != MODE_SWITCH_DISABLING &&
        state->mode_switch_phase != MODE_SWITCH_DELAY) {
        context->telemetry->mode_ready = false;
    }
    if (!context->config_sync_done && state->mode_switch_phase == MODE_SWITCH_CONFIRMED) {
        context->telemetry->mode_ready = false;
        context->ops->sync_config(now_ms);
        return;
    }
    switch ((motor_mode_switch_phase_t)state->mode_switch_phase) {
    case MODE_SWITCH_DISABLING: {
        /* 失能帧可能被清队列操作移除：超时未发出时补发，重试耗尽后按切换失败处理。 */
        if (!elapsed(now_ms, state->last_mode_command_ms + MODE_COMMAND_RETRY_MS)) {
            return;
        }
        if (context->ops->disable_queued()) {
            /* 失能帧仍在队列中，说明发送节拍尚未到达，顺延重试计时即可。 */
            state->last_mode_command_ms = now_ms;
            return;
        }
        if (state->mode_retry_count >= MODE_COMMAND_RETRY_MAX) {
            state->mode_switch_phase    = MODE_SWITCH_FAILED;
            state->mode_failed          = true;
            state->mode_failed_since_ms = now_ms;
            (void)context->ops->stop();
            APP_LOGE(TAG, "Motor mode switch failed: disable frame retry exhausted");
            return;
        }
        ++state->mode_retry_count;
        state->last_mode_command_ms = now_ms;
        const bool queued           = context->ops->action(M0603B223_PROTO_MOTOR_DISABLE);
        APP_LOGW(
            TAG, "Motor disable frame resent: retry=%u queued=%u", (unsigned int)state->mode_retry_count,
            (unsigned int)queued);
        break;
    }
    case MODE_SWITCH_DELAY:
        if (!elapsed(now_ms, state->mode_switch_started_ms + MODE_SWITCH_POWER_OFF_DELAY_MS)) {
            return;
        }
        state->mode_switch_phase    = MODE_SWITCH_ENABLING;
        state->last_mode_command_ms = now_ms;
        state->mode_retry_count     = 0U;
        if (!context->ops->action(M0603B223_PROTO_MOTOR_ENABLE)) {
            state->mode_switch_phase    = MODE_SWITCH_FAILED;
            state->mode_failed          = true;
            state->mode_failed_since_ms = now_ms;
        }
        break;
    case MODE_SWITCH_ENABLING:
        if (!context->telemetry->motor_enabled) {
            if (elapsed(now_ms, state->last_mode_command_ms + MODE_COMMAND_RETRY_MS)) {
                if (state->mode_retry_count >= MODE_COMMAND_RETRY_MAX) {
                    state->mode_switch_phase    = MODE_SWITCH_FAILED;
                    state->mode_failed          = true;
                    state->mode_failed_since_ms = now_ms;
                } else {
                    ++state->mode_retry_count;
                    state->last_mode_command_ms = now_ms;
                    (void)context->ops->action(M0603B223_PROTO_MOTOR_ENABLE);
                }
            }
            return;
        }
        state->mode_switch_phase    = MODE_SWITCH_MODE;
        state->last_mode_command_ms = now_ms;
        if (!context->ops->mode((m0603b223_proto_mode_t)desired_mode)) {
            state->mode_switch_phase    = MODE_SWITCH_FAILED;
            state->mode_failed          = true;
            state->mode_failed_since_ms = now_ms;
        }
        break;
    case MODE_SWITCH_MODE:
        if (mode_confirmed) {
            state->confirmed_mode          = state->desired_mode;
            state->mode_switch_phase       = MODE_SWITCH_CONFIRMED;
            state->mode_retry_count        = 0U;
            state->mode_failed             = false;
            context->telemetry->mode_ready = true;
            APP_LOGI(
                TAG, "Motor mode switch confirmed: mode=%u elapsed_ms=%lu", (unsigned int)desired_mode,
                (unsigned long)(now_ms - state->mode_requested_ms));
            if (desired_mode == (uint8_t)MOTOR_LOOP_MODE_CURRENT) {
                APP_LOGI(
                    TAG, "Current loop restored: elapsed_ms=%lu", (unsigned long)(now_ms - state->mode_requested_ms));
            }
            return;
        }
        if (!elapsed(now_ms, state->last_mode_command_ms + MODE_COMMAND_RETRY_MS)) {
            return;
        }
        const bool timeout = desired_mode == (uint8_t)MOTOR_LOOP_MODE_CURRENT
                                 ? elapsed(now_ms, state->mode_requested_ms + CURRENT_MODE_CONFIRM_TIMEOUT_MS)
                                 : state->mode_retry_count >= MODE_COMMAND_RETRY_MAX;
        if (timeout) {
            state->mode_switch_phase    = MODE_SWITCH_FAILED;
            state->mode_failed          = true;
            state->mode_failed_since_ms = now_ms;
            (void)context->ops->stop();
            APP_LOGE(
                TAG, "Motor mode switch failed: desired_mode=%u enabled=%u mode=%u", (unsigned int)desired_mode,
                (unsigned int)context->telemetry->motor_enabled, (unsigned int)context->telemetry->mode);
            return;
        }
        ++state->mode_retry_count;
        state->last_mode_command_ms = now_ms;
        (void)context->ops->mode((m0603b223_proto_mode_t)desired_mode);
        break;
    case MODE_SWITCH_FAILED:
        context->telemetry->mode_ready = false;
        break;
    case MODE_SWITCH_IDLE:
    case MODE_SWITCH_CONFIRMED:
    default:
        break;
    }
}
