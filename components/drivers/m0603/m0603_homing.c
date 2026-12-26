/** @file m0603_homing.c @brief 回零阶段仲裁及真实限位停稳判定，无硬件或全局 motor 访问。 */
#include "m0603_homing.h"
#include "app_log.h"
#define HOMING_LIMIT_DEBOUNCE_MS 50U
static const char *TAG = "m0603b223";
static bool        elapsed(uint32_t now_ms, uint32_t deadline_ms)
{
    return (int32_t)(now_ms - deadline_ms) >= 0;
}

bool m0603_homing_sample_limit(motor_homing_t *state, const m0603_limit_sample_t *sample)
{
    const bool     read_ok    = sample->read_ok;
    const bool     active     = sample->active;
    const uint32_t now_ms     = sample->now_ms;
    state->limit_read_failed  = !read_ok;
    const bool sampled_active = read_ok ? active : true;
    if (!state->limit_filter_initialized) {
        state->limit_candidate_active   = sampled_active;
        state->limit_stable_active      = sampled_active;
        state->limit_candidate_since_ms = now_ms;
        state->limit_filter_initialized = true;
    } else if (sampled_active != state->limit_candidate_active) {
        state->limit_candidate_active   = sampled_active;
        state->limit_candidate_since_ms = now_ms;
    } else if (
        sampled_active != state->limit_stable_active &&
        elapsed(now_ms, state->limit_candidate_since_ms + HOMING_LIMIT_DEBOUNCE_MS)) {
        state->limit_stable_active = sampled_active;
    }
    return sampled_active;
}

bool m0603_homing_limit_confirmed(const motor_homing_t *state, uint32_t now_ms)
{
    return !state->limit_read_failed && state->limit_candidate_active && state->limit_stable_active &&
           elapsed(now_ms, state->limit_candidate_since_ms + HOMING_LIMIT_DEBOUNCE_MS);
}

void m0603_homing_step(motor_homing_t *state, const m0603_homing_input_t *input, uint32_t now_ms)
{
    const motor_homing_phase_t phase = state->phase;
    /* 失败后的恢复不再主动向内寻位，实际限位必须保持到重新初始化完成。 */
    if (phase == MOTOR_HOMING_RECOVERING) {
        input->ops->recovery_step(now_ms);
        return;
    }
    if (phase == MOTOR_HOMING_NOT_STARTED || phase == MOTOR_HOMING_DONE || phase == MOTOR_HOMING_FAILED) {
        return;
    }
    if (phase == MOTOR_HOMING_SEEKING && input->limit_confirmed) {
        input->ops->begin_settle(now_ms);
        return;
    }
    if (phase != MOTOR_HOMING_LIMIT_SETTLING && elapsed(now_ms, state->overall_deadline_ms)) {
        input->ops->fail("timeout");
        return;
    }
    if (elapsed(now_ms, state->deadline_ms)) {
        if (phase != MOTOR_HOMING_LIMIT_SETTLING || !input->ops->retry_settle(now_ms)) {
            input->ops->fail(phase == MOTOR_HOMING_LIMIT_SETTLING ? "limit settle timeout" : "timeout");
        }
        return;
    }
    if (state->limit_read_failed) {
        input->ops->fail("limit input read failed");
        return;
    }
    if (input->fault_latched) {
        input->ops->fail("motor fault");
        return;
    }
    if (input->mode_failed) {
        input->ops->fail("mode switch failed");
        return;
    }
    if (input->config_failed) {
        input->ops->fail("parameter sync failed");
        return;
    }
    if (phase != MOTOR_HOMING_WAITING && !input->feedback_ready) {
        input->ops->fail("feedback unavailable");
        return;
    }

    const bool active = input->limit_confirmed;
    switch (phase) {
    case MOTOR_HOMING_WAITING:
        if (!input->feedback_ready) {
            return;
        }
        if (active) {
            /* GPIO41 已触发时直接停稳确认，不为了解除信号主动向外运动。 */
            state->confirm_existing_limit = true;
            APP_LOGI(TAG, "Startup limit already active; confirming origin without outward release");
            input->ops->begin_settle(now_ms);
        } else {
            state->confirm_existing_limit = false;
            input->ops->seek();
        }
        break;
    case MOTOR_HOMING_SEEKING:
        if (!input->ops->control(input->max_speed_raw, false)) {
            input->ops->fail("seek command queue failed");
        }
        break;
    case MOTOR_HOMING_LIMIT_SETTLING:
        if (!input->ops->maintain_brake(now_ms)) {
            input->ops->fail("limit brake retry failed");
            break;
        }
        if (!active) {
            if (state->confirm_existing_limit) {
                input->ops->fail("existing limit released during confirmation");
            } else {
                input->ops->resume_seek();
            }
            break;
        }
        /* 连续停稳次数只随新反馈增加，不能把同一份缓存重复算作五个样本。 */
        if (input->control_valid && input->last_control_feedback_ms != state->last_stop_feedback_ms) {
            state->last_stop_feedback_ms = input->last_control_feedback_ms;
            state->stable_samples = (active && input->speed_raw == 0) ? (uint8_t)(state->stable_samples + 1U) : 0U;
        }
        if (state->stable_samples >= HOMING_SETTLE_SAMPLES) {
            input->ops->confirm_origin(now_ms);
        }
        break;
    default:
        break;
    }
}
