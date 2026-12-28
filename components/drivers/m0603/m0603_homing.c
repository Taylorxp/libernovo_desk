/** @file m0603_homing.c @brief 回零阶段仲裁及真实限位停稳判定，无硬件或全局 motor 访问。 */
#include "m0603_homing.h"
#include "app_log.h"
#define HOMING_LIMIT_DEBOUNCE_MS 50U
#define HOMING_SETTLE_TOUT_MS    2000U
#define HOMING_BRAKE_RETRY_MS    100U
#define HOMING_SETTLE_RETRY_MAX  2U
static const char *const TAG = "m0603b223";
static bool              elapsed(uint32_t now_ms, uint32_t deadline_ms)
{
    return (int32_t)(now_ms - deadline_ms) >= 0;
}

/** @brief 记录进入阶段的具体原因；初始零值表示尚无转换。 */
static void enter_phase(motor_homing_t *state, motor_homing_phase_t phase, const char *reason)
{
    state->phase       = phase;
    state->last_reason = reason;
}

bool m0603_homing_active(motor_homing_phase_t phase)
{
    return phase == MOTOR_HOMING_WAITING || phase == MOTOR_HOMING_SEEKING || phase == MOTOR_HOMING_LIMIT_SETTLING ||
           phase == MOTOR_HOMING_RECOVERING;
}

void m0603_homing_refresh_deadline(motor_homing_t *state, uint32_t deadline_ms)
{
    state->overall_deadline_ms = deadline_ms;
    state->deadline_ms         = deadline_ms;
}

void m0603_homing_wait(motor_homing_t *state, uint32_t deadline_ms, m0603_homing_wait_reason_t reason)
{
    enter_phase(
        state, MOTOR_HOMING_WAITING, reason == M0603_WAIT_REQUEST ? "homing requested" : "feedback discontinuity");
    m0603_homing_refresh_deadline(state, deadline_ms);
    state->stable_samples           = 0U;
    state->settle_retry_count       = 0U;
    state->limit_filter_initialized = false;
    if (reason == M0603_WAIT_REQUEST) {
        state->confirm_existing_limit = false;
        state->position_retract       = false;
    }
}

void m0603_homing_confirm_existing(motor_homing_t *state)
{
    state->confirm_existing_limit = true;
}

void m0603_homing_seek(motor_homing_t *state)
{
    enter_phase(state, MOTOR_HOMING_SEEKING, "seek retract limit");
    state->deadline_ms    = state->overall_deadline_ms;
    state->stable_samples = 0U;
}

bool m0603_homing_prepare_settle(motor_homing_t *state, uint32_t deadline_ms)
{
    if (state->phase == MOTOR_HOMING_LIMIT_SETTLING) {
        return false;
    }
    state->position_retract = state->phase == MOTOR_HOMING_DONE;
    if (state->position_retract) {
        state->overall_deadline_ms = deadline_ms;
    }
    return true;
}

void m0603_homing_begin_settle(motor_homing_t *state, uint32_t now_ms, uint32_t feedback_ms)
{
    enter_phase(state, MOTOR_HOMING_LIMIT_SETTLING, "retract limit braked");
    state->deadline_ms           = now_ms + HOMING_SETTLE_TOUT_MS;
    state->last_brake_ms         = now_ms;
    state->stable_samples        = 0U;
    state->last_stop_feedback_ms = feedback_ms;
    state->settle_retry_count    = 0U;
}

bool m0603_homing_settle_can_retry(const motor_homing_t *state)
{
    return state->settle_retry_count < HOMING_SETTLE_RETRY_MAX;
}

void m0603_homing_retry_sent(motor_homing_t *state, uint32_t now_ms)
{
    ++state->settle_retry_count;
    state->deadline_ms    = now_ms + HOMING_SETTLE_TOUT_MS;
    state->last_brake_ms  = now_ms;
    state->stable_samples = 0U;
}

bool m0603_homing_brake_due(const motor_homing_t *state, uint32_t now_ms)
{
    return elapsed(now_ms, state->last_brake_ms + HOMING_BRAKE_RETRY_MS);
}

void m0603_homing_brake_sent(motor_homing_t *state, uint32_t now_ms)
{
    state->last_brake_ms = now_ms;
}

bool m0603_homing_sample_stopped(motor_homing_t *state, const m0603_stopped_feedback_t *feedback)
{
    if (feedback->valid && feedback->stamp_ms != state->last_stop_feedback_ms) {
        state->last_stop_feedback_ms = feedback->stamp_ms;
        state->stable_samples        = feedback->speed_raw == 0 ? (uint8_t)(state->stable_samples + 1U) : 0U;
    }
    return state->stable_samples >= HOMING_SETTLE_SAMPLES;
}

bool m0603_homing_resume(motor_homing_t *state)
{
    const bool ordinary_retract = state->position_retract;
    enter_phase(state, ordinary_retract ? MOTOR_HOMING_DONE : MOTOR_HOMING_SEEKING, "limit released during settle");
    state->position_retract = false;
    state->deadline_ms      = state->overall_deadline_ms;
    state->stable_samples   = 0U;
    return ordinary_retract;
}

void m0603_homing_interrupt_retract(motor_homing_t *state, m0603_homing_interrupt_t cause)
{
    enter_phase(
        state, MOTOR_HOMING_DONE,
        cause == M0603_RETRACT_STOP ? "position retract stopped" : "position target superseded retract");
    state->position_retract = false;
}

void m0603_homing_rearm_retract(motor_homing_t *state)
{
    enter_phase(state, MOTOR_HOMING_LIMIT_SETTLING, "position retract resumed");
    state->position_retract = true;
}

void m0603_homing_confirm_origin(motor_homing_t *state)
{
    enter_phase(state, MOTOR_HOMING_DONE, "mechanical origin confirmed");
    state->stable_samples         = 0U;
    state->settle_retry_count     = 0U;
    state->confirm_existing_limit = false;
    state->position_retract       = false;
}

void m0603_homing_fail(motor_homing_t *state, const char *reason)
{
    enter_phase(state, MOTOR_HOMING_FAILED, reason);
    state->stable_samples       = 0U;
    state->settle_retry_count   = 0U;
    state->recovery_limit_armed = !state->limit_candidate_active;
    state->position_retract     = false;
}

void m0603_homing_observe_release(motor_homing_t *state)
{
    if (!state->limit_read_failed && !state->limit_candidate_active && !state->limit_stable_active) {
        state->recovery_limit_armed = true;
    }
}

void m0603_homing_begin_recovery(motor_homing_t *state, const m0603_homing_clock_t *clock)
{
    enter_phase(state, MOTOR_HOMING_RECOVERING, "disabled at confirmed retract limit");
    state->deadline_ms           = clock->deadline_ms;
    state->stable_samples        = 0U;
    state->last_stop_feedback_ms = clock->feedback_ms;
    state->last_brake_ms         = clock->now_ms - HOMING_BRAKE_RETRY_MS;
}

void m0603_homing_clear_for_restart(motor_homing_t *state)
{
    enter_phase(state, MOTOR_HOMING_NOT_STARTED, "fault cleared");
    state->stable_samples     = 0U;
    state->settle_retry_count = 0U;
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
        if (m0603_homing_sample_stopped(
                state, &(m0603_stopped_feedback_t){ .stamp_ms  = input->last_control_feedback_ms,
                                                    .valid     = input->control_valid,
                                                    .speed_raw = input->speed_raw })) {
            input->ops->confirm_origin(now_ms);
        }
        break;
    default:
        break;
    }
}
