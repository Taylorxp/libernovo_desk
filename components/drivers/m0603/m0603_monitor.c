/** @file m0603_monitor.c @brief 独立 M0603 母线电流、外端与位置进度保护。 */
#include "m0603_monitor.h"
#include "app_log.h"
#include <math.h>
#include <stddef.h>

static const char *const TAG = "m0603_link";
enum {
    /* 母线遇阻只看电流本身，连续 2 个新鲜母线样本超阈值即确认，缩短触发延迟。 */
    BUS_STALL_CONFIRM_SAMPLES = 2U,
    /* 普通定位最后 20 mm 进入减速区，仍需确认位置是否真的停滞。 */
    PROGRESS_STALL_DECEL_MARGIN_MM = 20,
    PROGRESS_STALL_CONFIRM_MS      = 120U,
    /* 启动宽限需覆盖静摩擦挣扎期（实测 130~200ms）加反馈帧延迟，真实硬堵转仍由母线判据兜底。 */
    PROGRESS_STALL_START_GRACE_MS = 400U,
    /* 普通定位近目标仍要触发看门狗，缩短确认时间避免持续外顶。 */
    NEAR_TARGET_PROGRESS_STALL_CONFIRM_MS = 300U,
    FOLLOW_PROGRESS_STALL_CONFIRM_MS      = 700U,
    PROGRESS_MOTION_MIN_TICKS             = 16,
    /* 外端锁存期间位置上报日志限频间隔，避免手动推拉时刷屏。 */
};
static const float progress_motion_threshold_mm_ = 0.05F;
/* 近目标位置推进需达到 0.5 mm 才重置停滞计时，防止微小爬行无限续命。 */
static const float near_target_progress_threshold_mm_ = 0.5F;
static double      raw_current_to_ma(int16_t current_raw)
{
    return (double)current_raw * 4000.0 / 32767.0;
}
static void reset_bus_stall_tracking(m0603_monitor_t *state)
{
    state->bus_stall_sample_count = 0U;
    state->bus_stall_sequence     = 0U;
}

static bool detect_bus_stall(m0603_monitor_t *state, const m0603_monitor_input_t *input)
{
    const drv_m0603_snapshot_t *snapshot      = input->snapshot;
    const uint16_t              threshold_raw = input->config->speed_loop_stall_bus_current_raw;
    if (threshold_raw == 0U) {
        reset_bus_stall_tracking(state);
        return false;
    }
    if (!snapshot->speed_loop_active || !snapshot->moving || !snapshot->origin_valid || snapshot->homing_active ||
        snapshot->fault || snapshot->outer_limit_reached || !snapshot->bus_current_valid ||
        snapshot->position_mm < 0.0F || fabsf(snapshot->target_mm - snapshot->position_mm) <= 0.5F) {
        reset_bus_stall_tracking(state);
        return false;
    }
    if (snapshot->bus_current_sequence == state->bus_stall_sequence) {
        return false;
    }
    /* 只对新到达的母线反馈样本计数，重复状态帧不能重复累计。 */
    state->bus_stall_sequence = snapshot->bus_current_sequence;
    const int32_t magnitude =
        snapshot->bus_current_raw < 0 ? -(int32_t)snapshot->bus_current_raw : (int32_t)snapshot->bus_current_raw;
    if (magnitude < (int32_t)threshold_raw) {
        state->bus_stall_sample_count = 0U;
        return false;
    }
    if (state->bus_stall_sample_count < UINT8_MAX) {
        ++state->bus_stall_sample_count;
    }
    if (state->bus_stall_sample_count < BUS_STALL_CONFIRM_SAMPLES) {
        return false;
    }
    state->bus_stall_sample_count = 0U;
    APP_LOGW(
        TAG,
        "Bus stall detected: bus_raw=%d bus_ma=%.1f threshold_raw=%u iq_raw=%d "
        "position_mm=%.3f target_mm=%.3f speed_rpm=%.1f confirm_samples=%u",
        snapshot->bus_current_raw, raw_current_to_ma(snapshot->bus_current_raw), (unsigned int)threshold_raw,
        snapshot->iq_current_raw, (double)snapshot->position_mm, (double)snapshot->target_mm,
        (double)snapshot->velocity_rpm, (unsigned int)BUS_STALL_CONFIRM_SAMPLES);
    return true;
}

static void update_outward_stall(
    m0603_monitor_t *state, const m0603_monitor_input_t *input, uint32_t now_ms, bool bus_stall_detected)
{
    if (state->speed_recovery_requested) {
        state->stall_tracking = false;
        return;
    }
    const drv_m0603_snapshot_t *snapshot    = input->snapshot;
    const drv_m0603_config_t   *config      = input->config;
    const bool                  motor_stall = (snapshot->fault_code & 0x08U) != 0U;
    const bool                  target_near = fabsf(snapshot->target_mm - snapshot->position_mm) <= 1.0F;
    const bool                  outward     = snapshot->origin_valid && !snapshot->homing_active &&
                         (snapshot->speed_loop_active || motor_stall) && !target_near &&
                         snapshot->target_mm > snapshot->position_mm + 0.5F;
    if (!outward || (!bus_stall_detected && !motor_stall)) {
        state->stall_tracking = false;
        return;
    }
    /* 母线确认后立即停车；仅电机故障位时保留位置稳定确认，避免瞬时负载误判。 */
    if (!bus_stall_detected) {
        if (!state->stall_tracking) {
            state->stall_tracking     = true;
            state->stall_reference_mm = snapshot->position_mm;
            state->stall_started_ms   = now_ms;
            return;
        }
        const bool position_stable = fabsf(snapshot->position_mm - state->stall_reference_mm) <=
                                     (float)config->outward_stall_position_um / 1000.0F;
        if (!position_stable || now_ms - state->stall_started_ms < config->outward_stall_confirm_ms) {
            return;
        }
    }
    /* 母线触发时用母线停车原因，电机故障位仍保留外端极限原因。 */
    const drv_m0603b223_speed_loop_stop_reason_t stop_reason =
        bus_stall_detected ? DRV_M0603B223_SPEED_LOOP_STOP_BUS_CURRENT : DRV_M0603B223_SPEED_LOOP_STOP_OUTWARD_LIMIT;
    if (!input->stop(stop_reason)) {
        APP_LOGE(
            TAG, "Outward stall stop rejected: iq_raw=%d iq_ma=%.1f total_raw=%d total_ma=%.1f",
            snapshot->iq_current_raw, raw_current_to_ma(snapshot->iq_current_raw), snapshot->bus_current_raw,
            raw_current_to_ma(snapshot->bus_current_raw));
        return;
    }
    input->failure(DRV_M0603_MOTION_OUTER_BLOCKED);
    state->stall_tracking           = false;
    state->speed_recovery_requested = true;
    input->latch_outer();
    APP_LOGW(
        TAG,
        "Outward stall classified as structural limit 230 mm: trigger=%s iq_raw=%d iq_ma=%.1f "
        "total_raw=%d total_ma=%.1f",
        bus_stall_detected ? "bus" : "motor_fault", snapshot->iq_current_raw,
        raw_current_to_ma(snapshot->iq_current_raw), snapshot->bus_current_raw,
        raw_current_to_ma(snapshot->bus_current_raw));
}

static bool speed_loop_motion_expected(const drv_m0603_snapshot_t *snapshot)
{
    if (snapshot == NULL || snapshot->fault || snapshot->outer_limit_reached) {
        return false;
    }
    if (snapshot->homing_active) {
        /* 只在真实寻位运动时跟踪原始位置，握手和限位停稳阶段不计入停滞。 */
        return snapshot->moving && !snapshot->limit_active;
    }
    if (!snapshot->origin_valid) {
        return false;
    }
    return snapshot->position_mm >= 0.0F && fabsf(snapshot->target_mm - snapshot->position_mm) > 0.5F;
}

static void
update_generic_speed_loop_stall(m0603_monitor_t *state, const m0603_monitor_input_t *input, bool bus_stall_detected)
{
    if (state->speed_recovery_requested || !bus_stall_detected) {
        return;
    }
    const drv_m0603_snapshot_t *snapshot = input->snapshot;
    const bool                  outward_normal_motion =
        snapshot->origin_valid && !snapshot->homing_active && snapshot->target_mm > snapshot->position_mm + 0.5F;
    /* 母线触发只要求母线反馈新鲜，不再依赖 Iq 有效性。 */
    if (!snapshot->speed_loop_active || !snapshot->bus_current_valid || snapshot->fault || snapshot->homing_active ||
        snapshot->outer_limit_reached || outward_normal_motion || !speed_loop_motion_expected(snapshot)) {
        return;
    }
    if (!input->stop(DRV_M0603B223_SPEED_LOOP_STOP_BUS_CURRENT)) {
        APP_LOGE(
            TAG, "Speed-loop stall stop rejected: iq_raw=%d iq_ma=%.1f total_raw=%d total_ma=%.1f",
            snapshot->iq_current_raw, raw_current_to_ma(snapshot->iq_current_raw), snapshot->bus_current_raw,
            raw_current_to_ma(snapshot->bus_current_raw));
        return;
    }
    input->failure(DRV_M0603_MOTION_BLOCKED);
    state->speed_recovery_requested = true;
    APP_LOGW(
        TAG,
        "Speed-loop stall detected: trigger=bus iq_raw=%d iq_ma=%.1f iq_valid=%u "
        "total_raw=%d total_ma=%.1f bus_valid=%u position_mm=%.3f homing=%u",
        snapshot->iq_current_raw, raw_current_to_ma(snapshot->iq_current_raw), (unsigned int)snapshot->iq_current_valid,
        snapshot->bus_current_raw, raw_current_to_ma(snapshot->bus_current_raw),
        (unsigned int)snapshot->bus_current_valid, (double)snapshot->position_mm,
        (unsigned int)snapshot->homing_active);
}

static void reset_progress_tracking(m0603_monitor_t *state)
{
    state->progress_tracking     = false;
    state->progress_seen_motion  = false;
    state->progress_raw_tracking = false;
}

static void
update_speed_loop_progress_stall(m0603_monitor_t *state, const m0603_monitor_input_t *input, uint32_t now_ms)
{
    const drv_m0603_snapshot_t *snapshot = input->snapshot;
    if (state->speed_recovery_requested) {
        reset_progress_tracking(state);
        if (snapshot->current_loop_active || !snapshot->speed_loop_active) {
            state->speed_recovery_requested = false;
        }
        return;
    }
    /* 回零尚无逻辑坐标，必须跳过普通目标容差并走后面的原始编码器分支。 */
    if (!snapshot->homing_active && fabsf(snapshot->target_mm - snapshot->position_mm) <= 1.0F) {
        reset_progress_tracking(state);
        return;
    }
    if (!snapshot->speed_loop_active || !speed_loop_motion_expected(snapshot)) {
        reset_progress_tracking(state);
        return;
    }
    const bool use_raw_position = snapshot->homing_active;
    if (use_raw_position && !snapshot->raw_position_valid) {
        reset_progress_tracking(state);
        return;
    }
    if (state->progress_tracking && state->progress_raw_tracking != use_raw_position) {
        reset_progress_tracking(state);
    }
    if (!state->progress_tracking) {
        state->progress_tracking     = true;
        state->progress_seen_motion  = false;
        state->progress_raw_tracking = use_raw_position;
        if (use_raw_position) {
            state->progress_reference_ticks = snapshot->raw_position_ticks;
            APP_LOGD(TAG, "Homing progress tracking started: raw_ticks=%lld", (long long)snapshot->raw_position_ticks);
        } else {
            state->progress_reference_mm = snapshot->position_mm;
        }
        state->progress_since_ms = now_ms;
        return;
    }
    /* 最低 0.1 rpm 时推进 0.05 mm 约需 263 ms；随动减速 700 ms 覆盖两倍推进时间与余量。 */
    const float remaining_mm    = fabsf(snapshot->target_mm - snapshot->position_mm);
    const float decel_margin_mm = state->motion_deceleration_um > 0U ? (float)state->motion_deceleration_um / 1000.0F
                                                                     : (float)PROGRESS_STALL_DECEL_MARGIN_MM;
    const bool  near_target =
        !use_raw_position && state->motion_deceleration_um == 0U && remaining_mm <= decel_margin_mm;
    const float progress_threshold_mm = (near_target && state->progress_seen_motion)
                                            ? near_target_progress_threshold_mm_
                                            : progress_motion_threshold_mm_;
    bool        position_advanced     = false;
    if (use_raw_position) {
        int64_t movement = snapshot->raw_position_ticks - state->progress_reference_ticks;
        if (movement < 0) {
            movement = -movement;
        }
        position_advanced = movement >= PROGRESS_MOTION_MIN_TICKS;
        if (position_advanced) {
            state->progress_reference_ticks = snapshot->raw_position_ticks;
        }
    } else {
        position_advanced = fabsf(snapshot->position_mm - state->progress_reference_mm) > progress_threshold_mm;
        if (position_advanced) {
            state->progress_reference_mm = snapshot->position_mm;
        }
    }
    if (position_advanced) {
        state->progress_since_ms    = now_ms;
        state->progress_seen_motion = true;
    }
    /* 普通定位近目标缩短确认窗口；随动减速窗口仍需保持 700 ms。 */
    uint32_t confirm_ms;
    if (state->motion_deceleration_um > 0U) {
        confirm_ms = FOLLOW_PROGRESS_STALL_CONFIRM_MS;
    } else if (near_target) {
        confirm_ms =
            state->progress_seen_motion ? NEAR_TARGET_PROGRESS_STALL_CONFIRM_MS : PROGRESS_STALL_START_GRACE_MS;
    } else {
        confirm_ms = state->progress_seen_motion ? PROGRESS_STALL_CONFIRM_MS : PROGRESS_STALL_START_GRACE_MS;
    }
    if (now_ms - state->progress_since_ms < confirm_ms) {
        return;
    }
    if (!input->stop(DRV_M0603B223_SPEED_LOOP_STOP_PROGRESS)) {
        state->progress_since_ms = now_ms;
        return;
    }
    const bool outward_stall = !snapshot->homing_active && snapshot->target_mm > snapshot->position_mm;
    /* 进度停滞只按受阻失败上报，不锁存外端结构极限，避免低速近目标误报 0x1003。 */
    input->failure(DRV_M0603_MOTION_BLOCKED);
    APP_LOGW(
        TAG, "Progress stall classified as blocked: cycle=%lu outward=%u near_target=%u",
        (unsigned long)snapshot->motion_cycle_id, (unsigned int)outward_stall, (unsigned int)near_target);
    reset_progress_tracking(state);
    state->speed_recovery_requested = true;
    APP_LOGW(
        TAG,
        "Speed-loop progress stall: target_mm=%.3f position_mm=%.3f "
        "raw_ticks=%lld velocity_rpm=%.1f bus_raw=%d bus_valid=%u outward=%u homing=%u "
        "near_target=%u",
        (double)snapshot->target_mm, (double)snapshot->position_mm, (long long)snapshot->raw_position_ticks,
        (double)snapshot->velocity_rpm, snapshot->bus_current_raw, (unsigned int)snapshot->bus_current_valid,
        (unsigned int)outward_stall, (unsigned int)snapshot->homing_active, (unsigned int)near_target);
}
void m0603_monitor_target(m0603_monitor_t *state, const m0603_monitor_target_t *target)
{
    state->motion_deceleration_um = target->deceleration_um;
    if (target->ordinary)
        state->stall_tracking = false;
    if (!state->progress_tracking) {
        state->progress_tracking     = true;
        state->progress_seen_motion  = false;
        state->progress_raw_tracking = false;
        state->progress_reference_mm = target->position_mm;
        state->progress_since_ms     = target->now_ms;
    }
    state->speed_recovery_requested = false;
}

void m0603_monitor_stop(m0603_monitor_t *state, bool clear_deceleration)
{
    if (clear_deceleration)
        state->motion_deceleration_um = 0;
    reset_progress_tracking(state);
    reset_bus_stall_tracking(state);
    state->speed_recovery_requested = false;
    state->stall_tracking           = false;
}
void m0603_monitor_step(m0603_monitor_t *state, const m0603_monitor_input_t *input, uint32_t now_ms)
{
    const bool bus_stall = detect_bus_stall(state, input);
    update_outward_stall(state, input, now_ms, bus_stall);
    update_generic_speed_loop_stall(state, input, bus_stall);
    update_speed_loop_progress_stall(state, input, now_ms);
}
