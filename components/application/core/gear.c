/**
 * @file gear.c
 * @brief 档位存储、联动序列、重叠估计和取消归同一业务所有者。
 */
#include "gear.h"
#include "app_motion_rules.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "app_log.h"
#include "desk_service.h"
#include "keyboard_service.h"

static const char      *TAG = "app_control";
static const gear_io_t *gear_io_;

enum {
    CONTROL_GEAR_TIMEOUT_MS             = 300000U,
    CONTROL_GEAR_STALL_CONFIRM_MS       = 3000U,
    CONTROL_GEAR_OVERLAP_LEAD_MS        = 200U,
    CONTROL_GEAR_VELOCITY_MIN_SAMPLE_MS = 20U,
    CONTROL_GEAR_VELOCITY_MAX_SAMPLE_MS = 500U,
    GEAR_DESK_FEEDBACK_MAX_AGE_MS       = 1500U,
    GEAR_TRAY_FEEDBACK_MAX_AGE_MS       = 500U,
};

typedef enum gear_phase {
    GEAR_IDLE = 0,
    GEAR_KEYBOARD_FIRST,
    GEAR_DESK_MOVE,
    GEAR_KEYBOARD_LAST,
    GEAR_COMPLETE,
    GEAR_FAULT,
} gear_phase_t;

typedef struct gear_velocity_tracker {
    uint32_t sampled_ms;
    float    position_mm;
    float    velocity_mm_s; /**< 有符号位置速度，朝目标才有有效 ETA。 */
} gear_velocity_tracker_t;

typedef struct gear_motion_state {
    float                   keyboard_target_mm;
    bool                    keyboard_extend_required;
    bool                    keyboard_extend_started;
    bool                    desk_started;
    uint32_t                desk_command_ms;     /**< 本轮桌面目标真实受理时间。 */
    uint32_t                keyboard_command_ms; /**< 本轮小桌板目标（含重试）真实受理时间。 */
    gear_velocity_tracker_t keyboard_velocity;
    gear_velocity_tracker_t desk_velocity;
} gear_motion_state_t;

static gear_phase_t        gear_phase_;
static uint8_t             gear_target_;
static bool                gear_follow_owns_keyboard_;
static gear_motion_state_t gear_motion_;
static uint32_t            gear_phase_started_ms_;
static uint16_t            gear_height_mm_[APP_GEAR_COUNT]   = { 650U, 1030U, 770U, 800U };
static float               gear_keyboard_mm_[APP_GEAR_COUNT] = { 0.0F, 80.0F, 160.0F, 225.0F };
static uint32_t            gear_stall_since_ms_;

app_status_t gear_prepare_save(uint8_t gear, app_persist_request_t *request)
{
    if (gear < 1U || gear > APP_GEAR_COUNT) {
        return APP_ERR_INVALID_ARG;
    }
    desk_snapshot_t             desk     = { 0 };
    keyboard_service_snapshot_t keyboard = { 0 };
    if (!desk_service_snapshot(&desk) || !desk.height_valid || !keyboard_service_snapshot(&keyboard) ||
        !keyboard.origin_valid || keyboard.position_mm < 0.0F) {
        return APP_ERR_INVALID_STATE;
    }
    memcpy(request->heights, gear_height_mm_, sizeof(request->heights));
    memcpy(request->positions, gear_keyboard_mm_, sizeof(request->positions));
    request->heights[gear - 1U]   = (uint16_t)desk.height_mm;
    request->positions[gear - 1U] = fminf(keyboard.position_mm, keyboard_service_command_max_mm());
    return APP_OK;
}

static app_status_t send_keyboard_target(float target_mm)
{
    const app_command_t command = {
        .type        = APP_CMD_KEYBOARD_POSITION,
        .source      = APP_SOURCE_HAND_CONTROLLER,
        .float_value = target_mm,
    };
    return keyboard_service_handle(&command);
}

static void enter_gear_phase(gear_phase_t phase)
{
    gear_phase_            = phase;
    gear_phase_started_ms_ = gear_io_->now_ms();
    gear_stall_since_ms_   = 0U;
    gear_io_->changed();
    APP_LOGI(TAG, "Gear phase changed phase=%u", (unsigned)phase);
}

static void clear_gear_motion_state(void)
{
    const float keyboard_target_mm = gear_motion_.keyboard_target_mm;

    memset(&gear_motion_, 0, sizeof(gear_motion_));
    gear_motion_.keyboard_target_mm = keyboard_target_mm;
}

/** @brief 桌面位置必须源于当前有效反馈，而非设备端口的启动状态。 */
static bool desk_feedback_fresh(const desk_snapshot_t *desk, uint32_t now_ms)
{
    return desk->online && desk->height_valid && now_ms - desk->sampled_ms <= GEAR_DESK_FEEDBACK_MAX_AGE_MS;
}

/** @brief 小桌板无效或过期的位置不得用于跨轴放行。 */
static bool keyboard_feedback_fresh(const keyboard_service_snapshot_t *keyboard, uint32_t now_ms)
{
    const bool position_valid =
        keyboard->position_valid && isfinite(keyboard->position_mm) && keyboard->position_mm >= 0.0F;
    const bool online = keyboard->online && keyboard->origin_valid;
    return online && position_valid && now_ms - keyboard->position_sampled_ms <= GEAR_TRAY_FEEDBACK_MAX_AGE_MS;
}

/** @brief 命令前及同毫秒位置样本不作为本次动作的到位或重叠放行依据。 */
static bool after_command(uint32_t sampled_ms, uint32_t command_ms)
{
    return (int32_t)(sampled_ms - command_ms) > 0;
}

/** @brief 仅在桌面目标受理后建立本轮反馈分界，清除旧方向的速度估计。 */
static void note_desk_target(const desk_snapshot_t *desk)
{
    gear_motion_.desk_started    = true;
    gear_motion_.desk_command_ms = gear_io_->now_ms();
    gear_motion_.desk_velocity =
        (gear_velocity_tracker_t){ .sampled_ms = desk->sampled_ms, .position_mm = (float)desk->height_mm };
}

/** @brief 每次小桌板目标受理（包括重试）建立新反馈分界。 */
static void note_keyboard_target(const keyboard_service_snapshot_t *keyboard)
{
    gear_motion_.keyboard_command_ms = gear_io_->now_ms();
    gear_motion_.keyboard_velocity =
        (gear_velocity_tracker_t){ .sampled_ms = keyboard->position_sampled_ms, .position_mm = keyboard->position_mm };
}

/** @brief 只累计实际更新的位置；无效、倒退或不足采样间隔不得借旧速度放行。 */
static void track_gear_velocity(gear_velocity_tracker_t *tracker, uint32_t sampled_ms, float position_mm)
{
    if (tracker == NULL)
        return;
    if (sampled_ms == 0U || !isfinite(position_mm)) {
        *tracker = (gear_velocity_tracker_t){ 0 };
        return;
    }
    if (tracker->sampled_ms == 0U) {
        tracker->sampled_ms  = sampled_ms;
        tracker->position_mm = position_mm;
        return;
    }
    if (sampled_ms == tracker->sampled_ms) {
        /* 同一时刻不得用不同位置和旧速度合成 ETA。 */
        if (position_mm != tracker->position_mm) {
            tracker->position_mm   = position_mm;
            tracker->velocity_mm_s = 0.0F;
        }
        return;
    }
    if (!after_command(sampled_ms, tracker->sampled_ms)) {
        *tracker = (gear_velocity_tracker_t){ 0 };
        return;
    }
    const uint32_t elapsed_ms = sampled_ms - tracker->sampled_ms;
    if (elapsed_ms < CONTROL_GEAR_VELOCITY_MIN_SAMPLE_MS) {
        /* 保留参考点以累积到最小采样间隔，但新样本未建立新速度，不沿用估计。 */
        tracker->velocity_mm_s = 0.0F;
        return;
    }
    if (elapsed_ms <= CONTROL_GEAR_VELOCITY_MAX_SAMPLE_MS) {
        tracker->velocity_mm_s = (position_mm - tracker->position_mm) * 1000.0F / (float)elapsed_ms;
    } else {
        tracker->velocity_mm_s = 0.0F;
    }
    tracker->sampled_ms  = sampled_ms;
    tracker->position_mm = position_mm;
}

/** @brief 用目标减当前位置的有符号距离投影速度；远离目标时 ETA 无效。 */
static uint32_t
estimate_gear_time_to_target_ms(const gear_velocity_tracker_t *tracker, float signed_remaining_mm, uint32_t now_ms)
{
    if (tracker == NULL || signed_remaining_mm == 0.0F) {
        return 0U;
    }
    const int32_t sample_age_ms = (int32_t)(now_ms - tracker->sampled_ms);
    const float   closing_mm_s  = signed_remaining_mm > 0.0F ? tracker->velocity_mm_s : -tracker->velocity_mm_s;
    if (tracker->sampled_ms == 0U || sample_age_ms < 0 ||
        (uint32_t)sample_age_ms > CONTROL_GEAR_VELOCITY_MAX_SAMPLE_MS || !isfinite(closing_mm_s) ||
        closing_mm_s < 0.05F) {
        return UINT32_MAX;
    }
    const float remaining_ms = fabsf(signed_remaining_mm) * 1000.0F / closing_mm_s;
    if (!isfinite(remaining_ms) || remaining_ms >= (float)UINT32_MAX) {
        return UINT32_MAX;
    }
    return (uint32_t)ceilf(remaining_ms);
}

static app_status_t send_gear_desk_target(uint16_t target_height_mm)
{
    const app_command_t command = {
        .type      = APP_CMD_DESK_HEIGHT,
        .source    = APP_SOURCE_HAND_CONTROLLER,
        .int_value = target_height_mm,
    };

    return desk_service_handle(&command);
}

void gear_fail(app_status_t error, uint32_t os_error)
{
    if (!gear_follow_owns_keyboard_) {
        (void)keyboard_service_handle(&(app_command_t){
            .type   = APP_CMD_KEYBOARD_EMERGENCY_STOP,
            .source = APP_SOURCE_HAND_CONTROLLER,
        });
    }
    const app_command_t stop = {
        .type   = APP_CMD_DESK_EMERGENCY_STOP,
        .source = APP_SOURCE_HAND_CONTROLLER,
    };
    (void)desk_service_handle(&stop);
    enter_gear_phase(GEAR_FAULT);
    gear_io_->finish(error, os_error);
    clear_gear_motion_state();
    APP_LOGE(TAG, "Gear sequence fault index=%u", (unsigned)gear_target_);
}

app_status_t gear_start(uint8_t gear)
{
    if (gear < 1U || gear > APP_GEAR_COUNT) {
        return APP_ERR_INVALID_ARG;
    }
    if (!prv_is_follow_enabled() && !keyboard_service_is_ready()) {
        return APP_ERR_INVALID_STATE;
    }
    desk_snapshot_t             desk     = { 0 };
    keyboard_service_snapshot_t keyboard = { 0 };
    const uint32_t              now_ms   = gear_io_->now_ms();
    if (!desk_service_snapshot(&desk) || !desk_feedback_fresh(&desk, now_ms)) {
        return APP_ERR_INVALID_STATE;
    }
    follow_service_status_t follow_status = { 0 };
    if (!follow_service_get_status(&follow_status)) {
        return APP_ERR_INVALID_STATE;
    }
    if (gear_io_->active(NULL) && gear_target_ == gear) {
        APP_LOGI(TAG, "Gear already active index=%u", (unsigned int)gear);
        return APP_OK;
    }
    const bool follow_owns_keyboard = follow_status.follow_enabled;
    if (follow_owns_keyboard) {
        const app_status_t error = send_gear_desk_target(gear_height_mm_[gear - 1U]);
        if (error == APP_OK) {
            gear_abandon(APP_CMD_DESK_HEIGHT);
            clear_gear_motion_state();
            gear_motion_.keyboard_target_mm = gear_keyboard_mm_[gear - 1U];
            note_desk_target(&desk);
            gear_target_               = gear;
            gear_follow_owns_keyboard_ = true;
            enter_gear_phase(GEAR_DESK_MOVE);
        }
        return error;
    }
    if (!keyboard_service_snapshot(&keyboard) || !keyboard_feedback_fresh(&keyboard, now_ms) ||
        follow_status.follow_height_delta_mm == 0U) {
        return APP_ERR_INVALID_STATE;
    }
    const uint16_t target_height_mm        = gear_height_mm_[gear - 1U];
    const uint16_t height_delta_mm         = follow_status.follow_height_delta_mm;
    const int32_t  height_difference_mm    = abs((int32_t)target_height_mm - desk.height_mm);
    const bool     retract_required        = height_difference_mm > (int32_t)height_delta_mm;
    const float    keyboard_max_mm         = keyboard_service_command_max_mm();
    const float    keyboard_current_mm     = fminf(keyboard.position_mm, keyboard_max_mm);
    const float    gear_keyboard_target_mm = fminf(gear_keyboard_mm_[gear - 1U], keyboard_max_mm);
    const float    keyboard_target_mm      = retract_required ? gear_keyboard_target_mm : keyboard_current_mm;
    app_status_t   error;

    if (retract_required) {
        error = send_keyboard_target(0.0F);
        if (error == APP_OK) {
            if (desk.moving) {
                (void)desk_service_handle(&(app_command_t){
                    .type   = APP_CMD_DESK_STOP,
                    .source = APP_SOURCE_HAND_CONTROLLER,
                });
            }
            gear_abandon(APP_CMD_KEYBOARD_POSITION);
        }
    } else {
        error = send_gear_desk_target(target_height_mm);
        if (error == APP_OK) {
            if (keyboard.moving) {
                (void)keyboard_service_stop_motion();
            }
            gear_abandon(APP_CMD_DESK_HEIGHT);
        }
    }
    if (error != APP_OK) {
        return error;
    }
    clear_gear_motion_state();
    gear_motion_.keyboard_target_mm       = keyboard_target_mm;
    gear_motion_.keyboard_extend_required = retract_required && keyboard_target_mm > 0.0F;
    if (retract_required) {
        note_keyboard_target(&keyboard);
    } else {
        note_desk_target(&desk);
    }
    gear_target_               = gear;
    gear_follow_owns_keyboard_ = false;
    enter_gear_phase(retract_required ? GEAR_KEYBOARD_FIRST : GEAR_DESK_MOVE);
    APP_LOGI(
        TAG,
        "Gear height decision target_mm=%u current_mm=%ld delta_mm=%ld threshold_mm=%u retract=%u "
        "keyboard_target_mm=%.2f",
        (unsigned)target_height_mm, (long)desk.height_mm, (long)height_difference_mm, (unsigned)height_delta_mm,
        (unsigned)retract_required, (double)keyboard_target_mm);
    return APP_OK;
}

void gear_tick(void)
{
    if (gear_phase_ == GEAR_IDLE || gear_phase_ == GEAR_COMPLETE || gear_phase_ == GEAR_FAULT) {
        return;
    }
    const uint32_t              now_ms           = gear_io_->now_ms();
    desk_snapshot_t             desk             = { 0 };
    keyboard_service_snapshot_t keyboard         = { 0 };
    const bool                  desk_read        = desk_service_snapshot(&desk);
    const bool                  keyboard_read    = keyboard_service_snapshot(&keyboard);
    const uint16_t              target_height_mm = gear_height_mm_[gear_target_ - 1U];
    const bool                  desk_fresh       = desk_read && desk_feedback_fresh(&desk, now_ms);
    const bool                  keyboard_fresh   = keyboard_read && keyboard_feedback_fresh(&keyboard, now_ms);
    /* 随动模式档位只拥有桌面轴，不要求与独立随动轴同时到位。 */
    const bool feedback_ready = desk_fresh && (gear_follow_owns_keyboard_ || keyboard_fresh);
    const bool desk_after_target =
        feedback_ready && gear_motion_.desk_started && after_command(desk.sampled_ms, gear_motion_.desk_command_ms);
    const bool keyboard_after_target = feedback_ready && keyboard_fresh &&
                                       after_command(keyboard.position_sampled_ms, gear_motion_.keyboard_command_ms);
    if (!gear_follow_owns_keyboard_) {
        if (keyboard_after_target)
            track_gear_velocity(&gear_motion_.keyboard_velocity, keyboard.position_sampled_ms, keyboard.position_mm);
        else if (!feedback_ready || !keyboard_fresh)
            gear_motion_.keyboard_velocity = (gear_velocity_tracker_t){ 0 };
        if (desk_after_target)
            track_gear_velocity(&gear_motion_.desk_velocity, desk.sampled_ms, (float)desk.height_mm);
        else if (!feedback_ready || !desk_fresh)
            gear_motion_.desk_velocity = (gear_velocity_tracker_t){ 0 };
    }
    const bool keyboard_at_zero = keyboard_after_target && keyboard_reached_target(&keyboard, 0.0F);
    const bool keyboard_at_target =
        keyboard_after_target && keyboard_reached_target(&keyboard, gear_motion_.keyboard_target_mm);
    const bool desk_at_target =
        desk_after_target && !desk.moving && abs(desk.height_mm - (int32_t)target_height_mm) <= 3;
    bool phase_reached = false;
    if (gear_follow_owns_keyboard_) {
        phase_reached = desk_at_target;
    } else if (gear_phase_ == GEAR_KEYBOARD_FIRST) {
        phase_reached = keyboard_at_zero;
    } else if (gear_phase_ == GEAR_DESK_MOVE) {
        phase_reached = desk_at_target && !gear_motion_.keyboard_extend_required;
    } else if (gear_phase_ == GEAR_KEYBOARD_LAST) {
        phase_reached = desk_at_target && keyboard_at_target;
    }
    if (desk.moving || (!gear_follow_owns_keyboard_ && keyboard.moving)) {
        gear_stall_since_ms_ = 0U;
    } else if (gear_stall_since_ms_ == 0U && now_ms - gear_phase_started_ms_ >= 200U) {
        gear_stall_since_ms_ = now_ms;
    }
    const bool stalled =
        !phase_reached && gear_stall_since_ms_ != 0U && now_ms - gear_stall_since_ms_ >= CONTROL_GEAR_STALL_CONFIRM_MS;
    uint32_t   started_ms       = 0U;
    const bool timed_out        = gear_io_->active(&started_ms) && now_ms - started_ms >= CONTROL_GEAR_TIMEOUT_MS;
    const bool keyboard_fault   = !gear_follow_owns_keyboard_ && (keyboard.fault || keyboard.outer_limit_reached);
    const bool keyboard_blocked = !gear_follow_owns_keyboard_ && keyboard.motion_failure != APP_KEYBOARD_MOTION_OK;
    if (timed_out || keyboard_fault || keyboard_blocked || (desk.error_valid && desk.error_code != 0U) || stalled) {
        app_status_t failure  = APP_FAIL;
        uint32_t     os_error = APP_ERROR_DESK_FAULT;
        if (!gear_follow_owns_keyboard_ && keyboard.outer_limit_reached) {
            os_error = APP_ERROR_KEYBOARD_OUTER_STALL;
        } else if (!gear_follow_owns_keyboard_ && keyboard.fault) {
            os_error = APP_ERROR_KEYBOARD_FAULT;
        } else if (keyboard_blocked) {
            os_error = keyboard.motion_failure == APP_KEYBOARD_MOTION_OUTER_BLOCKED ? APP_ERROR_KEYBOARD_OUTER_STALL
                                                                                    : APP_ERROR_POSITION_NOT_REACHED;
            APP_LOGW(
                TAG, "Gear keyboard motion failure: reason=%u os_error=0x%04lX", (unsigned int)keyboard.motion_failure,
                (unsigned long)os_error);
        } else if (timed_out) {
            failure  = APP_ERR_TIMEOUT;
            os_error = APP_ERROR_TIMEOUT;
        } else if (stalled) {
            os_error = APP_ERROR_POSITION_NOT_REACHED;
        }
        gear_fail(failure, os_error);
        return;
    }
    /* 保留原故障、失速及总期限判断；无新鲜证据时不驱动下一轴或伪造完成。 */
    if (!feedback_ready)
        return;
    if (gear_follow_owns_keyboard_) {
        if (gear_phase_ == GEAR_DESK_MOVE && desk_at_target) {
            enter_gear_phase(GEAR_COMPLETE);
        }
    } else if (gear_phase_ == GEAR_KEYBOARD_FIRST) {
        const float    keyboard_remaining_mm = fmaxf(keyboard.position_mm, 0.0F);
        const uint32_t keyboard_remaining_ms =
            estimate_gear_time_to_target_ms(&gear_motion_.keyboard_velocity, -keyboard_remaining_mm, now_ms);
        const bool keyboard_near_zero =
            keyboard_after_target &&
            (keyboard_remaining_mm <= 2.0F || keyboard_remaining_ms <= CONTROL_GEAR_OVERLAP_LEAD_MS);
        if (!gear_motion_.desk_started && keyboard_near_zero) {
            if (send_gear_desk_target(target_height_mm) != APP_OK) {
                gear_fail(APP_ERR_INVALID_STATE, APP_ERROR_POSITION_NOT_REACHED);
                return;
            }
            note_desk_target(&desk);
            APP_LOGI(
                TAG, "Gear desk overlap started keyboard_mm=%.2f keyboard_eta_ms=%lu", (double)keyboard.position_mm,
                (unsigned long)keyboard_remaining_ms);
        }
        if (keyboard_at_zero) {
            if (!gear_motion_.desk_started) {
                if (send_gear_desk_target(target_height_mm) != APP_OK) {
                    gear_fail(APP_ERR_INVALID_STATE, APP_ERROR_POSITION_NOT_REACHED);
                    return;
                }
                note_desk_target(&desk);
            }
            if (gear_motion_.keyboard_extend_required && desk_at_target) {
                if (send_keyboard_target(gear_motion_.keyboard_target_mm) != APP_OK) {
                    gear_fail(APP_ERR_INVALID_STATE, APP_ERROR_POSITION_NOT_REACHED);
                    return;
                }
                note_keyboard_target(&keyboard);
                gear_motion_.keyboard_extend_started = true;
                enter_gear_phase(GEAR_KEYBOARD_LAST);
            } else {
                enter_gear_phase(GEAR_DESK_MOVE);
            }
        } else if (
            keyboard_after_target && !gear_motion_.desk_started && !keyboard.moving &&
            now_ms - gear_phase_started_ms_ >= 1000U) {
            if (send_keyboard_target(0.0F) != APP_OK) {
                gear_fail(APP_ERR_INVALID_STATE, APP_ERROR_POSITION_NOT_REACHED);
                return;
            }
            note_keyboard_target(&keyboard);
            gear_phase_started_ms_ = now_ms;
        }
    } else if (gear_phase_ == GEAR_DESK_MOVE) {
        const float    signed_remaining_mm = (float)target_height_mm - (float)desk.height_mm;
        const float    desk_remaining_mm   = fabsf(signed_remaining_mm);
        const uint32_t desk_remaining_ms =
            estimate_gear_time_to_target_ms(&gear_motion_.desk_velocity, signed_remaining_mm, now_ms);
        const bool desk_near_target =
            desk_after_target && (desk_remaining_mm <= 3.0F || desk_remaining_ms <= CONTROL_GEAR_OVERLAP_LEAD_MS);
        if (gear_motion_.keyboard_extend_required && !gear_motion_.keyboard_extend_started && keyboard_at_zero &&
            (desk_at_target || desk_near_target)) {
            if (send_keyboard_target(gear_motion_.keyboard_target_mm) != APP_OK) {
                gear_fail(APP_ERR_INVALID_STATE, APP_ERROR_POSITION_NOT_REACHED);
                return;
            }
            note_keyboard_target(&keyboard);
            gear_motion_.keyboard_extend_started = true;
            APP_LOGI(
                TAG, "Gear keyboard extension overlap started desk_mm=%ld target_mm=%.2f desk_eta_ms=%lu",
                (long)desk.height_mm, (double)gear_motion_.keyboard_target_mm, (unsigned long)desk_remaining_ms);
            enter_gear_phase(GEAR_KEYBOARD_LAST);
        } else if (desk_at_target && !gear_motion_.keyboard_extend_required) {
            enter_gear_phase(GEAR_COMPLETE);
        }
    } else if (gear_phase_ == GEAR_KEYBOARD_LAST && desk_at_target && keyboard_at_target) {
        enter_gear_phase(GEAR_COMPLETE);
    }
    if (gear_phase_ == GEAR_COMPLETE) {
        gear_io_->finish(APP_OK, APP_ERROR_NONE);
        APP_LOGI(TAG, "Gear completed index=%u", (unsigned)gear_target_);
        gear_follow_owns_keyboard_ = false;
        clear_gear_motion_state();
        enter_gear_phase(GEAR_IDLE);
    }
}

void gear_cancel(void)
{
    gear_io_->finish(APP_OK, APP_ERROR_CANCELED_BY_STOP);
    if (gear_phase_ != GEAR_IDLE && gear_phase_ != GEAR_COMPLETE && gear_phase_ != GEAR_FAULT) {
        if (!gear_follow_owns_keyboard_) {
            (void)keyboard_service_handle(&(app_command_t){
                .type   = APP_CMD_KEYBOARD_STOP,
                .source = APP_SOURCE_HAND_CONTROLLER,
            });
        }
        const app_command_t stop = {
            .type   = APP_CMD_DESK_STOP,
            .source = APP_SOURCE_HAND_CONTROLLER,
        };
        (void)desk_service_handle(&stop);
        APP_LOGW(TAG, "Gear sequence cancelled by manual command");
    }
    gear_follow_owns_keyboard_ = false;
    clear_gear_motion_state();
    enter_gear_phase(GEAR_IDLE);
}

void gear_abandon(app_command_type_t replacement)
{
    if (gear_phase_ == GEAR_IDLE || gear_phase_ == GEAR_COMPLETE || gear_phase_ == GEAR_FAULT) {
        return;
    }
    const bool canceled_by_stop = replacement == APP_CMD_DESK_STOP || replacement == APP_CMD_DESK_EMERGENCY_STOP ||
                                  replacement == APP_CMD_KEYBOARD_STOP ||
                                  replacement == APP_CMD_KEYBOARD_EMERGENCY_STOP;
    gear_io_->finish(APP_OK, canceled_by_stop ? APP_ERROR_CANCELED_BY_STOP : APP_ERROR_SUPERSEDED);
    const bool keyboard_owned = replacement == APP_CMD_KEYBOARD_POSITION || replacement == APP_CMD_KEYBOARD_HOME ||
                                replacement == APP_CMD_KEYBOARD_STOP || replacement == APP_CMD_KEYBOARD_EMERGENCY_STOP;
    const bool desk_owned =
        is_desk_motion(replacement) || replacement == APP_CMD_DESK_STOP || replacement == APP_CMD_DESK_EMERGENCY_STOP;
    if (!keyboard_owned && !gear_follow_owns_keyboard_) {
        (void)keyboard_service_stop_motion();
    }
    if (!desk_owned) {
        const app_command_t stop = {
            .type   = APP_CMD_DESK_STOP,
            .source = APP_SOURCE_HAND_CONTROLLER,
        };

        (void)desk_service_handle(&stop);
    }
    gear_follow_owns_keyboard_ = false;
    clear_gear_motion_state();
    gear_stall_since_ms_ = 0U;
    enter_gear_phase(GEAR_IDLE);
}

/** @copydoc gear_configure */
void gear_configure(
    const uint16_t heights[APP_GEAR_COUNT], const uint16_t positions_tenths[APP_GEAR_COUNT], const gear_io_t *io)
{
    gear_io_ = io;
    memcpy(gear_height_mm_, heights, sizeof(gear_height_mm_));
    for (size_t index = 0U; index < APP_GEAR_COUNT; ++index)
        gear_keyboard_mm_[index] = (float)positions_tenths[index] / 10.0F;
}

/** @copydoc gear_apply_saved */
void gear_apply_saved(const app_persist_request_t *request)
{
    memcpy(gear_height_mm_, request->heights, sizeof(request->heights));
    memcpy(gear_keyboard_mm_, request->positions, sizeof(request->positions));
}

/** @copydoc gear_is_active */
bool gear_is_active(void)
{
    return gear_phase_ != GEAR_IDLE && gear_phase_ != GEAR_COMPLETE && gear_phase_ != GEAR_FAULT;
}

/** @copydoc gear_keyboard_leg */
bool gear_keyboard_leg(void)
{
    return !gear_follow_owns_keyboard_ && (gear_phase_ == GEAR_KEYBOARD_FIRST || gear_phase_ == GEAR_KEYBOARD_LAST);
}

/** @copydoc gear_fill */
void gear_fill(app_control_snapshot_t *snapshot)
{
    snapshot->gear_sequence_active = gear_is_active();
    snapshot->gear_phase           = (uint8_t)gear_phase_;
    snapshot->gear_action.gear     = gear_target_;
    snapshot->gear_action.target_height_mm =
        gear_target_ >= 1U && gear_target_ <= APP_GEAR_COUNT ? gear_height_mm_[gear_target_ - 1U] : 0;
    snapshot->gear_action.target_keyboard_mm = gear_motion_.keyboard_target_mm;
    memcpy(snapshot->gear_heights_mm, gear_height_mm_, sizeof(snapshot->gear_heights_mm));
    memcpy(snapshot->gear_keyboard_mm, gear_keyboard_mm_, sizeof(snapshot->gear_keyboard_mm));
}
