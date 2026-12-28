/** @file m0603_assist.c @brief 助力滤波、方向确认、反转零等待和限幅的独立状态机。 */
#include "m0603_assist.h"

#include <stddef.h>

#include "app_log.h"

#define ASSIST_CONTROL_MS        20U
#define ASSIST_START_SPEED_RAW   10
#define ASSIST_STOP_SPEED_RAW    5
#define ASSIST_DIRECTION_SAMPLES 3U
#define ASSIST_CURRENT_GAIN      20
#define ASSIST_MIN_CURRENT_RAW   300
#define ASSIST_MAX_CURRENT_RAW   1500
#define ASSIST_CURRENT_SLEW_RAW  200
#define ASSIST_REVERSE_ZERO_MS   150U
static const char *const TAG = "m0603b223";

static bool elapsed(uint32_t now_ms, uint32_t deadline_ms)
{
    return (int32_t)(now_ms - deadline_ms) >= 0;
}

void m0603_assist_reset(motor_assist_t *assist, drv_m0603b223_telemetry_t *telemetry)
{
    assist->active                = false;
    assist->current_raw           = 0;
    assist->logged_current_raw    = 0;
    assist->overspeed_latched     = false;
    assist->filtered_speed_raw    = 0;
    assist->assist_direction      = 0;
    assist->candidate_direction   = 0;
    assist->reverse_direction     = 0;
    assist->reverse_pending       = false;
    assist->speed_history_index   = 0U;
    assist->speed_history_count   = 0U;
    assist->direction_samples     = 0U;
    assist->stop_samples          = 0U;
    assist->reverse_samples       = 0U;
    assist->reverse_zero_since_ms = 0U;
    assist->last_assist_update_ms = 0U;
    telemetry->assist_active      = false;
    telemetry->assist_current_raw = 0;
}

/* 计算有符号整数的绝对值。 */
static int32_t assist_speed_magnitude(int16_t speed_raw)
{
    return speed_raw < 0 ? -(int32_t)speed_raw : speed_raw;
}

/* 返回速度符号；是否允许启动由独立速度门限判断。 */
static int8_t assist_speed_sign(int16_t speed_raw)
{
    if (speed_raw > 0) {
        return 1;
    }
    if (speed_raw < 0) {
        return -1;
    }
    return 0;
}

/* 把最新速度样本写入三帧中值滤波，降低单帧噪声对助力的影响。 */
static void update_assist_speed_filter(motor_assist_t *assist, int16_t speed_raw)
{
    assist->speed_history[assist->speed_history_index] = speed_raw;
    assist->speed_history_index = (uint8_t)((assist->speed_history_index + 1U) % ASSIST_SPEED_FILTER_SAMPLES);
    if (assist->speed_history_count < ASSIST_SPEED_FILTER_SAMPLES) {
        ++assist->speed_history_count;
    }
    if (assist->speed_history_count < ASSIST_SPEED_FILTER_SAMPLES) {
        assist->filtered_speed_raw = 0;
        return;
    }
    int16_t sorted[ASSIST_SPEED_FILTER_SAMPLES];
    for (size_t index = 0U; index < ASSIST_SPEED_FILTER_SAMPLES; ++index) {
        sorted[index] = assist->speed_history[index];
    }
    for (size_t left = 0U; left + 1U < ASSIST_SPEED_FILTER_SAMPLES; ++left) {
        for (size_t right = left + 1U; right < ASSIST_SPEED_FILTER_SAMPLES; ++right) {
            if (sorted[right] < sorted[left]) {
                const int16_t temporary = sorted[left];
                sorted[left]            = sorted[right];
                sorted[right]           = temporary;
            }
        }
    }
    assist->filtered_speed_raw = sorted[ASSIST_SPEED_FILTER_SAMPLES / 2U];
}

/* 按固定斜率推进实际助力电流，避免正负满幅直接切换。 */
static int16_t slew_assist_current(const motor_assist_t *assist, int16_t target_current_raw)
{
    const int32_t difference = (int32_t)target_current_raw - assist->current_raw;
    if (difference > ASSIST_CURRENT_SLEW_RAW) {
        return (int16_t)(assist->current_raw + ASSIST_CURRENT_SLEW_RAW);
    }
    if (difference < -ASSIST_CURRENT_SLEW_RAW) {
        return (int16_t)(assist->current_raw - ASSIST_CURRENT_SLEW_RAW);
    }
    return target_current_raw;
}

/* 用中值速度、方向和回差更新手推助力目标，换向时先保持零电流。 */
static int16_t
update_assist_control_state(motor_assist_t *assist, const drv_m0603_config_t *config, int16_t speed, uint32_t now_ms)
{
    update_assist_speed_filter(assist, speed);
    if (assist->speed_history_count < ASSIST_SPEED_FILTER_SAMPLES) {
        return 0;
    }
    const int16_t speed_raw       = assist->filtered_speed_raw;
    const int32_t speed_magnitude = assist_speed_magnitude(speed_raw);
    const int32_t max_speed_raw   = (int32_t)config->assist_max_speed_rpm * 10;
    if (max_speed_raw == 0 || speed_magnitude > max_speed_raw) {
        assist->overspeed_latched   = true;
        assist->assist_direction    = 0;
        assist->candidate_direction = 0;
        assist->reverse_pending     = false;
        assist->direction_samples   = 0U;
        assist->stop_samples        = 0U;
        assist->reverse_samples     = 0U;
        return 0;
    }
    assist->overspeed_latched      = false;
    const int8_t speed_sign        = assist_speed_sign(speed_raw);
    const bool   above_start_speed = speed_magnitude >= ASSIST_START_SPEED_RAW;

    if (assist->reverse_pending) {
        assist->reverse_zero_since_ms =
            assist->current_raw == 0 && assist->reverse_zero_since_ms == 0U ? now_ms : assist->reverse_zero_since_ms;
        const bool still_reversing = speed_sign == assist->reverse_direction && above_start_speed;
        if (!still_reversing) {
            assist->reverse_pending       = false;
            assist->reverse_direction     = 0;
            assist->reverse_samples       = 0U;
            assist->reverse_zero_since_ms = 0U;
            return 0;
        }
        if (assist->current_raw == 0 && now_ms - assist->reverse_zero_since_ms >= ASSIST_REVERSE_ZERO_MS) {
            assist->assist_direction      = assist->reverse_direction;
            assist->candidate_direction   = assist->reverse_direction;
            assist->reverse_pending       = false;
            assist->reverse_direction     = 0;
            assist->reverse_samples       = 0U;
            assist->reverse_zero_since_ms = 0U;
            assist->direction_samples     = ASSIST_DIRECTION_SAMPLES;
        } else {
            return 0;
        }
    }

    if (assist->assist_direction == 0) {
        if (!above_start_speed) {
            assist->candidate_direction = 0;
            assist->direction_samples   = 0U;
            return 0;
        }
        if (speed_sign == assist->candidate_direction) {
            if (assist->direction_samples < UINT8_MAX) {
                ++assist->direction_samples;
            }
        } else {
            assist->candidate_direction = speed_sign;
            assist->direction_samples   = 1U;
        }
        if (assist->direction_samples < ASSIST_DIRECTION_SAMPLES) {
            return 0;
        }
        assist->assist_direction = speed_sign;
        assist->stop_samples     = 0U;
    }

    if (speed_magnitude <= ASSIST_STOP_SPEED_RAW) {
        if (assist->stop_samples < UINT8_MAX) {
            ++assist->stop_samples;
        }
        if (assist->stop_samples >= ASSIST_DIRECTION_SAMPLES) {
            assist->assist_direction    = 0;
            assist->candidate_direction = 0;
            assist->direction_samples   = 0U;
            assist->stop_samples        = 0U;
        }
        return 0;
    }
    assist->stop_samples = 0U;

    if (above_start_speed && speed_sign != assist->assist_direction) {
        if (speed_sign == assist->reverse_direction) {
            if (assist->reverse_samples < UINT8_MAX) {
                ++assist->reverse_samples;
            }
        } else {
            assist->reverse_direction = speed_sign;
            assist->reverse_samples   = 1U;
        }
        if (assist->reverse_samples >= ASSIST_DIRECTION_SAMPLES) {
            assist->assist_direction      = 0;
            assist->reverse_pending       = true;
            assist->reverse_zero_since_ms = 0U;
        }
        return 0;
    }
    assist->reverse_direction = 0;
    assist->reverse_samples   = 0U;
    if (speed_sign != assist->assist_direction) {
        return 0;
    }
    const int32_t configured_limit = config->assist_current_raw < ASSIST_MAX_CURRENT_RAW
                                         ? (int32_t)config->assist_current_raw
                                         : ASSIST_MAX_CURRENT_RAW;
    const int32_t minimum_current =
        configured_limit < ASSIST_MIN_CURRENT_RAW ? configured_limit : ASSIST_MIN_CURRENT_RAW;
    const int32_t proportional_current = speed_magnitude * ASSIST_CURRENT_GAIN;
    const int32_t target_magnitude =
        proportional_current > configured_limit
            ? configured_limit
            : (proportional_current < minimum_current ? minimum_current : proportional_current);
    return (int16_t)(target_magnitude * assist->assist_direction);
}

/** @brief 根据速度方向和位置安全范围维护电流助力。 */
void m0603_assist_step(
    motor_assist_t *assist, const drv_m0603_config_t *config, drv_m0603b223_telemetry_t *telemetry, bool mode_allowed,
    bool limit_active, uint32_t now_ms, m0603_assist_output_fn output)
{
    int16_t output_current = 0;
    if (!mode_allowed) {
        m0603_assist_reset(assist, telemetry);
    } else if (limit_active) {
        /* 限位持续触发时清空助力，仅保持零输出，不主动离开限位。 */
        m0603_assist_reset(assist, telemetry);
        telemetry->assist_active      = false;
        telemetry->assist_current_raw = 0;
        APP_LOGD(TAG, "Current assist held at active limit: output=0");
        if (elapsed(now_ms, assist->last_control_ms + ASSIST_CONTROL_MS) && output(0, false)) {
            assist->last_control_ms = now_ms;
        }
        return;
    } else {
        const bool position_allowed =
            telemetry->position_um >= config->assist_min_um && telemetry->position_um <= config->assist_max_um;
        if (elapsed(now_ms, assist->last_assist_update_ms + ASSIST_CONTROL_MS)) {
            assist->last_assist_update_ms = now_ms;
            if (position_allowed) {
                output_current = slew_assist_current(
                    assist, update_assist_control_state(assist, config, telemetry->speed_raw, now_ms));
            } else {
                assist->assist_direction    = 0;
                assist->candidate_direction = 0;
                assist->reverse_pending     = false;
                assist->direction_samples   = 0U;
                assist->stop_samples        = 0U;
                assist->reverse_samples     = 0U;
                assist->speed_history_count = 0U;
                assist->filtered_speed_raw  = 0;
                output_current              = slew_assist_current(assist, 0);
            }
        } else {
            output_current = assist->current_raw;
        }
    }
    assist->active                = output_current != 0;
    assist->current_raw           = output_current;
    telemetry->assist_active      = assist->active;
    telemetry->assist_current_raw = output_current;
    if (output_current != assist->logged_current_raw) {
        assist->logged_current_raw = output_current;
        APP_LOGI(
            TAG,
            "Assist current: speed_raw=%d filtered_raw=%d direction=%d "
            "position_raw=%d position_um=%ld iq=%d",
            telemetry->speed_raw, assist->filtered_speed_raw, assist->assist_direction, telemetry->control_position_raw,
            (long)telemetry->position_um, output_current);
    }
    if (elapsed(now_ms, assist->last_control_ms + ASSIST_CONTROL_MS) && output(output_current, false)) {
        assist->last_control_ms = now_ms;
    }
}
