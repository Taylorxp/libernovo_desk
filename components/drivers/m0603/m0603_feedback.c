/** @file m0603_feedback.c @brief 位置多圈解卷只拥有原始坐标，不直接重启或下发运动。 */
#include "m0603_feedback.h"
#include "app_log.h"
#include "m0603_calibration.h"

#define POSITION_TOLERANCE_UM        800
#define POSITION_FEEDBACK_MAX_GAP_MS 120U
#define MOTOR_SPEED_RAW_PER_MINUTE   600LL
#define MICROMETERS_PER_REVOLUTION   APP_TRAY_M0603B223_UM_PER_REV
#define POSITION_SCALE               APP_TRAY_M0603B223_POSITION_TICKS_PER_REV
#define DEFAULT_MAX_SPEED_RAW        400
#define HARD_MAX_SPEED_RAW           2100
static const char *const TAG = "m0603b223";

static int32_t position_sample_delta(uint16_t previous_raw, uint16_t current_raw)
{
    const int32_t scale = (int32_t)POSITION_SCALE;
    const int32_t half  = scale / 2;
    int32_t       delta = (int32_t)current_raw - (int32_t)previous_raw;
    if (delta > half) {
        delta -= scale;
    } else if (delta < -half) {
        delta += scale;
    }
    return delta;
}

static bool position_delta_is_plausible(int32_t delta, uint32_t elapsed_ms, int16_t max_speed_raw)
{
    if (elapsed_ms > POSITION_FEEDBACK_MAX_GAP_MS) {
        return false;
    }
    const int64_t absolute_delta   = delta < 0 ? -(int64_t)delta : (int64_t)delta;
    const int64_t speed_raw        = max_speed_raw > 0 ? (int64_t)max_speed_raw : (int64_t)DEFAULT_MAX_SPEED_RAW;
    const int64_t ticks_per_second = speed_raw * POSITION_SCALE / MOTOR_SPEED_RAW_PER_MINUTE;
    const int64_t expected_ticks   = ticks_per_second * elapsed_ms / 1000LL;
    const int64_t tolerance_ticks  = POSITION_TOLERANCE_UM * POSITION_SCALE / MICROMETERS_PER_REVOLUTION;
    const int64_t allowed_ticks    = expected_ticks + expected_ticks / 2LL + tolerance_ticks;
    return absolute_delta <= allowed_ticks && absolute_delta < POSITION_SCALE / 2LL;
}

bool m0603_feedback_position_update(
    motor_position_t *position, uint32_t *sampled_ms, const m0603_position_input_t *input)
{
    const m0603b223_proto_telemetry_t *feedback = input->feedback;
    const uint32_t                     now_ms   = input->now_ms;
    const int64_t protocol_raw_ticks = (int64_t)feedback->revolutions * POSITION_SCALE + feedback->position_raw;
    int64_t       next_raw_ticks     = protocol_raw_ticks;
    bool          restart_homing     = false;
    if (position->has_last_position) {
        const int32_t  delta      = position_sample_delta(position->last_position_raw, feedback->position_raw);
        const uint32_t elapsed_ms = now_ms - (*sampled_ms);
        const int16_t  speed_limit_raw =
            input->mode == (uint8_t)M0603B223_PROTO_MODE_CURRENT ? HARD_MAX_SPEED_RAW : input->max_speed_raw;
        if (elapsed_ms > POSITION_FEEDBACK_MAX_GAP_MS) {
            APP_LOGW(TAG, "Position feedback gap=%lums; resynchronizing", (unsigned long)elapsed_ms);
        } else if (!position_delta_is_plausible(delta, elapsed_ms, speed_limit_raw)) {
            restart_homing = true;
        } else {
            next_raw_ticks = position->raw_ticks + delta;
        }
    }
    position->raw_ticks         = next_raw_ticks;
    position->last_position_raw = feedback->position_raw;
    position->has_last_position = true;
    position->raw_valid         = true;
    (*sampled_ms)               = now_ms;
    if (restart_homing)
        position->origin_valid = false;
    return restart_homing;
}
