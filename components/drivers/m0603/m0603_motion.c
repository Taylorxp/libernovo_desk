/** @file m0603_motion.c @brief 目标速度曲线和停稳状态推进，不访问 UART/GPIO。 */
#include "m0603_motion.h"
#include "app_log.h"
#include "m0603_calibration.h"

#define TARGET_TOLERANCE_UM          1000
#define POSITION_CREEP_MIN_SPEED_RAW 60
#define TRAVEL_UM                    APP_TRAY_M0603B223_STROKE_UM
static const char *const TAG = "m0603b223";

int16_t m0603_motion_desired_speed(motor_motion_t *motion, const m0603_motion_input_t *input, uint32_t now_ms)
{
    const bool    limit_active = input->limit_active;
    const int64_t error        = (int64_t)motion->target_um - input->position_um;
    /* 仅显式寻找原点的零目标须触发限位；普通位置目标按容差完成。 */
    if (motion->seek_retract_limit && motion->target_um == 0 && input->limit_confirmed) {
        input->begin_limit_settle(now_ms);
        return 0;
    }
    const bool seek_retract_limit = motion->seek_retract_limit && motion->target_um == 0 && !limit_active;
    const bool within_tolerance = !seek_retract_limit && error >= -TARGET_TOLERANCE_UM && error <= TARGET_TOLERANCE_UM;
    const bool beyond_min       = !seek_retract_limit && input->position_um <= 0 && error < 0;
    const bool beyond_max       = input->position_um >= TRAVEL_UM && error > 0;
    if (within_tolerance || beyond_min || beyond_max) {
        motion->moving          = false;
        motion->settling        = true;
        motion->settle_since_ms = now_ms;
        motion->zero_sent       = false;
        motion->creep_active    = false;
        return 0;
    }
    /* 随动按距离比例减速；普通定位近目标保留最低爬行速度避免静摩擦卡死。 */
    int64_t speed = -(error / 50);
    if (motion->deceleration_um > 0U) {
        const int64_t magnitude       = error < 0 ? -error : error;
        const int64_t limited         = magnitude < motion->deceleration_um ? magnitude : motion->deceleration_um;
        int64_t       speed_magnitude = (int64_t)motion->max_speed_raw * limited / motion->deceleration_um;
        if (speed_magnitude == 0 && !within_tolerance) {
            speed_magnitude = 1;
        }
        speed = error < 0 ? speed_magnitude : -speed_magnitude;
    }
    /* 寻找真实内限位时保持至少 1 rpm，避免坐标先归零导致整数截断停车。 */
    if (seek_retract_limit && speed < 10) {
        speed = 10;
    }
    /* 普通定位近目标比例给定过低时保持最低爬行速度，避免静摩擦停在到位容差外。 */
    if (motion->deceleration_um == 0U && !seek_retract_limit && speed > -(int64_t)POSITION_CREEP_MIN_SPEED_RAW &&
        speed < (int64_t)POSITION_CREEP_MIN_SPEED_RAW) {
        speed = error < 0 ? (int64_t)POSITION_CREEP_MIN_SPEED_RAW : -(int64_t)POSITION_CREEP_MIN_SPEED_RAW;
    }
    if (speed > motion->max_speed_raw) {
        speed = motion->max_speed_raw;
    }
    if (speed < -motion->max_speed_raw) {
        speed = -motion->max_speed_raw;
    }
    const int64_t creep_magnitude = speed < 0 ? -speed : speed;
    const bool    creep_active    = motion->deceleration_um == 0U && !seek_retract_limit &&
                              creep_magnitude <= (int64_t)POSITION_CREEP_MIN_SPEED_RAW;
    if (creep_active != motion->creep_active) {
        motion->creep_active = creep_active;
        APP_LOGI(
            TAG, "Position creep state changed: active=%u speed_raw=%d position_um=%ld target_um=%ld",
            (unsigned int)creep_active, (int)speed, (long)input->position_um, (long)motion->target_um);
    }
    if (speed == 0) {
        motion->moving          = false;
        motion->settling        = true;
        motion->settle_since_ms = now_ms;
        motion->zero_sent       = false;
        motion->creep_active    = false;
        return 0;
    }
    if (speed > 0 && limit_active) {
        input->begin_limit_settle(now_ms);
        return 0;
    }
    return (int16_t)speed;
}
