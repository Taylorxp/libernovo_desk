/** @file m0603_feedback.h @brief 原始编码器位置解卷、反馈新鲜度与 discontinuity 判断。 */
#pragma once
#include "m0603b223_proto.h"

typedef struct motor_position {
    int64_t  raw_ticks;          /**< 电机原始累计位置计数。 */
    int64_t  origin_ticks;       /**< 限位确认时的原始累计位置计数。 */
    uint16_t last_position_raw;  /**< 上一帧单圈原始位置。 */
    bool     has_last_position;  /**< 是否存在可连续解卷的上一帧位置。 */
    bool     raw_valid;          /**< 是否已取得原始位置反馈。 */
    bool     origin_valid;       /**< 是否已由机械限位建立逻辑零点。 */
    bool     limit_zero_latched; /**< 本次限位触发是否已完成立即清零，释放后重新武装。 */
} motor_position_t;
typedef struct m0603_position_input {
    const m0603b223_proto_telemetry_t *feedback;
    uint32_t                           now_ms;
    uint8_t                            mode;
    int16_t                            max_speed_raw;
} m0603_position_input_t;
/** @brief 只更新位置上下文和实际采样时刻；true 表示需由上层重新建立机械原点。 */
bool m0603_feedback_position_update(
    motor_position_t *position, uint32_t *sampled_ms, const m0603_position_input_t *input);
