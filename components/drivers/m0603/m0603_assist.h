/** @file m0603_assist.h @brief M0603 电流助力专有状态与控制契约。 */
#pragma once

#include "drv_m0603_config.h"
#include "drv_m0603b223_motor.h"

#define ASSIST_SPEED_FILTER_SAMPLES 3U

typedef struct motor_assist {
    bool     active;
    int16_t  current_raw;
    uint32_t last_assist_update_ms;
    uint32_t last_control_ms;
    int16_t  logged_current_raw;
    bool     overspeed_latched;
    int16_t  filtered_speed_raw;
    int16_t  speed_history[ASSIST_SPEED_FILTER_SAMPLES];
    int8_t   assist_direction;
    int8_t   candidate_direction;
    int8_t   reverse_direction;
    bool     reverse_pending;
    uint8_t  speed_history_index;
    uint8_t  speed_history_count;
    uint8_t  direction_samples;
    uint8_t  stop_samples;
    uint8_t  reverse_samples;
    uint32_t reverse_zero_since_ms;
} motor_assist_t;

typedef bool (*m0603_assist_output_fn)(int16_t current_raw, bool brake);

/** @brief 保留输出给定的上次发送时刻；清除手推判定和助力遥测。 */
void m0603_assist_reset(motor_assist_t *assist, drv_m0603b223_telemetry_t *telemetry);
/** @brief 推进一步手推助力；仅修改助力上下文和助力遥测，输出通过注入函数提交。 */
void m0603_assist_step(
    motor_assist_t *assist, const drv_m0603_config_t *config, drv_m0603b223_telemetry_t *telemetry, bool mode_allowed,
    bool limit_active, uint32_t now_ms, m0603_assist_output_fn output);
