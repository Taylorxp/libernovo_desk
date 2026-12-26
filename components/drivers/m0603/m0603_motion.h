/** @file m0603_motion.h @brief 小桌板目标曲线状态及位置停止确认。 */
#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef struct motor_motion {
    bool     moving;
    bool     settling; /**< 已进入目标容差并等待零速指令后的停车确认。 */
    bool     fault_latched;
    bool     zero_sent;
    int32_t  target_um;
    int16_t  max_speed_raw;
    uint32_t settle_since_ms;            /**< 连续处于目标容差内的起始时刻。 */
    bool     stall_low_current_timing;   /**< 是否正在累计低电流持续时间。 */
    bool     stall_clear_armed;          /**< 是否暂时忽略低电流下的旧堵转状态。 */
    uint32_t stall_low_current_since_ms; /**< 低电流计时起点，单位 ms。 */
    uint32_t deceleration_um;            /**< 本次运动减速窗口，单位 um；0 为普通定位。 */
    uint16_t settle_ms;                  /**< 本次运动零速到位确认时间，单位 ms。 */
    bool     seek_retract_limit;         /**< 0 mm 是否必须触发 GPIO41。 */
    bool     creep_active;               /**< 普通定位是否正在以最低爬行速度逼近目标。 */
} motor_motion_t;
typedef struct m0603_motion_input {
    int32_t position_um;
    bool    limit_active;
    bool    limit_confirmed;
    void (*begin_limit_settle)(uint32_t now_ms);
} m0603_motion_input_t;

/** @brief 原目标曲线、比例减速与爬行限幅；只写本次运动上下文。 */
int16_t m0603_motion_desired_speed(motor_motion_t *motion, const m0603_motion_input_t *input, uint32_t now_ms);
