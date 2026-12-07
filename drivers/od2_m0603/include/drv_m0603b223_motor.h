/** @file drv_m0603b223_motor.h @brief 新电机串口驱动接口。 */
#ifndef OD2_M0603B223_MOTOR_H
#define OD2_M0603B223_MOTOR_H

#include <stdbool.h>
#include <stdint.h>

typedef struct drv_m0603b223_telemetry {
    bool     online;
    bool     origin_valid;  /**< 机械限位确认后的逻辑位置是否已建立。 */
    bool     limit_active;  /**< 收回方向机械限位是否已触发或读取失败。 */
    bool     homing_failed; /**< 本次上电机械回零是否失败并锁存。 */
    bool     mode_ready;
    bool     moving;
    bool     control_valid;
    int32_t  position_um;
    int16_t  speed_raw;
    uint16_t current_raw;
    uint16_t bus_current_ma; /**< SA8558A 供电桥输入电流，单位 mA。 */
    uint16_t target_speed_rpm;
    int8_t   temperature_c;
    uint8_t  fault_code;
    uint8_t  mode;
    bool     bus_current_valid; /**< 本轮供电电流采样是否有效。 */
} drv_m0603b223_telemetry_t;

/** @brief 初始化串口并启动一次上电 ID、模式与控制握手流程。 */
bool drv_m0603b223_motor_init(void);
/** @brief 停止发送并释放串口。 */
void drv_m0603b223_motor_deinit(void);
/** @brief 在控制任务中周期调用。 */
void drv_m0603b223_motor_poll(void);
/** @brief 设置以机械限位为零点的伸出目标位置，单位微米。 */
bool drv_m0603b223_motor_set_target(int32_t target_um);
/**
 * @brief 请求启动机械限位回零。
 *
 * @retval true 回零已启动、正在进行或本次上电已完成。
 * @retval false 驱动未初始化、故障已锁存、上电 ID 设置失败或本次回零已失败。
 * @note 仅由控制任务调用；普通位置控制需等待回零完成。
 */
bool drv_m0603b223_motor_start_homing(void);
/** @brief 设置位置移动最高速度，单位 RPM。 */
bool drv_m0603b223_motor_set_speed_limit_rpm(uint16_t speed_rpm);
/** @brief 请求停止运动。 */
bool drv_m0603b223_motor_stop(void);
/** @brief 获取最新的电机状态。 */
bool drv_m0603b223_motor_get_telemetry(drv_m0603b223_telemetry_t *telemetry);

#endif /* OD2_M0603B223_MOTOR_H */
