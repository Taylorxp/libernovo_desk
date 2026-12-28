/** @file drv_m0603b223_motor.h @brief 新电机串口驱动接口。 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "drv_m0603_config.h"

/** 一次定位使用的距离减速参数，由通信任务复制。 */
typedef struct drv_m0603b223_motion_request {
    int32_t  target_um;          /**< 机械原点坐标中的绝对目标，单位 um。 */
    uint32_t deceleration_um;    /**< 减速窗口，单位 um；0 保留普通定位曲线。 */
    uint16_t settle_ms;          /**< 到位连续确认时间，单位 ms，必须非零。 */
    bool     seek_retract_limit; /**< 0 mm 目标是否必须触发 GPIO41。 */
} drv_m0603b223_motion_request_t;

typedef struct drv_m0603b223_telemetry {
    bool        online;
    bool        origin_valid;  /**< 机械限位确认后的逻辑位置是否已建立。 */
    bool        limit_active;  /**< 收回方向机械限位是否已触发或读取失败。 */
    bool        homing_failed; /**< 回零失败后失能等待限位恢复；重新初始化并确认原点后清除。 */
    bool        mode_ready;    /**< 当前请求模式已确认且电机已使能。 */
    bool        motor_enabled; /**< 电机反馈 DATA[3] 表示已使能。 */
    bool        assist_active; /**< 双向手推电流助力是否正在输出。 */
    bool        moving;
    bool        control_valid;
    bool        fault_latched;
    bool        mode_failed;         /**< 本次目标模式握手失败，可由新的控制请求重新恢复。 */
    bool        iq_current_valid;    /**< Iq 反馈是否仍在有效期内。 */
    bool        speed_loop_active;   /**< 当前是否已确认处于速度环模式。 */
    bool        current_loop_active; /**< 是否已稳定处于电流环。 */
    bool        homing_active;       /**< 是否处于回零流程。 */
    int32_t     position_um;
    int64_t     raw_position_ticks; /**< 未建立原点时仍可使用的连续编码器位置。 */
    bool        raw_position_valid; /**< raw_position_ticks 是否有效。 */
    int16_t     speed_raw;
    int16_t     iq_current_raw; /**< 电机反馈 Iq 电流原始值，不转换为 mA。 */
    int16_t     bus_current_raw;
    int16_t     control_position_raw; /**< 0x64 控制帧返回的位置反馈原始值。 */
    uint16_t    bus_current_ma;       /**< 串口反馈母线总电流绝对值换算结果，单位 mA。 */
    uint16_t    target_speed_rpm;
    int8_t      temperature_c;
    uint8_t     fault_code;
    uint8_t     mode;
    int16_t     assist_current_raw;
    bool        bus_current_valid;     /**< 串口母线电流反馈是否新鲜有效。 */
    uint32_t    iq_current_sampled_ms; /**< 最近一次 Iq 反馈采样时刻，单位 ms。 */
    uint32_t    iq_current_sequence;   /**< Iq 采样序号，用于识别新的反馈帧。 */
    uint32_t    bus_current_sequence;  /**< 母线电流采样序号，用于识别新的母线反馈帧。 */
    uint32_t    velocity_sampled_ms;   /**< 最近一次实际速度反馈的时刻，单位 ms。 */
    uint32_t    position_sampled_ms;   /**< 最近一次实际位置反馈的时刻，单位 ms。 */
    uint8_t     homing_stage;          /**< 私有回零状态机实际阶段，不是协议投影。 */
    const char *homing_reason;         /**< 最近阶段变化原因；仅指向不可变静态字符串。 */
} drv_m0603b223_telemetry_t;

/** 速度环安全停车原因。 */
typedef enum drv_m0603b223_speed_loop_stop_reason {
    DRV_M0603B223_SPEED_LOOP_STOP_IQ_CURRENT = 0,
    DRV_M0603B223_SPEED_LOOP_STOP_BUS_CURRENT,
    DRV_M0603B223_SPEED_LOOP_STOP_PROGRESS,
    DRV_M0603B223_SPEED_LOOP_STOP_OUTWARD_LIMIT,
} drv_m0603b223_speed_loop_stop_reason_t;

/** @brief 初始化串口并启动一次上电 ID、模式与控制握手流程。 */
bool drv_m0603b223_motor_init(void);
/** @brief 停止发送并释放串口。 */
void drv_m0603b223_motor_deinit(void);
/** @brief 在控制任务中周期调用。 */
void drv_m0603b223_motor_poll(void);
/** @brief 设置普通行程目标位置，单位微米；0 mm 按位置容差完成，不进入回零校准。 */
bool drv_m0603b223_motor_set_target(int32_t target_um);
/**
 * @brief 整体受理目标和减速参数，原点与位置反馈必须有效。
 * @param[in] request 非空请求，目标与减速窗口单位 um，确认时间单位 ms。
 * @return true 已受理；false 参数、反馈或驱动状态不允许运动。
 */
bool drv_m0603b223_motor_set_motion(const drv_m0603b223_motion_request_t *request);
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
/** @brief 速度环异常后停车；回零遇阻失能等待限位，普通定位遇阻切回电流环。 */
bool drv_m0603b223_motor_speed_loop_stall_stop(drv_m0603b223_speed_loop_stop_reason_t reason);
/** @brief 清除反馈安全时仍由软件锁存的可恢复故障。 */
bool drv_m0603b223_motor_clear_fault(void);
/** @brief 获取最新的电机状态。 */
bool drv_m0603b223_motor_get_telemetry(drv_m0603b223_telemetry_t *telemetry);
/**
 * @brief 将一次模式状态查询加入现有发送队列，重复待发查询合并。
 * @return 已入队或已有同类待发帧返回 true；未初始化、ID 设置未完成或队列满返回 false。
 * @note 仅由 M0603 通信任务调用，不等待电机回帧。
 */
bool drv_m0603b223_motor_query_status(void);
/** @brief 设置电机串口原始帧日志是否启用。 */
bool drv_m0603b223_motor_set_uart_log_enabled(bool enabled);
/** @brief 获取电机串口原始帧日志开关。 */
bool drv_m0603b223_motor_get_uart_log_enabled(void);
/** @brief 写入指定速度段的 P 或 I 被除数。 */
bool drv_m0603b223_motor_set_speed_pi(uint8_t segment, bool integral, uint32_t value);
/** @brief 恢复速度环 PI 默认值并立即重新下发。 */
bool drv_m0603b223_motor_reset_speed_pi(void);
/** @brief 获取 ESP32 当前电机参数表。 */
bool drv_m0603b223_motor_get_config(drv_m0603_config_t *config);
/** @brief 修改单个电流或运动参数并立即生效。 */
bool drv_m0603b223_motor_set_config_param(drv_m0603_config_param_t param, int32_t value);
/** @brief 恢复整张参数表默认值并重新下发速度环 PI。 */
bool drv_m0603b223_motor_reset_config(void);
/** @brief 仅 P7 在原静止/同步门禁满足时复制参数，不执行 NVS。 */
bool drv_m0603b223_motor_save_snapshot(drv_m0603_config_t *snapshot);
