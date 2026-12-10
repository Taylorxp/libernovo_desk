/**
 * @file od2_m0603_link.h
 * @brief M0603B223 高频通信任务、最新值邮箱和遥测快照接口。
 */
#ifndef OD2_M0603_LINK_H
#define OD2_M0603_LINK_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "od2_m0603_config.h"

/** M0603B223 驱动层遥测，不包含任何产品状态枚举。 */
typedef struct od2_m0603_snapshot {
    bool online;
    bool origin_valid;
    bool limit_active;
    bool moving;
    bool fault;
    bool fault_latched;
    bool mode_failed; /**< 目标模式握手是否失败并等待周期重试或新请求恢复。 */
    bool homing_failed;
    bool outer_limit_reached;
    bool iq_current_valid; /**< Iq 反馈是否新鲜有效。 */
    bool speed_loop_active; /**< 当前是否已确认处于速度环模式。 */
    bool current_loop_active; /**< 是否已稳定处于电流环。 */
    bool homing_active; /**< 是否处于回零流程。 */
    float position_mm;
    int64_t raw_position_ticks; /**< 未建立原点时仍可使用的连续编码器位置。 */
    bool raw_position_valid; /**< raw_position_ticks 是否有效。 */
    float target_mm;
    float velocity_rpm;
    uint16_t current_ma;
    int16_t iq_current_raw; /**< 电机反馈 Iq 电流原始值。 */
    int16_t bus_current_raw; /**< 电机反馈母线总电流原始值。 */
    uint16_t speed_loop_stall_current_raw; /**< 当前速度环 Iq 遇阻阈值。 */
    uint32_t iq_current_sampled_ms; /**< Iq 反馈采样时刻，单位 ms。 */
    uint32_t iq_current_sequence; /**< Iq 反馈序号，用于识别新样本。 */
    uint8_t acceleration_ms_per_rpm;
    uint8_t fault_code;
    uint8_t homing_phase;
    uint32_t sampled_ms;
} od2_m0603_snapshot_t;

esp_err_t od2_m0603_link_start(void);
void od2_m0603_link_stop(void);
esp_err_t od2_m0603_link_set_target_mm(float target_mm);
esp_err_t od2_m0603_link_set_speed_rpm(uint16_t speed_rpm);
esp_err_t od2_m0603_link_set_acceleration_ms_per_rpm(uint8_t acceleration_ms_per_rpm);
esp_err_t od2_m0603_link_set_speed_loop_stall_current_raw(uint16_t current_raw);
esp_err_t od2_m0603_link_home(void);
esp_err_t od2_m0603_link_stop_motion(void);
esp_err_t od2_m0603_link_emergency_stop(void);
esp_err_t od2_m0603_link_clear_fault(void);
bool od2_m0603_link_get_snapshot(od2_m0603_snapshot_t *snapshot);
bool od2_m0603_link_set_uart_log_enabled(bool enabled);
bool od2_m0603_link_get_uart_log_enabled(void);
esp_err_t od2_m0603_link_set_speed_pi(uint8_t segment, bool integral, uint32_t value);
esp_err_t od2_m0603_link_reset_speed_pi(void);
esp_err_t od2_m0603_link_set_config_param(od2_m0603_config_param_t param, int32_t value);
esp_err_t od2_m0603_link_reset_config(void);
esp_err_t od2_m0603_link_save_config(void);
bool od2_m0603_link_get_config(od2_m0603_config_t *config);

#endif /* OD2_M0603_LINK_H */
