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
    bool homing_failed;
    bool outer_limit_reached;
    float position_mm;
    float target_mm;
    float velocity_rpm;
    uint16_t current_ma;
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
