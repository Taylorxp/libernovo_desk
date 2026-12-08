/**
 * @file od2_m0603_config.h
 * @brief 定义 M0603 电机速度环 PID、电流助力、保护阈值和持久化接口。
 */
#ifndef OD2_M0603_CONFIG_H
#define OD2_M0603_CONFIG_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#define OD2_M0603_SPEED_PI_SEGMENTS 8U

/** 可运行时修改的电机参数标识。 */
typedef enum od2_m0603_config_param {
    OD2_M0603_PARAM_ASSIST_CURRENT = 0,
    OD2_M0603_PARAM_ASSIST_START_TICKS,
    OD2_M0603_PARAM_ASSIST_STOP_TICKS,
    OD2_M0603_PARAM_ASSIST_STOP_HOLD_MS,
    OD2_M0603_PARAM_LIMIT_RELEASE_CURRENT,
    OD2_M0603_PARAM_LIMIT_RELEASE_MAX_MS,
    OD2_M0603_PARAM_LIMIT_RELEASE_RETRY_MS,
    OD2_M0603_PARAM_LIMIT_RELEASE_ATTEMPTS,
    OD2_M0603_PARAM_ACCELERATION,
    OD2_M0603_PARAM_STALL_CLEAR_CURRENT_MA,
    OD2_M0603_PARAM_STALL_CLEAR_HOLD_MS,
    OD2_M0603_PARAM_OUTWARD_STALL_CURRENT_MA,
    OD2_M0603_PARAM_OUTWARD_STALL_CONFIRM_MS,
    OD2_M0603_PARAM_OUTWARD_STALL_POSITION_UM,
    OD2_M0603_PARAM_COUNT,
} od2_m0603_config_param_t;

/** ESP32 内部维护的完整 M0603 参数表。 */
typedef struct od2_m0603_config {
    uint16_t assist_current_raw; /**< 手推助力电流幅值，原始值。 */
    uint16_t assist_start_ticks; /**< 位置窗口启动助力阈值，单位 tick。 */
    uint16_t assist_stop_ticks; /**< 位置窗口释放助力阈值，单位 tick。 */
    uint16_t assist_stop_hold_ms; /**< 助力释放确认时间，单位 ms。 */
    int16_t  limit_release_current_raw; /**< 限位释放电流给定，原始有符号值。 */
    uint16_t limit_release_max_ms; /**< 单次限位释放最长时间，单位 ms。 */
    uint16_t limit_release_retry_ms; /**< 限位释放重试间隔，单位 ms。 */
    uint16_t stall_clear_current_ma; /**< 堵转软件锁存清除电流，单位 mA。 */
    uint16_t stall_clear_hold_ms; /**< 堵转锁存清除确认时间，单位 ms。 */
    uint16_t outward_stall_current_ma; /**< 外伸结构堵转电流阈值，单位 mA。 */
    uint16_t outward_stall_confirm_ms; /**< 外伸结构堵转确认时间，单位 ms。 */
    uint16_t outward_stall_position_um; /**< 外伸堵转位置稳定容差，单位 um。 */
    uint8_t  limit_release_max_attempts; /**< 单次回零后的最大释放次数。 */
    uint8_t  acceleration_ms_per_rpm; /**< 速度环每 rpm 加速时间，单位 ms。 */
    uint32_t speed_p_num[OD2_M0603_SPEED_PI_SEGMENTS]; /**< 八段速度环 P 被除数。 */
    uint16_t speed_i_num[OD2_M0603_SPEED_PI_SEGMENTS]; /**< 八段速度环 I 被除数。 */
} od2_m0603_config_t;

/** @brief 把参数表恢复为代码默认值。 */
void od2_m0603_config_set_defaults(od2_m0603_config_t *config);

/** @brief 检查参数表的取值范围和关联约束。 */
bool od2_m0603_config_validate(const od2_m0603_config_t *config);

/** @brief 从 ESP32 NVS 加载参数表，失败时保留默认值。 */
esp_err_t od2_m0603_config_load(od2_m0603_config_t *config);

/** @brief 将完整参数表保存到 ESP32 NVS。 */
esp_err_t od2_m0603_config_save(const od2_m0603_config_t *config);

/** @brief 修改单个参数并检查结果是否合法。 */
bool od2_m0603_config_set_param(od2_m0603_config_t *config, od2_m0603_config_param_t param, int32_t value);

#endif /* OD2_M0603_CONFIG_H */
