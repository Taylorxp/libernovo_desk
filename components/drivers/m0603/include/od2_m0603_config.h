/**
 * @file od2_m0603_config.h
 * @brief 定义 M0603 电机速度环 PID、电流助力、保护阈值和持久化接口。
 */
#ifndef OD2_M0603_CONFIG_H
#define OD2_M0603_CONFIG_H

#include <stdbool.h>
#include <stdint.h>

#include "od2_status.h"

#define OD2_M0603_SPEED_PI_SEGMENTS          8U
#define OD2_M0603_USER_MODIFIED_SPEED_P_BASE 16U
#define OD2_M0603_USER_MODIFIED_SPEED_I_BASE 24U
#define OD2_M0603_USER_MODIFIED_PARAM_MASK   ((UINT32_C(1) << OD2_M0603_PARAM_COUNT) - 1U)

/** 可运行时修改的电机参数标识。 */
typedef enum od2_m0603_config_param {
    OD2_M0603_PARAM_ASSIST_CURRENT = 0,
    OD2_M0603_PARAM_ASSIST_MIN_UM,
    OD2_M0603_PARAM_ASSIST_MAX_UM,
    OD2_M0603_PARAM_ASSIST_MAX_SPEED_RPM,
    OD2_M0603_PARAM_LIMIT_RELEASE_CURRENT,
    OD2_M0603_PARAM_LIMIT_RELEASE_MAX_MS,
    OD2_M0603_PARAM_LIMIT_RELEASE_RETRY_MS,
    OD2_M0603_PARAM_LIMIT_RELEASE_ATTEMPTS,
    OD2_M0603_PARAM_ACCELERATION,
    OD2_M0603_PARAM_STALL_CLEAR_CURRENT_MA,
    OD2_M0603_PARAM_STALL_CLEAR_HOLD_MS,
    OD2_M0603_PARAM_SPEED_LOOP_STALL_CURRENT_RAW,
    OD2_M0603_PARAM_SPEED_LOOP_STALL_BUS_CURRENT_RAW,
    OD2_M0603_PARAM_OUTWARD_STALL_CONFIRM_MS,
    OD2_M0603_PARAM_OUTWARD_STALL_POSITION_UM,
    OD2_M0603_PARAM_COUNT,
} od2_m0603_config_param_t;

_Static_assert(
    OD2_M0603_PARAM_COUNT <= OD2_M0603_USER_MODIFIED_SPEED_P_BASE, "config modified bits overlap speed P bits");
_Static_assert(
    OD2_M0603_USER_MODIFIED_SPEED_I_BASE + OD2_M0603_SPEED_PI_SEGMENTS <= 32U,
    "config modified bits exceed mask width");

/** ESP32 内部维护的完整 M0603 参数表。 */
typedef struct od2_m0603_config {
    uint16_t assist_current_raw;        /**< 手推助力配置幅值，实际输出硬上限为 1500 raw。 */
    int32_t  assist_min_um;             /**< 允许手推助力的最小逻辑位置，单位 um。 */
    int32_t  assist_max_um;             /**< 允许手推助力的最大逻辑位置，单位 um。 */
    uint16_t assist_max_speed_rpm;      /**< 手推助力最大速度，单位 rpm。 */
    int16_t  limit_release_current_raw; /**< 单次限位释放最终负向电流，范围 -2000～-1 raw。 */
    uint16_t limit_release_max_ms;      /**< 单次限位释放斜坡最长时间，单位 ms。 */
    uint16_t limit_release_retry_ms;    /**< 旧版兼容字段，当前释放流程不再周期重试。 */
    uint16_t stall_clear_current_ma;    /**< 堵转软件锁存清除电流，单位 mA。 */
    uint16_t stall_clear_hold_ms;       /**< 堵转锁存清除确认时间，单位 ms。 */
    /** 速度环 Iq 遇阻阈值，协议原始值；绝对幅值和相邻窗口突变量共用。 */
    uint16_t speed_loop_stall_current_raw;
    /** 速度环母线电流遇阻阈值，协议原始值，外伸和收回方向共用。 */
    uint16_t speed_loop_stall_bus_current_raw;
    uint16_t outward_stall_confirm_ms;                 /**< 外伸结构堵转确认时间，单位 ms。 */
    uint16_t outward_stall_position_um;                /**< 外伸堵转位置稳定容差，单位 um。 */
    uint8_t  limit_release_max_attempts;               /**< 旧版兼容字段，当前每次触发只释放一次。 */
    uint8_t  acceleration_ms_per_rpm;                  /**< 速度环每 rpm 加速时间，单位 ms。 */
    uint32_t speed_p_num[OD2_M0603_SPEED_PI_SEGMENTS]; /**< 八段速度环 P 被除数。 */
    uint16_t speed_i_num[OD2_M0603_SPEED_PI_SEGMENTS]; /**< 八段速度环 I 被除数。 */
    uint32_t user_modified_mask;                       /**< 用户显式修改过的参数位，全 0 表示均可应用新默认值。 */
} od2_m0603_config_t;

/** @brief 把参数表恢复为代码默认值。 */
void od2_m0603_config_set_defaults(od2_m0603_config_t *config);

/** @brief 检查参数表的取值范围和关联约束。 */
bool od2_m0603_config_validate(const od2_m0603_config_t *config);

/** @brief 从 ESP32 NVS 加载参数表，失败时保留默认值。 */
od2_status_t od2_m0603_config_load(od2_m0603_config_t *config);

/** @brief 将完整参数表保存到 ESP32 NVS。 */
od2_status_t od2_m0603_config_save(const od2_m0603_config_t *config);

/** @brief 修改单个参数并检查结果是否合法。 */
bool od2_m0603_config_set_param(od2_m0603_config_t *config, od2_m0603_config_param_t param, int32_t value);

#endif /* !OD2_M0603_CONFIG_H */
