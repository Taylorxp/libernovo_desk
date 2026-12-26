/**
 * @file od2_observation.h
 * @brief 控制单写者发布的应用观察值；字段保留各设备的真实采样时刻。
 */
#pragma once

#include "od2_state_model.h"
#include <stddef.h>

/** 桌高变化随动的完整运行状态。 */
typedef struct od2_follow_status {
    od2_follow_state_t state;
    bool               follow_enabled;
    uint8_t            follow_safe_distance_mm;
    /* 触发随动的桌高变化阈值，单位毫米。 */
    uint16_t follow_height_delta_mm;
    /* 当前是否存在正在执行的自动内收或外伸周期。 */
    bool         cycle_active;
    bool         completion_success;
    uint32_t     completion_sequence;
    od2_status_t completion_error;
    uint32_t     completion_os_error;
} od2_follow_status_t;

/** 压力保护事务当前阶段（维护观测，非线上协议编号）。 */
typedef enum od2_pressure_phase {
    OD2_PRESSURE_PHASE_IDLE = 0,
    OD2_PRESSURE_PHASE_RETRACTING,
    OD2_PRESSURE_PHASE_STOPPING_TRAY,
    OD2_PRESSURE_PHASE_FAILED,
} od2_pressure_phase_t;

/** 事务确实进入失败态的具体分支；恢复或取消不会擦除历史原因。 */
typedef enum od2_pressure_failure {
    OD2_PRESSURE_FAILURE_NONE = 0,
    OD2_PRESSURE_FAILURE_PRESSURE_UNAVAILABLE,
    OD2_PRESSURE_FAILURE_DESK_FAULT,
    OD2_PRESSURE_FAILURE_RETRACT_TIMEOUT,
    OD2_PRESSURE_FAILURE_DESK_FEEDBACK,
    OD2_PRESSURE_FAILURE_RETRACT_INEFFECTIVE,
    OD2_PRESSURE_FAILURE_TRAY_FAULT,
    OD2_PRESSURE_FAILURE_TRAY_STOP_TIMEOUT,
} od2_pressure_failure_t;

/**
 * @brief 同一次 Control 拍结束时的压力保护证据；只供维护观测，不序列化至既有协议。
 * @note 触发、候选、校准、基准和原始采样掩码位 0=A，位 1=B；重新准入位 0=桌面，位 1=小桌板。
 *       last_failure 及对应时刻、通道保持至下次失败或组件重启；不是当前故障标志。
 */
typedef struct od2_pressure_diagnostic {
    od2_pressure_phase_t   phase;
    od2_pressure_failure_t last_failure;
    uint32_t               last_failure_ms;
    uint32_t               sample_age_ms; /**< 最近一次采样尝试的年龄，UINT32_MAX 表示未采样；与有效通道位配合判断。 */
    uint8_t                last_failure_trigger_mask;
    uint8_t                trigger_mask;
    uint8_t                rearm_mask;
    uint8_t                candidate_mask;
    uint8_t                confirm_count;
    uint8_t                calibrating_mask;    /**< 正在进行手动校准的通道。 */
    uint8_t                baseline_ready_mask; /**< 已建立空载基准的通道，手动校准期间仍可能保留旧基准。 */
    uint8_t                sample_present_mask; /**< 本次原始计数存在的通道，含饱和值。 */
    bool                   started;
    bool                   protection_enabled;
    bool                   sample_fresh; /**< 按当前触发掩码与采样时限判断，使用保护事务原有规则。 */
} od2_pressure_diagnostic_t;

/** 压力膜遥测快照：原始值、滤波值、空载基准与触发偏差，供协议任务跨任务读取。 */
typedef struct od2_pressure_guard_snapshot {
    int16_t                   raw_a;          /**< A 路原始 ADC 计数，0..4095；-1 表示尚未取得或无效。 */
    int16_t                   raw_b;          /**< B 路原始 ADC 计数，0..4095；-1 表示尚未取得或无效。 */
    int16_t                   filtered_a_raw; /**< A 路滤波值，单位 ADC 计数；-1 表示尚未取得。 */
    int16_t                   filtered_b_raw; /**< B 路滤波值，单位 ADC 计数；-1 表示尚未取得。 */
    int16_t                   baseline_a_raw; /**< A 路空载基准，单位 ADC 计数；-1 表示尚未建立。 */
    int16_t                   baseline_b_raw; /**< B 路空载基准，单位 ADC 计数；-1 表示尚未建立。 */
    uint16_t                  delta_raw;      /**< 当前触发偏差；档位由 od2_pressure_level_from_delta_raw() 反查。 */
    od2_pressure_diagnostic_t diagnostic;     /**< 拍末事务证据；此前波形字段保留原拍内取值时序。 */
} od2_pressure_guard_snapshot_t;

/** 当前实际安装的 TOF 槽位状态。 */
typedef struct od2_tof_status {
    size_t         slot_count;
    od2_tof_slot_t slots[3];
} od2_tof_status_t;

/** @brief 五项配置的内部诊断，不属于产品线上协议。 */
enum {
    OD2_SETTING_DIAG_COUNT = 5U
};

typedef struct od2_setting_diag {
    od2_command_type_t type;
    int32_t            requested;
    od2_status_t       save_error; /**< 仅 save_attempted=true 时表示最近结算的保存结果。 */
    uint16_t           applied;    /**< 领域 API 受理值，不代表机电完成。 */
    uint16_t           restart_value;
    bool               applied_known;
    bool               restart_baseline_known; /**< 本次恢复或实际保存的有效基线；默认值不证明 NVS 中有键。 */
    bool               pending;
    bool               dirty;
    bool               save_attempted;  /**< 已结算保存尝试，包括入场失败；在途另见 pending。 */
    bool               saved_this_boot; /**< restart_value 来自本次启动后成功保存。 */
} od2_setting_diag_t;

/** @brief 单次启动恢复生命周期；与用户持久化事务完全独立。 */
typedef enum od2_tray_restore_state {
    OD2_TRAY_RESTORE_IDLE,
    OD2_TRAY_RESTORE_PENDING,
    OD2_TRAY_RESTORE_APPLIED,
    OD2_TRAY_RESTORE_SUPERSEDED,
    OD2_TRAY_RESTORE_FAILED,
    OD2_TRAY_RESTORE_CANCELED,
} od2_tray_restore_state_t;

/** @brief 启动速度恢复的只读证据，不等于设备物理应用。 */
typedef struct od2_tray_restore_diag {
    od2_tray_restore_state_t state;
    od2_status_t             last_error;
    uint32_t                 started_ms;
    uint32_t                 last_attempt_ms;
    uint16_t                 value;
    uint8_t                  attempts;
} od2_tray_restore_diag_t;

/** 一次控制发布，设备样本实际时刻不等同发布时刻。 */
typedef struct od2_observation {
    od2_desk_snapshot_t           desk;
    od2_keyboard_snapshot_t       keyboard;
    od2_follow_status_t           follow;
    od2_tof_status_t              tof;
    od2_control_snapshot_t        control;
    od2_setting_diag_t            config[OD2_SETTING_DIAG_COUNT];
    od2_tray_restore_diag_t       tray_restore;
    od2_pressure_guard_snapshot_t pressure;
    uint32_t                      published_ms;
    uint32_t                      hand_save_sequence;
    float                         keyboard_max_mm;
    char                          keyboard_model[32]; /**< 设备能力标识，按值发布，不借用指针。 */
    uint8_t                       hand_saved_gear;
    bool                          desk_valid;
    bool                          keyboard_valid;
    bool                          follow_valid;
} od2_observation_t;
