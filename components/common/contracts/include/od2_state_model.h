/**
 * @file od2_state_model.h
 * @brief 只读业务与设备观察模型、监督组件状态。
 */
#pragma once

#include "od2_command_contract.h"
#include "od2_product_limits.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** 事件归属组件。 */
typedef enum od2_component {
    OD2_COMPONENT_SYSTEM = 0,
    OD2_COMPONENT_PLATFORM,
    OD2_COMPONENT_DESK,
    OD2_COMPONENT_KEYBOARD,
    OD2_COMPONENT_KEYBOARD_DRIVER,
    OD2_COMPONENT_TOF,
    OD2_COMPONENT_FOLLOW,
    OD2_COMPONENT_HAND_CONTROLLER,
    OD2_COMPONENT_BLE,
    OD2_COMPONENT_MESH,
    OD2_COMPONENT_STORAGE,
    OD2_COMPONENT_COUNT,
} od2_component_t;

/** 组件初始化或运行状态。 */
typedef enum od2_component_state {
    OD2_COMPONENT_PENDING = 0,
    OD2_COMPONENT_READY,
    OD2_COMPONENT_DEGRADED,
    OD2_COMPONENT_FAILED,
    OD2_COMPONENT_STOPPED,
} od2_component_state_t;
/** 桌面状态。 */
typedef struct od2_desk_snapshot {
    bool     online;
    bool     moving;
    bool     moving_down; /**< 最近受理的桌面运动方向为下降；用于压力膜防撞判定。 */
    bool     moving_up;   /**< 最近受理的桌面运动方向为上升；用于压力膜上顶防撞判定。 */
    bool     height_valid;
    bool     target_valid; /**< target_mm 是否已由显式定高命令建立。 */
    bool     error_valid;
    int32_t  height_mm;
    int32_t  target_mm;        /**< 最近一次显式定高目标，仅 target_valid 为真时有效。 */
    char     display_fault[4]; /**< 设备翻译后的短故障字形，不含特定器件编码规则。 */
    uint8_t  error_code;       /**< 当前锁存的桌面错误码，0 表示无故障。 */
    uint32_t sampled_ms;       /**< 最近一次高度帧采集时刻，单位 ms。 */
    uint32_t error_sampled_ms; /**< 最近一次错误帧采集时刻，单位 ms，仅供数码管短提示使用。 */
} od2_desk_snapshot_t;
/** 档位动作执行状态。 */
typedef enum od2_gear_action_status {
    OD2_GEAR_ACTION_IDLE = 0,
    OD2_GEAR_ACTION_RUNNING,
    OD2_GEAR_ACTION_SUCCEEDED,
    OD2_GEAR_ACTION_FAILED,
    OD2_GEAR_ACTION_CANCELED,
} od2_gear_action_status_t;
/** BLE 可读取的档位动作状态。 */
typedef struct od2_gear_action_snapshot {
    od2_gear_action_status_t status;
    uint8_t                  gear;
    uint32_t                 os_error;
    int32_t                  target_height_mm;
    float                    target_keyboard_mm;
    char                     request_id[OD2_REQUEST_ID_BYTES];
} od2_gear_action_snapshot_t;

/** 统一控制服务对外发布的档位状态。 */
typedef struct od2_control_snapshot {
    bool                       gear_sequence_active;
    uint8_t                    gear_phase;
    uint16_t                   keyboard_speed_rpm;     /**< 当前小桌板跟随、行程和回零共用速度，单位 rpm。 */
    uint8_t                    desk_speed_limit;       /**< 当前桌面速度上限协议值。 */
    uint8_t                    desk_run_speed;         /**< 当前桌面运行速度协议值。 */
    bool                       desk_speed_limit_valid; /**< 是否存在可上报的桌面速度上限。 */
    bool                       desk_run_speed_valid;   /**< 是否存在可上报的桌面运行速度。 */
    bool                       hand_child_lock;        /**< 手控器本地童锁已启用；只屏蔽本地按键，不影响远程命令。 */
    od2_gear_action_snapshot_t gear_action;
    uint16_t                   gear_heights_mm[OD2_GEAR_COUNT];
    float                      gear_keyboard_mm[OD2_GEAR_COUNT];
    bool                       command_active;
    od2_command_type_t         active_command_type;
    char                       active_command_id[OD2_REQUEST_ID_BYTES];
    od2_command_outcome_t      last_command_outcome;
    uint32_t                   last_command_os_error;
} od2_control_snapshot_t;
/** 小桌板驱动状态分类。 */
typedef enum od2_keyboard_state {
    OD2_KEYBOARD_OFFLINE = 0,
    OD2_KEYBOARD_HOMING,
    OD2_KEYBOARD_IDLE,
    OD2_KEYBOARD_MOVING,
    OD2_KEYBOARD_FAULT,
    OD2_KEYBOARD_OUTER_LIMIT,
} od2_keyboard_state_t;

/** 小桌板运动阶段，和原点、位置、健康状态正交。 */
typedef enum od2_keyboard_motion_phase {
    OD2_KEYBOARD_MOTION_STOPPED = 0,
    OD2_KEYBOARD_MOTION_HOMING,
    OD2_KEYBOARD_MOTION_MOVING,
} od2_keyboard_motion_phase_t;

/** 小桌板健康分类。 */
typedef enum od2_keyboard_health {
    OD2_KEYBOARD_HEALTH_NONE = 0,
    OD2_KEYBOARD_HEALTH_HOMING_FAILED,
    OD2_KEYBOARD_HEALTH_HARDWARE_FAULT,
} od2_keyboard_health_t;

/** 一轮运动的失败原因；非零值保持到下一轮，避免遇阻后被刷新目标重启。 */
typedef enum od2_keyboard_motion_failure {
    OD2_KEYBOARD_MOTION_OK = 0,
    OD2_KEYBOARD_MOTION_REJECTED,
    OD2_KEYBOARD_MOTION_BLOCKED,
    OD2_KEYBOARD_MOTION_OUTER_BLOCKED,
} od2_keyboard_motion_failure_t;
/** 与具体驱动无关的小桌板状态快照。 */
typedef struct od2_keyboard_snapshot {
    bool                 online;
    bool                 origin_valid;
    bool                 limit_active;
    bool                 moving;
    bool                 fault;
    bool                 fault_latched; /**< 硬件已恢复后仍由软件保持的故障锁存。 */
    bool                 mode_failed;   /**< 当前目标模式握手失败，可由新的控制请求恢复。 */
    bool                 homing_failed;
    bool                 outer_limit_reached;
    bool                 speed_loop_active;   /**< 小桌板是否处于速度环模式。 */
    bool                 current_loop_active; /**< 速度运动结束后是否已确认进入电流环。 */
    od2_keyboard_state_t state;
    float                position_mm;
    float                target_mm;
    float                velocity_rpm;
    uint16_t             current_ma;
    int16_t              iq_current_raw;   /**< 电机反馈 Iq 电流原始值，不转换为 mA。 */
    int16_t              bus_current_raw;  /**< 电机反馈母线电流原始值，供 D2 状态帧偏移 25 复用上报，不转换为 mA。 */
    bool                 iq_current_valid; /**< Iq 反馈是否新鲜有效。 */
    uint16_t             speed_loop_stall_bus_current_raw; /**< 当前速度环母线电流遇阻阈值。 */
    uint8_t              speed_loop_stall_level;           /**< 由母线阈值反查的遇阻档位 1..4，0 表示现场自定义阈值。 */
    uint32_t             iq_current_sampled_ms;            /**< Iq 反馈采样时刻，单位 ms。 */
    uint32_t             iq_current_sequence;              /**< Iq 反馈序号，用于识别新样本。 */
    uint8_t              acceleration_ms_per_rpm;
    uint8_t              fault_code;
    uint8_t              homing_phase;
    uint32_t             sampled_ms;
    uint32_t             velocity_sampled_ms;     /**< 实际速度反馈时刻，单位 ms。 */
    uint32_t             position_sampled_ms;     /**< 原始位置反馈时刻，单位 ms，不使用快照复制时间代替。 */
    uint32_t             motion_cycle_id;         /**< 当前或最近一次随动运动周期，0 表示普通运动。 */
    od2_keyboard_motion_failure_t motion_failure; /**< 对应周期的持久失败结果。 */
    bool                          position_valid; /**< 逻辑位置是否可用于定位判断。 */
    od2_keyboard_motion_phase_t   motion_phase;   /**< 当前执行阶段。 */
    od2_keyboard_health_t         health;         /**< 当前健康分类。 */
} od2_keyboard_snapshot_t;
/** TOF 单槽状态。 */
typedef struct od2_tof_slot {
    bool     ready;
    bool     sample_present;
    bool     distance_valid;
    bool     too_close;
    float    distance_mm;
    uint16_t error_code;
    uint32_t sampled_ms;
    uint32_t sample_sequence; /**< 新测距帧累计序号，重复轮询同一帧时不变。 */
} od2_tof_slot_t;

/** 跟随和联动运行状态。 */
typedef enum od2_follow_state {
    OD2_FOLLOW_DISABLED = 0,
    OD2_FOLLOW_PRECHECK,
    OD2_FOLLOW_WAIT_DESK_ACTIVITY,
    OD2_FOLLOW_RETRACTING,
    OD2_FOLLOW_WAIT_DESK_STABLE,
    OD2_FOLLOW_EXTENDING,
    OD2_FOLLOW_ACTIVE,
    OD2_FOLLOW_STOPPING,
    OD2_FOLLOW_FAULT,
    OD2_FOLLOW_COMPLETED,
} od2_follow_state_t;
/** 组件监督的真实投影；业务状态单独由 Exchange 发布。 */
typedef struct od2_system_snapshot {
    uint16_t     initialized_mask;
    uint16_t     failed_mask;
    od2_status_t component_error[OD2_COMPONENT_COUNT];
} od2_system_snapshot_t;
