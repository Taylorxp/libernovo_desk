/**
 * @file od2_contracts.h
 * @brief 定义 OD2 应用命令、状态快照、错误码和事件标识。
 */
#ifndef OD2_CONTRACTS_H
#define OD2_CONTRACTS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "od2_status.h"

#define OD2_GEAR_COUNT                                    4U
#define OD2_REQUEST_ID_BYTES                              65U
#define OD2_KEYBOARD_DEFAULT_SPEED_RPM                    40U
#define OD2_KEYBOARD_MAX_SPEED_RPM                        210U
#define OD2_KEYBOARD_MAX_ACCELERATION_MS_PER_RPM          255U
#define OD2_KEYBOARD_SPEED_LOOP_STALL_CURRENT_DEFAULT_RAW 1400U  /**< 速度环母线电流遇阻默认阈值，对应二档。 */
#define OD2_KEYBOARD_SPEED_LOOP_STALL_CURRENT_MIN_RAW     1U     /**< 速度环母线电流遇阻最小阈值。 */
#define OD2_KEYBOARD_SPEED_LOOP_STALL_CURRENT_MAX_RAW     32767U /**< 速度环母线电流遇阻最大阈值。 */
#define OD2_KEYBOARD_STALL_LEVEL_MIN                      1U     /**< 遇阻档位下限，一档最灵敏。 */
#define OD2_KEYBOARD_STALL_LEVEL_MAX                      4U     /**< 遇阻档位上限，四档最钝。 */
#define OD2_KEYBOARD_STALL_LEVEL_1_RAW                    1000U  /**< 一档母线电流遇阻阈值原始值，最灵敏。 */
#define OD2_KEYBOARD_STALL_LEVEL_2_RAW                    1400U  /**< 二档母线电流遇阻阈值原始值，与驱动默认值一致。 */
#define OD2_KEYBOARD_STALL_LEVEL_3_RAW                    1800U  /**< 三档母线电流遇阻阈值原始值。 */
#define OD2_KEYBOARD_STALL_LEVEL_4_RAW                    2200U  /**< 四档母线电流遇阻阈值原始值，最钝。 */

#define OD2_PRESSURE_LEVEL_MIN         1U    /**< 压力膜防撞档位下限，一档最灵敏。 */
#define OD2_PRESSURE_LEVEL_MAX         3U    /**< 压力膜防撞档位上限，三档最钝。 */
#define OD2_PRESSURE_DELTA_MIN_RAW     1U    /**< 压力膜触发偏差下限，单位 ADC 计数。 */
#define OD2_PRESSURE_DELTA_MAX_RAW     2000U /**< 压力膜触发偏差上限，单位 ADC 计数，沿用参考工程设计范围。 */
#define OD2_PRESSURE_LEVEL_1_DELTA_RAW 200U  /**< 一档触发偏差，最灵敏；暂定值需实机标定。 */
#define OD2_PRESSURE_LEVEL_2_DELTA_RAW 400U  /**< 二档触发偏差，出厂默认，与参考工程一致。 */
#define OD2_PRESSURE_LEVEL_3_DELTA_RAW 800U  /**< 三档触发偏差，最钝；暂定值需实机标定。 */

#define OD2_KEYBOARD_FOLLOW_SAFE_DISTANCE_MIN_MM     15U
#define OD2_KEYBOARD_FOLLOW_SAFE_DISTANCE_MAX_MM     50U
#define OD2_KEYBOARD_FOLLOW_SAFE_DISTANCE_DEFAULT_MM 30U
#define OD2_KEYBOARD_FOLLOW_HEIGHT_DELTA_MIN_MM      10U
#define OD2_KEYBOARD_FOLLOW_HEIGHT_DELTA_MAX_MM      800U
#define OD2_KEYBOARD_FOLLOW_HEIGHT_DELTA_DEFAULT_MM  20U

/**
 * @brief 把遇阻档位换算为母线电流遇阻阈值原始值。
 * @param[in] level 档位，有效范围 OD2_KEYBOARD_STALL_LEVEL_MIN～OD2_KEYBOARD_STALL_LEVEL_MAX。
 * @return 对应档位的阈值原始值；档位越界时返回 0，调用方必须按非法参数处理。
 */
uint16_t od2_keyboard_stall_level_raw(uint8_t level);

/**
 * @brief 由母线电流遇阻阈值原始值反查遇阻档位，供状态上报使用。
 * @param[in] current_raw 当前阈值原始值。
 * @return 匹配的档位；阈值不在档位表中（现场自定义标定值）时返回 0。
 */
uint8_t od2_keyboard_stall_level_from_raw(uint16_t current_raw);

/**
 * @brief 把压力膜防撞档位换算为触发偏差原始值。
 * @param[in] level 档位，有效范围 OD2_PRESSURE_LEVEL_MIN～OD2_PRESSURE_LEVEL_MAX。
 * @return 对应档位的触发偏差；档位越界时返回 0，调用方必须按非法参数处理。
 */
uint16_t od2_pressure_level_delta_raw(uint8_t level);

/**
 * @brief 由压力膜触发偏差原始值反查防撞档位，供状态上报使用。
 * @param[in] delta_raw 当前触发偏差原始值。
 * @return 匹配的档位；偏差不在档位表中（现场自定义标定值）时返回 0。
 */
uint8_t od2_pressure_level_from_delta_raw(uint16_t delta_raw);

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

/** 命令来源，用于诊断和回执关联。 */
typedef enum od2_command_source {
    OD2_SOURCE_UNKNOWN = 0,
    OD2_SOURCE_USB_CONSOLE,
    OD2_SOURCE_HAND_CONTROLLER,
    OD2_SOURCE_BLE_DIRECT,
    OD2_SOURCE_BLE_MESH,
} od2_command_source_t;

/** 统一应用命令类型。 */
typedef enum od2_command_type {
    OD2_CMD_NONE = 0,
    OD2_CMD_DESK_UP,
    OD2_CMD_DESK_DOWN,
    OD2_CMD_DESK_STOP,
    OD2_CMD_DESK_EMERGENCY_STOP,
    OD2_CMD_DESK_HEIGHT,
    OD2_CMD_DESK_MEMORY_RUN,
    OD2_CMD_DESK_MEMORY_SAVE,
    OD2_CMD_DESK_SPEED_LIMIT,
    OD2_CMD_DESK_RUN_SPEED,
    OD2_CMD_DESK_OBSTACLE_RETRACT, /**< 触发升降控制盒执行遇阻回退（无参数）。 */
    OD2_CMD_DESK_GEAR_RUN,
    OD2_CMD_DESK_GEAR_SAVE,
    OD2_CMD_DESK_GEAR_CANCEL,
    OD2_CMD_KEYBOARD_POSITION,
    OD2_CMD_KEYBOARD_SPEED,
    OD2_CMD_KEYBOARD_STOP,
    OD2_CMD_KEYBOARD_EMERGENCY_STOP,
    OD2_CMD_KEYBOARD_HOME,
    OD2_CMD_KEYBOARD_ACCELERATION,
    OD2_CMD_KEYBOARD_SPEED_LOOP_STALL_CURRENT,
    OD2_CMD_KEYBOARD_CLEAR_FAULT,
    OD2_CMD_FOLLOW_SET,
    OD2_CMD_FOLLOW_SAFE_DISTANCE,
    OD2_CMD_FOLLOW_HEIGHT_DELTA,
    OD2_CMD_STATE_QUERY,
    OD2_CMD_MESH_RESET,
    OD2_CMD_KEYBOARD_STALL_LEVEL, /**< 按 1～4 档选择母线电流遇阻阈值，int_value 为档位；追加在末尾以免位移既有数值。 */
    OD2_CMD_PRESSURE_LEVEL, /**< 按 1～3 档选择压力膜防撞触发偏差，int_value 为档位；追加在末尾以免位移既有数值。 */
    OD2_CMD_PRESSURE_CALIBRATE_A, /**< 重新采集压力膜 A 路空载基准（无参数）；追加在末尾以免位移既有数值。 */
    OD2_CMD_PRESSURE_CALIBRATE_B, /**< 重新采集压力膜 B 路空载基准（无参数）；追加在末尾以免位移既有数值。 */
} od2_command_type_t;

/** 统一命令对象，尺寸固定以便跨队列和系统通知传递。 */
typedef struct od2_command {
    od2_command_type_t   type;
    od2_command_source_t source;
    int32_t              int_value;
    float                float_value;
    bool                 bool_value; /**< 设备命令布尔参数；位置目标不再用它切换物理回零。 */
    uint32_t             request_id;
    char                 request_text[OD2_REQUEST_ID_BYTES];
} od2_command_t;

/** JCB35N 桌面控制器错误码，数值与控制器错误码表一致；0 表示无故障。 */
typedef enum od2_desk_error_code {
    OD2_DESK_ERROR_NONE                     = 0x00, /**< 无错误。 */
    OD2_DESK_ERROR_E01_M1_OVERCURRENT       = 0x01, /**< M1 过流。 */
    OD2_DESK_ERROR_E02_M2_OVERCURRENT       = 0x02, /**< M2 过流。 */
    OD2_DESK_ERROR_E03_M3_OVERCURRENT       = 0x03, /**< M3 过流。 */
    OD2_DESK_ERROR_E04_M4_OVERCURRENT       = 0x04, /**< M4 过流。 */
    OD2_DESK_ERROR_E05_M5_OVERCURRENT       = 0x05, /**< M5 过流。 */
    OD2_DESK_ERROR_E06_M6_OVERCURRENT       = 0x06, /**< M6 过流。 */
    OD2_DESK_ERROR_E07_M1_HALL_DISCONNECTED = 0x07, /**< M1 霍尔信号断。 */
    OD2_DESK_ERROR_E08_M2_HALL_DISCONNECTED = 0x08, /**< M2 霍尔信号断。 */
    OD2_DESK_ERROR_E09_M3_HALL_DISCONNECTED = 0x09, /**< M3 霍尔信号断。 */
    OD2_DESK_ERROR_E10_M4_HALL_DISCONNECTED = 0x0A, /**< M4 霍尔信号断。 */
    OD2_DESK_ERROR_E11_M5_HALL_DISCONNECTED = 0x0B, /**< M5 霍尔信号断。 */
    OD2_DESK_ERROR_E12_M6_HALL_DISCONNECTED = 0x0C, /**< M6 霍尔信号断。 */
    OD2_DESK_ERROR_E13_CTL_LINK             = 0x0D, /**< AB 控制器通讯中断。 */
    OD2_DESK_ERROR_H01_WORK_PROTECTION      = 0x0E, /**< 工作制保护。 */
    OD2_DESK_ERROR_H01_OVERHEAT             = 0x0F, /**< 过热保护。 */
    OD2_DESK_ERROR_LOC_KEY_LOCK             = 0x10, /**< 手控器按键锁定。 */
} od2_desk_error_code_t;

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

/** 命令终态分类。 */
typedef enum od2_command_outcome {
    OD2_COMMAND_OUTCOME_NONE = 0,
    OD2_COMMAND_OUTCOME_COMPLETED,
    OD2_COMMAND_OUTCOME_CANCELED_BY_STOP,
    OD2_COMMAND_OUTCOME_SUPERSEDED,
    OD2_COMMAND_OUTCOME_REJECTED,
    OD2_COMMAND_OUTCOME_FAULTED,
} od2_command_outcome_t;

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

/** 小桌板驱动通用能力。 */
typedef enum od2_keyboard_driver_capability {
    OD2_KEYBOARD_CAP_POSITION                 = 1U << 0,
    OD2_KEYBOARD_CAP_HOMING                   = 1U << 1,
    OD2_KEYBOARD_CAP_CURRENT                  = 1U << 2,
    OD2_KEYBOARD_CAP_SPEED_LIMIT              = 1U << 3,
    OD2_KEYBOARD_CAP_EMERGENCY_STOP           = 1U << 4,
    OD2_KEYBOARD_CAP_ACCELERATION             = 1U << 5,
    OD2_KEYBOARD_CAP_CLEAR_FAULT              = 1U << 6,
    OD2_KEYBOARD_CAP_SPEED_LOOP_STALL_CURRENT = 1U << 7,
} od2_keyboard_driver_capability_t;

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

/** 同一笔随动请求的目标与速度曲线；由控制任务提交，驱动复制后异步执行。 */
typedef struct od2_keyboard_motion_request {
    int32_t  target_um;          /**< 机械原点坐标中的绝对目标，单位 um，限制在普通行程内。 */
    uint32_t deceleration_um;    /**< 按距离比例减速的窗口，单位 um；0 保留普通定位曲线。 */
    uint32_t cycle_id;           /**< 非零随动周期标识，同一轮覆盖目标必须保持一致。 */
    uint16_t settle_ms;          /**< 到位后连续零速确认时间，单位 ms。 */
    bool     seek_retract_limit; /**< 0 mm 内收是否必须触发 GPIO41；TOF 调整不主动寻找开关。 */
} od2_keyboard_motion_request_t;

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

/** 小桌板驱动回调表，所有函数在应用控制任务上下文串行调用。 */
typedef struct od2_keyboard_driver_ops {
    od2_status_t (*start)(void *context);
    void (*stop)(void *context);
    od2_status_t (*set_target_um)(void *context, int32_t target_um);
    /* 目标和减速参数必须整体复制，不能拆成两次邮箱写入。 */
    od2_status_t (*set_motion)(void *context, const od2_keyboard_motion_request_t *request);
    od2_status_t (*set_speed_rpm)(void *context, uint16_t speed_rpm);
    od2_status_t (*set_acceleration_ms_per_rpm)(void *context, uint8_t acceleration_ms_per_rpm);
    od2_status_t (*set_speed_loop_stall_bus_current_raw)(void *context, uint16_t current_raw);
    od2_status_t (*home)(void *context);
    od2_status_t (*stop_motion)(void *context);
    od2_status_t (*emergency_stop)(void *context);
    od2_status_t (*clear_fault)(void *context);
    bool (*get_snapshot)(void *context, od2_keyboard_snapshot_t *snapshot);
} od2_keyboard_driver_ops_t;

/** 小桌板驱动注册描述。 */
typedef struct od2_keyboard_driver {
    const char                      *identifier;
    uint32_t                         capabilities;
    float                            command_max_mm;
    float                            structural_max_mm;
    void                            *context;
    const od2_keyboard_driver_ops_t *ops;
} od2_keyboard_driver_t;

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

/** 全量只读系统快照。 */
typedef struct od2_system_snapshot {
    od2_desk_snapshot_t     desk;
    od2_keyboard_snapshot_t keyboard;
    od2_tof_slot_t          tof[3];
    od2_follow_state_t      follow_state;
    bool                    follow_enabled;
    bool                    mesh_provisioned;
    bool                    ble_connected;
    uint16_t                initialized_mask;
    uint16_t                failed_mask;
    od2_status_t            component_error[OD2_COMPONENT_COUNT];
    uint32_t                sequence;
} od2_system_snapshot_t;

/** 稳定 OS 错误码。 */
typedef enum od2_error_code {
    OD2_ERROR_NONE                  = 0,
    OD2_ERROR_COMPONENT_INIT_FAILED = 0x1001,
    OD2_ERROR_KEYBOARD_NOT_HOMED    = 0x1002,
    OD2_ERROR_KEYBOARD_OUTER_STALL  = 0x1003,
    OD2_ERROR_TOF_UNAVAILABLE       = 0x1004,
    OD2_ERROR_BUSY                  = 0x1005,
    OD2_ERROR_UNSUPPORTED           = 0x1006,
    OD2_ERROR_TIMEOUT               = 0x1007,
    OD2_ERROR_DESK_FAULT            = 0x1008,
    OD2_ERROR_KEYBOARD_FAULT        = 0x1009,
    OD2_ERROR_POSITION_NOT_REACHED  = 0x100A,
    OD2_ERROR_SUPERSEDED            = 0x100B,
    OD2_ERROR_PRESSURE_PROTECTION   = 0x100C,
    OD2_ERROR_HOMING_IN_PROGRESS    = 0x100D,
    OD2_ERROR_COMMAND_ID_CONFLICT   = 0x100E,
    OD2_ERROR_CANCELED_BY_STOP      = 0x100F,
    /* 非随动外伸过程中 TOF 检测到近障并停车时上报的受阻错误码。 */
    OD2_ERROR_TOF_OBSTACLE = 0x1010,
} od2_error_code_t;

/** 编译期检查系统通知框架可承载命令对象。 */
_Static_assert(sizeof(od2_command_t) <= 96U, "command exceeds notify payload");

#endif /* !OD2_CONTRACTS_H */
