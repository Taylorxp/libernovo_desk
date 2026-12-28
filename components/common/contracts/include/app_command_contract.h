/**
 * @file app_command_contract.h
 * @brief 统一命令、来源、请求标识与稳定终态/错误值。
 */
#pragma once

#include "app_status.h"
#include <stdbool.h>
#include <stdint.h>

#define APP_REQUEST_ID_BYTES 65U

/** 命令来源，用于诊断和回执关联。 */
typedef enum app_command_source {
    APP_SOURCE_UNKNOWN = 0,
    APP_SOURCE_USB_CONSOLE,
    APP_SOURCE_HAND_CONTROLLER,
    APP_SOURCE_BLE_DIRECT,
    APP_SOURCE_BLE_MESH,
} app_command_source_t;

/** 统一应用命令类型。 */
typedef enum app_command_type {
    APP_CMD_NONE = 0,
    APP_CMD_DESK_UP,
    APP_CMD_DESK_DOWN,
    APP_CMD_DESK_STOP,
    APP_CMD_DESK_EMERGENCY_STOP,
    APP_CMD_DESK_HEIGHT,
    APP_CMD_DESK_MEMORY_RUN,
    APP_CMD_DESK_MEMORY_SAVE,
    APP_CMD_DESK_SPEED_LIMIT,
    APP_CMD_DESK_RUN_SPEED,
    APP_CMD_DESK_OBSTACLE_RETRACT, /**< 触发升降控制盒执行遇阻回退（无参数）。 */
    APP_CMD_DESK_GEAR_RUN,
    APP_CMD_DESK_GEAR_SAVE,
    APP_CMD_DESK_GEAR_CANCEL,
    APP_CMD_KEYBOARD_POSITION,
    APP_CMD_KEYBOARD_SPEED,
    APP_CMD_KEYBOARD_STOP,
    APP_CMD_KEYBOARD_EMERGENCY_STOP,
    APP_CMD_KEYBOARD_HOME,
    APP_CMD_KEYBOARD_ACCELERATION,
    APP_CMD_KEYBOARD_SPEED_LOOP_STALL_CURRENT,
    APP_CMD_KEYBOARD_CLEAR_FAULT,
    APP_CMD_FOLLOW_SET,
    APP_CMD_FOLLOW_SAFE_DISTANCE,
    APP_CMD_FOLLOW_HEIGHT_DELTA,
    APP_CMD_STATE_QUERY,
    APP_CMD_MESH_RESET,
    APP_CMD_KEYBOARD_STALL_LEVEL, /**< 按 1～4 档选择母线电流遇阻阈值，int_value 为档位；追加在末尾以免位移既有数值。 */
    APP_CMD_PRESSURE_LEVEL, /**< 按 1～3 档选择压力膜防撞触发偏差，int_value 为档位；追加在末尾以免位移既有数值。 */
    APP_CMD_PRESSURE_CALIBRATE_A, /**< 重新采集压力膜 A 路空载基准（无参数）；追加在末尾以免位移既有数值。 */
    APP_CMD_PRESSURE_CALIBRATE_B, /**< 重新采集压力膜 B 路空载基准（无参数）；追加在末尾以免位移既有数值。 */
} app_command_type_t;

/** @brief 产品意图附属策略，接入层显式赋值，Control 不根据来源推导业务行为。 */
enum {
    APP_INTENT_SUPPRESS_REBROADCAST  = 1U << 0, /**< 已由外部联动传播的档位运行，不再广播。 */
    APP_INTENT_LOCAL_SAVE_INDICATION = 1U << 1, /**< 档位持久化成功后需要本地保存提示。 */
};

/** 统一命令对象，尺寸固定以便跨队列和系统通知传递。 */
typedef struct app_command {
    app_command_type_t   type;
    app_command_source_t source;
    int32_t              int_value;
    float                float_value;
    bool                 bool_value;   /**< 设备命令布尔参数；位置目标不再用它切换物理回零。 */
    uint8_t              intent_flags; /**< 仅本机产品策略，不属于线协议；零保留默认行为。 */
    uint32_t             request_id;
    char                 request_text[APP_REQUEST_ID_BYTES];
    uint32_t             trace_id; /**< Exchange 本次提交编号；仅本机诊断，不属于线协议。 */
} app_command_t;
/** @brief 只识别停止/取消意图；不得受回零等普通运动准入门控制。 */
static inline bool app_command_is_stop(const app_command_t *command)
{
    switch (command->type) {
    case APP_CMD_DESK_STOP:
    case APP_CMD_DESK_EMERGENCY_STOP:
    case APP_CMD_KEYBOARD_STOP:
    case APP_CMD_KEYBOARD_EMERGENCY_STOP:
    case APP_CMD_DESK_GEAR_CANCEL:
        return true;
    case APP_CMD_DESK_UP:
    case APP_CMD_DESK_DOWN:
    case APP_CMD_FOLLOW_SET:
        return !command->bool_value;
    default:
        return false;
    }
}

/** 命令终态分类。 */
typedef enum app_command_outcome {
    APP_COMMAND_OUTCOME_NONE = 0,
    APP_COMMAND_OUTCOME_COMPLETED,
    APP_COMMAND_OUTCOME_CANCELED_BY_STOP,
    APP_COMMAND_OUTCOME_SUPERSEDED,
    APP_COMMAND_OUTCOME_REJECTED,
    APP_COMMAND_OUTCOME_FAULTED,
} app_command_outcome_t;
/** 稳定 OS 错误码。 */
typedef enum app_error_code {
    APP_ERROR_NONE                  = 0,
    APP_ERROR_COMPONENT_INIT_FAILED = 0x1001,
    APP_ERROR_KEYBOARD_NOT_HOMED    = 0x1002,
    APP_ERROR_KEYBOARD_OUTER_STALL  = 0x1003,
    APP_ERROR_TOF_UNAVAILABLE       = 0x1004,
    APP_ERROR_BUSY                  = 0x1005,
    APP_ERROR_UNSUPPORTED           = 0x1006,
    APP_ERROR_TIMEOUT               = 0x1007,
    APP_ERROR_DESK_FAULT            = 0x1008,
    APP_ERROR_KEYBOARD_FAULT        = 0x1009,
    APP_ERROR_POSITION_NOT_REACHED  = 0x100A,
    APP_ERROR_SUPERSEDED            = 0x100B,
    APP_ERROR_PRESSURE_PROTECTION   = 0x100C,
    APP_ERROR_HOMING_IN_PROGRESS    = 0x100D,
    APP_ERROR_COMMAND_ID_CONFLICT   = 0x100E,
    APP_ERROR_CANCELED_BY_STOP      = 0x100F,
    /* 非随动外伸过程中 TOF 检测到近障并停车时上报的受阻错误码。 */
    APP_ERROR_TOF_OBSTACLE = 0x1010,
} app_error_code_t;

/** 编译期检查系统通知框架可承载命令对象。 */
_Static_assert(sizeof(app_command_t) <= 96U, "command exceeds notify payload");
