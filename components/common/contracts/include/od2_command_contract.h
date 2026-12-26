/**
 * @file od2_command_contract.h
 * @brief 统一命令、来源、请求标识与稳定终态/错误值。
 */
#pragma once

#include "od2_status.h"
#include <stdbool.h>
#include <stdint.h>

#define OD2_REQUEST_ID_BYTES 65U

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

/** @brief 产品意图附属策略，接入层显式赋值，Control 不根据来源推导业务行为。 */
enum {
    OD2_INTENT_SUPPRESS_REBROADCAST  = 1U << 0, /**< 已由外部联动传播的档位运行，不再广播。 */
    OD2_INTENT_LOCAL_SAVE_INDICATION = 1U << 1, /**< 档位持久化成功后需要本地保存提示。 */
};

/** 统一命令对象，尺寸固定以便跨队列和系统通知传递。 */
typedef struct od2_command {
    od2_command_type_t   type;
    od2_command_source_t source;
    int32_t              int_value;
    float                float_value;
    bool                 bool_value;   /**< 设备命令布尔参数；位置目标不再用它切换物理回零。 */
    uint8_t              intent_flags; /**< 仅本机产品策略，不属于线协议；零保留默认行为。 */
    uint32_t             request_id;
    char                 request_text[OD2_REQUEST_ID_BYTES];
    uint32_t             trace_id; /**< Exchange 本次提交编号；仅本机诊断，不属于线协议。 */
} od2_command_t;
/** @brief 只识别停止/取消意图；不得受回零等普通运动准入门控制。 */
static inline bool od2_command_is_stop(const od2_command_t *command)
{
    switch (command->type) {
    case OD2_CMD_DESK_STOP:
    case OD2_CMD_DESK_EMERGENCY_STOP:
    case OD2_CMD_KEYBOARD_STOP:
    case OD2_CMD_KEYBOARD_EMERGENCY_STOP:
    case OD2_CMD_DESK_GEAR_CANCEL:
        return true;
    case OD2_CMD_DESK_UP:
    case OD2_CMD_DESK_DOWN:
    case OD2_CMD_FOLLOW_SET:
        return !command->bool_value;
    default:
        return false;
    }
}

/** 命令终态分类。 */
typedef enum od2_command_outcome {
    OD2_COMMAND_OUTCOME_NONE = 0,
    OD2_COMMAND_OUTCOME_COMPLETED,
    OD2_COMMAND_OUTCOME_CANCELED_BY_STOP,
    OD2_COMMAND_OUTCOME_SUPERSEDED,
    OD2_COMMAND_OUTCOME_REJECTED,
    OD2_COMMAND_OUTCOME_FAULTED,
} od2_command_outcome_t;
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
