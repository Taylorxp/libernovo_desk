/**
 * @file od2_events.h
 * @brief 定义低频模块事件键和事件载荷。
 */
#pragma once

#include "od2_command_contract.h"
#include "od2_state_model.h"

/** 低频事件编号。 */
typedef enum od2_event_id {
    OD2_EVENT_COMMAND = 1,
    OD2_EVENT_COMMAND_RESULT,
    OD2_EVENT_STATE_CHANGED,
    OD2_EVENT_COMPONENT_FAULT,
    OD2_EVENT_FOLLOW_CHANGED,
    OD2_EVENT_MESH_GEAR,
    OD2_EVENT_OPERATION_OUTCOME,
} od2_event_id_t;

/** 多来源可写状态的统一变化位。 */
typedef enum od2_state_change_flag {
    OD2_STATE_CHANGE_FOLLOW_ENABLED         = 1U << 0,
    OD2_STATE_CHANGE_FOLLOW_SAFE_DISTANCE   = 1U << 2,
    OD2_STATE_CHANGE_FOLLOW_HEIGHT_DELTA    = 1U << 3,
    OD2_STATE_CHANGE_KEYBOARD_SPEED         = 1U << 4,
    OD2_STATE_CHANGE_KEYBOARD_ACCELERATION  = 1U << 5,
    OD2_STATE_CHANGE_KEYBOARD_STALL_CURRENT = 1U << 6,
    OD2_STATE_CHANGE_DESK_SPEED_LIMIT       = 1U << 7,
    OD2_STATE_CHANGE_DESK_RUN_SPEED         = 1U << 8,
    OD2_STATE_CHANGE_GEAR_SETTINGS          = 1U << 9,
} od2_state_change_flag_t;

/** 已受理状态修改的广播载荷。 */
typedef struct od2_state_changed_event {
    uint32_t changed_mask; /**< 本次修改的状态位图。 */
    uint32_t sequence;     /**< 单调递增的状态修改序号。 */
} od2_state_changed_event_t;

/** 命令执行结果。 */
typedef struct od2_command_result {
    od2_command_source_t source;
    uint32_t             request_id;
    od2_command_type_t   command_type;
    od2_status_t         error;
    uint32_t             os_error;
    bool                 terminal_expected; /**< 内部回执契约；不改变外部线格式。 */
    uint32_t             trace_id;          /**< 本机提交编号；回执编码不使用。 */
} od2_command_result_t;

/** 组件初始化失败事件。 */
typedef struct od2_component_fault_event {
    od2_component_t component;
    od2_status_t    esp_error;
    uint32_t        os_error;
} od2_component_fault_event_t;

/** 跟随状态变化事件。 */
typedef struct od2_follow_event {
    bool               follow_enabled;
    od2_follow_state_t state;
} od2_follow_event_t;

/** 本机档位需要同步广播到 Mesh 网络。 */
typedef struct od2_mesh_gear_event {
    uint8_t gear;
} od2_mesh_gear_event_t;

/** 一次已受理动作的最终执行结果。 */
typedef struct od2_operation_outcome {
    od2_command_source_t  source;
    uint32_t              request_id;
    od2_command_type_t    command_type;
    od2_status_t          error;
    uint32_t              os_error;
    od2_command_outcome_t outcome;
    char                  action_id[OD2_REQUEST_ID_BYTES];
    uint32_t              trace_id; /**< 本机提交编号；回执编码不使用。 */
} od2_operation_outcome_t;

_Static_assert(sizeof(od2_command_result_t) <= 96U, "command result exceeds notify payload");
_Static_assert(sizeof(od2_state_changed_event_t) <= 96U, "state change exceeds notify payload");
_Static_assert(sizeof(od2_operation_outcome_t) <= 96U, "operation outcome exceeds notify payload");
