/**
 * @file od2_events.h
 * @brief 定义低频模块事件键和事件载荷。
 */
#ifndef OD2_EVENTS_H
#define OD2_EVENTS_H

#include "od2_contracts.h"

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

/** 命令执行结果。 */
typedef struct od2_command_result {
    od2_command_source_t source;
    uint32_t request_id;
    od2_command_type_t command_type;
    esp_err_t error;
    uint32_t os_error;
} od2_command_result_t;

/** 组件初始化失败事件。 */
typedef struct od2_component_fault_event {
    od2_component_t component;
    esp_err_t esp_error;
    uint32_t os_error;
} od2_component_fault_event_t;

/** 跟随状态变化事件。 */
typedef struct od2_follow_event {
    bool follow_enabled;
    bool lift_coordination_enabled;
    od2_follow_state_t state;
} od2_follow_event_t;

/** 本机档位需要同步广播到 Mesh 网络。 */
typedef struct od2_mesh_gear_event {
    uint8_t gear;
} od2_mesh_gear_event_t;

/** 一次已受理动作的最终执行结果。 */
typedef struct od2_operation_outcome {
    od2_command_source_t source;
    uint32_t request_id;
    od2_command_type_t command_type;
    esp_err_t error;
    uint32_t os_error;
    char action_id[OD2_REQUEST_ID_BYTES];
} od2_operation_outcome_t;

_Static_assert(sizeof(od2_operation_outcome_t) <= 96U, "operation outcome exceeds notify payload");

#endif /* OD2_EVENTS_H */
