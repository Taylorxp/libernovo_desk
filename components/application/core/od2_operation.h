/** @file od2_operation.h @brief 业务动作生命周期及真实反馈终态判定，不发布或驱动设备。 */
#pragma once
#include "od2_events.h"

typedef struct control_operation {
    bool                     active;
    bool                     saw_motion;
    bool                     stop_requested;
    bool                     stop_sample_seen;
    uint32_t                 stop_sample_ms;
    int32_t                  stop_reference_height;
    od2_command_source_t     source;
    uint32_t                 request_id;
    uint32_t                 trace_id;
    od2_command_type_t       command_type;
    od2_gear_action_status_t result;
    uint32_t                 os_error;
    uint32_t                 started_ms;
    uint32_t                 last_motion_ms;
    float                    target_mm;
    int32_t                  target_height_mm;
    char                     action_id[OD2_REQUEST_ID_BYTES];
} control_operation_t;
typedef struct od2_operation_completion {
    bool         done;
    od2_status_t error;
    uint32_t     os_error;
} od2_operation_completion_t;

od2_command_outcome_t od2_operation_outcome(od2_status_t error, uint32_t os_error);
void od2_operation_begin(control_operation_t *operation, const od2_command_t *command, uint32_t now_ms);
bool od2_operation_finish(control_operation_t *operation, od2_status_t error, uint32_t os_error);
od2_operation_completion_t
od2_operation_desk_step(control_operation_t *operation, const od2_desk_snapshot_t *desk, uint32_t now_ms);
od2_operation_completion_t
od2_operation_tray_step(control_operation_t *operation, const od2_keyboard_snapshot_t *tray, uint32_t now_ms);
