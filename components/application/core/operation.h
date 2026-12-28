/** @file operation.h @brief 业务动作生命周期及真实反馈终态判定，不发布或驱动设备。 */
#pragma once
#include "app_events.h"

typedef struct control_operation {
    bool                 active;
    bool                 saw_motion;
    bool                 stop_requested;
    bool                 stop_sample_seen;
    uint32_t             stop_sample_ms;
    int32_t              stop_reference_height;
    app_command_source_t source;
    uint32_t             request_id;
    uint32_t             trace_id;
    app_command_type_t   command_type;
    gear_action_status_t result;
    uint32_t             os_error;
    uint32_t             started_ms;
    uint32_t             last_motion_ms;
    float                target_mm;
    int32_t              target_height_mm;
    char                 action_id[APP_REQUEST_ID_BYTES];
} control_operation_t;
typedef struct operation_completion {
    bool         done;
    app_status_t error;
    uint32_t     os_error;
} operation_completion_t;

app_command_outcome_t operation_outcome(app_status_t error, uint32_t os_error);
void                  operation_begin(control_operation_t *operation, const app_command_t *command, uint32_t now_ms);
bool                  operation_finish(control_operation_t *operation, app_status_t error, uint32_t os_error);
operation_completion_t
operation_desk_step(control_operation_t *operation, const desk_snapshot_t *desk, uint32_t now_ms);
operation_completion_t
operation_tray_step(control_operation_t *operation, const keyboard_service_snapshot_t *tray, uint32_t now_ms);
