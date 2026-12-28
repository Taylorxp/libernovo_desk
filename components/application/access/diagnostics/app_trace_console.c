/** @file app_trace_console.c @brief USB 有界追踪展示，逐条短锁读取，生产者不参与打印。 */
#include "app_trace_console.h"

#include <stdio.h>

const char *app_diagnostic_admission_name(app_admission_t value)
{
    switch (value) {
    case APP_ADMISSION_QUEUED:
        return "queued";
    case APP_ADMISSION_INVALID_ARGUMENT:
        return "invalid-argument";
    case APP_ADMISSION_NOT_READY:
        return "not-ready";
    case APP_ADMISSION_CONTROL_CLOSED:
        return "control-closed";
    case APP_ADMISSION_DIRECT_CLOSED:
        return "direct-closed";
    case APP_ADMISSION_RECEIPT_UNAVAILABLE:
        return "receipt-unavailable";
    case APP_ADMISSION_ORDINARY_QUOTA:
        return "ordinary-quota";
    case APP_ADMISSION_STOP_QUOTA:
        return "stop-quota";
    case APP_ADMISSION_QUEUE_FULL:
        return "queue-full";
    case APP_ADMISSION_TOKEN_EXHAUSTED:
        return "token-exhausted";
    default:
        return "unknown";
    }
}

const char *app_diagnostic_command_name(app_command_type_t value)
{
    static const char *const names[] = {
        [APP_CMD_NONE]                              = "NONE",
        [APP_CMD_DESK_UP]                           = "DESK_UP",
        [APP_CMD_DESK_DOWN]                         = "DESK_DOWN",
        [APP_CMD_DESK_STOP]                         = "DESK_STOP",
        [APP_CMD_DESK_EMERGENCY_STOP]               = "DESK_EMERGENCY_STOP",
        [APP_CMD_DESK_HEIGHT]                       = "DESK_HEIGHT",
        [APP_CMD_DESK_MEMORY_RUN]                   = "DESK_MEMORY_RUN",
        [APP_CMD_DESK_MEMORY_SAVE]                  = "DESK_MEMORY_SAVE",
        [APP_CMD_DESK_SPEED_LIMIT]                  = "DESK_SPEED_LIMIT",
        [APP_CMD_DESK_RUN_SPEED]                    = "DESK_RUN_SPEED",
        [APP_CMD_DESK_OBSTACLE_RETRACT]             = "DESK_OBSTACLE_RETRACT",
        [APP_CMD_DESK_GEAR_RUN]                     = "DESK_GEAR_RUN",
        [APP_CMD_DESK_GEAR_SAVE]                    = "DESK_GEAR_SAVE",
        [APP_CMD_DESK_GEAR_CANCEL]                  = "DESK_GEAR_CANCEL",
        [APP_CMD_KEYBOARD_POSITION]                 = "KEYBOARD_POSITION",
        [APP_CMD_KEYBOARD_SPEED]                    = "KEYBOARD_SPEED",
        [APP_CMD_KEYBOARD_STOP]                     = "KEYBOARD_STOP",
        [APP_CMD_KEYBOARD_EMERGENCY_STOP]           = "KEYBOARD_EMERGENCY_STOP",
        [APP_CMD_KEYBOARD_HOME]                     = "KEYBOARD_HOME",
        [APP_CMD_KEYBOARD_ACCELERATION]             = "KEYBOARD_ACCELERATION",
        [APP_CMD_KEYBOARD_SPEED_LOOP_STALL_CURRENT] = "KEYBOARD_SPEED_LOOP_STALL_CURRENT",
        [APP_CMD_KEYBOARD_CLEAR_FAULT]              = "KEYBOARD_CLEAR_FAULT",
        [APP_CMD_FOLLOW_SET]                        = "FOLLOW_SET",
        [APP_CMD_FOLLOW_SAFE_DISTANCE]              = "FOLLOW_SAFE_DISTANCE",
        [APP_CMD_FOLLOW_HEIGHT_DELTA]               = "FOLLOW_HEIGHT_DELTA",
        [APP_CMD_STATE_QUERY]                       = "STATE_QUERY",
        [APP_CMD_MESH_RESET]                        = "MESH_RESET",
        [APP_CMD_KEYBOARD_STALL_LEVEL]              = "KEYBOARD_STALL_LEVEL",
        [APP_CMD_PRESSURE_LEVEL]                    = "PRESSURE_LEVEL",
        [APP_CMD_PRESSURE_CALIBRATE_A]              = "PRESSURE_CALIBRATE_A",
        [APP_CMD_PRESSURE_CALIBRATE_B]              = "PRESSURE_CALIBRATE_B",
    };
    const unsigned index = (unsigned)value;
    return index < sizeof(names) / sizeof(names[0]) && names[index] ? names[index] : "unknown";
}

static const char *source_name(app_command_source_t value)
{
    switch (value) {
    case APP_SOURCE_UNKNOWN:
        return "unknown";
    case APP_SOURCE_USB_CONSOLE:
        return "usb-console";
    case APP_SOURCE_HAND_CONTROLLER:
        return "hand-controller";
    case APP_SOURCE_BLE_DIRECT:
        return "ble-direct";
    case APP_SOURCE_BLE_MESH:
        return "ble-mesh";
    default:
        return "unknown";
    }
}

static const char *stage_name(app_trace_stage_t value)
{
    switch (value) {
    case APP_TRACE_ADMISSION:
        return "admission";
    case APP_TRACE_DEQUEUE:
        return "dequeue";
    case APP_TRACE_PURGED:
        return "purged";
    case APP_TRACE_CONTROL_RESULT:
        return "control-result";
    case APP_TRACE_TERMINAL:
        return "terminal";
    case APP_TRACE_SDK_SETTLED:
        return "sdk-settled";
    case APP_TRACE_RECEIPT_DROPPED:
        return "receipt-dropped";
    default:
        return "unknown";
    }
}

static const char *os_error_name(uint32_t value)
{
    switch (value) {
    case APP_ERROR_NONE:
        return "none";
    case APP_ERROR_COMPONENT_INIT_FAILED:
        return "component-init-failed";
    case APP_ERROR_KEYBOARD_NOT_HOMED:
        return "keyboard-not-homed";
    case APP_ERROR_KEYBOARD_OUTER_STALL:
        return "keyboard-outer-stall";
    case APP_ERROR_TOF_UNAVAILABLE:
        return "tof-unavailable";
    case APP_ERROR_BUSY:
        return "busy";
    case APP_ERROR_UNSUPPORTED:
        return "unsupported";
    case APP_ERROR_TIMEOUT:
        return "timeout";
    case APP_ERROR_DESK_FAULT:
        return "desk-fault";
    case APP_ERROR_KEYBOARD_FAULT:
        return "keyboard-fault";
    case APP_ERROR_POSITION_NOT_REACHED:
        return "position-not-reached";
    case APP_ERROR_SUPERSEDED:
        return "superseded";
    case APP_ERROR_PRESSURE_PROTECTION:
        return "pressure-protection";
    case APP_ERROR_HOMING_IN_PROGRESS:
        return "homing-in-progress";
    case APP_ERROR_COMMAND_ID_CONFLICT:
        return "command-id-conflict";
    case APP_ERROR_CANCELED_BY_STOP:
        return "canceled-by-stop";
    case APP_ERROR_TOF_OBSTACLE:
        return "tof-obstacle";
    default:
        return "unknown";
    }
}

static const char *dequeue_name(uint32_t value)
{
    switch (value) {
    case APP_TRACE_DEQUEUE_FIFO:
        return "fifo";
    case APP_TRACE_DEQUEUE_CANCELED:
        return "canceled";
    case APP_TRACE_DEQUEUE_URGENT:
        return "urgent";
    case APP_TRACE_DEQUEUE_STOP:
        return "stop";
    default:
        return "unknown";
    }
}

static const char *drop_name(uint32_t value)
{
    switch (value) {
    case APP_TRACE_DROP_SESSION:
        return "session";
    case APP_TRACE_DROP_ENDPOINT_CLOSED:
        return "endpoint-closed";
    default:
        return "unknown";
    }
}

static const char *outcome_name(uint32_t value)
{
    switch (value) {
    case APP_COMMAND_OUTCOME_NONE:
        return "none";
    case APP_COMMAND_OUTCOME_COMPLETED:
        return "completed";
    case APP_COMMAND_OUTCOME_CANCELED_BY_STOP:
        return "canceled-by-stop";
    case APP_COMMAND_OUTCOME_SUPERSEDED:
        return "superseded";
    case APP_COMMAND_OUTCOME_REJECTED:
        return "rejected";
    case APP_COMMAND_OUTCOME_FAULTED:
        return "faulted";
    default:
        return "unknown";
    }
}

/** @brief detail 的解释受 stage 限制，未知枚举不当作成功。 */
static const char *detail_name(const app_trace_entry_t *e)
{
    switch (e->stage) {
    case APP_TRACE_ADMISSION:
        return app_diagnostic_admission_name((app_admission_t)e->detail);
    case APP_TRACE_DEQUEUE:
        return dequeue_name(e->detail);
    case APP_TRACE_PURGED:
        return e->detail == APP_ENDPOINT_CONTROL ? "control-closed" : "unknown";
    case APP_TRACE_CONTROL_RESULT:
        return (e->detail & APP_TRACE_TERMINAL_EXPECTED) ? "terminal-expected" : "no-terminal-expected";
    case APP_TRACE_TERMINAL:
        return outcome_name(e->detail & ~(APP_TRACE_NO_RECEIPT | APP_TRACE_RECEIPT_LOST));
    case APP_TRACE_SDK_SETTLED:
        return e->detail == APP_NOTICE_RESULT    ? "result-sdk-settled"
               : e->detail == APP_NOTICE_OUTCOME ? "terminal-sdk-settled"
                                                 : "unknown";
    case APP_TRACE_RECEIPT_DROPPED:
        return drop_name(e->detail);
    default:
        return "unknown";
    }
}

/** @brief 打印已复制的单一事件，不访问环槽或用户参数。 */
static void print_entry(const app_trace_entry_t *e)
{
    printf(
        "trace.event seq=%llu trace_id=%lu request_id=%lu ms=%lu source=%s(%u) command=%s(%u) "
        "stage=%s(%u) error=%s(%d) os_error=%s(0x%lx) detail=%s(0x%lx)",
        (unsigned long long)e->sequence, (unsigned long)e->trace_id, (unsigned long)e->request_id,
        (unsigned long)e->timestamp_ms, source_name(e->source), (unsigned)e->source,
        app_diagnostic_command_name(e->command_type), (unsigned)e->command_type, stage_name(e->stage),
        (unsigned)e->stage, app_status_name(e->error), e->error, os_error_name(e->os_error), (unsigned long)e->os_error,
        detail_name(e), (unsigned long)e->detail);
    if (e->stage == APP_TRACE_CONTROL_RESULT || e->stage == APP_TRACE_TERMINAL) {
        if (e->detail & APP_TRACE_NO_RECEIPT)
            printf(" receipt=no-contract");
        else if (e->detail & APP_TRACE_RECEIPT_LOST)
            printf(" receipt=lost");
        else
            printf(" receipt=recorded");
    }
    printf("\r\n");
}

void app_diagnostic_print_trace(void)
{
    app_trace_bounds_t bounds;
    app_trace_snapshot(&bounds);
    printf(
        "trace: capacity=%u first_sequence=%llu last_sequence=%llu overwritten=%llu\r\n", (unsigned)APP_TRACE_CAPACITY,
        (unsigned long long)bounds.first_sequence, (unsigned long long)bounds.last_sequence,
        (unsigned long long)bounds.overwritten);
    for (unsigned i = 0U; i < APP_ADMISSION_COUNT; ++i)
        printf(
            "trace.admission.%s=%lu\r\n", app_diagnostic_admission_name((app_admission_t)i),
            (unsigned long)bounds.admissions[i]);
    if (bounds.first_sequence == 0U || bounds.last_sequence < bounds.first_sequence)
        return;
    /* 不冻结生产者；即使边界异常仍只读取固定容量内的事件。 */
    const uint64_t delta   = bounds.last_sequence - bounds.first_sequence;
    const size_t   count   = delta >= APP_TRACE_CAPACITY ? APP_TRACE_CAPACITY : (size_t)delta + 1U;
    unsigned       skipped = 0U;
    for (size_t i = 0U; i < count; ++i) {
        const uint64_t    sequence = bounds.first_sequence + i;
        app_trace_entry_t entry;
        if (!app_trace_read(sequence, &entry) || entry.sequence != sequence) {
            ++skipped;
            continue;
        }
        print_entry(&entry);
    }
    printf("trace: skipped_stale=%u read_attempts=%u\r\n", skipped, (unsigned)count);
}
