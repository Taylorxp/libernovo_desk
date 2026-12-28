/** @file app_trace.c @brief 固定环形命令诊断，所有操作只拷贝一条或边界。 */
#include "app_trace_internal.h"

#include "app_ipc_lock.h"

static struct {
    app_ipc_lock_t    lock;
    uint64_t          sequence;
    uint32_t          next_id;
    uint32_t          admissions[APP_ADMISSION_COUNT];
    app_trace_entry_t entries[APP_TRACE_CAPACITY];
} trace_ = { .lock = APP_IPC_LOCK_INITIALIZER };

/** @brief 持短锁写一条，累计序号兼作槽代次。 */
static void append_locked(app_trace_entry_t entry)
{
    entry.timestamp_ms                                         = (uint32_t)(osal_now_us() / 1000);
    entry.sequence                                             = ++trace_.sequence;
    trace_.entries[(entry.sequence - 1U) % APP_TRACE_CAPACITY] = entry;
}

/** @brief 准入理由附通用本地状态，非 BLE/USB 实际线响应。 */
static app_status_t admission_error(app_admission_t result)
{
    switch (result) {
    case APP_ADMISSION_QUEUED:
        return APP_OK;
    case APP_ADMISSION_INVALID_ARGUMENT:
        return APP_ERR_INVALID_ARG;
    case APP_ADMISSION_NOT_READY:
    case APP_ADMISSION_CONTROL_CLOSED:
    case APP_ADMISSION_DIRECT_CLOSED:
        return APP_ERR_INVALID_STATE;
    default:
        return APP_ERR_NO_MEM;
    }
}

uint32_t app_trace_admission(const app_command_t *command, app_admission_t result)
{
    app_ipc_lock_enter(&trace_.lock);
    if (++trace_.next_id == 0U)
        ++trace_.next_id;
    const uint32_t id = trace_.next_id;
    if ((unsigned)result < APP_ADMISSION_COUNT)
        ++trace_.admissions[result];
    append_locked((app_trace_entry_t){ .trace_id     = id,
                                       .request_id   = command ? command->request_id : 0U,
                                       .source       = command ? command->source : APP_SOURCE_UNKNOWN,
                                       .command_type = command ? command->type : APP_CMD_NONE,
                                       .stage        = APP_TRACE_ADMISSION,
                                       .error        = admission_error(result),
                                       .detail       = (uint32_t)result });
    app_ipc_lock_exit(&trace_.lock);
    return id;
}

void app_trace_append(app_trace_entry_t entry)
{
    app_ipc_lock_enter(&trace_.lock);
    append_locked(entry);
    app_ipc_lock_exit(&trace_.lock);
}

void app_trace_command(const app_command_t *command, app_trace_stage_t stage, uint32_t detail)
{
    const bool purged = stage == APP_TRACE_PURGED;
    app_trace_append((app_trace_entry_t){ .trace_id     = command->trace_id,
                                          .request_id   = command->request_id,
                                          .source       = command->source,
                                          .command_type = command->type,
                                          .stage        = stage,
                                          .error        = purged ? APP_ERR_INVALID_STATE : APP_OK,
                                          .os_error     = purged ? APP_ERROR_CANCELED_BY_STOP : APP_ERROR_NONE,
                                          .detail       = detail });
}

void app_trace_result(const app_command_result_t *result, app_trace_stage_t stage, uint32_t detail)
{
    app_trace_append((app_trace_entry_t){ .trace_id     = result->trace_id,
                                          .request_id   = result->request_id,
                                          .source       = result->source,
                                          .command_type = result->command_type,
                                          .stage        = stage,
                                          .error        = result->error,
                                          .os_error     = result->os_error,
                                          .detail       = detail });
}

void app_trace_outcome(const operation_outcome_t *outcome, app_trace_stage_t stage, uint32_t detail)
{
    app_trace_append((app_trace_entry_t){ .trace_id     = outcome->trace_id,
                                          .request_id   = outcome->request_id,
                                          .source       = outcome->source,
                                          .command_type = outcome->command_type,
                                          .stage        = stage,
                                          .error        = outcome->error,
                                          .os_error     = outcome->os_error,
                                          .detail       = detail });
}

void app_trace_snapshot(app_trace_bounds_t *bounds)
{
    if (!bounds)
        return;
    app_ipc_lock_enter(&trace_.lock);
    bounds->last_sequence  = trace_.sequence;
    bounds->overwritten    = trace_.sequence > APP_TRACE_CAPACITY ? trace_.sequence - APP_TRACE_CAPACITY : 0U;
    bounds->first_sequence = trace_.sequence ? bounds->overwritten + 1U : 0U;
    for (unsigned i = 0U; i < APP_ADMISSION_COUNT; ++i)
        bounds->admissions[i] = trace_.admissions[i];
    app_ipc_lock_exit(&trace_.lock);
}

bool app_trace_read(uint64_t sequence, app_trace_entry_t *entry)
{
    if (!sequence || !entry)
        return false;
    app_ipc_lock_enter(&trace_.lock);
    const app_trace_entry_t *slot  = &trace_.entries[(sequence - 1U) % APP_TRACE_CAPACITY];
    const bool               valid = slot->sequence == sequence;
    if (valid)
        *entry = *slot;
    app_ipc_lock_exit(&trace_.lock);
    return valid;
}
