/** @file app_task_manager.c @brief 统一阶段协调、分组停止和健康遍历，不持有业务资源。 */
#include "app_task_manager.h"

#include <string.h>

/** @brief 验证单行必填属性和栈范围。 @param row 静态行。 @param count 总行数。 @return 完整有效。 */
static bool row_valid(const app_task_descriptor_t *row, size_t count)
{
    const osal_worker_t *worker = &row->worker;
    const uintptr_t      base   = (uintptr_t)worker->stack;
    return row->prepare && row->request_stop && row->id < count && row->stop_rank < count &&
           row->group < APP_TASK_GROUP_COUNT && row->phase < APP_TASK_PHASE_COUNT && worker->name && worker->name[0] &&
           worker->entry && worker->stack && worker->state && worker->stack_bytes && worker->period_ms &&
           worker->heartbeat_timeout_ms < UINT32_C(0x80000000) &&
           (!worker->heartbeat_timeout_ms || worker->heartbeat_timeout_ms >= worker->period_ms) &&
           worker->stack_bytes % OSAL_STACK_ALIGNMENT == 0U && base % OSAL_STACK_ALIGNMENT == 0U &&
           base <= UINTPTR_MAX - worker->stack_bytes;
}

/** @brief 验证两行不共享栈、运行态或回收序号。 @param a 静态行。 @param b 静态行。 @return 独立。 */
static bool rows_independent(const app_task_descriptor_t *a, const app_task_descriptor_t *b)
{
    const uintptr_t left  = (uintptr_t)a->worker.stack;
    const uintptr_t right = (uintptr_t)b->worker.stack;
    return a->worker.state != b->worker.state && a->stop_rank != b->stop_rank &&
           strcmp(a->worker.name, b->worker.name) != 0 &&
           (left + a->worker.stack_bytes <= right || right + b->worker.stack_bytes <= left);
}

/** @copydoc app_task_table_validate */
bool app_task_table_validate(const app_task_table_t *table)
{
    if (!table || !table->rows || !table->state || !table->count || table->count > 32U)
        return false;
    uint32_t phases = 0U;
    for (size_t i = 0U; i < table->count; ++i) {
        const app_task_descriptor_t *row = &table->rows[i];
        if (!row_valid(row, table->count) || row->id != i || (i != 0U && row->phase < table->rows[i - 1U].phase))
            return false;
        phases |= UINT32_C(1) << row->phase;
        for (size_t j = 0U; j < i; ++j) {
            if (!rows_independent(row, &table->rows[j]))
                return false;
        }
    }
    return phases == (UINT32_C(1) << APP_TASK_PHASE_COUNT) - 1U;
}

/** @copydoc app_task_row_start */
app_status_t app_task_row_start(const app_task_descriptor_t *row)
{
    if (!row || !row->prepare || !row->request_stop)
        return APP_ERR_INVALID_ARG;
    if (osal_worker_running(&row->worker))
        return APP_OK;
    const app_status_t result = row->prepare(&row->worker);
    if (result != APP_OK)
        return result;
    if (osal_worker_start(&row->worker, row->worker.entry))
        return APP_OK;
    /* 未创建工作者：仍需关闭入口，释放已准备的设备/静态业务资源。 */
    if (row->request_stop(&row->worker) && row->release)
        row->release(&row->worker);
    return APP_ERR_NO_MEM;
}

/** @copydoc app_task_row_stop */
bool app_task_row_stop(const app_task_descriptor_t *row)
{
    if (!row || !row->request_stop || osal_worker_is_current(&row->worker))
        return false;
    if (!osal_worker_running(&row->worker))
        return true;
    if (!row->request_stop(&row->worker))
        return false;
    osal_worker_join(&row->worker);
    if (osal_worker_running(&row->worker))
        return false;
    if (row->release)
        row->release(&row->worker);
    return true;
}

/** @copydoc app_task_table_start_phase */
bool app_task_table_start_phase(const app_task_table_t *table, app_task_phase_t phase)
{
    if (!app_task_table_validate(table) || (unsigned)phase >= APP_TASK_PHASE_COUNT)
        return false;
    const uint32_t bit = UINT32_C(1) << phase;
    if ((table->state->attempted_phases & (bit - 1U)) != bit - 1U)
        return false;
    bool success = true;
    for (size_t i = 0U; i < table->count; ++i) {
        const app_task_descriptor_t *row = &table->rows[i];
        if (row->phase != phase)
            continue;
        if (!osal_worker_running(&row->worker)) {
            const app_status_t result = app_task_row_start(row);
            if (row->report)
                row->report(&row->worker, result);
            if (result != APP_OK) {
                success = false;
                continue;
            }
        }
        osal_worker_health_t health;
        if (!osal_worker_read_health(&row->worker, &health) || !health.running)
            success = false; /* 已返回但尚未回收的槽不能报告启动成功或复用。 */
    }
    table->state->attempted_phases |= bit;
    return success;
}

/** @brief 检查本组是否允许回收。 @param table 固定任务表。 @param group 待停止组。 @return 预检通过。 */
static bool group_can_stop(const app_task_table_t *table, app_task_group_t group)
{
    for (size_t i = 0U; i < table->count; ++i) {
        const app_task_descriptor_t *row = &table->rows[i];
        if (!osal_worker_running(&row->worker))
            continue;
        if (group == APP_TASK_GROUP_BACKGROUND && row->group == APP_TASK_GROUP_APPLICATION)
            return false;
        if (osal_worker_is_current(&row->worker))
            return false; /* 特别禁止在慢池内等待依赖该池的 Control 退出。 */
        if (row->group == group && row->can_stop && !row->can_stop(&row->worker))
            return false;
    }
    return true;
}

/** @copydoc app_task_table_stop_group */
bool app_task_table_stop_group(const app_task_table_t *table, app_task_group_t group)
{
    if (!app_task_table_validate(table) || (unsigned)group >= APP_TASK_GROUP_COUNT || !group_can_stop(table, group))
        return false;
    if (table->before_stop_group)
        table->before_stop_group(group);
    for (size_t rank = table->count; rank > 0U; --rank) {
        for (size_t i = 0U; i < table->count; ++i) {
            const app_task_descriptor_t *row = &table->rows[i];
            if (row->group == group && row->stop_rank == rank - 1U && osal_worker_running(&row->worker)) {
                if (!app_task_row_stop(row))
                    return false; /* 发生非预期拒绝时保留余下依赖，允许回收调用者处理后重试。 */
                break;
            }
        }
    }
    if (group == APP_TASK_GROUP_BACKGROUND)
        table->state->attempted_phases = 0U; /* 全部执行资源退出；下一次装配从第一阶段开始。 */
    else
        table->state->attempted_phases &= UINT32_C(1) << APP_TASK_PHASE_POOLS;
    return true;
}

/** @copydoc app_task_table_check_health */
uint32_t app_task_table_check_health(const app_task_table_t *table, uint32_t now_ms)
{
    if (!table || !table->rows || table->count > 32U)
        return 0U;
    uint32_t faults = 0U;
    for (size_t i = 0U; i < table->count; ++i) {
        if (osal_worker_check_health(&table->rows[i].worker, now_ms))
            faults |= UINT32_C(1) << i;
    }
    return faults;
}
