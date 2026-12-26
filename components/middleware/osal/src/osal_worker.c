/**
 * @file osal_worker.c
 * @brief 通用静态任务生命周期管理，不依赖产品角色或具体 SDK。
 */
#include "osal_worker.h"

#include <assert.h>

static osal_critical_t lock_ = OSAL_CRITICAL_INITIALIZER;

/** @brief 借用已发布句柄。 @param worker 静态描述。 @return 已计数的句柄，关闭中或无效时为空；锁内不调用后端。 */
static osal_task_handle_t borrow(const osal_worker_t *worker)
{
    if (!worker || !worker->state)
        return NULL;
    osal_critical_enter(&lock_);
    osal_worker_state_t *state  = worker->state;
    osal_task_handle_t   handle = state->changing ? NULL : state->handle;
    if (handle)
        ++state->readers;
    osal_critical_exit(&lock_);
    return handle;
}

/** @brief 归还一次成功借用。 @param worker 先前借用的任务槽。 */
static void release(const osal_worker_t *worker)
{
    osal_critical_enter(&lock_);
    --worker->state->readers;
    osal_critical_exit(&lock_);
}

/** @brief 唯一 RTOS 入口；只有本行执行循环真正返回才确认退出，随后永久自挂起。 @param context 产品持有的静态行。 */
static void worker_entry(void *context)
{
    const osal_worker_t *worker = context;
    worker->entry((void *)worker);
    osal_critical_enter(&lock_);
    worker->state->returned = true;
    osal_critical_exit(&lock_);
    osal_task_suspend(NULL);
}

/** @copydoc osal_worker_start */
bool osal_worker_start(const osal_worker_t *worker, osal_task_entry_t expected)
{
    if (!worker || !worker->name || !expected || worker->entry != expected || !worker->state || !worker->stack ||
        !worker->stack_bytes || !worker->period_ms || worker->stack_bytes % sizeof(osal_stack_word_t))
        return false;
    osal_worker_state_t *state  = worker->state;
    const uint32_t       now_ms = (uint32_t)(osal_now_us() / 1000);
    osal_critical_enter(&lock_);
    if (state->changing || state->handle) {
        const bool running = !state->changing && state->handle;
        osal_critical_exit(&lock_);
        return running;
    }
    state->returned          = false;
    state->last_heartbeat_ms = now_ms;
    state->heartbeat_seen    = false;
    state->heartbeat_expired = false;
    state->changing          = true;
    osal_critical_exit(&lock_);
    const osal_task_config_t config = { .entry            = worker_entry,
                                        .parameter        = (void *)worker,
                                        .name             = worker->name,
                                        .priority         = worker->priority,
                                        .stack_size_bytes = worker->stack_bytes,
                                        .stack_buffer     = worker->stack,
                                        .task_storage     = &state->storage };
    const osal_task_handle_t handle = osal_task_create_static(&config);
    osal_critical_enter(&lock_);
    state->handle   = handle;
    state->changing = false;
    osal_critical_exit(&lock_);
    return handle != NULL;
}

/** @copydoc osal_worker_heartbeat */
void osal_worker_heartbeat(const osal_worker_t *worker)
{
    if (!worker || !worker->state)
        return;
    const uint32_t now_ms = (uint32_t)(osal_now_us() / 1000);
    osal_critical_enter(&lock_);
    osal_worker_state_t *state = worker->state;
    /* 高优先级任务可能在创建者发布句柄前已经推进首轮。 */
    if (!state->returned && (state->handle || state->changing)) {
        state->last_heartbeat_ms = now_ms;
        state->heartbeat_seen    = true;
    }
    osal_critical_exit(&lock_);
}

/** @copydoc osal_worker_check_health */
bool osal_worker_check_health(const osal_worker_t *worker, uint32_t now_ms)
{
    if (!worker || !worker->state || !worker->heartbeat_timeout_ms)
        return false;
    osal_critical_enter(&lock_);
    osal_worker_state_t *state      = worker->state;
    const uint32_t       elapsed_ms = now_ms - state->last_heartbeat_ms;
    const bool           overdue =
        state->returned || (elapsed_ms < UINT32_C(0x80000000) && elapsed_ms > worker->heartbeat_timeout_ms);
    const bool expired = state->handle && !state->changing && !state->heartbeat_expired && overdue;
    if (expired)
        state->heartbeat_expired = true;
    osal_critical_exit(&lock_);
    return expired;
}

/** @copydoc osal_worker_read_health */
bool osal_worker_read_health(const osal_worker_t *worker, osal_worker_health_t *health)
{
    if (!worker || !worker->state || !health)
        return false;
    osal_critical_enter(&lock_);
    const osal_worker_state_t *state = worker->state;
    *health                          = (osal_worker_health_t){
                                 .last_heartbeat_ms = state->last_heartbeat_ms,
                                 .running           = state->handle && !state->changing && !state->returned,
                                 .returned          = state->returned,
                                 .seen              = state->heartbeat_seen,
                                 .expired           = state->heartbeat_expired,
    };
    osal_critical_exit(&lock_);
    return true;
}

/** @copydoc osal_worker_running */
bool osal_worker_running(const osal_worker_t *worker)
{
    if (!borrow(worker))
        return false;
    release(worker);
    return true;
}

/** @copydoc osal_worker_is_current */
bool osal_worker_is_current(const osal_worker_t *worker)
{
    const osal_task_handle_t h = borrow(worker);
    if (!h)
        return false;
    const bool result = h == osal_task_current();
    release(worker);
    return result;
}

/** @copydoc osal_worker_kick */
void osal_worker_kick(const osal_worker_t *worker)
{
    const osal_task_handle_t h = borrow(worker);
    if (h) {
        osal_task_notify_give(h);
        release(worker);
    }
}

/** @copydoc osal_worker_measure */
bool osal_worker_measure(const osal_worker_t *worker, uint32_t *free_bytes)
{
    if (!free_bytes)
        return false;
    const osal_task_handle_t h = borrow(worker);
    *free_bytes                = h ? osal_task_stack_high_water_mark(h) : 0U;
    if (h)
        release(worker);
    return h != NULL;
}

/** @copydoc osal_worker_stack_free */
uint32_t osal_worker_stack_free(const osal_worker_t *worker)
{
    uint32_t bytes;
    (void)osal_worker_measure(worker, &bytes);
    return bytes;
}

/** @copydoc osal_worker_join */
void osal_worker_join(const osal_worker_t *worker)
{
    if (!worker || !worker->state)
        return;
    osal_worker_state_t *state = worker->state;
    osal_critical_enter(&lock_);
    const osal_task_handle_t h = state->handle;
    if (!h || state->changing) {
        osal_critical_exit(&lock_);
        return;
    }
    state->changing = true;
    osal_critical_exit(&lock_);
    assert(h != osal_task_current());
    for (;;) {
        osal_critical_enter(&lock_);
        const bool quiescent = state->returned && state->readers == 0U;
        osal_critical_exit(&lock_);
        if (quiescent && osal_task_is_suspended(h))
            break;
        osal_delay_ticks(1U);
    }
    osal_task_delete(h);
    osal_critical_enter(&lock_);
    state->handle   = NULL;
    state->changing = false;
    osal_critical_exit(&lock_);
}
