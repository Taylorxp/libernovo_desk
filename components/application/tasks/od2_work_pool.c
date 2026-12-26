/**
 * @file od2_work_pool.c
 * @brief 两个固定静态线程分别推进快速输入/直连与慢速 SDK 服务。耗时 SDK 调用不持调度锁。
 */
#include "od2_work_pool.h"
#include "osal_worker.h"
#include <assert.h>
#include <limits.h>
enum {
    HAND_TICK_MS = 10U
};
typedef struct work_member {
    od2_work_step_t  step;
    bool             active, closing;
    uint32_t         last_ms;
    od2_work_stats_t stats;
} work_member_t;
static work_member_t        members_[OD2_WORK_COUNT];
static const osal_worker_t *worker_;
static osal_critical_t      lock_ = OSAL_CRITICAL_INITIALIZER;

static const osal_worker_t *fast_;

/** @brief 采样真正开始的到期成员；调度锁不跨业务步骤。 */
static void run_member(od2_work_slot_t id, uint32_t period)
{
    const int64_t  start_us = osal_now_us();
    const uint32_t now_ms   = (uint32_t)(start_us / 1000);
    osal_critical_enter(&lock_);
    work_member_t  *member = &members_[id];
    od2_work_step_t step   = member->step;
    if (step && member->stats.calls && now_ms - member->last_ms < period)
        step = NULL;
    member->active = step != NULL;
    osal_critical_exit(&lock_);
    if (!step)
        return;
    step(now_ms);
    const uint64_t elapsed = (uint64_t)(osal_now_us() - start_us);
    osal_critical_enter(&lock_);
    const uint32_t gap = now_ms - member->last_ms;
    if (member->stats.calls && gap > member->stats.max_gap_ms) {
        member->stats.max_gap_ms = gap;
    }
    if (elapsed > member->stats.max_step_us) {
        member->stats.max_step_us = elapsed > UINT32_MAX ? UINT32_MAX : (uint32_t)elapsed;
    }
    member->last_ms = now_ms;
    member->stats.calls++;
    member->active = false;
    osal_critical_exit(&lock_);
}

/** @brief 唯一慢组线程：每轮之后最多等待一个轮询周期，通知仅用于提前唤醒。 */
void od2_work_pool_slow_run(void *context)
{
    const osal_worker_t *worker = context;
    for (;;) {
        for (unsigned i = OD2_WORK_OTA; i <= OD2_WORK_PREFS; ++i)
            run_member((od2_work_slot_t)i, 0U);
        osal_worker_heartbeat(worker);
        (void)osal_task_notify_take(true, osal_ticks_from_ms(worker->period_ms));
    }
}

/** @brief 依据上一次实际开始而不是唤醒重置手控的 10ms 期限；过期只推进一次。 */
static uint32_t hand_wait(uint32_t now, uint32_t idle_wait_ms)
{
    osal_critical_enter(&lock_);
    const work_member_t *hand = &members_[OD2_WORK_HAND];
    uint32_t             wait = idle_wait_ms;
    if (hand->step) {
        const uint32_t gap = now - hand->last_ms;
        if (!hand->stats.calls || gap >= HAND_TICK_MS)
            wait = 0;
        else if (HAND_TICK_MS - gap < wait)
            wait = HAND_TICK_MS - gap;
    }
    osal_critical_exit(&lock_);
    return wait;
}

/** @brief 手控先行；BLE 唤醒不加速手控采样，同一毫秒内也不重复运行 BLE。 */
void od2_work_pool_fast_run(void *context)
{
    const osal_worker_t *worker = context;
    for (;;) {
        run_member(OD2_WORK_HAND, HAND_TICK_MS);
        run_member(OD2_WORK_DIRECT, 1U);
        osal_worker_heartbeat(worker);
        const uint32_t wait = hand_wait((uint32_t)(osal_now_us() / 1000), worker->period_ms);
        (void)osal_task_notify_take(true, osal_ticks_from_ms(wait));
    }
}

bool od2_work_pool_fast_start(const osal_worker_t *worker)
{
    if (!worker || (fast_ && fast_ != worker) || worker->entry != od2_work_pool_fast_run)
        return false;
    if (!fast_)
        fast_ = worker;
    return osal_worker_start(worker, od2_work_pool_fast_run);
}

void od2_work_pool_fast_kick(void)
{
    osal_worker_kick(fast_);
}

/* 组合根在任何 worker 客户端启动前且只在单一上下文中调用。 */
bool od2_work_pool_start(const osal_worker_t *worker)
{
    if (!worker || (worker_ && worker_ != worker) || worker->entry != od2_work_pool_slow_run)
        return false;
    if (!worker_)
        worker_ = worker;
    return osal_worker_start(worker, od2_work_pool_slow_run);
}

void od2_work_pool_kick(void)
{
    osal_worker_kick(worker_);
}

bool od2_work_pool_bind(od2_work_slot_t id, od2_work_step_t step)
{
    if ((unsigned)id >= OD2_WORK_COUNT || step == NULL || !osal_worker_running(id >= OD2_WORK_HAND ? fast_ : worker_)) {
        return false;
    }
    osal_critical_enter(&lock_);
    work_member_t *member = &members_[id];
    const bool     ok     = !member->closing && !member->active && member->step == NULL;
    if (ok) {
        *member = (work_member_t){ .step = step };
    }
    osal_critical_exit(&lock_);
    if (ok) {
        if (id >= OD2_WORK_HAND)
            od2_work_pool_fast_kick();
        else
            od2_work_pool_kick();
    }
    return ok;
}

void od2_work_pool_unbind(od2_work_slot_t id)
{
    if ((unsigned)id >= OD2_WORK_COUNT || !osal_worker_running(id >= OD2_WORK_HAND ? fast_ : worker_)) {
        return;
    }
    assert(!osal_worker_is_current(id >= OD2_WORK_HAND ? fast_ : worker_));
    osal_critical_enter(&lock_);
    work_member_t *member = &members_[id];
    member->closing       = true;
    member->step          = NULL;
    bool active           = member->active;
    osal_critical_exit(&lock_);
    while (active) {
        osal_delay_ticks(1);
        osal_critical_enter(&lock_);
        active = member->active;
        osal_critical_exit(&lock_);
    }
    osal_critical_enter(&lock_);
    member->closing = false;
    osal_critical_exit(&lock_);
}

void od2_work_pool_statistics(od2_work_slot_t id, od2_work_stats_t *out)
{
    if ((unsigned)id < OD2_WORK_COUNT && out != NULL) {
        osal_critical_enter(&lock_);
        *out = members_[id].stats;
        osal_critical_exit(&lock_);
    }
}

uint32_t od2_work_pool_stack_free(void)
{
    return osal_worker_stack_free(worker_);
}

uint32_t od2_work_pool_fast_stack_free(void)
{
    return osal_worker_stack_free(fast_);
}
