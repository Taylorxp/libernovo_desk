/**
 * @file od2_work_pool.c
 * @brief 两个固定静态线程分别推进快速输入/直连与慢速 SDK 服务。耗时 SDK 调用不持调度锁。
 */
#include "od2_work_pool.h"
#include "osal_worker.h"
#include <assert.h>
#include <limits.h>
#include <stdatomic.h>
enum {
    HAND_TICK_MS = 10U
};
typedef struct work_member {
    od2_work_step_t  step;
    bool             active, closing;
    uint32_t         last_ms;
    od2_work_stats_t stats;
} work_member_t;
typedef enum work_lane_id {
    WORK_LANE_SLOW,
    WORK_LANE_FAST,
    WORK_LANE_COUNT
} work_lane_id_t;

typedef struct work_lane {
    const osal_worker_t *worker; /**< 仅装配生命周期绑定，之后保持地址稳定。 */
    atomic_bool          live;   /**< 进入回收时关闭成员入场并让执行循环自然退出。 */
} work_lane_t;

static work_member_t   members_[OD2_WORK_COUNT];
static work_lane_t     lanes_[WORK_LANE_COUNT];
static osal_critical_t lock_ = OSAL_CRITICAL_INITIALIZER;

/** @brief 固定成员的执行组。 @param id 合法成员编号。 @return 组状态。 */
static work_lane_t *member_lane(od2_work_slot_t id)
{
    return &lanes_[id >= OD2_WORK_HAND ? WORK_LANE_FAST : WORK_LANE_SLOW];
}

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
    while (atomic_load(&lanes_[WORK_LANE_SLOW].live)) {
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
    while (atomic_load(&lanes_[WORK_LANE_FAST].live)) {
        run_member(OD2_WORK_HAND, HAND_TICK_MS);
        run_member(OD2_WORK_DIRECT, 1U);
        osal_worker_heartbeat(worker);
        const uint32_t wait = hand_wait((uint32_t)(osal_now_us() / 1000), worker->period_ms);
        (void)osal_task_notify_take(true, osal_ticks_from_ms(wait));
    }
}

/** @brief 装配上下文准备并启动同一静态执行器。 @param lane 组状态。 @param worker 表中资源行。 @param entry 预期入口。 @return 启动成功。 */
static bool start_lane(work_lane_t *lane, const osal_worker_t *worker, osal_task_entry_t entry)
{
    if (!worker || (lane->worker && lane->worker != worker) || worker->entry != entry)
        return false;
    if (!lane->worker)
        lane->worker = worker;
    atomic_store(&lane->live, true);
    if (!osal_worker_start(worker, entry)) {
        atomic_store(&lane->live, false);
        return false;
    }
    return true;
}

/** @copydoc od2_work_pool_fast_start */
bool od2_work_pool_fast_start(const osal_worker_t *worker)
{
    return start_lane(&lanes_[WORK_LANE_FAST], worker, od2_work_pool_fast_run);
}

void od2_work_pool_fast_kick(void)
{
    osal_worker_kick(lanes_[WORK_LANE_FAST].worker);
}

/** @copydoc od2_work_pool_start */
bool od2_work_pool_start(const osal_worker_t *worker)
{
    return start_lane(&lanes_[WORK_LANE_SLOW], worker, od2_work_pool_slow_run);
}

void od2_work_pool_kick(void)
{
    osal_worker_kick(lanes_[WORK_LANE_SLOW].worker);
}

/** @brief 由固定行查找执行组。 @param worker 产品表的任务行。 @return 匹配的组或空。 */
static work_lane_t *find_lane(const osal_worker_t *worker)
{
    if (!worker)
        return NULL;
    for (unsigned i = 0U; i < WORK_LANE_COUNT; ++i) {
        if (lanes_[i].worker == worker)
            return &lanes_[i];
    }
    return NULL;
}

/** @brief 检查组的业务成员均被解绑且不在途。 @param lane 组状态；调用者持调度锁。 @return 可回收。 */
static bool lane_empty(const work_lane_t *lane)
{
    for (unsigned i = 0U; i < OD2_WORK_COUNT; ++i) {
        if (member_lane((od2_work_slot_t)i) == lane && (members_[i].step || members_[i].active || members_[i].closing))
            return false;
    }
    return true;
}

/** @copydoc od2_work_pool_can_stop */
bool od2_work_pool_can_stop(const osal_worker_t *worker)
{
    const work_lane_t *lane = find_lane(worker);
    if (!lane || osal_worker_is_current(worker))
        return false;
    osal_critical_enter(&lock_);
    const bool empty = lane_empty(lane);
    osal_critical_exit(&lock_);
    return empty;
}

/** @copydoc od2_work_pool_stop */
bool od2_work_pool_stop(const osal_worker_t *worker)
{
    work_lane_t *lane = find_lane(worker);
    if (!lane || osal_worker_is_current(worker))
        return false;
    osal_critical_enter(&lock_);
    const bool empty = lane_empty(lane);
    if (empty)
        atomic_store(&lane->live, false); /* 与 bind 共用调度锁关闭入场。 */
    osal_critical_exit(&lock_);
    if (!empty)
        return false;
    osal_worker_kick(worker);
    osal_worker_join(worker);
    return !osal_worker_running(worker);
}

bool od2_work_pool_bind(od2_work_slot_t id, od2_work_step_t step)
{
    if ((unsigned)id >= OD2_WORK_COUNT || step == NULL || !osal_worker_running(member_lane(id)->worker)) {
        return false;
    }
    osal_critical_enter(&lock_);
    work_member_t *member = &members_[id];
    const bool ok = atomic_load(&member_lane(id)->live) && !member->closing && !member->active && member->step == NULL;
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
    if ((unsigned)id >= OD2_WORK_COUNT || !osal_worker_running(member_lane(id)->worker)) {
        return;
    }
    assert(!osal_worker_is_current(member_lane(id)->worker));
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
    return osal_worker_stack_free(lanes_[WORK_LANE_SLOW].worker);
}

uint32_t od2_work_pool_fast_stack_free(void)
{
    return osal_worker_stack_free(lanes_[WORK_LANE_FAST].worker);
}
