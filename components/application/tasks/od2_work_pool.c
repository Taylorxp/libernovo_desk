/**
 * @file od2_work_pool.c
 * @brief 两个固定静态线程分别推进快速输入/直连与慢速 SDK 服务。耗时 SDK 调用不持调度锁。
 */
#include "od2_work_pool.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <limits.h>
enum {
    WORK_STACK_BYTES = 8192U,
    WORK_PRIORITY    = 3U,
    WORK_TICK_MS     = 10U,
    FAST_PRIORITY    = 5U,
    HAND_TICK_MS     = 10U,
    DIRECT_TICK_MS   = 5U
};
typedef struct {
    od2_work_step_t  step;
    bool             active, closing;
    uint32_t         last_ms;
    od2_work_stats_t stats;
} work_member_t;
static work_member_t members_[OD2_WORK_COUNT];
static StaticTask_t  worker_tcb_;
static StackType_t   worker_stack_[WORK_STACK_BYTES / sizeof(StackType_t)];
static TaskHandle_t  worker_;
static portMUX_TYPE  lock_ = portMUX_INITIALIZER_UNLOCKED;

static StaticTask_t fast_tcb_;
static StackType_t  fast_stack_[WORK_STACK_BYTES / sizeof(StackType_t)];
static TaskHandle_t fast_;

/** @brief 采样真正开始的到期成员；调度锁不跨业务步骤。 */
static void run_member(od2_work_slot_t id, uint32_t period)
{
    const int64_t  start_us = esp_timer_get_time();
    const uint32_t now_ms   = (uint32_t)(start_us / 1000);
    portENTER_CRITICAL(&lock_);
    work_member_t  *member = &members_[id];
    od2_work_step_t step   = member->step;
    if (step && member->stats.calls && now_ms - member->last_ms < period)
        step = NULL;
    member->active = step != NULL;
    portEXIT_CRITICAL(&lock_);
    if (!step)
        return;
    step(now_ms);
    const uint64_t elapsed = (uint64_t)(esp_timer_get_time() - start_us);
    portENTER_CRITICAL(&lock_);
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
    portEXIT_CRITICAL(&lock_);
}

/** @brief 唯一慢组线程：每轮之后最多等待一个轮询周期，通知仅用于提前唤醒。 */
static void work_task(void *unused)
{
    (void)unused;
    for (;;) {
        for (unsigned i = OD2_WORK_OTA; i <= OD2_WORK_PREFS; ++i)
            run_member((od2_work_slot_t)i, 0U);
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(WORK_TICK_MS));
    }
}

/** @brief 依据上一次实际开始而不是唤醒重置手控的 10ms 期限；过期只推进一次。 */
static uint32_t hand_wait(uint32_t now)
{
    portENTER_CRITICAL(&lock_);
    const work_member_t *hand = &members_[OD2_WORK_HAND];
    uint32_t             wait = DIRECT_TICK_MS;
    if (hand->step) {
        const uint32_t gap = now - hand->last_ms;
        if (!hand->stats.calls || gap >= HAND_TICK_MS)
            wait = 0;
        else if (HAND_TICK_MS - gap < wait)
            wait = HAND_TICK_MS - gap;
    }
    portEXIT_CRITICAL(&lock_);
    return wait;
}

/** @brief 手控先行；BLE 唤醒不加速手控采样，同一毫秒内也不重复运行 BLE。 */
static void fast_task(void *unused)
{
    (void)unused;
    for (;;) {
        run_member(OD2_WORK_HAND, HAND_TICK_MS);
        run_member(OD2_WORK_DIRECT, 1U);
        const uint32_t wait = hand_wait((uint32_t)(esp_timer_get_time() / 1000));
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(wait));
    }
}

bool od2_work_pool_fast_start(void)
{
    if (!fast_)
        fast_ = xTaskCreateStatic(
            fast_task, "od2_fast", WORK_STACK_BYTES / sizeof(StackType_t), NULL, FAST_PRIORITY, fast_stack_,
            &fast_tcb_);
    return fast_ != NULL;
}

void od2_work_pool_fast_kick(void)
{
    if (fast_)
        xTaskNotifyGive(fast_);
}

/* 组合根在任何 worker 客户端启动前且只在单一上下文中调用。 */
bool od2_work_pool_start(void)
{
    if (worker_ == NULL) {
        worker_ = xTaskCreateStatic(
            work_task, "od2_bg", WORK_STACK_BYTES / sizeof(StackType_t), NULL, WORK_PRIORITY, worker_stack_,
            &worker_tcb_);
    }
    return worker_ != NULL;
}

void od2_work_pool_kick(void)
{
    if (worker_ != NULL) {
        xTaskNotifyGive(worker_);
    }
}

bool od2_work_pool_bind(od2_work_slot_t id, od2_work_step_t step)
{
    if ((unsigned)id >= OD2_WORK_COUNT || step == NULL || !(id >= OD2_WORK_HAND ? fast_ : worker_)) {
        return false;
    }
    portENTER_CRITICAL(&lock_);
    work_member_t *member = &members_[id];
    const bool     ok     = !member->closing && !member->active && member->step == NULL;
    if (ok) {
        *member = (work_member_t){ .step = step };
    }
    portEXIT_CRITICAL(&lock_);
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
    if ((unsigned)id >= OD2_WORK_COUNT || !(id >= OD2_WORK_HAND ? fast_ : worker_)) {
        return;
    }
    configASSERT(xTaskGetCurrentTaskHandle() != (id >= OD2_WORK_HAND ? fast_ : worker_));
    portENTER_CRITICAL(&lock_);
    work_member_t *member = &members_[id];
    member->closing       = true;
    member->step          = NULL;
    bool active           = member->active;
    portEXIT_CRITICAL(&lock_);
    while (active) {
        vTaskDelay(1);
        portENTER_CRITICAL(&lock_);
        active = member->active;
        portEXIT_CRITICAL(&lock_);
    }
    portENTER_CRITICAL(&lock_);
    member->closing = false;
    portEXIT_CRITICAL(&lock_);
}

void od2_work_pool_statistics(od2_work_slot_t id, od2_work_stats_t *out)
{
    if ((unsigned)id < OD2_WORK_COUNT && out != NULL) {
        portENTER_CRITICAL(&lock_);
        *out = members_[id].stats;
        portEXIT_CRITICAL(&lock_);
    }
}

uint32_t od2_work_pool_stack_free(void)
{
    return worker_ != NULL ? (uint32_t)uxTaskGetStackHighWaterMark(worker_) : 0U;
}

uint32_t od2_work_pool_fast_stack_free(void)
{
    return fast_ != NULL ? (uint32_t)uxTaskGetStackHighWaterMark(fast_) : 0U;
}
