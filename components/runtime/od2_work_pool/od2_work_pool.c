/**
 * @file od2_work_pool.c
 * @brief 一个常驻静态工作线程轮转已绑定的慢服务。耗时 SDK 调用不持调度锁。
 */
#include "od2_work_pool.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <limits.h>
enum {
    WORK_STACK_BYTES = 8192U,
    WORK_PRIORITY    = 3U,
    WORK_TICK_MS     = 10U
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

/** @brief 每轮按固定顺序调用每个已绑定成员一次；耗时步骤会推迟后续成员，不提供硬时限。 */
static void run_round(void)
{
    for (unsigned i = 0; i < OD2_WORK_COUNT; i++) {
        portENTER_CRITICAL(&lock_);
        work_member_t  *member = &members_[i];
        od2_work_step_t step   = member->step;
        member->active         = step != NULL;
        portEXIT_CRITICAL(&lock_);
        if (step == NULL) {
            continue;
        }
        const int64_t  start_us = esp_timer_get_time();
        const uint32_t now_ms   = (uint32_t)(start_us / 1000);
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
}

/** @brief 唯一后台线程：每轮之后最多等待一个轮询周期，通知仅用于提前唤醒。 */
static void work_task(void *unused)
{
    (void)unused;
    for (;;) {
        run_round();
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(WORK_TICK_MS));
    }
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
    if ((unsigned)id >= OD2_WORK_COUNT || step == NULL || worker_ == NULL) {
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
        od2_work_pool_kick();
    }
    return ok;
}

void od2_work_pool_unbind(od2_work_slot_t id)
{
    if ((unsigned)id >= OD2_WORK_COUNT || worker_ == NULL) {
        return;
    }
    configASSERT(xTaskGetCurrentTaskHandle() != worker_);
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
