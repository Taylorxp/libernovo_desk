/** @file od2_motor_task.c @brief 独立 P7 M0603 通信调度、资源观测和唤醒。 */
#include "od2_io_tasks.h"

#include "app_log.h"
#include "od2_task_table.h"
#include "od2_tray_device.h"

static const char *TAG = "m0603_link";

static osal_critical_t         stats_lock_ = OSAL_CRITICAL_INITIALIZER;
static od2_motor_cycle_stats_t cycle_;

static uint32_t saturate_u32(uint64_t value)
{
    return value > UINT32_MAX ? UINT32_MAX : (uint32_t)value;
}

void od2_motor_task_statistics(od2_motor_cycle_stats_t *out)
{
    if (!out)
        return;
    osal_critical_enter(&stats_lock_);
    *out = cycle_;
    osal_critical_exit(&stats_lock_);
}

/** 仅单写者记录成功完成的一步；锁内不调用时钟、日志或设备。 */
static void record_cycle(uint64_t gap_us, uint64_t step_us, uint32_t period_ms)
{
    const uint64_t period_us = (uint64_t)period_ms * 1000U;
    const uint64_t missed    = period_us && gap_us >= 2U * period_us ? gap_us / period_us - 1U : 0U;
    osal_critical_enter(&stats_lock_);
    if (cycle_.steps != UINT32_MAX)
        ++cycle_.steps;
    if (gap_us > cycle_.max_gap_us)
        cycle_.max_gap_us = saturate_u32(gap_us);
    if (step_us > cycle_.max_step_us)
        cycle_.max_step_us = saturate_u32(step_us);
    cycle_.missed_intervals = saturate_u32((uint64_t)cycle_.missed_intervals + missed);
    osal_critical_exit(&stats_lock_);
}

void od2_motor_task_wake(void)
{
    osal_worker_kick(&od2_task_table[OD2_TASK_MOTOR].worker);
}

void od2_motor_task_run(void *context)
{
    const osal_worker_t *worker           = context;
    uint32_t             last_resource_ms = 0U;
    int64_t              previous_start   = 0;
    bool                 first            = true;
    osal_critical_enter(&stats_lock_);
    cycle_ = (od2_motor_cycle_stats_t){ 0 };
    osal_critical_exit(&stats_lock_);
    for (;;) {
        const int64_t start = osal_now_us();
        if (!od2_tray_device_step())
            break;
        const int64_t end = osal_now_us();
        record_cycle(first ? 0U : (uint64_t)(start - previous_start), (uint64_t)(end - start), worker->period_ms);
        first                 = false;
        previous_start        = start;
        const uint32_t now_ms = (uint32_t)(end / 1000);
        /* 新增快照和邮箱字段后保留内部堆与通信任务栈余量证据。 */
        if (last_resource_ms == 0U || now_ms - last_resource_ms >= 30000U) {
            last_resource_ms = now_ms;
            APP_LOGD(
                TAG, "Resource heap=%lu min_heap=%lu stack_hwm=%u",
                (unsigned long)osal_heap_free_bytes(OSAL_HEAP_INTERNAL),
                (unsigned long)osal_heap_minimum_bytes(OSAL_HEAP_INTERNAL),
                (unsigned)osal_task_stack_high_water_mark(NULL));
        }
        osal_worker_heartbeat(worker);
        (void)osal_task_notify_take(true, osal_ticks_from_ms(worker->period_ms));
    }
}
