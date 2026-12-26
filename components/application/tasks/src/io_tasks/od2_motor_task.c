/** @file od2_motor_task.c @brief 独立 P7 M0603 通信调度、资源观测和唤醒。 */
#include "od2_io_tasks.h"

#include "app_log.h"
#include "od2_task_table.h"
#include "od2_tray_device.h"

static const char *TAG = "m0603_link";

void od2_motor_task_wake(void)
{
    osal_worker_kick(&od2_task_table[OD2_TASK_MOTOR].worker);
}

void od2_motor_task_run(void *context)
{
    const osal_worker_t *worker           = context;
    uint32_t             last_resource_ms = 0U;
    while (od2_tray_device_step()) {
        const uint32_t now_ms = (uint32_t)(osal_now_us() / 1000);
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
