/** @file od2_tof_task.c @brief 固定 TOF 采样任务周期和健康记录。 */
#include "od2_io_tasks.h"

#include "od2_tof_service.h"
#include "osal_worker.h"

void od2_tof_task_run(void *context)
{
    const osal_worker_t *worker = context;
    while (od2_tof_service_step()) {
        osal_worker_heartbeat(worker);
        osal_delay_ticks(osal_ticks_from_ms(worker->period_ms));
    }
}
