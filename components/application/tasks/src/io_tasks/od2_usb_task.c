/** @file od2_usb_task.c @brief 单一 USB/D2 执行入口，文本会话状态在本任务栈上。 */
#include "od2_io_tasks.h"

#include "od2_console.h"
#include "osal_worker.h"

void od2_usb_task_run(void *context)
{
    const osal_worker_t  *worker = context;
    od2_console_session_t session;
    od2_console_begin(&session);
    while (od2_console_running()) {
        osal_worker_heartbeat(worker);
        od2_console_step(&session, worker->period_ms);
    }
    od2_console_end();
}
