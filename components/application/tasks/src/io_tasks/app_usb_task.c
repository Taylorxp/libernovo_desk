/** @file app_usb_task.c @brief 单一 USB/D2 执行入口，文本会话状态在本任务栈上。 */
#include "app_io_tasks.h"

#include "app_console.h"
#include "osal_worker.h"

void app_usb_task_run(void *context)
{
    const osal_worker_t  *worker = context;
    app_console_session_t session;
    app_console_begin(&session);
    while (app_console_running()) {
        osal_worker_heartbeat(worker);
        app_console_step(&session, worker->period_ms);
    }
    app_console_end();
}
