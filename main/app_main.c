/** @file app_main.c @brief 固件入口；仅启动产品并进入任务监督。 */
#include "app_startup.h"
#include "app_task_table.h"

/** @brief 启动终止时退出；正常或降级启动后继续监督已有任务。 */
void app_main(void)
{
    if (!app_startup_start())
        return;

    app_tasks_supervise_forever();
}
