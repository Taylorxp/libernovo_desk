/** @file app_task_table.h @brief 仅装配层可见的角色编号；驱动和服务只接收无角色编号的任务槽。 */
#pragma once

#include "app_task_manager.h"

typedef enum app_task_role {
    APP_TASK_FAST,
    APP_TASK_BACKGROUND,
    APP_TASK_MOTOR,
    APP_TASK_CONTROL,
    APP_TASK_TOF,
    APP_TASK_USB,
    APP_TASK_COUNT
} app_task_role_t;

/** @brief 唯一只读产品任务行；取得行引用并不会启动任务。 */
extern const app_task_descriptor_t app_task_table[APP_TASK_COUNT];
/** @brief 统一管理视图；生命周期状态仅由装配上下文访问。 */
extern const app_task_table_t app_tasks;

/** @brief 验证资源表并绑定接入执行端口，不创建任务。 @return 表无效为 APP_ERR_INVALID_ARG，端口冲突为 APP_ERR_INVALID_STATE。 */
app_status_t app_tasks_prepare(void);
/** @brief 只读复核四个核心任务运行槽；不宣称反馈新鲜或已完成实机验收。 */
bool app_tasks_core_workers_running(void);
/** @brief 打印真实任务与工作池资源诊断。 */
void app_tasks_print_diagnostics(void);
/** @brief 每次调用检查任务健康并输出首次超时。 */
void app_tasks_supervise(uint32_t now_ms);
void app_tasks_supervise_forever(void);
