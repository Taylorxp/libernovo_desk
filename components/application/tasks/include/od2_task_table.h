/** @file od2_task_table.h @brief 仅装配层可见的角色编号；驱动和服务只接收无角色编号的任务槽。 */
#pragma once

#include "od2_task_manager.h"

typedef enum od2_task_role {
    OD2_TASK_FAST,
    OD2_TASK_BACKGROUND,
    OD2_TASK_MOTOR,
    OD2_TASK_CONTROL,
    OD2_TASK_TOF,
    OD2_TASK_USB,
    OD2_TASK_COUNT
} od2_task_role_t;

/** @brief 唯一只读产品任务行；取得行引用并不会启动任务。 */
extern const od2_task_descriptor_t od2_task_table[OD2_TASK_COUNT];
/** @brief 统一管理视图；生命周期状态仅由装配上下文访问。 */
extern const od2_task_table_t od2_tasks;

/** @brief 由任务域装配接入执行端口并验证资源表。 */
bool od2_tasks_init(void);
/** @brief 打印真实任务与工作池资源诊断。 */
void od2_tasks_print_diagnostics(void);
/** @brief 每次调用检查任务健康并输出首次超时。 */
void od2_tasks_supervise(uint32_t now_ms);
void od2_tasks_supervise_forever(void);
