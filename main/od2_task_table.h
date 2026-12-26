/** @file od2_task_table.h @brief 仅装配层可见的角色编号；驱动和服务只接收无角色编号的任务槽。 */
#pragma once

#include "osal_worker.h"

typedef enum od2_task_role {
    OD2_TASK_FAST,
    OD2_TASK_BACKGROUND,
    OD2_TASK_MOTOR,
    OD2_TASK_CONTROL,
    OD2_TASK_TOF,
    OD2_TASK_USB,
    OD2_TASK_COUNT
} od2_task_role_t;

/** @brief 只读任务表；取得行引用并不会启动任务。 */
extern const osal_worker_t od2_task_table[OD2_TASK_COUNT];
