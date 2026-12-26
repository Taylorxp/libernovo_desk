/** @file od2_task_table.c @brief 六项任务的唯一产品装配表：资源、阶段、分组、回收顺序及 owner 回调。 */
#include "od2_task_table.h"

#include "app_log.h"
#include "od2_control_task.h"
#include "od2_io_tasks.h"
#include "od2_task_owners.h"
#include "od2_work_pool.h"

/* 每个任务的静态资源及生命周期在此展开，运行时不分配任务栈。 */
static struct {
    alignas(OSAL_STACK_ALIGNMENT) osal_stack_word_t od2_fast[8192U / sizeof(osal_stack_word_t)];
    alignas(OSAL_STACK_ALIGNMENT) osal_stack_word_t od2_bg[8192U / sizeof(osal_stack_word_t)];
    alignas(OSAL_STACK_ALIGNMENT) osal_stack_word_t m0603_link[4096U / sizeof(osal_stack_word_t)];
    alignas(OSAL_STACK_ALIGNMENT) osal_stack_word_t od2_control[6144U / sizeof(osal_stack_word_t)];
    alignas(OSAL_STACK_ALIGNMENT) osal_stack_word_t tof_service[4096U / sizeof(osal_stack_word_t)];
    alignas(OSAL_STACK_ALIGNMENT) osal_stack_word_t usb_console[4096U / sizeof(osal_stack_word_t)];
} stacks_;

static osal_worker_state_t    states_[OD2_TASK_COUNT];
static od2_task_table_state_t lifecycle_;

const od2_task_descriptor_t od2_task_table[OD2_TASK_COUNT] = {
    [OD2_TASK_FAST]       = { .worker       = { .name                 = "od2_fast",
                                                .entry                = od2_work_pool_fast_run,
                                                .priority             = 5U,
                                                .stack_bytes          = sizeof(stacks_.od2_fast),
                                                .stack                = stacks_.od2_fast,
                                                .state                = &states_[OD2_TASK_FAST],
                                                .period_ms            = 5U,
                                                .heartbeat_timeout_ms = 3000U },
                             .prepare      = od2_task_owner_start_fast,
                             .request_stop = od2_work_pool_request_stop,
                             .release      = NULL,
                             .report       = od2_task_owner_report,
                             .can_stop     = od2_work_pool_can_stop,
                             .id           = OD2_TASK_FAST,
                             .group        = OD2_TASK_GROUP_BACKGROUND,
                             .phase        = OD2_TASK_PHASE_POOLS,
                             .stop_rank    = 0U },
    [OD2_TASK_BACKGROUND] = { .worker       = { .name                 = "od2_bg",
                                                .entry                = od2_work_pool_slow_run,
                                                .priority             = 3U,
                                                .stack_bytes          = sizeof(stacks_.od2_bg),
                                                .stack                = stacks_.od2_bg,
                                                .state                = &states_[OD2_TASK_BACKGROUND],
                                                .period_ms            = 10U,
                                                .heartbeat_timeout_ms = 0U },
                             .prepare      = od2_task_owner_start_background,
                             .request_stop = od2_work_pool_request_stop,
                             .release      = NULL,
                             .report       = od2_task_owner_report,
                             .can_stop     = od2_work_pool_can_stop,
                             .id           = OD2_TASK_BACKGROUND,
                             .group        = OD2_TASK_GROUP_BACKGROUND,
                             .phase        = OD2_TASK_PHASE_POOLS,
                             .stop_rank    = 1U },
    [OD2_TASK_MOTOR]      = { .worker       = { .name                 = "m0603_link",
                                                .entry                = od2_motor_task_run,
                                                .priority             = 7U,
                                                .stack_bytes          = sizeof(stacks_.m0603_link),
                                                .stack                = stacks_.m0603_link,
                                                .state                = &states_[OD2_TASK_MOTOR],
                                                .period_ms            = 10U,
                                                .heartbeat_timeout_ms = 3000U },
                             .prepare      = od2_task_owner_start_motor,
                             .request_stop = od2_task_owner_stop_motor,
                             .release      = od2_task_owner_release_motor,
                             .report       = od2_task_owner_report,
                             .can_stop     = NULL,
                             .id           = OD2_TASK_MOTOR,
                             .group        = OD2_TASK_GROUP_APPLICATION,
                             .phase        = OD2_TASK_PHASE_MOTOR,
                             .stop_rank    = 2U },
    [OD2_TASK_CONTROL]    = { .worker       = { .name                 = "od2_control",
                                                .entry                = od2_control_run,
                                                .priority             = 6U,
                                                .stack_bytes          = sizeof(stacks_.od2_control),
                                                .stack                = stacks_.od2_control,
                                                .state                = &states_[OD2_TASK_CONTROL],
                                                .period_ms            = 10U,
                                                .heartbeat_timeout_ms = 3000U },
                             .prepare      = od2_task_owner_start_control,
                             .request_stop = od2_task_owner_stop_control,
                             .release      = od2_task_owner_release_control,
                             .report       = od2_task_owner_report,
                             .can_stop     = NULL,
                             .id           = OD2_TASK_CONTROL,
                             .group        = OD2_TASK_GROUP_APPLICATION,
                             .phase        = OD2_TASK_PHASE_CONTROL,
                             .stop_rank    = 4U },
    [OD2_TASK_TOF]        = { .worker       = { .name                 = "tof_service",
                                                .entry                = od2_tof_task_run,
                                                .priority             = 4U,
                                                .stack_bytes          = sizeof(stacks_.tof_service),
                                                .stack                = stacks_.tof_service,
                                                .state                = &states_[OD2_TASK_TOF],
                                                .period_ms            = 20U,
                                                .heartbeat_timeout_ms = 3000U },
                             .prepare      = od2_task_owner_start_tof,
                             .request_stop = od2_task_owner_stop_tof,
                             .release      = od2_task_owner_release_tof,
                             .report       = od2_task_owner_report,
                             .can_stop     = NULL,
                             .id           = OD2_TASK_TOF,
                             .group        = OD2_TASK_GROUP_APPLICATION,
                             .phase        = OD2_TASK_PHASE_TOF,
                             .stop_rank    = 3U },
    [OD2_TASK_USB]        = { .worker       = { .name                 = "usb_console",
                                                .entry                = od2_usb_task_run,
                                                .priority             = 5U,
                                                .stack_bytes          = sizeof(stacks_.usb_console),
                                                .stack                = stacks_.usb_console,
                                                .state                = &states_[OD2_TASK_USB],
                                                .period_ms            = 100U,
                                                .heartbeat_timeout_ms = 0U },
                             .prepare      = od2_task_owner_start_usb,
                             .request_stop = od2_task_owner_stop_usb,
                             .release      = od2_task_owner_release_usb,
                             .report       = od2_task_owner_report,
                             .can_stop     = NULL,
                             .id           = OD2_TASK_USB,
                             .group        = OD2_TASK_GROUP_APPLICATION,
                             .phase        = OD2_TASK_PHASE_USB,
                             .stop_rank    = 5U },
};

const od2_task_table_t od2_tasks = { .rows              = od2_task_table,
                                     .count             = OD2_TASK_COUNT,
                                     .state             = &lifecycle_,
                                     .before_stop_group = od2_task_owner_close_group };

bool od2_tasks_init(void)
{
    return od2_task_table_validate(&od2_tasks) && od2_work_pool_attach_access();
}

void od2_tasks_supervise(uint32_t now_ms)
{
    const uint32_t faults = od2_task_table_check_health(&od2_tasks, now_ms);
    for (size_t i = 0U; i < od2_tasks.count; ++i) {
        if (faults & (UINT32_C(1) << i))
            APP_LOGW("od2_tasks", "Task heartbeat expired: %s", od2_tasks.rows[i].worker.name);
    }
}
