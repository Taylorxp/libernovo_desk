/** @file app_task_table.c @brief 六项任务的唯一产品装配表：资源、阶段、分组、回收顺序及 owner 回调。 */
#include "app_task_table.h"

#include "app_control_task.h"
#include "app_io_tasks.h"
#include "app_log.h"
#include "app_task_owners.h"
#include "app_work_pool.h"

/* 每个任务的静态资源及生命周期在此展开，运行时不分配任务栈。 */
static struct {
    alignas(OSAL_STACK_ALIGNMENT) osal_stack_word_t app_fast[8192U / sizeof(osal_stack_word_t)];
    alignas(OSAL_STACK_ALIGNMENT) osal_stack_word_t app_bg[8192U / sizeof(osal_stack_word_t)];
    alignas(OSAL_STACK_ALIGNMENT) osal_stack_word_t m0603_link[4096U / sizeof(osal_stack_word_t)];
    alignas(OSAL_STACK_ALIGNMENT) osal_stack_word_t app_control[6144U / sizeof(osal_stack_word_t)];
    alignas(OSAL_STACK_ALIGNMENT) osal_stack_word_t tof_service[4096U / sizeof(osal_stack_word_t)];
    alignas(OSAL_STACK_ALIGNMENT) osal_stack_word_t usb_console[4096U / sizeof(osal_stack_word_t)];
} stacks_;

static osal_worker_state_t    states_[APP_TASK_COUNT];
static app_task_table_state_t lifecycle_;

const app_task_descriptor_t app_task_table[APP_TASK_COUNT] = {
    [APP_TASK_FAST]       = { .worker       = { .name                 = "app_fast",
                                                .entry                = app_work_pool_fast_run,
                                                .priority             = 5U,
                                                .stack_bytes          = sizeof(stacks_.app_fast),
                                                .stack                = stacks_.app_fast,
                                                .state                = &states_[APP_TASK_FAST],
                                                .period_ms            = 5U,
                                                .heartbeat_timeout_ms = 3000U },
                             .prepare      = app_task_owner_start_fast,
                             .request_stop = app_work_pool_request_stop,
                             .release      = NULL,
                             .report       = app_task_owner_report,
                             .can_stop     = app_work_pool_can_stop,
                             .id           = APP_TASK_FAST,
                             .group        = APP_TASK_GROUP_BACKGROUND,
                             .phase        = APP_TASK_PHASE_POOLS,
                             .stop_rank    = 0U },
    [APP_TASK_BACKGROUND] = { .worker       = { .name                 = "app_bg",
                                                .entry                = app_work_pool_slow_run,
                                                .priority             = 3U,
                                                .stack_bytes          = sizeof(stacks_.app_bg),
                                                .stack                = stacks_.app_bg,
                                                .state                = &states_[APP_TASK_BACKGROUND],
                                                .period_ms            = 10U,
                                                .heartbeat_timeout_ms = 0U },
                             .prepare      = app_task_owner_start_background,
                             .request_stop = app_work_pool_request_stop,
                             .release      = NULL,
                             .report       = app_task_owner_report,
                             .can_stop     = app_work_pool_can_stop,
                             .id           = APP_TASK_BACKGROUND,
                             .group        = APP_TASK_GROUP_BACKGROUND,
                             .phase        = APP_TASK_PHASE_POOLS,
                             .stop_rank    = 1U },
    [APP_TASK_MOTOR]      = { .worker       = { .name                 = "m0603_link",
                                                .entry                = app_motor_task_run,
                                                .priority             = 7U,
                                                .stack_bytes          = sizeof(stacks_.m0603_link),
                                                .stack                = stacks_.m0603_link,
                                                .state                = &states_[APP_TASK_MOTOR],
                                                .period_ms            = 10U,
                                                .heartbeat_timeout_ms = 3000U },
                             .prepare      = app_task_owner_start_motor,
                             .request_stop = app_task_owner_stop_motor,
                             .release      = app_task_owner_release_motor,
                             .report       = app_task_owner_report,
                             .can_stop     = NULL,
                             .id           = APP_TASK_MOTOR,
                             .group        = APP_TASK_GROUP_APPLICATION,
                             .phase        = APP_TASK_PHASE_MOTOR,
                             .stop_rank    = 2U },
    [APP_TASK_CONTROL]    = { .worker       = { .name                 = "app_control",
                                                .entry                = app_control_run,
                                                .priority             = 6U,
                                                .stack_bytes          = sizeof(stacks_.app_control),
                                                .stack                = stacks_.app_control,
                                                .state                = &states_[APP_TASK_CONTROL],
                                                .period_ms            = 10U,
                                                .heartbeat_timeout_ms = 3000U },
                             .prepare      = app_task_owner_start_control,
                             .request_stop = app_task_owner_stop_control,
                             .release      = app_task_owner_release_control,
                             .report       = app_task_owner_report,
                             .can_stop     = NULL,
                             .id           = APP_TASK_CONTROL,
                             .group        = APP_TASK_GROUP_APPLICATION,
                             .phase        = APP_TASK_PHASE_CONTROL,
                             .stop_rank    = 4U },
    [APP_TASK_TOF]        = { .worker       = { .name                 = "tof_service",
                                                .entry                = app_tof_task_run,
                                                .priority             = 4U,
                                                .stack_bytes          = sizeof(stacks_.tof_service),
                                                .stack                = stacks_.tof_service,
                                                .state                = &states_[APP_TASK_TOF],
                                                .period_ms            = 20U,
                                                .heartbeat_timeout_ms = 3000U },
                             .prepare      = app_task_owner_start_tof,
                             .request_stop = app_task_owner_stop_tof,
                             .release      = app_task_owner_release_tof,
                             .report       = app_task_owner_report,
                             .can_stop     = NULL,
                             .id           = APP_TASK_TOF,
                             .group        = APP_TASK_GROUP_APPLICATION,
                             .phase        = APP_TASK_PHASE_TOF,
                             .stop_rank    = 3U },
    [APP_TASK_USB]        = { .worker       = { .name                 = "usb_console",
                                                .entry                = app_usb_task_run,
                                                .priority             = 5U,
                                                .stack_bytes          = sizeof(stacks_.usb_console),
                                                .stack                = stacks_.usb_console,
                                                .state                = &states_[APP_TASK_USB],
                                                .period_ms            = 100U,
                                                .heartbeat_timeout_ms = 0U },
                             .prepare      = app_task_owner_start_usb,
                             .request_stop = app_task_owner_stop_usb,
                             .release      = app_task_owner_release_usb,
                             .report       = app_task_owner_report,
                             .can_stop     = NULL,
                             .id           = APP_TASK_USB,
                             .group        = APP_TASK_GROUP_APPLICATION,
                             .phase        = APP_TASK_PHASE_USB,
                             .stop_rank    = 5U },
};

const app_task_table_t app_tasks = { .rows              = app_task_table,
                                     .count             = APP_TASK_COUNT,
                                     .state             = &lifecycle_,
                                     .before_stop_group = app_task_owner_close_group };

app_status_t app_tasks_prepare(void)
{
    if (!app_task_table_validate(&app_tasks))
        return APP_ERR_INVALID_ARG;
    return app_work_pool_attach_access() ? APP_OK : APP_ERR_INVALID_STATE;
}

/** @brief 在所有启动阶段结束后复核核心任务实际运行槽，而不是只依据创建返回。 */
bool app_tasks_core_workers_running(void)
{
    static const app_task_role_t required[] = { APP_TASK_FAST, APP_TASK_BACKGROUND, APP_TASK_MOTOR, APP_TASK_CONTROL };
    for (size_t i = 0U; i < sizeof(required) / sizeof(required[0]); ++i) {
        osal_worker_health_t health;
        if (!osal_worker_read_health(&app_task_table[required[i]].worker, &health) || !health.running ||
            health.returned || health.expired)
            return false;
    }
    return true;
}

void app_tasks_supervise(uint32_t now_ms)
{
    const uint32_t faults = app_task_table_check_health(&app_tasks, now_ms);
    for (size_t i = 0U; i < app_tasks.count; ++i) {
        if (faults & (UINT32_C(1) << i))
            APP_LOGW("app_tasks", "Task heartbeat expired: %s", app_tasks.rows[i].worker.name);
    }
}
