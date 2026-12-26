/** @file od2_task_table.c @brief 六项任务的唯一产品装配表：资源、阶段、分组、回收顺序及 owner 回调。 */
#include "od2_task_table.h"

#include "app_log.h"
#include "od2_console.h"
#include "od2_control_task.h"
#include "od2_m0603_link.h"
#include "od2_task_owners.h"
#include "od2_tof_service.h"
#include "od2_work_pool.h"

/* 按启动顺序排列。回收顺序独立：Control 必须先于 TOF 和电机回收。 */
#define OD2_TASKS(X)                                                                                                  \
    X(FAST, od2_fast, od2_work_pool_fast_run, 5U, 8192U, 5U, 3000U, BACKGROUND, POOLS, 0U, od2_task_owner_start_fast, \
      od2_work_pool_request_stop, NULL, od2_work_pool_can_stop)                                                       \
    X(BACKGROUND, od2_bg, od2_work_pool_slow_run, 3U, 8192U, 10U, 0U, BACKGROUND, POOLS, 1U,                          \
      od2_task_owner_start_background, od2_work_pool_request_stop, NULL, od2_work_pool_can_stop)                      \
    X(MOTOR, m0603_link, od2_m0603_link_run, 7U, 4096U, 10U, 3000U, APPLICATION, MOTOR, 2U,                           \
      od2_task_owner_start_motor, od2_task_owner_stop_motor, od2_task_owner_release_motor, NULL)                      \
    X(CONTROL, od2_control, od2_control_run, 6U, 6144U, 10U, 3000U, APPLICATION, CONTROL, 4U,                         \
      od2_task_owner_start_control, od2_task_owner_stop_control, od2_task_owner_release_control, NULL)                \
    X(TOF, tof_service, od2_tof_service_run, 4U, 4096U, 20U, 3000U, APPLICATION, TOF, 3U, od2_task_owner_start_tof,   \
      od2_task_owner_stop_tof, od2_task_owner_release_tof, NULL)                                                      \
    X(USB, usb_console, od2_console_run, 5U, 4096U, 100U, 0U, APPLICATION, USB, 5U, od2_task_owner_start_usb,         \
      od2_task_owner_stop_usb, od2_task_owner_release_usb, NULL)

#define STACK(                                                                                                     \
    role, task_name, run_fn, prio, bytes, period, timeout, grp, ph, rank, start_fn, stop_fn, release_fn, check_fn) \
    alignas(OSAL_STACK_ALIGNMENT) osal_stack_word_t task_name[(bytes) / sizeof(osal_stack_word_t)];
static struct {
    OD2_TASKS(STACK)
} stacks_;
#undef STACK

#define CHECK_SIZE(                                                                                                \
    role, task_name, run_fn, prio, bytes, period, timeout, grp, ph, rank, start_fn, stop_fn, release_fn, check_fn) \
    _Static_assert(                                                                                                \
        sizeof(stacks_.task_name) == (bytes) && (bytes) % OSAL_STACK_ALIGNMENT == 0, "invalid task stack budget");
OD2_TASKS(CHECK_SIZE)
#undef CHECK_SIZE

static osal_worker_state_t    states_[OD2_TASK_COUNT];
static od2_task_table_state_t lifecycle_;

#define ROW(                                                                                                       \
    role, task_name, run_fn, prio, bytes, period, timeout, grp, ph, rank, start_fn, stop_fn, release_fn, check_fn) \
    [OD2_TASK_##role] = {                                                                                          \
        .worker       = { .name                 = #task_name,                                                      \
                         .entry                = run_fn,                                                          \
                         .priority             = prio,                                                            \
                         .stack_bytes          = bytes,                                                           \
                         .stack                = stacks_.task_name,                                               \
                         .state                = &states_[OD2_TASK_##role],                                       \
                         .period_ms            = period,                                                          \
                         .heartbeat_timeout_ms = timeout },                                                       \
        .prepare      = start_fn,                                                                                  \
        .request_stop = stop_fn,                                                                                   \
        .release      = release_fn,                                                                                \
        .report       = od2_task_owner_report,                                                                     \
        .can_stop     = check_fn,                                                                                  \
        .id           = OD2_TASK_##role,                                                                           \
        .group        = OD2_TASK_GROUP_##grp,                                                                      \
        .phase        = OD2_TASK_PHASE_##ph,                                                                       \
        .stop_rank    = rank                                                                                       \
    },
const od2_task_descriptor_t od2_task_table[OD2_TASK_COUNT] = { OD2_TASKS(ROW) };
#undef ROW
#undef OD2_TASKS

const od2_task_table_t od2_tasks = { .rows = od2_task_table, .count = OD2_TASK_COUNT, .state = &lifecycle_ };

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
