/** @file od2_task_table.c @brief 六项自建任务的唯一资源表；静态分配不等于上电同时启动。 */
#include "od2_task_table.h"

#include "od2_console.h"
#include "od2_control.h"
#include "od2_m0603_link.h"
#include "od2_tof_service.h"
#include "od2_work_pool.h"

#define OD2_TASKS(X)                                                  \
    X(FAST, od2_fast, od2_work_pool_fast_run, 5U, 8192U, 5U, 3000U)   \
    X(BACKGROUND, od2_bg, od2_work_pool_slow_run, 3U, 8192U, 10U, 0U) \
    X(MOTOR, m0603_link, od2_m0603_link_run, 7U, 4096U, 10U, 3000U)   \
    X(CONTROL, od2_control, od2_control_run, 6U, 6144U, 10U, 3000U)   \
    X(TOF, tof_service, od2_tof_service_run, 4U, 4096U, 20U, 3000U)   \
    X(USB, usb_console, od2_console_run, 5U, 4096U, 100U, 0U)

#define STACK(role, name, run, priority, bytes, period, timeout) \
    alignas(OSAL_STACK_ALIGNMENT) osal_stack_word_t name[(bytes) / sizeof(osal_stack_word_t)];
static struct {
    OD2_TASKS(STACK)
} stacks_;
#undef STACK

#define CHECK_SIZE(role, name, run, priority, bytes, period, timeout) \
    _Static_assert(sizeof(stacks_.name) == (bytes) && (bytes) % OSAL_STACK_ALIGNMENT == 0, "invalid task stack budget");
OD2_TASKS(CHECK_SIZE)
#undef CHECK_SIZE

static osal_worker_state_t states_[OD2_TASK_COUNT];
#define ROW(role, name, run, priority, bytes, period, timeout) \
    [OD2_TASK_##role] = { #name, run, priority, bytes, stacks_.name, &states_[OD2_TASK_##role], period, timeout },
const osal_worker_t od2_task_table[OD2_TASK_COUNT] = { OD2_TASKS(ROW) };
#undef ROW
#undef OD2_TASKS
