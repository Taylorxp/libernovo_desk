/** @file app_task_diagnostics.c @brief 只读任务和共享池诊断，使用实际静态表。 */
#include "app_control_task.h"
#include "app_io_tasks.h"
#include "app_task_table.h"
#include "app_work_pool.h"

#include <stdio.h>

/** @brief 输出单行任务资源与本代心跳诊断，保留原有资源输出字段。 @param descriptor 静态任务描述行。 */
static void print_task_status(const app_task_descriptor_t *descriptor)
{
    const osal_worker_t *row            = &descriptor->worker;
    uint32_t             free_bytes     = 0U;
    const bool           handle_present = osal_worker_measure(row, &free_bytes);
    osal_worker_health_t health;
    const bool           health_valid = osal_worker_read_health(row, &health);
    printf(
        "task.%s: running=%u priority=%u stack_bytes=%lu stack_free_bytes=%lu handle_present=%u health_valid=%u\r\n",
        row->name, (unsigned)(health_valid && health.running), (unsigned)row->priority, (unsigned long)row->stack_bytes,
        (unsigned long)free_bytes, (unsigned)handle_present, (unsigned)health_valid);
    printf(
        "task.%s.manager: id=%u group=%u phase=%u stop_rank=%u\r\n", row->name, (unsigned)descriptor->id,
        (unsigned)descriptor->group, (unsigned)descriptor->phase, (unsigned)descriptor->stop_rank);
    if (health_valid) {
        printf(
            "task.%s.health: period_ms=%lu timeout_ms=%lu seen=%u last_ms=%lu expired=%u returned=%u\r\n", row->name,
            (unsigned long)row->period_ms, (unsigned long)row->heartbeat_timeout_ms, (unsigned)health.seen,
            (unsigned long)health.last_heartbeat_ms, (unsigned)health.expired, (unsigned)health.returned);
    }
}

void app_tasks_print_diagnostics(void)
{
    for (unsigned i = 0U; i < APP_WORK_COUNT; i++) {
        const app_work_member_spec_t *spec = app_work_pool_member_spec((app_work_slot_t)i);
        app_work_stats_t              member;
        app_work_pool_statistics((app_work_slot_t)i, &member);
        printf(
            "%s.%s: calls=%lu max_step_us=%lu max_gap_ms=%lu budget_us=%lu overruns=%lu enabled=%u active=%u "
            "closing=%u",
            spec->lane_name, spec->name, (unsigned long)member.calls, (unsigned long)member.max_step_us,
            (unsigned long)member.max_gap_ms, (unsigned long)spec->budget_us, (unsigned long)member.overruns,
            member.enabled, member.active, member.closing);
        const uint32_t now_ms = osal_now_ms();
        if (member.active)
            printf(" active_age_ms=%lu", (unsigned long)(now_ms - member.active_started_ms));
        else
            printf(" active_age_ms=unavailable");
        if (member.calls)
            printf(" last_start_age_ms=%lu", (unsigned long)(now_ms - member.last_start_ms));
        else
            printf(" last_start_age_ms=unavailable");
        printf("\r\n");
    }
    app_control_cycle_stats_t cycle;
    app_control_cycle_statistics(&cycle);
    printf(
        "control.cycle: cycles=%lu max_gap_ms=%lu max_lateness_ms=%lu max_step_us=%lu missed=%lu overruns=%lu "
        "quota_hits=%lu\r\n",
        (unsigned long)cycle.cycles, (unsigned long)cycle.max_gap_ms, (unsigned long)cycle.max_lateness_ms,
        (unsigned long)cycle.max_step_us, (unsigned long)cycle.missed_releases, (unsigned long)cycle.overruns,
        (unsigned long)cycle.quota_hits);
    app_motor_cycle_stats_t motor;
    app_motor_task_statistics(&motor);
    printf(
        "m0603_link.cycle: steps=%lu max_gap_us=%lu max_step_us=%lu missed_intervals=%lu\r\n",
        (unsigned long)motor.steps, (unsigned long)motor.max_gap_us, (unsigned long)motor.max_step_us,
        (unsigned long)motor.missed_intervals);
    for (size_t i = 0; i < app_tasks.count; ++i)
        print_task_status(&app_tasks.rows[i]);
    printf("app_fast.stack_free_bytes=%lu\r\n", (unsigned long)app_work_pool_fast_stack_free());
    printf("app_bg.stack_free_bytes=%lu\r\n", (unsigned long)app_work_pool_stack_free());
}

void app_tasks_supervise_forever(void)
{
    for (;;) {
        app_tasks_supervise((uint32_t)(osal_now_us() / 1000));
        osal_delay_ticks(osal_ticks_from_ms(1000U));
    }
}
