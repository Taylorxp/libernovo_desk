/** @file od2_control_schedule.c @brief 绝对周期、跳过逾期释放、有限命令配额与统计。 */
#include "od2_control_schedule.h"

void od2_control_schedule_init(od2_control_schedule_t *schedule, uint32_t now_ms, uint32_t period_ms)
{
    *schedule = (od2_control_schedule_t){ .next_ms = now_ms, .period_ms = period_ms };
}

uint32_t od2_control_schedule_wait(const od2_control_schedule_t *schedule, uint32_t now_ms)
{
    const int32_t remaining = (int32_t)(schedule->next_ms - now_ms);
    return remaining > 0 ? (uint32_t)remaining : 0U;
}

void od2_control_schedule_cycle(od2_control_schedule_t *schedule, uint32_t start_ms, uint32_t elapsed_us)
{
    od2_control_cycle_stats_t *stats = &schedule->stats;
    const uint32_t             late  = start_ms - schedule->next_ms;
    const uint32_t             gap   = start_ms - schedule->last_ms;
    if (stats->cycles && gap > stats->max_gap_ms)
        stats->max_gap_ms = gap;
    if (late > stats->max_lateness_ms)
        stats->max_lateness_ms = late;
    if (elapsed_us > stats->max_step_us)
        stats->max_step_us = elapsed_us;
    if ((uint64_t)elapsed_us >= (uint64_t)schedule->period_ms * 1000U)
        ++stats->overruns;
    const uint32_t skipped = late / schedule->period_ms;
    stats->missed_releases += skipped;
    schedule->next_ms += (skipped + 1U) * schedule->period_ms;
    /* 当本次周期跨越后续释放时，跳过所有已经过去的时刻。 */
    const uint32_t end_ms = start_ms + elapsed_us / 1000U;
    if ((int32_t)(end_ms - schedule->next_ms) >= 0) {
        const uint32_t missed = (end_ms - schedule->next_ms) / schedule->period_ms + 1U;
        stats->missed_releases += missed;
        schedule->next_ms += missed * schedule->period_ms;
    }
    ++stats->cycles;
    schedule->last_ms = start_ms;
    schedule->quota   = OD2_CONTROL_INPUT_QUOTA;
}

void od2_control_schedule_consume(od2_control_schedule_t *schedule)
{
    if (schedule->quota && --schedule->quota == 0U)
        ++schedule->stats.quota_hits;
}
