/** @file od2_control_schedule.h @brief 无 RTOS 依赖的 Control 周期与普通消息配额。 */
#pragma once
#include "od2_control_task.h"

enum {
    OD2_CONTROL_INPUT_QUOTA = 4U
};
typedef struct od2_control_schedule {
    od2_control_cycle_stats_t stats;
    uint32_t                  next_ms, period_ms, last_ms, quota;
} od2_control_schedule_t;

/** @brief 设置首个立即到期的周期。 */
void od2_control_schedule_init(od2_control_schedule_t *schedule, uint32_t now_ms, uint32_t period_ms);
/** @brief 距离下一释放的毫秒数；到期或逾期为零。 */
uint32_t od2_control_schedule_wait(const od2_control_schedule_t *schedule, uint32_t now_ms);
/** @brief 记录实际释放及周期耗时；跳过已错过的释放，不补跑。 */
void od2_control_schedule_cycle(od2_control_schedule_t *schedule, uint32_t start_ms, uint32_t elapsed_us);
/** @brief 消耗一个消息配额；普通消息处理不得越过此限额。 */
void od2_control_schedule_consume(od2_control_schedule_t *schedule);
