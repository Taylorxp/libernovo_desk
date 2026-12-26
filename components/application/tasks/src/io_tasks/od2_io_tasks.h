/** @file od2_io_tasks.h @brief Tasks 内部三个 I/O 执行入口。 */
#pragma once

#include <stdint.h>

void od2_motor_task_run(void *context);
void od2_motor_task_wake(void);
void od2_tof_task_run(void *context);
void od2_usb_task_run(void *context);

/** 本次任务生命周期的实测数据；通知可提前唤醒，相对等待不产生绝对释放截止时间。 */
typedef struct od2_motor_cycle_stats {
    uint32_t steps;            /**< 已返回 true 的设备推进次数。 */
    uint32_t max_gap_us;       /**< 相邻推进起点最大间隔，不计首次或跨代间隔。 */
    uint32_t max_step_us;      /**< 单次设备推进最大耗时，不含休眠和资源日志。 */
    uint32_t missed_intervals; /**< 间隔内超过一个标称周期的完整额外周期数之和。 */
} od2_motor_cycle_stats_t;

/** @brief 复制诊断快照；不会唤醒任务。 @param[out] out 目标快照。 */
void od2_motor_task_statistics(od2_motor_cycle_stats_t *out);
