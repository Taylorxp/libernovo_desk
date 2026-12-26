/**
 * @file od2_control_task.h
 * @brief 控制任务生命周期，只由组合根使用。
 */
#pragma once

#include "od2_device_ports.h"

struct osal_worker;

/** @brief 按原顺序准备 Control，注入实际压力设备，不创建线程。 */
od2_status_t od2_control_task_prepare(const struct osal_worker *worker, od2_pressure_read_t pressure_read);
/** @brief 任务表执行入口。 */
void od2_control_run(void *context);
/** @brief 预先关闭业务入场和自动运动许可，不回收任务。 */
void od2_control_close_ingress(void);
/** @brief 关闭控制入口；执行循环继续结算在途写入。 */
void od2_control_request_stop(void);
/** @brief 仅在统一管理器确认执行入口退出或创建失败后清理资源。 */
void od2_control_release(void);

/** @brief 当前启动代的周期诊断；由 Control 单写者发布快照。 */
typedef struct od2_control_cycle_stats {
    uint32_t cycles, max_gap_ms, max_lateness_ms, max_step_us, missed_releases, overruns, quota_hits;
} od2_control_cycle_stats_t;
/** @brief 读取控制周期统计的线程安全副本。 */
void od2_control_cycle_statistics(od2_control_cycle_stats_t *stats);
