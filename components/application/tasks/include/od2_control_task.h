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
/** @brief 关闭控制入口；执行循环继续结算在途写入。 */
void od2_control_request_stop(void);
/** @brief 仅在统一管理器确认执行入口退出或创建失败后清理资源。 */
void od2_control_release(void);
