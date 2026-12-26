/**
 * @file od2_control_task.h
 * @brief 控制任务生命周期，只由组合根使用。
 */
#pragma once

#include "od2_device_ports.h"

struct osal_worker;

/** @brief 按原顺序启动控制任务，注入实际压力设备。 */
od2_status_t od2_control_start(const struct osal_worker *worker, od2_pressure_read_t pressure_read);
/** @brief 任务表执行入口。 */
void od2_control_run(void *context);
/** @brief 关闭入口、结算在途写入、等待退出，再清理业务。 */
void od2_control_stop(void);
