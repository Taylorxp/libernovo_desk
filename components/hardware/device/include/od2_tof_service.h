/**
 * @file od2_tof_service.h
 * @brief 声明三槽 TOF 周期采样服务。
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>

#include "od2_observation.h"
#include "od2_state_model.h"
#include "od2_status.h"

struct osal_worker;

od2_status_t od2_tof_service_prepare(const struct osal_worker *worker);
/** @brief 产品任务表的执行入口。 @param context 当前只读 osal_worker_t 任务行；只能由调度器调用。 */
void od2_tof_service_run(void *context);
void od2_tof_service_request_stop(void);
/** @brief 仅在统一管理器确认执行入口退出或创建失败后清理资源。 */
void od2_tof_service_release(void);
bool od2_tof_service_get_status(od2_tof_status_t *status);
