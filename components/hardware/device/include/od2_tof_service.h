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

od2_status_t od2_tof_service_prepare(void);
/** @brief 单次测距采样并发布值，关闭时返回 false。 */
bool od2_tof_service_step(void);
void od2_tof_service_request_stop(void);
/** @brief 仅在统一管理器确认执行入口退出或创建失败后清理资源。 */
void od2_tof_service_release(void);
bool od2_tof_service_get_status(od2_tof_status_t *status);
