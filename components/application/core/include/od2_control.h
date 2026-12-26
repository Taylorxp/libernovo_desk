/**
 * @file od2_control.h
 * @brief 声明统一控制服务。
 */
#pragma once

#include <stdbool.h>

#include "od2_contracts.h"
#include "od2_device_ports.h"
#include "od2_status.h"

struct osal_worker;

od2_status_t od2_control_start(const struct osal_worker *worker, od2_pressure_read_t pressure_read);
/** @brief 产品任务表的执行入口。 @param context 当前只读 osal_worker_t 任务行；只能由调度器调用。 */
void od2_control_run(void *context);
void od2_control_stop(void);
bool od2_control_snapshot(od2_control_snapshot_t *snapshot);
bool od2_control_get_hand_gear_save(uint8_t *gear, uint32_t *sequence);
