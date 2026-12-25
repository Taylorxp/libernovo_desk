/**
 * @file od2_supervisor.h
 * @brief 声明组件初始化和故障状态跟踪。
 */
#ifndef OD2_SUPERVISOR_H
#define OD2_SUPERVISOR_H

#include <stdbool.h>

#include "od2_contracts.h"
#include "od2_status.h"

void od2_supervisor_record(od2_component_t component, od2_status_t error);
bool od2_supervisor_snapshot(od2_system_snapshot_t *snapshot);
bool od2_supervisor_component_ready(od2_component_t component);

#endif /* !OD2_SUPERVISOR_H */
