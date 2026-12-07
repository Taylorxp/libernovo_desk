/**
 * @file od2_control.h
 * @brief 声明统一控制服务。
 */
#ifndef OD2_CONTROL_H
#define OD2_CONTROL_H

#include <stdbool.h>

#include "esp_err.h"
#include "od2_contracts.h"

esp_err_t od2_control_start(void);
void od2_control_stop(void);
bool od2_control_snapshot(od2_control_snapshot_t *snapshot);

#endif /* OD2_CONTROL_H */
