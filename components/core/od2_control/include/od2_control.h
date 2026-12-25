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
bool od2_control_get_hand_gear_save(uint8_t *gear, uint32_t *sequence);

/** 记录手控器童锁状态，供 BLE 和串口状态读取。 */
void od2_control_set_hand_child_lock(bool locked);

#endif /* OD2_CONTROL_H */
