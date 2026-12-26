/** @file od2_ble_advertising.h @brief 私有 Direct 广播资源，不拥有连接/解绑决策。 */
#pragma once
#include "host/ble_gap.h"

int od2_ble_adv_start(const char *device_name, ble_gap_event_fn *gap_event);
int od2_ble_adv_stop(void);
/** @brief Host 已停止后重置本代资源标记。 */
void od2_ble_adv_reset(void);
