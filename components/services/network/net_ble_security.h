/** @file net_ble_security.h @brief NimBLE 配对、加密恢复和 bond 存储资源的唯一操作边界。 */
#pragma once
#include "host/ble_gap.h"
void net_ble_security_start(uint16_t connection);
void net_ble_security_recover(uint16_t connection);
int  net_ble_security_clear_bonds(void);
int  net_ble_security_repeat_pairing(const struct ble_gap_repeat_pairing *pairing);
