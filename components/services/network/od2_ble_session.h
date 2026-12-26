/** @file od2_ble_session.h @brief Direct 连接身份、订阅与不可混用的连接代次。 */
#pragma once
#include <stdbool.h>
#include <stdint.h>
uint32_t od2_ble_session_generation(void);
uint32_t od2_ble_session_advance(uint16_t connection);
uint16_t od2_ble_session_connection(void);
bool     od2_ble_session_subscribed(void);
/** @brief 只接受当前连接的订阅更新，旧连接不能改变新连接。 */
bool od2_ble_session_set_subscription(uint16_t connection, bool enabled);
/** @brief 在同一锁中验证代次并取得连接；SDK 调用必须在锁外。 */
uint16_t od2_ble_session_claim_connection(uint32_t generation);
