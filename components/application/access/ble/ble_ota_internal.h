/**
 * @file ble_ota_internal.h
 * @brief BLE 直连 OTA 内部接口。
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "app_status.h"
#include "desk_ble_message.h"

app_status_t ble_ota_begin(const desk_ble_message_t *message, uint32_t *result);
app_status_t ble_ota_chunk(const desk_ble_message_t *message, uint32_t *result);
app_status_t ble_ota_finish(const desk_ble_message_t *message, uint32_t *result);
void         ble_ota_reset(void);
bool         ble_ota_active(void);
/** @brief 后台空闲轮次处理被 Control 作废的活跃许可。 */
void ble_ota_poll(void);
void ble_ota_confirm_running(void);
