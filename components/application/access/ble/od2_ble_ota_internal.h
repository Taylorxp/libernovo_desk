/**
 * @file od2_ble_ota_internal.h
 * @brief BLE 直连 OTA 内部接口。
 */
#ifndef OD2_BLE_OTA_INTERNAL_H
#define OD2_BLE_OTA_INTERNAL_H

#include <stdbool.h>
#include <stdint.h>

#include "desk_ble_message.h"
#include "od2_status.h"

od2_status_t od2_ble_ota_begin(const desk_ble_message_t *message, uint32_t *result);
od2_status_t od2_ble_ota_chunk(const desk_ble_message_t *message, uint32_t *result);
od2_status_t od2_ble_ota_finish(const desk_ble_message_t *message, uint32_t *result);
void         od2_ble_ota_reset(void);
bool         od2_ble_ota_active(void);
void         od2_ble_ota_confirm_running(void);

#endif /* !OD2_BLE_OTA_INTERNAL_H */
