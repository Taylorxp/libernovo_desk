/**
 * @file od2_app_stored.h
 * @brief 声明应用参数持久化接口。
 */
#ifndef OD2_APP_STORED_H
#define OD2_APP_STORED_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "od2_contracts.h"

typedef struct od2_app_stored {
    uint16_t gear_height_mm[OD2_GEAR_COUNT];
    uint16_t gear_keyboard_tenth_mm[OD2_GEAR_COUNT];
    uint16_t keyboard_speed_rpm;
} od2_app_stored_t;

esp_err_t od2_app_stored_load(od2_app_stored_t *stored);
esp_err_t od2_app_stored_save_gears(const uint16_t heights_mm[OD2_GEAR_COUNT],
                                    const float keyboard_positions_mm[OD2_GEAR_COUNT]);
esp_err_t od2_app_stored_save_speed(uint16_t speed_rpm);

#endif /* OD2_APP_STORED_H */
