/**
 * @file od2_gn1650.h
 * @brief 声明 GN1650 两线显示和按键扫描接口。
 */
#ifndef OD2_GN1650_H
#define OD2_GN1650_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

typedef enum od2_hand_key {
    OD2_HAND_KEY_NONE = 0,
    OD2_HAND_KEY_SW1 = 1U << 0,
    OD2_HAND_KEY_SW2 = 1U << 1,
    OD2_HAND_KEY_SW3 = 1U << 2,
    OD2_HAND_KEY_SW4 = 1U << 3,
    OD2_HAND_KEY_SW5 = 1U << 4,
    OD2_HAND_KEY_SW6 = 1U << 5,
} od2_hand_key_t;

esp_err_t od2_gn1650_start(void);
void od2_gn1650_stop(void);
esp_err_t od2_gn1650_display_text(const char text[3]);
esp_err_t od2_gn1650_read_keys(uint8_t *pressed_mask);

#endif /* OD2_GN1650_H */
