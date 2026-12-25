/**
 * @file od2_gn1650.h
 * @brief 声明 GN1650 两线显示和按键扫描接口。
 */
#ifndef OD2_GN1650_H
#define OD2_GN1650_H

#include <stdbool.h>
#include <stdint.h>

#include "od2_status.h"

typedef enum od2_hand_key {
    OD2_HAND_KEY_NONE = 0,
    OD2_HAND_KEY_SW1  = 1U << 0,
    OD2_HAND_KEY_SW2  = 1U << 1,
    OD2_HAND_KEY_SW3  = 1U << 2,
    OD2_HAND_KEY_SW4  = 1U << 3,
    OD2_HAND_KEY_SW5  = 1U << 4,
    OD2_HAND_KEY_SW6  = 1U << 5,
} od2_hand_key_t;

od2_status_t od2_gn1650_start(void);
void         od2_gn1650_stop(void);

/**
 * @brief 写入三位显示内容，并按掩码点亮小数点。
 * @param text 三位字符，支持数字、大写字母、减号和空格。
 * @param decimal_point_mask 小数点掩码，bit0～bit2 分别对应第 1～3 位，置位时点亮该位小数点。
 * @return OD2_OK 表示写入成功或缓存命中，其他值表示两线总线写入失败。
 */
od2_status_t od2_gn1650_display_text(const char text[3], uint8_t decimal_point_mask);
od2_status_t od2_gn1650_read_keys(uint8_t *pressed_mask);

#endif /* !OD2_GN1650_H */
