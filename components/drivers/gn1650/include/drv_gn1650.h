/**
 * @file drv_gn1650.h
 * @brief 声明 GN1650 两线显示和按键扫描接口。
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "app_status.h"

#include "device_ports.h"

app_status_t drv_gn1650_start(void);
void         drv_gn1650_stop(void);

/**
 * @brief 写入三位显示内容，并按掩码点亮小数点。
 * @param text 三位字符，支持数字、大写字母、减号和空格。
 * @param decimal_point_mask 小数点掩码，bit0～bit2 分别对应第 1～3 位，置位时点亮该位小数点。
 * @return APP_OK 表示写入成功或缓存命中，其他值表示两线总线写入失败。
 */
app_status_t drv_gn1650_display_text(const char text[3], uint8_t decimal_point_mask);
app_status_t drv_gn1650_read_keys(uint8_t *pressed_mask);
