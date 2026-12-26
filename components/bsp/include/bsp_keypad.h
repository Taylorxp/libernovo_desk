/**
 * @file bsp_keypad.h
 * @brief 开漏线路访问与原有 GN1650 时序等待；不包含线协议。
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>

bool bsp_keypad_init(void);
void bsp_keypad_deinit(void);
void bsp_keypad_dio(bool high);
void bsp_keypad_clk(bool high);
bool bsp_keypad_dio_high(void);
void bsp_keypad_delay_us(uint32_t us);
void bsp_keypad_reset_delay_ms(uint32_t ms);
