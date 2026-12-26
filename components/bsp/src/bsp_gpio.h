/**
 * @file bsp_gpio.h
 * @brief BSP 内部 GPIO 基础接口。
 */
#pragma once
#include <stdbool.h>
bool bsp_gpio_output(int gpio, bool initial_level);
bool bsp_gpio_input_pullup(int gpio);
