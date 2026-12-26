/**
 * @file bsp_gpio.c
 * @brief 板级 GPIO 基础配置。
 */
#include "bsp_gpio.h"

#include "driver/gpio.h"

/* 配置普通推挽 GPIO；失败由调用方决定组件降级或安全停止。 */
bool bsp_gpio_output(int gpio, bool initial_level)
{
    const gpio_config_t config = {
        .pin_bit_mask = 1ULL << gpio,
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    return gpio_config(&config) == ESP_OK && gpio_set_level(gpio, initial_level ? 1 : 0) == ESP_OK;
}

/* 配置带内部上拉的输入 GPIO。 */
bool bsp_gpio_input_pullup(int gpio)
{
    const gpio_config_t config = {
        .pin_bit_mask = 1ULL << gpio,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    return gpio_config(&config) == ESP_OK;
}
