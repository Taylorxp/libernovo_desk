/**
 * @file bsp_keypad.c
 * @brief GN1650 板级开漏线路与微秒时序原语。
 */
#include "bsp_keypad.h"

#include "board_cfg.h"
#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

bool bsp_keypad_init(void)
{
    (void)gpio_set_level(OD2_HAND_DIO_GPIO, 1);
    (void)gpio_set_level(OD2_HAND_CLK_GPIO, 1);
    const gpio_config_t dio_config = {
        .pin_bit_mask = 1ULL << OD2_HAND_DIO_GPIO,
        .mode         = GPIO_MODE_INPUT_OUTPUT_OD,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    const gpio_config_t clk_config = {
        .pin_bit_mask = 1ULL << OD2_HAND_CLK_GPIO,
        .mode         = GPIO_MODE_OUTPUT_OD,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    if (gpio_config(&dio_config) != ESP_OK || gpio_config(&clk_config) != ESP_OK) {
        (void)gpio_reset_pin(OD2_HAND_CLK_GPIO);
        (void)gpio_reset_pin(OD2_HAND_DIO_GPIO);
        return false;
    }
    return true;
}

void bsp_keypad_deinit(void)
{
    (void)gpio_reset_pin(OD2_HAND_CLK_GPIO);
    (void)gpio_reset_pin(OD2_HAND_DIO_GPIO);
}

void bsp_keypad_dio(bool high)
{
    (void)gpio_set_level(OD2_HAND_DIO_GPIO, high ? 1 : 0);
}

void bsp_keypad_clk(bool high)
{
    (void)gpio_set_level(OD2_HAND_CLK_GPIO, high ? 1 : 0);
}

bool bsp_keypad_dio_high(void)
{
    return gpio_get_level(OD2_HAND_DIO_GPIO) != 0;
}

void bsp_keypad_delay_us(uint32_t us)
{
    esp_rom_delay_us(us);
}

void bsp_keypad_reset_delay_ms(uint32_t ms)
{
    vTaskDelay(pdMS_TO_TICKS(ms) + 1U);
}
