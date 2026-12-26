/**
 * @file bsp_tray_limit.c
 * @brief GPIO41 原点限位生命周期与原始电平。
 */
#include "bsp_tray.h"

#include "board_cfg.h"
#include "bsp_gpio.h"
#include "driver/gpio.h"

static bool limit_ready_;

bool bsp_tray_limit_init(void)
{
    if (limit_ready_) {
        return true;
    }
    limit_ready_ = bsp_gpio_input_pullup(OD2_TRAY_LIMIT_GPIO);
    return limit_ready_;
}

void bsp_tray_limit_deinit(void)
{
    limit_ready_ = false;
}

bool bsp_tray_limit_active(bool *active)
{
    if (active == NULL || !limit_ready_) {
        return false;
    }
    *active = gpio_get_level(OD2_TRAY_LIMIT_GPIO) == 0;
    return true;
}

bool bsp_tray_limit_active_from_isr(void)
{
    return !limit_ready_ || gpio_get_level(OD2_TRAY_LIMIT_GPIO) == 0;
}
