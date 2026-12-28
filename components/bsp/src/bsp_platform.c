/**
 * @file bsp_platform.c
 * @brief 板级启动资源编排；各接口独立管理生命周期。
 */
#include "bsp_platform.h"

#include "app_log.h"
#include "bsp_desk.h"
#include "bsp_pressure_film.h"
#include "bsp_tray.h"

static const char *const TAG = "bsp_platform";

bsp_platform_init_result_t bsp_platform_init(void)
{
    bsp_platform_init_result_t result = { 0 };
    result.desk_uart                  = bsp_desk_init();
    result.tray_uart                  = bsp_tray_uart_prepare();
    result.limit_gpio                 = bsp_tray_limit_init();
    result.tray_bridge                = bsp_tray_bridge_safe();
    result.pressure_adc               = bsp_pressure_film_init();
    APP_LOGI(
        TAG, "Platform init desk=%u tray=%u limit=%u pressure=%u safe_bridge=%u", result.desk_uart, result.tray_uart,
        result.limit_gpio, result.pressure_adc, result.tray_bridge);
    return result;
}
