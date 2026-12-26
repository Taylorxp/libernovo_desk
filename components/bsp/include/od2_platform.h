/**
 * @file od2_platform.h
 * @brief 声明 OD2 板级初始化入口。
 */
#pragma once

#include <stdbool.h>

/** 板级初始化结果，各资源失败只影响对应能力。 */
typedef struct od2_platform_init_result {
    bool desk_uart;
    bool tray_uart;
    bool limit_gpio;
    bool pressure_adc; /**< 压力膜双路 ADC 已就绪；GPIO16 固定分配给压力膜 A 路。 */
    bool tray_bridge;  /**< 供电桥安全引脚全部配置成功。 */
} od2_platform_init_result_t;

od2_platform_init_result_t od2_platform_init(void);
