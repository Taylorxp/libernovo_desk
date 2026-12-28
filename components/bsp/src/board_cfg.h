/**
 * @file board_cfg.h
 * @brief OD2 新板引脚资源；仅 BSP 内部使用。
 */
#pragma once

enum {
    APP_DESK_UART_TX_GPIO    = 17,
    APP_DESK_UART_RX_GPIO    = 18,
    APP_TRAY_UART_TX_GPIO    = 47,
    APP_TRAY_UART_RX_GPIO    = 48,
    APP_TRAY_LIMIT_GPIO      = 41,
    APP_HAND_DIO_GPIO        = 5,
    APP_HAND_CLK_GPIO        = 6,
    BSP_BRIDGE_MODE_GPIO     = 11,
    BSP_BRIDGE_RESET_GPIO    = 14,
    BSP_BRIDGE_SLEEP_GPIO    = 13,
    BSP_BRIDGE_FAULT_GPIO    = 12,
    BSP_BRIDGE_A_EN_GPIO     = 9,
    BSP_BRIDGE_A_PHASE_GPIO  = 10,
    BSP_BRIDGE_B_EN_GPIO     = 46,
    BSP_BRIDGE_B_PHASE_GPIO  = 3,
    APP_PRESSURE_FILM_A_GPIO = 16,
    APP_PRESSURE_FILM_B_GPIO = 15,
    APP_TOF_I2C_SDA_GPIO     = 38,
    APP_TOF_I2C_SCL_GPIO     = 39,
    APP_TOF_CHAIN_GPIO       = 40,
};
