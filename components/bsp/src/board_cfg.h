/**
 * @file board_cfg.h
 * @brief OD2 新板引脚资源；仅 BSP 内部使用。
 */
#pragma once

enum {
    OD2_DESK_UART_TX_GPIO    = 17,
    OD2_DESK_UART_RX_GPIO    = 18,
    OD2_TRAY_UART_TX_GPIO    = 47,
    OD2_TRAY_UART_RX_GPIO    = 48,
    OD2_TRAY_LIMIT_GPIO      = 41,
    OD2_HAND_DIO_GPIO        = 5,
    OD2_HAND_CLK_GPIO        = 6,
    OD2_BRIDGE_MODE_GPIO     = 11,
    OD2_BRIDGE_RESET_GPIO    = 14,
    OD2_BRIDGE_SLEEP_GPIO    = 13,
    OD2_BRIDGE_FAULT_GPIO    = 12,
    OD2_BRIDGE_A_EN_GPIO     = 9,
    OD2_BRIDGE_A_PHASE_GPIO  = 10,
    OD2_BRIDGE_B_EN_GPIO     = 46,
    OD2_BRIDGE_B_PHASE_GPIO  = 3,
    OD2_PRESSURE_FILM_A_GPIO = 16,
    OD2_PRESSURE_FILM_B_GPIO = 15,
    OD2_TOF_I2C_SDA_GPIO     = 38,
    OD2_TOF_I2C_SCL_GPIO     = 39,
    OD2_TOF_CHAIN_GPIO       = 40,
};
