/**
 * @file bsp_desk.c
 * @brief JCB35N 板级 UART1 资源映射。
 */
#include "bsp_desk.h"

#include "board_cfg.h"
#include "bsp_uart.h"

static const bsp_uart_config_t desk_uart_ = {
    .port      = UART_NUM_1,
    .tx_gpio   = OD2_DESK_UART_TX_GPIO,
    .rx_gpio   = OD2_DESK_UART_RX_GPIO,
    .baud_rate = 9600,
};

bool bsp_desk_init(void)
{
    return bsp_uart_init(&desk_uart_);
}

void bsp_desk_deinit(void)
{
    bsp_uart_deinit(desk_uart_.port);
}

bool bsp_desk_write(const uint8_t *data, size_t size)
{
    return bsp_uart_write(desk_uart_.port, data, size);
}

bool bsp_desk_read(uint8_t *data, size_t capacity, size_t *size)
{
    return bsp_uart_read(desk_uart_.port, data, capacity, size);
}

bool bsp_desk_discard_rx(void)
{
    return bsp_uart_discard_rx(desk_uart_.port);
}
