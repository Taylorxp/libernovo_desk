/**
 * @file bsp_uart.h
 * @brief BSP 内部定长 UART 资源契约。
 */
#pragma once
#include "driver/uart.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct bsp_uart_config {
    uart_port_t port;
    int         tx_gpio;
    int         rx_gpio;
    int         baud_rate;
} bsp_uart_config_t;

bool bsp_uart_init(const bsp_uart_config_t *cfg);
void bsp_uart_deinit(uart_port_t port);
bool bsp_uart_write(uart_port_t port, const uint8_t *data, size_t size);
bool bsp_uart_read(uart_port_t port, uint8_t *data, size_t capacity, size_t *size);
bool bsp_uart_discard_rx(uart_port_t port);
bool bsp_uart_wait_tx_done(uart_port_t port, uint32_t timeout_ms);
