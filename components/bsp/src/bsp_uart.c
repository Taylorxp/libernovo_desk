/**
 * @file bsp_uart.c
 * @brief 独立 UART 安装、I/O 和删除失败重试。
 */
#include "bsp_uart.h"

#include "bsp_resource_state.h"
#include "freertos/FreeRTOS.h"

static bsp_resource_state_t state_[UART_NUM_MAX];

static bool valid_port(uart_port_t port)
{
    return port == UART_NUM_1 || port == UART_NUM_2;
}

static bool ready(uart_port_t port)
{
    return valid_port(port) && state_[port] == BSP_RESOURCE_STATE_RDY;
}

/* 安装固定参数 UART 驱动，端口错误不会影响另一路业务。 */
bool bsp_uart_init(const bsp_uart_config_t *install)
{
    if (install == NULL || !valid_port(install->port)) {
        return false;
    }
    const uart_port_t port = install->port;
    if (state_[port] == BSP_RESOURCE_STATE_RDY) {
        return true;
    }
    if (state_[port] == BSP_RESOURCE_STATE_CLEANUP_PENDING) {
        bsp_uart_deinit(port);
        if (state_[port] != BSP_RESOURCE_STATE_IDLE) {
            return false;
        }
    }
    const uart_config_t config = {
        .baud_rate  = install->baud_rate,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    if (uart_driver_install(install->port, 512, 256, 0, NULL, 0) != ESP_OK) {
        return false;
    }
    if (uart_param_config(install->port, &config) != ESP_OK ||
        uart_set_pin(install->port, install->tx_gpio, install->rx_gpio, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) !=
            ESP_OK) {
        state_[port] = BSP_RESOURCE_STATE_CLEANUP_PENDING;
        bsp_uart_deinit(port);
        return false;
    }
    state_[port] = BSP_RESOURCE_STATE_RDY;
    return true;
}

void bsp_uart_deinit(uart_port_t port)
{
    if (!valid_port(port) || state_[port] == BSP_RESOURCE_STATE_IDLE) {
        return;
    }
    state_[port] = uart_driver_delete(port) == ESP_OK ? BSP_RESOURCE_STATE_IDLE : BSP_RESOURCE_STATE_CLEANUP_PENDING;
}

bool bsp_uart_write(uart_port_t port, const uint8_t *data, size_t size)
{
    return data != NULL && ready(port) && uart_write_bytes(port, data, size) == (int)size;
}

bool bsp_uart_read(uart_port_t port, uint8_t *data, size_t capacity, size_t *size)
{
    if (data == NULL || size == NULL || !ready(port)) {
        return false;
    }
    const int received = uart_read_bytes(port, data, capacity, 0);
    if (received < 0) {
        return false;
    }
    *size = (size_t)received;
    return true;
}

bool bsp_uart_discard_rx(uart_port_t port)
{
    return ready(port) && uart_flush_input(port) == ESP_OK;
}

bool bsp_uart_wait_tx_done(uart_port_t port, uint32_t timeout_ms)
{
    return ready(port) && uart_wait_tx_done(port, pdMS_TO_TICKS(timeout_ms)) == ESP_OK;
}
