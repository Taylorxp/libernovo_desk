/**
 * @file bsp_serial_port.c
 * @brief 实现 USB Serial/JTAG 原始字节通道，为二进制帧提供独立于文本行尾转换的发送接口。
 */
#include "bsp_serial_port.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"

#include "app_log.h"

enum {
    SERIAL_PORT_TX_BUFFER_BYTES = 512U,
    SERIAL_PORT_RX_BUFFER_BYTES = 256U,
};

static const char *const TAG = "bsp_serial_port";
static bool              started_;
static bool              installed_;

/* 安装驱动并启用驱动发送模式；重复调用保持幂等，供 console 启动时调用。 */
app_status_t bsp_serial_port_start(void)
{
    if (started_) {
        return ESP_OK;
    }

    if (!usb_serial_jtag_is_driver_installed()) {
        usb_serial_jtag_driver_config_t config = {
            .tx_buffer_size = SERIAL_PORT_TX_BUFFER_BYTES,
            .rx_buffer_size = SERIAL_PORT_RX_BUFFER_BYTES,
        };
        if (usb_serial_jtag_driver_install(&config) != ESP_OK) {
            APP_LOGE(TAG, "USB serial port driver install failed");
            return ESP_FAIL;
        }
        installed_ = true;
    }

    /* 文本日志也改走驱动 TX 环形缓冲，与二进制接口共用 tx_mux，避免两条发送路径交错。 */
    usb_serial_jtag_vfs_use_driver();
    started_ = true;
    APP_LOGI(
        TAG, "USB serial port started: tx_buffer=%u rx_buffer=%u", (unsigned int)SERIAL_PORT_TX_BUFFER_BYTES,
        (unsigned int)SERIAL_PORT_RX_BUFFER_BYTES);
    return ESP_OK;
}

/* 只卸载本模块安装的驱动，并在卸载前恢复 VFS 默认非驱动路径。 */
void bsp_serial_port_stop(void)
{
    if (!started_) {
        return;
    }

    usb_serial_jtag_vfs_use_nonblocking();
    if (installed_ && usb_serial_jtag_is_driver_installed()) {
        (void)usb_serial_jtag_driver_uninstall();
    }
    installed_ = false;
    started_   = false;
    APP_LOGI(TAG, "USB serial port stopped");
}

/* 转发原始接收字节；未启动时返回 0，避免访问未安装的驱动。 */
int bsp_serial_port_read_bytes(void *buffer, uint32_t length, uint32_t wait_ms)
{
    if (buffer == NULL || length == 0U || !started_ || !usb_serial_jtag_is_driver_installed()) {
        return 0;
    }

    return usb_serial_jtag_read_bytes(buffer, length, pdMS_TO_TICKS(wait_ms));
}

/* 通过驱动环形缓冲整块发送；写入长度不足表示超时未写入，不拆出半帧。 */
app_status_t bsp_serial_port_write_binary(const uint8_t *data, size_t length, uint32_t wait_ms)
{
    if (data == NULL || length == 0U || length > (size_t)SERIAL_PORT_TX_BUFFER_BYTES) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!started_ || !usb_serial_jtag_is_driver_installed()) {
        return ESP_ERR_INVALID_STATE;
    }

    const int written = usb_serial_jtag_write_bytes(data, length, pdMS_TO_TICKS(wait_ms));
    if (written != (int)length) {
        return ESP_ERR_TIMEOUT;
    }
    return ESP_OK;
}
