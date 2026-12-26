/**
 * @file bsp_tray_m0603b223.c
 * @brief M0603 UART2 与供电桥板级生命周期，保留原始上电时序。
 */
#include "bsp_tray.h"

#include "app_log.h"
#include "board_cfg.h"
#include "bsp_gpio.h"
#include "bsp_uart.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char             *TAG = "bsp_tray";
static bool                    bridge_ready_;
static bool                    motor_ready_;
static const bsp_uart_config_t tray_uart_ = {
    .port      = UART_NUM_2,
    .tx_gpio   = OD2_TRAY_UART_TX_GPIO,
    .rx_gpio   = OD2_TRAY_UART_RX_GPIO,
    .baud_rate = 115200,
};

bool bsp_tray_uart_prepare(void)
{
    return bsp_uart_init(&tray_uart_);
}

/* 强制 M0603B223 供电桥进入断桥安全态。 */
bool bsp_tray_bridge_safe(void)
{
    motor_ready_  = false;
    bool ready    = true;
    ready         = bsp_gpio_output(OD2_BRIDGE_A_EN_GPIO, false) && ready;
    ready         = bsp_gpio_output(OD2_BRIDGE_A_PHASE_GPIO, false) && ready;
    ready         = bsp_gpio_output(OD2_BRIDGE_B_EN_GPIO, false) && ready;
    ready         = bsp_gpio_output(OD2_BRIDGE_B_PHASE_GPIO, false) && ready;
    ready         = bsp_gpio_output(OD2_BRIDGE_SLEEP_GPIO, false) && ready;
    ready         = bsp_gpio_output(OD2_BRIDGE_RESET_GPIO, false) && ready;
    ready         = bsp_gpio_input_pullup(OD2_BRIDGE_FAULT_GPIO) && ready;
    bridge_ready_ = ready;
    return ready;
}

bool bsp_tray_m0603b223_init(void)
{
    /* 电机电流全部来自串口反馈，启动只要求 UART 和供电桥就绪，GPIO16 仅归压力膜。 */
    if (motor_ready_) {
        return true;
    }
    if (!bsp_tray_uart_prepare() || (!bridge_ready_ && !bsp_tray_bridge_safe())) {
        bsp_tray_m0603b223_deinit();
        return false;
    }
    const bool prepared =
        bsp_gpio_output(OD2_BRIDGE_MODE_GPIO, true) && bsp_gpio_output(OD2_BRIDGE_RESET_GPIO, false) &&
        bsp_gpio_output(OD2_BRIDGE_SLEEP_GPIO, false) && bsp_gpio_output(OD2_BRIDGE_A_EN_GPIO, false) &&
        bsp_gpio_output(OD2_BRIDGE_A_PHASE_GPIO, false) && bsp_gpio_output(OD2_BRIDGE_B_EN_GPIO, false) &&
        bsp_gpio_output(OD2_BRIDGE_B_PHASE_GPIO, false) && bsp_gpio_input_pullup(OD2_BRIDGE_FAULT_GPIO);
    bool ready = prepared;
    if (ready) {
        /* 先解除供电桥复位和睡眠，再读取故障脚才能排除上电瞬态误判。 */
        ready =
            gpio_set_level(OD2_BRIDGE_RESET_GPIO, 1) == ESP_OK && gpio_set_level(OD2_BRIDGE_SLEEP_GPIO, 1) == ESP_OK;
    }
    if (ready) {
        vTaskDelay(pdMS_TO_TICKS(1));
        ready = gpio_get_level(OD2_BRIDGE_FAULT_GPIO) != 0;
    }
    if (!ready) {
        APP_LOGE(
            TAG, "M0603 power bridge init failed: prepared=%u fault=%d", (unsigned int)prepared,
            gpio_get_level(OD2_BRIDGE_FAULT_GPIO));
        bsp_tray_m0603b223_deinit();
        return false;
    }
    if (gpio_set_level(OD2_BRIDGE_A_EN_GPIO, 1) != ESP_OK) {
        APP_LOGE(TAG, "M0603 power output enable failed");
        bsp_tray_m0603b223_deinit();
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(100));
    motor_ready_ = true;
    return true;
}

void bsp_tray_m0603b223_deinit(void)
{
    motor_ready_ = false;
    (void)bsp_tray_bridge_safe();
    bsp_uart_deinit(tray_uart_.port);
}

bool bsp_tray_m0603b223_write(const uint8_t *data, size_t size)
{
    return motor_ready_ && bsp_uart_write(tray_uart_.port, data, size);
}

bool bsp_tray_m0603b223_read(uint8_t *data, size_t capacity, size_t *size)
{
    return motor_ready_ && bsp_uart_read(tray_uart_.port, data, capacity, size);
}

bool bsp_tray_m0603b223_wait_tx_done(uint32_t timeout_ms)
{
    return motor_ready_ && bsp_uart_wait_tx_done(tray_uart_.port, timeout_ms);
}
