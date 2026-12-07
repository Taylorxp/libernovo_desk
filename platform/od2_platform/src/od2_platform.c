/**
 * @file od2_platform.c
 * @brief 实现 OD2 新板资源初始化、UART、GPIO、ADC 和供电桥安全控制。
 */
#include "od2_board.h"

#include <string.h>

#include "app_log.h"
#include "bsp_desk.h"
#include "bsp_tray.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_adc/adc_oneshot.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "od2_platform";
static bool s_desk_uart_ready;
static bool s_tray_uart_ready;
static bool s_limit_ready;
static bool s_bridge_ready;
static bool s_current_ready;
static adc_oneshot_unit_handle_t s_adc_handle;
static uint16_t s_current_zero_raw;

typedef struct uart_install_config {
    uart_port_t port;
    int tx_gpio;
    int rx_gpio;
    int baud_rate;
} uart_install_config_t;

/* 配置普通推挽 GPIO；失败由调用方决定组件降级或安全停止。 */
static bool configure_output(int gpio, bool initial_level)
{
    const gpio_config_t config = {
        .pin_bit_mask = 1ULL << gpio,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    return gpio_config(&config) == ESP_OK && gpio_set_level(gpio, initial_level ? 1 : 0) == ESP_OK;
}

/* 配置带内部上拉的输入 GPIO。 */
static bool configure_input_pullup(int gpio)
{
    const gpio_config_t config = {
        .pin_bit_mask = 1ULL << gpio,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    return gpio_config(&config) == ESP_OK;
}

/* 安装固定参数 UART 驱动，端口错误不会影响另一路业务。 */
static bool install_uart(const uart_install_config_t *install)
{
    if (install == NULL) {
        return false;
    }
    const uart_config_t config = {
        .baud_rate = install->baud_rate,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    if (uart_driver_install(install->port, 512, 256, 0, NULL, 0) != ESP_OK) {
        return false;
    }
    if (uart_param_config(install->port, &config) != ESP_OK ||
        uart_set_pin(install->port, install->tx_gpio, install->rx_gpio, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) !=
            ESP_OK) {
        (void)uart_driver_delete(install->port);
        return false;
    }
    return true;
}

/* 强制 M0603B223 供电桥进入断桥安全态。 */
void od2_platform_tray_bridge_safe(void)
{
    (void)configure_output(OD2_BRIDGE_A_EN_GPIO, false);
    (void)configure_output(OD2_BRIDGE_A_PHASE_GPIO, false);
    (void)configure_output(OD2_BRIDGE_B_EN_GPIO, false);
    (void)configure_output(OD2_BRIDGE_B_PHASE_GPIO, false);
    (void)configure_output(OD2_BRIDGE_SLEEP_GPIO, false);
    (void)configure_output(OD2_BRIDGE_RESET_GPIO, false);
    (void)configure_input_pullup(OD2_BRIDGE_FAULT_GPIO);
    s_bridge_ready = true;
}

/* 初始化 ADC oneshot 并在 AOUT 关闭时建立零电流偏置。 */
static bool init_tray_current_adc(void)
{
    const adc_oneshot_unit_init_cfg_t init_config = {
        .unit_id = ADC_UNIT_2,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    if (adc_oneshot_new_unit(&init_config, &s_adc_handle) != ESP_OK) {
        return false;
    }
    const adc_oneshot_chan_cfg_t channel_config = {
        .atten = ADC_ATTEN_DB_0,
        .bitwidth = ADC_BITWIDTH_12,
    };
    if (adc_oneshot_config_channel(s_adc_handle, ADC_CHANNEL_5, &channel_config) != ESP_OK) {
        (void)adc_oneshot_del_unit(s_adc_handle);
        s_adc_handle = NULL;
        return false;
    }
    int64_t sum = 0;
    for (uint8_t index = 0U; index < 16U; ++index) {
        int raw = 0;
        if (adc_oneshot_read(s_adc_handle, ADC_CHANNEL_5, &raw) != ESP_OK) {
            (void)adc_oneshot_del_unit(s_adc_handle);
            s_adc_handle = NULL;
            return false;
        }
        sum += raw;
    }
    s_current_zero_raw = (uint16_t)((sum + 8) / 16);
    s_current_ready = true;
    return true;
}

/* 初始化板级资源并把每项失败作为独立结果返回。 */
od2_platform_init_result_t od2_platform_init(void)
{
    od2_platform_init_result_t result = { 0 };
    const uart_install_config_t desk_uart = {
        .port = UART_NUM_1,
        .tx_gpio = OD2_DESK_UART_TX_GPIO,
        .rx_gpio = OD2_DESK_UART_RX_GPIO,
        .baud_rate = 9600,
    };
    const uart_install_config_t tray_uart = {
        .port = UART_NUM_2,
        .tx_gpio = OD2_TRAY_UART_TX_GPIO,
        .rx_gpio = OD2_TRAY_UART_RX_GPIO,
        .baud_rate = 115200,
    };
    s_desk_uart_ready = install_uart(&desk_uart);
    s_tray_uart_ready = install_uart(&tray_uart);

    const gpio_config_t limit_config = {
        .pin_bit_mask = 1ULL << OD2_TRAY_LIMIT_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    s_limit_ready = gpio_config(&limit_config) == ESP_OK;
    od2_platform_tray_bridge_safe();
    result.desk_uart = s_desk_uart_ready;
    result.tray_uart = s_tray_uart_ready;
    result.limit_gpio = s_limit_ready;
    result.tray_adc = s_bridge_ready && init_tray_current_adc();
    APP_LOGI(TAG, "Platform init desk=%u tray=%u limit=%u adc=%u", result.desk_uart, result.tray_uart,
             result.limit_gpio, result.tray_adc);
    return result;
}

bool bsp_desk_init(void)
{
    return s_desk_uart_ready;
}

void bsp_desk_deinit(void)
{
    (void)uart_driver_delete(UART_NUM_1);
    s_desk_uart_ready = false;
}

bool bsp_desk_write(const uint8_t *data, size_t size)
{
    return data != NULL && s_desk_uart_ready && uart_write_bytes(UART_NUM_1, data, size) == (int)size;
}

bool bsp_desk_read(uint8_t *data, size_t capacity, size_t *size)
{
    if (data == NULL || size == NULL || !s_desk_uart_ready) {
        return false;
    }
    const int received = uart_read_bytes(UART_NUM_1, data, capacity, 0);
    if (received < 0) {
        return false;
    }
    *size = (size_t)received;
    return true;
}

bool bsp_desk_discard_rx(void)
{
    return s_desk_uart_ready && uart_flush_input(UART_NUM_1) == ESP_OK;
}

bool bsp_tray_limit_init(void)
{
    return s_limit_ready;
}

void bsp_tray_limit_deinit(void)
{
    s_limit_ready = false;
}

bool bsp_tray_limit_active(bool *active)
{
    if (active == NULL || !s_limit_ready) {
        return false;
    }
    *active = gpio_get_level(OD2_TRAY_LIMIT_GPIO) == 0;
    return true;
}

bool bsp_tray_limit_active_from_isr(void)
{
    return !s_limit_ready || gpio_get_level(OD2_TRAY_LIMIT_GPIO) == 0;
}

bool bsp_tray_m0603b223_init(void)
{
    if (!s_tray_uart_ready || !s_bridge_ready || !s_current_ready) {
        return false;
    }
    const bool prepared = configure_output(OD2_BRIDGE_MODE_GPIO, true) &&
                          configure_output(OD2_BRIDGE_RESET_GPIO, false) &&
                          configure_output(OD2_BRIDGE_SLEEP_GPIO, false) &&
                          configure_output(OD2_BRIDGE_A_EN_GPIO, false) &&
                          configure_output(OD2_BRIDGE_A_PHASE_GPIO, false) &&
                          configure_output(OD2_BRIDGE_B_EN_GPIO, false) &&
                          configure_output(OD2_BRIDGE_B_PHASE_GPIO, false) &&
                          configure_input_pullup(OD2_BRIDGE_FAULT_GPIO);
    bool ready = prepared;
    if (ready) {
        /* 先解除供电桥复位和睡眠，再读取故障脚才能排除上电瞬态误判。 */
        ready = gpio_set_level(OD2_BRIDGE_RESET_GPIO, 1) == ESP_OK &&
                gpio_set_level(OD2_BRIDGE_SLEEP_GPIO, 1) == ESP_OK;
    }
    if (ready) {
        vTaskDelay(pdMS_TO_TICKS(1));
        ready = gpio_get_level(OD2_BRIDGE_FAULT_GPIO) != 0;
    }
    if (!ready) {
        APP_LOGE(TAG, "M0603 power bridge init failed: prepared=%u fault=%d", (unsigned int)prepared,
                 gpio_get_level(OD2_BRIDGE_FAULT_GPIO));
        od2_platform_tray_bridge_safe();
        return false;
    }
    if (gpio_set_level(OD2_BRIDGE_A_EN_GPIO, 1) != ESP_OK) {
        APP_LOGE(TAG, "M0603 power output enable failed");
        od2_platform_tray_bridge_safe();
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(100));
    return true;
}

void bsp_tray_m0603b223_deinit(void)
{
    od2_platform_tray_bridge_safe();
}

bool bsp_tray_m0603b223_write(const uint8_t *data, size_t size)
{
    return data != NULL && s_tray_uart_ready && uart_write_bytes(UART_NUM_2, data, size) == (int)size;
}

bool bsp_tray_m0603b223_wait_tx_done(uint32_t timeout_ms)
{
    return s_tray_uart_ready && uart_wait_tx_done(UART_NUM_2, pdMS_TO_TICKS(timeout_ms)) == ESP_OK;
}

bool bsp_tray_m0603b223_read(uint8_t *data, size_t capacity, size_t *size)
{
    if (data == NULL || size == NULL || !s_tray_uart_ready) {
        return false;
    }
    const int received = uart_read_bytes(UART_NUM_2, data, capacity, 0);
    if (received < 0) {
        return false;
    }
    *size = (size_t)received;
    return true;
}

bool bsp_tray_m0603b223_read_current(bsp_tray_m0603b223_current_t *current)
{
    if (current == NULL || s_adc_handle == NULL) {
        return false;
    }
    int raw = 0;
    if (adc_oneshot_read(s_adc_handle, ADC_CHANNEL_5, &raw) != ESP_OK || raw < 0) {
        return false;
    }
    const int32_t corrected = raw - (int32_t)s_current_zero_raw;
    const int32_t current_ma = corrected <= 0 ? 0 : (corrected * 1279 + 270) / 1000;
    current->current_ma = current_ma > UINT16_MAX ? UINT16_MAX : (uint16_t)current_ma;
    current->raw = raw;
    current->filtered_raw = raw;
    current->voltage_mv = raw;
    current->filtered_voltage_mv = raw;
    current->zero_raw = s_current_zero_raw;
    return true;
}
