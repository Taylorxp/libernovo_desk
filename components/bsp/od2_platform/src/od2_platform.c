/**
 * @file od2_platform.c
 * @brief 实现 OD2 新板资源初始化、UART、GPIO、ADC 和供电桥安全控制。
 */
#include "od2_board.h"

#include <string.h>

#include "app_log.h"
#include "bsp_desk.h"
#include "bsp_pressure_film.h"
#include "bsp_tray.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_adc/adc_oneshot.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char               *TAG = "od2_platform";
static bool                      s_desk_uart_ready;
static bool                      s_tray_uart_ready;
static bool                      s_limit_ready;
static bool                      s_bridge_ready;
static bool                      s_pressure_ready;
static adc_oneshot_unit_handle_t s_adc_handle;
/* 记录两路上一次压力膜均值，用于捕获高位跌落的跳变沿。 */
static int32_t s_last_pressure_raw_a = -1;
static int32_t s_last_pressure_raw_b = -1;

typedef struct uart_install_config {
    uart_port_t port;
    int         tx_gpio;
    int         rx_gpio;
    int         baud_rate;
} uart_install_config_t;

/* 配置普通推挽 GPIO；失败由调用方决定组件降级或安全停止。 */
static bool configure_output(int gpio, bool initial_level)
{
    const gpio_config_t config = {
        .pin_bit_mask = 1ULL << gpio,
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    return gpio_config(&config) == ESP_OK && gpio_set_level(gpio, initial_level ? 1 : 0) == ESP_OK;
}

/* 配置带内部上拉的输入 GPIO。 */
static bool configure_input_pullup(int gpio)
{
    const gpio_config_t config = {
        .pin_bit_mask = 1ULL << gpio,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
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

/** 压力膜 ADC 固定映射：A=GPIO16/ADC2 通道 5，B=GPIO15/ADC2 通道 4。 */
enum {
    PRESSURE_FILM_ADC_CHANNEL_A     = ADC_CHANNEL_5,
    PRESSURE_FILM_ADC_CHANNEL_B     = ADC_CHANNEL_4,
    PRESSURE_FILM_SAMPLE_COUNT      = 32U,
    PRESSURE_FILM_SAMPLE_TRIM_COUNT = 4U, /**< 32 次采样排序后去掉最高和最低各 4 个，剩余 24 个求均值。 */
    PRESSURE_FILM_RAW_MAX           = 4095,
    PRESSURE_FILM_DIP_DIAG_RAW      = 4000, /**< 高位跌落下拉诊断阈值，单位 ADC 计数。 */
};

/* 初始化压力膜双路 ADC；两路共用 ADC2，固定 12 bit、12 dB 衰减。 */
static bool init_pressure_film_adc(void)
{
    const adc_oneshot_unit_init_cfg_t init_config = {
        .unit_id  = ADC_UNIT_2,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    if (adc_oneshot_new_unit(&init_config, &s_adc_handle) != ESP_OK) {
        return false;
    }
    const adc_oneshot_chan_cfg_t channel_config = {
        .atten    = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };
    if (adc_oneshot_config_channel(s_adc_handle, PRESSURE_FILM_ADC_CHANNEL_A, &channel_config) != ESP_OK ||
        adc_oneshot_config_channel(s_adc_handle, PRESSURE_FILM_ADC_CHANNEL_B, &channel_config) != ESP_OK) {
        (void)adc_oneshot_del_unit(s_adc_handle);
        s_adc_handle = NULL;
        return false;
    }
    s_pressure_ready = true;
    return true;
}

/* 读取一路 32 次成功转换，去最高最低各 4 个后取均值；饱和保留 4095，失败返回 false；高位跌落沿输出诊断日志。 */
static bool prv_read_pressure_channel(adc_channel_t channel, int32_t *raw, bool *saturated)
{
    const bool is_channel_a = channel == (adc_channel_t)PRESSURE_FILM_ADC_CHANNEL_A;
    int32_t   *last_raw     = is_channel_a ? &s_last_pressure_raw_a : &s_last_pressure_raw_b;
    int        samples[PRESSURE_FILM_SAMPLE_COUNT];
    uint32_t   sum_raw            = 0U;
    uint8_t    successful_samples = 0U;
    bool       retried            = false;

    *raw       = -1;
    *saturated = false;
    while (successful_samples < PRESSURE_FILM_SAMPLE_COUNT) {
        int sample = -1;
        if (adc_oneshot_read(s_adc_handle, channel, &sample) != ESP_OK || sample < 0) {
            if (retried) {
                return false;
            }
            retried = true;
            continue;
        }
        if (sample >= PRESSURE_FILM_RAW_MAX) {
            *last_raw  = PRESSURE_FILM_RAW_MAX;
            *raw       = PRESSURE_FILM_RAW_MAX;
            *saturated = true;
            return false;
        }
        samples[successful_samples] = sample;
        ++successful_samples;
    }

    /* 插入排序后剔除头尾各 4 个极值，降低突发窄脉冲对均值的影响。 */
    for (size_t i = 1U; i < PRESSURE_FILM_SAMPLE_COUNT; ++i) {
        const int current = samples[i];
        size_t    j       = i;
        while (j > 0U && samples[j - 1U] > current) {
            samples[j] = samples[j - 1U];
            --j;
        }
        samples[j] = current;
    }
    for (size_t i = PRESSURE_FILM_SAMPLE_TRIM_COUNT; i < PRESSURE_FILM_SAMPLE_COUNT - PRESSURE_FILM_SAMPLE_TRIM_COUNT;
         ++i) {
        sum_raw += (uint32_t)samples[i];
    }
    const uint32_t retained_count = PRESSURE_FILM_SAMPLE_COUNT - 2U * PRESSURE_FILM_SAMPLE_TRIM_COUNT;
    const int32_t  average_raw    = (int32_t)((sum_raw + retained_count / 2U) / retained_count);

    /* 只在从高位跌入下拉时打印一次，用 min/max 与 avg 区分整体电压跌落和局部毛刺。 */
    if (*last_raw >= PRESSURE_FILM_DIP_DIAG_RAW && average_raw < PRESSURE_FILM_DIP_DIAG_RAW) {
        APP_LOGW(
            TAG, "Pressure ADC step down ch=%c avg=%ld min=%d max=%d prev=%ld", is_channel_a ? 'A' : 'B',
            (long)average_raw, samples[0], samples[PRESSURE_FILM_SAMPLE_COUNT - 1U], (long)*last_raw);
    }
    *last_raw = average_raw;
    *raw      = average_raw;
    return true;
}

/** @copydoc bsp_pressure_film_read */
bool bsp_pressure_film_read(bsp_pressure_film_sample_t *sample)
{
    if (sample == NULL) {
        return false;
    }
    *sample = (bsp_pressure_film_sample_t){ .raw_a = -1, .raw_b = -1 };
    if (!s_pressure_ready || s_adc_handle == NULL) {
        return false;
    }
    bool       channel_a_saturated = false;
    bool       channel_b_saturated = false;
    const bool channel_a_valid =
        prv_read_pressure_channel(PRESSURE_FILM_ADC_CHANNEL_A, &sample->raw_a, &channel_a_saturated);
    const bool channel_b_valid =
        prv_read_pressure_channel(PRESSURE_FILM_ADC_CHANNEL_B, &sample->raw_b, &channel_b_saturated);

    if (channel_a_saturated) {
        sample->saturated_mask |= BSP_PRESSURE_FILM_CHANNEL_A_MASK;
    }
    if (channel_b_saturated) {
        sample->saturated_mask |= BSP_PRESSURE_FILM_CHANNEL_B_MASK;
    }
    if (channel_a_valid) {
        sample->valid_mask |= BSP_PRESSURE_FILM_CHANNEL_A_MASK;
    }
    if (channel_b_valid) {
        sample->valid_mask |= BSP_PRESSURE_FILM_CHANNEL_B_MASK;
    }
    return channel_a_valid && channel_b_valid;
}

/* 初始化板级资源并把每项失败作为独立结果返回。 */
od2_platform_init_result_t od2_platform_init(void)
{
    od2_platform_init_result_t  result    = { 0 };
    const uart_install_config_t desk_uart = {
        .port      = UART_NUM_1,
        .tx_gpio   = OD2_DESK_UART_TX_GPIO,
        .rx_gpio   = OD2_DESK_UART_RX_GPIO,
        .baud_rate = 9600,
    };
    const uart_install_config_t tray_uart = {
        .port      = UART_NUM_2,
        .tx_gpio   = OD2_TRAY_UART_TX_GPIO,
        .rx_gpio   = OD2_TRAY_UART_RX_GPIO,
        .baud_rate = 115200,
    };
    s_desk_uart_ready = install_uart(&desk_uart);
    s_tray_uart_ready = install_uart(&tray_uart);

    const gpio_config_t limit_config = {
        .pin_bit_mask = 1ULL << OD2_TRAY_LIMIT_GPIO,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    s_limit_ready = gpio_config(&limit_config) == ESP_OK;
    od2_platform_tray_bridge_safe();
    result.desk_uart    = s_desk_uart_ready;
    result.tray_uart    = s_tray_uart_ready;
    result.limit_gpio   = s_limit_ready;
    result.pressure_adc = init_pressure_film_adc();
    APP_LOGI(
        TAG, "Platform init desk=%u tray=%u limit=%u pressure=%u", result.desk_uart, result.tray_uart,
        result.limit_gpio, result.pressure_adc);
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
    /* 电机电流全部来自串口反馈，启动只要求 UART 和供电桥就绪，GPIO16 仅归压力膜。 */
    if (!s_tray_uart_ready || !s_bridge_ready) {
        return false;
    }
    const bool prepared =
        configure_output(OD2_BRIDGE_MODE_GPIO, true) && configure_output(OD2_BRIDGE_RESET_GPIO, false) &&
        configure_output(OD2_BRIDGE_SLEEP_GPIO, false) && configure_output(OD2_BRIDGE_A_EN_GPIO, false) &&
        configure_output(OD2_BRIDGE_A_PHASE_GPIO, false) && configure_output(OD2_BRIDGE_B_EN_GPIO, false) &&
        configure_output(OD2_BRIDGE_B_PHASE_GPIO, false) && configure_input_pullup(OD2_BRIDGE_FAULT_GPIO);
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
