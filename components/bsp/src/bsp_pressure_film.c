/**
 * @file bsp_pressure_film.c
 * @brief 双路压力膜 ADC 资源与原始采样。
 */
#include "bsp_pressure_film.h"

#include <stddef.h>

#include "app_log.h"
#include "esp_adc/adc_oneshot.h"

static const char               *TAG = "bsp_pressure";
static bool                      pressure_ready_;
static adc_oneshot_unit_handle_t adc_handle_;
static int32_t                   last_pressure_raw_a_ = -1;
static int32_t                   last_pressure_raw_b_ = -1;

void bsp_pressure_film_deinit(void)
{
    pressure_ready_ = false;
    if (adc_handle_ != NULL && adc_oneshot_del_unit(adc_handle_) == ESP_OK) {
        adc_handle_ = NULL;
    }
    last_pressure_raw_a_ = -1;
    last_pressure_raw_b_ = -1;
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
bool bsp_pressure_film_init(void)
{
    if (pressure_ready_) {
        return true;
    }
    if (adc_handle_ != NULL) {
        bsp_pressure_film_deinit();
        if (adc_handle_ != NULL) {
            return false;
        }
    }
    const adc_oneshot_unit_init_cfg_t init_config = {
        .unit_id  = ADC_UNIT_2,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    if (adc_oneshot_new_unit(&init_config, &adc_handle_) != ESP_OK) {
        return false;
    }
    const adc_oneshot_chan_cfg_t channel_config = {
        .atten    = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };
    if (adc_oneshot_config_channel(adc_handle_, PRESSURE_FILM_ADC_CHANNEL_A, &channel_config) != ESP_OK ||
        adc_oneshot_config_channel(adc_handle_, PRESSURE_FILM_ADC_CHANNEL_B, &channel_config) != ESP_OK) {
        bsp_pressure_film_deinit();
        return false;
    }
    pressure_ready_ = true;
    return true;
}

/* 读取一路 32 次成功转换，去最高最低各 4 个后取均值；饱和保留 4095，失败返回 false；高位跌落沿输出诊断日志。 */
static bool prv_read_pressure_channel(adc_channel_t channel, int32_t *raw, bool *saturated)
{
    const bool is_channel_a = channel == (adc_channel_t)PRESSURE_FILM_ADC_CHANNEL_A;
    int32_t   *last_raw     = is_channel_a ? &last_pressure_raw_a_ : &last_pressure_raw_b_;
    int        samples[PRESSURE_FILM_SAMPLE_COUNT];
    uint32_t   sum_raw            = 0U;
    uint8_t    successful_samples = 0U;
    bool       retried            = false;

    *raw       = -1;
    *saturated = false;
    while (successful_samples < PRESSURE_FILM_SAMPLE_COUNT) {
        int sample = -1;
        if (adc_oneshot_read(adc_handle_, channel, &sample) != ESP_OK || sample < 0) {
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
    if (!pressure_ready_ || adc_handle_ == NULL) {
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
