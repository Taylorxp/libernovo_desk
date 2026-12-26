/** @file od2_pressure_device.c @brief 压力膜原始采样策略与饱和语义，BSP 只提供一次 ADC 转换。 */
#include "app_log.h"
#include "bsp_pressure_film.h"
#include "od2_device_adapters.h"
#include <stddef.h>

static const char *TAG                  = "bsp_pressure";
static int32_t     last_pressure_raw_a_ = -1;
static int32_t     last_pressure_raw_b_ = -1;
enum {
    PRESSURE_FILM_SAMPLE_COUNT      = 32U,
    PRESSURE_FILM_SAMPLE_TRIM_COUNT = 4U,
    PRESSURE_FILM_RAW_MAX           = 4095,
    PRESSURE_FILM_DIP_DIAG_RAW      = 4000
};
/* 读取一路 32 次成功转换，去最高最低各 4 个后取均值；饱和保留 4095，失败返回 false；高位跌落沿输出诊断日志。 */
static bool prv_read_pressure_channel(bsp_pressure_channel_t channel, int32_t *raw, bool *saturated)
{
    const bool is_channel_a = channel == BSP_PRESSURE_CHANNEL_A;
    int32_t   *last_raw     = is_channel_a ? &last_pressure_raw_a_ : &last_pressure_raw_b_;
    int        samples[PRESSURE_FILM_SAMPLE_COUNT];
    uint32_t   sum_raw            = 0U;
    uint8_t    successful_samples = 0U;
    bool       retried            = false;

    *raw       = -1;
    *saturated = false;
    while (successful_samples < PRESSURE_FILM_SAMPLE_COUNT) {
        int sample = -1;
        if (!bsp_pressure_film_read_raw(channel, &sample) || sample < 0) {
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

/** @copydoc od2_pressure_device_read */
bool od2_pressure_device_read(od2_pressure_sample_t *sample)
{
    if (sample == NULL) {
        return false;
    }
    *sample = (od2_pressure_sample_t){ .raw_a = -1, .raw_b = -1 };

    bool       channel_a_saturated = false;
    bool       channel_b_saturated = false;
    const bool channel_a_valid =
        prv_read_pressure_channel(BSP_PRESSURE_CHANNEL_A, &sample->raw_a, &channel_a_saturated);
    const bool channel_b_valid =
        prv_read_pressure_channel(BSP_PRESSURE_CHANNEL_B, &sample->raw_b, &channel_b_saturated);

    if (channel_a_saturated) {
        sample->saturated_mask |= OD2_PRESSURE_CHANNEL_A_MASK;
    }
    if (channel_b_saturated) {
        sample->saturated_mask |= OD2_PRESSURE_CHANNEL_B_MASK;
    }
    if (channel_a_valid) {
        sample->valid_mask |= OD2_PRESSURE_CHANNEL_A_MASK;
    }
    if (channel_b_valid) {
        sample->valid_mask |= OD2_PRESSURE_CHANNEL_B_MASK;
    }
    return channel_a_valid && channel_b_valid;
}
