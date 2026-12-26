/**
 * @file bsp_pressure_film.c
 * @brief 双路压力膜 ADC 资源与原始采样。
 */
#include "bsp_pressure_film.h"

#include <stddef.h>

#include "esp_adc/adc_oneshot.h"

static bool                      pressure_ready_;
static adc_oneshot_unit_handle_t adc_handle_;

void bsp_pressure_film_deinit(void)
{
    pressure_ready_ = false;
    if (adc_handle_ != NULL && adc_oneshot_del_unit(adc_handle_) == ESP_OK) {
        adc_handle_ = NULL;
    }
}

/** 压力膜 ADC 固定映射：A=GPIO16/ADC2 通道 5，B=GPIO15/ADC2 通道 4。 */
enum {
    PRESSURE_FILM_ADC_CHANNEL_A = ADC_CHANNEL_5,
    PRESSURE_FILM_ADC_CHANNEL_B = ADC_CHANNEL_4,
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

/** @brief 仅执行一次板级 ADC 转换，样本数、滤波与饱和由设备层判断。 */
bool bsp_pressure_film_read_raw(bsp_pressure_channel_t channel, int *raw)
{
    if (!raw || !pressure_ready_ || adc_handle_ == NULL ||
        (channel != BSP_PRESSURE_CHANNEL_A && channel != BSP_PRESSURE_CHANNEL_B))
        return false;
    const adc_channel_t adc_channel =
        channel == BSP_PRESSURE_CHANNEL_A ? PRESSURE_FILM_ADC_CHANNEL_A : PRESSURE_FILM_ADC_CHANNEL_B;
    return adc_oneshot_read(adc_handle_, adc_channel, raw) == ESP_OK && *raw >= 0;
}
