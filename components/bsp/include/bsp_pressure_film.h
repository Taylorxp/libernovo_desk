/**
 * @file bsp_pressure_film.h
 * @brief 提供压力膜 A/B 双路 ADC 原始计数读取接口。
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 板级双路 ADC 通道标识，不携带产品采样次数或饱和判据。 */
typedef enum bsp_pressure_channel {
    BSP_PRESSURE_CHANNEL_A,
    BSP_PRESSURE_CHANNEL_B,
} bsp_pressure_channel_t;

bool bsp_pressure_film_init(void);
void bsp_pressure_film_deinit(void);
/** @brief 单次 ADC 转换；只返回原始计数和 SDK 成功状态。 */
bool bsp_pressure_film_read_raw(bsp_pressure_channel_t channel, int *raw);

#ifdef __cplusplus
}
#endif
