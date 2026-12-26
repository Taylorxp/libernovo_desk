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

/** 压力膜通道位掩码，适用于有效位和饱和位。 */
enum {
    BSP_PRESSURE_FILM_CHANNEL_A_MASK = 1U << 0, /**< A 路，GPIO16/ADC2 通道 5。 */
    BSP_PRESSURE_FILM_CHANNEL_B_MASK = 1U << 1, /**< B 路，GPIO15/ADC2 通道 4。 */
};

/** 压力膜本次双路原始计数、有效位和饱和位。 */
typedef struct bsp_pressure_film_sample {
    int32_t raw_a;          /**< A 路 ADC 计数；未取得为 -1，饱和保留 4095。 */
    int32_t raw_b;          /**< B 路 ADC 计数；未取得为 -1，饱和保留 4095。 */
    uint8_t valid_mask;     /**< 未饱和且 32 次转换均成功的通道位。 */
    uint8_t saturated_mask; /**< 本轮达到 12-bit 满量程的通道位。 */
} bsp_pressure_film_sample_t;

/** 初始化独立 ADC 资源；允许清理后重试。 */
bool bsp_pressure_film_init(void);
/** 停止采样并释放 ADC 资源。 */
void bsp_pressure_film_deinit(void);

/**
 * @brief 读取压力膜 A/B 双路原始计数。
 *
 * @param[out] sample 非空时总是写入本次结果；未取得的计数为 -1。
 * @return 两路均完成 32 次未饱和转换时返回 true。
 * @note 每路允许一次转换失败重试；A/B 单路失败不影响另一路读取。
 *       只能在任务上下文调用，不得在 ISR 中调用。
 */
bool bsp_pressure_film_read(bsp_pressure_film_sample_t *sample);

#ifdef __cplusplus
}
#endif
