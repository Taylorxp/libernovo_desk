/** @file od2_pressure_signal.h @brief 单通道压力膜原始、七点中值与 Q8 滤波状态。 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

enum {
    PRESSURE_FILM_MEDIAN_HISTORY_COUNT = 6,
    PRESSURE_FILM_RAW_MAX              = 4095,
};

typedef struct od2_pressure_signal {
    int32_t filtered_q8;
    int32_t history[PRESSURE_FILM_MEDIAN_HISTORY_COUNT];
    int32_t raw;
} od2_pressure_signal_t;

/** @brief ADC 原始值是否存在，4095 仍为可观察饱和值。 */
bool od2_pressure_raw_present(int32_t raw);
/** @brief 清除滤波历史；上次原始值由下一次更新覆盖。 */
void od2_pressure_signal_reset(od2_pressure_signal_t *signal);
/** @brief 推进一次中值和 Q8 低通，输入无效即失效。 */
void od2_pressure_signal_update(od2_pressure_signal_t *signal, int32_t raw);
/** @brief 返回四舍五入后的滤波计数。 */
int32_t od2_pressure_signal_filtered(const od2_pressure_signal_t *signal);
