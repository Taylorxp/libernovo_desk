/** @file od2_pressure_signal.c @brief 压力信号滤波；与 ADC、校准和保护事务无关。 */
#include "od2_pressure_signal.h"

#include <stddef.h>

enum {
    PRESSURE_FILM_FILTER_SCALE   = 256,
    PRESSURE_FILM_FILTER_DIVISOR = 2,
};

bool od2_pressure_raw_present(int32_t raw)
{
    return raw >= 0 && raw <= PRESSURE_FILM_RAW_MAX;
}

static int32_t prv_median7(const int32_t *history, int32_t raw)
{
    int32_t values[PRESSURE_FILM_MEDIAN_HISTORY_COUNT + 1U];
    for (size_t i = 0U; i < PRESSURE_FILM_MEDIAN_HISTORY_COUNT; ++i) {
        values[i] = history[i];
    }
    values[PRESSURE_FILM_MEDIAN_HISTORY_COUNT] = raw;
    for (size_t i = 1U; i <= PRESSURE_FILM_MEDIAN_HISTORY_COUNT; ++i) {
        const int32_t current = values[i];
        size_t        j       = i;
        while (j > 0U && values[j - 1U] > current) {
            values[j] = values[j - 1U];
            --j;
        }
        values[j] = current;
    }
    return values[PRESSURE_FILM_MEDIAN_HISTORY_COUNT / 2U];
}

static int32_t prv_update_median(int32_t *history, int32_t raw)
{
    bool window_ready = od2_pressure_raw_present(raw);
    for (size_t i = 0U; i < PRESSURE_FILM_MEDIAN_HISTORY_COUNT; ++i) {
        if (!od2_pressure_raw_present(history[i])) {
            window_ready = false;
        }
    }
    if (!window_ready) {
        for (size_t i = 0U; i < PRESSURE_FILM_MEDIAN_HISTORY_COUNT; ++i) {
            history[i] = raw;
        }
        return raw;
    }
    const int32_t median_raw = prv_median7(history, raw);
    for (size_t i = 0U; i + 1U < PRESSURE_FILM_MEDIAN_HISTORY_COUNT; ++i) {
        history[i] = history[i + 1U];
    }
    history[PRESSURE_FILM_MEDIAN_HISTORY_COUNT - 1U] = raw;
    return median_raw;
}

static int32_t prv_update_filter(int32_t previous_q8, int32_t raw)
{
    if (!od2_pressure_raw_present(raw)) {
        return -1;
    }
    const int32_t next_q8 = raw * PRESSURE_FILM_FILTER_SCALE;
    return previous_q8 < 0 ? next_q8 : previous_q8 + (next_q8 - previous_q8) / PRESSURE_FILM_FILTER_DIVISOR;
}

void od2_pressure_signal_reset(od2_pressure_signal_t *signal)
{
    signal->filtered_q8 = -1;
    for (size_t i = 0U; i < PRESSURE_FILM_MEDIAN_HISTORY_COUNT; ++i)
        signal->history[i] = -1;
}

void od2_pressure_signal_update(od2_pressure_signal_t *signal, int32_t raw)
{
    signal->raw          = raw;
    const int32_t median = prv_update_median(signal->history, raw);
    signal->filtered_q8  = prv_update_filter(signal->filtered_q8, median);
}

int32_t od2_pressure_signal_filtered(const od2_pressure_signal_t *signal)
{
    const int32_t filtered_q8 = signal->filtered_q8;
    return filtered_q8 < 0 ? -1 : (filtered_q8 + PRESSURE_FILM_FILTER_SCALE / 2) / PRESSURE_FILM_FILTER_SCALE;
}
