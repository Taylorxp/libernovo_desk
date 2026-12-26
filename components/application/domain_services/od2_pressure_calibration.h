/** @file od2_pressure_calibration.h @brief 独立通道空载基准候选与手动校准状态。 */
#pragma once
#include <stdbool.h>
#include <stdint.h>

enum {
    PRESSURE_FILM_CALIBRATION_SAMPLES    = 10,
    PRESSURE_FILM_CALIBRATION_SPAN_A_RAW = 128,
    PRESSURE_FILM_CALIBRATION_SPAN_B_RAW = 256,
};

typedef struct pressure_film_calibration {
    uint32_t stable_sampled_ms; /**< 最近完整候选窗口结束时刻。 */
    uint32_t sum_raw;           /**< 当前窗口累计计数。 */
    uint16_t baseline_raw;      /**< 已确认空载基准。 */
    uint16_t min_raw;           /**< 当前窗口最小值。 */
    uint16_t max_raw;           /**< 当前窗口最大值。 */
    uint16_t stable_raw;        /**< 最近完整候选均值。 */
    uint8_t  sample_count;      /**< 连续稳定样本数。 */
    bool     ready;             /**< 空载基准已建立。 */
    bool     stable_ready;      /**< 最近完整候选可消费，饱和候选是否提交由基准状态决定。 */
} pressure_film_calibration_t;

/** 单路手动空载校准状态，与自动基准候选窗口并行。 */
typedef struct pressure_film_manual_calibration {
    uint32_t started_ms; /**< 校准窗口起点，0 表示等待首个控制拍。 */
    bool     active;     /**< 手动校准进行中。 */
} pressure_film_manual_calibration_t;

void od2_pressure_calibration_reset(pressure_film_calibration_t *calibration);
bool od2_pressure_calibration_update(
    pressure_film_calibration_t *calibration, int32_t raw, int32_t max_span_raw, uint32_t now_ms,
    const char *channel_name, uint32_t *reset_log_ms);
void od2_pressure_calibration_commit(pressure_film_calibration_t *calibration);
void od2_pressure_calibration_fail(
    pressure_film_calibration_t *calibration, pressure_film_manual_calibration_t *manual, const char *channel_name,
    const char *reason);
void od2_pressure_calibration_manual_step(
    pressure_film_calibration_t *calibration, pressure_film_manual_calibration_t *manual, const char *channel_name,
    bool completed, uint32_t now_ms);
