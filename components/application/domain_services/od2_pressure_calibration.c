/** @file od2_pressure_calibration.c @brief 连续稳定窗口、截尾均值和手动候选事务；不持有运动状态。 */
#include "od2_pressure_calibration.h"

#include "app_log.h"
#include "od2_pressure_signal.h"

enum {
    PRESSURE_FILM_CALIBRATION_RETAINED          = 8,
    PRESSURE_FILM_MANUAL_CALIBRATION_TIMEOUT_MS = 2000,
};

static const char *TAG = "pressure_guard";

void od2_pressure_calibration_reset(pressure_film_calibration_t *calibration)
{
    const uint16_t baseline_raw = calibration->baseline_raw;
    const bool     ready        = calibration->ready;

    *calibration = (pressure_film_calibration_t){ .baseline_raw = baseline_raw, .ready = ready };
}

bool od2_pressure_calibration_update(
    pressure_film_calibration_t *calibration, int32_t raw, int32_t max_span_raw, uint32_t now_ms,
    const char *channel_name, uint32_t *reset_log_ms)
{
    if (!od2_pressure_raw_present(raw)) {
        od2_pressure_calibration_reset(calibration);
        return false;
    }
    const uint16_t raw_value = (uint16_t)raw;
    if (calibration->stable_ready && (raw > (int32_t)calibration->stable_raw + max_span_raw ||
                                      raw + max_span_raw < (int32_t)calibration->stable_raw)) {
        od2_pressure_calibration_reset(calibration);
    }
    if (calibration->sample_count == 0U) {
        calibration->min_raw = raw_value;
        calibration->max_raw = raw_value;
    }
    if (raw_value < calibration->min_raw) {
        calibration->min_raw = raw_value;
    }
    if (raw_value > calibration->max_raw) {
        calibration->max_raw = raw_value;
    }
    const uint32_t span_raw = (uint32_t)calibration->max_raw - calibration->min_raw;
    if (span_raw > (uint32_t)max_span_raw) {
        /* 窗口极差超限时重置并限频记录原因，便于排查候选长期无法完成导致的基线不更新。 */
        if ((*reset_log_ms) == 0U || now_ms - (*reset_log_ms) >= 1000U) {
            (*reset_log_ms) = now_ms;
            /* 诊断日志：提升到 INFO 以确认候选窗口是否因极差超限被重置。 */
            APP_LOGI(
                TAG, "Pressure calibration window reset channel=%s reason=span span=%lu max_span=%ld raw=%ld",
                channel_name, (unsigned long)span_raw, (long)max_span_raw, (long)raw);
        }
        od2_pressure_calibration_reset(calibration);
        calibration->min_raw = raw_value;
        calibration->max_raw = raw_value;
    }
    calibration->sum_raw += raw_value;
    ++calibration->sample_count;
    if (calibration->sample_count < PRESSURE_FILM_CALIBRATION_SAMPLES) {
        return false;
    }
    const uint16_t candidate_raw = (uint16_t)((calibration->sum_raw - calibration->min_raw - calibration->max_raw +
                                               PRESSURE_FILM_CALIBRATION_RETAINED / 2U) /
                                              PRESSURE_FILM_CALIBRATION_RETAINED);

    od2_pressure_calibration_reset(calibration);
    calibration->stable_sampled_ms = now_ms;
    calibration->stable_raw        = candidate_raw;
    calibration->stable_ready      = true;
    return true;
}

void od2_pressure_calibration_commit(pressure_film_calibration_t *calibration)
{
    if (!calibration->stable_ready) {
        return;
    }
    if (calibration->ready && calibration->stable_raw == calibration->baseline_raw) {
        return;
    }
    const uint16_t previous_raw = calibration->baseline_raw;
    const bool     recovered_from_low =
        calibration->ready && previous_raw < PRESSURE_FILM_RAW_MAX && calibration->stable_raw == PRESSURE_FILM_RAW_MAX;

    calibration->baseline_raw = calibration->stable_raw;
    calibration->ready        = true;
    APP_LOGI(
        TAG, "Pressure baseline updated previous=%u current=%u saturated=%u", (unsigned)previous_raw,
        (unsigned)calibration->stable_raw, (unsigned)(calibration->stable_raw == PRESSURE_FILM_RAW_MAX));
    if (recovered_from_low) {
        /* 低基准恢复满量程时单独打印日志，确认空载状态已自动解除低基准锁死。 */
        APP_LOGI(
            TAG, "Pressure baseline recovered from low value previous=%u current=%u", (unsigned)previous_raw,
            (unsigned)calibration->stable_raw);
    }
}

void od2_pressure_calibration_fail(
    pressure_film_calibration_t *calibration, pressure_film_manual_calibration_t *manual, const char *channel_name,
    const char *reason)
{
    if (!manual->active) {
        return;
    }
    manual->active     = false;
    manual->started_ms = 0U;
    od2_pressure_calibration_reset(calibration);
    APP_LOGW(
        TAG, "Pressure calibration failed channel=%s reason=%s baseline=%d", channel_name, reason,
        calibration->ready ? (int)calibration->baseline_raw : -1);
}

void od2_pressure_calibration_manual_step(
    pressure_film_calibration_t *calibration, pressure_film_manual_calibration_t *manual, const char *channel_name,
    bool completed, uint32_t now_ms)
{
    if (!manual->active) {
        return;
    }
    if (manual->started_ms == 0U) {
        manual->started_ms = now_ms;
    }
    if (completed) {
        if (!calibration->stable_ready) {
            od2_pressure_calibration_fail(calibration, manual, channel_name, "saturated");
            return;
        }
        const uint16_t previous_raw   = calibration->baseline_raw;
        const bool     previous_ready = calibration->ready;

        calibration->baseline_raw = calibration->stable_raw;
        calibration->ready        = true;
        manual->active            = false;
        manual->started_ms        = 0U;
        APP_LOGI(
            TAG, "Pressure calibration done channel=%s previous=%d current=%u", channel_name,
            previous_ready ? (int)previous_raw : -1, (unsigned)calibration->stable_raw);
        return;
    }
    if (now_ms - manual->started_ms >= PRESSURE_FILM_MANUAL_CALIBRATION_TIMEOUT_MS) {
        od2_pressure_calibration_fail(calibration, manual, channel_name, "timeout");
    }
}
