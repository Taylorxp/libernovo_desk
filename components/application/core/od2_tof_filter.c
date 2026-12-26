/** @file od2_tof_filter.c @brief 三帧距离中值与明确近障优先，保持原新鲜度策略。 */
#include "od2_tof_filter.h"

#include <math.h>

enum {
    CONTROL_TOF_SAMPLE_MAX_AGE_MS = 200U
};

void od2_tof_filter_reset(od2_tof_filter_t *filter)
{
    filter->count     = 0U;
    filter->sample_ms = 0U;
}

bool od2_tof_filter_update(
    od2_tof_filter_t *filter, const od2_tof_status_t *status, float *distance_mm, bool *too_close, uint32_t now_ms)
{
    if (!status || !distance_mm || !too_close) {
        od2_tof_filter_reset(filter);
        return false;
    }
    bool     has_sample           = false;
    bool     is_nearest_too_close = false;
    float    nearest_mm           = NAN;
    uint32_t nearest_sampled_ms   = 0U;
    /* 遍历全部已安装槽位并取最近有效距离，明确近障优先于毫米值。 */
    for (size_t index = 0U; index < status->slot_count; ++index) {
        const od2_tof_slot_t *slot = &status->slots[index];
        if (!slot->sample_present || !slot->ready || now_ms - slot->sampled_ms > CONTROL_TOF_SAMPLE_MAX_AGE_MS) {
            continue;
        }
        if (slot->too_close) {
            is_nearest_too_close = true;
            nearest_sampled_ms   = slot->sampled_ms;
            has_sample           = true;
            break;
        }
        if (slot->distance_valid && isfinite(slot->distance_mm) && (!has_sample || slot->distance_mm < nearest_mm)) {
            nearest_mm         = slot->distance_mm;
            nearest_sampled_ms = slot->sampled_ms;
            has_sample         = true;
        }
    }
    if (!has_sample) {
        od2_tof_filter_reset(filter);
        return false;
    }
    if (is_nearest_too_close) {
        od2_tof_filter_reset(filter);
        *too_close   = true;
        *distance_mm = 0.0F;
        return true;
    }
    /* 仅在新帧到达时推进历史，20 ms 轮询重复读到同一帧不会重复计数。 */
    if (filter->count == 0U || nearest_sampled_ms != filter->sample_ms) {
        if (filter->count < CONTROL_TOF_HISTORY_FRAMES) {
            ++filter->count;
        }
        for (size_t index = filter->count - 1U; index > 0U; --index) {
            filter->mm[index] = filter->mm[index - 1U];
        }
        filter->mm[0]     = nearest_mm;
        filter->sample_ms = nearest_sampled_ms;
    }
    if (filter->count < CONTROL_TOF_HISTORY_FRAMES) {
        return false;
    }
    float sorted[CONTROL_TOF_HISTORY_FRAMES];
    for (size_t index = 0U; index < CONTROL_TOF_HISTORY_FRAMES; ++index) {
        sorted[index] = filter->mm[index];
    }
    for (size_t left = 0U; left + 1U < CONTROL_TOF_HISTORY_FRAMES; ++left) {
        for (size_t right = left + 1U; right < CONTROL_TOF_HISTORY_FRAMES; ++right) {
            if (sorted[right] < sorted[left]) {
                const float temporary = sorted[left];
                sorted[left]          = sorted[right];
                sorted[right]         = temporary;
            }
        }
    }
    *too_close   = false;
    *distance_mm = sorted[CONTROL_TOF_HISTORY_FRAMES / 2U];
    return true;
}
