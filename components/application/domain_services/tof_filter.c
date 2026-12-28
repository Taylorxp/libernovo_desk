/** @file tof_filter.c @brief 最近新鲜距离、近障与中值选择纯算法；不操作业务或设备。 */
#include "tof_filter.h"
#include <math.h>

void tof_filter_reset(tof_filter_t *filter)
{
    filter->count     = 0U;
    filter->sample_ms = 0U;
}

/** @brief 选取最近可用物理样本，近障优先于毫米值。 */
static bool nearest(const tof_filter_input_t *input, uint32_t age, app_distance_sample_t *sample)
{
    bool found = false;
    for (size_t i = 0U; i < input->slot_count; ++i) {
        const tof_slot_t *slot = &input->slots[i];
        if (!slot->sample_present || !slot->ready || input->now_ms - slot->sampled_ms > age)
            continue;
        if (slot->too_close) {
            *sample = (app_distance_sample_t){ .too_close       = true,
                                               .sampled_ms      = slot->sampled_ms,
                                               .sample_sequence = slot->sample_sequence };
            return true;
        }
        if (slot->distance_valid && isfinite(slot->distance_mm) &&
            (!found || slot->distance_mm < sample->distance_mm)) {
            *sample = (app_distance_sample_t){ .distance_mm     = slot->distance_mm,
                                               .sampled_ms      = slot->sampled_ms,
                                               .sample_sequence = slot->sample_sequence };
            found   = true;
        }
    }
    return found;
}

bool tof_filter_sample(tof_filter_t *filter, const tof_filter_input_t *input, app_distance_sample_t *sample)
{
    if (!input || !sample || !input->slots || !nearest(input, filter->max_age_ms ? filter->max_age_ms : 200U, sample)) {
        tof_filter_reset(filter);
        return false;
    }
    if (sample->too_close) {
        tof_filter_reset(filter);
        return true;
    }
    if (!filter->count || sample->sampled_ms != filter->sample_ms) {
        if (filter->count < CONTROL_TOF_HISTORY_FRAMES)
            ++filter->count;
        for (size_t i = filter->count - 1U; i > 0U; --i)
            filter->mm[i] = filter->mm[i - 1U];
        filter->mm[0]     = sample->distance_mm;
        filter->sample_ms = sample->sampled_ms;
    }
    if (filter->count < CONTROL_TOF_HISTORY_FRAMES)
        return false;
    float lo = filter->mm[0], mid = filter->mm[1], hi = filter->mm[2];
    if (lo > mid) {
        float temp = lo;
        lo         = mid;
        mid        = temp;
    }
    if (mid > hi) {
        float temp = mid;
        mid        = hi;
        hi         = temp;
    }
    if (lo > mid)
        mid = lo;
    sample->distance_mm = mid;
    return true;
}
