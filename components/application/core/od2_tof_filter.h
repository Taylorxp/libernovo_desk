/** @file od2_tof_filter.h @brief 非随动 TOF 新鲜帧选择与三帧中值历史，不执行运动输出。 */
#pragma once

#include "od2_observation.h"
#include <stddef.h>

enum {
    CONTROL_TOF_HISTORY_FRAMES = 3U
};

typedef struct od2_tof_filter {
    float    mm[CONTROL_TOF_HISTORY_FRAMES];
    size_t   count;
    uint32_t sample_ms;
} od2_tof_filter_t;

void od2_tof_filter_reset(od2_tof_filter_t *filter);
bool od2_tof_filter_update(
    od2_tof_filter_t *filter, const od2_tof_status_t *status, float *distance_mm, bool *too_close, uint32_t now_ms);
