/** @file tof_filter.h @brief 两种 TOF 运动策略共用的三帧中值算法，各自拥有历史上下文。 */
#pragma once
#include "app_observation.h"

enum {
    CONTROL_TOF_HISTORY_FRAMES = 3U
};
typedef struct tof_filter {
    float    mm[CONTROL_TOF_HISTORY_FRAMES];
    size_t   count;
    uint32_t sample_ms;
    uint32_t max_age_ms; /**< 零使用原 200 ms，允许各策略独立配置。 */
} tof_filter_t;
typedef struct app_distance_sample {
    float    distance_mm;
    bool     too_close;
    uint32_t sampled_ms;
    uint32_t sample_sequence;
} app_distance_sample_t;
typedef struct tof_filter_input {
    const tof_slot_t *slots;
    size_t            slot_count;
    uint32_t          now_ms;
} tof_filter_input_t;

void tof_filter_reset(tof_filter_t *filter);
/** @brief 近障立即返回，其他距离仅在新鲜不同采样时刻累计三帧，保留选中样本的标识。 */
bool tof_filter_sample(tof_filter_t *filter, const tof_filter_input_t *input, app_distance_sample_t *sample);
