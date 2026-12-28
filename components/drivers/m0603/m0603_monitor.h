/** @file m0603_monitor.h @brief 速度环遇阻及位置进度保护的独立监测上下文。 */
#pragma once
#include "drv_m0603_link.h"
#include "drv_m0603b223_motor.h"

typedef struct m0603_monitor {
    uint32_t motion_deceleration_um;
    float    stall_reference_mm;
    uint32_t stall_started_ms;
    bool     stall_tracking;
    uint8_t  bus_stall_sample_count;
    uint32_t bus_stall_sequence;
    bool     progress_tracking;
    bool     progress_seen_motion;
    bool     progress_raw_tracking;
    bool     speed_recovery_requested;
    float    progress_reference_mm;
    int64_t  progress_reference_ticks;
    uint32_t progress_since_ms;
} m0603_monitor_t;

typedef struct m0603_monitor_target {
    float    position_mm;
    uint32_t deceleration_um;
    uint32_t now_ms;
    bool     ordinary;
} m0603_monitor_target_t;

typedef struct m0603_monitor_input {
    const drv_m0603_snapshot_t *snapshot;
    const drv_m0603_config_t   *config;
    bool (*stop)(drv_m0603b223_speed_loop_stop_reason_t reason);
    void (*failure)(drv_m0603_motion_failure_t failure);
    void (*latch_outer)(void);
} m0603_monitor_input_t;

/** @brief 新受理目标只在首次推进时建立参考，连续随动不重置母线计数。 */
void m0603_monitor_target(m0603_monitor_t *state, const m0603_monitor_target_t *target);
/** @brief 停止或回零请求终止原推进监测；不虚构机械停稳。 */
void m0603_monitor_stop(m0603_monitor_t *state, bool clear_deceleration);
/** @brief 依据同一反馈与配置推进母线/外端/进度保护，顺序与原算法一致。 */
void m0603_monitor_step(m0603_monitor_t *state, const m0603_monitor_input_t *input, uint32_t now_ms);
