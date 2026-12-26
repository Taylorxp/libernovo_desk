/** @file od2_device_diagnostic_contract.h @brief USB 读取的设备诊断值，不含驱动句柄与具体协议类型。 */
#pragma once

#include "od2_observation.h"

/** @brief 每槽独立采样证据；health_valid 为 false 时不解释其余计数。 */
typedef struct od2_diag_tof_slot_health {
    bool     health_valid;
    uint32_t attempts, read_failures, not_ready, no_new_frame, new_frames, valid_ranges;
    uint32_t last_attempt_ms, last_frame_ms, last_valid_ms;
} od2_diag_tof_slot_health_t;

/** @brief 仅 USB 诊断请求时复制；各设备的快照并不保证同一个物理时刻。 */
typedef struct od2_device_diagnostic {
    bool                       tof_available;
    bool                       homing_available;
    uint32_t                   homing_sampled_ms;
    char                       homing_phase[24];
    char                       homing_reason[64];
    od2_tof_status_t           tof;
    od2_diag_tof_slot_health_t tof_health[3];
    uint32_t tray_valid_frames, tray_discarded_bytes, tray_resync_events, tray_read_errors, tray_last_valid_ms;
} od2_device_diagnostic_t;

/** @brief 组合根注入只读设备诊断回调；不得启动测距、串口查询或修改设备。 */
typedef void (*od2_device_diag_read_t)(od2_device_diagnostic_t *out);
