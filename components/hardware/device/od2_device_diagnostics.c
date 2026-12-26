/** @file od2_device_diagnostics.c @brief 将设备内部只读诊断投影至接入契约。 */
#include "od2_device_diagnostics.h"

#include "od2_tof_service.h"
#include "od2_tray_device.h"
#include <stdio.h>

static const char *homing_phase_name(od2_tray_homing_phase_t value)
{
    switch (value) {
    case OD2_TRAY_HOMING_NOT_STARTED:
        return "not-started";
    case OD2_TRAY_HOMING_WAITING:
        return "waiting";
    case OD2_TRAY_HOMING_SEEKING:
        return "seeking";
    case OD2_TRAY_HOMING_LIMIT_SETTLING:
        return "limit-settling";
    case OD2_TRAY_HOMING_DONE:
        return "done";
    case OD2_TRAY_HOMING_FAILED:
        return "failed";
    case OD2_TRAY_HOMING_RECOVERING:
        return "recovering";
    case OD2_TRAY_HOMING_UNKNOWN:
        return "unknown";
    default:
        return "unknown";
    }
}

void od2_device_diagnostics_read(od2_device_diagnostic_t *out)
{
    if (!out)
        return;
    *out = (od2_device_diagnostic_t){ 0 };
    od2_tray_rx_stats_t tray;
    od2_tray_device_rx_statistics(&tray);
    out->tray_valid_frames    = tray.valid_frames;
    out->tray_discarded_bytes = tray.discarded_bytes;
    out->tray_resync_events   = tray.resync_events;
    out->tray_read_errors     = tray.read_errors;
    out->tray_last_valid_ms   = tray.last_valid_ms;
    od2_tray_homing_diagnostic_t homing;
    if (od2_tray_device_homing_diagnostic(&homing)) {
        out->homing_available  = true;
        out->homing_sampled_ms = homing.sampled_ms;
        (void)snprintf(out->homing_phase, sizeof(out->homing_phase), "%s", homing_phase_name(homing.phase));
        (void)snprintf(
            out->homing_reason, sizeof(out->homing_reason), "%s", homing.last_reason ? homing.last_reason : "none");
    }
    if (!od2_tof_service_get_status(&out->tof))
        return;
    const size_t capacity = sizeof(out->tof_health) / sizeof(out->tof_health[0]);
    if (out->tof.slot_count > capacity)
        return;
    out->tof_available = true;
    for (size_t i = 0; i < out->tof.slot_count; ++i) {
        od2_tof_slot_health_t health;
        if (od2_tof_service_slot_health(i, &health)) {
            out->tof_health[i] = (od2_diag_tof_slot_health_t){
                .health_valid    = true,
                .attempts        = health.attempts,
                .read_failures   = health.read_failures,
                .not_ready       = health.not_ready,
                .no_new_frame    = health.no_new_frame,
                .new_frames      = health.new_frames,
                .valid_ranges    = health.valid_ranges,
                .last_attempt_ms = health.last_attempt_ms,
                .last_frame_ms   = health.last_frame_ms,
                .last_valid_ms   = health.last_valid_ms,
            };
        }
    }
}
