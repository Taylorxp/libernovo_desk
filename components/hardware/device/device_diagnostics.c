/** @file device_diagnostics.c @brief 将设备内部只读诊断投影至接入契约。 */
#include "device_diagnostics.h"

#include "tof_service.h"
#include "tray_device.h"
#include <stdio.h>

static const char *homing_phase_name(tray_homing_phase_t value)
{
    switch (value) {
    case APP_TRAY_HOMING_NOT_STARTED:
        return "not-started";
    case APP_TRAY_HOMING_WAITING:
        return "waiting";
    case APP_TRAY_HOMING_SEEKING:
        return "seeking";
    case APP_TRAY_HOMING_LIMIT_SETTLING:
        return "limit-settling";
    case APP_TRAY_HOMING_DONE:
        return "done";
    case APP_TRAY_HOMING_FAILED:
        return "failed";
    case APP_TRAY_HOMING_RECOVERING:
        return "recovering";
    case APP_TRAY_HOMING_UNKNOWN:
        return "unknown";
    default:
        return "unknown";
    }
}

void device_diagnostics_read(device_diagnostic_t *out)
{
    if (!out)
        return;
    *out = (device_diagnostic_t){ 0 };
    tray_rx_stats_t tray;
    tray_device_rx_statistics(&tray);
    out->tray_valid_frames    = tray.valid_frames;
    out->tray_discarded_bytes = tray.discarded_bytes;
    out->tray_resync_events   = tray.resync_events;
    out->tray_read_errors     = tray.read_errors;
    out->tray_last_valid_ms   = tray.last_valid_ms;
    tray_homing_diagnostic_t homing;
    if (tray_device_homing_diagnostic(&homing)) {
        out->homing_available  = true;
        out->homing_sampled_ms = homing.sampled_ms;
        (void)snprintf(out->homing_phase, sizeof(out->homing_phase), "%s", homing_phase_name(homing.phase));
        (void)snprintf(
            out->homing_reason, sizeof(out->homing_reason), "%s", homing.last_reason ? homing.last_reason : "none");
    }
    if (!tof_service_get_status(&out->tof))
        return;
    const size_t capacity = sizeof(out->tof_health) / sizeof(out->tof_health[0]);
    if (out->tof.slot_count > capacity)
        return;
    out->tof_available = true;
    for (size_t i = 0; i < out->tof.slot_count; ++i) {
        tof_slot_health_t health;
        if (tof_service_slot_health(i, &health)) {
            out->tof_health[i] = (app_diag_tof_slot_health_t){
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
