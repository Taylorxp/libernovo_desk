/** @file od2_control_diagnostic_console.c @brief Control 事务只读诊断，包括压力、维护许可及配置。 */
#include "od2_control_diagnostic_console.h"

#include <stdio.h>

#include "od2_exchange.h"
#include "od2_maintenance.h"
#include "od2_trace_console.h"
#include "osal_api.h"

static const char *pressure_phase_name(od2_pressure_phase_t value)
{
    switch (value) {
    case OD2_PRESSURE_PHASE_IDLE:
        return "idle";
    case OD2_PRESSURE_PHASE_RETRACTING:
        return "retracting";
    case OD2_PRESSURE_PHASE_STOPPING_TRAY:
        return "stopping-tray";
    case OD2_PRESSURE_PHASE_FAILED:
        return "failed";
    default:
        return "unknown";
    }
}

static const char *pressure_reason_name(od2_pressure_failure_t value)
{
    switch (value) {
    case OD2_PRESSURE_FAILURE_NONE:
        return "none";
    case OD2_PRESSURE_FAILURE_PRESSURE_UNAVAILABLE:
        return "pressure-unavailable";
    case OD2_PRESSURE_FAILURE_DESK_FAULT:
        return "desk-fault";
    case OD2_PRESSURE_FAILURE_RETRACT_TIMEOUT:
        return "retract-timeout";
    case OD2_PRESSURE_FAILURE_DESK_FEEDBACK:
        return "desk-feedback";
    case OD2_PRESSURE_FAILURE_RETRACT_INEFFECTIVE:
        return "retract-ineffective";
    case OD2_PRESSURE_FAILURE_TRAY_FAULT:
        return "tray-fault";
    case OD2_PRESSURE_FAILURE_TRAY_STOP_TIMEOUT:
        return "tray-stop-timeout";
    default:
        return "unknown";
    }
}

/** @brief 已发布的压力保护事务首因；历史故障不是当前故障。 */
void od2_diagnostic_print_pressure(const od2_pressure_diagnostic_t *pressure)
{
    if (!pressure->started) {
        printf("pressure.diagnostic: started=0\r\n");
        return;
    }
    printf(
        "pressure.diagnostic: started=1 phase=%s last_failure=%s last_failure_ms=%lu last_failure_mask=0x%02x "
        "trigger_mask=0x%02x rearm_mask=0x%02x candidate_mask=0x%02x confirm_count=%u calibrating_mask=0x%02x "
        "baseline_ready_mask=0x%02x sample_present_mask=0x%02x enabled=%u sample_fresh=%u",
        pressure_phase_name(pressure->phase), pressure_reason_name(pressure->last_failure),
        (unsigned long)pressure->last_failure_ms, pressure->last_failure_trigger_mask, pressure->trigger_mask,
        pressure->rearm_mask, pressure->candidate_mask, pressure->confirm_count, pressure->calibrating_mask,
        pressure->baseline_ready_mask, pressure->sample_present_mask, pressure->protection_enabled,
        pressure->sample_fresh);
    if (pressure->sample_age_ms != UINT32_MAX)
        printf(" sample_age_ms=%lu", (unsigned long)pressure->sample_age_ms);
    else
        printf(" sample_age_ms=unavailable");
    printf("\r\n");
}

static const char *maintenance_phase_name(od2_maintenance_phase_t value)
{
    switch (value) {
    case OD2_MAINTENANCE_IDLE:
        return "idle";
    case OD2_MAINTENANCE_REQUESTED:
        return "requested";
    case OD2_MAINTENANCE_GRANTED:
        return "granted";
    case OD2_MAINTENANCE_DENIED:
        return "denied";
    case OD2_MAINTENANCE_REVOKED:
        return "revoked";
    default:
        return "unknown";
    }
}

static const char *maintenance_reason_name(od2_maintenance_reason_t value)
{
    switch (value) {
    case OD2_MAINT_REASON_NONE:
        return "none";
    case OD2_MAINT_REASON_PERSISTENCE_PENDING:
        return "persistence-pending";
    case OD2_MAINT_REASON_CONTROL_BUSY:
        return "control-busy";
    case OD2_MAINT_REASON_TRAY_HOMING:
        return "tray-homing";
    case OD2_MAINT_REASON_PRESSURE_GUARD:
        return "pressure-guard";
    case OD2_MAINT_REASON_DESK_SNAPSHOT:
        return "desk-snapshot";
    case OD2_MAINT_REASON_DESK_OFFLINE:
        return "desk-offline";
    case OD2_MAINT_REASON_DESK_HEIGHT:
        return "desk-height";
    case OD2_MAINT_REASON_DESK_MOVING:
        return "desk-moving";
    case OD2_MAINT_REASON_DESK_FAULT:
        return "desk-fault";
    case OD2_MAINT_REASON_DESK_STALE:
        return "desk-stale";
    case OD2_MAINT_REASON_TRAY_SNAPSHOT:
        return "tray-snapshot";
    case OD2_MAINT_REASON_TRAY_OFFLINE:
        return "tray-offline";
    case OD2_MAINT_REASON_TRAY_ORIGIN:
        return "tray-origin";
    case OD2_MAINT_REASON_TRAY_POSITION:
        return "tray-position";
    case OD2_MAINT_REASON_TRAY_FAULT:
        return "tray-fault";
    case OD2_MAINT_REASON_TRAY_MOVING:
        return "tray-moving";
    case OD2_MAINT_REASON_TRAY_IDLE_MODE:
        return "tray-idle-mode";
    case OD2_MAINT_REASON_TRAY_VELOCITY_MISSING:
        return "tray-velocity-missing";
    case OD2_MAINT_REASON_TRAY_VELOCITY_STALE:
        return "tray-velocity-stale";
    case OD2_MAINT_REASON_TRAY_POSITION_MISSING:
        return "tray-position-missing";
    case OD2_MAINT_REASON_TRAY_POSITION_STALE:
        return "tray-position-stale";
    case OD2_MAINT_REASON_TRAY_NOT_STOPPED:
        return "tray-not-stopped";
    case OD2_MAINT_REASON_FOLLOW_SNAPSHOT:
        return "follow-snapshot";
    case OD2_MAINT_REASON_FOLLOW_ACTIVE:
        return "follow-active";
    case OD2_MAINT_REASON_SHUTDOWN:
        return "shutdown";
    case OD2_MAINT_REASON_UNSPECIFIED:
        return "unspecified";
    default:
        return "unknown";
    }
}

static const char *restore_state_name(od2_tray_restore_state_t value)
{
    switch (value) {
    case OD2_TRAY_RESTORE_IDLE:
        return "idle";
    case OD2_TRAY_RESTORE_PENDING:
        return "pending";
    case OD2_TRAY_RESTORE_APPLIED:
        return "applied";
    case OD2_TRAY_RESTORE_SUPERSEDED:
        return "superseded";
    case OD2_TRAY_RESTORE_FAILED:
        return "failed";
    case OD2_TRAY_RESTORE_CANCELED:
        return "canceled";
    default:
        return "unknown";
    }
}

/** @brief 区分当前许可阶段与最近裁决原因。 */
void od2_diagnostic_print_maintenance(void)
{
    const od2_maintenance_view_t view = od2_maintenance_read();
    const bool denied_or_revoked      = view.phase == OD2_MAINTENANCE_DENIED || view.phase == OD2_MAINTENANCE_REVOKED;
    printf(
        "maintenance: token=%lu phase=%s current_reason=%s last_outcome=%s last_reason=%s\r\n",
        (unsigned long)view.token, maintenance_phase_name(view.phase),
        denied_or_revoked ? maintenance_reason_name(view.reason) : "not-applicable",
        maintenance_phase_name(view.last_outcome), maintenance_reason_name(view.reason));
}

/** @brief 按配置事务事实显示已知性，restart baseline 可能来自默认恢复而非 Flash 键。 */
static void print_setting(const od2_setting_diag_t *setting)
{
    if (setting->type == OD2_CMD_NONE) {
        printf("config.setting: unavailable\r\n");
        return;
    }
    printf(
        "config.%s: requested=%ld applied_known=%u", od2_diagnostic_command_name(setting->type),
        (long)setting->requested, setting->applied_known);
    if (setting->applied_known)
        printf(" applied=%u", setting->applied);
    else
        printf(" applied=unavailable");
    printf(" restart_baseline_known=%u", setting->restart_baseline_known);
    if (setting->restart_baseline_known)
        printf(" restart_baseline=%u", setting->restart_value);
    else
        printf(" restart_baseline=unavailable");
    printf(
        " pending=%u dirty=%u save_attempted=%u saved_this_boot=%u", setting->pending, setting->dirty,
        setting->save_attempted, setting->saved_this_boot);
    if (setting->save_attempted)
        printf(" save_error=%s(%d)", od2_status_name(setting->save_error), setting->save_error);
    else
        printf(" save_error=unavailable");
    printf("\r\n");
}

/** @brief 读取同一次 Control 发布；不读写 NVS，不把领域受理当物理效果。 */
void od2_diagnostic_print_config(void)
{
    od2_observation_t observation;
    if (!od2_exchange_read_view(&observation)) {
        printf("config: observation_valid=0\r\n");
        return;
    }
    printf(
        "config: observation_valid=1 age_ms=%lu applied=domain-accepted restart_baseline=not-NVS-proof\r\n",
        (unsigned long)(osal_now_ms() - observation.published_ms));
    for (size_t i = 0U; i < OD2_SETTING_DIAG_COUNT; ++i)
        print_setting(&observation.config[i]);
    const od2_tray_restore_diag_t *restore = &observation.tray_restore;
    printf("config.tray_restore: state=%s attempts=%u", restore_state_name(restore->state), restore->attempts);
    if (restore->state != OD2_TRAY_RESTORE_IDLE)
        printf(
            " value=%u started_ms=%lu last_error=%s(%d)", restore->value, (unsigned long)restore->started_ms,
            od2_status_name(restore->last_error), restore->last_error);
    if (restore->attempts)
        printf(" last_attempt_ms=%lu", (unsigned long)restore->last_attempt_ms);
    printf("\r\n");
}
