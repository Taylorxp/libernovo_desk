/** @file od2_control_settings.c @brief 运行值与持久化依据分离，单槽事务结算。 */
#include "od2_control_settings.h"
#include "od2_product_limits.h"
#include <stddef.h>

enum {
    TRAY_RESTORE_RETRY_MS     = 500U,
    TRAY_RESTORE_MAX_ATTEMPTS = 5U,
};

static od2_scalar_value_t *scalar(od2_control_settings_t *settings, od2_command_type_t type)
{
    const od2_scalar_setting_t id = od2_command_traits(type)->scalar;
    return id != OD2_SCALAR_NONE ? &settings->scalars[id - 1U] : NULL;
}

/** @brief 恢复值是重启基线，并非本次设备受理证据。 */
static od2_scalar_value_t recovered(uint16_t value, bool valid)
{
    return (od2_scalar_value_t){ .requested = value, .applied = value, .durable = value, .durable_valid = valid };
}

void od2_control_settings_init(
    od2_control_settings_t *settings, const od2_control_config_t *config,
    bool (*submit)(const od2_persist_request_t *request))
{
    *settings = (od2_control_settings_t){ .submit = submit, .scalars = {
        [OD2_SCALAR_TRAY_SPEED - 1U] = recovered(config->keyboard_speed_rpm, true),
        [OD2_SCALAR_FOLLOW_DISTANCE - 1U] = recovered(config->keyboard_follow_safe_distance_mm, true),
        [OD2_SCALAR_FOLLOW_DELTA - 1U] = recovered(config->keyboard_follow_height_delta_mm, true),
        [OD2_SCALAR_DESK_LIMIT - 1U] = recovered(config->desk_speed_limit, config->desk_speed_limit_valid),
        [OD2_SCALAR_DESK_SPEED - 1U] = recovered(config->desk_run_speed, config->desk_run_speed_valid),
    }};
}

void od2_control_settings_restore_begin(
    od2_control_settings_t *settings, uint32_t now_ms, od2_status_t (*apply)(const od2_command_t *command))
{
    /* 每次 prepare 已清状态，不能重复启动已终结的恢复。 */
    if (settings->tray_restore.state != OD2_TRAY_RESTORE_IDLE)
        return;
    const uint16_t speed   = settings->scalars[OD2_SCALAR_TRAY_SPEED - 1U].durable;
    settings->tray_restore = (od2_tray_restore_t){ .state           = OD2_TRAY_RESTORE_PENDING,
                                                   .last_error      = OD2_ERR_NOT_FINISHED,
                                                   .started_ms      = now_ms,
                                                   .last_attempt_ms = 0U,
                                                   .value           = speed,
                                                   .apply           = apply };
    if (!apply || speed == 0U || speed > OD2_KEYBOARD_MAX_SPEED_RPM) {
        settings->tray_restore.state      = OD2_TRAY_RESTORE_FAILED;
        settings->tray_restore.last_error = OD2_ERR_INVALID_ARG;
    }
}

bool od2_control_settings_restore_step(od2_control_settings_t *settings, uint32_t now_ms, bool ready)
{
    od2_tray_restore_t *restore = &settings->tray_restore;
    if (restore->state != OD2_TRAY_RESTORE_PENDING)
        return false;
    /* 等待回零没有作业/队列占用，不用任意启动时长判定失败；只限制实际受理尝试。 */
    if (!ready || (restore->attempts && now_ms - restore->last_attempt_ms < TRAY_RESTORE_RETRY_MS))
        return false;

    const od2_command_t command = { .type      = OD2_CMD_KEYBOARD_SPEED,
                                    .source    = OD2_SOURCE_UNKNOWN,
                                    .int_value = restore->value };
    ++restore->attempts;
    restore->last_attempt_ms = now_ms;
    restore->last_error      = restore->apply(&command);
    if (restore->last_error == OD2_OK) {
        restore->state = OD2_TRAY_RESTORE_APPLIED;
        od2_control_settings_applied(settings, command.type, restore->value);
        return true;
    }
    if (restore->last_error == OD2_ERR_NOT_SUPPORTED || restore->last_error == OD2_ERR_INVALID_ARG ||
        restore->attempts >= TRAY_RESTORE_MAX_ATTEMPTS) {
        restore->state = OD2_TRAY_RESTORE_FAILED;
        return true;
    }
    return false;
}

void od2_control_settings_restore_cancel(od2_control_settings_t *settings)
{
    if (settings->tray_restore.state == OD2_TRAY_RESTORE_PENDING)
        settings->tray_restore.state = OD2_TRAY_RESTORE_CANCELED;
}

void od2_control_settings_online(od2_control_settings_t *settings, bool online)
{
    settings->online = online;
}

od2_setting_plan_t od2_control_settings_plan(od2_control_settings_t *settings, const od2_command_t *command)
{
    od2_scalar_value_t *value = scalar(settings, command->type);
    if (!value)
        return OD2_SETTING_OTHER;
    value->requested = command->int_value;
    if (!value->applied_valid || value->applied != command->int_value)
        return OD2_SETTING_APPLY;
    if (!value->durable_valid || value->durable != value->applied)
        return OD2_SETTING_SAVE_ONLY;
    return OD2_SETTING_CURRENT;
}

void od2_control_settings_applied(od2_control_settings_t *settings, od2_command_type_t type, uint16_t value)
{
    od2_scalar_value_t *entry = scalar(settings, type);
    if (entry) {
        entry->applied       = value;
        entry->applied_valid = true;
        if (type == OD2_CMD_KEYBOARD_SPEED && settings->tray_restore.state == OD2_TRAY_RESTORE_PENDING)
            settings->tray_restore.state = OD2_TRAY_RESTORE_SUPERSEDED;
    }
}

void od2_control_settings_fill(const od2_control_settings_t *settings, od2_control_snapshot_t *snapshot)
{
    snapshot->keyboard_speed_rpm     = settings->scalars[OD2_SCALAR_TRAY_SPEED - 1U].applied;
    const od2_scalar_value_t *limit  = &settings->scalars[OD2_SCALAR_DESK_LIMIT - 1U];
    const od2_scalar_value_t *speed  = &settings->scalars[OD2_SCALAR_DESK_SPEED - 1U];
    snapshot->desk_speed_limit       = (uint8_t)limit->applied;
    snapshot->desk_run_speed         = (uint8_t)speed->applied;
    snapshot->desk_speed_limit_valid = limit->applied_valid || limit->durable_valid;
    snapshot->desk_run_speed_valid   = speed->applied_valid || speed->durable_valid;
}

_Static_assert(OD2_SCALAR_COUNT - 1U == OD2_SETTING_DIAG_COUNT, "setting diagnostic coverage");

/** @brief 诊断仅由 Control 发布到观察值；固定索引与标量所有权一致。 */
void od2_control_settings_fill_diag(
    const od2_control_settings_t *settings, od2_setting_diag_t entries[OD2_SETTING_DIAG_COUNT])
{
    static const od2_command_type_t types[OD2_SETTING_DIAG_COUNT] = {
        [OD2_SCALAR_TRAY_SPEED - 1U]      = OD2_CMD_KEYBOARD_SPEED,
        [OD2_SCALAR_FOLLOW_DISTANCE - 1U] = OD2_CMD_FOLLOW_SAFE_DISTANCE,
        [OD2_SCALAR_FOLLOW_DELTA - 1U]    = OD2_CMD_FOLLOW_HEIGHT_DELTA,
        [OD2_SCALAR_DESK_LIMIT - 1U]      = OD2_CMD_DESK_SPEED_LIMIT,
        [OD2_SCALAR_DESK_SPEED - 1U]      = OD2_CMD_DESK_RUN_SPEED,
    };
    for (unsigned i = 0U; i < OD2_SETTING_DIAG_COUNT; ++i) {
        const od2_scalar_value_t *value   = &settings->scalars[i];
        const bool                pending = settings->pending && settings->write.command.type == types[i];
        entries[i]                        = (od2_setting_diag_t){ .type                   = types[i],
                                                                  .requested              = value->requested,
                                                                  .save_error             = value->save_error,
                                                                  .applied                = value->applied,
                                                                  .restart_value          = value->durable,
                                                                  .applied_known          = value->applied_valid,
                                                                  .restart_baseline_known = value->durable_valid,
                                                                  .pending                = pending,
                                                                  .dirty                  = value->applied_valid &&
                                                                           (!value->durable_valid || value->applied != value->durable),
                                                                  .save_attempted  = value->save_attempted,
                                                                  .saved_this_boot = value->saved_this_boot };
    }
}

bool od2_control_settings_submit(
    od2_control_settings_t *settings, const od2_setting_write_t *write, const od2_persist_request_t *request)
{
    if (!settings->online || settings->pending || !settings->submit || write->command.type != request->type ||
        !settings->submit(request)) {
        od2_scalar_value_t *value = scalar(settings, write->command.type);
        if (value) {
            value->save_attempted = true;
            value->save_error     = OD2_ERR_INVALID_STATE;
        }
        return false;
    }
    settings->write         = *write;
    settings->pending_value = request->value;
    settings->pending       = true;
    return true;
}

const od2_setting_write_t *od2_control_settings_complete(
    od2_control_settings_t *settings, const od2_persist_request_t *request, od2_status_t error)
{
    if (!settings->pending || !request || request->type != settings->write.command.type ||
        request->value != settings->pending_value)
        return NULL;

    settings->pending         = false;
    od2_scalar_value_t *value = scalar(settings, request->type);
    if (value) {
        value->save_attempted  = true;
        value->save_error      = error;
        value->saved_this_boot = error == OD2_OK;
        if (error == OD2_OK)
            value->durable = request->value;
        /* 写入或 commit 失败时不能再声称当前值在重启后确定有效。 */
        value->durable_valid = error == OD2_OK;
    }
    return &settings->write;
}

bool od2_control_settings_pending(const od2_control_settings_t *settings)
{
    return settings->pending;
}
