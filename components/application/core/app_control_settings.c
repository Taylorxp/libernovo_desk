/** @file app_control_settings.c @brief 运行值与持久化依据分离，单槽事务结算。 */
#include "app_control_settings.h"
#include "app_product_limits.h"
#include <stddef.h>

enum {
    TRAY_RESTORE_RETRY_MS     = 500U,
    TRAY_RESTORE_MAX_ATTEMPTS = 5U,
};

static app_scalar_value_t *scalar(app_control_settings_t *settings, app_command_type_t type)
{
    const app_scalar_setting_t id = command_traits(type)->scalar;
    return id != APP_SCALAR_NONE ? &settings->scalars[id - 1U] : NULL;
}

/** @brief 恢复值是重启基线，并非本次设备受理证据。 */
static app_scalar_value_t recovered(uint16_t value, bool valid)
{
    return (app_scalar_value_t){ .requested = value, .applied = value, .durable = value, .durable_valid = valid };
}

void app_control_settings_init(
    app_control_settings_t *settings, const app_control_config_t *config,
    bool (*submit)(const app_persist_request_t *request))
{
    *settings = (app_control_settings_t){ .submit = submit, .scalars = {
        [APP_SCALAR_TRAY_SPEED - 1U] = recovered(config->keyboard_speed_rpm, true),
        [APP_SCALAR_FOLLOW_DISTANCE - 1U] = recovered(config->keyboard_follow_safe_distance_mm, true),
        [APP_SCALAR_FOLLOW_DELTA - 1U] = recovered(config->keyboard_follow_height_delta_mm, true),
        [APP_SCALAR_DESK_LIMIT - 1U] = recovered(config->desk_speed_limit, config->desk_speed_limit_valid),
        [APP_SCALAR_DESK_SPEED - 1U] = recovered(config->desk_run_speed, config->desk_run_speed_valid),
    }};
}

void app_control_settings_restore_begin(
    app_control_settings_t *settings, uint32_t now_ms, app_status_t (*apply)(const app_command_t *command))
{
    /* 每次 prepare 已清状态，不能重复启动已终结的恢复。 */
    if (settings->tray_restore.state != APP_TRAY_RESTORE_IDLE)
        return;
    const uint16_t speed   = settings->scalars[APP_SCALAR_TRAY_SPEED - 1U].durable;
    settings->tray_restore = (app_tray_restore_t){ .state           = APP_TRAY_RESTORE_PENDING,
                                                   .last_error      = APP_ERR_NOT_FINISHED,
                                                   .started_ms      = now_ms,
                                                   .last_attempt_ms = 0U,
                                                   .value           = speed,
                                                   .apply           = apply };
    if (!apply || speed == 0U || speed > APP_KEYBOARD_MAX_SPEED_RPM) {
        settings->tray_restore.state      = APP_TRAY_RESTORE_FAILED;
        settings->tray_restore.last_error = APP_ERR_INVALID_ARG;
    }
}

bool app_control_settings_restore_step(app_control_settings_t *settings, uint32_t now_ms, bool ready)
{
    app_tray_restore_t *restore = &settings->tray_restore;
    if (restore->state != APP_TRAY_RESTORE_PENDING)
        return false;
    /* 等待回零没有作业/队列占用，不用任意启动时长判定失败；只限制实际受理尝试。 */
    if (!ready || (restore->attempts && now_ms - restore->last_attempt_ms < TRAY_RESTORE_RETRY_MS))
        return false;

    const app_command_t command = { .type      = APP_CMD_KEYBOARD_SPEED,
                                    .source    = APP_SOURCE_UNKNOWN,
                                    .int_value = restore->value };
    ++restore->attempts;
    restore->last_attempt_ms = now_ms;
    restore->last_error      = restore->apply(&command);
    if (restore->last_error == APP_OK) {
        restore->state = APP_TRAY_RESTORE_APPLIED;
        app_control_settings_applied(settings, command.type, restore->value);
        return true;
    }
    if (restore->last_error == APP_ERR_NOT_SUPPORTED || restore->last_error == APP_ERR_INVALID_ARG ||
        restore->attempts >= TRAY_RESTORE_MAX_ATTEMPTS) {
        restore->state = APP_TRAY_RESTORE_FAILED;
        return true;
    }
    return false;
}

void app_control_settings_restore_cancel(app_control_settings_t *settings)
{
    if (settings->tray_restore.state == APP_TRAY_RESTORE_PENDING)
        settings->tray_restore.state = APP_TRAY_RESTORE_CANCELED;
}

void app_control_settings_online(app_control_settings_t *settings, bool online)
{
    settings->online = online;
}

app_setting_plan_t app_control_settings_plan(app_control_settings_t *settings, const app_command_t *command)
{
    app_scalar_value_t *value = scalar(settings, command->type);
    if (!value)
        return APP_SETTING_OTHER;
    value->requested = command->int_value;
    if (!value->applied_valid || value->applied != command->int_value)
        return APP_SETTING_APPLY;
    if (!value->durable_valid || value->durable != value->applied)
        return APP_SETTING_SAVE_ONLY;
    return APP_SETTING_CURRENT;
}

void app_control_settings_applied(app_control_settings_t *settings, app_command_type_t type, uint16_t value)
{
    app_scalar_value_t *entry = scalar(settings, type);
    if (entry) {
        entry->applied       = value;
        entry->applied_valid = true;
        if (type == APP_CMD_KEYBOARD_SPEED && settings->tray_restore.state == APP_TRAY_RESTORE_PENDING)
            settings->tray_restore.state = APP_TRAY_RESTORE_SUPERSEDED;
    }
}

void app_control_settings_fill(const app_control_settings_t *settings, app_control_snapshot_t *snapshot)
{
    snapshot->keyboard_speed_rpm     = settings->scalars[APP_SCALAR_TRAY_SPEED - 1U].applied;
    const app_scalar_value_t *limit  = &settings->scalars[APP_SCALAR_DESK_LIMIT - 1U];
    const app_scalar_value_t *speed  = &settings->scalars[APP_SCALAR_DESK_SPEED - 1U];
    snapshot->desk_speed_limit       = (uint8_t)limit->applied;
    snapshot->desk_run_speed         = (uint8_t)speed->applied;
    snapshot->desk_speed_limit_valid = limit->applied_valid || limit->durable_valid;
    snapshot->desk_run_speed_valid   = speed->applied_valid || speed->durable_valid;
}

_Static_assert(APP_SCALAR_COUNT - 1U == APP_SETTING_DIAG_COUNT, "setting diagnostic coverage");

/** @brief 诊断仅由 Control 发布到观察值；固定索引与标量所有权一致。 */
void app_control_settings_fill_diag(
    const app_control_settings_t *settings, app_setting_diag_t entries[APP_SETTING_DIAG_COUNT])
{
    static const app_command_type_t types[APP_SETTING_DIAG_COUNT] = {
        [APP_SCALAR_TRAY_SPEED - 1U]      = APP_CMD_KEYBOARD_SPEED,
        [APP_SCALAR_FOLLOW_DISTANCE - 1U] = APP_CMD_FOLLOW_SAFE_DISTANCE,
        [APP_SCALAR_FOLLOW_DELTA - 1U]    = APP_CMD_FOLLOW_HEIGHT_DELTA,
        [APP_SCALAR_DESK_LIMIT - 1U]      = APP_CMD_DESK_SPEED_LIMIT,
        [APP_SCALAR_DESK_SPEED - 1U]      = APP_CMD_DESK_RUN_SPEED,
    };
    for (unsigned i = 0U; i < APP_SETTING_DIAG_COUNT; ++i) {
        const app_scalar_value_t *value   = &settings->scalars[i];
        const bool                pending = settings->pending && settings->write.command.type == types[i];
        entries[i]                        = (app_setting_diag_t){ .type                   = types[i],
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

bool app_control_settings_submit(
    app_control_settings_t *settings, const app_setting_write_t *write, const app_persist_request_t *request)
{
    if (!settings->online || settings->pending || !settings->submit || write->command.type != request->type ||
        !settings->submit(request)) {
        app_scalar_value_t *value = scalar(settings, write->command.type);
        if (value) {
            value->save_attempted = true;
            value->save_error     = APP_ERR_INVALID_STATE;
        }
        return false;
    }
    settings->write         = *write;
    settings->pending_value = request->value;
    settings->pending       = true;
    return true;
}

const app_setting_write_t *app_control_settings_complete(
    app_control_settings_t *settings, const app_persist_request_t *request, app_status_t error)
{
    if (!settings->pending || !request || request->type != settings->write.command.type ||
        request->value != settings->pending_value)
        return NULL;

    settings->pending         = false;
    app_scalar_value_t *value = scalar(settings, request->type);
    if (value) {
        value->save_attempted  = true;
        value->save_error      = error;
        value->saved_this_boot = error == APP_OK;
        if (error == APP_OK)
            value->durable = request->value;
        /* 写入或 commit 失败时不能再声称当前值在重启后确定有效。 */
        value->durable_valid = error == APP_OK;
    }
    return &settings->write;
}

bool app_control_settings_pending(const app_control_settings_t *settings)
{
    return settings->pending;
}
