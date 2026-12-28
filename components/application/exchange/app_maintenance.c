/** @file app_maintenance.c @brief 有界维护许可状态与代次，唯一 Control 裁决、后台持有。 */
#include "app_maintenance.h"
#include "app_ipc_lock.h"

static app_ipc_lock_t         lock_ = APP_IPC_LOCK_INITIALIZER;
static app_maintenance_view_t view_;

uint32_t app_maintenance_request(void)
{
    app_ipc_lock_enter(&lock_);
    uint32_t token = 0U;
    if (view_.phase == APP_MAINTENANCE_IDLE) {
        if (++view_.token == 0U)
            ++view_.token;
        view_.phase        = APP_MAINTENANCE_REQUESTED;
        view_.last_outcome = APP_MAINTENANCE_IDLE;
        view_.reason       = APP_MAINT_REASON_NONE;
        token              = view_.token;
    }
    app_ipc_lock_exit(&lock_);
    return token;
}

app_maintenance_view_t app_maintenance_read(void)
{
    app_ipc_lock_enter(&lock_);
    const app_maintenance_view_t result = view_;
    app_ipc_lock_exit(&lock_);
    return result;
}

bool app_maintenance_decide_reason(uint32_t token, app_maintenance_reason_t reason)
{
    app_ipc_lock_enter(&lock_);
    const bool valid = token != 0U && token == view_.token && view_.phase == APP_MAINTENANCE_REQUESTED;
    if (valid) {
        view_.phase        = reason == APP_MAINT_REASON_NONE ? APP_MAINTENANCE_GRANTED : APP_MAINTENANCE_DENIED;
        view_.last_outcome = view_.phase;
        view_.reason       = reason;
    }
    app_ipc_lock_exit(&lock_);
    return valid;
}

void app_maintenance_revoke_reason(uint32_t token, app_maintenance_reason_t reason)
{
    app_ipc_lock_enter(&lock_);
    if (token != 0U && token == view_.token && view_.phase == APP_MAINTENANCE_GRANTED) {
        view_.phase        = APP_MAINTENANCE_REVOKED;
        view_.last_outcome = view_.phase;
        view_.reason       = reason != APP_MAINT_REASON_NONE ? reason : APP_MAINT_REASON_UNSPECIFIED;
    }
    app_ipc_lock_exit(&lock_);
}

bool app_maintenance_decide(uint32_t token, bool allow)
{
    return app_maintenance_decide_reason(token, allow ? APP_MAINT_REASON_NONE : APP_MAINT_REASON_UNSPECIFIED);
}

void app_maintenance_revoke(uint32_t token)
{
    app_maintenance_revoke_reason(token, APP_MAINT_REASON_UNSPECIFIED);
}

void app_maintenance_release(uint32_t token)
{
    app_ipc_lock_enter(&lock_);
    if (token != 0U && token == view_.token)
        view_.phase = APP_MAINTENANCE_IDLE;
    app_ipc_lock_exit(&lock_);
}

bool app_maintenance_granted(uint32_t token)
{
    const app_maintenance_view_t view = app_maintenance_read();
    return token != 0U && token == view.token && view.phase == APP_MAINTENANCE_GRANTED;
}
