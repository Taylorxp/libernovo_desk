/** @file od2_maintenance.c @brief 有界维护许可状态与代次，唯一 Control 裁决、后台持有。 */
#include "od2_maintenance.h"
#include "app_ipc_lock.h"

static app_ipc_lock_t         lock_ = APP_IPC_LOCK_INITIALIZER;
static od2_maintenance_view_t view_;

uint32_t od2_maintenance_request(void)
{
    app_ipc_lock_enter(&lock_);
    uint32_t token = 0U;
    if (view_.phase == OD2_MAINTENANCE_IDLE) {
        if (++view_.token == 0U)
            ++view_.token;
        view_.phase        = OD2_MAINTENANCE_REQUESTED;
        view_.last_outcome = OD2_MAINTENANCE_IDLE;
        view_.reason       = OD2_MAINT_REASON_NONE;
        token              = view_.token;
    }
    app_ipc_lock_exit(&lock_);
    return token;
}

od2_maintenance_view_t od2_maintenance_read(void)
{
    app_ipc_lock_enter(&lock_);
    const od2_maintenance_view_t result = view_;
    app_ipc_lock_exit(&lock_);
    return result;
}

bool od2_maintenance_decide_reason(uint32_t token, od2_maintenance_reason_t reason)
{
    app_ipc_lock_enter(&lock_);
    const bool valid = token != 0U && token == view_.token && view_.phase == OD2_MAINTENANCE_REQUESTED;
    if (valid) {
        view_.phase        = reason == OD2_MAINT_REASON_NONE ? OD2_MAINTENANCE_GRANTED : OD2_MAINTENANCE_DENIED;
        view_.last_outcome = view_.phase;
        view_.reason       = reason;
    }
    app_ipc_lock_exit(&lock_);
    return valid;
}

void od2_maintenance_revoke_reason(uint32_t token, od2_maintenance_reason_t reason)
{
    app_ipc_lock_enter(&lock_);
    if (token != 0U && token == view_.token && view_.phase == OD2_MAINTENANCE_GRANTED) {
        view_.phase        = OD2_MAINTENANCE_REVOKED;
        view_.last_outcome = view_.phase;
        view_.reason       = reason != OD2_MAINT_REASON_NONE ? reason : OD2_MAINT_REASON_UNSPECIFIED;
    }
    app_ipc_lock_exit(&lock_);
}

bool od2_maintenance_decide(uint32_t token, bool allow)
{
    return od2_maintenance_decide_reason(token, allow ? OD2_MAINT_REASON_NONE : OD2_MAINT_REASON_UNSPECIFIED);
}

void od2_maintenance_revoke(uint32_t token)
{
    od2_maintenance_revoke_reason(token, OD2_MAINT_REASON_UNSPECIFIED);
}

void od2_maintenance_release(uint32_t token)
{
    app_ipc_lock_enter(&lock_);
    if (token != 0U && token == view_.token)
        view_.phase = OD2_MAINTENANCE_IDLE;
    app_ipc_lock_exit(&lock_);
}

bool od2_maintenance_granted(uint32_t token)
{
    const od2_maintenance_view_t view = od2_maintenance_read();
    return token != 0U && token == view.token && view.phase == OD2_MAINTENANCE_GRANTED;
}
