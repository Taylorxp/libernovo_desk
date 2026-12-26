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
        view_.phase = OD2_MAINTENANCE_REQUESTED;
        token       = view_.token;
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

bool od2_maintenance_decide(uint32_t token, bool allow)
{
    app_ipc_lock_enter(&lock_);
    const bool valid = token != 0U && token == view_.token && view_.phase == OD2_MAINTENANCE_REQUESTED;
    if (valid)
        view_.phase = allow ? OD2_MAINTENANCE_GRANTED : OD2_MAINTENANCE_DENIED;
    app_ipc_lock_exit(&lock_);
    return valid;
}

void od2_maintenance_revoke(uint32_t token)
{
    app_ipc_lock_enter(&lock_);
    if (token != 0U && token == view_.token && view_.phase == OD2_MAINTENANCE_GRANTED)
        view_.phase = OD2_MAINTENANCE_REVOKED;
    app_ipc_lock_exit(&lock_);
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
