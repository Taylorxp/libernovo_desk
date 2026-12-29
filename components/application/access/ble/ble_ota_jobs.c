/**
 * @file ble_ota_jobs.c
 * @brief OTA 作业与确认在同一后台所有者里串行执行；不复制整个 8 KiB 重组区。
 */
#include "ble_ota_jobs.h"
#include "app_access_executor.h"
#include "app_supervisor.h"
#include "ble_ota_internal.h"
#include "osal_api.h"
#include <string.h>

typedef enum job_phase {
    JOB_IDLE,
    JOB_QUEUED,
    JOB_ACTIVE,
    JOB_DONE
} job_phase_t;
typedef struct ota_job {
    job_phase_t        phase;
    bool               open, abort, confirm;
    bool               waiting_lease;
    uint32_t           lease_wait_ms;
    desk_ble_message_t message;
    ble_ota_reply_t    reply;
} ota_job_t;
static ota_job_t       job_;
static uint32_t        session_;
static osal_critical_t lock_ = OSAL_CRITICAL_INITIALIZER;

/** @brief 先处置中止/确认，再于锁外执行一笔已认领作业；轮转时间不用于 Flash 超时。 */
void ble_ota_jobs_step(uint32_t now_ms)
{
    osal_critical_enter(&lock_);
    const bool abort   = job_.abort;
    const bool confirm = job_.confirm;
    const bool execute = job_.phase == JOB_QUEUED;
    job_.abort         = false;
    job_.confirm       = false;
    if (execute) {
        job_.phase = JOB_ACTIVE;
    }
    osal_critical_exit(&lock_);
    if (abort && ble_ota_active()) {
        ble_ota_reset();
    }
    ble_ota_poll();
    if (confirm) {
        ble_ota_confirm_running();
    }
    if (!execute) {
        return;
    }
    const desk_ble_message_t *message = &job_.message;
    uint32_t                  result  = 3U;
    app_status_t              error;
    switch (message->kind) {
    case DESK_BLE_MESSAGE_FIRMWARE_UPDATE_BEGIN:
        error = ble_ota_begin(message, &result);
        break;
    case DESK_BLE_MESSAGE_FIRMWARE_UPDATE_CHUNK:
        error = ble_ota_chunk(message, &result);
        break;
    case DESK_BLE_MESSAGE_FIRMWARE_UPDATE_FINISH:
        error = ble_ota_finish(message, &result);
        break;
    default:
        error = APP_ERR_NOT_SUPPORTED;
        break;
    }
    osal_critical_enter(&lock_);
    if (message->kind == DESK_BLE_MESSAGE_FIRMWARE_UPDATE_BEGIN && error == APP_ERR_NOT_FINISHED) {
        if (!job_.waiting_lease) {
            job_.waiting_lease = true;
            job_.lease_wait_ms = now_ms;
        }
        if (job_.open && !job_.abort && job_.reply.session == session_ && now_ms - job_.lease_wait_ms < 2000U) {
            job_.phase = JOB_QUEUED; /* 慢池下一轮继续，无同步等待 Control。 */
            osal_critical_exit(&lock_);
            return;
        }
        osal_critical_exit(&lock_);
        ble_ota_reset();
        error  = APP_ERR_TIMEOUT;
        result = 3U;
        osal_critical_enter(&lock_);
    }
    job_.waiting_lease = false;
    job_.reply.error   = error;
    job_.reply.result  = result;
    job_.reply.restart = message->kind == DESK_BLE_MESSAGE_FIRMWARE_UPDATE_FINISH && error == APP_OK && result == 1U;
    job_.phase         = JOB_DONE;
    osal_critical_exit(&lock_);
}

bool ble_ota_jobs_start(void)
{
    if (!app_access_work_enable(APP_ACCESS_OTA)) {
        return false;
    }
    osal_critical_enter(&lock_);
    job_.open = true;
    osal_critical_exit(&lock_);
    return true;
}

void ble_ota_jobs_stop(void)
{
    osal_critical_enter(&lock_);
    job_.open = false;
    if (job_.phase == JOB_QUEUED) {
        job_.phase = JOB_IDLE;
    }
    osal_critical_exit(&lock_);
    app_access_work_disable(APP_ACCESS_OTA);
    /* 在途 flash 已返回，此后不再读取借用的输入。 */
    ble_ota_reset();
    osal_critical_enter(&lock_);
    job_ = (ota_job_t){ 0 };
    osal_critical_exit(&lock_);
}

bool ble_ota_jobs_submit(const desk_ble_message_t *message, uint32_t session)
{
    if (message == NULL || (message->request_id.size && message->request_id.data == NULL)) {
        return false;
    }
    osal_critical_enter(&lock_);
    bool ok = job_.open && session == session_ && job_.phase == JOB_IDLE;
    if (ok) {
        job_.waiting_lease = false;
        job_.message       = *message;
        job_.reply.session = session;
        const size_t n     = message->request_id.size < sizeof(job_.reply.request_id) - 1
                                 ? message->request_id.size
                                 : sizeof(job_.reply.request_id) - 1;
        if (n) {
            memcpy(job_.reply.request_id, message->request_id.data, n);
        }
        job_.reply.request_id[n] = '\0';
        job_.phase               = JOB_QUEUED;
    }
    osal_critical_exit(&lock_);
    if (ok) {
        app_access_work_kick(APP_ACCESS_OTA);
    }
    return ok;
}

bool ble_ota_jobs_take(ble_ota_reply_t *reply)
{
    if (reply == NULL) {
        return false;
    }
    osal_critical_enter(&lock_);
    const bool done = job_.phase == JOB_DONE;
    if (done) {
        *reply     = job_.reply;
        job_.phase = JOB_IDLE;
    }
    osal_critical_exit(&lock_);
    return done;
}

/** @brief 在 lock_ 下线性化取消；已被 worker claim 的 SDK 操作不可中断。 */
static void invalidate(void)
{
    job_.abort = job_.open;
    if (job_.phase == JOB_QUEUED) {
        job_.reply.error   = APP_ERR_INVALID_STATE;
        job_.reply.result  = 3U;
        job_.reply.restart = false;
        job_.phase         = JOB_DONE;
    }
}

void ble_ota_jobs_session_changed(uint32_t session)
{
    osal_critical_enter(&lock_);
    if (session_ != session) {
        session_ = session;
        invalidate();
    }
    osal_critical_exit(&lock_);
    app_access_work_kick(APP_ACCESS_OTA);
}

void ble_ota_jobs_abort(void)
{
    osal_critical_enter(&lock_);
    invalidate();
    osal_critical_exit(&lock_);
    app_access_work_kick(APP_ACCESS_OTA);
}

bool ble_ota_jobs_confirm(void)
{
    if (!app_supervisor_ota_boot_allowed())
        return false;
    osal_critical_enter(&lock_);
    const bool open = job_.open;
    if (open) {
        job_.confirm = true;
    }
    osal_critical_exit(&lock_);
    if (open) {
        app_access_work_kick(APP_ACCESS_OTA);
    }
    return open;
}
