/**
 * @file od2_persist_jobs.c
 * @brief Control 提交不可变持久化意图，后台执行一笔原 A NVS 写，再由 Control 消费结果。
 */
#include "od2_persist_jobs.h"
#include "od2_app_stored.h"
#include "od2_work_pool.h"
#include "osal_api.h"
#include "storage_backend.h"
#include <assert.h>

typedef enum persist_phase {
    PERSIST_IDLE,
    PERSIST_QUEUED,
    PERSIST_WRITING,
    PERSIST_DONE
} persist_phase_t;
static osal_critical_t runtime_lock_ = OSAL_CRITICAL_INITIALIZER;
static struct {
    bool                  open;
    persist_phase_t       phase;
    od2_persist_request_t request;
    od2_status_t          result;
} runtime_;

od2_status_t od2_pressure_pref_read(uint16_t *delta)
{
    if (!delta) {
        return OD2_ERR_INVALID_ARG;
    }
    storage_backend_session_t session = { 0 };
    od2_status_t              error   = storage_backend_open(&session, "od2_press", STORAGE_BACKEND_READ_ONLY);
    if (error == OD2_OK) {
        error = storage_backend_get_u16(STORAGE_BACKEND_RECORD(&session, "delta"), delta);
        storage_backend_close(&session);
    }
    return error;
}

/** @brief 按 A 原有 U16 键提交压力阈值；保留打开、写入或提交阶段的首个错误。 */
static od2_status_t write_pressure(uint16_t delta)
{
    storage_backend_session_t session = { 0 };
    od2_status_t              error   = storage_backend_open(&session, "od2_press", STORAGE_BACKEND_READ_WRITE);
    if (error == OD2_OK) {
        error = storage_backend_set_u16(STORAGE_BACKEND_RECORD(&session, "delta"), delta);
        if (error == OD2_OK) {
            error = storage_backend_commit(&session);
        }
        storage_backend_close(&session);
    }
    return error;
}

/** @brief 将七类写入路由给各自的存储实现；不在工作线程修改控制域配置。 */
static od2_status_t write_request(const od2_persist_request_t *r)
{
    switch (r->type) {
    case OD2_CMD_KEYBOARD_SPEED:
        return od2_app_stored_save_speed(r->value);
    case OD2_CMD_FOLLOW_SAFE_DISTANCE:
        return od2_app_stored_save_follow_safe_distance((uint8_t)r->value);
    case OD2_CMD_FOLLOW_HEIGHT_DELTA:
        return od2_app_stored_save_follow_height_delta(r->value);
    case OD2_CMD_DESK_SPEED_LIMIT:
        return od2_app_stored_save_desk_speed_limit((uint8_t)r->value);
    case OD2_CMD_DESK_RUN_SPEED:
        return od2_app_stored_save_desk_run_speed((uint8_t)r->value);
    case OD2_CMD_DESK_GEAR_SAVE:
        return od2_app_stored_save_gears(r->heights, r->positions);
    case OD2_CMD_PRESSURE_LEVEL:
        return write_pressure(r->value);
    default:
        return OD2_ERR_NOT_SUPPORTED;
    }
}

/** @brief 此槽唯一的 NVS 写执行者；未消费结果前生产者不能改写 request。 */
static void work_step(uint32_t now_ms)
{
    (void)now_ms;
    osal_critical_enter(&runtime_lock_);
    bool claimed = runtime_.phase == PERSIST_QUEUED;
    if (claimed) {
        runtime_.phase = PERSIST_WRITING;
    }
    osal_critical_exit(&runtime_lock_);
    if (claimed) {
        const od2_status_t result = write_request(&runtime_.request);
        osal_critical_enter(&runtime_lock_);
        runtime_.result = result;
        runtime_.phase  = PERSIST_DONE;
        osal_critical_exit(&runtime_lock_);
    }
}

bool od2_persist_jobs_start(void)
{
    if (!od2_work_pool_bind(OD2_WORK_PREFS, work_step)) {
        return false;
    }
    osal_critical_enter(&runtime_lock_);
    runtime_.open = true;
    osal_critical_exit(&runtime_lock_);
    return true;
}

void od2_persist_jobs_stop(void)
{
    /* 生命周期调用者先停生产并收完已受理事务的完成结果。 */
    osal_critical_enter(&runtime_lock_);
    runtime_.open = false;
    osal_critical_exit(&runtime_lock_);
    od2_work_pool_unbind(OD2_WORK_PREFS);
    osal_critical_enter(&runtime_lock_);
    assert(runtime_.phase == PERSIST_IDLE);
    osal_critical_exit(&runtime_lock_);
}

bool od2_persist_jobs_submit(const od2_persist_request_t *request)
{
    if (!request) {
        return false;
    }
    osal_critical_enter(&runtime_lock_);
    const bool ok = runtime_.open && runtime_.phase == PERSIST_IDLE;
    if (ok) {
        runtime_.request = *request;
        runtime_.phase   = PERSIST_QUEUED;
    }
    osal_critical_exit(&runtime_lock_);
    if (ok) {
        od2_work_pool_kick();
    }
    return ok;
}

bool od2_persist_jobs_take(od2_persist_request_t *request, od2_status_t *result)
{
    if (!request || !result) {
        return false;
    }
    osal_critical_enter(&runtime_lock_);
    const bool done = runtime_.phase == PERSIST_DONE;
    if (done) {
        *request       = runtime_.request;
        *result        = runtime_.result;
        runtime_.phase = PERSIST_IDLE;
    }
    osal_critical_exit(&runtime_lock_);
    return done;
}
