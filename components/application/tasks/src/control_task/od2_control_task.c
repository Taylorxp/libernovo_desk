/**
 * @file od2_control_task.c
 * @brief Control 执行编排：队列、时间、持久化、设备服务与领域入口。
 */
#include "od2_control_task.h"
#include "od2_control_schedule.h"
#include "osal_worker.h"

#include <stdatomic.h>
#include <string.h>

#include "app_log.h"
#include "od2_app_stored.h"
#include "od2_control.h"
#include "od2_desk_service.h"
#include "od2_exchange.h"
#include "od2_keyboard.h"
#include "od2_maintenance.h"
#include "od2_persist_jobs.h"
#include "od2_tof_service.h"
#include "od2_work_pool.h"

static const char               *TAG = "od2_control";
static const osal_worker_t      *task_;
static atomic_bool               started_;
static bool                      persistence_online_;
static atomic_bool               closing_;
static osal_critical_t           cycle_lock_ = OSAL_CRITICAL_INITIALIZER;
static od2_control_cycle_stats_t cycle_stats_;

/** @brief 保持原单调时钟来源，毫秒低 32 位。 */
static uint32_t now_ms(void)
{
    return (uint32_t)(osal_now_us() / 1000);
}

/** @brief 执行层负责提交存储作业后提示慢池，失败不产生唤醒。 */
static bool submit_persist(const od2_persist_request_t *request)
{
    const bool ok = od2_persist_jobs_submit(request);
    if (ok)
        od2_work_pool_kick();
    return ok;
}

static const od2_control_io_t io_ = {
    .now_ms       = now_ms,
    .read_tof     = od2_tof_service_get_status,
    .publish_view = od2_exchange_publish_view,
    .result       = od2_exchange_result,
    .outcome      = od2_exchange_outcome,
    .state        = od2_exchange_state,
    .gear         = od2_exchange_gear,
    .persist      = submit_persist,
};

/** @brief 装配固定 Preferences 成员：先准备执行器，再打开空事务槽。 */
static bool start_persistence(void)
{
    if (!od2_work_pool_enable(OD2_WORK_PREFS))
        return false;
    if (!od2_persist_jobs_start()) {
        od2_work_pool_unbind(OD2_WORK_PREFS);
        return false;
    }
    return true;
}

/** @brief 已完成所有持久化结果后，关闭入场并解绑后台。 */
static void stop_persistence(void)
{
    if (persistence_online_) {
        od2_persist_jobs_stop();
        od2_work_pool_unbind(OD2_WORK_PREFS);
        persistence_online_ = false;
    }
}

/** @brief 领取已完成值，由业务所有者结算。 */
static void service_persistence(void)
{
    od2_persist_request_t request;
    od2_status_t          error;
    if (od2_control_pending() && od2_persist_jobs_take(&request, &error))
        od2_control_complete_persistence(&request, error);
}

/** @brief 等待期间保留原停止超车与真实 dispatch 结果。 */
static bool service_input(uint32_t period_ms)
{
    if (od2_control_pending()) {
        od2_command_t stop;
        if (od2_exchange_take_stop(&stop)) {
            const bool dispatched = od2_control_process(&stop, false);
            od2_exchange_finish_stop(dispatched);
            return true;
        }
        if (period_ms)
            osal_delay_ticks(1U);
        return false;
    }
    od2_delivery_t delivery;
    bool           urgent;
    if (od2_exchange_take_priority(&delivery, period_ms, &urgent)) {
        const bool dispatched = od2_control_process(&delivery.command, delivery.canceled);
        if (urgent)
            od2_exchange_finish_stop(dispatched);
        return true;
    }
    return false;
}

/** @brief 先关闭普通运动入口，再发放维护许可；撤销后等待持有者实际结束 SDK 操作。 */
static void service_maintenance(uint32_t now)
{
    const od2_maintenance_view_t view = od2_maintenance_read();
    if (view.phase == OD2_MAINTENANCE_REQUESTED) {
        const od2_maintenance_reason_t reason = od2_control_maintenance_reason(now);
        od2_control_maintenance_set(reason == OD2_MAINT_REASON_NONE);
        (void)od2_maintenance_decide_reason(view.token, reason);
    } else if (view.phase == OD2_MAINTENANCE_GRANTED || view.phase == OD2_MAINTENANCE_REVOKED) {
        od2_control_maintenance_set(true);
        if (view.phase == OD2_MAINTENANCE_GRANTED) {
            const od2_maintenance_reason_t reason = od2_control_maintenance_reason(now);
            if (reason != OD2_MAINT_REASON_NONE)
                od2_maintenance_revoke_reason(view.token, reason);
        }
    } else {
        od2_control_maintenance_set(false);
    }
}

/** @brief 普通配额耗尽时，急停仍独立入场。 */
static void service_urgent(void)
{
    od2_command_t stop;
    if (od2_control_pending() ? od2_exchange_take_stop(&stop) : od2_exchange_take_urgent(&stop)) {
        const bool dispatched = od2_control_process(&stop, false);
        od2_exchange_finish_stop(dispatched);
    }
}

void od2_control_cycle_statistics(od2_control_cycle_stats_t *stats)
{
    if (!stats)
        return;
    osal_critical_enter(&cycle_lock_);
    *stats = cycle_stats_;
    osal_critical_exit(&cycle_lock_);
}

/** @copydoc od2_control_run */
void od2_control_run(void *context)
{
    const osal_worker_t   *worker           = context;
    uint32_t               last_resource_ms = 0U;
    od2_control_schedule_t schedule;
    od2_control_schedule_init(&schedule, now_ms(), worker->period_ms);
    while (started_ || od2_control_pending()) {
        if (closing_)
            od2_control_maintenance_set(true);
        bool locked;
        if (od2_exchange_take_hand_lock(&locked))
            od2_control_hand_lock(locked);
        service_persistence();
        const uint32_t now = now_ms();
        if (od2_control_schedule_wait(&schedule, now) == 0U) {
            const int64_t start_us = osal_now_us();
            od2_desk_service_tick(now);
            od2_keyboard_tick(now);
            od2_control_tick(now);
            if (!closing_)
                service_maintenance(now);
            if (last_resource_ms == 0U || now - last_resource_ms >= 30000U) {
                last_resource_ms = now;
                APP_LOGD(
                    TAG, "Resource heap=%lu min_heap=%lu stack_hwm=%u",
                    (unsigned long)osal_heap_free_bytes(OSAL_HEAP_INTERNAL),
                    (unsigned long)osal_heap_minimum_bytes(OSAL_HEAP_INTERNAL),
                    (unsigned)osal_task_stack_high_water_mark(NULL));
            }
            osal_worker_heartbeat(worker);
            const uint64_t elapsed = (uint64_t)(osal_now_us() - start_us);
            od2_control_schedule_cycle(&schedule, now, elapsed > UINT32_MAX ? UINT32_MAX : (uint32_t)elapsed);
            osal_critical_enter(&cycle_lock_);
            cycle_stats_ = schedule.stats;
            osal_critical_exit(&cycle_lock_);
        }
        if (closing_) {
            osal_delay_ticks(1U);
            continue;
        }
        const uint32_t wait = od2_control_schedule_wait(&schedule, now_ms());
        if (!wait)
            continue;
        if (schedule.quota) {
            if (service_input(wait))
                od2_control_schedule_consume(&schedule);
        } else {
            service_urgent();
            osal_delay_ticks(1U);
        }
    }
}

/** @brief 启动前读取持久化业务值；原 NVS 记录与顺序不变。 */
static bool prepare(od2_pressure_read_t pressure_read)
{
    od2_app_stored_t stored;
    (void)od2_app_stored_load(&stored);
    od2_control_config_t config = {
        .keyboard_follow_height_delta_mm  = stored.keyboard_follow_height_delta_mm,
        .keyboard_speed_rpm               = stored.keyboard_speed_rpm,
        .keyboard_follow_safe_distance_mm = stored.keyboard_follow_safe_distance_mm,
        .desk_speed_limit                 = stored.desk_speed_limit,
        .desk_run_speed                   = stored.desk_run_speed,
        .desk_speed_limit_valid           = stored.desk_speed_limit_valid,
        .desk_run_speed_valid             = stored.desk_run_speed_valid,
        .pressure_read                    = pressure_read,
    };
    memcpy(config.gear_height_mm, stored.gear_height_mm, sizeof(config.gear_height_mm));
    memcpy(config.gear_keyboard_tenth_mm, stored.gear_keyboard_tenth_mm, sizeof(config.gear_keyboard_tenth_mm));
    config.pressure_restore_error = od2_pressure_pref_read(&config.pressure_delta_raw);
    return od2_control_prepare(&config, &io_);
}

/** @copydoc od2_control_task_prepare */
od2_status_t od2_control_task_prepare(const osal_worker_t *worker, od2_pressure_read_t pressure_read)
{
    if (!worker || worker->entry != od2_control_run || (task_ && task_ != worker))
        return OD2_ERR_INVALID_ARG;
    if (!task_)
        task_ = worker;
    if (started_)
        return OD2_OK;
    if (!prepare(pressure_read))
        return OD2_ERR_INVALID_ARG;
    persistence_online_ = start_persistence();
    closing_            = false;
    osal_critical_enter(&cycle_lock_);
    cycle_stats_ = (od2_control_cycle_stats_t){ 0 };
    osal_critical_exit(&cycle_lock_);
    od2_exchange_open(OD2_ENDPOINT_CONTROL, true);
    started_ = true;
    od2_control_activate(persistence_online_);
    return OD2_OK;
}

/** @copydoc od2_control_close_ingress */
void od2_control_close_ingress(void)
{
    closing_ = true;
    od2_exchange_open(OD2_ENDPOINT_CONTROL, false);
    const od2_maintenance_view_t view = od2_maintenance_read();
    od2_maintenance_revoke_reason(view.token, OD2_MAINT_REASON_SHUTDOWN);
    (void)od2_maintenance_decide_reason(view.token, OD2_MAINT_REASON_SHUTDOWN);
}

/** @copydoc od2_control_request_stop */
void od2_control_request_stop(void)
{
    if (!started_)
        return;
    od2_control_close_ingress();
    started_ = false;
}

void od2_control_release(void)
{
    stop_persistence();
    od2_control_deactivate();
    od2_exchange_open(OD2_ENDPOINT_CONTROL, false);
}
