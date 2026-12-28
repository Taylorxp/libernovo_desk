/**
 * @file app_control_task.c
 * @brief Control 执行编排：队列、时间、持久化、设备服务与领域入口。
 */
#include "app_control_task.h"
#include "app_control_schedule.h"
#include "osal_worker.h"

#include <stdatomic.h>
#include <string.h>

#include "app_control.h"
#include "app_exchange.h"
#include "app_log.h"
#include "app_maintenance.h"
#include "app_persist_jobs.h"
#include "app_stored.h"
#include "app_work_pool.h"
#include "desk_service.h"
#include "keyboard_service.h"
#include "tof_service.h"

static const char *const TAG = "app_control";
/** @brief 任务生命周期、后台偏好成员归属与关闭标记。 */
typedef struct control_task_context {
    const osal_worker_t *task;
    atomic_bool          started;
    atomic_bool          closing;
    bool                 persistence_online;
} control_task_context_t;

static control_task_context_t control_task_context_;
/** @brief 控制周期只读统计与原临界区。 */
typedef struct control_cycle_view_context {
    osal_critical_t           cycle_lock;
    app_control_cycle_stats_t cycle_stats;
} control_cycle_view_context_t;

static control_cycle_view_context_t control_cycle_view_ = {
    .cycle_lock = OSAL_CRITICAL_INITIALIZER,
};

/** @brief 保持原单调时钟来源，毫秒低 32 位。 */
static uint32_t now_ms(void)
{
    return (uint32_t)(osal_now_us() / 1000);
}

/** @brief 执行层负责提交存储作业后提示慢池，失败不产生唤醒。 */
static bool submit_persist(const app_persist_request_t *request)
{
    const bool ok = app_persist_jobs_submit(request);
    if (ok)
        app_work_pool_kick();
    return ok;
}

static const app_control_io_t io_ = {
    .now_ms       = now_ms,
    .read_tof     = tof_service_get_status,
    .publish_view = app_exchange_publish_view,
    .result       = app_exchange_result,
    .outcome      = app_exchange_outcome,
    .state        = app_exchange_state,
    .gear         = app_exchange_gear,
    .persist      = submit_persist,
};

/** @brief 装配固定 Preferences 成员：先准备执行器，再打开空事务槽。 */
static bool start_persistence(void)
{
    if (!app_work_pool_enable(APP_WORK_PREFS))
        return false;
    if (!app_persist_jobs_start()) {
        app_work_pool_unbind(APP_WORK_PREFS);
        return false;
    }
    return true;
}

/** @brief 已完成所有持久化结果后，关闭入场并解绑后台。 */
static void stop_persistence(void)
{
    if (control_task_context_.persistence_online) {
        app_persist_jobs_stop();
        app_work_pool_unbind(APP_WORK_PREFS);
        control_task_context_.persistence_online = false;
    }
}

/** @brief 领取已完成值，由业务所有者结算。 */
static void service_persistence(void)
{
    app_persist_request_t request;
    app_status_t          error;
    if (app_control_pending() && app_persist_jobs_take(&request, &error))
        app_control_complete_persistence(&request, error);
}

/** @brief 等待期间保留原停止超车与真实 dispatch 结果。 */
static bool service_input(uint32_t period_ms)
{
    if (app_control_pending()) {
        app_command_t stop;
        if (app_exchange_take_stop(&stop)) {
            const bool dispatched = app_control_process(&stop, false);
            app_exchange_finish_stop(dispatched);
            return true;
        }
        if (period_ms)
            osal_delay_ticks(1U);
        return false;
    }
    app_delivery_t delivery;
    bool           urgent;
    if (app_exchange_take_priority(&delivery, period_ms, &urgent)) {
        const bool dispatched = app_control_process(&delivery.command, delivery.canceled);
        if (urgent)
            app_exchange_finish_stop(dispatched);
        return true;
    }
    return false;
}

/** @brief 先关闭普通运动入口，再发放维护许可；撤销后等待持有者实际结束 SDK 操作。 */
static void service_maintenance(uint32_t now)
{
    const app_maintenance_view_t view = app_maintenance_read();
    if (view.phase == APP_MAINTENANCE_REQUESTED) {
        const app_maintenance_reason_t reason = app_control_maintenance_reason(now);
        app_control_maintenance_set(reason == APP_MAINT_REASON_NONE);
        (void)app_maintenance_decide_reason(view.token, reason);
    } else if (view.phase == APP_MAINTENANCE_GRANTED || view.phase == APP_MAINTENANCE_REVOKED) {
        app_control_maintenance_set(true);
        if (view.phase == APP_MAINTENANCE_GRANTED) {
            const app_maintenance_reason_t reason = app_control_maintenance_reason(now);
            if (reason != APP_MAINT_REASON_NONE)
                app_maintenance_revoke_reason(view.token, reason);
        }
    } else {
        app_control_maintenance_set(false);
    }
}

/** @brief 普通配额耗尽时，急停仍独立入场。 */
static void service_urgent(void)
{
    app_command_t stop;
    if (app_control_pending() ? app_exchange_take_stop(&stop) : app_exchange_take_urgent(&stop)) {
        const bool dispatched = app_control_process(&stop, false);
        app_exchange_finish_stop(dispatched);
    }
}

void app_control_cycle_statistics(app_control_cycle_stats_t *stats)
{
    if (!stats)
        return;
    osal_critical_enter(&control_cycle_view_.cycle_lock);
    *stats = control_cycle_view_.cycle_stats;
    osal_critical_exit(&control_cycle_view_.cycle_lock);
}

/** @copydoc app_control_run */
void app_control_run(void *context)
{
    const osal_worker_t   *worker           = context;
    uint32_t               last_resource_ms = 0U;
    app_control_schedule_t schedule;
    app_control_schedule_init(&schedule, now_ms(), worker->period_ms);
    while (control_task_context_.started || app_control_pending()) {
        if (control_task_context_.closing)
            app_control_maintenance_set(true);
        bool locked;
        if (app_exchange_take_hand_lock(&locked))
            app_control_hand_lock(locked);
        service_persistence();
        const uint32_t now = now_ms();
        if (app_control_schedule_wait(&schedule, now) == 0U) {
            const int64_t start_us = osal_now_us();
            desk_service_tick(now);
            keyboard_service_tick(now);
            app_control_tick(now);
            if (!control_task_context_.closing)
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
            app_control_schedule_cycle(&schedule, now, elapsed > UINT32_MAX ? UINT32_MAX : (uint32_t)elapsed);
            osal_critical_enter(&control_cycle_view_.cycle_lock);
            control_cycle_view_.cycle_stats = schedule.stats;
            osal_critical_exit(&control_cycle_view_.cycle_lock);
        }
        if (control_task_context_.closing) {
            osal_delay_ticks(1U);
            continue;
        }
        const uint32_t wait = app_control_schedule_wait(&schedule, now_ms());
        if (!wait)
            continue;
        if (schedule.quota) {
            if (service_input(wait))
                app_control_schedule_consume(&schedule);
        } else {
            service_urgent();
            osal_delay_ticks(1U);
        }
    }
}

/** @brief 启动前读取持久化业务值；原 NVS 记录与顺序不变。 */
static bool prepare(pressure_read_t pressure_read)
{
    app_stored_t stored;
    (void)app_stored_load(&stored);
    app_control_config_t config = {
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
    config.pressure_restore_error = pressure_pref_read(&config.pressure_delta_raw);
    return app_control_prepare(&config, &io_);
}

/** @copydoc app_control_task_prepare */
app_status_t app_control_task_prepare(const osal_worker_t *worker, pressure_read_t pressure_read)
{
    if (!worker || worker->entry != app_control_run ||
        (control_task_context_.task && control_task_context_.task != worker))
        return APP_ERR_INVALID_ARG;
    if (!control_task_context_.task)
        control_task_context_.task = worker;
    if (control_task_context_.started)
        return APP_OK;
    if (!prepare(pressure_read))
        return APP_ERR_INVALID_ARG;
    control_task_context_.persistence_online = start_persistence();
    control_task_context_.closing            = false;
    osal_critical_enter(&control_cycle_view_.cycle_lock);
    control_cycle_view_.cycle_stats = (app_control_cycle_stats_t){ 0 };
    osal_critical_exit(&control_cycle_view_.cycle_lock);
    app_exchange_open(APP_ENDPOINT_CONTROL, true);
    control_task_context_.started = true;
    app_control_activate(control_task_context_.persistence_online);
    return APP_OK;
}

/** @copydoc app_control_close_ingress */
void app_control_close_ingress(void)
{
    control_task_context_.closing = true;
    app_exchange_open(APP_ENDPOINT_CONTROL, false);
    const app_maintenance_view_t view = app_maintenance_read();
    app_maintenance_revoke_reason(view.token, APP_MAINT_REASON_SHUTDOWN);
    (void)app_maintenance_decide_reason(view.token, APP_MAINT_REASON_SHUTDOWN);
}

/** @copydoc app_control_request_stop */
void app_control_request_stop(void)
{
    if (!control_task_context_.started)
        return;
    app_control_close_ingress();
    control_task_context_.started = false;
}

void app_control_release(void)
{
    stop_persistence();
    app_control_deactivate();
    app_exchange_open(APP_ENDPOINT_CONTROL, false);
}
