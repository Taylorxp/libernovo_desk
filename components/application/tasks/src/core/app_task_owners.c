/** @file app_task_owners.c @brief 产品装配回调保留原组件初始化、失败降级和退出语义。 */
#include "app_task_owners.h"

#include "app_console.h"
#include "app_control_console.h"
#include "app_control_task.h"
#include "app_io_tasks.h"
#include "app_log.h"
#include "app_supervisor.h"
#include "app_task_table.h"
#include "app_work_pool.h"
#include "device_adapters.h"
#include "device_diagnostics.h"
#include "keyboard_service.h"
#include "tof_service.h"
#include "tray_device.h"

static const char *const TAG = "app_main";
static bool              tray_store_started_;

/** @copydoc app_task_owner_start_fast */
app_status_t app_task_owner_start_fast(const osal_worker_t *worker)
{
    if (app_work_pool_fast_prepare(worker))
        return APP_OK;
    APP_LOGE(TAG, "Fast work pool unavailable; hand/direct steps cannot start");
    return APP_ERR_NO_MEM;
}

/** @copydoc app_task_owner_start_background */
app_status_t app_task_owner_start_background(const osal_worker_t *worker)
{
    if (app_work_pool_prepare(worker))
        return APP_OK;
    APP_LOGE(TAG, "Background work pool unavailable; network jobs disabled");
    return APP_ERR_NO_MEM;
}

/** @copydoc app_task_owner_start_motor */
app_status_t app_task_owner_start_motor(const osal_worker_t *worker)
{
    (void)worker;
    if (app_work_pool_enable(APP_WORK_TRAY_STORE)) {
        tray_store_started_ = tray_device_store_start(app_work_pool_kick);
        if (!tray_store_started_)
            app_work_pool_unbind(APP_WORK_TRAY_STORE);
    }
    app_supervisor_record_step(APP_BOOT_TRAY_STORE, tray_store_started_ ? APP_OK : APP_FAIL);
    if (!tray_store_started_)
        APP_LOGW(TAG, "Tray configuration store unavailable; motor runtime can continue");
    const app_status_t error = keyboard_service_start(tray_device_driver(app_motor_task_wake));
    if (error != APP_OK && tray_store_started_) {
        app_work_pool_unbind(APP_WORK_TRAY_STORE);
        tray_device_store_stop();
        tray_store_started_ = false;
    }
    return error;
}

/** @copydoc app_task_owner_start_control */
app_status_t app_task_owner_start_control(const osal_worker_t *worker)
{
    const app_status_t registration =
        app_control_register_console_commands(app_tasks_print_diagnostics, device_diagnostics_read);
    app_supervisor_record_step(APP_BOOT_CONTROL_CONSOLE, registration);
    const app_status_t error =
        registration == APP_OK ? app_control_task_prepare(worker, pressure_device_read) : registration;
    return error;
}

/** @copydoc app_task_owner_start_tof */
app_status_t app_task_owner_start_tof(const osal_worker_t *worker)
{
    (void)worker;
    const app_status_t error = tof_service_prepare();
    return error;
}

/** @copydoc app_task_owner_start_usb */
app_status_t app_task_owner_start_usb(const osal_worker_t *worker)
{
    (void)worker;
    const app_status_t error = app_console_prepare();
    return error;
}

/** @copydoc app_task_owner_stop_motor */
bool app_task_owner_stop_motor(const osal_worker_t *worker)
{
    keyboard_service_stop();
    (void)worker;
    return true;
}

/** @copydoc app_task_owner_stop_control */
bool app_task_owner_stop_control(const osal_worker_t *worker)
{
    app_control_request_stop();
    (void)worker;
    return true;
}

/** @copydoc app_task_owner_stop_tof */
bool app_task_owner_stop_tof(const osal_worker_t *worker)
{
    tof_service_request_stop();
    (void)worker;
    return true;
}

/** @copydoc app_task_owner_stop_usb */
bool app_task_owner_stop_usb(const osal_worker_t *worker)
{
    app_console_request_stop();
    (void)worker;
    return true;
}

void app_task_owner_release_motor(const osal_worker_t *worker)
{
    (void)worker;
    tray_device_release();
    if (tray_store_started_) {
        app_work_pool_unbind(APP_WORK_TRAY_STORE);
        tray_device_store_stop();
        tray_store_started_ = false;
    }
}

void app_task_owner_release_control(const osal_worker_t *worker)
{
    (void)worker;
    app_control_release();
}

void app_task_owner_release_tof(const osal_worker_t *worker)
{
    (void)worker;
    tof_service_release();
}

void app_task_owner_release_usb(const osal_worker_t *worker)
{
    (void)worker;
    app_console_release();
}

void app_task_owner_report(const osal_worker_t *worker, app_status_t result)
{
    static const app_boot_step_t steps[APP_TASK_COUNT] = {
        [APP_TASK_FAST] = APP_BOOT_FAST_POOL,   [APP_TASK_BACKGROUND] = APP_BOOT_SLOW_POOL,
        [APP_TASK_MOTOR] = APP_BOOT_MOTOR_TASK, [APP_TASK_CONTROL] = APP_BOOT_CONTROL_TASK,
        [APP_TASK_TOF] = APP_BOOT_TOF_TASK,     [APP_TASK_USB] = APP_BOOT_USB_TASK,
    };
    for (unsigned i = 0U; i < APP_TASK_COUNT; ++i) {
        if (worker == &app_task_table[i].worker) {
            app_supervisor_record_step(steps[i], result);
            break;
        }
    }
}

void app_task_owner_close_group(app_task_group_t group)
{
    if (group == APP_TASK_GROUP_APPLICATION)
        app_control_close_ingress();
}
