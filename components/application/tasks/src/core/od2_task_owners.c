/** @file od2_task_owners.c @brief 产品装配回调保留原组件初始化、失败降级和退出语义。 */
#include "od2_task_owners.h"

#include "app_log.h"
#include "od2_console.h"
#include "od2_control_console.h"
#include "od2_control_task.h"
#include "od2_device_adapters.h"
#include "od2_device_diagnostics.h"
#include "od2_io_tasks.h"
#include "od2_keyboard.h"
#include "od2_supervisor.h"
#include "od2_task_table.h"
#include "od2_tof_service.h"
#include "od2_tray_device.h"
#include "od2_work_pool.h"

static const char *TAG = "od2_main";
static bool        tray_store_started_;

/** @copydoc od2_task_owner_start_fast */
od2_status_t od2_task_owner_start_fast(const osal_worker_t *worker)
{
    if (od2_work_pool_fast_prepare(worker))
        return OD2_OK;
    APP_LOGE(TAG, "Fast work pool unavailable; hand/direct steps cannot start");
    return OD2_ERR_NO_MEM;
}

/** @copydoc od2_task_owner_start_background */
od2_status_t od2_task_owner_start_background(const osal_worker_t *worker)
{
    if (od2_work_pool_prepare(worker))
        return OD2_OK;
    APP_LOGE(TAG, "Background work pool unavailable; network jobs disabled");
    return OD2_ERR_NO_MEM;
}

/** @copydoc od2_task_owner_start_motor */
od2_status_t od2_task_owner_start_motor(const osal_worker_t *worker)
{
    (void)worker;
    if (od2_work_pool_enable(OD2_WORK_TRAY_STORE)) {
        tray_store_started_ = od2_tray_device_store_start(od2_work_pool_kick);
        if (!tray_store_started_)
            od2_work_pool_unbind(OD2_WORK_TRAY_STORE);
    }
    od2_supervisor_record_step(OD2_BOOT_TRAY_STORE, tray_store_started_ ? OD2_OK : OD2_FAIL);
    if (!tray_store_started_)
        APP_LOGW(TAG, "Tray configuration store unavailable; motor runtime can continue");
    const od2_status_t error = od2_keyboard_start(od2_tray_device_driver(od2_motor_task_wake));
    if (error != OD2_OK && tray_store_started_) {
        od2_work_pool_unbind(OD2_WORK_TRAY_STORE);
        od2_tray_device_store_stop();
        tray_store_started_ = false;
    }
    return error;
}

/** @copydoc od2_task_owner_start_control */
od2_status_t od2_task_owner_start_control(const osal_worker_t *worker)
{
    const od2_status_t registration =
        od2_control_register_console_commands(od2_tasks_print_diagnostics, od2_device_diagnostics_read);
    od2_supervisor_record_step(OD2_BOOT_CONTROL_CONSOLE, registration);
    const od2_status_t error =
        registration == OD2_OK ? od2_control_task_prepare(worker, od2_pressure_device_read) : registration;
    return error;
}

/** @copydoc od2_task_owner_start_tof */
od2_status_t od2_task_owner_start_tof(const osal_worker_t *worker)
{
    (void)worker;
    const od2_status_t error = od2_tof_service_prepare();
    return error;
}

/** @copydoc od2_task_owner_start_usb */
od2_status_t od2_task_owner_start_usb(const osal_worker_t *worker)
{
    (void)worker;
    const od2_status_t error = od2_console_prepare();
    return error;
}

/** @copydoc od2_task_owner_stop_motor */
bool od2_task_owner_stop_motor(const osal_worker_t *worker)
{
    od2_keyboard_stop();
    (void)worker;
    return true;
}

/** @copydoc od2_task_owner_stop_control */
bool od2_task_owner_stop_control(const osal_worker_t *worker)
{
    od2_control_request_stop();
    (void)worker;
    return true;
}

/** @copydoc od2_task_owner_stop_tof */
bool od2_task_owner_stop_tof(const osal_worker_t *worker)
{
    od2_tof_service_request_stop();
    (void)worker;
    return true;
}

/** @copydoc od2_task_owner_stop_usb */
bool od2_task_owner_stop_usb(const osal_worker_t *worker)
{
    od2_console_request_stop();
    (void)worker;
    return true;
}

void od2_task_owner_release_motor(const osal_worker_t *worker)
{
    (void)worker;
    od2_tray_device_release();
    if (tray_store_started_) {
        od2_work_pool_unbind(OD2_WORK_TRAY_STORE);
        od2_tray_device_store_stop();
        tray_store_started_ = false;
    }
}

void od2_task_owner_release_control(const osal_worker_t *worker)
{
    (void)worker;
    od2_control_release();
}

void od2_task_owner_release_tof(const osal_worker_t *worker)
{
    (void)worker;
    od2_tof_service_release();
}

void od2_task_owner_release_usb(const osal_worker_t *worker)
{
    (void)worker;
    od2_console_release();
}

void od2_task_owner_report(const osal_worker_t *worker, od2_status_t result)
{
    static const od2_boot_step_t steps[OD2_TASK_COUNT] = {
        [OD2_TASK_FAST] = OD2_BOOT_FAST_POOL,   [OD2_TASK_BACKGROUND] = OD2_BOOT_SLOW_POOL,
        [OD2_TASK_MOTOR] = OD2_BOOT_MOTOR_TASK, [OD2_TASK_CONTROL] = OD2_BOOT_CONTROL_TASK,
        [OD2_TASK_TOF] = OD2_BOOT_TOF_TASK,     [OD2_TASK_USB] = OD2_BOOT_USB_TASK,
    };
    for (unsigned i = 0U; i < OD2_TASK_COUNT; ++i) {
        if (worker == &od2_task_table[i].worker) {
            od2_supervisor_record_step(steps[i], result);
            break;
        }
    }
}

void od2_task_owner_close_group(od2_task_group_t group)
{
    if (group == OD2_TASK_GROUP_APPLICATION)
        od2_control_close_ingress();
}
