/** @file od2_task_owners.c @brief 产品装配回调保留原组件初始化、失败降级和退出语义。 */
#include "od2_task_owners.h"

#include "app_log.h"
#include "od2_console.h"
#include "od2_control_console.h"
#include "od2_control_task.h"
#include "od2_device_adapters.h"
#include "od2_keyboard.h"
#include "od2_m0603_driver_adapter.h"
#include "od2_supervisor.h"
#include "od2_task_table.h"
#include "od2_tof_service.h"
#include "od2_work_pool.h"

static const char *TAG = "od2_main";

/** @copydoc od2_task_owner_start_fast */
od2_status_t od2_task_owner_start_fast(const osal_worker_t *worker)
{
    if (od2_work_pool_fast_start(worker))
        return OD2_OK;
    APP_LOGE(TAG, "Fast work pool unavailable; hand/direct steps cannot start");
    od2_supervisor_record(OD2_COMPONENT_SYSTEM, OD2_ERR_NO_MEM);
    return OD2_ERR_NO_MEM;
}

/** @copydoc od2_task_owner_start_background */
od2_status_t od2_task_owner_start_background(const osal_worker_t *worker)
{
    if (od2_work_pool_start(worker))
        return OD2_OK;
    APP_LOGE(TAG, "Background work pool unavailable; network jobs disabled");
    od2_supervisor_record(OD2_COMPONENT_SYSTEM, OD2_ERR_NO_MEM);
    return OD2_ERR_NO_MEM;
}

/** @copydoc od2_task_owner_start_motor */
od2_status_t od2_task_owner_start_motor(const osal_worker_t *worker)
{
    const od2_status_t error = od2_keyboard_start(od2_m0603_driver_adapter_get(worker));
    od2_supervisor_record(OD2_COMPONENT_KEYBOARD_DRIVER, error);
    od2_supervisor_record(OD2_COMPONENT_KEYBOARD, error);
    return error;
}

/** @copydoc od2_task_owner_start_control */
od2_status_t od2_task_owner_start_control(const osal_worker_t *worker)
{
    const od2_status_t registration = od2_control_register_console_commands(&od2_tasks);
    const od2_status_t error =
        registration == OD2_OK ? od2_control_start(worker, od2_pressure_device_read) : registration;
    od2_supervisor_record(OD2_COMPONENT_SYSTEM, error);
    return error;
}

/** @copydoc od2_task_owner_start_tof */
od2_status_t od2_task_owner_start_tof(const osal_worker_t *worker)
{
    const od2_status_t error = od2_tof_service_start(worker);
    od2_supervisor_record(OD2_COMPONENT_TOF, error);
    return error;
}

/** @copydoc od2_task_owner_start_usb */
od2_status_t od2_task_owner_start_usb(const osal_worker_t *worker)
{
    const od2_status_t error = od2_console_start(worker);
    od2_supervisor_record(OD2_COMPONENT_SYSTEM, error);
    return error;
}

/** @copydoc od2_task_owner_stop_motor */
bool od2_task_owner_stop_motor(const osal_worker_t *worker)
{
    od2_keyboard_stop();
    return !osal_worker_running(worker);
}

/** @copydoc od2_task_owner_stop_control */
bool od2_task_owner_stop_control(const osal_worker_t *worker)
{
    od2_control_stop();
    return !osal_worker_running(worker);
}

/** @copydoc od2_task_owner_stop_tof */
bool od2_task_owner_stop_tof(const osal_worker_t *worker)
{
    od2_tof_service_stop();
    return !osal_worker_running(worker);
}

/** @copydoc od2_task_owner_stop_usb */
bool od2_task_owner_stop_usb(const osal_worker_t *worker)
{
    od2_console_stop();
    return !osal_worker_running(worker);
}
