/**
 * @file od2_supervisor.c
 * @brief 记录各组件初始化结果，不让单组件失败终止整机启动。
 */
#include "od2_supervisor.h"
#include "osal_api.h"

#include "app_log.h"
#include "od2_events.h"
#include "od2_exchange.h"

static const char           *TAG = "od2_supervisor";
static od2_component_state_t s_states[OD2_COMPONENT_COUNT];
static od2_status_t          s_errors[OD2_COMPONENT_COUNT];
static osal_critical_t       s_lock = OSAL_CRITICAL_INITIALIZER;

void od2_supervisor_record(od2_component_t component, od2_status_t error)
{
    if (component >= OD2_COMPONENT_COUNT) {
        return;
    }
    osal_critical_enter(&s_lock);
    s_errors[component] = error;
    s_states[component] = error == OD2_OK ? OD2_COMPONENT_READY : OD2_COMPONENT_FAILED;
    osal_critical_exit(&s_lock);
    if (error != OD2_OK) {
        APP_LOGE(
            TAG, "Component failure id=%u error=%s os_error=0x%08x", (unsigned)component, od2_status_name(error),
            (unsigned)OD2_ERROR_COMPONENT_INIT_FAILED);
        const od2_component_fault_event_t event = {
            .component = component,
            .esp_error = error,
            .os_error  = OD2_ERROR_COMPONENT_INIT_FAILED,
        };
        (void)od2_exchange_fault(&event);
    }
}

bool od2_supervisor_snapshot(od2_system_snapshot_t *snapshot)
{
    if (snapshot == NULL) {
        return false;
    }
    osal_critical_enter(&s_lock);
    snapshot->initialized_mask = 0U;
    snapshot->failed_mask      = 0U;
    for (size_t index = 0U; index < OD2_COMPONENT_COUNT; ++index) {
        snapshot->component_error[index] = s_errors[index];
        if (s_states[index] == OD2_COMPONENT_READY) {
            snapshot->initialized_mask |= (uint16_t)(1U << index);
        } else if (s_states[index] == OD2_COMPONENT_FAILED) {
            snapshot->failed_mask |= (uint16_t)(1U << index);
        }
    }
    osal_critical_exit(&s_lock);
    return true;
}

bool od2_supervisor_component_ready(od2_component_t component)
{
    if (component >= OD2_COMPONENT_COUNT) {
        return false;
    }
    osal_critical_enter(&s_lock);
    const bool ready = s_states[component] == OD2_COMPONENT_READY;
    osal_critical_exit(&s_lock);
    return ready;
}
