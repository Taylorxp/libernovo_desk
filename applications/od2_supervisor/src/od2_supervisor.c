/**
 * @file od2_supervisor.c
 * @brief 记录各组件初始化结果，不让单组件失败终止整机启动。
 */
#include "od2_supervisor.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "od2_events.h"
#include "od2_sys_notify_bridge.h"
#include "sys_notify.h"

static const char *TAG = "od2_supervisor";
static od2_component_state_t s_states[OD2_COMPONENT_COUNT];
static esp_err_t s_errors[OD2_COMPONENT_COUNT];
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;

void od2_supervisor_record(od2_component_t component, esp_err_t error)
{
    if (component >= OD2_COMPONENT_COUNT) {
        return;
    }
    portENTER_CRITICAL(&s_lock);
    s_errors[component] = error;
    s_states[component] = error == ESP_OK ? OD2_COMPONENT_READY : OD2_COMPONENT_FAILED;
    portEXIT_CRITICAL(&s_lock);
    if (error != ESP_OK) {
        ESP_LOGE(TAG, "Component failure id=%u error=%s os_error=0x%08x", (unsigned)component,
                 esp_err_to_name(error), (unsigned)OD2_ERROR_COMPONENT_INIT_FAILED);
        const od2_component_fault_event_t event = {
            .component = component,
            .esp_error = error,
            .os_error = OD2_ERROR_COMPONENT_INIT_FAILED,
        };
        const sys_notify_publish_t publish = {
            .event_key = { SYS_NOTIFY_COMPONENT_SUPERVISOR, OD2_EVENT_COMPONENT_FAULT },
            .source_component = od2_notify_component(component),
            .payload = &event,
            .payload_length = sizeof(event),
        };
        (void)sys_notify_publish(&publish);
    }
}

bool od2_supervisor_snapshot(od2_system_snapshot_t *snapshot)
{
    if (snapshot == NULL) {
        return false;
    }
    portENTER_CRITICAL(&s_lock);
    snapshot->initialized_mask = 0U;
    snapshot->failed_mask = 0U;
    for (size_t index = 0U; index < OD2_COMPONENT_COUNT; ++index) {
        snapshot->component_error[index] = s_errors[index];
        if (s_states[index] == OD2_COMPONENT_READY) {
            snapshot->initialized_mask |= (uint16_t)(1U << index);
        } else if (s_states[index] == OD2_COMPONENT_FAILED) {
            snapshot->failed_mask |= (uint16_t)(1U << index);
        }
    }
    portEXIT_CRITICAL(&s_lock);
    return true;
}

bool od2_supervisor_component_ready(od2_component_t component)
{
    if (component >= OD2_COMPONENT_COUNT) {
        return false;
    }
    portENTER_CRITICAL(&s_lock);
    const bool ready = s_states[component] == OD2_COMPONENT_READY;
    portEXIT_CRITICAL(&s_lock);
    return ready;
}
