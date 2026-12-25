/** @file osal_freertos_port.c @brief ESP-IDF FreeRTOS 的时钟、栈单位与执行上下文适配。 */

#include "osal_freertos_port.h"

#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/** @copydoc osal_freertos_port_now_us */
int64_t osal_freertos_port_now_us(void)
{
    return esp_timer_get_time();
}

/** @copydoc osal_freertos_port_stack_depth */
uint32_t osal_freertos_port_stack_depth(uint32_t stack_size_bytes)
{
    return stack_size_bytes;
}

/** @copydoc osal_freertos_port_stack_high_water_bytes */
uint32_t osal_freertos_port_stack_high_water_bytes(osal_task_handle_t task)
{
    return (uint32_t)uxTaskGetStackHighWaterMark((TaskHandle_t)task);
}

/** @copydoc osal_freertos_port_task_is_suspended */
bool osal_freertos_port_task_is_suspended(osal_task_handle_t task)
{
    if (task == NULL || eTaskGetState((TaskHandle_t)task) != eSuspended) {
        return false;
    }
#if defined(CONFIG_FREERTOS_SMP) && CONFIG_FREERTOS_SMP && configNUMBER_OF_CORES > 1
    /* 挂起状态可能先于真正切出，必须确认任务已离开全部核心。 */
    for (BaseType_t core = 0; core < configNUMBER_OF_CORES; ++core) {
        if (xTaskGetCurrentTaskHandleForCore(core) == (TaskHandle_t)task) {
            return false;
        }
    }
#endif /* CONFIG_FREERTOS_SMP && configNUMBER_OF_CORES > 1 */
    return true;
}

/** @copydoc osal_freertos_port_internal_heap_info */
bool osal_freertos_port_internal_heap_info(osal_internal_heap_info_t *info)
{
    if (info == NULL) {
        return false;
    }
    multi_heap_info_t native;
    heap_caps_get_info(&native, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    *info = (osal_internal_heap_info_t){ .free_bytes    = native.total_free_bytes,
                                         .minimum_bytes = native.minimum_free_bytes,
                                         .largest_bytes = native.largest_free_block };
    return true;
}

/** @copydoc osal_freertos_port_critical_enter */
void osal_freertos_port_critical_enter(osal_critical_t *critical)
{
    portENTER_CRITICAL_SAFE(critical);
}

/** @copydoc osal_freertos_port_critical_exit */
void osal_freertos_port_critical_exit(osal_critical_t *critical)
{
    portEXIT_CRITICAL_SAFE(critical);
}
