/**
 * @file osal_freertos.c
 * @brief RTOS 抽象层的 FreeRTOS 后端实现。
 */

#include "osal_api.h"

#if defined(CONFIG_OSAL_BACKEND_FREERTOS)

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "osal_freertos_port.h"

_Static_assert(sizeof(osal_task_storage_t) >= sizeof(StaticTask_t), "task storage is too small");
_Static_assert(sizeof(osal_semaphore_storage_t) >= sizeof(StaticSemaphore_t), "semaphore storage is too small");
_Static_assert(sizeof(osal_event_storage_t) >= sizeof(StaticEventGroup_t), "event storage is too small");

/**
 * @brief 将抽象节拍转换为 FreeRTOS 节拍。
 * @param ticks 抽象节拍数。
 * @return FreeRTOS 节拍数。
 */
static TickType_t osal_to_native_ticks(osal_ticks_t ticks)
{
    return (TickType_t)ticks;
}

/** @copydoc osal_ticks_from_ms */
osal_ticks_t osal_ticks_from_ms(uint32_t milliseconds)
{
    return (osal_ticks_t)pdMS_TO_TICKS(milliseconds);
}

/** @copydoc osal_max_delay */
osal_ticks_t osal_max_delay(void)
{
    return (osal_ticks_t)portMAX_DELAY;
}

/** @copydoc osal_tick_count */
osal_ticks_t osal_tick_count(void)
{
    return (osal_ticks_t)xTaskGetTickCount();
}

/** @copydoc osal_now_ms */
uint32_t osal_now_ms(void)
{
    return (uint32_t)(osal_freertos_port_now_us() / 1000ULL);
}

/** @copydoc osal_now_us */
int64_t osal_now_us(void)
{
    return osal_freertos_port_now_us();
}

/** @copydoc osal_delay_ticks */
void osal_delay_ticks(osal_ticks_t ticks)
{
    vTaskDelay(osal_to_native_ticks(ticks));
}

/** @copydoc osal_task_create_static */
osal_task_handle_t osal_task_create_static(const osal_task_config_t *config)
{
    if (config == NULL || config->entry == NULL || config->name == NULL || config->stack_buffer == NULL ||
        config->task_storage == NULL || config->stack_size_bytes < sizeof(StackType_t)) {
        return NULL;
    }
    return (osal_task_handle_t)xTaskCreateStatic(
        config->entry, config->name, osal_freertos_port_stack_depth(config->stack_size_bytes), config->parameter,
        (UBaseType_t)config->priority, config->stack_buffer, config->task_storage);
}

/** @copydoc osal_task_delete */
void osal_task_delete(osal_task_handle_t task)
{
    vTaskDelete((TaskHandle_t)task);
}

/** @copydoc osal_task_suspend */
void osal_task_suspend(osal_task_handle_t task)
{
    vTaskSuspend((TaskHandle_t)task);
}

/** @copydoc osal_task_is_suspended */
bool osal_task_is_suspended(osal_task_handle_t task)
{
    return osal_freertos_port_task_is_suspended(task);
}

/** @copydoc osal_task_stack_high_water_mark */
uint32_t osal_task_stack_high_water_mark(osal_task_handle_t task)
{
    return osal_freertos_port_stack_high_water_bytes(task);
}

/** @copydoc osal_free_heap_size */
size_t osal_free_heap_size(void)
{
    return xPortGetFreeHeapSize();
}

/** @copydoc osal_minimum_free_heap_size */
size_t osal_minimum_free_heap_size(void)
{
    return xPortGetMinimumEverFreeHeapSize();
}

/** @copydoc osal_internal_heap_info */
bool osal_internal_heap_info(osal_internal_heap_info_t *info)
{
    return osal_freertos_port_internal_heap_info(info);
}

/** @copydoc osal_mutex_create_static */
osal_semaphore_handle_t osal_mutex_create_static(osal_semaphore_storage_t *storage)
{
    return (osal_semaphore_handle_t)xSemaphoreCreateMutexStatic(storage);
}

/** @copydoc osal_binary_semaphore_create_static */
osal_semaphore_handle_t osal_binary_semaphore_create_static(osal_semaphore_storage_t *storage)
{
    return (osal_semaphore_handle_t)xSemaphoreCreateBinaryStatic(storage);
}

/** @copydoc osal_semaphore_take */
bool osal_semaphore_take(osal_semaphore_handle_t semaphore, osal_ticks_t timeout)
{
    return xSemaphoreTake((SemaphoreHandle_t)semaphore, osal_to_native_ticks(timeout)) == pdTRUE;
}

/** @copydoc osal_semaphore_give */
bool osal_semaphore_give(osal_semaphore_handle_t semaphore)
{
    return xSemaphoreGive((SemaphoreHandle_t)semaphore) == pdTRUE;
}

/** @copydoc osal_semaphore_delete */
void osal_semaphore_delete(osal_semaphore_handle_t semaphore)
{
    vSemaphoreDelete((SemaphoreHandle_t)semaphore);
}

/** @copydoc osal_event_create_static */
osal_event_handle_t osal_event_create_static(osal_event_storage_t *storage)
{
    return (osal_event_handle_t)xEventGroupCreateStatic(storage);
}

/** @copydoc osal_event_set */
uint32_t osal_event_set(osal_event_handle_t event, uint32_t bits)
{
    return (uint32_t)xEventGroupSetBits((EventGroupHandle_t)event, (EventBits_t)bits);
}

/** @copydoc osal_event_wait */
uint32_t osal_event_wait(osal_event_handle_t event, const osal_event_wait_config_t *config)
{
    if (event == NULL || config == NULL) {
        return 0U;
    }
    return (uint32_t)xEventGroupWaitBits(
        (EventGroupHandle_t)event, (EventBits_t)config->bits, config->clear_on_exit, config->wait_all,
        osal_to_native_ticks(config->timeout));
}

/** @copydoc osal_event_delete */
void osal_event_delete(osal_event_handle_t event)
{
    vEventGroupDelete((EventGroupHandle_t)event);
}

/** @copydoc osal_critical_enter */
void osal_critical_enter(osal_critical_t *critical)
{
    osal_freertos_port_critical_enter(critical);
}

/** @copydoc osal_critical_exit */
void osal_critical_exit(osal_critical_t *critical)
{
    osal_freertos_port_critical_exit(critical);
}

#elif defined(CONFIG_OSAL_BACKEND_HOST)

static osal_ticks_t host_ticks_;

/** @copydoc osal_ticks_from_ms */
osal_ticks_t osal_ticks_from_ms(uint32_t milliseconds)
{
    return milliseconds;
}

/** @copydoc osal_max_delay */
osal_ticks_t osal_max_delay(void)
{
    return UINT32_MAX;
}

/** @copydoc osal_tick_count */
osal_ticks_t osal_tick_count(void)
{
    return host_ticks_;
}

/** @copydoc osal_now_ms */
uint32_t osal_now_ms(void)
{
    return host_ticks_;
}

/** @copydoc osal_now_us */
int64_t osal_now_us(void)
{
    return (int64_t)host_ticks_ * 1000;
}

/** @copydoc osal_delay_ticks */
void osal_delay_ticks(osal_ticks_t ticks)
{
    host_ticks_ += ticks;
}

/** @copydoc osal_task_create_static */
osal_task_handle_t osal_task_create_static(const osal_task_config_t *config)
{
    (void)config;
    return NULL;
}

/** @copydoc osal_task_delete */
void osal_task_delete(osal_task_handle_t task)
{
    (void)task;
}

/** @copydoc osal_task_suspend */
void osal_task_suspend(osal_task_handle_t task)
{
    (void)task;
}

/** @copydoc osal_task_is_suspended */
bool osal_task_is_suspended(osal_task_handle_t task)
{
    (void)task;
    return false;
}

/** @copydoc osal_task_stack_high_water_mark */
uint32_t osal_task_stack_high_water_mark(osal_task_handle_t task)
{
    (void)task;
    return 0U;
}

/** @copydoc osal_free_heap_size */
size_t osal_free_heap_size(void)
{
    return 0U;
}

/** @copydoc osal_minimum_free_heap_size */
size_t osal_minimum_free_heap_size(void)
{
    return 0U;
}

/** @copydoc osal_internal_heap_info */
bool osal_internal_heap_info(osal_internal_heap_info_t *info)
{
    (void)info;
    return false;
}

/** @copydoc osal_critical_enter */
void osal_critical_enter(osal_critical_t *critical)
{
    (void)critical;
}

/** @copydoc osal_critical_exit */
void osal_critical_exit(osal_critical_t *critical)
{
    (void)critical;
}

/** @copydoc osal_mutex_create_static */
osal_semaphore_handle_t osal_mutex_create_static(osal_semaphore_storage_t *storage)
{
    if (storage != NULL) {
        storage->available = true;
    }
    return storage;
}

/** @copydoc osal_binary_semaphore_create_static */
osal_semaphore_handle_t osal_binary_semaphore_create_static(osal_semaphore_storage_t *storage)
{
    if (storage != NULL) {
        storage->available = false;
    }
    return storage;
}

/** @copydoc osal_semaphore_take */
bool osal_semaphore_take(osal_semaphore_handle_t semaphore, osal_ticks_t timeout)
{
    osal_semaphore_storage_t *s = semaphore;
    if (s == NULL || !s->available) {
        return false;
    }
    (void)timeout;
    s->available = false;
    return true;
}

/** @copydoc osal_semaphore_give */
bool osal_semaphore_give(osal_semaphore_handle_t semaphore)
{
    osal_semaphore_storage_t *s = semaphore;
    if (s == NULL || s->available) {
        return false;
    }
    s->available = true;
    return true;
}

/** @copydoc osal_semaphore_delete */
void osal_semaphore_delete(osal_semaphore_handle_t semaphore)
{
    osal_semaphore_storage_t *s = semaphore;
    if (s != NULL) {
        s->available = false;
    }
}

/** @copydoc osal_event_create_static */
osal_event_handle_t osal_event_create_static(osal_event_storage_t *storage)
{
    (void)storage;
    return NULL;
}

/** @copydoc osal_event_set */
uint32_t osal_event_set(osal_event_handle_t event, uint32_t bits)
{
    (void)event;
    (void)bits;
    return 0U;
}

/** @copydoc osal_event_wait */
uint32_t osal_event_wait(osal_event_handle_t event, const osal_event_wait_config_t *config)
{
    (void)event;
    (void)config;
    return 0U;
}

/** @copydoc osal_event_delete */
void osal_event_delete(osal_event_handle_t event)
{
    (void)event;
}

#endif /* CONFIG_OSAL_BACKEND_FREERTOS */
