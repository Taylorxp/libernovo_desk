/** @file osal_rtos_port.c @brief OD2 所需的有界队列、任务通知和堆能力诊断扩展。 */
#include "osal_api.h"

#if defined(CONFIG_OSAL_BACKEND_FREERTOS)
#include "esp_heap_caps.h"
#include "freertos/queue.h"

uint32_t osal_ticks_to_ms(osal_ticks_t ticks)
{
    return pdTICKS_TO_MS(ticks);
}
osal_task_handle_t osal_task_current(void)
{
    return xTaskGetCurrentTaskHandle();
}
void osal_task_notify_give(osal_task_handle_t task)
{
    if (task != NULL) {
        (void)xTaskNotifyGive((TaskHandle_t)task);
    }
}
uint32_t osal_task_notify_take(bool clear, osal_ticks_t timeout)
{
    return ulTaskNotifyTake(clear ? pdTRUE : pdFALSE, timeout);
}
/** @brief 将可移植堆作用域映射到 IDF 能力；保留各旧诊断调用的原口径。 */
static uint32_t heap_caps_for(osal_heap_scope_t scope)
{
    if (scope == OSAL_HEAP_INTERNAL)
        return MALLOC_CAP_INTERNAL;
    if (scope == OSAL_HEAP_DEFAULT)
        return MALLOC_CAP_DEFAULT;
    return MALLOC_CAP_8BIT;
}
size_t osal_heap_free_bytes(osal_heap_scope_t scope)
{
    return heap_caps_get_free_size(heap_caps_for(scope));
}
size_t osal_heap_minimum_bytes(osal_heap_scope_t scope)
{
    return heap_caps_get_minimum_free_size(heap_caps_for(scope));
}
osal_queue_handle_t
osal_queue_create_static(size_t length, size_t item_size, uint8_t *buffer, osal_queue_storage_t *storage)
{
    if (length == 0 || item_size == 0 || item_size > SIZE_MAX / length || buffer == NULL || storage == NULL)
        return NULL;
    return xQueueCreateStatic(length, item_size, buffer, storage);
}
bool osal_queue_send(osal_queue_handle_t queue, const void *item, osal_ticks_t timeout)
{
    return queue != NULL && item != NULL && xQueueSend((QueueHandle_t)queue, item, timeout) == pdPASS;
}
bool osal_queue_receive(osal_queue_handle_t queue, void *item, osal_ticks_t timeout)
{
    return queue != NULL && item != NULL && xQueueReceive((QueueHandle_t)queue, item, timeout) == pdPASS;
}
void osal_queue_delete(osal_queue_handle_t queue)
{
    if (queue != NULL)
        vQueueDelete((QueueHandle_t)queue);
}
#else
#include <string.h>
uint32_t osal_ticks_to_ms(osal_ticks_t ticks)
{
    return ticks;
}
osal_task_handle_t osal_task_current(void)
{
    return NULL;
}
void osal_task_notify_give(osal_task_handle_t task)
{
    (void)task;
}
uint32_t osal_task_notify_take(bool clear, osal_ticks_t timeout)
{
    (void)clear;
    (void)timeout;
    return 0;
}
size_t osal_heap_free_bytes(osal_heap_scope_t scope)
{
    (void)scope;
    return 0;
}
size_t osal_heap_minimum_bytes(osal_heap_scope_t scope)
{
    (void)scope;
    return 0;
}
osal_queue_handle_t
osal_queue_create_static(size_t length, size_t item_size, uint8_t *buffer, osal_queue_storage_t *storage)
{
    if (length == 0 || item_size == 0 || item_size > SIZE_MAX / length || buffer == NULL || storage == NULL)
        return NULL;
    *storage = (osal_queue_storage_t){ .buffer = buffer, .length = length, .item_size = item_size };
    return storage;
}
bool osal_queue_send(osal_queue_handle_t queue, const void *item, osal_ticks_t timeout)
{
    (void)timeout;
    osal_queue_storage_t *s = queue;
    if (!s || !item || s->count >= s->length)
        return false;
    memcpy(s->buffer + ((s->head + s->count) % s->length) * s->item_size, item, s->item_size);
    ++s->count;
    return true;
}
bool osal_queue_receive(osal_queue_handle_t queue, void *item, osal_ticks_t timeout)
{
    (void)timeout;
    osal_queue_storage_t *s = queue;
    if (!s || !item || !s->count)
        return false;
    memcpy(item, s->buffer + s->head * s->item_size, s->item_size);
    s->head = (s->head + 1) % s->length;
    --s->count;
    return true;
}
void osal_queue_delete(osal_queue_handle_t queue)
{
    if (queue)
        *(osal_queue_storage_t *)queue = (osal_queue_storage_t){ 0 };
}
#endif /* CONFIG_OSAL_BACKEND_FREERTOS */
