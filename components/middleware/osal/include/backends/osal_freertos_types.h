/**
 * @file osal_freertos_types.h
 * @brief FreeRTOS 后端静态对象类型映射。
 */

#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "osal_freertos_port_types.h"

/** @brief 后端任务栈存储单元。 */
typedef StackType_t osal_stack_word_t;
/** @brief 任务栈起点遵循所选 RTOS 端口的 ABI 对齐。 */
#define OSAL_STACK_ALIGNMENT portBYTE_ALIGNMENT
/** @brief 静态任务控制块。 */
typedef StaticTask_t osal_task_storage_t;
/** @brief 静态信号量控制块。 */
typedef StaticSemaphore_t osal_semaphore_storage_t;
/** @brief 静态事件组控制块。 */
typedef StaticEventGroup_t osal_event_storage_t;
/** @brief 平台原生静态队列控制块。 */
typedef StaticQueue_t osal_queue_storage_t;
