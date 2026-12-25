/** @file osal_freertos_port_types.h @brief ESP-IDF 端口的静态临界区类型映射。 */

#pragma once

#include "freertos/FreeRTOS.h"

/** @brief 可在任务与中断上下文使用的 ESP-IDF 临界区锁。 */
typedef portMUX_TYPE osal_critical_t;

/** @brief ESP-IDF 临界区锁的未持锁初值。 */
#define OSAL_CRITICAL_INITIALIZER portMUX_INITIALIZER_UNLOCKED
