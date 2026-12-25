/**
 * @file app_ipc_lock.h
 * @brief 非 OS 消息原语的临界区抽象。
 */

#pragma once

#include "osal_api.h"

/**
 * @brief 消息原语临界区锁。
 *
 * 临界区统一委托 osal 后端：FreeRTOS 后端为 portMUX 自旋临界区，可跨 task/ISR
 * 使用；host 后端为空操作，消息原语退化为单线程直通。
 * @note 临界区内只保护最短读写，不得调用日志、动态内存或可能阻塞的 API。
 */
typedef struct app_ipc_lock {
    osal_critical_t critical; /**< 跨任务与中断的临界区锁。 */
} app_ipc_lock_t;
#define APP_IPC_LOCK_INITIALIZER { .critical = OSAL_CRITICAL_INITIALIZER }

/**
 * @brief 进入临界区；host 后端为空操作。
 *
 * @param lock 临界区锁实例。
 */
static inline void app_ipc_lock_enter(app_ipc_lock_t *lock)
{
    osal_critical_enter(&lock->critical);
}

/**
 * @brief 退出临界区；host 后端为空操作。
 *
 * @param lock 临界区锁实例。
 */
static inline void app_ipc_lock_exit(app_ipc_lock_t *lock)
{
    osal_critical_exit(&lock->critical);
}
