/**
 * @file app_ipc_mailbox.h
 * @brief 最新值邮箱模板（宏冲压实例化，非 OS、零动态内存）。
 */

#pragma once

#include "app_ipc_lock.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/**
 * @brief 冲压一个最新值邮箱类型与 static inline 操作集。
 *
 * 邮箱只保留最新一份数据：新数据覆盖旧数据，消费方 `take` 取走并清空。
 * 与环形队列的区别是反压语义——发送方永不被阻塞或拒绝，丢失的是旧帧
 * 而不是新帧。操作集内部自带临界区锁，调用方无需额外同步。
 *
 * 冲压产物：`mailbox_name##_t` 类型与 `_reset`、`_store`、`_take`
 * 三个 static inline 函数。
 *
 * @param mailbox_name 邮箱名前缀，同时用作 struct tag 与 typedef 名前缀。
 * @param item_type 元素类型。
 */
#define APP_IPC_MAILBOX_DEFINE(mailbox_name, item_type)                                       \
    typedef struct mailbox_name {                                                             \
        item_type      item;     /**< 最新一份数据。 */                                       \
        bool           has_item; /**< 数据是否有效。 */                                       \
        app_ipc_lock_t lock;     /**< 自带临界区锁。 */                                       \
    } mailbox_name##_t;                                                                       \
    static inline void mailbox_name##_rst(mailbox_name##_t *mailbox)                          \
    {                                                                                         \
        app_ipc_lock_enter(&mailbox->lock);                                                   \
        mailbox->has_item = false;                                                            \
        app_ipc_lock_exit(&mailbox->lock);                                                    \
    }                                                                                         \
    static inline void mailbox_name##_store(mailbox_name##_t *mailbox, const item_type *item) \
    {                                                                                         \
        app_ipc_lock_enter(&mailbox->lock);                                                   \
        mailbox->item     = *item;                                                            \
        mailbox->has_item = true;                                                             \
        app_ipc_lock_exit(&mailbox->lock);                                                    \
    }                                                                                         \
    static inline bool mailbox_name##_take(mailbox_name##_t *mailbox, item_type *item)        \
    {                                                                                         \
        if (item == NULL) {                                                                   \
            return false;                                                                     \
        }                                                                                     \
        app_ipc_lock_enter(&mailbox->lock);                                                   \
        const bool available = mailbox->has_item;                                             \
        if (available) {                                                                      \
            *item             = mailbox->item;                                                \
            mailbox->has_item = false;                                                        \
        }                                                                                     \
        app_ipc_lock_exit(&mailbox->lock);                                                    \
        return available;                                                                     \
    }
