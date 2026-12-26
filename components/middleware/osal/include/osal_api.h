/**
 * @file osal_api.h
 * @brief 升降桌 RTOS 无关的任务与同步接口。
 */

#pragma once

#include <stdalign.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#if defined(ESP_PLATFORM) && !defined(CONFIG_OSAL_BACKEND_FREERTOS)
#error "The ESP target requires the FreeRTOS backend"
#endif /* ESP_PLATFORM && !CONFIG_OSAL_BACKEND_FREERTOS */

#if !defined(CONFIG_OSAL_BACKEND_FREERTOS) && !defined(CONFIG_OSAL_BACKEND_HOST)
#define CONFIG_OSAL_BACKEND_HOST 1
#endif /* !CONFIG_OSAL_BACKEND_FREERTOS && !CONFIG_OSAL_BACKEND_HOST */

#if (defined(CONFIG_OSAL_BACKEND_FREERTOS) + defined(CONFIG_OSAL_BACKEND_HOST)) != 1
#error "Select exactly one osal backend"
#endif /* (CONFIG_OSAL_BACKEND_FREERTOS + CONFIG_OSAL_BACKEND_HOST) != 1 */

#if defined(CONFIG_OSAL_BACKEND_FREERTOS)
#include "backends/osal_freertos_types.h"
#elif defined(CONFIG_OSAL_BACKEND_HOST)
/** @brief 主机测试任务栈字节单元。 */
typedef uint8_t osal_stack_word_t;
/** @brief 单元测试栈使用主机自然最大对齐；不是目标 MCU 的栈 ABI。 */
#define OSAL_STACK_ALIGNMENT      alignof(max_align_t)

/** @brief 主机测试的任务控制块占位。 */
typedef max_align_t osal_task_storage_t;
/** @brief 主机测试的信号量控制块占位。 */
typedef struct osal_semaphore_storage {
    bool available;
} osal_semaphore_storage_t;
/** @brief 主机测试的事件组控制块占位。 */
typedef max_align_t osal_event_storage_t;
/** @brief host 静态队列的确定性 FIFO 状态；不模拟真实线程调度。 */
typedef struct osal_queue_storage {
    uint8_t *buffer;
    size_t   length, item_size, head, count;
} osal_queue_storage_t;
/** @brief 主机测试的临界区锁占位。 */
typedef struct osal_host_critical {
    uintptr_t state; /**< 测试可观察的临界区状态。 */
} osal_critical_t;

/** @brief 主机测试临界区锁的未持锁初值。 */
#define OSAL_CRITICAL_INITIALIZER { 0 }
#endif /* CONFIG_OSAL_BACKEND_FREERTOS */

#ifdef __cplusplus
extern "C" {
#endif

/** @brief RTOS 节拍数，单位为后端 tick。 */
typedef uint32_t osal_ticks_t;
/** @brief 不透明的静态 FIFO 句柄。 */
typedef void *osal_queue_handle_t;
/** @brief 已经过的节拍换算为毫秒；遵循后端原有舍入。 */
uint32_t osal_ticks_to_ms(osal_ticks_t ticks);
/** @brief 查询原有诊断使用的所有可字节访问堆，或内部堆（含不支持 8 位的数据）。 */
typedef enum osal_heap_scope {
    OSAL_HEAP_BYTE_ACCESSIBLE,
    OSAL_HEAP_INTERNAL,
    OSAL_HEAP_DEFAULT
} osal_heap_scope_t;
/** @brief 返回指定能力集合当前空闲字节数。 */
size_t osal_heap_free_bytes(osal_heap_scope_t scope);
/** @brief 返回指定能力集合的历史最低空闲字节数。 */
size_t osal_heap_minimum_bytes(osal_heap_scope_t scope);
/** @brief RTOS 任务优先级。 */
typedef uint32_t osal_priority_t;
/** @brief 不透明任务句柄。 */
typedef void *osal_task_handle_t;
/** @brief 不透明信号量句柄。 */
typedef void *osal_semaphore_handle_t;
/** @brief 不透明事件组句柄。 */
typedef void *osal_event_handle_t;

/** @brief 任务入口，接收创建配置提供的上下文。 */
typedef void (*osal_task_entry_t)(void *parameter);

/** @brief 查询当前任务；仅在任务上下文使用。 */
osal_task_handle_t osal_task_current(void);
/** @brief 递增目标任务的通知计数；仅在任务上下文使用。 */
void osal_task_notify_give(osal_task_handle_t task);
/** @brief 按现有计数通知语义等待；返回清除/递减前计数。 */
uint32_t osal_task_notify_take(bool clear, osal_ticks_t timeout);
/** @brief 在调用者的静态存储上创建有界 FIFO，无堆分配。 */
osal_queue_handle_t
osal_queue_create_static(size_t length, size_t item_size, uint8_t *buffer, osal_queue_storage_t *storage);
/** @brief 复制一项到 FIFO；超时或满时返回 false。 */
bool osal_queue_send(osal_queue_handle_t queue, const void *item, osal_ticks_t timeout);
/** @brief 取出 FIFO 头一项；超时或空时返回 false。 */
bool osal_queue_receive(osal_queue_handle_t queue, void *item, osal_ticks_t timeout);
/** @brief 删除静态队列对象；调用者负责保证没有并发使用者。 */
void osal_queue_delete(osal_queue_handle_t queue);
/** @brief 静态任务创建配置。 */
typedef struct osal_task_config {
    osal_task_entry_t    entry;            /**< 任务入口函数。 */
    const char          *name;             /**< 任务名称。 */
    uint32_t             stack_size_bytes; /**< 静态栈容量，单位字节。 */
    void                *parameter;        /**< 入口上下文。 */
    osal_priority_t      priority;         /**< 任务优先级。 */
    osal_stack_word_t   *stack_buffer;     /**< 静态栈缓冲区。 */
    osal_task_storage_t *task_storage;     /**< 静态 TCB 存储区。 */
} osal_task_config_t;

/** @brief 事件组等待配置。 */
typedef struct osal_event_wait_config {
    uint32_t     bits;          /**< 待等待事件位。 */
    bool         clear_on_exit; /**< 满足条件后是否清除事件位。 */
    bool         wait_all;      /**< 是否要求全部事件位满足。 */
    osal_ticks_t timeout;       /**< 最长等待节拍数。 */
} osal_event_wait_config_t;

/**
 * @brief 把毫秒转换为后端节拍。
 * @param milliseconds 时长，单位毫秒。
 * @return 后端节拍数。
 * @note 任务与 ISR 上下文均可调用。
 */
osal_ticks_t osal_ticks_from_ms(uint32_t milliseconds);

/**
 * @brief 返回最大阻塞节拍值。
 * @return 后端可表达的最大节拍数。
 * @note 任务与 ISR 上下文均可调用。
 */
osal_ticks_t osal_max_delay(void);

/**
 * @brief 返回当前后端节拍计数。
 * @return 自 RTOS 启动以来的节拍计数。
 * @note 仅任务上下文可调用，不得在 ISR 中调用。
 */
osal_ticks_t osal_tick_count(void);

/**
 * @brief 返回自系统启动以来的单调毫秒时标。
 * @return 单调毫秒时标；host 后端为虚拟时标，随 osal_delay_ticks 推进。
 * @note 任务与 ISR 上下文均可调用。
 */
uint32_t osal_now_ms(void);

/**
 * @brief 返回单调微秒时标。
 * @return 自启动起的微秒数。
 * @note host 精度为毫秒，随延时推进。
 * @note 任务与 ISR 上下文均可调用。
 */
int64_t osal_now_us(void);

/**
 * @brief 延时指定节拍。
 * @param ticks 延时节拍数。
 * @note 只能在允许阻塞的任务上下文调用。
 */
void osal_delay_ticks(osal_ticks_t ticks);

/**
 * @brief 创建静态任务。
 * @param config 任务入口、名称、栈和 TCB 配置。
 * @return 任务句柄；创建失败返回 NULL。
 * @note 仅任务上下文可调用，不得在 ISR 中调用。
 */
osal_task_handle_t osal_task_create_static(const osal_task_config_t *config);

/**
 * @brief 删除任务。
 * @param task 任务句柄；NULL 表示当前任务。
 * @note 仅任务上下文可调用，不得在 ISR 中调用。
 */
void osal_task_delete(osal_task_handle_t task);

/**
 * @brief 挂起任务。
 * @param task 任务句柄；NULL 表示当前任务。
 * @note 仅任务上下文可调用，不得在 ISR 中调用。
 */
void osal_task_suspend(osal_task_handle_t task);

/**
 * @brief 查询有效任务是否已挂起并让出处理器。
 * @param task 待查询的任务句柄。
 * @return 已挂起且不再运行时为 true，空句柄或无调度器的后端返回 false。
 * @note 仅任务上下文调用；调用方须保护句柄并保证查询期间不会恢复任务。
 */
bool osal_task_is_suspended(osal_task_handle_t task);

/**
 * @brief 读取任务剩余栈高水位。
 * @param task 任务句柄；NULL 表示当前任务。
 * @return 剩余栈高水位，单位字节。
 * @note 仅任务上下文可调用，不得在 ISR 中调用。
 */
uint32_t osal_task_stack_high_water_mark(osal_task_handle_t task);

/**
 * @brief 返回当前剩余堆字节数。
 * @return 当前可用堆字节数。
 * @note 仅任务上下文可调用，不得在 ISR 中调用。
 */
size_t osal_free_heap_size(void);

/**
 * @brief 返回运行以来最低剩余堆字节数。
 * @return 历史最低可用堆字节数。
 * @note 仅任务上下文可调用，不得在 ISR 中调用。
 */
size_t osal_minimum_free_heap_size(void);

/** @brief 内部可按字节访问的 RAM 堆诊断。 */
typedef struct osal_internal_heap_info {
    size_t free_bytes;    /**< 当前可用字节。 */
    size_t minimum_bytes; /**< 历史最低可用字节。 */
    size_t largest_bytes; /**< 当前最大连续空闲块字节。 */
} osal_internal_heap_info_t;

/** @brief 查询内部 8-bit RAM 堆信息。 @param info 输出诊断。 @return 当前平台支持且参数有效。 @note 低频任务诊断，不在 ISR 内调用。 */
bool osal_internal_heap_info(osal_internal_heap_info_t *info);

/**
 * @brief 创建静态互斥量。
 * @param storage 静态控制块存储区。
 * @return 互斥量句柄；创建失败返回 NULL。
 * @note 仅任务上下文可调用，不得在 ISR 中调用。
 */
osal_semaphore_handle_t osal_mutex_create_static(osal_semaphore_storage_t *storage);

/**
 * @brief 创建静态二值信号量。
 * @param storage 静态控制块存储区。
 * @return 信号量句柄；创建失败返回 NULL。
 * @note 仅任务上下文可调用，不得在 ISR 中调用。
 */
osal_semaphore_handle_t osal_binary_semaphore_create_static(osal_semaphore_storage_t *storage);

/**
 * @brief 获取信号量。
 * @param semaphore 信号量句柄。
 * @param timeout 最长等待节拍数。
 * @return 获取成功返回 true。
 * @note 仅任务上下文可调用，不得在 ISR 中调用。
 */
bool osal_semaphore_take(osal_semaphore_handle_t semaphore, osal_ticks_t timeout);

/**
 * @brief 释放信号量。
 * @param semaphore 信号量句柄。
 * @return 释放成功返回 true。
 * @note 仅任务上下文可调用，不得在 ISR 中调用。
 */
bool osal_semaphore_give(osal_semaphore_handle_t semaphore);

/**
 * @brief 删除信号量对象。
 * @param semaphore 信号量句柄。
 * @note 仅任务上下文可调用，不得在 ISR 中调用。
 */
void osal_semaphore_delete(osal_semaphore_handle_t semaphore);

/**
 * @brief 创建静态事件组。
 * @param storage 静态控制块存储区。
 * @return 事件组句柄；创建失败返回 NULL。
 * @note 仅任务上下文可调用，不得在 ISR 中调用。
 */
osal_event_handle_t osal_event_create_static(osal_event_storage_t *storage);

/**
 * @brief 置位事件组。
 * @param event 事件组句柄。
 * @param bits 待置位掩码。
 * @return 更新后的事件位图。
 * @note 仅任务上下文可调用，不得在 ISR 中调用。
 */
uint32_t osal_event_set(osal_event_handle_t event, uint32_t bits);

/**
 * @brief 等待事件组位。
 * @param event 事件组句柄。
 * @param config 等待位图、清除策略、匹配策略和超时节拍。
 * @return 满足条件或超时时的事件位图。
 * @note 仅任务上下文可调用，不得在 ISR 中调用。
 */
uint32_t osal_event_wait(osal_event_handle_t event, const osal_event_wait_config_t *config);

/**
 * @brief 删除事件组对象。
 * @param event 事件组句柄。
 * @note 仅任务上下文可调用，不得在 ISR 中调用。
 */
void osal_event_delete(osal_event_handle_t event);

/**
 * @brief 进入临界区。
 * @param critical 临界区锁存储。
 * @note 必须与 osal_critical_exit 配对，临界区内不得阻塞或输出日志。
 * @note 任务与 ISR 上下文均可调用。
 */
void osal_critical_enter(osal_critical_t *critical);

/**
 * @brief 退出临界区。
 * @param critical 临界区锁存储。
 * @note 任务与 ISR 上下文均可调用。
 */
void osal_critical_exit(osal_critical_t *critical);

#ifdef __cplusplus
}
#endif
