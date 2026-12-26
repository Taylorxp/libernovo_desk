/**
 * @file osal_worker.h
 * @brief 静态任务槽；栈、TCB 和入口由产品装配层确定。
 */
#pragma once

#include "osal_api.h"

/** @brief 槽运行状态；静态零初始化后只允许管理器访问，不得复制活动槽。 */
typedef struct osal_worker_state {
    osal_task_storage_t storage;
    osal_task_handle_t  handle;
    unsigned            readers;
    bool                changing;
    uint32_t            last_heartbeat_ms; /**< 启动或最近完成一轮的单调毫秒。 */
    bool                heartbeat_seen;    /**< 本代已完成一次推进。 */
    bool                heartbeat_expired; /**< 本代诊断超时锁存。 */
    bool                returned;          /**< 只有统一入口在 owner 的执行循环真正返回后置位。 */
} osal_worker_state_t;

/** @brief 只读任务描述；栈和状态必须在固件整个生命周期有效。 */
typedef struct osal_worker {
    const char          *name;
    osal_task_entry_t    entry;
    osal_priority_t      priority;
    uint32_t             stack_bytes;
    osal_stack_word_t   *stack;
    osal_worker_state_t *state;
    uint32_t             period_ms;            /**< 调度等待基准，毫秒（不是硬截止期限）。 */
    uint32_t             heartbeat_timeout_ms; /**< 监测期限，0 表示仅观测不判超时。 */
} osal_worker_t;

/** @brief 同一任务代次的健康快照；超时为诊断，不触发硬件动作。 */
typedef struct osal_worker_health {
    uint32_t last_heartbeat_ms;
    bool     running;
    bool     returned;
    bool     seen;
    bool     expired;
} osal_worker_health_t;

/** @brief 当前工作者完成一轮推进后记录心跳。 @param worker 本任务静态行。 @note 仅任务上下文。 */
void osal_worker_heartbeat(const osal_worker_t *worker);
/** @brief 独立监督者判定本代首次超时。 @param worker 静态行。 @param now_ms 单调毫秒。 @return 本次新锁存。 */
bool osal_worker_check_health(const osal_worker_t *worker, uint32_t now_ms);
/** @brief 只读获取健康状态。 @param worker 静态行。 @param health 快照出参。 @return 参数有效。 */
bool osal_worker_read_health(const osal_worker_t *worker, osal_worker_health_t *health);

/** @brief 按行启动任务。 @param worker 静态描述。 @param expected 所有者入口。 @return 已运行或创建成功；入口不符、状态切换中或创建失败返回 false。 */
bool osal_worker_start(const osal_worker_t *worker, osal_task_entry_t expected);
/** @brief 检查槽是否可用。 @param worker 静态描述。 @return 句柄已发布且未进入回收时为 true。 */
bool osal_worker_running(const osal_worker_t *worker);
/** @brief 通知工作者。 @param worker 静态描述。 @note 仅任务上下文；未启动或正在退出时不通知。 */
void osal_worker_kick(const osal_worker_t *worker);
/** @brief 借用句柄查询状态及栈水位。 @param worker 静态描述。 @param free_bytes 历史最小剩余字节。 @return 运行中为 true。 */
bool osal_worker_measure(const osal_worker_t *worker, uint32_t *free_bytes);
/** @brief 比较调用者与目标身份。 @param worker 静态描述。 @return 调用者就是此任务时为 true。 */
bool osal_worker_is_current(const osal_worker_t *worker);
/** @brief 读取历史最小剩余栈。 @param worker 静态描述。 @return 字节数；未运行返回零。 */
uint32_t osal_worker_stack_free(const osal_worker_t *worker);
/** @brief 所有者发出退出请求后，等待工作者最终自挂起并回收静态 TCB。 @param worker 静态描述。
 * @note 生命周期由所有者串行执行；不得从目标任务内调用；常驻池须先关闭成员入场并请求循环退出。底层 I/O 未返回时不强删。
 */
void osal_worker_join(const osal_worker_t *worker);
