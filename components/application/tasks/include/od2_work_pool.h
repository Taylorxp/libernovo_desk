/**
 * @file od2_work_pool.h
 * @brief 静态后台执行器：固定成员、顺序轮转，不拥有业务数据。
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>

struct osal_worker;

/** @brief 产品表使用的快组入口，由调度器调用。 @param context 当前只读 osal_worker_t 任务行。 */
void od2_work_pool_fast_run(void *context);
/** @brief 产品表使用的慢组入口，由调度器调用。 @param context 当前只读 osal_worker_t 任务行。 */
void od2_work_pool_slow_run(void *context);

typedef enum od2_work_slot {
    OD2_WORK_OTA,
    OD2_WORK_MESH,
    OD2_WORK_PREFS,
    OD2_WORK_TRAY_STORE,
    OD2_WORK_HAND,
    OD2_WORK_DIRECT,
    OD2_WORK_COUNT
} od2_work_slot_t;
/** @brief 时间戳为单调时钟低 32 位毫秒；成员应执行一个有界工作步骤后交回执行权。 */
typedef void (*od2_work_step_t)(uint32_t now_ms);

/** 静态成员定义，仅用于执行器装配与观察，不持有业务状态。 */
typedef struct od2_work_member_spec {
    const char *name;
    const char *lane_name;
    uint32_t    interval_ms;
    bool        deadline_wakeup;
    uint32_t    budget_us; /**< 软诊断预算，不代表可强制中断。 */
} od2_work_member_spec_t;

/** @brief 从唯一成员表读取诊断配置，无效成员返回 NULL。 */
const od2_work_member_spec_t *od2_work_pool_member_spec(od2_work_slot_t id);
typedef struct od2_work_stats {
    uint32_t calls, max_step_us, max_gap_ms, overruns;
    uint32_t active_started_ms; /**< 在途步骤的开始时刻；active 为 true 时有效，低32位毫秒。 */
    uint32_t last_start_ms;     /**< 最近完成步骤的开始时刻；calls 非零时有效，低32位毫秒。 */
    bool     enabled;           /**< 固定成员当前已绑定，允许下一步入场。 */
    bool     active;            /**< 已领取步骤但尚未返回（包含关闭入场后的排空阶段）。 */
    bool     closing;           /**< 正在解绑并等待在途步骤结束。 */
} od2_work_stats_t;

/** @brief 统一管理器准备唯一后台任务，静态栈、固定优先级；重复调用返回已启动状态。 */
bool od2_work_pool_prepare(const struct osal_worker *worker);
/** @brief 独立准备 P5 快组，不等待慢组 SDK。 */
bool od2_work_pool_fast_prepare(const struct osal_worker *worker);
/** @brief 行政回收预检，全部所属成员须已解绑且不在途。 @param worker 池任务行。 @return 可回收。 */
bool od2_work_pool_can_stop(const struct osal_worker *worker);
/** @brief 关闭空池入场并请求执行循环自然返回。 @param worker 池任务行。 @return 已请求停止。
 * @note 仅串行生命周期上下文；不会代替业务模块解绑或强制中断 SDK。
 */
bool od2_work_pool_request_stop(const struct osal_worker *worker);
/** @brief 装配唯一接入执行请求端口。 */
bool od2_work_pool_attach_access(void);
/** @brief 仅启用产品静态表中的成员及其固定回调。 */
bool od2_work_pool_enable(od2_work_slot_t id);
/** @brief 由生命周期线程解绑并等待该成员退出；不得在后台步骤内自我解绑。 */
void od2_work_pool_unbind(od2_work_slot_t slot);
/** @brief 非 ISR 的唤醒提示；合并唤醒，不代表有业务消息被丢弃。 */
void od2_work_pool_kick(void);
/** @brief 快组独立唤醒；不能让 BLE 流量改变手控到期时刻。 */
void od2_work_pool_fast_kick(void);
/** @brief 在现有成员锁内复制执行状态及统计；在途耗时不计入完成统计，不包含 RF 时延。 */
void od2_work_pool_statistics(od2_work_slot_t slot, od2_work_stats_t *stats);
/** @brief 返回后台任务的栈历史最低余量字节；未启动返回 0。 */
uint32_t od2_work_pool_stack_free(void);
uint32_t od2_work_pool_fast_stack_free(void);
