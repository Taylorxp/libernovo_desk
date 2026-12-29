/** @file app_task_manager.h @brief 静态任务表的阶段启动、分组回收及健康监督。 */
#pragma once

#include "app_status.h"
#include "osal_worker.h"

typedef enum app_task_group {
    APP_TASK_GROUP_APPLICATION, /**< 控制、设备及诊断工作者。 */
    APP_TASK_GROUP_BACKGROUND,  /**< 两个共享执行池，最后释放。 */
    APP_TASK_GROUP_COUNT
} app_task_group_t;

typedef enum app_task_phase {
    APP_TASK_PHASE_POOLS,   /**< BSP、存储、交换、桌轴准备已尝试；尚未开放池客户端。 */
    APP_TASK_PHASE_MOTOR,   /**< 两个池启动已尝试；慢池供小桌板配置使用。 */
    APP_TASK_PHASE_CONTROL, /**< 电机和随动服务已尝试初始化。 */
    APP_TASK_PHASE_TOF,     /**< 控制、手控和 BLE 接入已尝试初始化。 */
    APP_TASK_PHASE_USB,     /**< 诊断命令和 D2 协议均已注册或报告失败。 */
    APP_TASK_PHASE_COUNT
} app_task_phase_t;

/** @brief 描述行持有静态资源，所有者回调仅准备、请求退出和释放资源；管理器实际创建/回收。 */
typedef struct app_task_descriptor {
    osal_worker_t worker;
    app_status_t (*prepare)(const osal_worker_t *worker);
    bool (*request_stop)(const osal_worker_t *worker);
    void (*release)(const osal_worker_t *worker);                     /**< 仅创建失败或等待真实退出后调用。 */
    void (*report)(const osal_worker_t *worker, app_status_t result); /**< 实际创建结果。 */
    bool (*can_stop)(const osal_worker_t *worker);                    /**< 可选回收预检，不得改变状态。 */
    uint8_t id;                                                       /**< 稳定行编号，同时是诊断位。 */
    uint8_t group;                                                    /**< app_task_group_t。 */
    uint8_t phase;                                                    /**< app_task_phase_t。 */
    uint8_t stop_rank;                                                /**< 高值先释放；消费者先于其依赖。 */
} app_task_descriptor_t;

/** @brief 生命周期协调者独占的阶段尝试位；失败也推进阶段，支持原降级启动。 */
typedef struct app_task_table_state {
    uint32_t attempted_phases;
} app_task_table_state_t;

typedef struct app_task_table {
    const app_task_descriptor_t *rows;
    size_t                       count;
    app_task_table_state_t      *state;
    void (*before_stop_group)(app_task_group_t group); /**< 通过预检后、首个 join 前关闭入场。 */
} app_task_table_t;

/** @brief 管理器唯一实际创建入口：准备成功后创建，失败关闭并释放资源。 */
app_status_t app_task_row_start(const app_task_descriptor_t *row);
/** @brief 管理器唯一实际回收入口：先请求退出，再等待真实退出，最后释放资源。 */
bool app_task_row_stop(const app_task_descriptor_t *row);
/** @brief 核对表完整性、栈、编号、阶段、回收顺序及行独立性。 @param table 不变表。 @return 合法。 */
bool app_task_table_validate(const app_task_table_t *table);
/** @brief 遍历指定阶段，独立启动未运行行；不跨过未经尝试的前序阶段。
 * @param table 固定任务表。 @param phase 生命周期阶段。 @return 本阶段所有行成功。
 * @note 仅串行装配上下文，调用者先执行阶段之间的非任务准备；失败行由 owner 回滚，不中断同阶段其他行。
 */
bool app_task_table_start_phase(const app_task_table_t *table, app_task_phase_t phase);
/** @brief 按回收顺序停止一组已创建的行，拒绝从任何受管任务上下文调用及后台提前释放。
 * @param table 固定任务表。 @param group 执行组。 @return 已停止；拒绝或未完成时为 false。
 * @note 仅串行行政生命周期；调用者须关闭接入、排空借用并独立确保机电安全。不是业务 STOP 或物理停车接口。
 */
bool app_task_table_stop_group(const app_task_table_t *table, app_task_group_t group);
/** @brief 更新健康锁存位。 @param table 固定任务表。 @param now_ms 单调毫秒。 @return 本次新增超时位。 */
uint32_t app_task_table_check_health(const app_task_table_t *table, uint32_t now_ms);
