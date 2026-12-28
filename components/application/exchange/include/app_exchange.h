/**
 * @file app_exchange.h
 * @brief OD2 固定路由：生产者只复制消息，控制、直连和 Mesh 各自消费。
 */
#pragma once

#include "app_events.h"
#include "app_observation.h"

enum {
    APP_DIRECT_RECEIPT_COUNT = 12U
}; /**< 8 普通 + 4 停止类保留事务。 */

typedef enum app_endpoint {
    APP_ENDPOINT_CONTROL,
    APP_ENDPOINT_DIRECT,
    APP_ENDPOINT_MESH,
    APP_ENDPOINT_COUNT
} app_endpoint_t;

typedef enum app_notice_kind {
    APP_NOTICE_RESULT,
    APP_NOTICE_OUTCOME,
    APP_NOTICE_STATE,
    APP_NOTICE_FAULT
} app_notice_kind_t;

typedef struct app_notice {
    app_notice_kind_t kind;
    union {
        app_command_result_t        result;
        operation_outcome_t         outcome;
        app_state_changed_event_t   state;
        app_component_fault_event_t fault;
    } data;
} app_notice_t;

/** @brief 统计按路由区分满/未上线；水位指消息个数，不是栈字节。 */
typedef struct app_route_stats {
    uint32_t offered, delivered, full, closed, discarded, peak, max_wait_ms, coalesced;
} app_route_stats_t;

/** @brief 组合根在任何生产者之前初始化进程期唤醒量；失败返回 false。 */
bool app_exchange_start(void);
/** @brief 由唯一生命周期所有者开关一个端点。关闭会丢弃未受理消息并计数。 */
void app_exchange_open(app_endpoint_t endpoint, bool open);
/** @brief 单次入口准入判定，不表示 Control 业务受理或执行终态。 */
typedef enum app_admission {
    APP_ADMISSION_QUEUED = 0,
    APP_ADMISSION_INVALID_ARGUMENT,
    APP_ADMISSION_NOT_READY,
    APP_ADMISSION_CONTROL_CLOSED,
    APP_ADMISSION_DIRECT_CLOSED,
    APP_ADMISSION_RECEIPT_UNAVAILABLE, /**< 回执编号重复或相应类预留容量耗尽。 */
    APP_ADMISSION_ORDINARY_QUOTA,
    APP_ADMISSION_STOP_QUOTA,
    APP_ADMISSION_QUEUE_FULL,
    APP_ADMISSION_TOKEN_EXHAUSTED, /**< 接入层本机请求编号槽用尽，尚未调用 Exchange。 */
    APP_ADMISSION_COUNT
} app_admission_t;
/**
 * @brief 非阻塞复制单个输入，返回本次准入原因。
 * @param command 输入命令，可为 NULL（非法参数）。
 * @param trace_id 可选的本机诊断编号输出；成功和失败均分配。
 * @return 准入判定，QUEUED 不代表业务受理。
 * @note 关闭、回执不可用、总队列满、类别配额满依此优先诊断；不改变各类准入规则。
 */
app_admission_t app_exchange_submit(const app_command_t *command, uint32_t *trace_id);
/** @brief 接入编号耗尽时记一次入口失败，不占 Control 队列或路由计数。 */
uint32_t app_exchange_note_token_exhausted(const app_command_t *command);
/** @brief 兼容布尔入口；true 只表示准入，不表示控制受理或物理运动。 */
bool app_exchange_command(const app_command_t *command);
typedef struct app_delivery {
    app_command_t command;
    bool          canceled;
} app_delivery_t;
/** @brief 仅 Control 取出一个 FIFO 项；超时无项返回 false，canceled 项不得驱动设备。 */
bool app_exchange_take_command(app_delivery_t *delivery, uint32_t timeout_ms);
/** @brief Control 优先领取已入队的急停，否则正常 FIFO；urgent=true 必须回填实际分发结果。 */
bool app_exchange_take_priority(app_delivery_t *delivery, uint32_t timeout_ms, bool *urgent);
/** @brief 仅 Control 等待配置写时使用；dispatch 成败必须随后交给 finish_stop。 */
bool app_exchange_take_stop(app_command_t *stop);
/** @brief 普通配额耗尽时仅取急停，不阻塞；须调用 finish_stop。 */
bool app_exchange_take_urgent(app_command_t *stop);
/** @brief 仅 Control 回填紧急通道的实际分发结果；成功才使被超越的旧运动失效。 */
void app_exchange_finish_stop(bool dispatched);
/** @brief Direct 且带请求 ID 时尝试入队；非 Direct 或无请求 ID 是无需路由的成功空操作。 */
bool app_exchange_result(const app_command_result_t *result);
/** @brief 为有请求 ID 的 Direct 请求投递终态；成功不保证无线送达，非 Direct 不入队。 */
bool app_exchange_outcome(const operation_outcome_t *outcome);
/** @brief 仅 Direct 非破坏性读取已保存的受理或终态。 */
bool app_exchange_peek_receipt(app_notice_t *notice);
/** @brief 完整消息成功后按本机提交编号结算；迟到结算与失败不释放新记录。 */
bool app_exchange_finish_receipt(uint32_t request_id, uint32_t trace_id, app_notice_kind_t kind);
/** @brief 旧连接只回收相应的请求和本机提交编号；不误释放重用编号的新记录。 */
bool app_exchange_drop_receipt(uint32_t request_id, uint32_t trace_id);
/** @brief 提交最新状态变更提示；合并旧提示的位图和最新序号，不占结果或故障 FIFO。 */
bool app_exchange_state(const app_state_changed_event_t *state);
/** @brief 提交组件故障通知；与 Mesh 路由及控制队列隔离。 */
bool app_exchange_fault(const app_component_fault_event_t *fault);
/** @brief 仅 Direct owner 非阻塞取故障或合并状态提示；事务通过 peek/finish 单独结算。 */
bool app_exchange_take_notice(app_notice_t *notice);
/** @brief 向 Mesh owner 复制档位广播意图；满载或关闭返回 false。 */
bool app_exchange_gear(const app_mesh_gear_event_t *gear);
/** @brief 仅 Mesh owner 读取档位意图；调用者获得内联副本。 */
bool app_exchange_take_gear(app_mesh_gear_event_t *gear);
/** @brief 手控器只发布最新 UI 样本；不直接写 Control 快照，读取消费由唯一 Control 完成。 */
void app_exchange_hand_lock(bool locked);
/** @brief 仅 Control 获取并清除最新样本标记；无变化返回 false。 */
bool app_exchange_take_hand_lock(bool *locked);
/** @brief 对端点的投递/drop/水位/等待统计作线程安全拷贝。 */
void app_exchange_statistics(app_endpoint_t endpoint, app_route_stats_t *out);

/** @brief 仅 Control 发布完整观察值；关闭控制端点后拒绝迟到发布。 */
void app_exchange_publish_view(const app_observation_t *view);
/** @brief 读取同一次发布的观察值；无发布时返回 false 且清空输出。 */
bool app_exchange_read_view(app_observation_t *view);
/** @brief 手控器仅取同一共享观察值中的桌面字段。 */
bool app_exchange_read_desk(desk_snapshot_t *desk);
/** @brief 手控器仅取同一共享观察值中的随动字段。 */
bool app_exchange_read_follow(follow_service_status_t *follow);
/** @brief 获取同一发布的手控档位保存结果及序号。 */
bool app_exchange_read_hand_save(uint8_t *gear, uint32_t *sequence);
/** @brief 获取已发布的设备能力上限；未发布返回零。 */
float app_exchange_keyboard_max_mm(void);
