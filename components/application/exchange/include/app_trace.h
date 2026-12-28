/** @file app_trace.h @brief 本机有界命令追踪，只读诊断契约。 */
#pragma once

#include "app_exchange.h"

enum {
    APP_TRACE_CAPACITY = 32U
};

/** @brief 一次本机命令与其跨层阶段；SDK 结算不证明无线对端收到。 */
typedef enum app_trace_stage {
    APP_TRACE_ADMISSION = 0,
    APP_TRACE_DEQUEUE,
    APP_TRACE_PURGED,
    APP_TRACE_CONTROL_RESULT,
    APP_TRACE_TERMINAL,
    APP_TRACE_SDK_SETTLED,
    APP_TRACE_RECEIPT_DROPPED
} app_trace_stage_t;

/** @brief DEQUEUE 的 detail 区别。取消标志不表示已产生业务回执。 */
typedef enum app_trace_dequeue {
    APP_TRACE_DEQUEUE_FIFO = 0,
    APP_TRACE_DEQUEUE_CANCELED,
    APP_TRACE_DEQUEUE_URGENT,
    APP_TRACE_DEQUEUE_STOP
} app_trace_dequeue_t;

/** @brief RECEIPT_DROPPED 的 detail 区别。 */
typedef enum app_trace_receipt_drop {
    APP_TRACE_DROP_SESSION = 0,
    APP_TRACE_DROP_ENDPOINT_CLOSED
} app_trace_receipt_drop_t;

enum {
    APP_TRACE_TERMINAL_EXPECTED = 1U,       /**< CONTROL_RESULT 的 detail 低位。 */
    APP_TRACE_NO_RECEIPT        = 1U << 16, /**< 来源无可靠 Direct 回执契约。 */
    APP_TRACE_RECEIPT_LOST      = 1U << 17  /**< Direct 回执存入失败或已清理。 */
};

/**
 * @brief 一个固定大小阶段事件。detail 依 stage 解释：准入原因、领取类型、受理标志、
 * 终态枚举、SDK 通知种类或回执释放原因；受理/终态可叠加 NO_RECEIPT/RECEIPT_LOST 标志。
 * 不记录外部 ID 字符串或命令参数。trace_id=0 表示未获得 Exchange 编号。
 */
typedef struct app_trace_entry {
    uint64_t             sequence;     /**< 从本次启动 1 开始、条目序号。 */
    uint32_t             trace_id;     /**< 本次启动的非零提交编号（32 位回绕跳过 0）。 */
    uint32_t             request_id;   /**< 原协议数值关联号，不要求全局唯一。 */
    uint32_t             timestamp_ms; /**< 单调时钟毫秒低 32 位。 */
    app_command_source_t source;
    app_command_type_t   command_type;
    app_trace_stage_t    stage;
    app_status_t         error;
    uint32_t             os_error;
    uint32_t             detail;
} app_trace_entry_t;

/** @brief 仅获得读取范围及累计计数，不冻结生产者。 */
typedef struct app_trace_bounds {
    uint64_t first_sequence;                  /**< 空时为 0。 */
    uint64_t last_sequence;                   /**< 空时为 0。 */
    uint64_t overwritten;                     /**< 启动以来因环覆盖而丢失的条目数。 */
    uint32_t admissions[APP_ADMISSION_COUNT]; /**< 按入口结果累计次数，32 位自然回绕。 */
} app_trace_bounds_t;

/** @brief 短锁复制当前边界和累计统计。@param bounds 输出对象。 */
void app_trace_snapshot(app_trace_bounds_t *bounds);
/** @brief 一次读一个序号；过期或生产者覆盖返回 false，不使用旧槽冒充。 */
bool app_trace_read(uint64_t sequence, app_trace_entry_t *entry);
