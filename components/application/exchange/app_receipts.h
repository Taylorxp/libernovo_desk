/** @file app_receipts.h @brief 有界直连受理及终态记录；调用者持 Exchange 锁。 */
#pragma once
#include "app_exchange.h"

enum {
    APP_RECEIPT_ORDINARY = 8U,
    APP_RECEIPT_COUNT    = APP_DIRECT_RECEIPT_COUNT
};

typedef struct app_receipt_record {
    uint32_t             id;
    uint32_t             trace_id;
    app_command_type_t   command_type;
    uint32_t             result_order;
    uint32_t             outcome_order;
    bool                 result_valid;
    bool                 result_sent;
    bool                 outcome_valid;
    app_command_result_t result;
    operation_outcome_t  outcome;
} app_receipt_record_t;

/** @brief 回执内部关联，数值请求编号可重用，本机提交编号必须一致。 */
typedef struct app_receipt_identity {
    uint32_t request_id;
    uint32_t trace_id;
} app_receipt_identity_t;

typedef struct app_receipt_book {
    app_receipt_record_t entries[APP_RECEIPT_COUNT];
    uint32_t             sequence;
} app_receipt_book_t;

/** @brief 预留成功返回持锁槽，调用者在队列公开前填写诊断编号。 */
app_receipt_record_t *app_receipts_admit(app_receipt_book_t *book, uint32_t id, unsigned command_class);
/** @brief 持锁回退已知的预留槽，不按请求编号重新查找。 */
void app_receipts_release(app_receipt_record_t *record);
/** @brief 仅外部会话回收时记录释放，不用于正常 SDK 结算或准入失败回退。 */
bool app_receipts_discard(app_receipt_book_t *book, app_receipt_identity_t identity);
/** @brief Direct 关闭时记录所有仍占用的回执并复位本路由。 */
void app_receipts_discard_all(app_receipt_book_t *book);
bool app_receipts_result(app_receipt_book_t *book, const app_command_result_t *value);
bool app_receipts_outcome(app_receipt_book_t *book, const operation_outcome_t *value);
bool app_receipts_peek(const app_receipt_book_t *book, app_notice_t *out);
/** @brief 完整消息 SDK 提交成功后结算对应受理或终态；失败不调用。 */
bool     app_receipts_finish(app_receipt_book_t *book, app_receipt_identity_t identity, app_notice_kind_t kind);
unsigned app_receipts_ready(const app_receipt_book_t *book);
