/** @file od2_receipts.h @brief 有界直连受理及终态记录；调用者持 Exchange 锁。 */
#pragma once
#include "od2_exchange.h"

enum {
    OD2_RECEIPT_ORDINARY = 8U,
    OD2_RECEIPT_COUNT    = OD2_DIRECT_RECEIPT_COUNT
};

typedef struct od2_receipt_record {
    uint32_t                id;
    uint32_t                trace_id;
    od2_command_type_t      command_type;
    uint32_t                result_order;
    uint32_t                outcome_order;
    bool                    result_valid;
    bool                    result_sent;
    bool                    outcome_valid;
    od2_command_result_t    result;
    od2_operation_outcome_t outcome;
} od2_receipt_record_t;

/** @brief 回执内部关联，数值请求编号可重用，本机提交编号必须一致。 */
typedef struct od2_receipt_identity {
    uint32_t request_id;
    uint32_t trace_id;
} od2_receipt_identity_t;

typedef struct od2_receipt_book {
    od2_receipt_record_t entries[OD2_RECEIPT_COUNT];
    uint32_t             sequence;
} od2_receipt_book_t;

/** @brief 预留成功返回持锁槽，调用者在队列公开前填写诊断编号。 */
od2_receipt_record_t *od2_receipts_admit(od2_receipt_book_t *book, uint32_t id, unsigned command_class);
/** @brief 持锁回退已知的预留槽，不按请求编号重新查找。 */
void od2_receipts_release(od2_receipt_record_t *record);
/** @brief 仅外部会话回收时记录释放，不用于正常 SDK 结算或准入失败回退。 */
bool od2_receipts_discard(od2_receipt_book_t *book, od2_receipt_identity_t identity);
/** @brief Direct 关闭时记录所有仍占用的回执并复位本路由。 */
void od2_receipts_discard_all(od2_receipt_book_t *book);
bool od2_receipts_result(od2_receipt_book_t *book, const od2_command_result_t *value);
bool od2_receipts_outcome(od2_receipt_book_t *book, const od2_operation_outcome_t *value);
bool od2_receipts_peek(const od2_receipt_book_t *book, od2_notice_t *out);
/** @brief 完整消息 SDK 提交成功后结算对应受理或终态；失败不调用。 */
bool     od2_receipts_finish(od2_receipt_book_t *book, od2_receipt_identity_t identity, od2_notice_kind_t kind);
unsigned od2_receipts_ready(const od2_receipt_book_t *book);
