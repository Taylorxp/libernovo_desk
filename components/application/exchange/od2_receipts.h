/** @file od2_receipts.h @brief 有界直连受理及终态记录；调用者持 Exchange 锁。 */
#pragma once
#include "od2_exchange.h"

enum {
    OD2_RECEIPT_ORDINARY = 8U,
    OD2_RECEIPT_COUNT    = OD2_DIRECT_RECEIPT_COUNT
};

typedef struct od2_receipt_record {
    uint32_t                id;
    uint32_t                result_order;
    uint32_t                outcome_order;
    bool                    result_valid;
    bool                    result_sent;
    bool                    outcome_valid;
    od2_command_result_t    result;
    od2_operation_outcome_t outcome;
} od2_receipt_record_t;

typedef struct od2_receipt_book {
    od2_receipt_record_t entries[OD2_RECEIPT_COUNT];
    uint32_t             sequence;
} od2_receipt_book_t;

bool od2_receipts_admit(od2_receipt_book_t *book, uint32_t id, unsigned command_class);
void od2_receipts_drop(od2_receipt_book_t *book, uint32_t id);
bool od2_receipts_result(od2_receipt_book_t *book, const od2_command_result_t *value);
bool od2_receipts_outcome(od2_receipt_book_t *book, const od2_operation_outcome_t *value);
bool od2_receipts_peek(const od2_receipt_book_t *book, od2_notice_t *out);
/** @brief 完整消息 SDK 提交成功后结算对应受理或终态；失败不调用。 */
bool     od2_receipts_finish(od2_receipt_book_t *book, uint32_t id, od2_notice_kind_t kind);
unsigned od2_receipts_ready(const od2_receipt_book_t *book);
