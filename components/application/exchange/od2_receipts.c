/** @file od2_receipts.c @brief 独立记录受理与终态，先受理后终态、跨 TX 失败保留。 */
#include "od2_receipts.h"

static od2_receipt_record_t *find(od2_receipt_book_t *book, uint32_t id)
{
    if (id)
        for (unsigned i = 0; i < OD2_RECEIPT_COUNT; ++i)
            if (book->entries[i].id == id)
                return &book->entries[i];
    return NULL;
}

bool od2_receipts_admit(od2_receipt_book_t *book, uint32_t id, unsigned command_class)
{
    if (!id || command_class > 4U || find(book, id))
        return false;
    const unsigned first = command_class ? OD2_RECEIPT_ORDINARY + command_class - 1U : 0U;
    const unsigned end   = command_class ? first + 1U : OD2_RECEIPT_ORDINARY;
    for (unsigned i = first; i < end; ++i) {
        if (!book->entries[i].id) {
            book->entries[i] = (od2_receipt_record_t){ .id = id };
            return true;
        }
    }
    return false;
}

void od2_receipts_drop(od2_receipt_book_t *book, uint32_t id)
{
    od2_receipt_record_t *record = find(book, id);
    if (record)
        *record = (od2_receipt_record_t){ 0 };
}

bool od2_receipts_result(od2_receipt_book_t *book, const od2_command_result_t *value)
{
    od2_receipt_record_t *record = find(book, value->request_id);
    if (!record || record->result_valid || record->result_sent)
        return false;
    record->result       = *value;
    record->result_valid = true;
    record->result_order = ++book->sequence;
    return true;
}

bool od2_receipts_outcome(od2_receipt_book_t *book, const od2_operation_outcome_t *value)
{
    od2_receipt_record_t *record = find(book, value->request_id);
    if (!record || record->outcome_valid)
        return false;
    record->outcome       = *value;
    record->outcome_valid = true;
    record->outcome_order = ++book->sequence;
    return true;
}

bool od2_receipts_peek(const od2_receipt_book_t *book, od2_notice_t *out)
{
    bool     found = false;
    uint32_t order = 0U;
    for (unsigned i = 0; i < OD2_RECEIPT_COUNT; ++i) {
        const od2_receipt_record_t *record = &book->entries[i];
        if (record->result_valid && (!found || (int32_t)(record->result_order - order) < 0)) {
            *out  = (od2_notice_t){ .kind = OD2_NOTICE_RESULT, .data.result = record->result };
            order = record->result_order;
            found = true;
        } else if (
            record->result_sent && record->outcome_valid && (!found || (int32_t)(record->outcome_order - order) < 0)) {
            *out  = (od2_notice_t){ .kind = OD2_NOTICE_OUTCOME, .data.outcome = record->outcome };
            order = record->outcome_order;
            found = true;
        }
    }
    return found;
}

bool od2_receipts_finish(od2_receipt_book_t *book, uint32_t id, od2_notice_kind_t kind)
{
    od2_receipt_record_t *record = find(book, id);
    if (!record)
        return false;
    if (kind == OD2_NOTICE_RESULT && record->result_valid) {
        record->result_valid = false;
        record->result_sent  = true;
        if (!record->result.terminal_expected)
            od2_receipts_drop(book, id);
        return true;
    }
    if (kind == OD2_NOTICE_OUTCOME && record->result_sent && record->outcome_valid) {
        od2_receipts_drop(book, id);
        return true;
    }
    return false;
}

unsigned od2_receipts_ready(const od2_receipt_book_t *book)
{
    unsigned count = 0;
    for (unsigned i = 0; i < OD2_RECEIPT_COUNT; ++i)
        count += book->entries[i].result_valid + book->entries[i].outcome_valid;
    return count;
}
