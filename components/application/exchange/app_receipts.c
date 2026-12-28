/** @file app_receipts.c @brief 独立记录受理与终态，先受理后终态、跨 TX 失败保留。 */
#include "app_receipts.h"
#include "app_trace_internal.h"

static app_receipt_record_t *find(app_receipt_book_t *book, uint32_t id)
{
    if (id)
        for (unsigned i = 0; i < APP_RECEIPT_COUNT; ++i)
            if (book->entries[i].id == id)
                return &book->entries[i];
    return NULL;
}

app_receipt_record_t *app_receipts_admit(app_receipt_book_t *book, uint32_t id, unsigned command_class)
{
    if (!id || command_class > 4U || find(book, id))
        return NULL;
    const unsigned first = command_class ? APP_RECEIPT_ORDINARY + command_class - 1U : 0U;
    const unsigned end   = command_class ? first + 1U : APP_RECEIPT_ORDINARY;
    for (unsigned i = first; i < end; ++i) {
        if (!book->entries[i].id) {
            book->entries[i] = (app_receipt_record_t){ .id = id };
            return &book->entries[i];
        }
    }
    return NULL;
}

void app_receipts_release(app_receipt_record_t *record)
{
    if (record)
        *record = (app_receipt_record_t){ 0 };
}

/** @brief 非零本机提交编号必须与预留槽一致，不能以复用的请求编号替代。 */
static bool same_trace(const app_receipt_record_t *record, uint32_t trace_id)
{
    return record && trace_id && record->trace_id == trace_id;
}

/** @brief 持 Exchange 锁记录回执失效；不从其他模块借用命令内存。 */
static void trace_discard(const app_receipt_record_t *record, app_trace_receipt_drop_t reason)
{
    app_trace_append((app_trace_entry_t){ .trace_id     = record->trace_id,
                                          .request_id   = record->id,
                                          .source       = APP_SOURCE_BLE_DIRECT,
                                          .command_type = record->command_type,
                                          .stage        = APP_TRACE_RECEIPT_DROPPED,
                                          .error        = APP_ERR_INVALID_STATE,
                                          .detail       = (uint32_t)reason });
}

bool app_receipts_discard(app_receipt_book_t *book, app_receipt_identity_t identity)
{
    app_receipt_record_t *record = find(book, identity.request_id);
    if (!same_trace(record, identity.trace_id))
        return false;
    trace_discard(record, APP_TRACE_DROP_SESSION);
    app_receipts_release(record);
    return true;
}

void app_receipts_discard_all(app_receipt_book_t *book)
{
    for (unsigned i = 0U; i < APP_RECEIPT_COUNT; ++i) {
        if (book->entries[i].id)
            trace_discard(&book->entries[i], APP_TRACE_DROP_ENDPOINT_CLOSED);
    }
    *book = (app_receipt_book_t){ 0 };
}

bool app_receipts_result(app_receipt_book_t *book, const app_command_result_t *value)
{
    app_receipt_record_t *record = find(book, value->request_id);
    if (!same_trace(record, value->trace_id) || record->command_type != value->command_type)
        return false;
    if (record->result_valid || record->result_sent)
        return false;
    record->result       = *value;
    record->result_valid = true;
    record->result_order = ++book->sequence;
    return true;
}

bool app_receipts_outcome(app_receipt_book_t *book, const operation_outcome_t *value)
{
    app_receipt_record_t *record = find(book, value->request_id);
    if (!same_trace(record, value->trace_id) || record->command_type != value->command_type)
        return false;
    if (record->outcome_valid)
        return false;
    record->outcome       = *value;
    record->outcome_valid = true;
    record->outcome_order = ++book->sequence;
    return true;
}

bool app_receipts_peek(const app_receipt_book_t *book, app_notice_t *out)
{
    bool     found = false;
    uint32_t order = 0U;
    for (unsigned i = 0; i < APP_RECEIPT_COUNT; ++i) {
        const app_receipt_record_t *record = &book->entries[i];
        if (record->result_valid && (!found || (int32_t)(record->result_order - order) < 0)) {
            *out  = (app_notice_t){ .kind = APP_NOTICE_RESULT, .data.result = record->result };
            order = record->result_order;
            found = true;
        } else if (
            record->result_sent && record->outcome_valid && (!found || (int32_t)(record->outcome_order - order) < 0)) {
            *out  = (app_notice_t){ .kind = APP_NOTICE_OUTCOME, .data.outcome = record->outcome };
            order = record->outcome_order;
            found = true;
        }
    }
    return found;
}

bool app_receipts_finish(app_receipt_book_t *book, app_receipt_identity_t identity, app_notice_kind_t kind)
{
    app_receipt_record_t *record = find(book, identity.request_id);
    if (!same_trace(record, identity.trace_id))
        return false;
    if (kind == APP_NOTICE_RESULT && record->result_valid) {
        app_trace_result(&record->result, APP_TRACE_SDK_SETTLED, APP_NOTICE_RESULT);
        record->result_valid = false;
        record->result_sent  = true;
        if (!record->result.terminal_expected)
            app_receipts_release(record);
        return true;
    }
    if (kind == APP_NOTICE_OUTCOME && record->result_sent && record->outcome_valid) {
        app_trace_outcome(&record->outcome, APP_TRACE_SDK_SETTLED, APP_NOTICE_OUTCOME);
        app_receipts_release(record);
        return true;
    }
    return false;
}

unsigned app_receipts_ready(const app_receipt_book_t *book)
{
    unsigned count = 0;
    for (unsigned i = 0; i < APP_RECEIPT_COUNT; ++i)
        count += book->entries[i].result_valid + book->entries[i].outcome_valid;
    return count;
}
