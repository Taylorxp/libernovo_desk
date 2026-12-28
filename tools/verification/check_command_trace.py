"""Production typed admission + bounded command trace; fake OSAL, no hardware or protocol delivery claims."""
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2] / "components"
H = r"""
#include <assert.h>
#include <stdio.h>
#include "app_exchange.h"
#include "app_trace.h"
#include "osal_api.h"

static app_trace_entry_t last(void){
    app_trace_bounds_t snapshot;app_trace_snapshot(&snapshot);
    app_trace_entry_t entry;assert(snapshot.last_sequence && app_trace_read(snapshot.last_sequence,&entry));
    assert(entry.sequence==snapshot.last_sequence);return entry;
}
static uint32_t submit(const app_command_t *command,app_admission_t expected){
    uint32_t trace=0;assert(app_exchange_submit(command,&trace)==expected && trace);
    app_trace_entry_t event=last();
    assert(event.stage==APP_TRACE_ADMISSION && event.detail==(uint32_t)expected && event.trace_id==trace);
    assert((event.error==APP_OK)==(expected==APP_ADMISSION_QUEUED));
    if(command){assert(event.source==command->source && event.command_type==command->type && event.request_id==command->request_id);}
    return trace;
}
static app_delivery_t take(uint32_t trace,app_trace_dequeue_t kind){
    app_delivery_t delivery;bool urgent;
    assert(app_exchange_take_priority(&delivery,0,&urgent) && delivery.command.trace_id==trace);
    assert(urgent==(kind==APP_TRACE_DEQUEUE_URGENT));
    assert(delivery.canceled==(kind==APP_TRACE_DEQUEUE_CANCELED));
    app_trace_entry_t event=last();
    assert(event.stage==APP_TRACE_DEQUEUE && event.trace_id==trace && event.detail==(uint32_t)kind);
    return delivery;
}
static void expect(uint64_t sequence,uint32_t trace,app_trace_stage_t stage,uint32_t detail){
    app_trace_entry_t event;assert(app_trace_read(sequence,&event));
    assert(event.sequence==sequence && event.trace_id==trace && event.stage==stage && event.detail==detail);
}
int main(void){
    app_trace_bounds_t snapshot={0};app_trace_snapshot(&snapshot);
    assert(!snapshot.first_sequence && !snapshot.last_sequence && !snapshot.overwritten);
    app_trace_entry_t event;assert(!app_trace_read(0,&event) && !app_trace_read(1,&event));
    app_command_t direct={.type=APP_CMD_DESK_HEIGHT,.source=APP_SOURCE_BLE_DIRECT,.request_id=37,.trace_id=999};
    assert(submit(NULL,APP_ADMISSION_INVALID_ARGUMENT));
    assert(submit(&direct,APP_ADMISSION_NOT_READY));
    assert(app_exchange_start());
    assert(submit(&direct,APP_ADMISSION_CONTROL_CLOSED));
    app_exchange_open(APP_ENDPOINT_CONTROL,true);
    assert(submit(&direct,APP_ADMISSION_DIRECT_CLOSED));
    uint32_t token=app_exchange_note_token_exhausted(&direct);
    event=last();assert(token && event.trace_id==token && event.detail==APP_ADMISSION_TOKEN_EXHAUSTED);
    app_route_stats_t stats;app_exchange_statistics(APP_ENDPOINT_CONTROL,&stats);
    assert(stats.offered==2 && stats.closed==1 && stats.full==1);

    app_exchange_open(APP_ENDPOINT_DIRECT,true);
    uint32_t trace=submit(&direct,APP_ADMISSION_QUEUED);
    uint64_t first=last().sequence;assert(trace!=token && trace!=999 && direct.trace_id==999);
    uint32_t dup=submit(&direct,APP_ADMISSION_RECEIPT_UNAVAILABLE);assert(dup!=trace);
    osal_delay_ticks(2);
    app_delivery_t chosen=take(trace,APP_TRACE_DEQUEUE_FIFO);
    assert(last().timestamp_ms>=2);
    app_command_result_t result={.source=chosen.command.source,.command_type=chosen.command.type,
        .request_id=chosen.command.request_id,.trace_id=chosen.command.trace_id,.terminal_expected=true};
    operation_outcome_t outcome={.source=result.source,.command_type=result.command_type,
        .request_id=result.request_id,.trace_id=result.trace_id,.outcome=APP_COMMAND_OUTCOME_COMPLETED};
    assert(app_exchange_result(&result) && app_exchange_outcome(&outcome));
    app_notice_t receipt;assert(app_exchange_peek_receipt(&receipt)&&receipt.kind==APP_NOTICE_RESULT);
    uint64_t no_settlement=last().sequence;
    assert(!app_exchange_finish_receipt(result.request_id,result.trace_id,APP_NOTICE_OUTCOME));
    assert(last().sequence==no_settlement);
    assert(app_exchange_peek_receipt(&receipt)&&last().sequence==no_settlement);
    assert(app_exchange_finish_receipt(result.request_id,result.trace_id,APP_NOTICE_RESULT));
    assert(app_exchange_peek_receipt(&receipt)&&receipt.kind==APP_NOTICE_OUTCOME);
    assert(app_exchange_finish_receipt(outcome.request_id,outcome.trace_id,APP_NOTICE_OUTCOME));
    assert(!app_exchange_peek_receipt(&receipt));
    expect(first,trace,APP_TRACE_ADMISSION,APP_ADMISSION_QUEUED);
    expect(first+1,dup,APP_TRACE_ADMISSION,APP_ADMISSION_RECEIPT_UNAVAILABLE);
    expect(first+2,trace,APP_TRACE_DEQUEUE,APP_TRACE_DEQUEUE_FIFO);
    expect(first+3,trace,APP_TRACE_CONTROL_RESULT,APP_TRACE_TERMINAL_EXPECTED);
    expect(first+4,trace,APP_TRACE_TERMINAL,APP_COMMAND_OUTCOME_COMPLETED);
    expect(first+5,trace,APP_TRACE_SDK_SETTLED,APP_NOTICE_RESULT);
    expect(first+6,trace,APP_TRACE_SDK_SETTLED,APP_NOTICE_OUTCOME);

    /* A local urgent stop overtakes ordinary input, regardless of trace state. */
    app_command_t local={.type=APP_CMD_DESK_HEIGHT,.source=APP_SOURCE_USB_CONSOLE};
    uint32_t older=submit(&local,APP_ADMISSION_QUEUED);
    local.type=APP_CMD_DESK_EMERGENCY_STOP;uint32_t stop=submit(&local,APP_ADMISSION_QUEUED);
    (void)take(stop,APP_TRACE_DEQUEUE_URGENT);app_exchange_finish_stop(true);
    chosen=take(older,APP_TRACE_DEQUEUE_CANCELED);
    result=(app_command_result_t){.source=chosen.command.source,.command_type=chosen.command.type,
        .trace_id=older,.error=APP_ERR_INVALID_STATE,.os_error=APP_ERROR_CANCELED_BY_STOP};
    assert(app_exchange_result(&result));
    event=last();assert(event.trace_id==older && event.stage==APP_TRACE_CONTROL_RESULT &&
        event.error==APP_ERR_INVALID_STATE && event.os_error==APP_ERROR_CANCELED_BY_STOP && event.detail==APP_TRACE_NO_RECEIPT);

    /* Losing a session retains attribution even before any Core result exists. */
    direct.request_id=38;trace=submit(&direct,APP_ADMISSION_QUEUED);
    assert(app_exchange_drop_receipt(direct.request_id,trace));
    event=last();assert(event.stage==APP_TRACE_RECEIPT_DROPPED && event.trace_id==trace &&
        event.detail==APP_TRACE_DROP_SESSION && event.command_type==direct.type);
    (void)take(trace,APP_TRACE_DEQUEUE_FIFO);
    result=(app_command_result_t){.source=direct.source,.command_type=direct.type,.request_id=38,.trace_id=trace};
    assert(!app_exchange_result(&result));
    event=last();assert(event.stage==APP_TRACE_CONTROL_RESULT && event.detail==APP_TRACE_RECEIPT_LOST);

    /* Administrative purge is not a Core result, but can create the old protocol reject receipt. */
    direct.request_id=39;trace=submit(&direct,APP_ADMISSION_QUEUED);
    app_exchange_open(APP_ENDPOINT_CONTROL,false);
    event=last();assert(event.stage==APP_TRACE_PURGED && event.trace_id==trace && event.os_error==APP_ERROR_CANCELED_BY_STOP);
    assert(app_exchange_peek_receipt(&receipt) && receipt.kind==APP_NOTICE_RESULT &&
        receipt.data.result.trace_id==trace && receipt.data.result.error==APP_ERR_INVALID_STATE);
    assert(app_exchange_finish_receipt(39,trace,APP_NOTICE_RESULT));
    event=last();assert(event.stage==APP_TRACE_SDK_SETTLED && event.trace_id==trace);
    app_exchange_open(APP_ENDPOINT_CONTROL,true);
    direct.request_id=40;trace=submit(&direct,APP_ADMISSION_QUEUED);
    (void)take(trace,APP_TRACE_DEQUEUE_FIFO);
    app_exchange_open(APP_ENDPOINT_DIRECT,false);
    event=last();assert(event.stage==APP_TRACE_RECEIPT_DROPPED && event.trace_id==trace &&
        event.detail==APP_TRACE_DROP_ENDPOINT_CLOSED);

    /* A transport token can be reused after session reset. Old result/outcome/drop/settlement
       must never fill or release the new record (even when command type matches). */
    app_exchange_open(APP_ENDPOINT_DIRECT,true);
    direct.request_id=41;const uint32_t old_trace=submit(&direct,APP_ADMISSION_QUEUED);
    (void)take(old_trace,APP_TRACE_DEQUEUE_FIFO);
    app_command_result_t old_result={.source=direct.source,.command_type=direct.type,.request_id=41,
                                    .trace_id=old_trace,.terminal_expected=true};
    operation_outcome_t old_outcome={.source=direct.source,.command_type=direct.type,.request_id=41,
                                        .trace_id=old_trace,.outcome=APP_COMMAND_OUTCOME_COMPLETED};
    assert(app_exchange_result(&old_result) && app_exchange_outcome(&old_outcome));
    app_exchange_open(APP_ENDPOINT_DIRECT,false);app_exchange_open(APP_ENDPOINT_DIRECT,true);
    const uint32_t new_trace=submit(&direct,APP_ADMISSION_QUEUED);
    assert(old_trace!=new_trace);(void)take(new_trace,APP_TRACE_DEQUEUE_FIFO);
    assert(!app_exchange_result(&old_result)&&!app_exchange_outcome(&old_outcome));
    assert(!app_exchange_drop_receipt(41,old_trace)&&!app_exchange_drop_receipt(41,0));
    app_command_result_t new_result=old_result;
    operation_outcome_t new_outcome=old_outcome;
    new_result.trace_id=0;new_outcome.trace_id=0;
    assert(!app_exchange_result(&new_result)&&!app_exchange_outcome(&new_outcome));
    new_result.trace_id=new_trace;new_outcome.trace_id=new_trace;
    new_result.command_type=APP_CMD_KEYBOARD_SPEED;new_outcome.command_type=APP_CMD_KEYBOARD_SPEED;
    assert(!app_exchange_result(&new_result)&&!app_exchange_outcome(&new_outcome));
    assert(!app_exchange_peek_receipt(&receipt));
    new_result.command_type=direct.type;new_outcome.command_type=direct.type;
    assert(app_exchange_result(&new_result)&&app_exchange_outcome(&new_outcome));
    assert(!app_exchange_finish_receipt(41,old_trace,APP_NOTICE_RESULT));
    assert(!app_exchange_finish_receipt(41,0,APP_NOTICE_RESULT));
    assert(app_exchange_peek_receipt(&receipt)&&receipt.data.result.trace_id==new_trace);
    assert(app_exchange_finish_receipt(41,new_trace,APP_NOTICE_RESULT));
    assert(!app_exchange_finish_receipt(41,old_trace,APP_NOTICE_OUTCOME));
    assert(!app_exchange_finish_receipt(41,0,APP_NOTICE_OUTCOME));
    assert(app_exchange_peek_receipt(&receipt)&&receipt.data.outcome.trace_id==new_trace);
    assert(app_exchange_finish_receipt(41,new_trace,APP_NOTICE_OUTCOME));
    assert(!app_exchange_peek_receipt(&receipt));

    /* Physical queue full and per-class reserve exhaustion are separately diagnosed. */
    local.type=APP_CMD_STATE_QUERY;
    for(unsigned i=0;i<8;i++)submit(&local,APP_ADMISSION_QUEUED);
    submit(&local,APP_ADMISSION_ORDINARY_QUOTA);
    local.type=APP_CMD_DESK_STOP;submit(&local,APP_ADMISSION_QUEUED);
    submit(&local,APP_ADMISSION_STOP_QUOTA);
    local.type=APP_CMD_KEYBOARD_STOP;submit(&local,APP_ADMISSION_QUEUED);
    local.type=APP_CMD_DESK_EMERGENCY_STOP;submit(&local,APP_ADMISSION_QUEUED);
    local.type=APP_CMD_KEYBOARD_EMERGENCY_STOP;submit(&local,APP_ADMISSION_QUEUED);
    submit(&local,APP_ADMISSION_QUEUE_FULL);
    app_exchange_open(APP_ENDPOINT_CONTROL,false);app_exchange_open(APP_ENDPOINT_CONTROL,true);

    /* Direct reservation capacity can be exhausted while the physical queue is empty. */
    app_exchange_open(APP_ENDPOINT_DIRECT,true);
    uint32_t first_reserved=0;
    for(unsigned i=0;i<8;i++){
        direct.request_id=100+i;trace=submit(&direct,APP_ADMISSION_QUEUED);
        (void)take(trace,APP_TRACE_DEQUEUE_FIFO);
        if(i==0)first_reserved=trace;
    }
    direct.request_id=110;submit(&direct,APP_ADMISSION_RECEIPT_UNAVAILABLE);
    assert(app_exchange_drop_receipt(100,first_reserved));trace=submit(&direct,APP_ADMISSION_QUEUED);
    (void)take(trace,APP_TRACE_DEQUEUE_FIFO);
    app_exchange_open(APP_ENDPOINT_DIRECT,false);

    /* A stale snapshot can never misidentify an overwritten slot as an old event. */
    app_trace_snapshot(&snapshot);
    const uint64_t old_first=snapshot.first_sequence,old_last=snapshot.last_sequence,old_overwritten=snapshot.overwritten;
    for(unsigned i=0;i<APP_TRACE_CAPACITY;i++)(void)app_exchange_note_token_exhausted(&direct);
    assert(!app_trace_read(old_first,&event) && !app_trace_read(old_last,&event));
    app_trace_snapshot(&snapshot);
    assert(snapshot.last_sequence==old_last+APP_TRACE_CAPACITY && snapshot.overwritten==old_overwritten+APP_TRACE_CAPACITY);
    assert(snapshot.last_sequence-snapshot.first_sequence+1==APP_TRACE_CAPACITY);
    for(uint64_t i=snapshot.first_sequence;i<=snapshot.last_sequence;i++){
        assert(app_trace_read(i,&event) && event.sequence==i && event.stage==APP_TRACE_ADMISSION);
        assert(event.detail==APP_ADMISSION_TOKEN_EXHAUSTED);
    }
    assert(!app_trace_read(snapshot.last_sequence+1,&event));
    assert(snapshot.admissions[APP_ADMISSION_INVALID_ARGUMENT]==1 && snapshot.admissions[APP_ADMISSION_NOT_READY]==1);
    assert(snapshot.admissions[APP_ADMISSION_CONTROL_CLOSED]==1 && snapshot.admissions[APP_ADMISSION_DIRECT_CLOSED]==1);
    assert(snapshot.admissions[APP_ADMISSION_RECEIPT_UNAVAILABLE]==2);
    assert(snapshot.admissions[APP_ADMISSION_ORDINARY_QUOTA]==1 && snapshot.admissions[APP_ADMISSION_STOP_QUOTA]==1);
    assert(snapshot.admissions[APP_ADMISSION_QUEUE_FULL]==1 && snapshot.admissions[APP_ADMISSION_TOKEN_EXHAUSTED]==33);
    printf("Host sizes: trace entry=%zu bytes, bounds=%zu bytes, command=%zu, result=%zu, outcome=%zu\n",
        sizeof(app_trace_entry_t),sizeof(app_trace_bounds_t),sizeof(app_command_t),sizeof(app_command_result_t),sizeof(operation_outcome_t));
    return 0;
}
"""
cc = shutil.which("gcc") or shutil.which("clang")
assert cc
with tempfile.TemporaryDirectory(prefix="od2-command-trace-") as folder:
    tmp = Path(folder)
    (tmp / "h.c").write_text(H, encoding="utf8")
    inc = [ROOT / n for n in ("common/contracts/include", "application/exchange/include",
                               "middleware/osal/include", "middleware/ipc/include")]
    sources = [ROOT / n for n in ("middleware/osal/src/osal_freertos.c", "middleware/osal/src/osal_rtos_port.c",
                                  "application/exchange/app_exchange.c", "application/exchange/app_receipts.c",
                                  "application/exchange/app_trace.c")]
    exe = tmp / "trace.exe"
    subprocess.run([cc, "-std=c11", "-Wall", "-Wextra", "-Werror", *[f"-I{p}" for p in inc],
                    str(tmp / "h.c"), *map(str, sources), "-o", str(exe)], check=True, timeout=45)
    subprocess.run([str(exe)], check=True, timeout=10)
print("PASS: actual typed admission, correlation, priority dequeue/purge, guarded SDK settlement and reuse, session loss, bounded trace and stale-snapshot rejection.")
