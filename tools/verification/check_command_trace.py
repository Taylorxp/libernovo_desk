"""Production typed admission + bounded command trace; fake OSAL, no hardware or protocol delivery claims."""
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2] / "components"
H = r"""
#include <assert.h>
#include <stdio.h>
#include "od2_exchange.h"
#include "od2_trace.h"
#include "osal_api.h"

static od2_trace_entry_t last(void){
    od2_trace_bounds_t snapshot;od2_trace_snapshot(&snapshot);
    od2_trace_entry_t entry;assert(snapshot.last_sequence && od2_trace_read(snapshot.last_sequence,&entry));
    assert(entry.sequence==snapshot.last_sequence);return entry;
}
static uint32_t submit(const od2_command_t *command,od2_admission_t expected){
    uint32_t trace=0;assert(od2_exchange_submit(command,&trace)==expected && trace);
    od2_trace_entry_t event=last();
    assert(event.stage==OD2_TRACE_ADMISSION && event.detail==(uint32_t)expected && event.trace_id==trace);
    assert((event.error==OD2_OK)==(expected==OD2_ADMISSION_QUEUED));
    if(command){assert(event.source==command->source && event.command_type==command->type && event.request_id==command->request_id);}
    return trace;
}
static od2_delivery_t take(uint32_t trace,od2_trace_dequeue_t kind){
    od2_delivery_t delivery;bool urgent;
    assert(od2_exchange_take_priority(&delivery,0,&urgent) && delivery.command.trace_id==trace);
    assert(urgent==(kind==OD2_TRACE_DEQUEUE_URGENT));
    assert(delivery.canceled==(kind==OD2_TRACE_DEQUEUE_CANCELED));
    od2_trace_entry_t event=last();
    assert(event.stage==OD2_TRACE_DEQUEUE && event.trace_id==trace && event.detail==(uint32_t)kind);
    return delivery;
}
static void expect(uint64_t sequence,uint32_t trace,od2_trace_stage_t stage,uint32_t detail){
    od2_trace_entry_t event;assert(od2_trace_read(sequence,&event));
    assert(event.sequence==sequence && event.trace_id==trace && event.stage==stage && event.detail==detail);
}
int main(void){
    od2_trace_bounds_t snapshot={0};od2_trace_snapshot(&snapshot);
    assert(!snapshot.first_sequence && !snapshot.last_sequence && !snapshot.overwritten);
    od2_trace_entry_t event;assert(!od2_trace_read(0,&event) && !od2_trace_read(1,&event));
    od2_command_t direct={.type=OD2_CMD_DESK_HEIGHT,.source=OD2_SOURCE_BLE_DIRECT,.request_id=37,.trace_id=999};
    assert(submit(NULL,OD2_ADMISSION_INVALID_ARGUMENT));
    assert(submit(&direct,OD2_ADMISSION_NOT_READY));
    assert(od2_exchange_start());
    assert(submit(&direct,OD2_ADMISSION_CONTROL_CLOSED));
    od2_exchange_open(OD2_ENDPOINT_CONTROL,true);
    assert(submit(&direct,OD2_ADMISSION_DIRECT_CLOSED));
    uint32_t token=od2_exchange_note_token_exhausted(&direct);
    event=last();assert(token && event.trace_id==token && event.detail==OD2_ADMISSION_TOKEN_EXHAUSTED);
    od2_route_stats_t stats;od2_exchange_statistics(OD2_ENDPOINT_CONTROL,&stats);
    assert(stats.offered==2 && stats.closed==1 && stats.full==1);

    od2_exchange_open(OD2_ENDPOINT_DIRECT,true);
    uint32_t trace=submit(&direct,OD2_ADMISSION_QUEUED);
    uint64_t first=last().sequence;assert(trace!=token && trace!=999 && direct.trace_id==999);
    uint32_t dup=submit(&direct,OD2_ADMISSION_RECEIPT_UNAVAILABLE);assert(dup!=trace);
    osal_delay_ticks(2);
    od2_delivery_t chosen=take(trace,OD2_TRACE_DEQUEUE_FIFO);
    assert(last().timestamp_ms>=2);
    od2_command_result_t result={.source=chosen.command.source,.command_type=chosen.command.type,
        .request_id=chosen.command.request_id,.trace_id=chosen.command.trace_id,.terminal_expected=true};
    od2_operation_outcome_t outcome={.source=result.source,.command_type=result.command_type,
        .request_id=result.request_id,.trace_id=result.trace_id,.outcome=OD2_COMMAND_OUTCOME_COMPLETED};
    assert(od2_exchange_result(&result) && od2_exchange_outcome(&outcome));
    od2_notice_t receipt;assert(od2_exchange_peek_receipt(&receipt)&&receipt.kind==OD2_NOTICE_RESULT);
    uint64_t no_settlement=last().sequence;
    assert(!od2_exchange_finish_receipt(result.request_id,result.trace_id,OD2_NOTICE_OUTCOME));
    assert(last().sequence==no_settlement);
    assert(od2_exchange_peek_receipt(&receipt)&&last().sequence==no_settlement);
    assert(od2_exchange_finish_receipt(result.request_id,result.trace_id,OD2_NOTICE_RESULT));
    assert(od2_exchange_peek_receipt(&receipt)&&receipt.kind==OD2_NOTICE_OUTCOME);
    assert(od2_exchange_finish_receipt(outcome.request_id,outcome.trace_id,OD2_NOTICE_OUTCOME));
    assert(!od2_exchange_peek_receipt(&receipt));
    expect(first,trace,OD2_TRACE_ADMISSION,OD2_ADMISSION_QUEUED);
    expect(first+1,dup,OD2_TRACE_ADMISSION,OD2_ADMISSION_RECEIPT_UNAVAILABLE);
    expect(first+2,trace,OD2_TRACE_DEQUEUE,OD2_TRACE_DEQUEUE_FIFO);
    expect(first+3,trace,OD2_TRACE_CONTROL_RESULT,OD2_TRACE_TERMINAL_EXPECTED);
    expect(first+4,trace,OD2_TRACE_TERMINAL,OD2_COMMAND_OUTCOME_COMPLETED);
    expect(first+5,trace,OD2_TRACE_SDK_SETTLED,OD2_NOTICE_RESULT);
    expect(first+6,trace,OD2_TRACE_SDK_SETTLED,OD2_NOTICE_OUTCOME);

    /* A local urgent stop overtakes ordinary input, regardless of trace state. */
    od2_command_t local={.type=OD2_CMD_DESK_HEIGHT,.source=OD2_SOURCE_USB_CONSOLE};
    uint32_t older=submit(&local,OD2_ADMISSION_QUEUED);
    local.type=OD2_CMD_DESK_EMERGENCY_STOP;uint32_t stop=submit(&local,OD2_ADMISSION_QUEUED);
    (void)take(stop,OD2_TRACE_DEQUEUE_URGENT);od2_exchange_finish_stop(true);
    chosen=take(older,OD2_TRACE_DEQUEUE_CANCELED);
    result=(od2_command_result_t){.source=chosen.command.source,.command_type=chosen.command.type,
        .trace_id=older,.error=OD2_ERR_INVALID_STATE,.os_error=OD2_ERROR_CANCELED_BY_STOP};
    assert(od2_exchange_result(&result));
    event=last();assert(event.trace_id==older && event.stage==OD2_TRACE_CONTROL_RESULT &&
        event.error==OD2_ERR_INVALID_STATE && event.os_error==OD2_ERROR_CANCELED_BY_STOP && event.detail==OD2_TRACE_NO_RECEIPT);

    /* Losing a session retains attribution even before any Core result exists. */
    direct.request_id=38;trace=submit(&direct,OD2_ADMISSION_QUEUED);
    assert(od2_exchange_drop_receipt(direct.request_id,trace));
    event=last();assert(event.stage==OD2_TRACE_RECEIPT_DROPPED && event.trace_id==trace &&
        event.detail==OD2_TRACE_DROP_SESSION && event.command_type==direct.type);
    (void)take(trace,OD2_TRACE_DEQUEUE_FIFO);
    result=(od2_command_result_t){.source=direct.source,.command_type=direct.type,.request_id=38,.trace_id=trace};
    assert(!od2_exchange_result(&result));
    event=last();assert(event.stage==OD2_TRACE_CONTROL_RESULT && event.detail==OD2_TRACE_RECEIPT_LOST);

    /* Administrative purge is not a Core result, but can create the old protocol reject receipt. */
    direct.request_id=39;trace=submit(&direct,OD2_ADMISSION_QUEUED);
    od2_exchange_open(OD2_ENDPOINT_CONTROL,false);
    event=last();assert(event.stage==OD2_TRACE_PURGED && event.trace_id==trace && event.os_error==OD2_ERROR_CANCELED_BY_STOP);
    assert(od2_exchange_peek_receipt(&receipt) && receipt.kind==OD2_NOTICE_RESULT &&
        receipt.data.result.trace_id==trace && receipt.data.result.error==OD2_ERR_INVALID_STATE);
    assert(od2_exchange_finish_receipt(39,trace,OD2_NOTICE_RESULT));
    event=last();assert(event.stage==OD2_TRACE_SDK_SETTLED && event.trace_id==trace);
    od2_exchange_open(OD2_ENDPOINT_CONTROL,true);
    direct.request_id=40;trace=submit(&direct,OD2_ADMISSION_QUEUED);
    (void)take(trace,OD2_TRACE_DEQUEUE_FIFO);
    od2_exchange_open(OD2_ENDPOINT_DIRECT,false);
    event=last();assert(event.stage==OD2_TRACE_RECEIPT_DROPPED && event.trace_id==trace &&
        event.detail==OD2_TRACE_DROP_ENDPOINT_CLOSED);

    /* A transport token can be reused after session reset. Old result/outcome/drop/settlement
       must never fill or release the new record (even when command type matches). */
    od2_exchange_open(OD2_ENDPOINT_DIRECT,true);
    direct.request_id=41;const uint32_t old_trace=submit(&direct,OD2_ADMISSION_QUEUED);
    (void)take(old_trace,OD2_TRACE_DEQUEUE_FIFO);
    od2_command_result_t old_result={.source=direct.source,.command_type=direct.type,.request_id=41,
                                    .trace_id=old_trace,.terminal_expected=true};
    od2_operation_outcome_t old_outcome={.source=direct.source,.command_type=direct.type,.request_id=41,
                                        .trace_id=old_trace,.outcome=OD2_COMMAND_OUTCOME_COMPLETED};
    assert(od2_exchange_result(&old_result) && od2_exchange_outcome(&old_outcome));
    od2_exchange_open(OD2_ENDPOINT_DIRECT,false);od2_exchange_open(OD2_ENDPOINT_DIRECT,true);
    const uint32_t new_trace=submit(&direct,OD2_ADMISSION_QUEUED);
    assert(old_trace!=new_trace);(void)take(new_trace,OD2_TRACE_DEQUEUE_FIFO);
    assert(!od2_exchange_result(&old_result)&&!od2_exchange_outcome(&old_outcome));
    assert(!od2_exchange_drop_receipt(41,old_trace)&&!od2_exchange_drop_receipt(41,0));
    od2_command_result_t new_result=old_result;
    od2_operation_outcome_t new_outcome=old_outcome;
    new_result.trace_id=0;new_outcome.trace_id=0;
    assert(!od2_exchange_result(&new_result)&&!od2_exchange_outcome(&new_outcome));
    new_result.trace_id=new_trace;new_outcome.trace_id=new_trace;
    new_result.command_type=OD2_CMD_KEYBOARD_SPEED;new_outcome.command_type=OD2_CMD_KEYBOARD_SPEED;
    assert(!od2_exchange_result(&new_result)&&!od2_exchange_outcome(&new_outcome));
    assert(!od2_exchange_peek_receipt(&receipt));
    new_result.command_type=direct.type;new_outcome.command_type=direct.type;
    assert(od2_exchange_result(&new_result)&&od2_exchange_outcome(&new_outcome));
    assert(!od2_exchange_finish_receipt(41,old_trace,OD2_NOTICE_RESULT));
    assert(!od2_exchange_finish_receipt(41,0,OD2_NOTICE_RESULT));
    assert(od2_exchange_peek_receipt(&receipt)&&receipt.data.result.trace_id==new_trace);
    assert(od2_exchange_finish_receipt(41,new_trace,OD2_NOTICE_RESULT));
    assert(!od2_exchange_finish_receipt(41,old_trace,OD2_NOTICE_OUTCOME));
    assert(!od2_exchange_finish_receipt(41,0,OD2_NOTICE_OUTCOME));
    assert(od2_exchange_peek_receipt(&receipt)&&receipt.data.outcome.trace_id==new_trace);
    assert(od2_exchange_finish_receipt(41,new_trace,OD2_NOTICE_OUTCOME));
    assert(!od2_exchange_peek_receipt(&receipt));

    /* Physical queue full and per-class reserve exhaustion are separately diagnosed. */
    local.type=OD2_CMD_STATE_QUERY;
    for(unsigned i=0;i<8;i++)submit(&local,OD2_ADMISSION_QUEUED);
    submit(&local,OD2_ADMISSION_ORDINARY_QUOTA);
    local.type=OD2_CMD_DESK_STOP;submit(&local,OD2_ADMISSION_QUEUED);
    submit(&local,OD2_ADMISSION_STOP_QUOTA);
    local.type=OD2_CMD_KEYBOARD_STOP;submit(&local,OD2_ADMISSION_QUEUED);
    local.type=OD2_CMD_DESK_EMERGENCY_STOP;submit(&local,OD2_ADMISSION_QUEUED);
    local.type=OD2_CMD_KEYBOARD_EMERGENCY_STOP;submit(&local,OD2_ADMISSION_QUEUED);
    submit(&local,OD2_ADMISSION_QUEUE_FULL);
    od2_exchange_open(OD2_ENDPOINT_CONTROL,false);od2_exchange_open(OD2_ENDPOINT_CONTROL,true);

    /* Direct reservation capacity can be exhausted while the physical queue is empty. */
    od2_exchange_open(OD2_ENDPOINT_DIRECT,true);
    uint32_t first_reserved=0;
    for(unsigned i=0;i<8;i++){
        direct.request_id=100+i;trace=submit(&direct,OD2_ADMISSION_QUEUED);
        (void)take(trace,OD2_TRACE_DEQUEUE_FIFO);
        if(i==0)first_reserved=trace;
    }
    direct.request_id=110;submit(&direct,OD2_ADMISSION_RECEIPT_UNAVAILABLE);
    assert(od2_exchange_drop_receipt(100,first_reserved));trace=submit(&direct,OD2_ADMISSION_QUEUED);
    (void)take(trace,OD2_TRACE_DEQUEUE_FIFO);
    od2_exchange_open(OD2_ENDPOINT_DIRECT,false);

    /* A stale snapshot can never misidentify an overwritten slot as an old event. */
    od2_trace_snapshot(&snapshot);
    const uint64_t old_first=snapshot.first_sequence,old_last=snapshot.last_sequence,old_overwritten=snapshot.overwritten;
    for(unsigned i=0;i<OD2_TRACE_CAPACITY;i++)(void)od2_exchange_note_token_exhausted(&direct);
    assert(!od2_trace_read(old_first,&event) && !od2_trace_read(old_last,&event));
    od2_trace_snapshot(&snapshot);
    assert(snapshot.last_sequence==old_last+OD2_TRACE_CAPACITY && snapshot.overwritten==old_overwritten+OD2_TRACE_CAPACITY);
    assert(snapshot.last_sequence-snapshot.first_sequence+1==OD2_TRACE_CAPACITY);
    for(uint64_t i=snapshot.first_sequence;i<=snapshot.last_sequence;i++){
        assert(od2_trace_read(i,&event) && event.sequence==i && event.stage==OD2_TRACE_ADMISSION);
        assert(event.detail==OD2_ADMISSION_TOKEN_EXHAUSTED);
    }
    assert(!od2_trace_read(snapshot.last_sequence+1,&event));
    assert(snapshot.admissions[OD2_ADMISSION_INVALID_ARGUMENT]==1 && snapshot.admissions[OD2_ADMISSION_NOT_READY]==1);
    assert(snapshot.admissions[OD2_ADMISSION_CONTROL_CLOSED]==1 && snapshot.admissions[OD2_ADMISSION_DIRECT_CLOSED]==1);
    assert(snapshot.admissions[OD2_ADMISSION_RECEIPT_UNAVAILABLE]==2);
    assert(snapshot.admissions[OD2_ADMISSION_ORDINARY_QUOTA]==1 && snapshot.admissions[OD2_ADMISSION_STOP_QUOTA]==1);
    assert(snapshot.admissions[OD2_ADMISSION_QUEUE_FULL]==1 && snapshot.admissions[OD2_ADMISSION_TOKEN_EXHAUSTED]==33);
    printf("Host sizes: trace entry=%zu bytes, bounds=%zu bytes, command=%zu, result=%zu, outcome=%zu\n",
        sizeof(od2_trace_entry_t),sizeof(od2_trace_bounds_t),sizeof(od2_command_t),sizeof(od2_command_result_t),sizeof(od2_operation_outcome_t));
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
    sources = [ROOT / n for n in ("middleware/osal/src/osal_freertos.c", "middleware/osal/src/osal_od2.c",
                                  "application/exchange/od2_exchange.c", "application/exchange/od2_receipts.c",
                                  "application/exchange/od2_trace.c")]
    exe = tmp / "trace.exe"
    subprocess.run([cc, "-std=c11", "-Wall", "-Wextra", "-Werror", *[f"-I{p}" for p in inc],
                    str(tmp / "h.c"), *map(str, sources), "-o", str(exe)], check=True, timeout=45)
    subprocess.run([str(exe)], check=True, timeout=10)
print("PASS: actual typed admission, correlation, priority dequeue/purge, guarded SDK settlement and reuse, session loss, bounded trace and stale-snapshot rejection.")
