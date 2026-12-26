"""Exercise production OTA job ownership and the production BLE reply consumer on a host.

The firmware worker callback is registered with a deterministic test pool. Flash, BLE TX,
reboot and time are instrumented fakes: this is a lifecycle/contract test, not an OTA
signature, RF, partition, timing or power-loss test. Requires C11 GCC/Clang with pthreads.
"""
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
COMPONENTS = ROOT / "components"


def unique(name: str) -> Path:
    found = list(COMPONENTS.rglob(name))
    if len(found) != 1:
        raise RuntimeError(f"Expected one production {name}, got {found}")
    return found[0]


jobs = unique("od2_ble_jobs.c")
protocol = unique("od2_ble_protocol.c")
# Use the three production transitions, not a copy of their timing or side effects.
source = protocol.read_text(encoding="utf-8")
def entry(name):
    found = re.search(r"^static\s+void\s+" + name + r"\s*\([^;{}]*\)\s*\{.*?^}", source, re.M | re.S)
    if not found:
        raise RuntimeError(f"Cannot locate production {name}")
    return found.group()
reply_code="\n".join(entry(n) for n in ("take_ota_reply", "finish_tx", "tick_restart"))
cc = shutil.which("gcc") or shutil.which("clang")
if cc is None:
    raise SystemExit("Install host C11 GCC/Clang with pthread support")

HOST = r'''
#include <assert.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "od2_ble_jobs.h"
#include "od2_ble_ota_internal.h"
#include "od2_access_executor.h"
#include "osal_api.h"

_Thread_local unsigned mux_depth;
static void (*worker)(uint32_t);
static pthread_mutex_t sync_m = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t sync_cv = PTHREAD_COND_INITIALIZER;
static bool block_sdk, entered, permit, running;
static bool sdk_active, change_in_call, fail_sdk, reject_tx, rx_leased_, started_, stopping, lease_wait;
static unsigned begins, chunks, finishes, resets, confirms, acks, restarts, released, kicks;
static unsigned generation, ack_result;
static char ack_id[128], ack_error[64];
static int reassembly_;
static const uint8_t payload[] = {65, 42, 13};
static const uint8_t rid[] = "job.1";
static unsigned calls(void) { return begins + chunks + finishes; }
static void observe_unlocked(void) { assert(mux_depth == 0); }
static void set_session(unsigned s) { generation=s; od2_ble_jobs_session_changed(s); }
static desk_ble_message_t make_job(desk_ble_message_kind_t kind) {
    desk_ble_message_t m = {0};
    m.kind=kind; m.request_id=(desk_ble_bytes_t){rid,sizeof(rid)-1};
    m.chunk_data=(desk_ble_bytes_t){payload,sizeof(payload)};
    return m;
}
static void run(void) { observe_unlocked(); assert(worker); worker(100); }
static uint32_t od2_ble_session_generation(void) { return generation; }
static const char *od2_status_name(od2_status_t e) { assert(e!=OD2_OK); return "SDK_ERROR"; }
static void desk_ble_reassembly_reset(int *p) { assert(p==&reassembly_); ++released; }
typedef struct {const char *request_id,*error_code;uint32_t result;} response_view_t;
static od2_status_t send_response_to_session(const response_view_t *reply,uint32_t session) {
    const char *id=reply->request_id,*err=reply->error_code;uint32_t code=reply->result;
    assert(session==generation);
    observe_unlocked(); assert(!rx_leased_); ++acks;
    assert(strlen(id)<sizeof(ack_id) && strlen(err)<sizeof(ack_error));
    strcpy(ack_id,id); strcpy(ack_error,err); ack_result=code;
    return reject_tx?OD2_ERR_INVALID_STATE:OD2_OK;
}
static uint32_t clock_ms=UINT32_MAX-250, unpair_due_ms_, last_delta_eval_ms_, last_full_state_ms_;
static uint64_t last_full_state_seq_;
static void *last_state_json_;
static struct {void *snapshot; uint64_t seq; uint32_t sampled_ms,unpair_generation; bool full,unpair;} after_tx_;
static struct {bool waiting_tx,armed;uint32_t due;}restart_;
typedef enum {OD2_TX_WAIT,OD2_TX_DONE,OD2_TX_FAILED} od2_tx_result_t;
enum {BLE_UNPAIR_DRAIN_TIMEOUT_MS=2000};
static int64_t osal_now_us(void){return (int64_t)clock_ms*1000;}
static unsigned state_requests, deletes, unpairs, unpair_cancels;
static void od2_ble_protocol_request_state(void){++state_requests;}
static void cJSON_Delete(void *p){(void)p;++deletes;}
static void od2_ble_unpair_notification_sent(uint32_t g){assert(g==77);++unpairs;}
static void od2_ble_unpair_cancel(uint32_t g){assert(g==77);++unpair_cancels;}
static void platform_restart(void) {observe_unlocked(); ++restarts;}
static void finish_receipt_tx(od2_tx_result_t r,uint32_t n){(void)r;(void)n;}
#include "reply.inc"

bool od2_access_work_enable(od2_access_member_t id){
    void (*cb)(uint32_t)=od2_ble_jobs_step;
    observe_unlocked(); assert(id==OD2_ACCESS_OTA && cb); if(worker) return false; worker=cb; return true;
}
void od2_access_work_kick(od2_access_member_t id) { assert(id==OD2_ACCESS_OTA); observe_unlocked(); ++kicks; }
void od2_access_work_disable(od2_access_member_t id) {
    observe_unlocked(); assert(id==OD2_ACCESS_OTA);
    pthread_mutex_lock(&sync_m);
    if (block_sdk && running) {
        desk_ble_message_t probe=make_job(DESK_BLE_MESSAGE_FIRMWARE_UPDATE_BEGIN);
        assert(!od2_ble_jobs_submit(&probe,generation));  /* admission closed before lease drain */
        stopping=true; permit=true; pthread_cond_broadcast(&sync_cv);
        while(running) pthread_cond_wait(&sync_cv,&sync_m);
    }
    worker=NULL;
    pthread_mutex_unlock(&sync_m);
}
bool od2_ble_ota_active(void) { observe_unlocked(); return sdk_active; }
void od2_ble_ota_reset(void) {
    observe_unlocked();
    if(stopping) { pthread_mutex_lock(&sync_m); assert(!running); pthread_mutex_unlock(&sync_m); }
    sdk_active=false; ++resets;
}
void od2_ble_ota_poll(void) { observe_unlocked(); }
void od2_ble_ota_confirm_running(void) { observe_unlocked(); ++confirms; }
static od2_status_t backend(const desk_ble_message_t *m,uint32_t *result) {
    observe_unlocked(); assert(m && result);
    assert(m->chunk_data.data==payload && m->chunk_data.size==sizeof(payload) && m->chunk_data.data[1]==42);
    if(block_sdk) {
        pthread_mutex_lock(&sync_m); entered=true; pthread_cond_broadcast(&sync_cv);
        while(!permit) pthread_cond_wait(&sync_cv,&sync_m);
        pthread_mutex_unlock(&sync_m);
    }
    if(change_in_call) { change_in_call=false; set_session(generation+1); }
    if(fail_sdk) return -77;
    if(m->kind==DESK_BLE_MESSAGE_FIRMWARE_UPDATE_BEGIN) sdk_active=true;
    if(m->kind==DESK_BLE_MESSAGE_FIRMWARE_UPDATE_FINISH) sdk_active=false;
    *result=1; return OD2_OK;
}
od2_status_t od2_ble_ota_begin(const desk_ble_message_t *m,uint32_t *r){ if(lease_wait)return OD2_ERR_NOT_FINISHED; ++begins; return backend(m,r); }
od2_status_t od2_ble_ota_chunk(const desk_ble_message_t *m,uint32_t *r){ ++chunks; return backend(m,r); }
od2_status_t od2_ble_ota_finish(const desk_ble_message_t *m,uint32_t *r){ ++finishes; return backend(m,r); }

static void init(void) {
    assert(od2_ble_jobs_start());
    set_session(generation+1); run();
    started_=true; rx_leased_=false; fail_sdk=false; reject_tx=false; restart_.armed=restart_.waiting_tx=false;
}
static void submit(desk_ble_message_kind_t kind) {
    desk_ble_message_t m=make_job(kind); assert(od2_ble_jobs_submit(&m,generation));
    rx_leased_=true; assert(!od2_ble_jobs_submit(&m,generation));
}
static void consume(void) { take_ota_reply(); assert(!rx_leased_); }
static void expect_restart(bool queued, bool cancel, od2_tx_result_t outcome) {
    unsigned before=restarts;
    if(queued) {
        assert(restart_.waiting_tx && !restart_.armed);
        tick_restart(clock_ms+600);assert(restarts==before);
        finish_tx(OD2_TX_WAIT,clock_ms+700);assert(!restart_.armed);
        clock_ms+=1000;finish_tx(outcome,clock_ms);
    }
    assert(restart_.armed && !restart_.waiting_tx);
    tick_restart(clock_ms+499);assert(restarts==before);
    started_=!cancel;tick_restart(clock_ms+500);
    assert(restarts==before+(cancel?0:1)); tick_restart(clock_ms+501);
    assert(restarts==before+(cancel?0:1));clock_ms+=1000;
}
static void check_state_and_unpair(void) {
    const unsigned n=confirms;
    int a,b;after_tx_.snapshot=&a;after_tx_.sampled_ms=123;after_tx_.seq=88;after_tx_.full=true;
    after_tx_.unpair=true;after_tx_.unpair_generation=77;
    finish_tx(OD2_TX_WAIT,540);assert(!last_state_json_ && !last_full_state_ms_ && !unpairs && !deletes);
    finish_tx(OD2_TX_DONE,600);assert(last_state_json_==&a && !after_tx_.snapshot && unpairs==1 && !unpair_cancels);
    assert(last_delta_eval_ms_==123 && last_full_state_ms_==123 && last_full_state_seq_==88);
    assert(unpair_due_ms_==2600);run();assert(confirms==n+1);
    after_tx_.snapshot=&b;after_tx_.seq=89;after_tx_.unpair=true;after_tx_.sampled_ms=777;
    finish_tx(OD2_TX_FAILED,750);run();assert(last_state_json_==&a && !after_tx_.snapshot && confirms==n+1);
    assert(last_delta_eval_ms_==123 && last_full_state_seq_==88 && state_requests==1 && unpair_cancels==1);
}
static void *dispatch_thread(void *ignored) {
    (void)ignored; run();
    pthread_mutex_lock(&sync_m); running=false; pthread_cond_broadcast(&sync_cv); pthread_mutex_unlock(&sync_m);
    return NULL;
}
int main(void) {
    desk_ble_message_t m=make_job(DESK_BLE_MESSAGE_FIRMWARE_UPDATE_BEGIN);
    assert(!od2_ble_jobs_submit(&m,0)); assert(!od2_ble_jobs_confirm());
    init();
    assert(!od2_ble_jobs_submit(NULL,generation)); assert(!od2_ble_jobs_take(NULL));
    assert(!od2_ble_jobs_submit(&m,generation-1));
    m.request_id.data=NULL; assert(!od2_ble_jobs_submit(&m,generation));
    assert(od2_ble_jobs_confirm()); assert(od2_ble_jobs_confirm()); assert(confirms==0); run(); assert(confirms==1);
    lease_wait=true;
    submit(DESK_BLE_MESSAGE_FIRMWARE_UPDATE_BEGIN);run();take_ota_reply();assert(rx_leased_&&!begins);
    od2_ble_jobs_abort();run();consume();assert(!begins);lease_wait=false;
    for(int k=6;k<=8;k++) {
        unsigned before=acks, before_rel=released;
        submit((desk_ble_message_kind_t)k); take_ota_reply(); assert(rx_leased_ && acks==before);
        run(); consume(); assert(acks==before+1 && released==before_rel+1);
        assert(!strcmp(ack_id,"job.1") && !ack_error[0] && ack_result==1);
        take_ota_reply(); assert(acks==before+1);  /* consume once */
        if(k==8)expect_restart(true,false,OD2_TX_DONE);
    }
    assert(begins==1 && chunks==1 && finishes==1 && restarts==1);
    /* A queued job revoked on generation change must never enter flash. */
    for(int k=6;k<=8;k++) {
        unsigned n=calls(), ack=acks, restart=restarts; submit((desk_ble_message_kind_t)k);
        set_session(generation+1); run(); consume();
        assert(calls()==n && acks==ack && restarts==restart);
    }
    /* Explicit abort of a queued job in the same session reports a rejection, not success. */
    unsigned n=calls(); submit(DESK_BLE_MESSAGE_FIRMWARE_UPDATE_FINISH);
    od2_ble_jobs_abort(); run(); consume(); assert(calls()==n && ack_result==3 && ack_error[0] && restarts==1);
    /* Once flash starts, it may finish. Never ACK on the new connection.
       An already-selected image retains A's restart policy; other old transfers are reset. */
    for(int k=6;k<=8;k++) {
        unsigned ack=acks, restart=restarts, rs=resets;
        if(k!=6) sdk_active=true;
        submit((desk_ble_message_kind_t)k); change_in_call=true; run(); consume(); run();
        if(k==8)expect_restart(false,false,OD2_TX_WAIT);
        assert(acks==ack && restarts==restart+(k==8));
        assert(!sdk_active); if(k!=8) assert(resets>rs);
    }
    /* FINISH failure never requests reboot. A successful reply is not a phone ACK. */
    n=restarts; fail_sdk=true; submit(DESK_BLE_MESSAGE_FIRMWARE_UPDATE_FINISH); run(); consume();
    assert(ack_result==3 && ack_error[0] && restarts==n); fail_sdk=false;
    submit(DESK_BLE_MESSAGE_FIRMWARE_UPDATE_FINISH);run();consume();
    expect_restart(true,false,OD2_TX_FAILED); /* SDK already switched; transport failure does not undo. */
    reject_tx=true;submit(DESK_BLE_MESSAGE_FIRMWARE_UPDATE_FINISH);run();consume();
    expect_restart(false,false,OD2_TX_WAIT);reject_tx=false;
    submit(DESK_BLE_MESSAGE_FIRMWARE_UPDATE_FINISH);run();consume();
    expect_restart(true,true,OD2_TX_DONE);
    assert(!started_);
    check_state_and_unpair();
    /* Queued stop releases borrowed input without executing it. */
    n=calls(); submit(DESK_BLE_MESSAGE_FIRMWARE_UPDATE_CHUNK); od2_ble_jobs_stop();
    od2_ble_ota_reply_t reply;
    assert(calls()==n && !od2_ble_jobs_take(&reply) && !worker);
    init();
    /* ACTIVE stop must wait for worker lease; no fake RTOS lock is held during flash or drain. */
    block_sdk=true; permit=false; entered=false; running=true;
    submit(DESK_BLE_MESSAGE_FIRMWARE_UPDATE_BEGIN);
    pthread_t thread; assert(pthread_create(&thread,NULL,dispatch_thread,NULL)==0);
    pthread_mutex_lock(&sync_m); while(!entered) pthread_cond_wait(&sync_cv,&sync_m); pthread_mutex_unlock(&sync_m);
    od2_ble_jobs_stop(); assert(pthread_join(thread,NULL)==0);
    assert(stopping && !running && !worker && !sdk_active && !od2_ble_jobs_take(&reply));
    block_sdk=false; stopping=false; init(); submit(DESK_BLE_MESSAGE_FIRMWARE_UPDATE_BEGIN);
    run(); consume(); od2_ble_jobs_stop(); assert(kicks>0 && !sdk_active);
    return 0;
}
'''
with tempfile.TemporaryDirectory(prefix="od2-ota-jobs-") as tmp:
    t = Path(tmp)
    (t / "freertos").mkdir()
    (t / "osal_api.h").write_text(r"""#pragma once
#include <assert.h>
#include <pthread.h>
typedef pthread_mutex_t osal_critical_t;
extern _Thread_local unsigned mux_depth;
#define OSAL_CRITICAL_INITIALIZER PTHREAD_MUTEX_INITIALIZER
#define osal_critical_enter(p) do { assert(!mux_depth); pthread_mutex_lock(p); ++mux_depth; } while(0)
#define osal_critical_exit(p) do { assert(mux_depth==1); --mux_depth; pthread_mutex_unlock(p); } while(0)
#define pdMS_TO_TICKS(x) (x)
""", encoding="utf-8")
    (t / "od2_status.h").write_text("#pragma once\ntypedef int od2_status_t;\n#define OD2_OK 0\n"
                                 "#define OD2_ERR_INVALID_STATE 17\n#define OD2_ERR_NOT_SUPPORTED 18\n#define OD2_ERR_NOT_FINISHED 19\n#define OD2_ERR_TIMEOUT 20\n", encoding="utf-8")
    (t / "reply.inc").write_text(reply_code + "\n", encoding="utf-8")
    (t / "test.c").write_text(HOST, encoding="utf-8")
    exe = t / "ota_jobs.exe"
    subprocess.run([cc, "-std=c11", "-pthread", "-Wall", "-Wextra", "-Werror", "-I", str(t),
                    "-I", str(jobs.parent), "-I", str(unique("desk_ble_message.h").parent),
                    "-I", str(unique("od2_access_executor.h").parent), str(jobs), str(t / "test.c"),
                    "-o", str(exe)], check=True, timeout=45)
    subprocess.run([str(exe)], check=True, timeout=20)
print("PASS: production OTA jobs + reply boundary; queued/active session change + stop/drain; TX outcome gates state baselines, unpair and nonblocking 500ms reboot.")
