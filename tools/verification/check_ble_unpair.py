#!/usr/bin/env python3
"""Run the production unpair owner and its Host/GAP adapters against a fake radio clock."""
from pathlib import Path
from state_fixtures import read_fixture_source
import re
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
NETWORK = ROOT / "components/services/network"
HOST = read_fixture_source((NETWORK / "net_ble_host.c"))
PROTOCOL = read_fixture_source((ROOT / "components/application/access/ble/ble_direct_protocol.c"))


def function(text, name):
    m = re.search(r"^(?:static )?\w+\s+" + name + r"\([^;{}]*\)\s*\{.*?^\}", text, re.M | re.S)
    if not m:
        raise ValueError(f"Cannot locate production function: {name}")
    return m.group()


PREAMBLE = r'''
#include <assert.h>
#include <stdatomic.h>
#include <string.h>
#include <stdio.h>
#include "net_ble_host.h"
#include "net_ble_unpair_state.h"
enum { BLE_HS_CONN_HANDLE_NONE = 65535U, DESK_BLE_ATT_MTU_MIN_BYTES=160U, BLE_ATT_MTU_DFLT=23U,
       BLE_ERR_REM_USER_CONN_TERM=19, BLE_GAP_EVENT_DISCONNECT=1, DESK_BLE_MESSAGE_EVENT=4,
       ESP_OK=0, ESP_ERR_INVALID_STATE=259 };
typedef int esp_err_t;
#define CONFIG_APP_ENABLE_BLE_MESH 0
#define APP_LOGD(...) ((void)0)
#define APP_LOGI(...) ((void)0)
#define APP_LOGW(...) ((void)0)
#define portENTER_CRITICAL(p) enter_lock(p)
#define portEXIT_CRITICAL(p) exit_lock(p)
struct ble_npl_event { int unused; };
struct link {uint16_t conn_handle;};
struct gap {unsigned type;struct {struct link conn;int reason;}disconnect;};
static app_unpair_owner_t unpair_;
static int unpair_lock_;
static bool inject_before_lock,inject_after_unlock,injected_online;
static bool locked,started_,synced=true,in_host,host_pending,mtu_exchange_requested_,mtu_retry_pending_,tx_fail;
static int adv_status,terminate_status,clear_status;
static uint32_t now_ms,session=400;
static uint16_t handle=7,mtu_=23;
static unsigned clear_calls,terminates,resumes,probes,aborts,sends;
static struct {atomic_bool drain;}io_;
static int64_t esp_timer_get_time(void){return (int64_t)now_ms*1000;}
static int64_t osal_now_us(void){return esp_timer_get_time();}
static uint16_t net_ble_session_connection(void){return handle;}
uint16_t net_ble_negotiated_mtu(void){return mtu_;}
uint32_t net_ble_session_generation(void){assert(!locked);return session;}
static void schedule_maintenance(void){assert(!locked);host_pending=true;}
static bool wake_host(void){assert(!locked);return true;}
static uint32_t net_ble_session_advance(uint16_t h){
    assert(locked && h==BLE_HS_CONN_HANDLE_NONE);handle=h;return ++session;
}
static void session_changed(uint32_t g){assert(!locked && g==session);}
static const net_ble_host_hooks_t hooks={.session_changed=session_changed};
static const net_ble_host_hooks_t *hooks_=&hooks;
static void advance_session(uint16_t h){handle=h;++session;}
static void inject(void){
    injected_online=handle!=BLE_HS_CONN_HANDLE_NONE;
    assert(net_ble_host_request_unpair()==0);
}
static void enter_lock(int *p){
    assert(p==&unpair_lock_ && !locked);
    if(inject_before_lock){inject_before_lock=false;inject();}
    locked=true;
}
static void exit_lock(int *p){
    assert(p==&unpair_lock_ && locked);locked=false;
    if(inject_after_unlock){inject_after_unlock=false;inject();}
}
static void prv_log_connection_state(const char *s,const struct link *l,int r){(void)s;(void)l;(void)r;}
static bool ble_hs_synced(void){assert(in_host);return synced;}
static void prv_request_mtu_exchange(uint16_t conn){assert(in_host&&!locked&&conn==handle);++probes;}
static int net_ble_adv_stop(void){assert(in_host&&!locked);return adv_status;}
static int start_advertising(void){assert(in_host&&!locked);++resumes;return 0;}
static int ble_gap_terminate(uint16_t conn,int reason){
    assert(in_host&&!locked&&conn==handle&&reason==BLE_ERR_REM_USER_CONN_TERM);++terminates;return terminate_status;
}
static int net_ble_security_clear_bonds(void){assert(in_host&&!locked&&handle==BLE_HS_CONN_HANDLE_NONE);++clear_calls;return clear_status;}
static struct {bool unpair;uint32_t unpair_generation;}after_tx_;
struct slice { const uint8_t *data;size_t len;};
typedef struct {unsigned kind;uint64_t message_id,sent_at_ms;struct slice event_code,event_request_id;} desk_ble_message_t;
static unsigned next_message_id(void){static unsigned id;return ++id;}
static void ble_ota_jobs_abort(void){assert(!in_host&&!locked);++aborts;}
static int send_message_control(const desk_ble_message_t *msg,bool only,uint32_t target){
    assert(!in_host&&!locked&&only&&target==session&&msg->kind==DESK_BLE_MESSAGE_EVENT);
    assert(msg->event_code.len==18 && !memcmp(msg->event_code.data,"BLE_UNPAIR_REQUEST",18));
    assert(msg->event_request_id.len>8 && !memcmp(msg->event_request_id.data,"unpair-",7));
    ++sends;return tx_fail?259:APP_OK;
}
'''
TEST = r'''
static void host(void){
    assert(host_pending);host_pending=false;in_host=true;unpair_host_event(NULL);in_host=false;
}
static void check(net_ble_unpair_phase_t p,const char *why){
    net_ble_unpair_status_t s;net_ble_unpair_status(&s);assert(s.phase==p && !strcmp(s.reason,why));
}
static void disconnect(uint16_t h){
    const struct gap data={.type=BLE_GAP_EVENT_DISCONNECT,.disconnect={.conn={.conn_handle=h}}};
    const struct gap *event=&data;in_host=true;
    switch(event->type){
#include "disconnect.inc"
    }
    in_host=false;
}
static uint32_t begin(void){
    uint32_t gen=0;assert(net_ble_host_request_unpair()==0);assert(net_ble_unpair_phase(&gen)==NET_BLE_UNPAIR_PREPARING);
    assert(net_ble_host_request_unpair()==0);uint32_t same=0;net_ble_unpair_phase(&same);assert(gen==same);
    tick_unpair(now_ms);return gen;
}
int main(void){
    assert(net_ble_host_request_unpair()==ESP_ERR_INVALID_STATE);
    started_=true;reset_unpair_();assert(!net_ble_host_take_unpair_success());
    // Exercise generations that deliberately differ from all phase numbers.
    unpair_.status.generation=100;now_ms=500;
    uint32_t g=begin();assert(g==101&&aborts==1);
    adv_status=1;host();check(NET_BLE_UNPAIR_PREPARING,"retry_adv_stop");assert(!host_pending);tick_unpair(1499);assert(!host_pending);
    adv_status=0;now_ms=1500;tick_unpair(now_ms);host();check(NET_BLE_UNPAIR_READY,"wait_notice");
    tick_unpair(now_ms);host();check(NET_BLE_UNPAIR_READY,"wait_mtu");assert(!sends&&probes);
    disconnect(99);check(NET_BLE_UNPAIR_READY,"wait_mtu");
    mtu_=185;tick_unpair(now_ms);tick_unpair(now_ms);assert(sends==1&&after_tx_.unpair_generation==g);
    disconnect(7);check(NET_BLE_UNPAIR_IDLE,"link_lost_before_drain");assert(!clear_calls);host();
    // Reconnect, late TX and Host drain from the old transaction must not advance the new one.
    advance_session(7);mtu_=185;uint32_t newer=begin();host();
    net_ble_unpair_notice_result(g,true,now_ms);host_tx_drained(g);check(NET_BLE_UNPAIR_READY,"wait_notice");
    tick_unpair(now_ms);net_ble_unpair_notice_result(newer,true,UINT32_MAX-100U);
    tick_unpair(1898);assert(io_.drain);now_ms=1899;host_tx_drained(newer);
    check(NET_BLE_UNPAIR_IDLE,"drain_timeout");assert(!clear_calls);host();
    // Explicit fast-loop timeout when Host never verifies the drain.
    now_ms=3000;g=begin();host();tick_unpair(now_ms);net_ble_unpair_notice_result(g,true,now_ms);
    tick_unpair(5000);check(NET_BLE_UNPAIR_IDLE,"drain_timeout");host_tx_drained(g);host();assert(!clear_calls);
    // Notification enqueue failure is not a successful drain.
    now_ms=5500;begin();host();tx_fail=true;tick_unpair(now_ms);check(NET_BLE_UNPAIR_IDLE,"notice_failed");
    tx_fail=false;host();assert(!clear_calls);
    // On-time drain -> disconnect -> post-disconnect clear. Soft SDK errors are retried with a bound.
    now_ms=6000;g=begin();host();tick_unpair(now_ms);net_ble_unpair_notice_result(g,true,now_ms);
    now_ms=6050;host_tx_drained(g);check(NET_BLE_UNPAIR_CLEARING,"disconnect_then_clear");
    terminate_status=1;host();check(NET_BLE_UNPAIR_CLEARING,"retry_disconnect");assert(terminates==1&&!clear_calls);tick_unpair(7049);assert(!host_pending);
    terminate_status=0;now_ms=7050;tick_unpair(now_ms);host();assert(terminates==2&&!clear_calls);
    check(NET_BLE_UNPAIR_CLEARING,"wait_disconnect");tick_unpair(8000);assert(!host_pending);
    schedule_maintenance();host();assert(terminates==2);
    disconnect(99);assert(!host_pending);disconnect(7);assert(host_pending);clear_status=9;host();
    check(NET_BLE_UNPAIR_CLEARING,"retry_bond_store");assert(!net_ble_host_take_unpair_success());
    now_ms=8050;clear_status=0;schedule_maintenance();host();assert(clear_calls==1);tick_unpair(now_ms);host();check(NET_BLE_UNPAIR_SETTLING,"advertising_quiet");
    assert(net_ble_host_take_unpair_success()==1&&!net_ble_host_take_unpair_success());tick_unpair(now_ms);
    tick_unpair(10049);assert(!host_pending);tick_unpair(10050);check(NET_BLE_UNPAIR_IDLE,"completed");host();
    // No active peer is a distinct, intentional local-only path and emits no notification.
    now_ms=11000;unsigned saved=sends;g=begin();host();synced=false;host();check(NET_BLE_UNPAIR_CLEARING,"wait_host_sync");
    synced=true;now_ms+=1000;tick_unpair(now_ms);host();tick_unpair(now_ms);
    assert(sends==saved&&net_ble_host_take_unpair_success());reset_unpair_();
    net_ble_unpair_notice_result(g,true,now_ms);check(NET_BLE_UNPAIR_IDLE,"host_reset");
    // The real GAP adapter's first lock/unlock is the linearization point.
    // A concurrent P5 hand gesture immediately before close must be canceled.
    advance_session(7);now_ms=13000;inject_before_lock=true;disconnect(7);
    assert(injected_online&&!inject_before_lock);
    check(NET_BLE_UNPAIR_IDLE,"link_lost_before_drain");host();
    tick_unpair(now_ms);assert(!host_pending);
    // A gesture immediately after the atomic close sees no connection and is
    // allowed to request offline-only cleanup. The callback must be outside every lock.
    advance_session(7);inject_after_unlock=true;disconnect(7);
    assert(!injected_online&&!inject_after_unlock);
    check(NET_BLE_UNPAIR_PREPARING,"prepare_host");
    tick_unpair(now_ms);host();host();assert(net_ble_host_take_unpair_success());
    reset_unpair_();
    // Generation zero is never issued even when the counter wraps.
    unpair_.status.generation=UINT32_MAX;assert(begin()==1);
    puts("PASS: unpair owner, actual GAP/Host/Access adapters: stale TX/drain, disconnect, wrapped deadlines, MTU, retry, clear and settle");
    return 0;
}
'''

functions = ["net_ble_unpair_phase", "net_ble_unpair_status", "reset_unpair_", "apply_unpair_work_", "report_unpair_",
             "close_session_", "run_unpair_clear_", "unpair_host_event", "net_ble_host_request_unpair", "net_ble_unpair_poll", "net_ble_unpair_notice_result",
             "host_tx_drained", "net_ble_host_take_unpair_success"]
arm = HOST.split("case BLE_GAP_EVENT_DISCONNECT:", 1)[1].split("case BLE_GAP_EVENT_REPEAT_PAIRING:", 1)[0]
cc = shutil.which("gcc") or shutil.which("clang")
if not cc:
    raise SystemExit("C11 host compiler required")
with tempfile.TemporaryDirectory(prefix="od2-unpair-") as tmp:
    d = Path(tmp)
    (d/"disconnect.inc").write_text("case BLE_GAP_EVENT_DISCONNECT:"+arm, encoding="utf-8")
    (d/"probe.c").write_text(PREAMBLE+"\n"+"\n".join(function(HOST, f) for f in functions)+"\n"+
                             function(PROTOCOL,"tick_unpair")+"\n"+TEST, encoding="utf-8")
    exe = d/"probe.exe"
    subprocess.run([cc, "-std=c11", "-Wall", "-Wextra", "-Werror", "-I", str(NETWORK), "-I", str(NETWORK/"include"),
                    "-I", str(ROOT/"components/common/contracts/include"), str(NETWORK/"net_ble_unpair.c"),
                    str(d/"probe.c"), "-o", str(exe)], check=True, timeout=45)
    subprocess.run([str(exe)], check=True, timeout=15)
