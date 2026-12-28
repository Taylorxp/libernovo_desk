"""Compile the production Direct dispatcher and RX ingress. The queue, clock and
callbacks below are instruments, not simulations of RF throughput or FreeRTOS latency.
"""
from pathlib import Path
from state_fixtures import read_fixture_source
import re
import shutil
import subprocess
import tempfile


def actual(source, function):
    pattern = r"^(?:static\s+)?(?:void|app_status_t)\s+" + function + r"\s*\([^;{}]*\)\s*\{.*?^}"
    found = re.search(pattern, source, re.M | re.S)
    if not found:
        raise RuntimeError(f"Cannot locate {function} in production source")
    return found.group()


PRE = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <stddef.h>
typedef int app_status_t, app_tx_result_t, net_ble_unpair_phase_t;
enum { APP_OK, APP_ERR_INVALID_ARG, APP_ERR_INVALID_STATE, APP_ERR_NO_MEM,
       NET_BLE_UNPAIR_IDLE, NET_BLE_UNPAIR_DRAINING, NET_BLE_UNPAIR_OTHER };
enum {pdPASS=1, BLE_FRAME_LIMIT=509};
typedef struct {uint32_t session; size_t length; uint8_t bytes[BLE_FRAME_LIMIT];} direct_frame_item_t;
static direct_frame_item_t task_frame_,submit_frame_,q[2]; /* deliberately small */
static unsigned count,phase_value,generation=7,lock,submit_active_,meta_lock_,phase_;
static uint32_t current,resource_logged_ms_;
static bool started_,rx_leased_,followup_state_,followup_full_,state_send_pending_;
static struct {bool armed;} restart_;
static unsigned checks,rx_reads,rx_events,ota_reads,notice_reads,state_reads,force_full,mtu,logs,step,post,unpair,restart;
static bool tx, create_rx_tx, create_ota_tx, create_notice_tx, create_state_tx, create_unpair_tx, close_on_entry;
static void *rx_queue_=q;
#define osal_critical_enter(p) do {assert((p)==&meta_lock_ && !lock);lock=1;if(close_on_entry){started_=false;close_on_entry=false;}}while(0)
#define osal_critical_exit(p) do {assert((p)==&meta_lock_ && lock);lock=0;}while(0)
static uint32_t net_ble_session_generation(void){assert(!lock);return generation;}
static net_ble_unpair_phase_t net_ble_unpair_phase(void *p){assert(!p && !lock);return (int)phase_value;}
static int osal_queue_send(void *target,const direct_frame_item_t *f,unsigned wait){
    assert(!lock && submit_active_==1 && target==q && !wait);
    if(count>=2)return 0; q[count++]=*f;return 1;
}
static int osal_queue_receive(void *target,direct_frame_item_t *f,unsigned wait){
    assert(!lock && target==q && !wait);++rx_reads;if(!count)return 0;*f=q[0];if(--count)q[0]=q[1];return 1;
}
static void tick_restart(uint32_t n){assert(n==current);++restart;}
static void net_ble_mtu_poll(uint32_t n){assert(n==current);++mtu;}
static void net_ble_log_host_resources(void){++logs;}
static bool ble_direct_tx_busy(void){++checks;return tx;}
static void tick_unpair(uint32_t n){assert(n==current);++unpair;tx|=create_unpair_tx;}
static void ble_direct_protocol_request_state(void){++force_full;state_send_pending_=true;}
static void poll_state(void){++state_reads;state_send_pending_=false;tx|=create_state_tx;}
static void poll_notice(void){++notice_reads;tx|=create_notice_tx;}
static void take_ota_reply(void){++ota_reads;tx|=create_ota_tx;}
static void process_frame(const direct_frame_item_t *f){assert(f->length>0);++rx_events;tx|=create_rx_tx;}
static app_tx_result_t ble_direct_tx_step(uint32_t n){assert(n==current);++step;return 19;}
static void finish_tx(app_tx_result_t r,uint32_t n){assert(r==19 && n==current);++post;}
static int64_t osal_now_us(void){return (int64_t)current*1000;}
static unsigned fast_kicks;
enum {APP_ACCESS_DIRECT};
static void app_access_work_kick(int id){assert(id==APP_ACCESS_DIRECT);++fast_kicks;}
'''
POST = r'''
static void run(void){++current;ble_direct_protocol_step(current);}
static void clear(void){
    rx_reads=rx_events=ota_reads=notice_reads=state_reads=force_full=mtu=logs=step=post=unpair=restart=checks=0;
    tx=create_rx_tx=create_ota_tx=create_notice_tx=create_state_tx=create_unpair_tx=false;
    restart_.armed=followup_state_=followup_full_=state_send_pending_=rx_leased_=false;phase_=0;
}
static void put(uint8_t b){assert(ble_direct_protocol_submit_frame(&b,1)==APP_OK);}
int main(void){
    const uint8_t b=1;phase_value=NET_BLE_UNPAIR_IDLE;
    run();assert(!restart && !step);assert(ble_direct_protocol_submit_frame(&b,1)!=APP_OK);
    started_=true;close_on_entry=true;assert(ble_direct_protocol_submit_frame(&b,1)==APP_ERR_INVALID_STATE && !submit_active_);
    started_=true;phase_value=NET_BLE_UNPAIR_OTHER;assert(ble_direct_protocol_submit_frame(&b,1)==APP_ERR_INVALID_STATE);
    phase_value=NET_BLE_UNPAIR_DRAINING;
    assert(ble_direct_protocol_submit_frame(NULL,1)!=APP_OK && ble_direct_protocol_submit_frame(&b,0)!=APP_OK);
    assert(ble_direct_protocol_submit_frame(&b,BLE_FRAME_LIMIT+1)!=APP_OK);
    put(3);generation=8;put(4);assert(ble_direct_protocol_submit_frame(&b,1)==APP_ERR_NO_MEM);
    assert(!submit_active_ && count==2 && q[0].bytes[0]==3 && q[0].session==7 && q[1].session==8);
    phase_value=NET_BLE_UNPAIR_IDLE;
    /* Continuous work in all three lanes: RR after each accepted transmission. */
    clear();create_rx_tx=create_notice_tx=create_state_tx=true;run();
    assert(rx_reads==1 && rx_events==1 && !notice_reads && !state_reads && step==post && step==1);
    run();assert(rx_reads==1 && !notice_reads && !state_reads && step==2); /* one bounded TX pump, no dequeue */
    tx=false;run();assert(notice_reads==1 && !state_reads && rx_reads==1);
    tx=false;run();assert(state_reads==1 && notice_reads==1 && rx_reads==1);
    tx=false;run();assert(rx_events==2 && !count && step==5);
    clear();rx_leased_=true;put(9);run();assert(ota_reads==1 && !rx_reads && count==1 && !unpair);
    assert(notice_reads==1 && state_reads==1 && step==1);
    clear();create_unpair_tx=true;run();assert(unpair==1 && !rx_reads && !notice_reads && !state_reads && step==1);
    clear();followup_state_=followup_full_=true;create_state_tx=true;run();
    assert(force_full==1 && state_reads==1 && !followup_state_ && !followup_full_ && !rx_reads && !notice_reads);
    clear();restart_.armed=true;run();assert(restart==1 && !mtu && !unpair && !rx_reads && !step);
    clear();started_=false;run();assert(!mtu && !restart && !step);return 0;
}
'''
root = Path(__file__).resolve().parents[2]
(source_path,) = (root / "components").rglob("ble_direct_protocol.c")
source = read_fixture_source(source_path)
code = PRE + actual(source, "ble_direct_protocol_step") + "\n" + actual(source, "ble_direct_protocol_submit_frame") + POST
cc = shutil.which("gcc") or shutil.which("clang")
if not cc:
    raise SystemExit("Install a C11 host compiler")
with tempfile.TemporaryDirectory(prefix="od2-protocol-step-") as temp:
    d = Path(temp)
    (d/"check.c").write_text(code, encoding="utf-8")
    exe = d/"protocol.exe"
    subprocess.run([cc,"-std=c11","-Wall","-Werror","-Wno-misleading-indentation","-Wno-unused-function",
                    str(d/"check.c"),"-o",str(exe)], check=True, timeout=30)
    subprocess.run([str(exe)], check=True, timeout=15)
print("PASS: production Direct admission + scheduling, zero-wait queue-full/close, RX/notice/state fair turns, "
      "held OTA RX lease, one TX pump, deferred full state, restart gate and stop.")
