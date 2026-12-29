"""Production asynchronous TX, DeskMessage/frame codec, and exact NimBLE submission fence.

A deterministic millisecond clock and fake mbuf/SDK consume accepted fragments; this is
a contract/lifetime check, not radio timing, hardware delivery or a NimBLE integration test.
"""
from pathlib import Path
from state_fixtures import read_fixture_source
import re
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
COMP = ROOT / "components"


def locate(name):
    paths = list(COMP.rglob(name))
    if len(paths) != 1:
        raise RuntimeError(f"Expected a single {name}: {paths}")
    return paths[0]


def function(text, name):
    match = re.search(r"^(?:static\s+)?(?:void|int|uint16_t|esp_err_t|bool)\s+" + name
                      + r"\s*\([^;{}]*\)\s*\{.*?^}", text, re.M | re.S)
    if not match:
        raise RuntimeError(f"Missing production function: {name}")
    return match.group()


HOST = r'''
#include <assert.h>
#include <stdatomic.h>
#include <stdint.h>
#include <string.h>
#include "net_ble_host.h"
#include "net_ble_unpair.h"
#include "ble_direct_tx.h"
#include "desk_ble_frame.h"
#include "desk_ble_message.h"
#include "esp_log.h"
#include "esp_err.h"
#include "app_log.h"
enum { BLE_HS_ENOMEM=111, BLE_HS_CONN_HANDLE_NONE=65535 };
#define portENTER_CRITICAL(p) do {assert(!*(p)); *(p)=1;} while(0)
#define portEXIT_CRITICAL(p) do {assert(*(p)); *(p)=0;} while(0)

enum mode {NORMAL, MTU_CHANGE, ALLOC_CHANGE, AFTER_ONE, EXHAUST, SDK_ERROR};
struct os_mbuf { unsigned char bytes[509]; uint16_t size; };
static enum mode mode;
static uint32_t clock_ms, sdk_duration;
int64_t esp_timer_get_time(void){return (int64_t)clock_ms*1000;}
static int session_lock_;
static bool host_turn;
static unsigned allocs,frees,sdk_calls,attempts,success,generation;
static uint16_t connection_,mtu;
static uint16_t net_ble_gatt_response_handle(void){return 3;}
static bool response_subscribed_,notify_exhaustion_logged_;
static struct os_mbuf pkt;
static uint8_t expected[8192], body_bytes[500];
static size_t expected_size, delivered;
static uint64_t message_id;
static bool reconnected;
static void change(void){++generation;connection_=8;reconnected=true;}
uint32_t net_ble_session_generation(void){return generation;}
static uint16_t net_ble_session_connection(void){return connection_;}
static bool net_ble_session_subscribed(void){return response_subscribed_;}
static uint16_t net_ble_session_claim_connection(uint32_t g){assert(!session_lock_);return g==generation?connection_:BLE_HS_CONN_HANDLE_NONE;}
static bool net_ble_session_set_subscription(uint16_t h,bool v){assert(h==connection_);response_subscribed_=v;return true;}
uint16_t net_ble_negotiated_mtu(void){return mtu;}
static uint16_t prv_sync_negotiated_mtu(uint16_t h){
    assert(!session_lock_ && h==7);
    assert(host_turn);
    if(mode==MTU_CHANGE)change();
    return mtu;
}
static struct os_mbuf* ble_hs_mbuf_from_flat(const void*p,uint16_t sz){
    assert(!session_lock_ && p && sz && sz<=sizeof(pkt.bytes)); ++attempts;
    if(mode==EXHAUST)return NULL;
    ++allocs; if(mode==ALLOC_CHANGE)change();
    memcpy(pkt.bytes,p,sz);pkt.size=sz;return &pkt;
}
static void os_mbuf_free_chain(struct os_mbuf*p){assert(p==&pkt);++frees;}
static int ble_gatts_notify_custom(uint16_t handle,uint16_t attribute,struct os_mbuf*p){
    assert(!session_lock_ && attribute==3 && p==&pkt && handle==7 && !reconnected);
    ++sdk_calls;clock_ms+=sdk_duration;
    if(mode==SDK_ERROR)return -99;
    desk_ble_frame_t f={0};
    assert(desk_ble_frame_decode(p->bytes,p->size,&f));
    assert(f.fragment_index==success && f.transfer_id==message_id && f.message_size==expected_size);
    assert(f.message_crc32c==desk_ble_crc32c(expected,expected_size));
    assert(delivered+f.fragment_size<=expected_size && !memcmp(expected+delivered,f.fragment,f.fragment_size));
    delivered+=f.fragment_size; ++success;
    if(mode==AFTER_ONE && success==1)change();
    return 0;
}

enum {pdPASS=1,pdTRUE=1,BLE_FRAME_LIMIT=509};
struct ble_npl_event_freertos {bool queued;};
struct ble_npl_event {void *event;};
struct ble_npl_eventq_freertos {void *q;};
struct ble_npl_eventq {void *eventq;};
static struct ble_npl_event_freertos se;
static struct ble_npl_event unpair_event_={&se};
static int queue_storage,sync_storage;
static void *npl_eventq_sync=&sync_storage;
static struct ble_npl_eventq_freertos sq={&queue_storage};
static struct ble_npl_eventq eq={&sq};
static struct ble_npl_eventq *nimble_port_get_dflt_eventq(void){return &eq;}
static bool full,lock_busy,locked,draining,wire_idle,interleave;
static unsigned posts,maintenances,drains,unlocks;
static void io_host_event(struct ble_npl_event *ev);
static bool in_isr(void){return false;}
static int xSemaphoreTakeRecursive(void *m,unsigned wait){assert(m==npl_eventq_sync && !wait && !locked);locked=!lock_busy;return locked;}
static bool npl_eventq_queued_claim(struct ble_npl_event_freertos *ev){assert(locked);bool prev=ev->queued;ev->queued=true;return prev;}
static void npl_eventq_queued_set_task(struct ble_npl_event_freertos *ev,bool value){assert(locked && !value);ev->queued=value;}
static int xQueueSendToBack(void *q,struct ble_npl_event **e,unsigned wait){
    assert(locked && !wait && q==&queue_storage && e && *e==&unpair_event_); ++posts;return !full;
}
static void npl_eventq_unlock(bool yes){assert(locked && yes);locked=false;++unlocks;
    /* Instrument the real normal-race recovery when a different event wins the claim on another core. */
    if(interleave){interleave=false;host_turn=true;io_host_event(&unpair_event_);host_turn=false;}
}
#include "try_put.inc"
static void unpair_host_event(struct ble_npl_event *ev){assert(host_turn && ev==&unpair_event_);++maintenances;}
static bool host_tx_idle(void){assert(host_turn);return wire_idle;}
static void host_tx_drained(uint32_t g){assert(host_turn && g==generation);++drains;}
net_ble_unpair_phase_t net_ble_unpair_phase(uint32_t *g){
    assert(g);*g=generation;return draining?NET_BLE_UNPAIR_DRAINING:NET_BLE_UNPAIR_IDLE;
}
enum {NET_BLE_UNPAIR_WAKE_HOST=1,NET_BLE_UNPAIR_PROBE_DRAIN=2};
#include "notify.inc"
#include <stdio.h>
static const net_ble_host_hooks_t *hooks_;
static unsigned host_inits,port_stops,event_creates,event_frees,port_frees,direct_creates,direct_frees;
static bool fail_stop,sync_fails,advertise_fails,started_,stop_pending_,online,live_event;
static bool mtu_exchange_requested_,mtu_retry_pending_;
static void net_ble_adv_reset(void){}
static int unpair_lock_,sync_storage_,*sync_signal_,gatt_port_;
static uint16_t mtu_;
static char device_name_[32];
#define BLE_ATT_MTU_DFLT 23
#define ESP_MAC_BT 7
#define BLE_SM_PAIR_KEY_DIST_ENC 1
#define BLE_SM_PAIR_KEY_DIST_ID 2
#define BLE_HOST_SYNC_TIMEOUT_MS 2000
#define pdMS_TO_TICKS(t) (t)
static struct {void (*sync_cb)(void),(*reset_cb)(void),(*store_status_cb)(void);
    int sm_bonding,sm_sc,sm_our_key_dist,sm_their_key_dist;} ble_hs_cfg;
static void host_sync(void){}
static void host_reset(void){}
static void ble_store_util_status_rr(void){}
static bool platform_bt_address(uint8_t *b){memset(b,7,6);return true;}
static void reset_unpair_(void){}
static void advance_session(uint16_t h){assert(!online && h==BLE_HS_CONN_HANDLE_NONE);connection_=h;++generation;}
static int *xSemaphoreCreateBinaryStatic(int *s){return s;}
static int nimble_port_init(void){assert(!online && !live_event);++host_inits;return ESP_OK;}
static void ble_svc_gap_init(void){}
static void ble_svc_gatt_init(void){}
static int ble_svc_gap_device_name_set(const char *s){return !*s;}
static int ble_att_set_preferred_mtu(unsigned n){assert(n==512);return 0;}
static bool net_ble_gatt_register(const int *port){assert(port==&gatt_port_);return true;}
static void ble_store_config_init(void){}
static void host_task(void *p){(void)p;}
static void ble_npl_event_init(struct ble_npl_event *e,void (*cb)(struct ble_npl_event *),void *arg){
    assert(!live_event && e==&unpair_event_ && cb==io_host_event && arg==NULL);se.queued=false;live_event=true;++event_creates;
}
static void nimble_port_freertos_init(void (*cb)(void*)){assert(cb==host_task && live_event);online=true;}
static int xSemaphoreTake(int *s,unsigned t){assert(s==sync_signal_ && t==BLE_HOST_SYNC_TIMEOUT_MS);return !sync_fails;}
static int start_advertising(void){return advertise_fails;}
static int nimble_port_stop(void){++port_stops;assert(!io_.open && live_event && online);if(fail_stop)return 17;
    /* stop succeeds only once the target Host queue is no longer running. */
    if(se.queued){se.queued=false;host_turn=true;io_host_event(&unpair_event_);host_turn=false;}
    online=false;return 0;
}
static void ble_npl_event_deinit(struct ble_npl_event *e){assert(e==&unpair_event_ && !online && live_event);++event_frees;live_event=false;}
static void nimble_port_deinit(void){assert(!online && !live_event);++port_frees;}
static void session_hook(uint32_t s){(void)s;}
static esp_err_t identity_hook(uint8_t *a,size_t b,size_t *c){(void)a;(void)b;(void)c;return ESP_OK;}
static esp_err_t receive_hook(const uint8_t *p,size_t n){(void)p;(void)n;return ESP_OK;}
static void nop_hook(void){}
static void link_hook(bool b){(void)b;}
static void status_hook(esp_err_t e){(void)e;}
static esp_err_t direct_start_hook(void){assert(io_.open);++direct_creates;return ESP_OK;}
static void direct_stop_hook(void){assert(!io_.open);++direct_frees;ble_direct_tx_reset();}
static net_ble_host_hooks_t hooks={.session_changed=session_hook,.identity=identity_hook,.receive=receive_hook,
    .request_state=nop_hook,.direct_start=direct_start_hook,.direct_stop=direct_stop_hook,.mesh_start=direct_start_hook,
    .mesh_stop=nop_hook,.mesh_link=link_hook,.mesh_status=status_hook};
#include "lifecycle.inc"
static void dispatch(void){
    assert(se.queued && !locked);se.queued=false;host_turn=true;io_host_event(&unpair_event_);host_turn=false;
}


static desk_ble_message_t make_msg(bool full){
    memset(body_bytes,42,sizeof(body_bytes)); ++message_id;
    desk_ble_bytes_t name={(const uint8_t *)"x",1};
    desk_ble_message_t m={.message_id=message_id,.sent_at_ms=900};
    if(full){
        m.kind=DESK_BLE_MESSAGE_STATE;m.device_id=m.boot_id=name;
        m.state_seq=1;m.legacy_object=(desk_ble_bytes_t){body_bytes,sizeof(body_bytes)};
    }else{
        m.kind=DESK_BLE_MESSAGE_RESPONSE;m.request_id=name;m.result=3;
        m.error_message=(desk_ble_bytes_t){body_bytes,235};
    }
    return m;
}
static void clean(void){
    ble_direct_tx_reset();assert(!ble_direct_tx_busy());
    allocs=frees=attempts=success=sdk_calls=0;delivered=0;sdk_duration=clock_ms=0;generation=42;connection_=7;
    response_subscribed_=true;reconnected=false;mtu=160;mode=NORMAL;
    atomic_store(&io_.state,IO_IDLE);atomic_store(&io_.open,true);atomic_store(&io_.maintenance,false);
    atomic_store(&io_.drain,false);full=lock_busy=locked=draining=wire_idle=host_turn=interleave=se.queued=false;
    posts=maintenances=drains=unlocks=0;
}
static void begin(bool full,uint32_t now){
    desk_ble_message_t m=make_msg(full);
    desk_ble_message_output_t o={.data=expected,.capacity=sizeof(expected)};
    assert(desk_ble_message_encode(&m,&o));expected_size=o.size;
    assert(ble_direct_tx_begin(&m,generation,now)==ESP_OK && ble_direct_tx_busy());
    /* The cursor must own encoded bytes, not the temporary DeskMessage source. */
    memset(body_bytes,0xe3,sizeof(body_bytes));
    assert(!success && !attempts);
    m.message_id++;
    assert(ble_direct_tx_begin(&m,generation,now)!=ESP_OK && ble_direct_tx_busy());
}
static int fast(uint32_t ms){
    unsigned prior=sdk_calls;bool injected=interleave;clock_ms=ms;int r=ble_direct_tx_step(ms);assert(!host_turn && (injected || prior==sdk_calls));return r;
}
static int step(uint32_t ms){
    unsigned before=attempts, prev_sdk=sdk_calls;
    int r=fast(ms);if(se.queued){assert(r==APP_TX_WAIT);dispatch();r=fast(clock_ms);}
    assert(attempts-before<=1 && sdk_calls-prev_sdk<=1);
    assert(allocs==frees+sdk_calls);  /* NimBLE owns even an SDK-rejected mbuf. */
    return r;
}
int main(void){
    /* A normal response uses one submission per call, even if all fragments are due. */
    clean(); begin(false,20);
    for(unsigned i=0;i<64 && ble_direct_tx_busy();i++)(void)step(20+i);
    assert(delivered==expected_size && success>=2 && !ble_direct_tx_busy());

    /* Full-state inter-fragment pacing: no busy-wait, including tick wrap to zero. */
    clean(); uint32_t start=UINT32_MAX-49; begin(true,start);
    unsigned pieces=(unsigned)((expected_size+127)/128);
    for(unsigned i=0;i<pieces;i++){
        if(i) {unsigned prev=attempts;assert(step(start+100*i-1)==APP_TX_WAIT && attempts==prev);}
        int r=step(start+100*i);
        assert(r==(i+1==pieces?APP_TX_DONE:APP_TX_WAIT));
    }
    assert(success==pieces && delivered==expected_size && !ble_direct_tx_busy());

    clean();begin(true,20);sdk_duration=7;assert(step(20)==APP_TX_WAIT && success==1);
    assert(step(126)==APP_TX_WAIT && success==1);step(127);assert(success==2);
    clean();begin(false,10);mode=EXHAUST;
    assert(step(10)==APP_TX_WAIT && attempts==1);assert(step(14)==APP_TX_WAIT && attempts==1);
    assert(step(15)==APP_TX_WAIT && attempts==2);mode=NORMAL;
    assert(step(19)==APP_TX_WAIT && attempts==2);assert(step(20)==APP_TX_WAIT && success==1);
    while(ble_direct_tx_busy()) step(25);assert(delivered==expected_size);

    clean();begin(false,start);mode=EXHAUST;
    for(unsigned t=0;t<100;t+=5)assert(step(start+t)==APP_TX_WAIT);
    assert(step(start+100)==APP_TX_FAILED && !ble_direct_tx_busy() && !success);
    /* The retry window is for the message, not renewed after earlier full-state fragments. */
    clean();begin(true,1);assert(step(1)==APP_TX_WAIT && success==1);
    mode=EXHAUST;assert(step(101)==APP_TX_FAILED && success==1 && !ble_direct_tx_busy());

    for(unsigned i=0;i<3;i++){
        clean();begin(false,0);mode=(enum mode)(MTU_CHANGE+i);
        int r=step(0);if(i==2 && r==APP_TX_WAIT)r=step(1);
        assert(r==APP_TX_FAILED && !ble_direct_tx_busy() && success==(i==2?1U:0U));
        assert(reconnected && allocs==frees+sdk_calls);
    }
    clean();begin(false,0);mode=EXHAUST;assert(step(0)==APP_TX_WAIT);
    change();mode=NORMAL;assert(step(5)==APP_TX_FAILED && !success && !ble_direct_tx_busy());
    clean();begin(false,0);mode=SDK_ERROR;assert(step(0)==APP_TX_FAILED && !success && sdk_calls==1);

    clean();begin(true,0);assert(step(0)==APP_TX_WAIT && success==1);ble_direct_tx_reset();
    (void)step(500);assert(!ble_direct_tx_busy() && success==1);

    /* A claimed Host frame cannot be replaced, resumed or grown by later P5 turns. */
    clean();begin(false,0);assert(fast(0)==APP_TX_WAIT && !attempts && se.queued && io_.state==IO_QUEUED);
    for(unsigned n=1;n<75;n++)assert(fast(n)==APP_TX_WAIT && !sdk_calls);
    const uint8_t replacement[1]={0xff};
    assert(net_ble_host_submit_notify(replacement,1,generation)==ESP_ERR_NO_MEM);
    change();assert(fast(80)==APP_TX_WAIT && ble_direct_tx_busy());dispatch();
    assert(!sdk_calls && fast(81)==APP_TX_FAILED && !ble_direct_tx_busy() && io_.state==IO_IDLE);
    /* Pending cursor only reaches DONE after consuming a real Host result, not just enqueue. */
    clean();begin(false,0);assert(fast(0)==APP_TX_WAIT);dispatch();
    assert(fast(1)==APP_TX_WAIT && success==1 && ble_direct_tx_busy());
    assert(fast(1)==APP_TX_WAIT && se.queued);dispatch();
    while(delivered<expected_size){assert(ble_direct_tx_busy() && fast(1)==APP_TX_WAIT && !se.queued);
        assert(fast(1)==APP_TX_WAIT && se.queued);dispatch();}
    assert(ble_direct_tx_busy() && fast(1)==APP_TX_DONE && delivered==expected_size);
    clean();begin(false,0);full=true;assert(fast(0)==APP_TX_WAIT && !se.queued && io_.state==IO_IDLE && !sdk_calls);
    full=false;lock_busy=true;assert(fast(5)==APP_TX_WAIT && !se.queued && io_.state==IO_IDLE);
    lock_busy=false;assert(fast(10)==APP_TX_WAIT && se.queued);dispatch();assert(fast(12)==APP_TX_WAIT && success==1);
    /* Fake a competing maintenance event that claims the slot during a rejected post; no duplicate fragment. */
    clean();begin(false,0);full=true;interleave=true;assert(fast(0)==APP_TX_WAIT && !se.queued && success==1 && io_.state==IO_DONE);
    full=false;assert(fast(1)==APP_TX_WAIT && success==1 && io_.state==IO_IDLE);
    /* TX, unpair drain and maintenance can share an event but not payloads. */
    clean();begin(false,0);assert(fast(0)==APP_TX_WAIT && se.queued);
    schedule_maintenance();apply_unpair_work_(NET_BLE_UNPAIR_PROBE_DRAIN);draining=true;wire_idle=false;
    assert(posts==1 && !maintenances && !drains);dispatch();assert(maintenances==1 && success==1 && drains==0);
    apply_unpair_work_(NET_BLE_UNPAIR_PROBE_DRAIN);wire_idle=true;dispatch();assert(drains==1 && maintenances==1);
    clean();begin(false,0);assert(fast(0)==APP_TX_WAIT);atomic_store(&io_.open,false);
    dispatch();assert(!success && !attempts && net_ble_host_submit_notify(replacement,1,generation)==ESP_ERR_INVALID_STATE);
    /* Stop drains the owner outside P5 and resets the cursor; closed queued callback never notifies. */
    ble_direct_tx_reset();assert(!ble_direct_tx_busy());assert(fast(100)==APP_TX_WAIT);

    /* Public lifecycle: a failing SDK stop cannot recycle the event, even on startup rollback. */
    for(unsigned test=0;test<3;test++){
        clean();atomic_store(&io_.open,false);
        unsigned frees0=event_frees,creates0=event_creates,h=host_inits,c=direct_creates,d=direct_frees,ps=port_stops;
        fail_stop=true;sync_fails=test==1;advertise_fails=test==2;
        esp_err_t initial=net_ble_host_start(&hooks);
        if(!test){assert(initial==ESP_OK);begin(false,1);assert(fast(1)==APP_TX_WAIT && se.queued);
            net_ble_host_stop();
        } else assert(initial==(test==1?ESP_ERR_TIMEOUT:ESP_FAIL));
        assert(stop_pending_ && !started_ && !io_.open && live_event && online && event_frees==frees0);
        assert(net_ble_host_start(&hooks)==ESP_ERR_INVALID_STATE && host_inits==h+1 && event_creates==creates0+1);
        assert(direct_frees==d+1 && direct_creates==c+1);net_ble_host_stop();
        assert(stop_pending_ && port_stops==ps+2 && event_frees==frees0 && !success);
        fail_stop=false;net_ble_host_stop();assert(!live_event && !online && !stop_pending_ && event_frees==frees0+1);
        assert(port_stops==ps+3 && direct_frees==d+1 && !success);
        sync_fails=advertise_fails=false;assert(net_ble_host_start(&hooks)==ESP_OK && io_.state==IO_IDLE && io_.open);
        esp_err_t old;uint32_t old_ms;assert(!net_ble_host_take_notify(&old,&old_ms));
        connection_=7;response_subscribed_=true;mtu=160;
        begin(false,100);for(unsigned i=0;i<20 && ble_direct_tx_busy();i++)step(100+i);
        assert(success>=2 && delivered==expected_size);net_ble_host_stop();
        assert(!online && !live_event && !stop_pending_ && event_frees==frees0+2 && port_frees==event_frees);
    }
    clean();desk_ble_message_t m=make_msg(true);mtu=23;
    assert(ble_direct_tx_begin(&m,generation,0)!=ESP_OK && !ble_direct_tx_busy());
    return 0;
}
'''

with tempfile.TemporaryDirectory(prefix="od2-async-tx-") as tmp:
    d = Path(tmp)
    (d/"esp_err.h").write_text("#pragma once\n#include \"app_status.h\"\ntypedef app_status_t esp_err_t;\n" +
                                "".join(f"#define ESP_{k} APP_{k}\n" for k in
                                        ("OK","FAIL","ERR_INVALID_STATE","ERR_INVALID_ARG","ERR_INVALID_SIZE","ERR_NO_MEM","ERR_TIMEOUT")),encoding="utf-8")
    (d/"app_log.h").write_text("#pragma once\n#define APP_LOGI(...) ((void)0)\n#define APP_LOGD(...) ((void)0)\n#define APP_LOGE(...) ((void)0)\n#define APP_LOGW(...) ((void)0)\n",encoding="utf-8")
    (d/"esp_timer.h").write_text("#pragma once\n#include <stdint.h>\nint64_t esp_timer_get_time(void);\n", encoding="utf-8")
    (d/"esp_log.h").write_text(
        "#pragma once\n#define ESP_LOGI(...) ((void)0)\n#define ESP_LOGD(...) ((void)0)\n#define ESP_LOGE(...) ((void)0)\n#define ESP_LOGW(...) ((void)0)\n", encoding="utf-8")
    host=read_fixture_source(locate("net_ble_host.c"))
    box=re.search(r"^enum\s*\{\s*IO_IDLE.*?^\}\s*io_;",host,re.M|re.S)
    if not box: raise RuntimeError("Missing production Host IO mailbox")
    (d/"try_put.inc").write_text((ROOT/"cmake"/"net_npl_try_post.inc").read_text(encoding="utf-8"),encoding="utf-8")
    funcs=("wake_host","schedule_maintenance","net_ble_notify","net_ble_host_submit_notify","io_host_event",
           "net_ble_host_take_notify","apply_unpair_work_")
    (d/"notify.inc").write_text(box.group()+"\n"+"\n".join(function(host,f) for f in funcs),encoding="utf-8")
    (d/"lifecycle.inc").write_text("\n".join(function(host,f) for f in ("stop_host_port","net_ble_host_start","net_ble_host_stop")),encoding="utf-8")
    (d/"probe.c").write_text(HOST,encoding="utf-8")
    tx=locate("ble_direct_tx.c"); frame=locate("desk_ble_frame.c"); msg=locate("desk_ble_message.c")
    cc=shutil.which("gcc") or shutil.which("clang")
    if not cc: raise SystemExit("Install a C11 host compiler")
    exe=d/"test.exe"
    subprocess.run([cc,"-std=c11","-Wall","-Wextra","-Werror","-Wno-unused-const-variable",
                    "-Wno-misleading-indentation","-Wno-unused-variable","-I",str(d),"-I",str(locate("app_status.h").parent),"-I",str(tx.parent),"-I",str(locate("desk_ble_frame.h").parent),
                    "-I",str(locate("net_ble_host.h").parent),str(tx),str(frame),str(msg),str(msg.parent/'desk_ble_wire.c'),str(d/"probe.c"),
                    "-o",str(exe)],check=True,timeout=45)
    subprocess.run([str(exe)],check=True,timeout=15)
print("PASS: real async TX + frame/envelope codec + Host: immutable payload, one submission/step, "
      "100ms pacing, bounded ENOMEM, close/reconnect, coalesced Host work and nonblocking NPL post.")

# Actual production MTU request path: logging must not control cache synchronization.
# Test the real APP_LOG_NONE and ESP_IDF forwarding macro (RF/Host lock timing are still simulated).
MTU = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "app_log.h"
#define BLE_ATT_MTU_DFLT 23U
#define DESK_BLE_ATT_MTU_MIN_BYTES 160U
#define BLE_HS_CONN_HANDLE_NONE 65535U
#define BLE_HS_EALREADY 111
#define BLE_MTU_RETRY_MS 500U
static const char *TAG="mtu";
static int unpair_lock_;
static uint16_t connection_=7,mtu_=23,host_mtu=23;
static uint16_t net_ble_session_connection(void){return connection_;}
static bool mtu_retry_pending_,mtu_exchange_requested_,encrypt=true,log_enabled=true;
static uint32_t mtu_retry_due_ms_;
static unsigned reads,requests;
static int request_result;
#define portENTER_CRITICAL(p) do {assert(!*(p));*(p)=1;}while(0)
#define portEXIT_CRITICAL(p) do {assert(*(p));*(p)=0;}while(0)
static int64_t esp_timer_get_time(void){return 10000;}
static uint16_t ble_att_mtu(uint16_t connection){assert(connection==7 && !unpair_lock_);++reads;return host_mtu;}
struct ble_gap_conn_desc {struct {bool encrypted;}sec_state;};
static int ble_gap_conn_find(uint16_t conn,struct ble_gap_conn_desc *d){assert(conn==7);d->sec_state.encrypted=encrypt;return 0;}
struct ble_gatt_error {int status;};
static int prv_on_mtu_exchange(uint16_t conn,const struct ble_gatt_error *e,uint16_t mtu,void *arg){
    (void)conn;(void)e;(void)mtu;(void)arg;return 0;
}
static int ble_gattc_exchange_mtu(uint16_t conn,int (*cb)(uint16_t,const struct ble_gatt_error *,uint16_t,void *),void *arg){
    assert(conn==7 && cb==prv_on_mtu_exchange && !arg && !unpair_lock_);++requests;
    if(!request_result)host_mtu=160;return request_result;
}
static void log_sink(const char *tag,const char *format,...){(void)tag;(void)format;}
#include "mtu.inc"
static void clean(void){
    mtu_=host_mtu=23;reads=requests=0;mtu_exchange_requested_=mtu_retry_pending_=false;
    mtu_retry_due_ms_=0;encrypt=true;request_result=0;
}
int main(void){
    for(int use_logs=0;use_logs<=1;use_logs++){
        log_enabled=(bool)use_logs;
        clean();prv_request_mtu_exchange(8);assert(!reads && !requests);
        prv_request_mtu_exchange(7);
        assert(reads==2 && requests==1 && mtu_==160 && mtu_exchange_requested_ && !mtu_retry_pending_);
        prv_request_mtu_exchange(7);assert(reads==3 && requests==1);
        clean();request_result=-1;prv_request_mtu_exchange(7);
        assert(reads==2 && requests==1 && mtu_==23 && !mtu_exchange_requested_ && mtu_retry_pending_);
        assert(mtu_retry_due_ms_==510 && !unpair_lock_);
        clean();encrypt=false;prv_request_mtu_exchange(7);
        assert(reads==1 && !requests && !mtu_exchange_requested_);
    }
    return 0;
}
"""
with tempfile.TemporaryDirectory(prefix="od2-log-mtu-") as tmp:
    d=Path(tmp)
    host=read_fixture_source(locate("net_ble_host.c"))
    (d/"mtu.inc").write_text("\n".join(function(host,f) for f in ("prv_sync_negotiated_mtu","prv_request_mtu_exchange")),encoding="utf-8")
    (d/"probe.c").write_text(MTU,encoding="utf-8")
    (d/"esp_log.h").write_text("#pragma once\n#define ESP_LOGI(...) do {if(log_enabled)log_sink(__VA_ARGS__);}while(0)\n",encoding="utf-8")
    cc=shutil.which("gcc") or shutil.which("clang")
    logging=locate("app_log.h").parent
    for backend in ("NONE","ESP_IDF"):
        exe=d/(backend+".exe")
        subprocess.run([cc,"-std=c11","-Wall","-Wextra","-Werror","-Wno-unused-function",
                        "-Wno-misleading-indentation","-DCONFIG_APP_LOG_BACKEND_"+backend+"=1",
                        "-I",str(d),"-I",str(logging),str(d/"probe.c"),"-o",str(exe)],check=True,timeout=30)
        subprocess.run([str(exe)],check=True,timeout=10)
print("PASS: production MTU request synchronizes cache under NONE and ESP_IDF with runtime filtering.")
