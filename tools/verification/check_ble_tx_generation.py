"""Production asynchronous TX, DeskMessage/frame codec, and exact NimBLE submission fence.

A deterministic millisecond clock and fake mbuf/SDK consume accepted fragments; this is
a contract/lifetime check, not radio timing, hardware delivery or a NimBLE integration test.
"""
from pathlib import Path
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
    match = re.search(r"^(?:static\s+)?(?:void|esp_err_t)\s+" + name
                      + r"\s*\([^;{}]*\)\s*\{.*?^}", text, re.M | re.S)
    if not match:
        raise RuntimeError(f"Missing production function: {name}")
    return match.group()


HOST = r'''
#include <assert.h>
#include <stdint.h>
#include <string.h>
#include "od2_ble_host.h"
#include "od2_ble_tx.h"
#include "desk_ble_frame.h"
#include "desk_ble_message.h"
#include "esp_log.h"
enum { BLE_HS_ENOMEM=111, BLE_HS_CONN_HANDLE_NONE=65535 };
#define portENTER_CRITICAL(p) do {assert(!*(p)); *(p)=1;} while(0)
#define portEXIT_CRITICAL(p) do {assert(*(p)); *(p)=0;} while(0)

enum mode {NORMAL, MTU_CHANGE, ALLOC_CHANGE, AFTER_ONE, EXHAUST, SDK_ERROR};
struct os_mbuf { unsigned char bytes[509]; uint16_t size; };
static enum mode mode;
static uint32_t clock_ms, sdk_duration;
int64_t esp_timer_get_time(void){return (int64_t)clock_ms*1000;}
static int session_lock_;
static unsigned allocs,frees,sdk_calls,attempts,success,generation;
static uint16_t s_connection,s_response_handle=3,mtu;
static bool s_response_subscribed,s_notify_exhaustion_logged;
static struct os_mbuf pkt;
static uint8_t expected[8192], body_bytes[500];
static size_t expected_size, delivered;
static uint64_t message_id;
static bool reconnected;
static void change(void){++generation;s_connection=8;reconnected=true;}
uint32_t od2_ble_session_generation(void){return generation;}
uint16_t od2_ble_negotiated_mtu(void){return mtu;}
static uint16_t prv_sync_negotiated_mtu(uint16_t h){
    assert(!session_lock_ && h==7);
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
#include "notify.inc"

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
    od2_ble_tx_reset();assert(!od2_ble_tx_busy());
    allocs=frees=attempts=success=sdk_calls=0;delivered=0;sdk_duration=clock_ms=0;generation=42;s_connection=7;
    s_response_subscribed=true;reconnected=false;mtu=160;mode=NORMAL;
}
static void begin(bool full,uint32_t now){
    desk_ble_message_t m=make_msg(full);
    desk_ble_message_output_t o={.data=expected,.capacity=sizeof(expected)};
    assert(desk_ble_message_encode(&m,&o));expected_size=o.size;
    assert(od2_ble_tx_begin(&m,generation,now)==ESP_OK && od2_ble_tx_busy());
    /* The cursor must own encoded bytes, not the temporary DeskMessage source. */
    memset(body_bytes,0xe3,sizeof(body_bytes));
    assert(!success && !attempts);
    m.message_id++;
    assert(od2_ble_tx_begin(&m,generation,now)!=ESP_OK && od2_ble_tx_busy());
}
static int step(uint32_t ms){
    unsigned before=attempts, prev_sdk=sdk_calls;
    clock_ms=ms;int r=od2_ble_tx_step(ms);
    assert(attempts-before<=1 && sdk_calls-prev_sdk<=1);
    assert(allocs==frees+sdk_calls);  /* NimBLE owns even an SDK-rejected mbuf. */
    return r;
}
int main(void){
    /* A normal response uses one submission per call, even if all fragments are due. */
    clean(); begin(false,20);
    for(unsigned i=0;i<64 && od2_ble_tx_busy();i++)(void)step(20+i);
    assert(delivered==expected_size && success>=2 && !od2_ble_tx_busy());

    /* Full-state inter-fragment pacing: no busy-wait, including tick wrap to zero. */
    clean(); uint32_t start=UINT32_MAX-49; begin(true,start);
    unsigned pieces=(unsigned)((expected_size+127)/128);
    for(unsigned i=0;i<pieces;i++){
        if(i) {unsigned prev=attempts;assert(step(start+100*i-1)==OD2_TX_WAIT && attempts==prev);}
        int r=step(start+100*i);
        assert(r==(i+1==pieces?OD2_TX_DONE:OD2_TX_WAIT));
    }
    assert(success==pieces && delivered==expected_size && !od2_ble_tx_busy());

    clean();begin(true,20);sdk_duration=7;assert(step(20)==OD2_TX_WAIT && success==1);
    assert(step(126)==OD2_TX_WAIT && success==1);step(127);assert(success==2);
    clean();begin(false,10);mode=EXHAUST;
    assert(step(10)==OD2_TX_WAIT && attempts==1);assert(step(14)==OD2_TX_WAIT && attempts==1);
    assert(step(15)==OD2_TX_WAIT && attempts==2);mode=NORMAL;
    assert(step(19)==OD2_TX_WAIT && attempts==2);assert(step(20)==OD2_TX_WAIT && success==1);
    while(od2_ble_tx_busy()) step(25);assert(delivered==expected_size);

    clean();begin(false,start);mode=EXHAUST;
    for(unsigned t=0;t<100;t+=5)assert(step(start+t)==OD2_TX_WAIT);
    assert(step(start+100)==OD2_TX_FAILED && !od2_ble_tx_busy() && !success);
    /* The retry window is for the message, not renewed after earlier full-state fragments. */
    clean();begin(true,1);assert(step(1)==OD2_TX_WAIT && success==1);
    mode=EXHAUST;assert(step(101)==OD2_TX_FAILED && success==1 && !od2_ble_tx_busy());

    for(unsigned i=0;i<3;i++){
        clean();begin(false,0);mode=(enum mode)(MTU_CHANGE+i);
        int r=step(0);if(i==2 && r==OD2_TX_WAIT)r=step(1);
        assert(r==OD2_TX_FAILED && !od2_ble_tx_busy() && success==(i==2?1U:0U));
        assert(reconnected && allocs==frees+sdk_calls);
    }
    clean();begin(false,0);mode=EXHAUST;assert(step(0)==OD2_TX_WAIT);
    change();mode=NORMAL;assert(step(5)==OD2_TX_FAILED && !success && !od2_ble_tx_busy());
    clean();begin(false,0);mode=SDK_ERROR;assert(step(0)==OD2_TX_FAILED && !success && sdk_calls==1);

    clean();begin(true,0);assert(step(0)==OD2_TX_WAIT && success==1);od2_ble_tx_reset();
    (void)step(500);assert(!od2_ble_tx_busy() && success==1);
    clean();desk_ble_message_t m=make_msg(true);mtu=23;
    assert(od2_ble_tx_begin(&m,generation,0)!=ESP_OK && !od2_ble_tx_busy());
    return 0;
}
'''

with tempfile.TemporaryDirectory(prefix="od2-async-tx-") as tmp:
    d = Path(tmp)
    (d/"esp_err.h").write_text(
        "#pragma once\ntypedef int esp_err_t;\nenum {ESP_OK,ESP_ERR_INVALID_STATE,ESP_ERR_INVALID_ARG,"
        "ESP_ERR_INVALID_SIZE,ESP_ERR_NO_MEM,ESP_ERR_TIMEOUT,ESP_FAIL};\n", encoding="utf-8")
    (d/"esp_timer.h").write_text("#pragma once\n#include <stdint.h>\nint64_t esp_timer_get_time(void);\n", encoding="utf-8")
    (d/"esp_log.h").write_text(
        "#pragma once\n#define ESP_LOGD(...) ((void)0)\n#define ESP_LOGE(...) ((void)0)\n#define ESP_LOGW(...) ((void)0)\n", encoding="utf-8")
    (d/"notify.inc").write_text(function(locate("od2_ble_host.c").read_text(encoding="utf-8"),"od2_ble_notify"),
                                encoding="utf-8")
    (d/"probe.c").write_text(HOST,encoding="utf-8")
    tx=locate("od2_ble_tx.c"); frame=locate("desk_ble_frame.c"); msg=locate("desk_ble_message.c")
    cc=shutil.which("gcc") or shutil.which("clang")
    if not cc: raise SystemExit("Install a C11 host compiler")
    exe=d/"test.exe"
    subprocess.run([cc,"-std=c11","-Wall","-Wextra","-Werror","-Wno-unused-const-variable",
                    "-Wno-misleading-indentation","-I",str(d),"-I",str(tx.parent),"-I",str(frame.parent),
                    "-I",str(locate("od2_ble_host.h").parent),str(tx),str(frame),str(msg),str(d/"probe.c"),
                    "-o",str(exe)],check=True,timeout=45)
    subprocess.run([str(exe)],check=True,timeout=15)
print("PASS: real async TX + frame/envelope codec + Host: immutable payload, one submission/step, "
      "100ms pacing, bounded ENOMEM, wrap, reset, and generation fencing.")
