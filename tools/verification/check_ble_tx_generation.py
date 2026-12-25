"""Session-fence test: use production reply, fragmentation/retry loop, Host notify and frame codec.
Fake the BLE mbuf/SDK boundary and envelope size to force controlled switches over several fragments.
This does not assert radio-level delivery or atomicity after the SDK takes ownership.
"""
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
COMP = ROOT / "components"


def locate(n):
    files = list(COMP.rglob(n))
    assert len(files)==1, files
    return files[0]


def body(text, name):
    m = re.search(r"^(?:static\s+)?(?:void|esp_err_t)\s+" + name + r"\s*\([^;{}]*\)\s*\{.*?^}",text,re.S|re.M)
    if not m:
        raise RuntimeError(f"Missing production function: {name}")
    return m.group()


protocol = locate("od2_ble_protocol.c").read_text(encoding="utf-8")
host = locate("od2_ble_host.c").read_text(encoding="utf-8")
pieces = [body(host, "od2_ble_notify"),body(protocol,"send_message_control"),body(protocol,"send_response_to_session")]
test = r'''
#include <assert.h>
#include <stdint.h>
#include <string.h>
#include "desk_ble_message.h"
#include "desk_ble_frame.h"
typedef int esp_err_t;
enum {ESP_OK,ESP_ERR_INVALID_STATE,ESP_ERR_TIMEOUT,ESP_ERR_INVALID_SIZE,ESP_FAIL,ESP_ERR_NO_MEM,
BLE_HS_ENOMEM=111,BLE_HS_CONN_HANDLE_NONE=65535,BLE_FRAME_LIMIT=DESK_BLE_FRAME_MAX_BYTES,
OD2_BLE_UNPAIR_IDLE=0,BLE_NOTIFY_RETRY_TIMEOUT_MS=100,BLE_NOTIFY_RETRY_INTERVAL_MS=2,BLE_FULL_STATE_FRAGMENT_INTERVAL_MS=5};
#define ESP_LOGE(...) ((void)0)
#define ESP_LOGW(...) ((void)0)
#define pdTRUE 1
#define pdMS_TO_TICKS(v) (v)
#define portENTER_CRITICAL(p) do{assert(!*(p));*(p)=1;}while(0)
#define portEXIT_CRITICAL(p) do{assert(*(p));*(p)=0;}while(0)
typedef struct {const char *request_id,*error_code;uint32_t result;} response_view_t;
enum {NORMAL, WAIT_SEND, MTU_CHANGE, ALLOC_CHANGE, AFTER_ONE, RETRY_CHANGE};
struct os_mbuf {int dummy;};
static unsigned mode,allocs,frees,submitted,old_packets,new_packets,waits,gives,generation;
static uint16_t s_connection,s_response_handle=3;
static bool s_response_subscribed=true,s_notify_exhaustion_logged,s_fragment_mtu_logged;
static int session_lock_;static unsigned s_state_sequence;
static void *s_send_lock=(void*)1;
static uint8_t s_message_buffer[8192],s_encoded_buffer[BLE_FRAME_LIMIT];
static struct os_mbuf pkt;
static uint32_t od2_ble_session_generation(void){return generation;}
static void change(void){++generation;s_connection=8;}
static uint16_t prv_sync_negotiated_mtu(uint16_t h){
    assert(!session_lock_ && h==7); if(mode==MTU_CHANGE)change();return DESK_BLE_ATT_MTU_MIN_BYTES;}
static struct os_mbuf*ble_hs_mbuf_from_flat(const void*p,uint16_t sz){
    assert(!session_lock_&&p&&sz);if(mode==RETRY_CHANGE&&!waits)return NULL;
    ++allocs;if(mode==ALLOC_CHANGE)change();return &pkt;}
static void os_mbuf_free_chain(struct os_mbuf*p){assert(p==&pkt);++frees;}
static int ble_gatts_notify_custom(uint16_t handle,uint16_t attribute,struct os_mbuf*p){
    assert(p==&pkt&&!session_lock_&&attribute==3);++submitted;
    if(handle==7)++old_packets;else ++new_packets;
    if(mode==AFTER_ONE&&submitted==1)change();return 0;}
static int od2_ble_unpair_phase(void *unused){(void)unused;return OD2_BLE_UNPAIR_IDLE;}
static int xSemaphoreTake(void *p,unsigned wait){assert(p&&wait==100);if(mode==WAIT_SEND)change();return 1;}
static int xSemaphoreGive(void *p){assert(p);++gives;return 1;}
static uint16_t od2_ble_negotiated_mtu(void){return DESK_BLE_ATT_MTU_MIN_BYTES;}
static uint32_t next_message_id(void){return 10;}
static int64_t esp_timer_get_time(void){return 10000+(int64_t)waits*1000;}
static void vTaskDelay(unsigned ticks){assert(ticks>0);++waits;if(mode==RETRY_CHANGE)change();}
bool desk_ble_message_encode(const desk_ble_message_t*m,desk_ble_message_output_t*out){
    assert(m->kind==DESK_BLE_MESSAGE_RESPONSE && m->request_id.size==1 && out->capacity>=400);
    memset(out->data,42,400);out->size=400;return true;}
#include "prod.inc"
int main(void){
    for(mode=NORMAL;mode<=RETRY_CHANGE;mode++){
        allocs=frees=submitted=waits=gives=old_packets=new_packets=0;
        generation=42;s_connection=7;response_view_t m={.request_id="x",.error_code="",.result=1};
        send_response_to_session(&m,generation);
        assert(gives==1 && new_packets==0 && allocs==submitted+frees);
        if(mode==NORMAL)assert(old_packets>=2 && generation==42);
        else {assert(generation==43);assert(old_packets==(mode==AFTER_ONE?1:0));}
        if(mode==MTU_CHANGE||mode==ALLOC_CHANGE)assert(frees==1);
        if(mode==RETRY_CHANGE)assert(waits==1);
    }
    return 0;
}
'''
with tempfile.TemporaryDirectory(prefix="od2-ble-generation-") as tmp:
    t=Path(tmp);(t/"prod.inc").write_text("\n".join(pieces),encoding="utf-8")
    (t/"test.c").write_text(test,encoding="utf-8")
    cc=shutil.which("gcc") or shutil.which("clang")
    if not cc: raise SystemExit("C11 host compiler required")
    exe=t/"test.exe"; frame=locate("desk_ble_frame.c")
    subprocess.run([cc,"-std=c11","-Wall","-Wextra","-Werror","-Wno-misleading-indentation",
                    "-I",str(frame.parent),"-I",str(locate("desk_ble_message.h").parent),
                    str(frame),str(t/"test.c"),"-o",str(exe)],check=True,timeout=45)
    subprocess.run([str(exe)],check=True,timeout=15)
print("PASS: production BLE reply through fragment/Host; generation rollover at send lock, MTU, mbuf, mid-frame and retry.")
