"""Validate real M0603 transport plus differential assist state/output versus pre-split source."""
from pathlib import Path
from legacy_names import rename_legacy_source
import re
import shutil
import subprocess
import tempfile

R=Path(__file__).resolve().parents[2]
D=R/"components/drivers/m0603"
base=rename_legacy_source(subprocess.check_output(["git","-C",str(R),"show","2c5943c:components/drivers/m0603/drv_m0603b223_motor.c"],encoding="utf-8"))
def fn(name):
    m=re.search(r"^static [^\n]+\b"+name+r"\([^;\n]*\)\n\{.*?^\}",base,re.M|re.S)
    assert m,name
    return m.group()
constants="\n".join(re.findall(r"^#define ASSIST_[^\n]+",base,re.M))
constants=re.sub(r"^#define ASSIST_SPEED_FILTER_SAMPLES[^\n]+\n","",constants,flags=re.M)
REFERENCE=r"""
#include "m0603_assist.h"
#include "app_log.h"
#include <stddef.h>
#define TAG "ref"
#define MOTOR_LOOP_MODE_CURRENT 1
static struct {
    motor_assist_t assist;
    drv_m0603_config_t config;
    drv_m0603b223_telemetry_t telemetry;
    struct {int desired_mode;} control;
    struct {bool moving,settling,fault_latched;} motion;
    struct {bool limit_stable_active;} homing;
} motor_;
static bool allowed_;
static bool current_mode_ready(void){return allowed_;}
static bool (*send_)(int16_t,bool);
static bool enqueue_control(int16_t current,bool brake){return send_(current,brake);}
"""+constants+"\n"+"\n".join(fn(x) for x in (
"elapsed","reset_assist_tracking","assist_speed_magnitude","assist_speed_sign","update_assist_speed_filter",
"slew_assist_current","update_assist_control_state","process_current_assist"))+r"""
void reference_step(motor_assist_t *a,const drv_m0603_config_t *cfg,drv_m0603b223_telemetry_t *t,
                    bool allowed,bool limit,uint32_t now,m0603_assist_output_fn output){
    motor_.assist=*a;motor_.config=*cfg;motor_.telemetry=*t;
    allowed_=allowed;motor_.control.desired_mode=1;motor_.homing.limit_stable_active=limit;send_=output;
    process_current_assist(now);*a=motor_.assist;*t=motor_.telemetry;
}
"""
HARNESS=r"""
#include <assert.h>
#include <string.h>
#include <stdint.h>
#include "m0603_assist.h"
#include "m0603_transport.h"
#include "drv_m0603_link.h"
#include "osal_api.h"
void osal_critical_enter(osal_critical_t *p){assert(!p->state);p->state=1;}
void osal_critical_exit(osal_critical_t *p){assert(p->state);p->state=0;}
void reference_step(motor_assist_t*,const drv_m0603_config_t*,drv_m0603b223_telemetry_t*,bool,bool,uint32_t,m0603_assist_output_fn);
static unsigned sends,refs,rx_count,source_count,source_pos;
static int16_t sent,ref;
static bool send_ok=true,read_fail;
static unsigned rx_errors_logged,rx_recoveries_logged;
void log_capture(char level,const char *tag,const char *format,...){
    (void)tag;
    if(!strcmp(format,"UART read failed")) { assert(level=='E');++rx_errors_logged; }
    if(!strcmp(format,"UART read recovered (transport only)")) { assert(level=='I');++rx_recoveries_logged; }
}
static uint8_t source[128], captured[10];
static size_t read_quota=3;
static bool actual_output(int16_t val,bool brake){assert(!brake);sends++;sent=val;return send_ok;}
static bool ref_output(int16_t val,bool brake){assert(!brake);refs++;ref=val;return send_ok;}
bool bsp_tray_m0603b223_read(uint8_t *dst,size_t capacity,size_t *received){
    if(read_fail)return false;
    size_t n=source_count-source_pos;if(n>read_quota)n=read_quota;if(n>capacity)n=capacity;
    memcpy(dst,source+source_pos,n);source_pos+=(unsigned)n;*received=n;return true;
}
static void got(const uint8_t *frame,const m0603b223_proto_telemetry_t *feedback,uint32_t now){
    (void)feedback;assert(now==123);assert(frame[0]==1);memcpy(captured,frame,10);++rx_count;
}
int main(void){
    motor_tx_queue_t q={0};uint8_t f[10]={1,0x64,2},out[10];uint8_t query[10]={1,0x75,0};
    assert(m0603_tx_enqueue(&q,f)&&m0603_tx_contains(&q,1,0x64)&&m0603_tx_contains_action(&q,1,0x64,2));
    assert(m0603_tx_enqueue(&q,query));f[2]=9;assert(m0603_tx_replace(&q,f,1,0x64)&&q.count==2);
    assert(m0603_tx_take_due(&q,UINT32_MAX-5,out)&&out[2]==9);
    m0603_tx_complete(&q,UINT32_MAX-3);assert(!m0603_tx_take_due(&q,5,out));
    assert(m0603_tx_take_due(&q,6,out)&&out[1]==0x75);
    for(unsigned i=0;i<8;i++)assert(m0603_tx_enqueue(&q,f));assert(!m0603_tx_enqueue(&q,query));
    m0603_tx_remove(&q,1,0x64);assert(!q.count);assert(m0603_tx_enqueue(&q,query));m0603_tx_clear(&q);assert(!q.count&&q.sent);
    /* Feedback with arbitrary prefix bytes and partial frames is parsed using the real CRC codec. */
    uint8_t frame[10]={1,0x75,0,1};frame[9]=m0603b223_proto_crc8_maxim(frame,9);
    m0603b223_proto_telemetry_t t;assert(m0603b223_proto_parse(frame,1,&t)!=M0603B223_PROTO_PARSE_INVALID);
    memset(source,0xff,13); memcpy(source+13,frame,10);
    source[23]=0xee;memcpy(source+24,frame,10);source_count=34;
    m0603_rx_stream_t stream={0};while(source_pos<source_count)assert(m0603_rx_read(&stream,1,123,got));
    assert(rx_count==2&&!stream.size&&!memcmp(captured,frame,10));
    assert(m0603_rx_read(&stream,1,124,got)); /* Empty read is not an error nor a new frame. */
    read_fail=true;
    for(unsigned i=0;i<400;i++)assert(!m0603_rx_read(&stream,1,125+i,got));
    drv_m0603_rx_stats_t rx;drv_m0603_link_rx_statistics(&rx);
    assert(rx.valid_frames==2 && rx.discarded_bytes==14 && rx.resync_events==2 && rx.read_errors==400 && rx.last_valid_ms==123);
    assert(rx_errors_logged==1 && !rx_recoveries_logged && stream.read_failed);
    read_fail=false;
    assert(m0603_rx_read(&stream,1,525,got)); /* Transport reads recovered, no frame arrived. */
    assert(m0603_rx_read(&stream,1,526,got));
    assert(rx_errors_logged==1 && rx_recoveries_logged==1 && !stream.read_failed);
    drv_m0603_link_rx_statistics(&rx);
    assert(rx.valid_frames==2 && rx.read_errors==400 && rx.last_valid_ms==123);
    read_fail=true;
    assert(!m0603_rx_read(&stream,1,527,got));
    assert(!m0603_rx_read(&stream,1,528,got));
    assert(rx_errors_logged==2 && rx_recoveries_logged==1);
    drv_m0603_link_rx_statistics(&rx);
    assert(rx.valid_frames==2 && rx.read_errors==402 && rx.last_valid_ms==123);
    /* New stream after a motor restart does not inherit stale logging suppression. */
    stream=(m0603_rx_stream_t){0};
    assert(!m0603_rx_read(&stream,1,529,got));
    assert(rx_errors_logged==3 && rx_recoveries_logged==1);
    drv_m0603_link_rx_statistics(&rx);
    assert(rx.read_errors==403);
    /* Deterministic motion-feedback sequences compare all assist context fields and outputs against pre-split code. */
    motor_assist_t a={0},b={0};
    drv_m0603b223_telemetry_t ta={0},tb={0};
    drv_m0603_config_t cfg={.assist_min_um=0,.assist_max_um=200000,.assist_current_raw=1000,.assist_max_speed_rpm=100};
    uint32_t now=UINT32_MAX-100;
    for(unsigned i=0;i<3500;i++){
        now+=i%5?20:7;bool allowed=i%167>6,limit=i%131<5;send_ok=i%11!=0;
        ta.speed_raw=tb.speed_raw=(int16_t)((i/25)%5==0?0:(i/25)%5==1?20:(i/25)%5==2?-30:(i/25)%5==3?2000:65);
        ta.position_um=tb.position_um=i%187<12?220000:50000;
        cfg.assist_current_raw=(uint16_t)(i%1900);cfg.assist_max_speed_rpm=(uint16_t)(20+i%140);
        m0603_assist_step(&a,&cfg,&ta,allowed,limit,now,actual_output);
        reference_step(&b,&cfg,&tb,allowed,limit,now,ref_output);
        assert(!memcmp(&a,&b,sizeof(a))&&ta.assist_active==tb.assist_active&&ta.assist_current_raw==tb.assist_current_raw);
        assert(sends==refs&&sent==ref);
    }
    assert(sends>100);return 0;
}
"""
with tempfile.TemporaryDirectory(prefix="od2-m0603-modules-") as folder:
    t=Path(folder)
    (t/"app_log.h").write_text("#pragma once\nvoid log_capture(char,const char *,const char *,...);\n"+
        "".join(f"#define APP_LOG{k}(tag,...) log_capture('{k}',tag,__VA_ARGS__)\n" for k in "EWID"),encoding="utf-8")
    (t/"reference.c").write_text(REFERENCE,encoding="utf-8")
    (t/"h.c").write_text(HARNESS,encoding="utf-8")
    cc=shutil.which("gcc") or shutil.which("clang")
    assert cc
    exe=t/"test.exe"
    inc=[t,D,D/"include",R/"components/common/contracts/include",R/"components/bsp/include",R/"components/middleware/osal/include"]
    subprocess.run([cc,"-std=c11","-Wall","-Wextra","-Werror","-Wno-misleading-indentation",*[f"-I{i}" for i in inc],str(t/"h.c"),str(t/"reference.c"),*[str(D/n) for n in ("m0603_assist.c","m0603_transport.c","m0603b223_proto.c")],"-o",str(exe)],check=True,timeout=40)
    subprocess.run([str(exe)],check=True,timeout=10)
print("PASS: actual M0603 FIFO/merge/interval wrap and RX resync and 403 counted read failures with only transition logs; 3500 assist ticks match pre-split output and state.")
