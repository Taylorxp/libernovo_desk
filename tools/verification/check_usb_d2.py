"""Compile the production USB console and D2 codec/worker; drive one simulated USB owner, no device I/O."""
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
CC = shutil.which("gcc") or shutil.which("clang")
if not CC:
    raise SystemExit("A C11 compiler with pthread support is required")

HEADERS = {

    "esp_timer.h": "#include <stdint.h>\nint64_t esp_timer_get_time(void);",
    "esp_app_desc.h": "typedef struct {const char *version;} esp_app_desc_t; const esp_app_desc_t *esp_app_get_description(void);",
    "esp_log.h": "#define ESP_LOGI(tag, ...) ((void)(tag))",
    "app_log.h": "#define APP_LOGI(t, ...) ((void)(t))\n#define APP_LOGW(t, ...) ((void)(t))",
    "esp_system.h": "void esp_restart(void);",
    "freertos/FreeRTOS.h": """
#pragma once
#include <assert.h>
#include <stdint.h>
#include <stdatomic.h>
typedef struct {unsigned unused;} StaticTask_t;
typedef uint8_t StackType_t;
typedef void *TaskHandle_t;
typedef atomic_uint StaticSemaphore_t;
typedef StaticSemaphore_t *SemaphoreHandle_t;
#define configASSERT assert
#define pdMS_TO_TICKS(t) (t)
#define portMAX_DELAY UINT32_MAX
""",
    "freertos/task.h": """
#include "freertos/FreeRTOS.h"
TaskHandle_t xTaskCreateStatic(void (*entry)(void *),const char *,unsigned,void *,unsigned,StackType_t *,StaticTask_t *);
TaskHandle_t xTaskGetCurrentTaskHandle(void);
enum {eRunning, eSuspended};
int eTaskGetState(TaskHandle_t);
void vTaskDelete(TaskHandle_t);
void vTaskSuspend(TaskHandle_t);
void vTaskDelay(unsigned);
""",
    "freertos/semphr.h": """
#include "freertos/FreeRTOS.h"
SemaphoreHandle_t xSemaphoreCreateBinaryStatic(StaticSemaphore_t *);
int xSemaphoreTake(SemaphoreHandle_t,unsigned);
int xSemaphoreGive(SemaphoreHandle_t);
""",
}

HARNESS = r"""
#include <assert.h>
#include "app_status.h"
#include <pthread.h>
#include <sched.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "app_console.c"
#include "app_task_table.h"
#include "esp_timer.h"
#include "d2_serial_protocol.h"
#include "desk_service.h"
#include "keyboard_service.h"
#include "pressure_guard.h"
#include "tof_service.h"
#include "app_exchange.h"

static pthread_t worker;
static _Thread_local bool in_worker;
static void (*run)(void *);
static atomic_bool waiting, parked;
static bool installed, allow_cmd=true;
static unsigned creates, joins, probes, commands, opens, closes;
static int64_t now_us, prior_state_us;


static struct { int64_t at; unsigned code; } ev[640];
static size_t head,tail;
enum { ENABLE=256, DISABLE, QUEUE_FULL, QUEUE_OK, TX_FAIL, PAUSE_HANDLER, END };
static struct { unsigned cmd, id, error, seq; int64_t at; bool dropped; } sent[128];
static unsigned n_sent,n_state;
static bool fail_next;

static void add(int64_t t,unsigned code){ assert(tail<640 && (!tail || ev[tail-1].at<=t)); ev[tail].at=t;ev[tail++].code=code;}
static void text(int64_t t,const char *s){while(*s)add(t,(unsigned char)*s++);}
static uint16_t crc(const uint8_t *p,size_t n) {
    unsigned v=0xffff;while(n--){v^=(unsigned)*p++<<8;for(int i=0;i<8;i++)v=((v&0x8000)?(v<<1)^0x1021:v<<1)&0xffff;}return v;
}
static void frame(int64_t t,unsigned id,bool corrupt) {
    uint8_t f[]={0xaa,0x55,2,0x10,(uint8_t)id,0,0};unsigned c=crc(f+2,3);
    f[5]=(uint8_t)c;f[6]=(uint8_t)((c>>8)^corrupt);
    for(unsigned i=0;i<sizeof(f);i++)add(t,f[i]);
}
static void *entry(void *p){in_worker=true;run(p);return NULL;}
osal_task_handle_t osal_task_create_static(const osal_task_config_t *cfg){
    assert(!strcmp(cfg->name,"usb_console") && cfg->stack_size_bytes==4096 && cfg->priority==5 &&
           cfg->stack_buffer && cfg->task_storage);creates++;atomic_store(&parked,false);
    run=cfg->entry;assert(!pthread_create(&worker,NULL,entry,cfg->parameter));return &worker;
}
void app_work_pool_fast_run(void *c){(void)c;assert(0);}
void app_work_pool_slow_run(void *c){(void)c;assert(0);}
void app_motor_task_run(void *c){(void)c;assert(0);}
void app_control_run(void *c){(void)c;assert(0);}
void app_tof_task_run(void *c){(void)c;assert(0);}
osal_task_handle_t osal_task_current(void){return in_worker? &worker : NULL;}
void osal_task_delete(osal_task_handle_t h){assert(h==&worker && !in_worker);assert(!pthread_join(worker,NULL));joins++;}
bool osal_task_is_suspended(osal_task_handle_t h){assert(h==&worker);return atomic_load(&parked);}
void osal_task_suspend(osal_task_handle_t h){assert(in_worker && !h);atomic_store(&parked,true);}
void osal_delay_ticks(osal_ticks_t ms){if(in_worker)now_us+=(int64_t)ms*1000;else sched_yield();}
osal_ticks_t osal_max_delay(void){return UINT32_MAX;}
osal_semaphore_handle_t osal_binary_semaphore_create_static(osal_semaphore_storage_t *s){s->available=false;return s;}
bool osal_semaphore_give(osal_semaphore_handle_t h){osal_semaphore_storage_t *s=h;assert(in_worker && !__atomic_exchange_n(&s->available,true,__ATOMIC_ACQ_REL));return true;}
bool osal_semaphore_take(osal_semaphore_handle_t h,osal_ticks_t t){osal_semaphore_storage_t *s=h;assert(!in_worker && t==UINT32_MAX);while(!__atomic_exchange_n(&s->available,false,__ATOMIC_ACQ_REL))sched_yield();return true;}
void osal_task_notify_give(osal_task_handle_t h){(void)h;assert(0);}
uint32_t osal_task_stack_high_water_mark(osal_task_handle_t h){assert(h);return 4096;}
void osal_critical_enter(osal_critical_t *p){while(__atomic_exchange_n(&p->state,1,__ATOMIC_ACQUIRE))sched_yield();}
void osal_critical_exit(osal_critical_t *p){__atomic_store_n(&p->state,0,__ATOMIC_RELEASE);}
bool platform_fw_identity(platform_fw_identity_t *out){out->version_str="test";return true;}
void platform_restart(void){assert(0);}
int64_t esp_timer_get_time(void){return now_us;}
app_status_t bsp_serial_port_start(void){assert(!installed);opens++;installed=true;return APP_OK;}
void bsp_serial_port_stop(void){assert(installed && joins==opens);installed=false;closes++;}
int bsp_serial_port_read_bytes(void *buf,uint32_t len,uint32_t wait){
    assert(installed && in_worker && len==1 && wait>=1 && wait<=100 && head<tail);
    if(now_us==0 || (now_us>=200000 && now_us<214000)) assert(wait==100);
    if(now_us>=20000 && now_us<185000) assert(wait<=10);
    if(now_us+wait*1000<ev[head].at){now_us+=wait*1000;return 0;}
    if(ev[head].at>now_us)now_us=ev[head].at;
    unsigned code=ev[head++].code;
    switch(code){
    case ENABLE:{char cmd[]="proto on";handle_proto_command(cmd);return 0;}
    case DISABLE:{char cmd[]="proto off";handle_proto_command(cmd);return 0;}
    case QUEUE_FULL:allow_cmd=false;return 0;
    case QUEUE_OK:allow_cmd=true;return 0;
    case TX_FAIL:fail_next=true;return 0;
    case END:atomic_store(&waiting,true);while(started_)sched_yield();return 0;
    default:assert(code<=255);*(uint8_t*)buf=(uint8_t)code;return 1;
    }
}
static void probe(char *line){assert(in_worker);if(!strcmp(line,"probe slow"))now_us+=100000;probes++;}
bool app_exchange_command(const app_command_t *cmd){assert(in_worker && cmd->source==APP_SOURCE_USB_CONSOLE);assert(cmd->type==APP_CMD_KEYBOARD_EMERGENCY_STOP);commands++;return allow_cmd;}
bool app_exchange_read_view(app_observation_t *s){
    *s=(app_observation_t){.desk={.height_valid=true,.height_mm=713},
        .keyboard={.position_mm=1.25f},.pressure={.delta_raw=400},.desk_valid=true,.keyboard_valid=true};return true;}
app_status_t bsp_serial_port_write_binary(const uint8_t *p,size_t n,uint32_t timeout){
    assert(installed && in_worker && timeout==10 && n_sent<128);
    assert(p[0]==13 && p[1]==10 && p[2]==0xaa && p[3]==0x55 && n==(size_t)(p[4]+7));
    assert((p[n-2] | (unsigned)p[n-1]<<8)==crc(p+4,n-6));
    unsigned i=n_sent++;sent[i].cmd=p[5];sent[i].at=now_us;sent[i].dropped=fail_next;
    if(p[5]==1){
        assert(n==67 && p[4]==60);const uint8_t *b=p+6;unsigned seq=0,stamp=0;
        memcpy(&seq,b,4);memcpy(&stamp,b+4,4);assert(seq==++n_state && stamp==(unsigned)(now_us/1000));
        assert((b[8]|b[9]<<8)==713 && (b[13]|b[14]<<8)==1250 && (b[35]|b[36]<<8)==65535 && b[53]==2);
        sent[i].seq=seq; prior_state_us=now_us;
    }else{
        assert((p[5]==0x81||p[5]==0x82)&&n==10);sent[i].id=p[6];sent[i].error=p[7];
    }
    if(fail_next){fail_next=false;now_us+=10000;return APP_FAIL;}
    return APP_OK;
}
static app_status_t fixture_prepare(const osal_worker_t *w){(void)w;return app_console_prepare();}
static bool fixture_stop(const osal_worker_t *w){(void)w;app_console_request_stop();return true;}
static void fixture_release(const osal_worker_t *w){(void)w;app_console_release();}
#define APP_FIXTURE_START(w) fixture_prepare(w)
#define APP_FIXTURE_STOP(w) fixture_stop(w)
#define APP_FIXTURE_RELEASE(w) fixture_release(w)
#define APP_FIXTURE_CAN_STOP(w) ((void)(w),true)
static void run_session(void){
    atomic_store(&waiting,false);assert(app_task_row_start(&app_task_table[APP_TASK_USB])==APP_OK && installed);
    while(!atomic_load(&waiting))sched_yield();
    assert(app_task_row_stop(&app_task_table[APP_TASK_USB]));assert(!installed && head==tail);
    assert(app_task_row_stop(&app_task_table[APP_TASK_USB]));assert(joins==creates && closes==opens);
}
int main(void){
    static const app_console_transport_t port={bsp_serial_port_start,bsp_serial_port_stop,bsp_serial_port_read_bytes,bsp_serial_port_write_binary};
    assert(app_console_bind_transport(&port));
    const app_console_command_t cmd={"probe","test",probe};assert(app_console_register_command(&cmd)==APP_OK);
    assert(d2_serial_protocol_register()==APP_OK);
    text(1000,"probe 1\r\n");text(2000,"proto on\r\n");frame(4000,0x0b,false);
    add(5000,QUEUE_FULL);frame(5500,0x0b,false);add(6000,QUEUE_OK);
    frame(7000,0x0b,true);frame(8000,0x0e,false);
    /* A repeated on preserves an in-flight parser; off/on discards its predecessor. */
    add(10000,0xaa);add(10000,0x55);add(10000,ENABLE);
    uint8_t body[]={2,0x10,0x0b};unsigned chk=crc(body,3);
    for(unsigned i=0;i<3;i++)add(10000,body[i]);
    add(10000,chk&255);add(10000,chk>>8);
    add(11000,0xaa);add(11000,0x55);add(11000,DISABLE);add(11000,ENABLE);
    add(11000,'\n');frame(11500,0x0b,false);
    /* Sustained input and then no input: neither may suppress due frames. */
    for(unsigned i=0;i<32;i++)add(15000+i*1000,' ');
    add(50000,'\n');text(55000,"probe slow\n");add(160000,TX_FAIL);
    text(193000,"proto off\n");text(200000,"probe 2\n");
    text(216000,"proto on\n");frame(217000,0x0b,false);add(221000,END);
    run_session();
    assert(commands==5 && probes==3 && creates==1 && n_state>10);
    bool idle=false,flood=false,failed=false,explicit_before_ack=false;unsigned ack=0,full=0,bad=0;
    for(unsigned i=0;i<n_sent;i++){
        if(sent[i].cmd==1){
            assert(!(sent[i].at>55000 && sent[i].at<155000)); /* no work during blocking CLI */
            assert(!(sent[i].at>193000 && sent[i].at<216000));
            if(sent[i].at>=22000 && sent[i].at<=45000) flood=true;
            if(sent[i].at>=168000 && sent[i].at<=192000) idle=true;
            if(sent[i].dropped)failed=true;
            if(i+1<n_sent && sent[i+1].id==0x0e && sent[i+1].cmd==0x81)explicit_before_ack=true;
            if(sent[i].at==155000)assert(i==0 || sent[i-1].at<155000); /* no catch-up burst */
        }else if(sent[i].cmd==0x81){ack++;}else if(sent[i].id==0x0b && sent[i].error==2)full++;
        else if(sent[i].id==0 && sent[i].error==3)bad++;
    }
    assert(flood && idle && failed && explicit_before_ack && ack==5 && full==1 && bad==1);
    /* Console may be stopped while D2 is on; restart is silent until explicitly enabled. */
    unsigned before=n_sent;head=tail=0;text(225000,"probe 3\n");add(255000,END);run_session();
    assert(n_sent==before && probes==4 && creates==2 && joins==2 && prior_state_us<221001);
    return 0;
}

#include "osal_api.h"
int64_t osal_now_us(void){return esp_timer_get_time();}
osal_ticks_t osal_ticks_from_ms(uint32_t ms){return ms;}
"""

with tempfile.TemporaryDirectory(prefix="od2-usb-d2-") as td:
    tmp = Path(td)
    for path, content in HEADERS.items():
        file = tmp / path
        file.parent.mkdir(parents=True, exist_ok=True)
        file.write_text(content, encoding="utf-8")
    (tmp / "test.c").write_text(HARNESS + "\n" + (ROOT/"tools/verification/task_owner_fixture.h").read_text(encoding="utf-8"), encoding="utf-8")
    sources = ROOT / "components"
    includes = [tmp, sources / "application/access/diagnostics", sources / "application/access/include",
                sources / "bsp/include", sources / "application/domain_services/include",
                sources / "hardware/device/include", sources / "common/contracts/include",
                sources / "application/exchange/include", sources / "middleware/osal/include"]
    includes += [ROOT / "main", ROOT / "components/application/tasks/src/core", ROOT / "components/application/tasks/src/io_tasks", *sorted(sources.rglob("include"))]
    exe = tmp / "test.exe"
    subprocess.run([CC, "-std=c11", "-Wall", "-Werror", "-Wno-unused-parameter", "-pthread",
                    *[f"-I{d}" for d in includes], str(tmp / "test.c"), str(ROOT / "components/application/tasks/src/core/app_task_table.c"),
                    str(sources / "middleware/osal/src/osal_worker.c"), str(sources / "application/tasks/src/core/app_task_manager.c"),
                    str(sources / "application/access/diagnostics/d2_serial_protocol.c"), str(sources / "application/tasks/src/io_tasks/app_usb_task.c"),
                    str(sources / "common/contracts/app_contracts_legacy.c"), "-o", str(exe)], check=True)
    result = subprocess.run([str(exe)], capture_output=True, text=True, timeout=15)
    if result.returncode:
        raise SystemExit(result.stderr or f"USB/D2 host fixture exited {result.returncode}")
print("PASS: production USB/D2 owner; one worker, optional 10ms stream, FIFO under RX flood, admission ACK/errors, stop/restart (simulated I/O).")
