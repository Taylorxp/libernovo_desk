"""Exercise actual static workers, hand-controller debounce/release, typed Control route, and BLE TX cursor.
A synthetic clock, GPIO and list of RTOS entrypoints replace hardware. A 1ms wake storm is not
a schedulability proof; the target SDK may spend longer inside a BLE or GPIO operation.
"""
from pathlib import Path
import shutil
import subprocess
import tempfile

COMP = Path(__file__).resolve().parents[2] / "components"


def locate(name):
    items=list(COMP.rglob(name))
    if len(items)!=1: raise RuntimeError(f"Expected one {name}: {items}")
    return items[0]


HEADERS={

"esp_log.h": """#pragma once
#define ESP_LOGD(...) ((void)0)
#define ESP_LOGW(...) ((void)0)
""",
"app_log.h": """#pragma once
#define APP_LOGD(...) ((void)0)
#define APP_LOGI(...) ((void)0)
#define APP_LOGW(...) ((void)0)
#define APP_LOGE(...) ((void)0)
""",
"esp_heap_caps.h": "#pragma once\n",
"esp_timer.h": "#pragma once\n#include <stdint.h>\nint64_t esp_timer_get_time(void);\n",
"freertos/FreeRTOS.h": """#pragma once
#include <assert.h>
#include <stdint.h>
#include <stddef.h>
typedef uint32_t TickType_t;
typedef uint8_t StackType_t;
typedef int StaticTask_t;
typedef void *TaskHandle_t;
typedef unsigned UBaseType_t;
#include <pthread.h>
typedef pthread_mutex_t portMUX_TYPE;
#define pdTRUE 1
#define configASSERT assert
#define pdMS_TO_TICKS(t) (t)
#define pdTICKS_TO_MS(t) (t)
#define portMUX_INITIALIZER_UNLOCKED PTHREAD_MUTEX_INITIALIZER
#define portENTER_CRITICAL(p) do {int r=pthread_mutex_lock(p);assert(!r);}while(0)
#define portEXIT_CRITICAL(p) do {int r=pthread_mutex_unlock(p);assert(!r);}while(0)
""",
"freertos/task.h": """#pragma once
#include "FreeRTOS.h"
typedef void (*TaskFunction_t)(void *);
TaskHandle_t xTaskCreateStatic(TaskFunction_t,const char *,unsigned,void *,unsigned,StackType_t *,StaticTask_t *);
TaskHandle_t xTaskGetCurrentTaskHandle(void);
uint32_t xTaskNotifyGive(TaskHandle_t);
uint32_t ulTaskNotifyTake(int,TickType_t);
void vTaskDelay(TickType_t);
uint32_t uxTaskGetStackHighWaterMark(TaskHandle_t);
TickType_t xTaskGetTickCount(void);
""",
"freertos/semphr.h": """#pragma once
#include "FreeRTOS.h"
typedef unsigned StaticSemaphore_t;
typedef unsigned *SemaphoreHandle_t;
static inline SemaphoreHandle_t xSemaphoreCreateBinaryStatic(unsigned *s){*s=0;return s;}
static inline int xSemaphoreGive(unsigned *s){*s=1;return 1;}
static inline int xSemaphoreTake(unsigned *s,TickType_t t){assert(!t);unsigned n=*s;*s=0;return !!n;}
""",
}
HARNESS=r'''
#include <assert.h>
#include "od2_status.h"
#include <setjmp.h>
#include <stdint.h>
#include <string.h>
#include "freertos/task.h"
#include "esp_timer.h"
#include "od2_exchange.h"
#include "od2_ble_host.h"
#include "od2_ble_tx.h"
#include "od2_ble.h"
#include "od2_hand_controller.h"
#include "od2_control_task.h"
#include "od2_desk_service.h"
#include "od2_follow_service.h"
#include "od2_gn1650.h"
#include "od2_device_adapters.h"
#include "od2_work_pool.h"
#include "od2_access_executor.h"
#include "od2_task_table.h"

typedef struct {TaskFunction_t fn; void *arg; unsigned prio; bool parked,deleted;} recorded_task_t;
static recorded_task_t tasks[2]; static _Thread_local recorded_task_t *here;
static pthread_mutex_t gate=PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t signal_ready=PTHREAD_COND_INITIALIZER;
static bool entered,allow_exit,drain_mode;
static unsigned release_waits,returns;
static void block_direct(uint32_t n);
static _Thread_local jmp_buf escaped;
static _Thread_local unsigned until;
static bool slow_entered,slow_leave,hold_ota_mode;
static bool admin_stop;
static unsigned retired;
static unsigned created,kicks,waits,t,scan_count,seen_up,seen_stop,ble_steps,ota_steps,mesh_steps,pref_steps;
static uint32_t scans[128], fragment_times[16],start_ms;
static unsigned fragments, device_starts,device_stops;
static bool hand_running, active_scan, jump_gap, replay;
static uint8_t raw_key(void){return t>=10 && t<70 ? OD2_HAND_KEY_SW1:0;}
int64_t esp_timer_get_time(void){return ((int64_t)start_ms+t)*1000;}
TickType_t xTaskGetTickCount(void){return (TickType_t)((uint32_t)start_ms+t);}
TaskHandle_t xTaskCreateStatic(TaskFunction_t f,const char*n,unsigned stack,void*a,unsigned prio,
                                StackType_t*buf, StaticTask_t*ctl){
    assert(f&&n&&stack&&buf&&ctl);
    for(unsigned i=0;i<2;i++)if(!tasks[i].fn || tasks[i].deleted){
        tasks[i]=(recorded_task_t){.fn=f,.arg=a,.prio=prio};++created;return &tasks[i];
    }
    assert(0);return NULL;
}
TaskHandle_t xTaskGetCurrentTaskHandle(void){return here;}
uint32_t uxTaskGetStackHighWaterMark(TaskHandle_t x){(void)x;return 0;}
uint32_t xTaskNotifyGive(TaskHandle_t h){
    assert(h);
    if(admin_stop){
        recorded_task_t *task=h;assert(!here && !task->deleted);
        assert(!od2_work_pool_enable(task->prio==5?OD2_WORK_DIRECT:OD2_WORK_OTA));
        here=task;task->fn(task->arg);here=NULL;assert(task->parked);
    }
    return ++kicks;
}
void vTaskDelay(TickType_t n){
    /* Lifecycle caller must wait outside the slot/worker critical section. Release the instrumented
       callback only after we observe that unbind has really closed the slot and entered its wait. */
    assert(drain_mode && !here && n>0);
    pthread_mutex_lock(&gate);
    assert(entered && !od2_work_pool_enable(OD2_WORK_DIRECT));
    od2_work_stats_t in_drain;
    od2_work_pool_statistics(OD2_WORK_DIRECT,&in_drain);
    assert(!in_drain.enabled && in_drain.closing);
    if(!release_waits)assert(in_drain.active && !in_drain.calls);
    ++release_waits;allow_exit=true;pthread_cond_broadcast(&signal_ready);
    pthread_mutex_unlock(&gate);
}
static void check_control(void){
    if(!active_scan || replay)return;
    if (!seen_up) {
        od2_delivery_t d;
        if (od2_exchange_take_command(&d,0)) {
            assert(!d.canceled && d.command.source==OD2_SOURCE_HAND_CONTROLLER && d.command.type==OD2_CMD_DESK_UP);
            assert(d.command.bool_value && t>=45 && t<=60);seen_up=t;
            /* Fill every ordinary slot. The release must still enter its dedicated STOP allocation. */
            od2_command_t noise={.type=OD2_CMD_STATE_QUERY}; for(int i=0;i<8;++i)assert(od2_exchange_command(&noise));
            assert(!od2_exchange_command(&noise));
        }
    }else if(!seen_stop){
        od2_command_t y;if(od2_exchange_take_stop(&y)){
            assert(y.type==OD2_CMD_DESK_STOP && y.source==OD2_SOURCE_HAND_CONTROLLER && t>=105 && t<=120);
            od2_exchange_finish_stop(true);seen_stop=t;
            od2_delivery_t d;for(int i=0;i<8;++i){assert(od2_exchange_take_command(&d,0));
                assert(!d.canceled && d.command.type==OD2_CMD_STATE_QUERY);}
        }
    }
}
uint32_t ulTaskNotifyTake(int clear, TickType_t ticks){
    assert(clear && here); (void)ticks;
    ++waits;check_control();
    if(t>=until)longjmp(escaped,1);
    t+=(jump_gap && t==145)?43:1;return 1; /* wake earlier than requested on every pass */
}
static void execute(unsigned prio,unsigned length){
    here=NULL;for(unsigned i=0;i<2;i++)if(tasks[i].fn&&!tasks[i].deleted&&tasks[i].prio==prio)here=&tasks[i];
    assert(here && here->fn);until=t+length;
    if(setjmp(escaped)==0){here->fn(here->arg); assert(!"worker returned");}
    here=NULL;
}
static void block_direct(uint32_t n){
    (void)n;assert(here && here->prio==5);pthread_mutex_lock(&gate);entered=true;
    pthread_cond_broadcast(&signal_ready);while(!allow_exit)pthread_cond_wait(&signal_ready,&gate);
    ++returns;pthread_mutex_unlock(&gate);
}
static void *run_blocked(void *x){(void)x;execute(5,0);return NULL;}
static void hold_ota(uint32_t n){
    (void)n;assert(here && here->prio==3);pthread_mutex_lock(&gate);slow_entered=true;
    pthread_cond_broadcast(&signal_ready);while(!slow_leave)pthread_cond_wait(&signal_ready,&gate);
    pthread_mutex_unlock(&gate);
}
static void *run_held_ota(void *x){(void)x;execute(3,0);return NULL;}
od2_status_t od2_gn1650_start(void){assert(!hand_running);hand_running=true;++device_starts;return OD2_OK;}
void od2_gn1650_stop(void){assert(hand_running);hand_running=false;++device_stops;}
od2_status_t od2_gn1650_read_keys(uint8_t *v){
    assert(hand_running && here && here->prio==5);*v=raw_key();
    if(scan_count)assert(t>scans[scan_count-1]); assert(scan_count<128);scans[scan_count++]=t;return OD2_OK;
}
od2_status_t od2_gn1650_display_text(const char text[3],uint8_t dots){(void)dots;assert(text);return OD2_OK;}
uint32_t od2_ble_take_unpair_success(void){return 0;}
uint32_t od2_ble_take_mesh_reset_success(void){return 0;}
od2_status_t od2_ble_request_unpair(void){return OD2_OK;}
od2_status_t od2_ble_request_mesh_reset(void){return OD2_OK;}
uint32_t od2_ble_session_generation(void){return 17;}
uint16_t od2_ble_negotiated_mtu(void){return 160;}
static bool slot_busy;static uint32_t slot_due;
od2_status_t od2_ble_host_submit_notify(const uint8_t *bytes,size_t len,uint32_t g){
    assert(bytes && len && g==17 && here && here->prio==5);
    assert(!slot_busy && fragments<16);slot_busy=true;slot_due=xTaskGetTickCount()+17;fragment_times[fragments++]=t;return OD2_OK;
}
bool od2_ble_host_take_notify(od2_status_t *err,uint32_t *ms){
    if(!slot_busy || (int32_t)(xTaskGetTickCount()-slot_due)<0)return false;
    *ms=slot_due;*err=OD2_OK;slot_busy=false;return true;
}
static void direct(uint32_t now_ms){
    assert(here && here->prio==5 && now_ms==xTaskGetTickCount()); ++ble_steps;
    if(!od2_ble_tx_busy() && !fragments){
        static const uint8_t blob[480]={1};desk_ble_bytes_t id={(const uint8_t*)"x",1};
        desk_ble_message_t m={.kind=DESK_BLE_MESSAGE_STATE,.message_id=7,.device_id=id,.boot_id=id,
                              .legacy_object={blob,sizeof(blob)}};
        assert(od2_ble_tx_begin(&m,17,now_ms)==OD2_OK);
    }
    (void)od2_ble_tx_step(now_ms);
}
static void ota(uint32_t n){(void)n;assert(here&&here->prio==3);++ota_steps;}
static void mesh(uint32_t n){(void)n;assert(here&&here->prio==3);++mesh_steps;}
static void prefs(uint32_t n){(void)n;assert(here&&here->prio==3);++pref_steps;}
void od2_motor_task_run(void *c){(void)c;assert(0);}
void od2_control_run(void *c){(void)c;assert(0);}
void od2_tof_task_run(void *c){(void)c;assert(0);}
void od2_usb_task_run(void *c){(void)c;assert(0);}
osal_task_handle_t osal_task_create_static(const osal_task_config_t *cfg){
    assert(cfg->stack_buffer && cfg->task_storage);
    return xTaskCreateStatic(cfg->entry,cfg->name,cfg->stack_size_bytes,cfg->parameter,cfg->priority,
                             cfg->stack_buffer,(StaticTask_t *)cfg->task_storage);
}
osal_task_handle_t osal_task_current(void){return here;}
void osal_task_notify_give(osal_task_handle_t h){(void)xTaskNotifyGive(h);}
uint32_t osal_task_notify_take(bool clear,osal_ticks_t t){return ulTaskNotifyTake(clear,t);}
uint32_t osal_task_stack_high_water_mark(osal_task_handle_t h){return uxTaskGetStackHighWaterMark(h);}
bool osal_task_is_suspended(osal_task_handle_t h){assert(admin_stop&&h);return ((recorded_task_t*)h)->parked;}
void osal_task_delete(osal_task_handle_t h){assert(admin_stop&&h&&((recorded_task_t*)h)->parked);((recorded_task_t*)h)->deleted=true;++retired;}
void osal_task_suspend(osal_task_handle_t h){assert(admin_stop&&!h&&here);here->parked=true;}
void osal_delay_ticks(osal_ticks_t t){vTaskDelay(t);}
int64_t osal_now_us(void){return esp_timer_get_time();}
static od2_status_t fixture_prepare(const osal_worker_t *w){
    return (w==&od2_task_table[OD2_TASK_FAST].worker?od2_work_pool_fast_prepare(w):od2_work_pool_prepare(w))?OD2_OK:OD2_FAIL;
}
#define OD2_FIXTURE_START(w) fixture_prepare(w)
#define OD2_FIXTURE_STOP(w) od2_work_pool_request_stop(w)
#define OD2_FIXTURE_CAN_STOP(w) od2_work_pool_can_stop(w)
static bool pool_start(const osal_worker_t *w){return od2_task_row_start(w==&od2_task_table[OD2_TASK_FAST].worker?&od2_task_table[OD2_TASK_FAST]:&od2_task_table[OD2_TASK_BACKGROUND])==OD2_OK;}
static bool pool_stop(const osal_worker_t *w){return od2_task_row_stop(w==&od2_task_table[OD2_TASK_FAST].worker?&od2_task_table[OD2_TASK_FAST]:&od2_task_table[OD2_TASK_BACKGROUND]);}
void od2_ble_jobs_step(uint32_t n){if(hold_ota_mode)hold_ota(n);else ota(n);}
void od2_ble_mesh_tick(uint32_t n){mesh(n);}
void od2_persist_jobs_step(uint32_t n){prefs(n);}
static unsigned tray_steps;
void od2_tray_device_store_step(uint32_t n){(void)n;++tray_steps;}
void od2_ble_protocol_step(uint32_t n){if(drain_mode)block_direct(n);else direct(n);}
int main(void){
    assert(od2_work_pool_attach_access());
    const od2_work_member_spec_t *hand=od2_work_pool_member_spec(OD2_WORK_HAND);
    const od2_work_member_spec_t *direct_spec=od2_work_pool_member_spec(OD2_WORK_DIRECT);
    assert(hand && hand->interval_ms==10 && hand->deadline_wakeup && !strcmp(hand->lane_name,"od2_fast"));
    assert(direct_spec && direct_spec->interval_ms==1 && !direct_spec->deadline_wakeup);
    assert(od2_work_pool_member_spec(OD2_WORK_PREFS)->interval_ms==0);
    assert(!od2_work_pool_member_spec(OD2_WORK_COUNT));

    start_ms=UINT32_MAX-65; /* cross 32-bit millisecond rollover between press and release */
    assert(pool_start(&od2_task_table[OD2_TASK_BACKGROUND].worker) && pool_start(&od2_task_table[OD2_TASK_BACKGROUND].worker));
    assert(pool_start(&od2_task_table[OD2_TASK_FAST].worker) && pool_start(&od2_task_table[OD2_TASK_FAST].worker) && created==2);
    assert(od2_exchange_start());od2_exchange_open(OD2_ENDPOINT_CONTROL,true);
    assert(od2_work_pool_enable(OD2_WORK_OTA));
    assert(od2_work_pool_enable(OD2_WORK_MESH));
    assert(od2_work_pool_enable(OD2_WORK_PREFS));
    assert(od2_work_pool_enable(OD2_WORK_TRAY_STORE));
    assert(od2_hand_controller_start(od2_keypad_device())==OD2_OK && device_starts==1);
    assert(od2_hand_controller_start(od2_keypad_device())==OD2_OK && device_starts==1);
    assert(od2_work_pool_enable(OD2_WORK_DIRECT));
    assert(!od2_work_pool_enable(OD2_WORK_DIRECT));
    active_scan=true;jump_gap=true;execute(5,330);
    assert(seen_up && seen_stop && !ota_steps && !mesh_steps && !pref_steps);
    assert(fragments>=3 && fragment_times[0]<seen_up && fragment_times[2]>seen_stop);
    for(unsigned i=1;i<fragments;++i)assert(fragment_times[i]-fragment_times[i-1]>=100);
    assert(scan_count>20 && scan_count<=34 && ble_steps>=scan_count);
    for(unsigned i=1;i<scan_count;i++){
        assert(scans[i]-scans[i-1]>=10);if(scans[i]<145)assert(scans[i]-scans[i-1]==10);
    }
    od2_work_stats_t hs={0},ds={0};od2_work_pool_statistics(OD2_WORK_HAND,&hs);
    od2_work_pool_statistics(OD2_WORK_DIRECT,&ds);
    assert(hs.calls==scan_count && hs.max_gap_ms>=40 && ds.calls==ble_steps);
    unsigned h=scan_count, b=ble_steps;
    active_scan=false;execute(3,30);assert(ota_steps>0 && mesh_steps>0 && pref_steps>0 && tray_steps>0 && h==scan_count && b==ble_steps);
    od2_work_stats_t slow_stats,mesh_stats;
    od2_work_pool_statistics(OD2_WORK_OTA,&slow_stats);
    assert(slow_stats.enabled && !slow_stats.active && !slow_stats.closing && slow_stats.calls);
    od2_work_pool_unbind(OD2_WORK_OTA);
    od2_work_pool_statistics(OD2_WORK_OTA,&slow_stats);
    assert(!slow_stats.enabled && !slow_stats.active && !slow_stats.closing && slow_stats.calls);
    hold_ota_mode=true;assert(od2_work_pool_enable(OD2_WORK_OTA));
    /* Rebind resets the diagnostics, including previous maximums and timestamps. */
    od2_work_pool_statistics(OD2_WORK_OTA,&slow_stats);
    assert(slow_stats.enabled && !slow_stats.active && !slow_stats.closing && !slow_stats.calls &&
           !slow_stats.active_started_ms && !slow_stats.last_start_ms && !slow_stats.max_step_us);
    const uint32_t held_start=xTaskGetTickCount();
    pthread_t slow;assert(!pthread_create(&slow,NULL,run_held_ota,NULL));
    pthread_mutex_lock(&gate);while(!slow_entered)pthread_cond_wait(&signal_ready,&gate);pthread_mutex_unlock(&gate);
    od2_work_pool_statistics(OD2_WORK_OTA,&slow_stats);
    assert(slow_stats.enabled && slow_stats.active && !slow_stats.closing && !slow_stats.calls &&
           slow_stats.active_started_ms==held_start);
    od2_work_pool_statistics(OD2_WORK_MESH,&mesh_stats);
    const uint32_t mesh_calls=mesh_stats.calls;
    execute(5,35);assert(scan_count>h && ble_steps>b); /* real P3 callback still parked */
    od2_work_pool_statistics(OD2_WORK_MESH,&mesh_stats);
    assert(mesh_stats.enabled && !mesh_stats.active && mesh_stats.calls==mesh_calls);
    od2_work_pool_statistics(OD2_WORK_OTA,&slow_stats);
    assert(slow_stats.enabled && slow_stats.active && !slow_stats.closing && !slow_stats.calls &&
           slow_stats.active_started_ms==held_start && xTaskGetTickCount()-slow_stats.active_started_ms>=35);
    pthread_mutex_lock(&gate);slow_leave=true;pthread_cond_broadcast(&signal_ready);pthread_mutex_unlock(&gate);
    assert(!pthread_join(slow,NULL));h=scan_count;b=ble_steps;
    od2_work_pool_statistics(OD2_WORK_OTA,&slow_stats);
    assert(slow_stats.enabled && !slow_stats.active && !slow_stats.closing && slow_stats.calls==1 &&
           !slow_stats.active_started_ms && slow_stats.last_start_ms==held_start && slow_stats.max_step_us>=35000 &&
           slow_stats.overruns==1);
    od2_hand_controller_stop();od2_work_pool_unbind(OD2_WORK_DIRECT);
    assert(device_stops==1);execute(5,20);assert(scan_count==h && ble_steps==b);
    assert(od2_hand_controller_start(od2_keypad_device())==OD2_OK);execute(5,30);assert(scan_count>h);
    od2_hand_controller_stop();assert(device_starts==2 && device_stops==2);
    /* Scheduler counters are not target wall-clock latency measurements. */
    assert(kicks && waits>100);
    drain_mode=true;assert(od2_work_pool_enable(OD2_WORK_DIRECT));
    pthread_t worker;assert(!pthread_create(&worker,NULL,run_blocked,NULL));
    pthread_mutex_lock(&gate);while(!entered)pthread_cond_wait(&signal_ready,&gate);pthread_mutex_unlock(&gate);
    od2_work_pool_unbind(OD2_WORK_DIRECT);assert(!pthread_join(worker,NULL) && returns==1 && release_waits>0);
    od2_work_pool_statistics(OD2_WORK_DIRECT,&ds);
    assert(!ds.enabled && !ds.active && !ds.closing && ds.calls==1 && !ds.active_started_ms);
    drain_mode=false;execute(5,10);assert(returns==1);
    assert(od2_work_pool_enable(OD2_WORK_DIRECT));od2_work_pool_unbind(OD2_WORK_DIRECT);
    const osal_worker_t *fast=&od2_task_table[OD2_TASK_FAST].worker;
    const osal_worker_t *slow_row=&od2_task_table[OD2_TASK_BACKGROUND].worker;
    assert(!od2_work_pool_can_stop(slow_row)&&!pool_stop(slow_row)); /* clients still bound */
    assert(od2_work_pool_can_stop(fast));
    admin_stop=true;assert(pool_stop(fast)&&retired==1);admin_stop=false;
    assert(!od2_work_pool_enable(OD2_WORK_DIRECT) && pool_start(fast)&&created==3);
    assert(od2_work_pool_enable(OD2_WORK_DIRECT));od2_work_pool_unbind(OD2_WORK_DIRECT);
    od2_work_pool_unbind(OD2_WORK_OTA);od2_work_pool_unbind(OD2_WORK_MESH);od2_work_pool_unbind(OD2_WORK_PREFS);od2_work_pool_unbind(OD2_WORK_TRAY_STORE);
    assert(od2_work_pool_can_stop(slow_row));admin_stop=true;
    assert(pool_stop(slow_row)&&pool_stop(fast)&&retired==3);admin_stop=false;
    return 0;
}

/* Match the real public OSAL ABI while injecting this test's clock and lock scheduling. */
#include "osal_api.h"
void osal_critical_enter(osal_critical_t *p){while(__atomic_exchange_n(&p->state,1,__ATOMIC_ACQUIRE)){}}
void osal_critical_exit(osal_critical_t *p){__atomic_store_n(&p->state,0,__ATOMIC_RELEASE);}
osal_ticks_t osal_tick_count(void){return xTaskGetTickCount();}
uint32_t osal_ticks_to_ms(osal_ticks_t t){return t;}
osal_ticks_t osal_ticks_from_ms(uint32_t t){return t;}
osal_semaphore_handle_t osal_binary_semaphore_create_static(osal_semaphore_storage_t *s){s->available=false;return s;}
bool osal_semaphore_take(osal_semaphore_handle_t h,osal_ticks_t t){assert(!t);osal_semaphore_storage_t *s=h;bool v=s->available;s->available=false;return v;}
bool osal_semaphore_give(osal_semaphore_handle_t h){osal_semaphore_storage_t *s=h;s->available=true;return true;}
'''
with tempfile.TemporaryDirectory(prefix="od2-dual-pool-") as td:
    d=Path(td)
    for name,content in HEADERS.items():
        p=d/name;p.parent.mkdir(exist_ok=True);p.write_text(content,encoding="utf-8")
    (d/"harness.c").write_text(HARNESS+"\n#define OD2_TEST_REAL_POOLS 1\n"+(COMP.parent/"tools/verification/task_owner_fixture.h").read_text(encoding="utf-8"),encoding="utf-8")
    names=("od2_access_executor.c","od2_keypad_device.c","od2_work_pool.c","od2_hand_controller.c","od2_exchange.c","od2_receipts.c","od2_trace.c","od2_ble_tx.c","desk_ble_frame.c","desk_ble_message.c")
    headers=("osal_api.h","app_ipc_lock.h","od2_work_pool.h","od2_hand_controller.h","od2_exchange.h","od2_contracts.h","od2_ble_host.h",
             "od2_ble_tx.h","desk_ble_message.h","desk_ble_frame.h","od2_desk_service.h","od2_control_task.h",
             "od2_follow_service.h","od2_ble.h","od2_gn1650.h","od2_device_adapters.h")
    cc=shutil.which("gcc") or shutil.which("clang")
    if not cc: raise SystemExit("Install a C11 host compiler")
    args=[cc,"-std=c11","-pthread","-Wall","-Wextra","-Werror","-Wno-unused-const-variable","-Wno-misleading-indentation",
          "-Wno-unused-function","-Wno-unused-variable","-I",str(d)]
    for inc in sorted({locate(n).parent for n in headers}):args+=["-I",str(inc)]
    args += ["-I",str(COMP.parent/"main"),"-I",str(COMP/"application/tasks/src/core"),"-I",str(COMP/"application/tasks/src/io_tasks")]
    for h in ("od2_console.h","od2_m0603_link.h","od2_tof_service.h","osal_worker.h","od2_status.h","od2_persist_jobs.h","od2_access_executor.h"):
        args += ["-I",str(locate(h).parent)]
    exe=d/"fast-hand.exe"
    subprocess.run(args+[str(COMP.parent/"components/application/tasks/src/core/od2_task_table.c"),str(locate("osal_worker.c")),str(locate("od2_task_manager.c"))]+[str(locate(n)) for n in names]+[str(d/"harness.c"),"-o",str(exe)],check=True,timeout=45)
    subprocess.run([str(exe)],check=True,timeout=15)
print("PASS: real dual-pool workers + hand scan + exchange + paced BLE cursor: isolated lanes, wrap, "
      "wake storm, debounced release with full normal queue, no catch-up burst, in-flight owner/age diagnostics, drain/rebind, bound-client stop rejection, real pool exit/join/restart.")
