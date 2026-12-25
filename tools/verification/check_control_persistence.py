"""Run production Control admission/continuations and actual fixed routes, with fake device/NVS I/O."""
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "components"


def locate(filename):
    found = list(SRC.rglob(filename))
    assert len(found) == 1, (filename, found)
    return found[0]


control = locate("od2_control.c").read_text(encoding="utf-8")
functions = ["prv_command_fingerprint", "prv_find_command_history", "prv_record_command_history",
             "desk_motion_ready","is_reserved_gear_command","prv_state_change_mask",
             "is_tracked_desk_command","is_tracked_keyboard_command","is_desk_motion","is_manual_motion",
             "is_follow_command","prepare_gear","finish_effects","after_dispatch","execute_command",
             "service_persistence","service_input"]
parts = []
for name in functions:
    found = re.search(r"^static\s+[\w \t*]+?\s*\b" + name + r"\s*\([^;{}]*\)\s*\{.*?^}",control,re.M|re.S)
    if not found:
        raise RuntimeError(f"Cannot locate real production function {name}")
    parts.append(found.group())
types = []
for tag in ("control_operation", "control_command_history_entry", "control_step"):
    types.append(re.search(r"^typedef struct " + tag + r"\s*\{.*?^}\s*" + tag + r"_t;",control,re.M|re.S).group())

HOST = r"""
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "od2_persist_jobs.h"
#include "od2_app_stored.h"
#include "od2_exchange.h"
#include "freertos/FreeRTOS.h"
#include "types.inc"
#define APP_LOGI(...) ((void)0)
#define APP_LOGW(...) ((void)0)
#define APP_LOGD(...) ((void)0)
enum {CONTROL_COMMAND_HISTORY_SIZE=8, CONTROL_FOLLOW_RESUME_DELAY_MS=2000, CONTROL_TICK_MS=10};
static control_command_history_entry_t s_command_history[CONTROL_COMMAND_HISTORY_SIZE];
static unsigned s_command_history_next;
static struct {bool pending,prewrite,publish,online;od2_command_t command;} persistence_;
static bool s_motion_ready_logged,homing;
static uint32_t s_follow_resume_after_ms;
static control_operation_t s_desk_operation,s_keyboard_operation,s_gear_operation,s_follow_operation;
static od2_app_stored_t s_app_stored;
static uint16_t s_gear_height_mm[OD2_GEAR_COUNT]={640,650,660,670};
static float s_gear_keyboard_mm[OD2_GEAR_COUNT]={1,2,3,4};
static unsigned applied_pressure,ac,fc,dc,notes,last_os,lastid;
static int ackerr,terminal;
static unsigned kinds_dispatched[128];
static bool queued,done;
static esp_err_t store_result;
static od2_persist_request_t job;
static void prv_record_command_history(const od2_command_t*,esp_err_t,uint32_t);
static void publish_result(const od2_command_t*c,esp_err_t e,uint32_t os){
    ++ac;ackerr=e;last_os=os;lastid=c->request_id;prv_record_command_history(c,e,os);}
static void begin_operation(control_operation_t*o,const od2_command_t*c,uint32_t ms){o->active=true;o->request_id=c->request_id;(void)ms;}
static void finish_operation(control_operation_t*o,esp_err_t e,uint32_t os){(void)os;if(o->active){++fc;terminal=e;lastid=o->request_id;o->active=false;}}
static bool od2_desk_service_snapshot(od2_desk_snapshot_t*out){out->online=true;out->height_valid=true;out->height_mm=799;return true;}
static bool od2_keyboard_snapshot(od2_keyboard_snapshot_t*out){out->online=true;out->origin_valid=true;out->position_mm=82.5f;return true;}
static bool od2_keyboard_is_homing(void){return homing;}
static bool od2_pressure_guard_blocks_command(const od2_command_t*c){(void)c;return false;}
static void abandon_follow_after_replacement(od2_command_type_t t){(void)t;}
static void abandon_gear_after_replacement(od2_command_type_t t){(void)t;}
static void refresh_control_snapshot(void){}
static void publish_state_changed(uint32_t n){(void)n;}
static void note_hand_gear_save(uint8_t gear){(void)gear;++notes;}
static void od2_pressure_guard_note_motion(const od2_command_t*c,const od2_desk_snapshot_t*d){(void)c;(void)d;}
static float od2_keyboard_command_max_mm(void){return 225.0f;}
static esp_err_t od2_pressure_guard_prepare_level(uint8_t level,uint16_t*v){if(level!=2)return ESP_ERR_INVALID_ARG;*v=419;return ESP_OK;}
static void od2_pressure_guard_apply_saved_level(uint16_t v){applied_pressure=v;}
static int64_t esp_timer_get_time(void){return 10000;}
static void vTaskDelay(unsigned t){(void)t;}
static esp_err_t dispatch_command(const od2_command_t*c){
    assert((unsigned)c->type<128);++kinds_dispatched[c->type];++dc;return ESP_OK;}
bool od2_persist_jobs_submit(const od2_persist_request_t*r){if(queued)return false;queued=true;job=*r;return true;}
bool od2_persist_jobs_take(od2_persist_request_t*r,esp_err_t*e){if(!queued||!done)return false;*r=job;*e=store_result;queued=false;done=false;return true;}
#include "control.inc"
static void complete(int result){assert(queued);done=true;store_result=result;service_persistence();assert(!persistence_.pending);}
static od2_command_t make(od2_command_type_t t,unsigned id,int v){
    od2_command_t c={.type=t,.source=OD2_SOURCE_HAND_CONTROLLER,.int_value=v,.request_id=id};
    snprintf(c.request_text,sizeof(c.request_text),"s%u",id);return c;
}
int main(void){
    assert(od2_exchange_start());od2_exchange_open(OD2_ENDPOINT_CONTROL,true);persistence_.online=true;
    const od2_command_type_t scalars[]={OD2_CMD_KEYBOARD_SPEED,OD2_CMD_FOLLOW_SAFE_DISTANCE,
      OD2_CMD_FOLLOW_HEIGHT_DELTA,OD2_CMD_DESK_SPEED_LIMIT,OD2_CMD_DESK_RUN_SPEED};
    for(unsigned i=0;i<5;i++){
        od2_command_t c=make(scalars[i],20+i,30+i);
        const unsigned a=ac,f=fc,d=dc;assert(execute_command(&c,true));
        assert(ac==a+1 && dc==d+1 && ackerr==ESP_OK && fc==f && queued && !persistence_.prewrite);
        assert(job.type==c.type && job.value==c.int_value);service_persistence();assert(fc==f);
        int result=i&1 ? -18 : ESP_OK;complete(result);assert(fc==f+1 && terminal==result && dc==d+1 && ac==a+1);
        /* Repeat an associated ID; after durable failure the stored first outcome is not false success. */
        (void)execute_command(&c,true);assert(ac==a+2 && ackerr==result && dc==d+1 && !queued);
    }
    for(unsigned i=0;i<2;i++){
        od2_command_t gear=make(OD2_CMD_DESK_GEAR_SAVE,40+i,2);
        unsigned a=ac,n=notes;const uint16_t h=s_gear_height_mm[1];float pos=s_gear_keyboard_mm[1];
        (void)execute_command(&gear,true);assert(queued && job.heights[1]==799 && job.positions[1]==82.5f);
        service_persistence();assert(s_gear_height_mm[1]==h && s_gear_keyboard_mm[1]==pos && ac==a && notes==n);
        int result=i?ESP_OK:-26;complete(result);
        assert(ac==a+1 && ackerr==result && s_gear_height_mm[1]==(i?799:h) && s_gear_keyboard_mm[1]==(i?82.5f:pos));
        assert(notes==n+i);
        (void)execute_command(&gear,true);assert(!queued && ackerr==result && notes==n+i);
    }
    for(unsigned i=0;i<2;i++){
        od2_command_t pressure=make(OD2_CMD_PRESSURE_LEVEL,50+i,2);
        unsigned a=ac; (void)execute_command(&pressure,true);assert(queued && job.value==419 && ac==a);
        service_persistence();assert(applied_pressure==0 && ac==a);
        int result=i?ESP_OK:-33;complete(result);assert(ac==a+1 && ackerr==result && applied_pressure==(i?419:0));
    }
    /* Physical I/O mocked: prove stop can overtake old queued motion while flash is outstanding;
       old motion is reported canceled but motion admitted later is not suppressed/replayed. */
    od2_command_t saved=make(OD2_CMD_KEYBOARD_SPEED,60,151),old=make(OD2_CMD_DESK_HEIGHT,61,850),
                  stop=make(OD2_CMD_DESK_EMERGENCY_STOP,62,0),later=make(OD2_CMD_DESK_HEIGHT,63,860);
    assert(execute_command(&saved,true)&&queued);
    assert(od2_exchange_command(&old)&&od2_exchange_command(&stop)&&od2_exchange_command(&later));service_input();
    assert(lastid==62 && ackerr==ESP_OK && kinds_dispatched[OD2_CMD_DESK_EMERGENCY_STOP]==1 && !kinds_dispatched[OD2_CMD_DESK_HEIGHT]);
    complete(-81);assert(!kinds_dispatched[OD2_CMD_DESK_HEIGHT]);service_input();
    assert(lastid==61 && last_os==OD2_ERROR_CANCELED_BY_STOP && !kinds_dispatched[OD2_CMD_DESK_HEIGHT]);
    service_input();assert(lastid==63 && ackerr==ESP_OK && kinds_dispatched[OD2_CMD_DESK_HEIGHT]==1);
    return 0;
}
"""
cc=shutil.which("gcc") or shutil.which("clang")
if cc is None:
    raise SystemExit("Host C11 compiler required")
with tempfile.TemporaryDirectory(prefix="od2-control-prefs-") as td:
    t=Path(td); (t/"freertos").mkdir()
    (t/"esp_err.h").write_text("#pragma once\ntypedef int esp_err_t;\n#define ESP_OK 0\n"
                               "#define ESP_ERR_INVALID_STATE 1\n#define ESP_ERR_INVALID_ARG 2\n",encoding="utf-8")
    (t/"freertos/FreeRTOS.h").write_text("#pragma once\n#include <stdint.h>\ntypedef uint32_t TickType_t;\n"
        "typedef int portMUX_TYPE;\n#define portMUX_INITIALIZER_UNLOCKED 0\n#define portENTER_CRITICAL(p) ((void)p)\n"
        "#define portEXIT_CRITICAL(p) ((void)p)\n#define pdMS_TO_TICKS(x) (x)\n#define pdTICKS_TO_MS(x) (x)\n",encoding="utf-8")
    (t/"freertos/task.h").write_text("static inline TickType_t xTaskGetTickCount(void){return 8;}\n",encoding="utf-8")
    (t/"freertos/semphr.h").write_text("typedef unsigned StaticSemaphore_t;typedef unsigned *SemaphoreHandle_t;\n"
        "static inline unsigned*xSemaphoreCreateBinaryStatic(unsigned*p){*p=0;return p;}\n"
        "static inline int xSemaphoreGive(unsigned*p){*p=1;return 1;}\n"
        "static inline int xSemaphoreTake(unsigned*p,TickType_t t){(void)t;unsigned r=*p;*p=0;return r;}",encoding="utf-8")
    (t/"types.inc").write_text("\n".join(types),encoding="utf-8")
    (t/"control.inc").write_text("\n".join(parts),encoding="utf-8")
    (t/"test.c").write_text(HOST,encoding="utf-8")
    incs=[locate(n).parent for n in ("od2_app_stored.h","od2_contracts.h","od2_config_store.h","od2_persist_jobs.h","od2_exchange.h")]
    exe=t/"control.exe"
    subprocess.run([cc,"-std=c11","-Wall","-Wextra","-Werror","-I",str(t)]+
        [a for p in incs for a in ("-I",str(p))]+[str(locate("od2_exchange.c")),str(t/"test.c"),"-lm","-o",str(exe)],
        check=True,timeout=45)
    subprocess.run([str(exe)],check=True,timeout=15)
print("PASS: actual Control continuations, five early ACKs vs two durable effects, failure replay, stop/old/new motion order.")
