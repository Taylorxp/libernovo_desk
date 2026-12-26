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
task = locate("od2_control_task.c").read_text(encoding="utf-8")
gear = locate("od2_gear.c").read_text(encoding="utf-8")
hand = locate("od2_hand_controller.c").read_text(encoding="utf-8")
functions = ["prv_command_fingerprint", "prv_find_command_history", "prv_record_command_history",
             "desk_motion_ready","is_reserved_gear_command","publish_result_value","publish_result","publish_result_only",
             "replay_command_result","publish_operation_outcome","finish_operation","begin_operation",
             "od2_gear_prepare_save","od2_gear_apply_saved","finish_effects","after_dispatch","execute_command",
             "dispatch_command","od2_control_complete_persistence","od2_control_pending","od2_control_process","service_persistence","service_input"]
parts = []
for name in functions:
    found = re.search(r"^(?:static[ \t]+)?(?:inline[ \t]+)?[A-Za-z_]\w*[ \t]+\*?[ \t]*\b" + name + r"\s*\([^;{}]*\)\s*\{.*?^}",task if name in ("service_persistence","service_input") else gear if name.startswith("od2_gear_") else control,re.M|re.S)
    if not found:
        raise RuntimeError(f"Cannot locate real production function {name}")
    parts.append(found.group())
for name in ("publish_command", "publish_simple_command"):
    parts.append(re.search(r"^static void "+name+r"\s*\([^;{}]*\)\s*\{.*?^}",hand,re.M|re.S).group())
types = []
for tag in ("control_step",):
    types.append(re.search(r"^typedef struct " + tag + r"\s*\{.*?^}\s*" + tag + r"_t;",control,re.M|re.S).group())

HOST = r"""
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "od2_persist_jobs.h"
#include "od2_control.h"
#include "od2_app_stored.h"
#include "od2_exchange.h"
#include "od2_status.h"
#include "osal_api.h"
#include "types.inc"
#include "od2_command_history.h"
#include "od2_operation.h"
#include "od2_control_settings.h"
#include "od2_product_limits.h"
#include "od2_command_traits.h"
#include "od2_tof_filter.h"
#define APP_LOGI(...) ((void)0)
#define APP_LOGW(...) ((void)0)
#define APP_LOGD(...) ((void)0)
enum {CONTROL_FOLLOW_RESUME_DELAY_MS=2000, CONTROL_TICK_MS=10};
static od2_command_history_t command_history_;
static od2_control_settings_t settings_;
static bool motion_ready_logged_,homing,maintenance_active_,desk_ready=true;
static od2_command_outcome_t last_command_outcome_;
static uint32_t last_command_os_error_;
static uint32_t follow_resume_after_ms_;
static control_operation_t desk_operation_,keyboard_operation_,gear_operation_,follow_operation_;
static uint16_t gear_height_mm_[OD2_GEAR_COUNT]={640,650,660,670};
static float gear_keyboard_mm_[OD2_GEAR_COUNT]={1,2,3,4};
static unsigned applied_pressure,ac,fc,dc,notes,last_os,lastid,last_ack_id;
static int ackerr,terminal;
static bool terminal_expected;
static od2_command_outcome_t terminal_outcome;
static uint32_t terminal_os;
static unsigned kinds_dispatched[128];
static bool queued,done,deny_submit;
static od2_status_t dispatch_error;
static od2_status_t store_result;
static od2_persist_request_t job;
static bool receive_result(const od2_command_result_t *r){
    ++ac;ackerr=r->error;last_os=r->os_error;lastid=r->request_id;last_ack_id=r->request_id;terminal_expected=r->terminal_expected;
    return true;
}
static bool receive_outcome(const od2_operation_outcome_t*o){
    ++fc;terminal=o->error;terminal_os=o->os_error;terminal_outcome=o->outcome;lastid=o->request_id;return true;
}
static bool od2_desk_service_snapshot(od2_desk_snapshot_t*out){out->online=desk_ready;out->height_valid=true;out->height_mm=799;return true;}
static bool od2_keyboard_snapshot(od2_keyboard_snapshot_t*out){out->online=true;out->origin_valid=true;out->position_mm=82.5f;return true;}
static bool od2_keyboard_is_homing(void){return homing;}
static bool od2_pressure_guard_blocks_command(const od2_command_t*c){(void)c;return false;}
static void abandon_follow_after_replacement(od2_command_type_t t){(void)t;}
static void od2_gear_abandon(od2_command_type_t t){(void)t;}
static void publish_view(void){}
static void publish_state_changed(uint32_t n){(void)n;}
static void note_hand_gear_save(uint8_t gear){(void)gear;++notes;}
static void od2_pressure_guard_note_motion(const od2_command_t*c,const od2_desk_snapshot_t*d){(void)c;(void)d;}
static float od2_keyboard_command_max_mm(void){return 225.0f;}
static od2_status_t od2_pressure_guard_prepare_level(uint8_t level,uint16_t*v){if(level!=2)return OD2_ERR_INVALID_ARG;*v=419;return OD2_OK;}
static void od2_pressure_guard_apply_saved_level(uint16_t v){applied_pressure=v;}
static od2_status_t count_dispatch(od2_command_type_t type){
    assert((unsigned)type<128);++kinds_dispatched[type];++dc;return dispatch_error;}
static od2_status_t od2_desk_service_handle(const od2_command_t*c){return count_dispatch(c->type);}
static od2_status_t od2_keyboard_handle(const od2_command_t*c){return count_dispatch(c->type);}
static od2_status_t execute_follow_command(const od2_command_t*c){return count_dispatch(c->type);}
static od2_status_t od2_follow_service_set_safe_distance(uint8_t v){(void)v;return count_dispatch(OD2_CMD_FOLLOW_SAFE_DISTANCE);}
static od2_status_t od2_follow_service_set_height_delta(uint16_t v){(void)v;return count_dispatch(OD2_CMD_FOLLOW_HEIGHT_DELTA);}
static od2_status_t od2_pressure_guard_calibrate(uint8_t c){return count_dispatch(c?OD2_CMD_PRESSURE_CALIBRATE_B:OD2_CMD_PRESSURE_CALIBRATE_A);}
static od2_status_t od2_gear_start(uint8_t g){(void)g;return count_dispatch(OD2_CMD_DESK_GEAR_RUN);}
static od2_status_t cancel_gear_request(const char*r){(void)r;return count_dispatch(OD2_CMD_DESK_GEAR_CANCEL);}
static od2_status_t dispatch_command(const od2_command_t*c);
bool od2_persist_jobs_submit(const od2_persist_request_t*r){if(queued||deny_submit)return false;queued=true;job=*r;return true;}
bool od2_persist_jobs_take(od2_persist_request_t*r,od2_status_t*e){if(!queued||!done)return false;*r=job;*e=store_result;queued=false;done=false;return true;}
static uint32_t now_ms(void){return (uint32_t)(osal_now_us()/1000);}
static const od2_control_io_t fake_io={.now_ms=now_ms,.persist=od2_persist_jobs_submit,.gear=od2_exchange_gear,.result=receive_result,.outcome=receive_outcome};
static const od2_control_io_t *io_=&fake_io;
#include "control.inc"
static od2_setting_diag_t read_diag(od2_command_type_t type){
    od2_setting_diag_t entries[OD2_SETTING_DIAG_COUNT]={0};
    od2_control_settings_fill_diag(&settings_,entries);
    for(unsigned i=0;i<OD2_SETTING_DIAG_COUNT;i++){
        assert(od2_command_traits(entries[i].type)->scalar==i+1);
        if(entries[i].type==type)return entries[i];}
    assert(0);return entries[0];
}
static void complete(int result){assert(queued);done=true;store_result=result;service_persistence();assert(!od2_control_pending());}
static od2_command_t make(od2_command_type_t t,unsigned id,int v){
    od2_command_t c={.type=t,.source=OD2_SOURCE_HAND_CONTROLLER,.int_value=v,.request_id=id};
    snprintf(c.request_text,sizeof(c.request_text),"s%u",id);return c;
}
static void test_ingress_policy(void){
    /* Actual Hand construction through the real fixed route; no product policy inferred from source. */
    od2_delivery_t delivery;
    publish_simple_command(OD2_CMD_DESK_GEAR_SAVE,2,true);
    assert(od2_exchange_take_command(&delivery,0)&&delivery.command.source==OD2_SOURCE_HAND_CONTROLLER&&
           delivery.command.intent_flags==OD2_INTENT_LOCAL_SAVE_INDICATION);
    od2_command_t local_save=delivery.command;
    publish_simple_command(OD2_CMD_DESK_GEAR_RUN,2,true);
    assert(od2_exchange_take_command(&delivery,0)&&delivery.command.intent_flags==0);
    publish_simple_command(OD2_CMD_DESK_UP,0,true);
    assert(od2_exchange_take_command(&delivery,0)&&delivery.command.intent_flags==0);

    od2_exchange_open(OD2_ENDPOINT_MESH,true);
    od2_mesh_gear_event_t gear_event;
    const od2_command_source_t sources[]={OD2_SOURCE_BLE_MESH,OD2_SOURCE_BLE_MESH,
                                         (od2_command_source_t)77,(od2_command_source_t)77};
    for(unsigned i=0;i<4;i++){
        od2_command_t run=make(OD2_CMD_DESK_GEAR_RUN,230+i,2);
        run.source=sources[i];run.intent_flags=(i&1)?0:OD2_INTENT_SUPPRESS_REBROADCAST;
        unsigned before=dc;
        assert(execute_command(&run,true)&&dc==before+1&&ackerr==OD2_OK);
        assert(od2_exchange_take_gear(&gear_event)==((i&1)!=0));
        if(i&1)assert(gear_event.gear==2);
        finish_operation(&gear_operation_,OD2_OK,OD2_ERROR_NONE);
        /* Transport retry with irrelevant save flag replays, while a changed relevant intent conflicts. */
        od2_command_t same=run;same.request_id=240+i;same.intent_flags|=OD2_INTENT_LOCAL_SAVE_INDICATION;
        assert(!execute_command(&same,true)&&ackerr==OD2_OK&&dc==before+1&&!od2_exchange_take_gear(&gear_event));
        same.request_id=250+i;same.intent_flags^=OD2_INTENT_SUPPRESS_REBROADCAST;
        assert(!execute_command(&same,true)&&last_os==OD2_ERROR_COMMAND_ID_CONFLICT&&dc==before+1&&!od2_exchange_take_gear(&gear_event));
    }

    unsigned n=notes;
    /* Actual Hand-produced command requests a local indication only after durable success. */
    assert(!execute_command(&local_save,true)&&queued&&notes==n);complete(OD2_OK);assert(notes==++n);
    od2_command_t arbitrary=make(OD2_CMD_DESK_GEAR_SAVE,260,2);
    arbitrary.source=(od2_command_source_t)77;arbitrary.intent_flags=OD2_INTENT_LOCAL_SAVE_INDICATION;
    assert(!execute_command(&arbitrary,true)&&queued&&notes==n);complete(OD2_OK);assert(notes==++n);
    od2_command_t same=arbitrary;same.request_id=261;same.intent_flags=0;
    assert(!execute_command(&same,true)&&last_os==OD2_ERROR_COMMAND_ID_CONFLICT&&!queued&&notes==n);
    /* HAND source without the explicit intent does not implicitly flash a local display. */
    od2_command_t no_hint=make(OD2_CMD_DESK_GEAR_SAVE,262,2);
    assert(no_hint.source==OD2_SOURCE_HAND_CONTROLLER);
    assert(!execute_command(&no_hint,true)&&queued&&notes==n);complete(OD2_OK);assert(notes==n);
    od2_exchange_open(OD2_ENDPOINT_MESH,false);
}
static void test_history(void){
    od2_command_history_t h={0};
    od2_command_t c=make(OD2_CMD_KEYBOARD_POSITION,999,10);
    od2_command_history_record(&h,&c,OD2_OK,0);od2_command_history_expect(&h,&c,true);
    od2_command_history_record(&h,&c,OD2_ERR_INVALID_STATE,OD2_ERROR_BUSY);
    for(unsigned i=0;i<30;i++){od2_command_t n=make(OD2_CMD_DESK_SPEED_LIMIT,1000+i,i);
        od2_command_history_record(&h,&n,OD2_OK,0);}
    control_command_history_entry_t *e=od2_command_history_find(&h,&c);assert(e&&e->awaiting_terminal);
    od2_operation_outcome_t outcome={.request_id=999,.source=c.source,.command_type=c.type,.outcome=OD2_COMMAND_OUTCOME_CANCELED_BY_STOP};
    strcpy(outcome.action_id,c.request_text);od2_command_history_finish(&h,&outcome);
    assert(!e->awaiting_terminal&&e->terminal_valid&&e->terminal.outcome==OD2_COMMAND_OUTCOME_CANCELED_BY_STOP);
    assert(e->error==OD2_OK&&e->os_error==0);
    outcome.outcome=OD2_COMMAND_OUTCOME_FAULTED;outcome.error=OD2_FAIL;
    od2_command_history_expect(&h,&c,true);od2_command_history_finish(&h,&outcome);
    assert(!e->awaiting_terminal&&e->terminal.outcome==OD2_COMMAND_OUTCOME_CANCELED_BY_STOP);
    od2_command_t rejected=make(OD2_CMD_KEYBOARD_POSITION,998,10);
    od2_command_history_record(&h,&rejected,OD2_ERR_INVALID_STATE,OD2_ERROR_BUSY);
    outcome.request_id=rejected.request_id;strcpy(outcome.action_id,rejected.request_text);
    od2_command_history_finish(&h,&outcome);
    e=od2_command_history_find(&h,&rejected);assert(e&&!e->terminal_valid&&e->error==OD2_ERR_INVALID_STATE);
}
static bool sample_tof(od2_tof_filter_t *f, const od2_tof_status_t *s, float *mm, bool *close, uint32_t now){
    od2_distance_sample_t out={0};
    od2_tof_filter_input_t in={.slots=s?s->slots:NULL,.slot_count=s?s->slot_count:0,.now_ms=now};
    bool ok=od2_tof_filter_sample(f,&in,&out);if(ok){*mm=out.distance_mm;*close=out.too_close;}return ok;
}
static void test_tof(void){
    od2_tof_filter_t f={0};od2_tof_status_t status={.slot_count=1};
    od2_tof_slot_t *slot=&status.slots[0];
    *slot=(od2_tof_slot_t){.sample_present=true,.ready=true,.distance_valid=true,.distance_mm=100,.sampled_ms=100};
    float mm=0;bool close=false;
    assert(!sample_tof(&f,&status,&mm,&close,100));
    assert(!sample_tof(&f,&status,&mm,&close,120)&&f.count==1);
    slot->sampled_ms=130;slot->distance_mm=80;
    assert(!sample_tof(&f,&status,&mm,&close,130));
    slot->sampled_ms=150;slot->distance_mm=90;
    assert(sample_tof(&f,&status,&mm,&close,150)&&mm==90&&!close);
    slot->too_close=true;assert(sample_tof(&f,&status,&mm,&close,160)&&mm==0&&close&&f.count==0);
    slot->too_close=false;assert(!sample_tof(&f,&status,&mm,&close,400)&&f.count==0);
    slot->sampled_ms=UINT32_MAX-10;assert(!sample_tof(&f,&status,&mm,&close,9)&&f.count==1);
    assert(!sample_tof(&f,NULL,&mm,&close,10)&&f.count==0);
}
int main(void){
    test_history();test_tof();
    const od2_control_config_t boot={.keyboard_speed_rpm=40,.desk_speed_limit=7,.desk_speed_limit_valid=true};
    od2_control_settings_init(&settings_,&boot,od2_persist_jobs_submit);
    od2_control_snapshot_t baseline={0};od2_control_settings_fill(&settings_,&baseline);
    assert(baseline.keyboard_speed_rpm==40 && baseline.desk_speed_limit_valid && !baseline.desk_run_speed_valid);
    od2_setting_diag_t restored_diag=read_diag(OD2_CMD_KEYBOARD_SPEED);
    assert(restored_diag.restart_baseline_known&&restored_diag.restart_value==40&&!restored_diag.applied_known&&!restored_diag.saved_this_boot&&!restored_diag.save_attempted);
    assert(!read_diag(OD2_CMD_DESK_RUN_SPEED).restart_baseline_known);
    /* Restored value alone is not an accepted device state; it must dispatch. */
    od2_command_t restored=make(OD2_CMD_KEYBOARD_SPEED,10,40);
    assert(od2_control_settings_plan(&settings_,&restored)==OD2_SETTING_APPLY);
    od2_control_settings_applied(&settings_,restored.type,40);
    assert(od2_control_settings_plan(&settings_,&restored)==OD2_SETTING_CURRENT);
    assert(od2_command_traits((od2_command_type_t)999)->owner==OD2_OWNER_UNSUPPORTED);
    assert(od2_command_traits(OD2_CMD_DESK_STOP)->operation==OD2_OPERATION_DESK);
    assert(!(od2_command_traits(OD2_CMD_DESK_STOP)->flags&OD2_TRAIT_DESK_READY));
    assert(od2_command_traits(OD2_CMD_FOLLOW_SET)->operation==OD2_OPERATION_FOLLOW);
    assert(od2_command_traits(OD2_CMD_PRESSURE_LEVEL)->flags&OD2_TRAIT_PREWRITE);
    assert(od2_command_traits(OD2_CMD_KEYBOARD_STALL_LEVEL)->owner==OD2_OWNER_TRAY);
    /* During homing only cancellation/query, never new movement, may pass the gate. */
    homing=true;
    od2_command_t blocked=make(OD2_CMD_DESK_HEIGHT,101,800);
    assert(!execute_command(&blocked,true)&&last_os==OD2_ERROR_HOMING_IN_PROGRESS);
    od2_command_t urgent_home=make(OD2_CMD_KEYBOARD_EMERGENCY_STOP,102,0);
    assert(execute_command(&urgent_home,true)&&kinds_dispatched[OD2_CMD_KEYBOARD_EMERGENCY_STOP]==1);
    homing=false;
    maintenance_active_=true;
    blocked=make(OD2_CMD_DESK_HEIGHT,103,800);
    assert(!execute_command(&blocked,true)&&last_os==OD2_ERROR_BUSY);
    urgent_home=make(OD2_CMD_KEYBOARD_EMERGENCY_STOP,104,0);
    assert(execute_command(&urgent_home,true)&&kinds_dispatched[OD2_CMD_KEYBOARD_EMERGENCY_STOP]==2);
    maintenance_active_=false;
    /* Readiness gate is for new movement, not a directional release. This is a semantic
       gate test with a mock device accepting release, not proof of physical stop. */
    desk_ready=false;
    od2_command_t press=make(OD2_CMD_DESK_UP,105,0);press.bool_value=true;
    assert(!execute_command(&press,true)&&last_os==OD2_ERROR_BUSY&&!kinds_dispatched[OD2_CMD_DESK_UP]);
    od2_command_t release=make(OD2_CMD_DESK_UP,106,0);release.bool_value=false;
    assert(execute_command(&release,true)&&kinds_dispatched[OD2_CMD_DESK_UP]==1&&ackerr==OD2_OK);
    finish_operation(&desk_operation_,OD2_OK,OD2_ERROR_NONE);desk_ready=true;
    osal_delay_ticks(osal_ticks_from_ms(10));
    assert(od2_exchange_start());od2_exchange_open(OD2_ENDPOINT_CONTROL,true);od2_control_settings_online(&settings_,true);
    const od2_command_type_t scalars[]={OD2_CMD_KEYBOARD_SPEED,OD2_CMD_FOLLOW_SAFE_DISTANCE,
      OD2_CMD_FOLLOW_HEIGHT_DELTA,OD2_CMD_DESK_SPEED_LIMIT,OD2_CMD_DESK_RUN_SPEED};
    for(unsigned i=0;i<5;i++){
        od2_command_t c=make(scalars[i],20+i,30+i);
        const unsigned a=ac,f=fc,d=dc;assert(execute_command(&c,true));
        assert(ac==a+1 && dc==d+1 && ackerr==OD2_OK && terminal_expected && last_command_outcome_==OD2_COMMAND_OUTCOME_NONE && fc==f && queued && od2_control_pending());
        const od2_scalar_value_t *v=&settings_.scalars[od2_command_traits(c.type)->scalar-1U];
        assert(v->requested==c.int_value && v->applied_valid && v->applied==c.int_value);
        od2_setting_diag_t diag=read_diag(c.type);
        assert(diag.requested==c.int_value && diag.applied_known && diag.applied==c.int_value && diag.pending && diag.dirty && !diag.save_attempted && !diag.saved_this_boot);
        assert(v->durable!=v->applied || !v->durable_valid);
        od2_persist_request_t mismatch=job; ++mismatch.value;
        od2_control_complete_persistence(&mismatch,OD2_OK);
        assert(queued && od2_control_pending() && fc==f);
        assert(job.type==c.type && job.value==c.int_value);service_persistence();assert(fc==f);
        /* A different transport token on an active action gets the original acceptance, not
           a second terminal reservation. The original token receives its eventual outcome. */
        od2_command_t same=c;same.request_id=180+i;
        assert(!execute_command(&same,true)&&ac==a+2&&ackerr==OD2_OK&&!terminal_expected&&fc==f&&queued);
        int result=i&1 ? -18 : OD2_OK;complete(result);
        assert(fc==f+1 && terminal==result && lastid==c.request_id && dc==d+1 && ac==a+2);
        assert(terminal_outcome==(result==OD2_OK?OD2_COMMAND_OUTCOME_COMPLETED:OD2_COMMAND_OUTCOME_FAULTED));
        /* A completed action always replays the original successful acceptance and the exact terminal. */
        same.request_id=190+i;
        assert(!execute_command(&same,true)&&ac==a+3&&ackerr==OD2_OK&&terminal_expected&&dc==d+1&&!queued);
        assert(fc==f+2&&terminal==result&&lastid==same.request_id&&last_ack_id==same.request_id&&terminal_os==OD2_ERROR_NONE);
        assert(v->durable_valid==(result==OD2_OK));
        diag=read_diag(c.type);
        assert(diag.save_attempted&&diag.save_error==result&&!diag.pending&&diag.dirty==(result!=OD2_OK));
        assert(diag.restart_baseline_known==(result==OD2_OK)&&diag.saved_this_boot==(result==OD2_OK));
        /* A genuinely new action ID must retry a failed durable write of the same applied value,
           without repeating the device operation. A successful prior write remains idempotent. */
        od2_command_t newer=make(c.type,70+i,c.int_value);
        assert(!execute_command(&newer,true) && ac==a+4 && ackerr==OD2_OK && dc==d+1);
        if(result!=OD2_OK){assert(queued && terminal_expected && od2_control_pending() && job.value==newer.int_value);
            complete(OD2_OK); assert(fc==f+3 && terminal==OD2_OK);}
        else assert(!queued && !terminal_expected && fc==f+2);
        assert(v->durable_valid && v->durable==v->applied);
        diag=read_diag(c.type);
        assert(diag.save_attempted&&diag.save_error==OD2_OK&&!diag.pending&&!diag.dirty&&diag.saved_this_boot&&diag.restart_value==c.int_value);
    }
    /* A user speed rejected by the domain does not supersede startup restore; real acceptance
       does, even if the following persistence submission fails. */
    od2_control_settings_restore_begin(&settings_,now_ms(),dispatch_command);
    assert(settings_.tray_restore.state==OD2_TRAY_RESTORE_PENDING);
    od2_command_t user_reject=make(OD2_CMD_KEYBOARD_SPEED,79,126);
    dispatch_error=OD2_ERR_INVALID_STATE;
    assert(!execute_command(&user_reject,true)&&settings_.tray_restore.state==OD2_TRAY_RESTORE_PENDING&&!queued);
    dispatch_error=OD2_OK;
    /* Failed submit is not a durable success; a new action can retry without reapplying. */
    od2_command_t refused=make(OD2_CMD_KEYBOARD_SPEED,80,127),retry=make(refused.type,81,127);
    unsigned calls=dc;
    deny_submit=true;assert(execute_command(&refused,true)&&!queued&&terminal==OD2_ERR_INVALID_STATE&&ackerr==OD2_OK);
    assert(settings_.tray_restore.state==OD2_TRAY_RESTORE_SUPERSEDED);
    od2_command_t repeat=refused;repeat.request_id=200;
    unsigned outcomes=fc;assert(!execute_command(&repeat,true)&&!queued&&ackerr==OD2_OK&&terminal_expected&&fc==outcomes+1&&terminal==OD2_ERR_INVALID_STATE&&lastid==repeat.request_id);
    od2_setting_diag_t diag=read_diag(refused.type);
    assert(diag.dirty && !diag.pending && diag.save_attempted && diag.save_error==OD2_ERR_INVALID_STATE);
    assert(diag.restart_baseline_known && diag.saved_this_boot && diag.restart_value!=diag.applied); /* previous save still known */
    deny_submit=false;assert(!execute_command(&retry,true)&&queued&&dc==calls+1);
    complete(OD2_OK);assert(terminal==OD2_OK);
    /* Rejecting the domain API must not update the runtime value or submit persistence. */
    od2_command_t reject=make(OD2_CMD_KEYBOARD_SPEED,82,128);
    dispatch_error=OD2_ERR_INVALID_ARG;assert(!execute_command(&reject,true)&&!queued&&ackerr==OD2_ERR_INVALID_ARG);
    assert(settings_.scalars[OD2_SCALAR_TRAY_SPEED-1U].applied==127);
    diag=read_diag(reject.type);assert(diag.requested==128&&diag.applied==127&&diag.restart_value==127&&!diag.dirty);
    dispatch_error=OD2_OK;
    od2_command_t again=make(reject.type,83,128);
    assert(execute_command(&again,true)&&queued);complete(OD2_OK);
    for(unsigned i=0;i<2;i++){
        od2_command_t gear=make(OD2_CMD_DESK_GEAR_SAVE,40+i,2);
        gear.intent_flags=OD2_INTENT_LOCAL_SAVE_INDICATION;
        unsigned a=ac,n=notes,f=fc;const uint16_t h=gear_height_mm_[1];float pos=gear_keyboard_mm_[1];
        (void)execute_command(&gear,true);assert(queued && job.heights[1]==799 && job.positions[1]==82.5f);
        service_persistence();assert(gear_height_mm_[1]==h && gear_keyboard_mm_[1]==pos && ac==a && notes==n);
        int result=i?OD2_OK:-26;complete(result);
        assert(ac==a+1 && ackerr==result && gear_height_mm_[1]==(i?799:h) && gear_keyboard_mm_[1]==(i?82.5f:pos));
        assert(notes==n+i && fc==f+i && terminal_expected==(i!=0U));
        od2_command_t same=gear;same.request_id=210+i;
        (void)execute_command(&same,true);assert(!queued && ackerr==result && notes==n+i);
        assert(fc==f+2*i && terminal_expected==(i!=0U));
    }
    for(unsigned i=0;i<2;i++){
        od2_command_t pressure=make(OD2_CMD_PRESSURE_LEVEL,50+i,2);
        unsigned a=ac,f=fc; (void)execute_command(&pressure,true);assert(queued && job.value==419 && ac==a);
        service_persistence();assert(applied_pressure==0 && ac==a);
        int result=i?OD2_OK:-33;complete(result);assert(ac==a+1 && ackerr==result && applied_pressure==(i?419:0));
        assert(fc==f+i && terminal_expected==(i!=0U));od2_command_t same=pressure;same.request_id=220+i;
        assert(!execute_command(&same,true)&&!queued&&ackerr==result&&terminal_expected==(i!=0U)&&fc==f+2*i);
    }
    assert(sizeof(od2_command_t)==96U); /* policy fits the existing padding, no queue growth */
    test_ingress_policy();
    /* Physical I/O mocked: prove stop can overtake old queued motion while flash is outstanding;
       old motion is reported canceled but motion admitted later is not suppressed/replayed. */
    od2_command_t saved=make(OD2_CMD_KEYBOARD_SPEED,60,151),old=make(OD2_CMD_DESK_HEIGHT,61,850),
                  stop=make(OD2_CMD_DESK_EMERGENCY_STOP,62,0),later=make(OD2_CMD_DESK_HEIGHT,63,860);
    assert(execute_command(&saved,true)&&queued);
    assert(od2_exchange_command(&old)&&od2_exchange_command(&stop)&&od2_exchange_command(&later));service_input(CONTROL_TICK_MS);
    assert(lastid==62 && ackerr==OD2_OK && kinds_dispatched[OD2_CMD_DESK_EMERGENCY_STOP]==1 && !kinds_dispatched[OD2_CMD_DESK_HEIGHT]);
    complete(-81);assert(!kinds_dispatched[OD2_CMD_DESK_HEIGHT]);service_input(CONTROL_TICK_MS);
    assert(lastid==61 && last_os==OD2_ERROR_CANCELED_BY_STOP && !kinds_dispatched[OD2_CMD_DESK_HEIGHT]);
    service_input(CONTROL_TICK_MS);assert(last_ack_id==63 && ackerr==OD2_OK && kinds_dispatched[OD2_CMD_DESK_HEIGHT]==1);
    return 0;
}
"""
cc=shutil.which("gcc") or shutil.which("clang")
if cc is None:
    raise SystemExit("Host C11 compiler required")
with tempfile.TemporaryDirectory(prefix="od2-control-prefs-") as td:
    t=Path(td)
    (t/"types.inc").write_text("\n".join(types),encoding="utf-8")
    (t/"control.inc").write_text("\n".join(parts),encoding="utf-8")
    (t/"test.c").write_text(HOST,encoding="utf-8")
    incs=[locate(n).parent for n in ("od2_control.h","od2_command_history.h","od2_tof_filter.h","od2_follow_service.h","od2_app_stored.h","od2_contracts.h","od2_config_store.h","od2_persist_jobs.h","od2_exchange.h","osal_api.h","app_ipc_lock.h")]
    exe=t/"control.exe"
    subprocess.run([cc,"-std=c11","-Wall","-Wextra","-Werror","-I",str(t)]+
        [a for p in incs for a in ("-I",str(p))]+[str(locate("osal_freertos.c")),str(locate("osal_od2.c")),str(locate("od2_exchange.c")),str(locate("od2_receipts.c")),str(locate("od2_trace.c")),str(locate("od2_command_history.c")),str(locate("od2_operation.c")),str(locate("od2_command_traits.c")),str(locate("od2_control_settings.c")),str(locate("od2_tof_filter.c")),str(t/"test.c"),"-lm","-o",str(exe)],
        check=True,timeout=45)
    subprocess.run([str(exe)],check=True,timeout=15)
# Every public enumerator must have an explicit Core ownership row (even unsupported commands).
enum_text=locate("od2_command_contract.h").read_text(encoding="utf-8").split("typedef enum od2_command_type {",1)[1].split("} od2_command_type_t;",1)[0]
types=set(re.findall(r"^\s*(OD2_CMD_[A-Z0-9_]+)\b", enum_text,re.M))
mapped=set(re.findall(r"^\s*\[(OD2_CMD_[A-Z0-9_]+)\]\s*=",locate("od2_command_traits.c").read_text(encoding="utf-8"),re.M))
assert types==mapped,(types-mapped,mapped-types)
print("PASS: exhaustive explicit Core command ownership; five early ACKs vs durable outcomes; new-ID save retry, actual immutable acceptance + terminal replay, active-duplicate no extra terminal, prewrite rejection, directional release, transport-independent gear policy, policy fingerprint conflict and stop/old/new motion order.")
