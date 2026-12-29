"""Run production Control admission/continuations and actual fixed routes, with fake device/NVS I/O."""
from pathlib import Path
from state_fixtures import read_fixture_source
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


control = read_fixture_source(locate("app_control.c"))
task = read_fixture_source(locate("app_control_task.c"))
gear = read_fixture_source(locate("gear.c"))
hand = read_fixture_source(locate("hand_controller.c"))
functions = ["prv_command_fingerprint", "prv_find_command_history", "prv_record_command_history",
             "desk_motion_ready","is_reserved_gear_command","publish_result_value","publish_result","publish_result_only",
             "replay_command_result","publish_operation_outcome","finish_operation","begin_operation",
             "gear_prepare_save","gear_apply_saved","finish_effects","after_dispatch","admit_keyboard_ready","admit_history_check","admit_command","handle_non_dispatch_decision","execute_command",
             "dispatch_command","app_control_complete_persistence","app_control_pending","app_control_process","service_persistence","service_input"]
parts = []
for name in functions:
    found = re.search(r"^(?:static[ \t]+)?(?:inline[ \t]+)?[A-Za-z_]\w*[ \t]+\*?[ \t]*\b" + name + r"\s*\([^;{}]*\)\s*\{.*?^}",task if name in ("service_persistence","service_input") else gear if name.startswith("gear_") else control,re.M|re.S)
    if not found:
        raise RuntimeError(f"Cannot locate real production function {name}")
    parts.append(found.group())
parts.insert(0, re.search(r"^typedef struct control_admission\s*\{.*?^}\s*control_admission_t;", control, re.M|re.S).group())
for name in ("publish_simple_command",):
    parts.append(re.search(r"^static void "+name+r"\s*\([^;{}]*\)\s*\{.*?^}",hand,re.M|re.S).group())
types = []
for tag in ("control_step",):
    types.append(re.search(r"^typedef struct " + tag + r"\s*\{.*?^}\s*" + tag + r"_t;",control,re.M|re.S).group())

HOST = r"""
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "app_persist_jobs.h"
#include "app_control.h"
#include "app_stored.h"
#include "app_exchange.h"
#include "app_status.h"
#include "osal_api.h"
#include "types.inc"
#include "command_history.h"
#include "operation.h"
#include "app_control_settings.h"
#include "app_product_limits.h"
#include "command_traits.h"
#include "tof_filter.h"
#define APP_LOGI(...) ((void)0)
#define APP_LOGW(...) ((void)0)
#define APP_LOGD(...) ((void)0)
enum {CONTROL_FOLLOW_RESUME_DELAY_MS=2000, CONTROL_TICK_MS=10};
static command_history_t command_history_;
static app_control_settings_t settings_;
static bool motion_ready_logged_,homing,maintenance_active_,desk_ready=true;
static app_command_outcome_t last_command_outcome_;
static uint32_t last_command_os_error_;
static uint32_t follow_resume_after_ms_;
static control_operation_t desk_operation_,keyboard_operation_,gear_operation_,follow_operation_;
static uint16_t gear_height_mm_[APP_GEAR_COUNT]={640,650,660,670};
static float gear_keyboard_mm_[APP_GEAR_COUNT]={1,2,3,4};
static unsigned applied_pressure,ac,fc,dc,notes,last_os,lastid,last_ack_id;
static int ackerr,terminal;
static bool terminal_expected;
static app_command_outcome_t terminal_outcome;
static uint32_t terminal_os;
static unsigned kinds_dispatched[128];
static bool queued,done,deny_submit;
static app_status_t dispatch_error;
static app_status_t store_result;
static app_persist_request_t job;
static bool receive_result(const app_command_result_t *r){
    ++ac;ackerr=r->error;last_os=r->os_error;lastid=r->request_id;last_ack_id=r->request_id;terminal_expected=r->terminal_expected;
    return true;
}
static bool receive_outcome(const operation_outcome_t*o){
    ++fc;terminal=o->error;terminal_os=o->os_error;terminal_outcome=o->outcome;lastid=o->request_id;return true;
}
static bool desk_service_snapshot(desk_snapshot_t*out){out->online=desk_ready;out->height_valid=true;out->height_mm=799;return true;}
static bool keyboard_service_snapshot(keyboard_service_snapshot_t*out){out->online=true;out->origin_valid=true;out->position_mm=82.5f;return true;}
static bool keyboard_service_is_homing(void){return homing;}
static bool pressure_guard_blocks_command(const app_command_t*c){(void)c;return false;}
static void abandon_follow_after_replacement(app_command_type_t t){(void)t;}
static void gear_abandon(app_command_type_t t){(void)t;}
static void publish_view(void){}
static void publish_state_changed(uint32_t n){(void)n;}
static void note_hand_gear_save(uint8_t gear){(void)gear;++notes;}
static void pressure_guard_note_motion(const app_command_t*c,const desk_snapshot_t*d){(void)c;(void)d;}
static float keyboard_service_command_max_mm(void){return 225.0f;}
static app_status_t pressure_guard_prepare_level(uint8_t level,uint16_t*v){if(level!=2)return APP_ERR_INVALID_ARG;*v=419;return APP_OK;}
static void pressure_guard_apply_saved_level(uint16_t v){applied_pressure=v;}
static app_status_t count_dispatch(app_command_type_t type){
    assert((unsigned)type<128);++kinds_dispatched[type];++dc;return dispatch_error;}
static app_status_t desk_service_handle(const app_command_t*c){return count_dispatch(c->type);}
static app_status_t keyboard_service_handle(const app_command_t*c){return count_dispatch(c->type);}
static app_status_t execute_follow_command(const app_command_t*c){return count_dispatch(c->type);}
static app_status_t follow_service_set_safe_distance(uint8_t v){(void)v;return count_dispatch(APP_CMD_FOLLOW_SAFE_DISTANCE);}
static app_status_t follow_service_set_height_delta(uint16_t v){(void)v;return count_dispatch(APP_CMD_FOLLOW_HEIGHT_DELTA);}
static app_status_t pressure_guard_calibrate(uint8_t c){return count_dispatch(c?APP_CMD_PRESSURE_CALIBRATE_B:APP_CMD_PRESSURE_CALIBRATE_A);}
static app_status_t gear_start(uint8_t g){(void)g;return count_dispatch(APP_CMD_DESK_GEAR_RUN);}
static app_status_t cancel_gear_request(const char*r){(void)r;return count_dispatch(APP_CMD_DESK_GEAR_CANCEL);}
static app_status_t dispatch_command(const app_command_t*c);
bool app_persist_jobs_submit(const app_persist_request_t*r){if(queued||deny_submit)return false;queued=true;job=*r;return true;}
bool app_persist_jobs_take(app_persist_request_t*r,app_status_t*e){if(!queued||!done)return false;*r=job;*e=store_result;queued=false;done=false;return true;}
static uint32_t now_ms(void){return (uint32_t)(osal_now_us()/1000);}
static const app_control_io_t fake_io={.now_ms=now_ms,.persist=app_persist_jobs_submit,.gear=app_exchange_gear,.result=receive_result,.outcome=receive_outcome};
static const app_control_io_t *io_=&fake_io;
#include "control.inc"
static app_setting_diag_t read_diag(app_command_type_t type){
    app_setting_diag_t entries[APP_SETTING_DIAG_COUNT]={0};
    app_control_settings_fill_diag(&settings_,entries);
    for(unsigned i=0;i<APP_SETTING_DIAG_COUNT;i++){
        assert(command_traits(entries[i].type)->scalar==i+1);
        if(entries[i].type==type)return entries[i];}
    assert(0);return entries[0];
}
static void complete(int result){assert(queued);done=true;store_result=result;service_persistence();assert(!app_control_pending());}
static app_command_t make(app_command_type_t t,unsigned id,int v){
    app_command_t c={.type=t,.source=APP_SOURCE_HAND_CONTROLLER,.int_value=v,.request_id=id};
    snprintf(c.request_text,sizeof(c.request_text),"s%u",id);return c;
}
static void test_ingress_policy(void){
    /* Actual Hand construction through the real fixed route; no product policy inferred from source. */
    app_delivery_t delivery;bool urgent=false;
    publish_simple_command(APP_CMD_DESK_GEAR_SAVE,2,true);
    assert(app_exchange_take_priority(&delivery,0,&urgent)&&!urgent&&delivery.command.source==APP_SOURCE_HAND_CONTROLLER&&
           delivery.command.intent_flags==APP_INTENT_LOCAL_SAVE_INDICATION);
    app_command_t local_save=delivery.command;
    publish_simple_command(APP_CMD_DESK_GEAR_RUN,2,true);
    assert(app_exchange_take_priority(&delivery,0,&urgent)&&!urgent&&delivery.command.intent_flags==0);
    publish_simple_command(APP_CMD_DESK_UP,0,true);
    assert(app_exchange_take_priority(&delivery,0,&urgent)&&!urgent&&delivery.command.intent_flags==0);

    app_exchange_open(APP_ENDPOINT_MESH,true);
    app_mesh_gear_event_t gear_event;
    const app_command_source_t sources[]={APP_SOURCE_BLE_MESH,APP_SOURCE_BLE_MESH,
                                         (app_command_source_t)77,(app_command_source_t)77};
    for(unsigned i=0;i<4;i++){
        app_command_t run=make(APP_CMD_DESK_GEAR_RUN,230+i,2);
        run.source=sources[i];run.intent_flags=(i&1)?0:APP_INTENT_SUPPRESS_REBROADCAST;
        unsigned before=dc;
        assert(execute_command(&run,true)&&dc==before+1&&ackerr==APP_OK);
        assert(app_exchange_take_gear(&gear_event)==((i&1)!=0));
        if(i&1)assert(gear_event.gear==2);
        finish_operation(&gear_operation_,APP_OK,APP_ERROR_NONE);
        /* Transport retry with irrelevant save flag replays, while a changed relevant intent conflicts. */
        app_command_t same=run;same.request_id=240+i;same.intent_flags|=APP_INTENT_LOCAL_SAVE_INDICATION;
        assert(!execute_command(&same,true)&&ackerr==APP_OK&&dc==before+1&&!app_exchange_take_gear(&gear_event));
        same.request_id=250+i;same.intent_flags^=APP_INTENT_SUPPRESS_REBROADCAST;
        assert(!execute_command(&same,true)&&last_os==APP_ERROR_COMMAND_ID_CONFLICT&&dc==before+1&&!app_exchange_take_gear(&gear_event));
    }

    unsigned n=notes;
    /* Actual Hand-produced command requests a local indication only after durable success. */
    assert(!execute_command(&local_save,true)&&queued&&notes==n);complete(APP_OK);assert(notes==++n);
    app_command_t arbitrary=make(APP_CMD_DESK_GEAR_SAVE,260,2);
    arbitrary.source=(app_command_source_t)77;arbitrary.intent_flags=APP_INTENT_LOCAL_SAVE_INDICATION;
    assert(!execute_command(&arbitrary,true)&&queued&&notes==n);complete(APP_OK);assert(notes==++n);
    app_command_t same=arbitrary;same.request_id=261;same.intent_flags=0;
    assert(!execute_command(&same,true)&&last_os==APP_ERROR_COMMAND_ID_CONFLICT&&!queued&&notes==n);
    /* HAND source without the explicit intent does not implicitly flash a local display. */
    app_command_t no_hint=make(APP_CMD_DESK_GEAR_SAVE,262,2);
    assert(no_hint.source==APP_SOURCE_HAND_CONTROLLER);
    assert(!execute_command(&no_hint,true)&&queued&&notes==n);complete(APP_OK);assert(notes==n);
    app_exchange_open(APP_ENDPOINT_MESH,false);
}
static void test_history(void){
    command_history_t h={0};
    app_command_t c=make(APP_CMD_KEYBOARD_POSITION,999,10);
    command_history_record(&h,&c,APP_OK,0);command_history_expect(&h,&c,true);
    command_history_record(&h,&c,APP_ERR_INVALID_STATE,APP_ERROR_BUSY);
    for(unsigned i=0;i<30;i++){app_command_t n=make(APP_CMD_DESK_SPEED_LIMIT,1000+i,i);
        command_history_record(&h,&n,APP_OK,0);}
    control_command_history_entry_t *e=command_history_find(&h,&c);assert(e&&e->awaiting_terminal);
    operation_outcome_t outcome={.request_id=999,.source=c.source,.command_type=c.type,.outcome=APP_COMMAND_OUTCOME_CANCELED_BY_STOP};
    strcpy(outcome.action_id,c.request_text);command_history_finish(&h,&outcome);
    assert(!e->awaiting_terminal&&e->terminal_valid&&e->terminal.outcome==APP_COMMAND_OUTCOME_CANCELED_BY_STOP);
    assert(e->error==APP_OK&&e->os_error==0);
    outcome.outcome=APP_COMMAND_OUTCOME_FAULTED;outcome.error=APP_FAIL;
    command_history_expect(&h,&c,true);command_history_finish(&h,&outcome);
    assert(!e->awaiting_terminal&&e->terminal.outcome==APP_COMMAND_OUTCOME_CANCELED_BY_STOP);
    app_command_t rejected=make(APP_CMD_KEYBOARD_POSITION,998,10);
    command_history_record(&h,&rejected,APP_ERR_INVALID_STATE,APP_ERROR_BUSY);
    outcome.request_id=rejected.request_id;strcpy(outcome.action_id,rejected.request_text);
    command_history_finish(&h,&outcome);
    e=command_history_find(&h,&rejected);assert(e&&!e->terminal_valid&&e->error==APP_ERR_INVALID_STATE);
}
static bool sample_tof(tof_filter_t *f, const tof_status_t *s, float *mm, bool *close, uint32_t now){
    app_distance_sample_t out={0};
    tof_filter_input_t in={.slots=s?s->slots:NULL,.slot_count=s?s->slot_count:0,.now_ms=now};
    bool ok=tof_filter_sample(f,&in,&out);if(ok){*mm=out.distance_mm;*close=out.too_close;}return ok;
}
static void test_tof(void){
    tof_filter_t f={0};tof_status_t status={.slot_count=1};
    tof_slot_t *slot=&status.slots[0];
    *slot=(tof_slot_t){.sample_present=true,.ready=true,.distance_valid=true,.distance_mm=100,.sampled_ms=100};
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
    const app_control_config_t boot={.keyboard_speed_rpm=40,.desk_speed_limit=7,.desk_speed_limit_valid=true};
    app_control_settings_init(&settings_,&boot,app_persist_jobs_submit);
    app_control_snapshot_t baseline={0};app_control_settings_fill(&settings_,&baseline);
    assert(baseline.keyboard_speed_rpm==40 && baseline.desk_speed_limit_valid && !baseline.desk_run_speed_valid);
    app_setting_diag_t restored_diag=read_diag(APP_CMD_KEYBOARD_SPEED);
    assert(restored_diag.restart_baseline_known&&restored_diag.restart_value==40&&!restored_diag.applied_known&&!restored_diag.saved_this_boot&&!restored_diag.save_attempted);
    assert(!read_diag(APP_CMD_DESK_RUN_SPEED).restart_baseline_known);
    /* Restored value alone is not an accepted device state; it must dispatch. */
    app_command_t restored=make(APP_CMD_KEYBOARD_SPEED,10,40);
    assert(app_control_settings_plan(&settings_,&restored)==APP_SETTING_APPLY);
    app_control_settings_applied(&settings_,restored.type,40);
    assert(app_control_settings_plan(&settings_,&restored)==APP_SETTING_CURRENT);
    assert(command_traits((app_command_type_t)999)->owner==APP_OWNER_UNSUPPORTED);
    assert(command_traits(APP_CMD_DESK_STOP)->operation==APP_OPERATION_DESK);
    assert(!(command_traits(APP_CMD_DESK_STOP)->flags&APP_TRAIT_DESK_READY));
    assert(command_traits(APP_CMD_FOLLOW_SET)->operation==APP_OPERATION_FOLLOW);
    assert(command_traits(APP_CMD_PRESSURE_LEVEL)->flags&APP_TRAIT_PREWRITE);
    assert(command_traits(APP_CMD_KEYBOARD_STALL_LEVEL)->owner==APP_OWNER_TRAY);
    /* During homing only cancellation/query, never new movement, may pass the gate. */
    homing=true;
    app_command_t blocked=make(APP_CMD_DESK_HEIGHT,101,800);
    assert(!execute_command(&blocked,true)&&last_os==APP_ERROR_HOMING_IN_PROGRESS);
    app_command_t urgent_home=make(APP_CMD_KEYBOARD_EMERGENCY_STOP,102,0);
    assert(execute_command(&urgent_home,true)&&kinds_dispatched[APP_CMD_KEYBOARD_EMERGENCY_STOP]==1);
    homing=false;
    maintenance_active_=true;
    blocked=make(APP_CMD_DESK_HEIGHT,103,800);
    assert(!execute_command(&blocked,true)&&last_os==APP_ERROR_BUSY);
    urgent_home=make(APP_CMD_KEYBOARD_EMERGENCY_STOP,104,0);
    assert(execute_command(&urgent_home,true)&&kinds_dispatched[APP_CMD_KEYBOARD_EMERGENCY_STOP]==2);
    maintenance_active_=false;
    /* Readiness gate is for new movement, not a directional release. This is a semantic
       gate test with a mock device accepting release, not proof of physical stop. */
    desk_ready=false;
    app_command_t press=make(APP_CMD_DESK_UP,105,0);press.bool_value=true;
    assert(!execute_command(&press,true)&&last_os==APP_ERROR_BUSY&&!kinds_dispatched[APP_CMD_DESK_UP]);
    app_command_t release=make(APP_CMD_DESK_UP,106,0);release.bool_value=false;
    assert(execute_command(&release,true)&&kinds_dispatched[APP_CMD_DESK_UP]==1&&ackerr==APP_OK);
    finish_operation(&desk_operation_,APP_OK,APP_ERROR_NONE);desk_ready=true;
    osal_delay_ticks(osal_ticks_from_ms(10));
    assert(app_exchange_start());app_exchange_open(APP_ENDPOINT_CONTROL,true);app_control_settings_online(&settings_,true);
    const app_command_type_t scalars[]={APP_CMD_KEYBOARD_SPEED,APP_CMD_FOLLOW_SAFE_DISTANCE,
      APP_CMD_FOLLOW_HEIGHT_DELTA,APP_CMD_DESK_SPEED_LIMIT,APP_CMD_DESK_RUN_SPEED};
    for(unsigned i=0;i<5;i++){
        app_command_t c=make(scalars[i],20+i,30+i);
        const unsigned a=ac,f=fc,d=dc;assert(execute_command(&c,true));
        assert(ac==a+1 && dc==d+1 && ackerr==APP_OK && terminal_expected && last_command_outcome_==APP_COMMAND_OUTCOME_NONE && fc==f && queued && app_control_pending());
        const app_scalar_value_t *v=&settings_.scalars[command_traits(c.type)->scalar-1U];
        assert(v->requested==c.int_value && v->applied_valid && v->applied==c.int_value);
        app_setting_diag_t diag=read_diag(c.type);
        assert(diag.requested==c.int_value && diag.applied_known && diag.applied==c.int_value && diag.pending && diag.dirty && !diag.save_attempted && !diag.saved_this_boot);
        assert(v->durable!=v->applied || !v->durable_valid);
        app_persist_request_t mismatch=job; ++mismatch.value;
        app_control_complete_persistence(&mismatch,APP_OK);
        assert(queued && app_control_pending() && fc==f);
        assert(job.type==c.type && job.value==c.int_value);service_persistence();assert(fc==f);
        /* A different transport token on an active action gets the original acceptance, not
           a second terminal reservation. The original token receives its eventual outcome. */
        app_command_t same=c;same.request_id=180+i;
        assert(!execute_command(&same,true)&&ac==a+2&&ackerr==APP_OK&&!terminal_expected&&fc==f&&queued);
        int result=i&1 ? -18 : APP_OK;complete(result);
        assert(fc==f+1 && terminal==result && lastid==c.request_id && dc==d+1 && ac==a+2);
        assert(terminal_outcome==(result==APP_OK?APP_COMMAND_OUTCOME_COMPLETED:APP_COMMAND_OUTCOME_FAULTED));
        /* A completed action always replays the original successful acceptance and the exact terminal. */
        same.request_id=190+i;
        assert(!execute_command(&same,true)&&ac==a+3&&ackerr==APP_OK&&terminal_expected&&dc==d+1&&!queued);
        assert(fc==f+2&&terminal==result&&lastid==same.request_id&&last_ack_id==same.request_id&&terminal_os==APP_ERROR_NONE);
        assert(v->durable_valid==(result==APP_OK));
        diag=read_diag(c.type);
        assert(diag.save_attempted&&diag.save_error==result&&!diag.pending&&diag.dirty==(result!=APP_OK));
        assert(diag.restart_baseline_known==(result==APP_OK)&&diag.saved_this_boot==(result==APP_OK));
        /* A genuinely new action ID must retry a failed durable write of the same applied value,
           without repeating the device operation. A successful prior write remains idempotent. */
        app_command_t newer=make(c.type,70+i,c.int_value);
        assert(!execute_command(&newer,true) && ac==a+4 && ackerr==APP_OK && dc==d+1);
        if(result!=APP_OK){assert(queued && terminal_expected && app_control_pending() && job.value==newer.int_value);
            complete(APP_OK); assert(fc==f+3 && terminal==APP_OK);}
        else assert(!queued && !terminal_expected && fc==f+2);
        assert(v->durable_valid && v->durable==v->applied);
        diag=read_diag(c.type);
        assert(diag.save_attempted&&diag.save_error==APP_OK&&!diag.pending&&!diag.dirty&&diag.saved_this_boot&&diag.restart_value==c.int_value);
    }
    /* A user speed rejected by the domain does not supersede startup restore; real acceptance
       does, even if the following persistence submission fails. */
    app_control_settings_restore_begin(&settings_,now_ms(),dispatch_command);
    assert(settings_.tray_restore.state==APP_TRAY_RESTORE_PENDING);
    app_command_t user_reject=make(APP_CMD_KEYBOARD_SPEED,79,126);
    dispatch_error=APP_ERR_INVALID_STATE;
    assert(!execute_command(&user_reject,true)&&settings_.tray_restore.state==APP_TRAY_RESTORE_PENDING&&!queued);
    dispatch_error=APP_OK;
    /* Failed submit is not a durable success; a new action can retry without reapplying. */
    app_command_t refused=make(APP_CMD_KEYBOARD_SPEED,80,127),retry=make(refused.type,81,127);
    unsigned calls=dc;
    deny_submit=true;assert(execute_command(&refused,true)&&!queued&&terminal==APP_ERR_INVALID_STATE&&ackerr==APP_OK);
    assert(settings_.tray_restore.state==APP_TRAY_RESTORE_SUPERSEDED);
    app_command_t repeat=refused;repeat.request_id=200;
    unsigned outcomes=fc;assert(!execute_command(&repeat,true)&&!queued&&ackerr==APP_OK&&terminal_expected&&fc==outcomes+1&&terminal==APP_ERR_INVALID_STATE&&lastid==repeat.request_id);
    app_setting_diag_t diag=read_diag(refused.type);
    assert(diag.dirty && !diag.pending && diag.save_attempted && diag.save_error==APP_ERR_INVALID_STATE);
    assert(diag.restart_baseline_known && diag.saved_this_boot && diag.restart_value!=diag.applied); /* previous save still known */
    deny_submit=false;assert(!execute_command(&retry,true)&&queued&&dc==calls+1);
    complete(APP_OK);assert(terminal==APP_OK);
    /* Rejecting the domain API must not update the runtime value or submit persistence. */
    app_command_t reject=make(APP_CMD_KEYBOARD_SPEED,82,128);
    dispatch_error=APP_ERR_INVALID_ARG;assert(!execute_command(&reject,true)&&!queued&&ackerr==APP_ERR_INVALID_ARG);
    assert(settings_.scalars[APP_SCALAR_TRAY_SPEED-1U].applied==127);
    diag=read_diag(reject.type);assert(diag.requested==128&&diag.applied==127&&diag.restart_value==127&&!diag.dirty);
    dispatch_error=APP_OK;
    app_command_t again=make(reject.type,83,128);
    assert(execute_command(&again,true)&&queued);complete(APP_OK);
    for(unsigned i=0;i<2;i++){
        app_command_t gear=make(APP_CMD_DESK_GEAR_SAVE,40+i,2);
        gear.intent_flags=APP_INTENT_LOCAL_SAVE_INDICATION;
        unsigned a=ac,n=notes,f=fc;const uint16_t h=gear_height_mm_[1];float pos=gear_keyboard_mm_[1];
        (void)execute_command(&gear,true);assert(queued && job.heights[1]==799 && job.positions[1]==82.5f);
        service_persistence();assert(gear_height_mm_[1]==h && gear_keyboard_mm_[1]==pos && ac==a && notes==n);
        int result=i?APP_OK:-26;complete(result);
        assert(ac==a+1 && ackerr==result && gear_height_mm_[1]==(i?799:h) && gear_keyboard_mm_[1]==(i?82.5f:pos));
        assert(notes==n+i && fc==f+i && terminal_expected==(i!=0U));
        app_command_t same=gear;same.request_id=210+i;
        (void)execute_command(&same,true);assert(!queued && ackerr==result && notes==n+i);
        assert(fc==f+2*i && terminal_expected==(i!=0U));
    }
    for(unsigned i=0;i<2;i++){
        app_command_t pressure=make(APP_CMD_PRESSURE_LEVEL,50+i,2);
        unsigned a=ac,f=fc; (void)execute_command(&pressure,true);assert(queued && job.value==419 && ac==a);
        service_persistence();assert(applied_pressure==0 && ac==a);
        int result=i?APP_OK:-33;complete(result);assert(ac==a+1 && ackerr==result && applied_pressure==(i?419:0));
        assert(fc==f+i && terminal_expected==(i!=0U));app_command_t same=pressure;same.request_id=220+i;
        assert(!execute_command(&same,true)&&!queued&&ackerr==result&&terminal_expected==(i!=0U)&&fc==f+2*i);
    }
    assert(sizeof(app_command_t)==96U); /* policy fits the existing padding, no queue growth */
    test_ingress_policy();
    /* Physical I/O mocked: prove stop can overtake old queued motion while flash is outstanding;
       old motion is reported canceled but motion admitted later is not suppressed/replayed. */
    app_command_t saved=make(APP_CMD_KEYBOARD_SPEED,60,151),old=make(APP_CMD_DESK_HEIGHT,61,850),
                  stop=make(APP_CMD_DESK_EMERGENCY_STOP,62,0),later=make(APP_CMD_DESK_HEIGHT,63,860);
    assert(execute_command(&saved,true)&&queued);
    assert(app_exchange_command(&old)&&app_exchange_command(&stop)&&app_exchange_command(&later));service_input(CONTROL_TICK_MS);
    assert(lastid==62 && ackerr==APP_OK && kinds_dispatched[APP_CMD_DESK_EMERGENCY_STOP]==1 && !kinds_dispatched[APP_CMD_DESK_HEIGHT]);
    complete(-81);assert(!kinds_dispatched[APP_CMD_DESK_HEIGHT]);service_input(CONTROL_TICK_MS);
    assert(lastid==61 && last_os==APP_ERROR_CANCELED_BY_STOP && !kinds_dispatched[APP_CMD_DESK_HEIGHT]);
    service_input(CONTROL_TICK_MS);assert(last_ack_id==63 && ackerr==APP_OK && kinds_dispatched[APP_CMD_DESK_HEIGHT]==1);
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
    incs=[locate(n).parent for n in ("app_control.h","command_history.h","tof_filter.h","follow_service.h","app_stored.h","app_command_contract.h","config_store.h","app_persist_jobs.h","app_exchange.h","osal_api.h","app_ipc_lock.h")]
    exe=t/"control.exe"
    subprocess.run([cc,"-std=c11","-Wall","-Wextra","-Werror","-I",str(t)]+
        [a for p in incs for a in ("-I",str(p))]+[str(locate("osal_freertos.c")),str(locate("osal_rtos_port.c")),str(locate("app_exchange.c")),str(locate("app_receipts.c")),str(locate("app_trace.c")),str(locate("command_history.c")),str(locate("operation.c")),str(locate("command_traits.c")),str(locate("app_control_settings.c")),str(locate("tof_filter.c")),str(t/"test.c"),"-lm","-o",str(exe)],
        check=True,timeout=45)
    subprocess.run([str(exe)],check=True,timeout=15)
# Every public enumerator must have an explicit Core ownership row (even unsupported commands).
enum_text=locate("app_command_contract.h").read_text(encoding="utf-8").split("typedef enum app_command_type {",1)[1].split("} app_command_type_t;",1)[0]
types=set(re.findall(r"^\s*(APP_CMD_[A-Z0-9_]+)\b", enum_text,re.M))
mapped=set(re.findall(r"^\s*\[(APP_CMD_[A-Z0-9_]+)\]\s*=",locate("command_traits.c").read_text(encoding="utf-8"),re.M))
assert types==mapped,(types-mapped,mapped-types)
print("PASS: exhaustive explicit Core command ownership; five early ACKs vs durable outcomes; new-ID save retry, actual immutable acceptance + terminal replay, active-duplicate no extra terminal, prewrite rejection, directional release, transport-independent gear policy, policy fingerprint conflict and stop/old/new motion order.")
