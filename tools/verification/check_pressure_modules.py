"""Compare complete pressure guard outputs and snapshots before/after signal and calibration split."""
from pathlib import Path
from legacy_names import rename_legacy_source
import re
import shutil
import subprocess
import tempfile
R=Path(__file__).resolve().parents[2]
D=R/"components/application/domain_services"
names=("start","stop","tick","blocks_command","note_motion","set_protection_enabled","prepare_level","apply_saved_level","calibrate","snapshot")
reference=rename_legacy_source(subprocess.check_output(["git","-C",str(R),"show","3996a10:components/application/domain_services/od2_pressure_guard.c"],encoding="utf-8"))
header=(D/"include/pressure_guard.h").read_text(encoding="utf-8")
for name in names:
    reference=re.sub(r"\bpressure_guard_"+name+r"\b","ref_"+name,reference)
    header=re.sub(r"\bpressure_guard_"+name+r"\b","ref_"+name,header)
reference=reference.replace('#include "pressure_guard.h"','#include "reference.h"')
# Include project header once in each translation unit. The reference declarations reuse its public value types.
declarations="\n".join(re.findall(r"^(?:app_status_t|void|bool) ref_\w+\([^;]+;",header,re.M))
HARNESS=r"""
#include <assert.h>
#include <string.h>
#include <stdio.h>
#include "osal_api.h"
#include "pressure_guard.h"
#include "pressure_transaction.h"
#include "app_command_contract.h"
#include "app_status.h"
#include "reference.h"
static int32_t a,b;
static bool read_pressure(pressure_sample_t *s){*s=(pressure_sample_t){.raw_a=a,.raw_b=b,.valid_mask=3};return a>=0&&b>=0;}
static unsigned lock_enters;
void osal_critical_enter(osal_critical_t *p){(void)p;++lock_enters;}
void osal_critical_exit(osal_critical_t *p){(void)p;}
const char *app_status_name(app_status_t s){(void)s;return "test";}

static void transaction_failures(void){
    for(pressure_failure_t reason=APP_PRESSURE_FAILURE_PRESSURE_UNAVAILABLE;
        reason<=APP_PRESSURE_FAILURE_TRAY_STOP_TIMEOUT;++reason){
        for(unsigned wrap=0;wrap<2;wrap++){
            pressure_transaction_t state={0};
            const bool both=reason<APP_PRESSURE_FAILURE_TRAY_FAULT;
            uint32_t start=wrap?UINT32_MAX-20U:200U;
            desk_snapshot_t desk={.online=true,.height_valid=true,.height_mm=800,.sampled_ms=start,
                .moving=both,.moving_down=both};
            keyboard_service_snapshot_t key={.online=true,.origin_valid=true,.position_mm=100,.sampled_ms=start};
            pressure_guard_view_t view={.desk=&desk,.keyboard=&key,.now_ms=start};
            pressure_guard_action_t action={0};
            pressure_transaction_start(&state,&(pressure_transaction_request_t){
                .view=&view,.trigger_mask=1,.stop_both=both},&action);
            assert(action.takeover&&action.active&&action.retract_desk==both);
            assert(state.phase==(both?APP_PRESSURE_PHASE_RETRACTING:APP_PRESSURE_PHASE_STOPPING_TRAY));
            assert(state.last_failure==APP_PRESSURE_FAILURE_NONE);
            pressure_transaction_input_t input={.view=&view,.pressure_fresh=true};
            uint32_t elapsed=1;
            switch(reason){
            case APP_PRESSURE_FAILURE_PRESSURE_UNAVAILABLE:
                input.pressure_fresh=false;
                /* The sample failure has precedence over a simultaneous fault/timeout. */
                desk.error_valid=true;desk.error_code=2;elapsed=6000;break;
            case APP_PRESSURE_FAILURE_DESK_FAULT:
                desk.error_valid=true;desk.error_code=2;elapsed=6000;break;
            case APP_PRESSURE_FAILURE_RETRACT_TIMEOUT:elapsed=6000;break;
            case APP_PRESSURE_FAILURE_DESK_FEEDBACK:desk.online=false;elapsed=2500;break;
            case APP_PRESSURE_FAILURE_RETRACT_INEFFECTIVE:elapsed=2500;break;
            case APP_PRESSURE_FAILURE_TRAY_FAULT:
                view.now_ms=start+10U;key.sampled_ms=view.now_ms;action=(pressure_guard_action_t){0};
                pressure_transaction_step(&state,&input,&action);
                assert(state.phase==APP_PRESSURE_PHASE_STOPPING_TRAY);
                assert(state.last_failure==APP_PRESSURE_FAILURE_NONE);
                key.fault=true;elapsed=310;break;
            case APP_PRESSURE_FAILURE_TRAY_STOP_TIMEOUT:key.moving=true;elapsed=3000;break;
            default:assert(0);
            }
            view.now_ms=start+elapsed;desk.sampled_ms=view.now_ms;key.sampled_ms=view.now_ms;
            action=(pressure_guard_action_t){0};
            pressure_transaction_step(&state,&input,&action);
            uint32_t failed_at=view.now_ms;
            assert(state.phase==APP_PRESSURE_PHASE_FAILED&&state.last_failure==reason);
            assert(state.last_failure_ms==failed_at&&state.last_failure_trigger_mask==1);
            assert(action.active&&action.stop_keyboard&&action.stop_desk==both&&!action.retract_desk);

            /* Recovery preserves the historical reason even after current rearm/state changes. */
            view.now_ms=failed_at+1000U;desk.sampled_ms=view.now_ms;key.sampled_ms=view.now_ms;
            desk.online=true;desk.error_code=0;desk.moving=false;
            key.fault=false;key.moving=false;input.pressure_fresh=true;
            action=(pressure_guard_action_t){0};pressure_transaction_step(&state,&input,&action);
            assert(state.phase==APP_PRESSURE_PHASE_IDLE&&!action.active&&state.trigger_mask==0);
            assert(state.last_failure==reason&&state.last_failure_ms==failed_at&&state.last_failure_trigger_mask==1);
            assert(state.rearm_mask==(both?3:2));
            pressure_transaction_start(&state,&(pressure_transaction_request_t){
                .view=&view,.trigger_mask=2,.stop_both=true},&action);
            assert(state.trigger_mask==2&&state.last_failure==reason&&state.last_failure_trigger_mask==1);
            state.force_stop_requested=true;
            pressure_transaction_step(&state,&input,&action);
            assert(state.phase==APP_PRESSURE_PHASE_IDLE&&state.last_failure==reason);
        }
    }
}
static pressure_diagnostic_t observe_tick(pressure_guard_view_t *view,pressure_guard_action_t *action){
    unsigned before=lock_enters;
    pressure_guard_tick(view,action);
    assert(lock_enters==before+1); /* One combined publication; no extra per-tick diagnostic lock. */
    pressure_guard_snapshot_t snapshot;
    pressure_guard_snapshot(&snapshot);
    return snapshot.diagnostic;
}
static void snapshot_evidence(void){
    pressure_guard_snapshot_t initial;
    pressure_guard_snapshot(&initial);
    assert(!initial.diagnostic.started&&initial.diagnostic.sample_age_ms==UINT32_MAX);
    assert(pressure_guard_start(read_pressure,400,APP_OK)==APP_OK);
    pressure_guard_snapshot(&initial);
    assert(initial.diagnostic.started&&initial.diagnostic.protection_enabled);
    assert(initial.diagnostic.sample_age_ms==UINT32_MAX&&initial.diagnostic.last_failure==APP_PRESSURE_FAILURE_NONE);
    desk_snapshot_t desk={.online=true,.height_valid=true,.height_mm=800};
    keyboard_service_snapshot_t key={.online=true,.origin_valid=true,.position_mm=100};
    pressure_guard_view_t view={.desk=&desk,.keyboard=&key,.controls_idle=true};
    pressure_guard_action_t action;
    pressure_diagnostic_t diag={0};
    a=b=1600;
    for(unsigned i=0;i<40;++i){
        view.now_ms+=10;desk.sampled_ms=key.sampled_ms=view.now_ms;
        diag=observe_tick(&view,&action);
        assert(diag.started&&diag.phase==APP_PRESSURE_PHASE_IDLE);
        assert(diag.sample_present_mask==3&&diag.sample_fresh&&diag.sample_age_ms==0);
    }
    assert(diag.baseline_ready_mask==3);
    pressure_guard_set_protection_enabled(false);
    assert(pressure_guard_calibrate(0)==APP_OK);
    view.now_ms+=10;desk.sampled_ms=key.sampled_ms=view.now_ms;
    diag=observe_tick(&view,&action);
    assert(!diag.protection_enabled&&diag.calibrating_mask==1&&diag.baseline_ready_mask==3);
    for(unsigned i=0;i<20;++i){
        view.now_ms+=10;desk.sampled_ms=key.sampled_ms=view.now_ms;
        diag=observe_tick(&view,&action);
    }
    assert(diag.calibrating_mask==0);
    pressure_guard_set_protection_enabled(true);
    a=2700;desk.moving=desk.moving_down=true;view.controls_idle=false;
    for(unsigned i=0;i<100&&!action.takeover;++i){
        view.now_ms+=10;desk.sampled_ms=key.sampled_ms=view.now_ms;
        diag=observe_tick(&view,&action);
    }
    assert(action.takeover&&action.retract_desk&&action.stop_keyboard);
    assert(diag.phase==APP_PRESSURE_PHASE_RETRACTING&&diag.trigger_mask==1&&diag.protection_enabled);
    assert(diag.last_failure==APP_PRESSURE_FAILURE_NONE&&diag.sample_fresh);
    a=-1;view.now_ms+=10;desk.sampled_ms=key.sampled_ms=view.now_ms;
    diag=observe_tick(&view,&action);
    uint32_t failed_at=view.now_ms;
    assert(diag.phase==APP_PRESSURE_PHASE_FAILED&&diag.last_failure==APP_PRESSURE_FAILURE_PRESSURE_UNAVAILABLE);
    assert(diag.last_failure_ms==failed_at&&diag.last_failure_trigger_mask==1);
    assert(diag.sample_age_ms==0&&diag.sample_present_mask==2&&!diag.sample_fresh);
    assert(action.active&&action.stop_desk&&action.stop_keyboard);
    a=1600;desk.moving=desk.moving_down=false;view.controls_idle=true;
    view.now_ms+=1000;desk.sampled_ms=key.sampled_ms=view.now_ms;
    diag=observe_tick(&view,&action);
    assert(diag.phase==APP_PRESSURE_PHASE_IDLE&&diag.trigger_mask==0&&diag.rearm_mask==3);
    assert(diag.last_failure==APP_PRESSURE_FAILURE_PRESSURE_UNAVAILABLE&&diag.last_failure_ms==failed_at);
    assert(diag.sample_fresh&&!action.active);
    view.now_ms+=5;desk.sampled_ms=key.sampled_ms=view.now_ms;
    diag=observe_tick(&view,&action);
    assert(diag.sample_age_ms==5&&diag.sample_present_mask==3&&diag.rearm_mask==0);
    assert(diag.last_failure_trigger_mask==1);
    /* A 7-ms interval around the wrapping timestamp is still age 7, not an overflow error. */
    view.now_ms=UINT32_MAX-5;desk.sampled_ms=key.sampled_ms=view.now_ms;
    diag=observe_tick(&view,&action);
    assert(diag.sample_age_ms==0);
    view.now_ms+=7;desk.sampled_ms=key.sampled_ms=view.now_ms;
    diag=observe_tick(&view,&action);
    assert(diag.sample_age_ms==7);
    pressure_guard_stop();
    pressure_guard_snapshot(&initial);
    assert(!initial.diagnostic.started&&!initial.diagnostic.protection_enabled);
    assert(initial.diagnostic.sample_age_ms==UINT32_MAX&&initial.diagnostic.last_failure==APP_PRESSURE_FAILURE_NONE);
}
int main(void){
    assert(pressure_guard_start(read_pressure,400,APP_OK)==ref_start(read_pressure,400,APP_OK));
    desk_snapshot_t desk={.online=true,.height_valid=true,.height_mm=800};
    keyboard_service_snapshot_t key={.online=true,.origin_valid=true,.position_mm=100};
    pressure_guard_view_t view={.desk=&desk,.keyboard=&key,.controls_idle=true};
    uint32_t now=100;unsigned actions=0;
    for(unsigned i=0;i<5500;i++){
        now+=(i%97==0?600:10);
        desk.sampled_ms=now;key.sampled_ms=now;view.now_ms=now;
        const unsigned phase=i%700;
        desk.moving=(phase>=100&&phase<160)||(phase>=350&&phase<400);
        desk.moving_down=desk.moving&&phase<160;desk.moving_up=desk.moving&&phase>=350;
        if(desk.moving)desk.height_mm+=desk.moving_up?1:-1;
        key.moving=phase>=500&&phase<560;key.position_mm=key.moving?110.0f:100.0f;
        key.fault=phase>=620&&phase<640;
        view.controls_idle=!desk.moving&&!key.moving;
        a=phase<90?1600:phase<165?2700:phase<300?1600:phase<420?4095:phase<560?200:1600;
        b=phase<420?4000:phase<560?2800:4000;
        if(i%113==0)a=-1;
        if(i%127==0)b=-1;
        if(phase==90||phase==405){assert(pressure_guard_calibrate(0)==ref_calibrate(0));}
        if(phase==500){app_command_t c={.type=APP_CMD_KEYBOARD_POSITION,.float_value=100};assert(pressure_guard_blocks_command(&c)==ref_blocks_command(&c));pressure_guard_note_motion(&c,&desk);ref_note_motion(&c,&desk);}
        if(phase==160||phase==560){app_command_t c={.type=APP_CMD_KEYBOARD_EMERGENCY_STOP};assert(pressure_guard_blocks_command(&c)==ref_blocks_command(&c));}
        if(phase==300||phase==350){pressure_guard_set_protection_enabled(phase==350);ref_set_protection_enabled(phase==350);}
        pressure_guard_action_t x={0},y={0};pressure_guard_tick(&view,&x);ref_tick(&view,&y);
        assert(x.takeover==y.takeover&&x.active==y.active&&x.stop_desk==y.stop_desk&&x.stop_keyboard==y.stop_keyboard&&x.retract_desk==y.retract_desk);
        actions+=x.takeover||x.stop_keyboard||x.retract_desk;
        pressure_guard_snapshot_t u={0},v={0};pressure_guard_snapshot(&u);ref_snapshot(&v);
        assert(u.raw_a==v.raw_a&&u.raw_b==v.raw_b&&u.filtered_a_raw==v.filtered_a_raw&&u.filtered_b_raw==v.filtered_b_raw&&u.baseline_a_raw==v.baseline_a_raw&&u.baseline_b_raw==v.baseline_b_raw&&u.delta_raw==v.delta_raw);
    }
    printf("Matched pressure actions: %u\n",actions);assert(actions>0);pressure_guard_stop();ref_stop();transaction_failures();snapshot_evidence();return 0;
}
"""
with tempfile.TemporaryDirectory(prefix="od2-pressure-modules-") as folder:
    t=Path(folder)
    (t/"reference.h").write_text('#pragma once\n#include "pressure_guard.h"\n'+declarations+'\n',encoding="utf-8")
    (t/"reference.c").write_text(reference,encoding="utf-8")
    (t/"h.c").write_text(HARNESS,encoding="utf-8")
    (t/"app_log.h").write_text("#pragma once\nstatic inline void test_log(const char*t,const char*f,...){(void)t;(void)f;}\n"+ "".join(f"#define APP_LOG{k}(...) do {{if(0)test_log(__VA_ARGS__);}} while(0)\n" for k in "EWID"),encoding="utf-8")
    cc=shutil.which("gcc") or shutil.which("clang");assert cc
    exe=t/"test.exe"
    inc=[t,D,D/"include",R/"components/common/contracts/include",R/"components/middleware/osal/include"]
    subprocess.run([cc,"-std=c11","-Wall","-Wextra","-Werror","-Wno-sign-compare",*[f"-I{x}" for x in inc],str(t/"h.c"),str(t/"reference.c"),*[str(D/x) for x in ("pressure_guard.c","pressure_signal.c","pressure_calibration.c","pressure_transaction.c")],str(R/"components/common/contracts/app_contracts_legacy.c"),"-lm","-o",str(exe)],check=True,timeout=45)
    subprocess.run([str(exe)],check=True,timeout=10)
print("PASS: 5500 complete pressure guard ticks; identical raw/filter/baselines and takeover/stop/retract outputs.")
print("PASS: all seven real transaction failure causes, normal/wrapping clocks, historical reasons, immediate coherent diagnostics, present/calibration/rearm masks and one lock publication per tick.")
