"""Drive the actual isolated gear sequence with controlled device feedback; no motor or SDK."""
from pathlib import Path
import tempfile,shutil,subprocess
R=Path(__file__).resolve().parents[2]; C=R/'components'
H=r"""
#include <assert.h>
#include "od2_gear.h"
#include "od2_desk_service.h"
#include "od2_keyboard.h"
#include "od2_follow_service.h"
#include "od2_motion_rules.h"
static od2_desk_snapshot_t desk={.online=true,.height_valid=true,.height_mm=650,.sampled_ms=1};
static od2_keyboard_snapshot_t keyboard={.online=true,.origin_valid=true,.position_valid=true,.current_loop_active=false,.idle_mode_verified=true,.position_mm=50,.position_sampled_ms=1};
static od2_follow_status_t follow={.follow_height_delta_mm=20};
static uint32_t now=1, started_ms=1;
static unsigned desk_outputs,key_outputs,terminal,changed;
static bool active,desk_read=true,key_read=true;
static od2_status_t result;static uint32_t reason;static float last_target;
static uint32_t stamp(void){return now;}
static bool action(uint32_t *started){if(started)*started=started_ms;return active;}
static void finish(od2_status_t e,uint32_t r){if(active){++terminal;result=e;reason=r;active=false;}}
static void change(void){++changed;}
bool od2_desk_service_snapshot(od2_desk_snapshot_t *out){*out=desk;return desk_read;}
bool od2_keyboard_snapshot(od2_keyboard_snapshot_t *out){*out=keyboard;return key_read;}
bool od2_follow_service_get_status(od2_follow_status_t *out){*out=follow;return true;}
bool od2_keyboard_is_ready(void){return keyboard.origin_valid;}
float od2_keyboard_command_max_mm(void){return 225;}
od2_status_t od2_desk_service_handle(const od2_command_t *c){++desk_outputs;if(c->type==OD2_CMD_DESK_HEIGHT)desk.moving=true;return OD2_OK;}
od2_status_t od2_keyboard_handle(const od2_command_t *c){++key_outputs;if(c->type==OD2_CMD_KEYBOARD_POSITION){last_target=c->float_value;keyboard.moving=true;}return OD2_OK;}
od2_status_t od2_keyboard_stop_motion(void){++key_outputs;keyboard.moving=false;return OD2_OK;}
static od2_control_snapshot_t state(void){od2_control_snapshot_t s={0};od2_gear_fill(&s);return s;}
static void prepare(uint32_t stamp, int32_t height, float position, bool follow_enabled){
    assert(!od2_gear_active());
    now=started_ms=stamp;active=false;desk_read=key_read=true;
    desk_outputs=key_outputs=terminal=0;result=OD2_OK;reason=0;
    desk=(od2_desk_snapshot_t){.online=true,.height_valid=true,.height_mm=height,.sampled_ms=now};
    keyboard=(od2_keyboard_snapshot_t){.online=true,.origin_valid=true,.position_valid=true,.idle_mode_verified=true,
                                      .position_mm=position,.position_sampled_ms=now};
    follow=(od2_follow_status_t){.follow_height_delta_mm=20,.follow_enabled=follow_enabled};
}
static void expect_hold(unsigned phase,unsigned d,unsigned k){
    od2_gear_tick();
    assert(od2_gear_active() && state().gear_phase==phase && desk_outputs==d && key_outputs==k && !terminal);
}
static void feedback_guard(void){
    prepare(1000,650,50,false);
    /* The first commanded axis also needs a real current position from both required devices. */
    desk_read=false;assert(od2_gear_start(2)==OD2_ERR_INVALID_STATE);desk_read=true;
    desk.height_valid=false;assert(od2_gear_start(2)==OD2_ERR_INVALID_STATE);desk.height_valid=true;
    desk.sampled_ms=now-1501U;assert(od2_gear_start(2)==OD2_ERR_INVALID_STATE);desk.sampled_ms=now;
    key_read=false;assert(od2_gear_start(2)==OD2_ERR_INVALID_STATE);key_read=true;
    keyboard.online=false;assert(od2_gear_start(2)==OD2_ERR_INVALID_STATE);keyboard.online=true;
    keyboard.position_valid=false;assert(od2_gear_start(2)==OD2_ERR_INVALID_STATE);keyboard.position_valid=true;
    keyboard.position_sampled_ms=now-501U;assert(od2_gear_start(2)==OD2_ERR_INVALID_STATE);keyboard.position_sampled_ms=now;
    assert(!desk_outputs&&!key_outputs);
    assert(od2_gear_start(2)==OD2_OK);active=true;
    /* Pre-command and same-timestamp zero positions cannot start desk. */
    now=1001;keyboard.position_mm=0;keyboard.moving=false;expect_hold(1,0,1);
    now=1002;keyboard.position_sampled_ms=now;key_read=false;expect_hold(1,0,1);key_read=true;
    keyboard.online=false;expect_hold(1,0,1);keyboard.online=true;
    keyboard.position_valid=false;expect_hold(1,0,1);keyboard.position_valid=true;
    desk_read=false;expect_hold(1,0,1);desk_read=true;
    now=1503;desk.sampled_ms=now;expect_hold(1,0,1); /* position age 501ms */
    now=1504;keyboard.position_sampled_ms=now;
    od2_gear_tick();assert(state().gear_phase==2&&desk_outputs==1&&key_outputs==1);

    /* Desk exact target/near target without a new sample cannot extend. */
    now=1505;desk.height_mm=1030;desk.moving=false;desk.sampled_ms=1504;
    expect_hold(2,1,1);
    desk.sampled_ms=now;desk_read=false;expect_hold(2,1,1);desk_read=true;
    desk.online=false;expect_hold(2,1,1);desk.online=true;
    desk.height_valid=false;expect_hold(2,1,1);desk.height_valid=true;
    now=3006;keyboard.position_sampled_ms=now;expect_hold(2,1,1); /* desk age 1501ms */
    desk.sampled_ms=now;keyboard.position_mm=5;expect_hold(2,1,1); /* retract no longer confirmed */
    keyboard.position_mm=0;keyboard.position_sampled_ms=++now;
    desk.height_mm=1028;desk.moving=true;desk.sampled_ms=now; /* valid old 3mm overlap preserved */
    od2_gear_tick();assert(state().gear_phase==3&&key_outputs==2&&last_target==80);

    /* Terminal of the new tray axis must have evidence after EXTEND submission. */
    keyboard.position_mm=80;keyboard.moving=false;
    desk.height_mm=1030;desk.moving=false;desk.sampled_ms=++now;expect_hold(3,1,2);
    keyboard.position_sampled_ms=now;key_read=false;expect_hold(3,1,2);key_read=true;
    keyboard.online=false;expect_hold(3,1,2);keyboard.online=true;
    keyboard.position_valid=false;expect_hold(3,1,2);keyboard.position_valid=true;
    now+=501;desk.sampled_ms=now;expect_hold(3,1,2);
    keyboard.position_sampled_ms=now;desk_read=false;expect_hold(3,1,2);desk_read=true;
    now+=1501;keyboard.position_sampled_ms=now;expect_hold(3,1,2);
    desk.sampled_ms=now;od2_gear_tick();assert(!od2_gear_active()&&terminal==1&&result==OD2_OK);
}
static void overlap_guard(void){
    prepare(5000,650,50,false);
    assert(od2_gear_start(2)==OD2_OK);active=true;
    now=5100;keyboard.position_mm=20;keyboard.position_sampled_ms=now;keyboard.moving=true;
    desk.sampled_ms=now;
    od2_gear_tick();assert(state().gear_phase==1&&desk_outputs==1&&key_outputs==1); /* ETA overlap */
    now=5120;desk.height_mm=1030;desk.moving=false;desk.sampled_ms=now;
    keyboard.position_mm=5;keyboard.position_sampled_ms=now;
    expect_hold(1,1,1);
    /* Earlier desk arrival is not latched as eternal authority while retracting. */
    now=6621;keyboard.position_mm=0;keyboard.moving=false;keyboard.position_sampled_ms=now;
    expect_hold(1,1,1);
    desk.height_mm=1000;desk.sampled_ms=now;
    od2_gear_tick();assert(state().gear_phase==2&&desk_outputs==1&&key_outputs==1);
    desk.height_mm=1030;desk.sampled_ms=++now;keyboard.position_sampled_ms=now;
    od2_gear_tick();assert(state().gear_phase==3&&key_outputs==2);
    keyboard.position_mm=80;keyboard.moving=false;keyboard.position_sampled_ms=++now;
    od2_gear_tick();assert(!od2_gear_active()&&terminal==1&&result==OD2_OK);
}
static void directional_overlap(void){
    prepare(18000,650,20,false);
    assert(od2_gear_start(2)==OD2_OK);active=true;
    /* Fresh position, but tray moves AWAY from zero: |15mm/50ms| would imply 117ms ETA. */
    now=18050;keyboard.position_mm=35;keyboard.position_sampled_ms=now;keyboard.moving=true;desk.sampled_ms=now;
    expect_hold(1,0,1);
    now=18100;keyboard.position_mm=10;keyboard.position_sampled_ms=now;desk.sampled_ms=now;
    od2_gear_tick();assert(state().gear_phase==1&&desk_outputs==1&&key_outputs==1); /* now genuinely closing */
    od2_gear_cancel();

    /* Both upward and downward desk trajectories must approach the commanded target. */
    for(unsigned i=0;i<2;i++){
        prepare(19000+i*1000,i?1060:1000,0,false);
        assert(od2_gear_start(2)==OD2_OK);active=true;
        keyboard.moving=false;keyboard.position_sampled_ms=++now;
        od2_gear_tick();assert(state().gear_phase==2&&desk_outputs==1&&key_outputs==1);
        now+=50;desk.height_mm=i?1070:990;desk.moving=true;desk.sampled_ms=now;keyboard.position_sampled_ms=now;
        expect_hold(2,1,1); /* old abs rate would calculate exactly 200ms, despite moving away */
        now+=50;desk.height_mm=i?1050:1010;desk.sampled_ms=now;keyboard.position_sampled_ms=now;
        od2_gear_tick();assert(state().gear_phase==3&&key_outputs==2&&last_target==80);
        od2_gear_cancel();
    }

    prepare(21000,650,50,false);assert(od2_gear_start(2)==OD2_OK);active=true;
    now=21100;keyboard.position_mm=40;keyboard.position_sampled_ms=now;desk.sampled_ms=now;
    expect_hold(1,0,1); /* approaching at 100mm/s, remaining ETA 400ms */
    now=21110;keyboard.position_mm=10;keyboard.position_sampled_ms=21090;desk.sampled_ms=now;
    expect_hold(1,0,1); /* timestamp goes backward, old velocity must not enable overlap */
    now=21140;keyboard.position_mm=9;keyboard.position_sampled_ms=now;desk.sampled_ms=now;
    expect_hold(1,0,1); /* reseed */
    now=21160;keyboard.position_mm=8;keyboard.position_sampled_ms=now;desk.sampled_ms=now;
    od2_gear_tick();assert(state().gear_phase==1&&desk_outputs==1);
    od2_gear_cancel();

    prepare(22000,650,50,false);assert(od2_gear_start(2)==OD2_OK);active=true;
    now=22100;keyboard.position_mm=40;keyboard.position_sampled_ms=now;desk.sampled_ms=now;
    expect_hold(1,0,1);
    now=22110;keyboard.position_valid=false;keyboard.position_sampled_ms=now;desk.sampled_ms=now;
    expect_hold(1,0,1);
    now=22150;keyboard.position_valid=true;keyboard.position_mm=10;keyboard.position_sampled_ms=now;desk.sampled_ms=now;
    expect_hold(1,0,1); /* never estimate over invalid interval */
    now=22170;keyboard.position_mm=9;keyboard.position_sampled_ms=now;desk.sampled_ms=now;
    od2_gear_tick();assert(state().gear_phase==1&&desk_outputs==1);
    od2_gear_cancel();
}
static void deadline_and_follow(void){
    prepare(8000,650,50,true);
    /* Follow owns the tray, so missing tray feedback does not veto a desk-only gear. */
    keyboard.online=false;key_read=false;
    assert(od2_gear_start(1)==OD2_OK);active=true;
    now=8001;desk.moving=false;expect_hold(2,1,0); /* pre-command target height */
    desk.sampled_ms=now;od2_gear_tick();assert(!od2_gear_active()&&terminal==1&&result==OD2_OK);

    prepare(9000,650,50,false);
    assert(od2_gear_start(2)==OD2_OK);active=true;
    now=10001;keyboard.moving=false;desk.sampled_ms=now;
    expect_hold(1,0,1); /* stale snapshot may not trigger the old 1s retract retry */
    keyboard.position_sampled_ms=now;od2_gear_tick();assert(key_outputs==2&&state().gear_phase==1);
    now=10002;keyboard.position_mm=0;keyboard.moving=false;expect_hold(1,0,2); /* retry reset evidence boundary */
    /* Existing total timeout still owns failure and emergency stop actions. */
    now=started_ms+300000U;keyboard.moving=true;
    od2_gear_tick();assert(!od2_gear_active()&&terminal==1&&result==OD2_ERR_TIMEOUT&&reason==OD2_ERROR_TIMEOUT);
    assert(desk_outputs==1&&key_outputs==3);

    /* Low 32-bit wrap is equivalent to any short elapsed interval. */
    prepare(UINT32_MAX-10U,650,50,false);
    assert(od2_gear_start(1)==OD2_OK);active=true;
    now=2;desk.moving=false;desk.sampled_ms=now;keyboard.position_sampled_ms=now;
    od2_gear_tick();assert(!od2_gear_active()&&terminal==1&&result==OD2_OK);
}
int main(void){
    od2_keyboard_snapshot_t zero={.origin_valid=true,.position_mm=0,.current_loop_active=true};
    assert(!keyboard_reached_target(&zero,0));zero.current_loop_active=false;zero.idle_mode_verified=true;assert(keyboard_reached_target(&zero,0));
    const od2_gear_io_t io={stamp,action,finish,change};uint16_t h[]={650,1030,770,800},v[]={0,800,1600,2250};
    od2_gear_configure(h,v,&io);
    assert(od2_gear_start(0)==OD2_ERR_INVALID_ARG);
    assert(od2_gear_start(2)==OD2_OK && key_outputs==1 && last_target==0 && desk_outputs==0);
    active=true;assert(state().gear_phase==1 && od2_gear_keyboard_leg());
    now=101;keyboard.position_mm=1;keyboard.moving=false;keyboard.position_sampled_ms=now;
    od2_gear_tick();assert(desk_outputs==1 && state().gear_phase==2);
    now=200;desk.height_mm=1030;desk.moving=false;desk.sampled_ms=now;
    od2_gear_tick();assert(key_outputs==2 && last_target==80 && state().gear_phase==3);
    now=300;keyboard.position_mm=80;keyboard.moving=false;keyboard.position_sampled_ms=now;
    od2_gear_tick();assert(!od2_gear_active() && terminal==1&&result==OD2_OK&&!reason);
    follow.follow_enabled=true;
    assert(od2_gear_start(3)==OD2_OK&&desk_outputs==2&&key_outputs==2);active=true;
    od2_gear_abandon(OD2_CMD_DESK_HEIGHT);assert(!od2_gear_active()&&terminal==2&&key_outputs==2);
    follow.follow_enabled=false;desk.height_mm=650;desk.moving=false;
    assert(od2_gear_start(2)==OD2_OK);active=true;keyboard.fault=true;
    od2_gear_tick();assert(terminal==3&&result==OD2_FAIL&&!od2_gear_active());
    od2_persist_request_t request={.type=OD2_CMD_DESK_GEAR_SAVE};
    keyboard.fault=false;keyboard.position_mm=23.5f;desk.height_mm=799;
    assert(od2_gear_prepare_save(2,&request)==OD2_OK&&request.heights[1]==799&&request.positions[1]==23.5f);
    assert(state().gear_heights_mm[1]==1030);od2_gear_apply_saved(&request);
    assert(state().gear_heights_mm[1]==799&&state().gear_keyboard_mm[1]==23.5f&&changed>0);
    /* Restore the original target for subsequent tests. */
    od2_gear_configure(h,v,&io);
    feedback_guard();overlap_guard();directional_overlap();deadline_and_follow();
    return 0;
}
"""
with tempfile.TemporaryDirectory(prefix="od2-gear-") as d:
    t=Path(d);(t/'h.c').write_text(H,encoding='utf-8')
    (t/'app_log.h').write_text('#pragma once\n'.replace('\\n','\n')+''.join(f'#define APP_LOG{k}(tag,...) ((void)(tag))\n'.replace('\\n','\n') for k in 'EWID'),encoding='utf-8')
    exe=t/'h.exe';cc=shutil.which('gcc') or shutil.which('clang');assert cc
    inc=[t,C/'application/core',*C.rglob('include')]
    subprocess.run([cc,'-std=c11','-Wall','-Wextra','-Werror','-Wno-unused-variable',*[f'-I{x}' for x in inc],str(t/'h.c'),str(C/'application/core/od2_gear.c'),'-lm','-o',str(exe)],check=True,timeout=45)
    subprocess.run([str(exe)],check=True,timeout=10)
print('PASS: production gear owner, retract/desk/extend overlaps, stale/invalid/offline/post-command feedback gates, signed direction and invalid/backward ETA resets, 1s retry, wrap/timeout, follow ownership, cancellation/fault and durable table.')
