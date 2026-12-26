'''Production action lifecycle, physical feedback and common TOF filter contexts.'''
from pathlib import Path
import shutil,subprocess,tempfile
C=Path(__file__).resolve().parents[2]/'components'
H=r'''
#include <assert.h>
#include "od2_operation.h"
#include "od2_tof_filter.h"
int main(void){
 control_operation_t o={0};
 od2_command_t c={.type=OD2_CMD_KEYBOARD_EMERGENCY_STOP};
 od2_operation_begin(&o,&c,100);
 od2_keyboard_snapshot_t tray={.online=true,.velocity_sampled_ms=99,.velocity_rpm=0};
 assert(!od2_operation_tray_step(&o,&tray,110).done); /* stale pre-command zero */
 tray.velocity_sampled_ms=120;assert(!od2_operation_tray_step(&o,&tray,120).done);
 assert(!od2_operation_tray_step(&o,&tray,130).done); /* duplicate frame not second */
 tray.velocity_sampled_ms=140;tray.velocity_rpm=4;assert(!od2_operation_tray_step(&o,&tray,140).done);
 tray.velocity_rpm=0;tray.velocity_sampled_ms=160;assert(!od2_operation_tray_step(&o,&tray,160).done);
 tray.velocity_sampled_ms=180;od2_operation_completion_t x=od2_operation_tray_step(&o,&tray,180);
 assert(x.done&&x.error==OD2_OK&&od2_operation_finish(&o,x.error,x.os_error));
 assert(!od2_operation_finish(&o,OD2_OK,0)&&o.result==OD2_GEAR_ACTION_SUCCEEDED);
 c.type=OD2_CMD_DESK_DOWN;c.bool_value=false;od2_operation_begin(&o,&c,200);
 od2_desk_snapshot_t desk={.online=true,.height_valid=true,.height_mm=800,.sampled_ms=201};
 assert(o.stop_requested&&!od2_operation_desk_step(&o,&desk,201).done);
 assert(!od2_operation_desk_step(&o,&desk,1000).done);
 desk.sampled_ms=1201;desk.height_mm=803;assert(!od2_operation_desk_step(&o,&desk,1201).done);
 desk.sampled_ms=2201;desk.height_mm=804;assert(od2_operation_desk_step(&o,&desk,2201).done);
 assert(od2_operation_desk_step(&o,&desk,5200).error==OD2_ERR_TIMEOUT);
 c.type=OD2_CMD_KEYBOARD_POSITION;c.float_value=100;od2_operation_begin(&o,&c,1000);
 tray.position_mm=100;tray.origin_valid=true;tray.position_sampled_ms=999;
 assert(!od2_operation_tray_step(&o,&tray,1200).done);tray.position_sampled_ms=1190;
 assert(od2_operation_tray_step(&o,&tray,1200).done);
 od2_operation_begin(&o,&c,2000);tray.motion_failure=OD2_KEYBOARD_MOTION_REJECTED;
 assert(od2_operation_tray_step(&o,&tray,2200).error==OD2_ERR_INVALID_STATE);
 c.type=OD2_CMD_KEYBOARD_EMERGENCY_STOP;od2_operation_begin(&o,&c,UINT32_MAX-10);
 tray.motion_failure=0;tray.velocity_sampled_ms=UINT32_MAX-5;assert(!od2_operation_tray_step(&o,&tray,UINT32_MAX-4).done);
 tray.velocity_sampled_ms=2;assert(od2_operation_tray_step(&o,&tray,3).done);
 od2_tof_filter_t a={0},b={.max_age_ms=200};od2_distance_sample_t s={0};
 od2_tof_slot_t slots[2]={{.ready=true,.sample_present=true,.distance_valid=true,.distance_mm=90,.sampled_ms=10,.sample_sequence=1},
                          {.ready=true,.sample_present=true,.distance_valid=true,.distance_mm=100,.sampled_ms=10,.sample_sequence=2}};
 od2_tof_filter_input_t in={slots,2,10};
 assert(!od2_tof_filter_sample(&a,&in,&s)&&s.sample_sequence==1);
 slots[0].distance_mm=80;slots[0].sampled_ms=20;in.now_ms=20;assert(!od2_tof_filter_sample(&a,&in,&s));
 slots[0].distance_mm=85;slots[0].sampled_ms=30;in.now_ms=30;
 assert(od2_tof_filter_sample(&a,&in,&s)&&s.distance_mm==85&&a.count==3&&!b.count);
 assert(!od2_tof_filter_sample(&b,&in,&s)&&b.count==1);
 slots[1].too_close=true;assert(od2_tof_filter_sample(&a,&in,&s)&&s.too_close&&s.sample_sequence==2&&a.count==0&&b.count==1);
 return 0;
}
'''
with tempfile.TemporaryDirectory(prefix='od2-operation-') as f:
 t=Path(f);(t/'h.c').write_text(H,encoding='utf8')
 cc=shutil.which('gcc') or shutil.which('clang');assert cc
 exe=t/'h.exe';inc=[C/'application/core',C/'application/domain_services/include',C/'common/contracts/include']
 subprocess.run([cc,'-std=c11','-Wall','-Wextra','-Werror',*[f'-I{x}' for x in inc],str(t/'h.c'),str(C/'application/core/od2_operation.c'),str(C/'application/domain_services/od2_tof_filter.c'),'-lm','-o',str(exe)],check=True,timeout=45)
 subprocess.run([str(exe)],check=True,timeout=10)
print('PASS: real action begin/end, stale/repeated post-stop feedback, timeout/wrap, rejected motion and independent common TOF histories.')
