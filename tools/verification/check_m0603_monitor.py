'''Differential host monitor: old Link state versus production explicit monitor context.'''
from pathlib import Path
from legacy_names import rename_legacy_source
import re,shutil,subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2];C=ROOT/'components';D=C/'drivers/m0603'
base=rename_legacy_source(subprocess.check_output(['git','-c',f'safe.directory={ROOT.as_posix()}','-C',str(ROOT),'show','4fccd62:components/drivers/m0603/od2_m0603_link.c'],encoding='utf8'))
names=('raw_current_to_ma','reset_bus_stall_tracking','detect_bus_stall','update_outward_stall','speed_loop_motion_expected','update_generic_speed_loop_stall','reset_progress_tracking','update_speed_loop_progress_stall')
defs=[]
for n in names:
 m=re.search(r'^static[^;\n]*\b'+n+r'\([^;]*?\)\s*\{.*?^}',base,re.M|re.S);assert m,n;defs.append(m.group())
fields=('motion_deceleration_um','stall_reference_mm','stall_started_ms','stall_tracking','bus_stall_sample_count','bus_stall_sequence','progress_tracking','progress_seen_motion','progress_raw_tracking','speed_recovery_requested','progress_reference_mm','progress_reference_ticks','progress_since_ms')
decls=[re.search(r'^static\s+\w+\s+'+n+r'_;$',base,re.M).group() for n in fields]
const=re.search(r'^enum \{.*?^};',base,re.M|re.S).group()+'\n'+re.search(r'^static const float progress_motion_threshold_mm_.*?near_target_progress_threshold_mm_ = 0.5F;',base,re.M|re.S).group()
H=r'''
#include <assert.h>
#include <math.h>
#include <stddef.h>
#include <string.h>
#include "m0603_monitor.h"
#include "app_log.h"
static const char *TAG="test";
#include "constants.inc"
#include "decls.inc"
static drv_m0603_snapshot_t snapshot_;
static drv_m0603_config_t config_snapshot_;
static int lock_;
#define osal_critical_enter(p) ((void)(p))
#define osal_critical_exit(p) ((void)(p))
static unsigned trace[16],ntrace,seed=71;
static bool ok;
static unsigned rnd(void){seed=seed*1664525U+1013904223U;return seed;}
bool drv_m0603b223_motor_speed_loop_stall_stop(drv_m0603b223_speed_loop_stop_reason_t r){assert(ntrace<16);trace[ntrace++]=(unsigned)r+10;return ok;}
static void prv_record_motion_failure(drv_m0603_motion_failure_t f){if(snapshot_.motion_failure==DRV_M0603_MOTION_OK)snapshot_.motion_failure=f;}
static void latch_outer(void){snapshot_.outer_limit_reached=true;snapshot_.fault=false;}
#include "old.inc"
int main(void){
 m0603_monitor_t state={0};uint32_t now=UINT32_MAX-500;config_snapshot_.speed_loop_stall_bus_current_raw=700;
 config_snapshot_.outward_stall_position_um=150;config_snapshot_.outward_stall_confirm_ms=80;
 for(unsigned i=0;i<9000;++i){
  now+=10+rnd()%20;
  if(i%43==0){
    memset(&snapshot_,0,sizeof(snapshot_));snapshot_.online=true;snapshot_.origin_valid=true;snapshot_.speed_loop_active=true;
    snapshot_.moving=true;snapshot_.position_mm=120;snapshot_.target_mm=(rnd()>>16)%2?180:50;
    snapshot_.homing_active=(rnd()>>16)%5==0;snapshot_.raw_position_valid=true;snapshot_.bus_current_valid=true;
    reset_progress_tracking();reset_bus_stall_tracking();speed_recovery_requested_=false;stall_tracking_=false;
    motion_deceleration_um_=rnd()%2?40000:0;
    m0603_monitor_stop(&state,true);state.motion_deceleration_um=motion_deceleration_um_;
  }
  snapshot_.bus_current_sequence+=rnd()%2;snapshot_.bus_current_raw=(int16_t)(rnd()%1500);
  snapshot_.raw_position_ticks+=(rnd()>>16)%4;
  if((rnd()>>16)%8==0)snapshot_.position_mm+=0.1f;
  snapshot_.fault_code=(rnd()>>16)%15==0?8:0;ok=(rnd()>>16)%5!=0;
  const drv_m0603_snapshot_t before=snapshot_;
  ntrace=0;bool bus=detect_bus_stall();update_outward_stall(now,bus);update_generic_speed_loop_stall(bus);update_speed_loop_progress_stall(now);
  unsigned expected[16],n=ntrace;memcpy(expected,trace,n*sizeof(unsigned));drv_m0603_snapshot_t after=snapshot_;
  snapshot_=before;ntrace=0;
  m0603_monitor_input_t input={&before,&config_snapshot_,drv_m0603b223_motor_speed_loop_stall_stop,prv_record_motion_failure,latch_outer};
  m0603_monitor_step(&state,&input,now);
  assert(ntrace==n&&!memcmp(expected,trace,n*sizeof(unsigned)));
  assert(after.motion_failure==snapshot_.motion_failure&&after.outer_limit_reached==snapshot_.outer_limit_reached&&after.fault==snapshot_.fault);
#include "checks.inc"
 }
 return 0;
}
'''
with tempfile.TemporaryDirectory(prefix='od2-monitor-') as f:
 t=Path(f)
 for n,v in [('constants.inc',const),('decls.inc','\n'.join(decls)),('old.inc','\n'.join(defs)),('checks.inc','\n'.join(f'assert(state.{n}=={n}_);' for n in fields)),('h.c',H)]:(t/n).write_text(v,encoding='utf8')
 (t/'app_log.h').write_text('#pragma once\n'+''.join(f'#define APP_LOG{k}(tag,...) ((void)(tag))\n' for k in 'EWID'),encoding='utf8')
 cc=shutil.which('gcc') or shutil.which('clang');assert cc
 exe=t/'h.exe';inc=[t,D,D/'include',C/'common/contracts/include']
 subprocess.run([cc,'-std=c11','-Wall','-Wextra','-Werror','-Wno-unused-variable','-Wno-unused-function',*[f'-I{x}' for x in inc],str(t/'h.c'),str(D/'m0603_monitor.c'),'-lm','-o',str(exe)],check=True,timeout=45)
 subprocess.run([str(exe)],check=True,timeout=10)
print('PASS: 9000 old/new motor protection feedback rounds, matching stop actions, state and failure classification.')
