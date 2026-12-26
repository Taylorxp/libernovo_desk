'''Differential production homing, position and motion-curve state from pre-extraction baseline.'''
from pathlib import Path
import re,shutil,subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2];C=ROOT/'components';D=C/'drivers/m0603'
base=subprocess.check_output(['git','-c',f'safe.directory={ROOT.as_posix()}','-C',str(ROOT),'show','451dbb0:components/drivers/m0603/drv_m0603b223_motor.c'],encoding='utf8')
def fun(n):
 m=re.search(r'^static[^;\n]*\b'+n+r'\([^;]*?\)\s*\{.*?^}',base,re.M|re.S);assert m,n;return m.group()
defs=[fun(n) for n in ('sample_limit','prv_limit_confirmed','process_homing','position_sample_delta','position_delta_is_plausible','update_position_raw','desired_speed')]
constants=[]
for n in ('HOMING_LIMIT_DEBOUNCE_MS','HOMING_SETTLE_SAMPLES','TARGET_TOLERANCE_UM','POSITION_CREEP_MIN_SPEED_RAW','TRAVEL_UM','POSITION_TOLERANCE_UM','POSITION_FEEDBACK_MAX_GAP_MS','MOTOR_SPEED_RAW_PER_MINUTE','MICROMETERS_PER_REVOLUTION','POSITION_SCALE','DEFAULT_MAX_SPEED_RAW','HARD_MAX_SPEED_RAW'):
 constants.append(re.search(r'^#define '+n+r'\s+[^\n]+',base,re.M).group())
H=r'''
#include <assert.h>
#include <string.h>
#include "m0603_homing.h"
#include "m0603_feedback.h"
#include "m0603_motion.h"
#include "m0603_mode.h"
#include "m0603_config_sync.h"
#include "app_contracts.h"
#include "app_log.h"
#include "constants.inc"
static const char *TAG="test";
static struct {motor_homing_t homing;motor_position_t position;motor_motion_t motion;
 motor_control_t control;motor_config_sync_t config_sync;drv_m0603b223_telemetry_t telemetry;
 struct {uint32_t last_control_feedback_ms,last_position_ms;}comm;}motor_;
static unsigned trace[64],count,seed=921;
static bool raw_active,raw_valid,ready,ok;
static unsigned rng(void){seed=seed*1664525U+1013904223U;return seed;}
static void mark(unsigned v){assert(count<64);trace[count++]=v;}
static bool elapsed(uint32_t a,uint32_t b){return (int32_t)(a-b)>=0;}
static bool bsp_tray_limit_active(bool *a){*a=raw_active;return raw_valid;}
static bool homing_feedback_ready(uint32_t n){(void)n;return ready;}
static void prv_process_homing_recovery(uint32_t n){(void)n;mark(1);}
static void begin_limit_settle(uint32_t n){(void)n;mark(2);}
static bool retry_limit_settle(uint32_t n){(void)n;mark(3);return ok;}
static void fail_homing(const char *r){unsigned h=0;while(*r)h=h*31+(unsigned char)*r++;mark(h);}
static void begin_homing_seek(void){mark(4);}
static bool enqueue_control(int16_t n,bool b){mark(5);mark((unsigned)n);mark(b);return ok;}
static bool maintain_homing_brake(uint32_t n){(void)n;mark(6);return ok;}
static void resume_homing_seek(void){mark(7);}
static void confirm_origin(uint32_t n){(void)n;mark(8);}
static void restart_homing_after_feedback_error(uint32_t n){(void)n;mark(9);}
#include "old.inc"
static const m0603_homing_ops_t ops={prv_process_homing_recovery,begin_limit_settle,retry_limit_settle,fail_homing,
 begin_homing_seek,enqueue_control,maintain_homing_brake,resume_homing_seek,confirm_origin};
static unsigned save[64],n;
static void keep(void){n=count;memcpy(save,trace,n*sizeof(unsigned));count=0;}
static void equal(void){assert(count==n&&!memcmp(save,trace,n*sizeof(unsigned)));count=0;}
int main(void){
 for(unsigned i=0;i<6000;++i){
  memset(&motor_,0,sizeof(motor_));uint32_t now=rng();
  motor_.homing.phase=(rng()>>16)%7;motor_.homing.deadline_ms=now+(int32_t)(rng()%2000)-1000;
  motor_.homing.overall_deadline_ms=now+(int32_t)(rng()%2000)-1000;
  motor_.homing.stable_samples=(rng()>>16)%6;motor_.homing.last_stop_feedback_ms=now-rng()%200;
  motor_.homing.limit_read_failed=(rng()>>16)%5==0;motor_.homing.limit_filter_initialized=(rng()>>16)%2;
  motor_.homing.limit_candidate_active=(rng()>>16)%2;motor_.homing.limit_stable_active=(rng()>>16)%2;
  motor_.homing.limit_candidate_since_ms=now-rng()%100;motor_.homing.confirm_existing_limit=(rng()>>16)%2;
  motor_.motion.fault_latched=(rng()>>16)%5==0;motor_.control.mode_failed=(rng()>>16)%5==0;
  motor_.config_sync.config_sync_failed=(rng()>>16)%5==0;motor_.telemetry.control_valid=(rng()>>16)%2;
  motor_.telemetry.speed_raw=(int16_t)((rng()>>16)%50);motor_.comm.last_control_feedback_ms=now-rng()%200;
  motor_.motion.max_speed_raw=400;
  raw_active=(rng()>>16)%2;raw_valid=(rng()>>16)%5!=0;ready=(rng()>>16)%4!=0;ok=(rng()>>16)%3!=0;
  motor_homing_t homing=motor_.homing;
  sample_limit(now);
  bool active=m0603_homing_sample_limit(&homing,&(m0603_limit_sample_t){raw_valid,raw_active,now});
  assert(active==motor_.telemetry.limit_active&&memcmp(&homing,&motor_.homing,sizeof(homing))==0);
  m0603_homing_input_t hi={.ops=&ops,.limit_confirmed=prv_limit_confirmed(now),.fault_latched=motor_.motion.fault_latched,
   .mode_failed=motor_.control.mode_failed,.config_failed=motor_.config_sync.config_sync_failed,.feedback_ready=ready,
   .control_valid=motor_.telemetry.control_valid,.max_speed_raw=motor_.motion.max_speed_raw,.speed_raw=motor_.telemetry.speed_raw,
   .last_control_feedback_ms=motor_.comm.last_control_feedback_ms};
  count=0;process_homing(now);keep();m0603_homing_step(&homing,&hi,now);equal();
  assert(!memcmp(&homing,&motor_.homing,sizeof(homing)));
  motor_.motion.target_um=rng()%230001;motor_.motion.max_speed_raw=1+rng()%2100;
  motor_.motion.deceleration_um=(rng()>>16)%2?rng()%20000:0;motor_.motion.seek_retract_limit=(rng()>>16)%2;
  if((rng()>>16)%3==0)motor_.motion.target_um=0;
  motor_.motion.moving=true;motor_.telemetry.position_um=rng()%250001;
  motor_motion_t motion=motor_.motion;
  m0603_motion_input_t mi={motor_.telemetry.position_um,motor_.homing.limit_stable_active,prv_limit_confirmed(now),begin_limit_settle};
  count=0;int16_t v=desired_speed(now);keep();int16_t newv=m0603_motion_desired_speed(&motion,&mi,now);equal();
  assert(v==newv&&!memcmp(&motion,&motor_.motion,sizeof(motion)));
  motor_.position.has_last_position=(rng()>>16)%2;motor_.position.origin_valid=true;
  motor_.position.last_position_raw=rng()%32768;motor_.position.raw_ticks=(int64_t)rng()-2000000000;
  motor_.comm.last_position_ms=now-rng()%180;motor_.telemetry.mode=rng()%3;
  motor_position_t position=motor_.position;uint32_t ts=motor_.comm.last_position_ms;
  m0603b223_proto_telemetry_t fb={.position_raw=rng()%32768,.revolutions=(int16_t)(rng()%300)};
  m0603_position_input_t pi={.feedback=&fb,.now_ms=now,.mode=motor_.telemetry.mode,.max_speed_raw=motor_.motion.max_speed_raw};
  count=0;update_position_raw(&fb,now);bool restarted=count!=0;count=0;
  bool new_restart=m0603_feedback_position_update(&position,&ts,&pi);
  assert(restarted==new_restart&&ts==motor_.comm.last_position_ms&&!memcmp(&position,&motor_.position,sizeof(position)));
 }
 return 0;
}
'''
with tempfile.TemporaryDirectory(prefix='od2-motion-domains-') as f:
 t=Path(f);(t/'old.inc').write_text('\n'.join(defs),encoding='utf8');(t/'constants.inc').write_text('\n'.join(constants),encoding='utf8')
 (t/'h.c').write_text(H,encoding='utf8');(t/'app_log.h').write_text('#pragma once\n'+''.join(f'#define APP_LOG{k}(tag,...) ((void)(tag))\n' for k in 'EWID'),encoding='utf8')
 cc=shutil.which('gcc') or shutil.which('clang');assert cc
 exe=t/'h.exe';inc=[t,D,D/'include',C/'common/contracts/include']
 subprocess.run([cc,'-std=c11','-Wall','-Wextra','-Werror','-Wno-unused-variable',*[f'-I{x}' for x in inc],str(t/'h.c'),*[str(D/n) for n in ('m0603_homing.c','m0603_motion.c','m0603_feedback.c')],'-o',str(exe)],check=True,timeout=45)
 subprocess.run([str(exe)],check=True,timeout=10)
print('PASS: 6000 baseline-vs-new homing, debounce, motion-curve and encoder position sequences.')
