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


# Run the actual old and new coordinator entrypoints, not mocked transition callbacks.
# Only clock/IO/mode commands are fakes. Record the phase observed when each effect fires.
def source_fn(source, name):
    match = re.search(r"^(?:static )?[\w *]+\b" + name + r"\([^;\n]*\)\n\{.*?^\}", source, re.M | re.S)
    assert match, name
    return match.group()

OLD = subprocess.check_output(["git", "-c", f"safe.directory={ROOT.as_posix()}", "-C", str(ROOT),
                               "show", "a93fa9e:components/drivers/m0603/drv_m0603b223_motor.c"], encoding="utf8")
NEW = (D / "drv_m0603b223_motor.c").read_text(encoding="utf8")
assert not re.search(r"motor_\.homing\.\w+\s*(?:=(?!=)|\+=|-=|\+\+|--)", NEW)
assert not re.search(r"(?:\+\+|--)\s*motor_\.homing\.", NEW)
ENTRY = ("fail_homing", "confirm_origin", "prv_process_failed_homing", "prv_process_homing_recovery",
         "begin_limit_settle", "retry_limit_settle", "begin_homing_seek", "resume_homing_seek",
         "maintain_homing_brake", "restart_homing_after_feedback_error", "drv_m0603b223_motor_start_homing",
         "drv_m0603b223_motor_set_motion", "drv_m0603b223_motor_set_speed_limit_rpm", "drv_m0603b223_motor_stop",
         "drv_m0603b223_motor_clear_fault")
P = """
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "app_contracts.h"
#include "app_log.h"
#include "m0603_assist.h"
#include "m0603_config_sync.h"
#include "m0603_feedback.h"
#include "m0603_homing.h"
#include "m0603_mode.h"
#include "m0603_motion.h"
#include "m0603_transport.h"
#include "constants.inc"
#include "types.inc"
static const char *TAG="test";
static motor_state_t motor_;
static uint32_t now_;
static uint8_t order_[32], effects_;
static bool okay_, ready_, limit_;
static void effect(unsigned value){assert(effects_<sizeof(order_));order_[effects_++]=(uint8_t)(value*11U+motor_.homing.phase);}
static uint64_t osal_now_us(void){return (uint64_t)now_*1000U;}
static bool elapsed(uint32_t a,uint32_t b){return (int32_t)(a-b)>=0;}
static uint32_t homing_timeout_ms(void){return 26001U;}
static bool homing_feedback_ready(uint32_t t){(void)t;return ready_;}
static bool prv_limit_confirmed(uint32_t t){(void)t;return limit_;}
static bool current_mode_ready(void){return ready_;}
static bool stop_motion_safely(void){effect(1);return okay_;}
static void request_loop_mode(motor_loop_mode_t m,const char *r,uint32_t t){(void)r;(void)t;effect(2U+(unsigned)m);}
static void reset_config_sync_state(void){effect(6);}
static void reset_assist_tracking(void){effect(7);}
static void prv_disable_homing_motor(uint32_t t){(void)t;effect(8);}
static bool enqueue_control(int16_t v,bool b){assert(v==0);effect(b?9:10);return okay_;}
void m0603_tx_clear(motor_tx_queue_t *q){(void)q;effect(11);}
#include "case.inc"
int main(int argc,char **argv){
 assert(argc==2);
 FILE *result_file=fopen(argv[1],"wb");assert(result_file);
 for(unsigned action=0;action<15;action++)
 for(unsigned phase=0;phase<7;phase++)
 for(unsigned mask=0;mask<128;mask++){
  memset(&motor_,0,sizeof motor_);memset(order_,0,sizeof order_);effects_=0;
  now_=(mask&64)?UINT32_MAX-50U:5001U;okay_=mask&1;ready_=mask&2;limit_=mask&4;
  motor_.initialized=true;motor_.homing.phase=phase;
  motor_.homing.position_retract=mask&8;motor_.homing.confirm_existing_limit=mask&16;
  motor_.homing.deadline_ms=now_+((mask&32)?20U:0U);motor_.homing.overall_deadline_ms=now_+20000U;
  motor_.homing.last_brake_ms=now_-((mask&16)?100U:99U);
  motor_.homing.stable_samples=4;motor_.homing.settle_retry_count=(mask&32)?2:1;
  motor_.homing.limit_filter_initialized=true;motor_.homing.recovery_limit_armed=mask&16;
  motor_.homing.limit_candidate_active=limit_;motor_.homing.limit_stable_active=limit_;
  motor_.position.raw_valid=ready_;motor_.position.origin_valid=ready_;motor_.position.raw_ticks=65536;
  motor_.telemetry.online=true;motor_.telemetry.motor_enabled=!(mask&16);
  motor_.telemetry.control_valid=ready_;motor_.telemetry.speed_raw=(mask&8)?1:0;
  motor_.comm.last_position_ms=now_-((mask&32)?299U:300U);
  motor_.comm.last_control_feedback_ms=now_-1U;
  motor_.homing.last_stop_feedback_ms=now_-((mask&32)?2U:1U);
  motor_.config_sync.config_sync_done=true;
  motor_.control.last_mode_command_ms=now_-120U;
  drv_m0603b223_motion_request_t req={.settle_ms=50,.target_um=0,.seek_retract_limit=true};
  bool result=true;
  switch(action){
   case 0: fail_homing("test limit failure");break;
   case 1: confirm_origin(now_);break;
   case 2: prv_process_failed_homing(now_);break;
   case 3: prv_process_homing_recovery(now_);break;
   case 4: begin_limit_settle(now_);break;
   case 5: result=retry_limit_settle(now_);break;
   case 6: begin_homing_seek();break;
   case 7: resume_homing_seek();break;
   case 8: result=maintain_homing_brake(now_);break;
   case 9: restart_homing_after_feedback_error(now_);break;
   case 10:result=drv_m0603b223_motor_start_homing();break;
   case 11:result=drv_m0603b223_motor_set_motion(&req);break;
   case 12:result=drv_m0603b223_motor_set_speed_limit_rpm(60);break;
   case 13:result=drv_m0603b223_motor_stop();break;
   case 14:result=drv_m0603b223_motor_clear_fault();break;
  }
#ifdef OWNER_DIAGNOSTIC
  if(motor_.homing.phase!=phase){assert(motor_.homing.last_reason && *motor_.homing.last_reason);}
  if(action==0 && phase!=MOTOR_HOMING_FAILED)assert(!strcmp(motor_.homing.last_reason,"test limit failure"));
#endif
  /* Reason is new and can be a literal at a different address in each process. */
  motor_.homing.last_reason=NULL;
  assert(fwrite(&result,sizeof result,1,result_file)==1);
  assert(fwrite(&motor_,sizeof motor_,1,result_file)==1);
  assert(fwrite(order_,sizeof order_,1,result_file)==1);
 }
 assert(!fclose(result_file));
 return 0;
}
"""
with tempfile.TemporaryDirectory(prefix="od2-homing-owner-") as folder:
    folder = Path(folder)
    (folder / "h.c").write_text(P, encoding="utf8")
    (folder / "app_log.h").write_text("#pragma once\n#include <stdio.h>\n" + "".join(
        f"#define APP_LOG{k}(tag,...) do {{ (void)(tag); if(0) (void)printf(__VA_ARGS__); }} while(0)\n" for k in "EWID"), encoding="utf8")
    defines = re.findall(r"^#define (?:HOMING_SETTLE_TOUT_MS|HOMING_BRAKE_RETRY_MS|HOMING_SETTLE_RETRY_MAX|"
                         r"POSITION_TIMEOUT_MS|TRAVEL_UM|TARGET_SETTLE_MS|CONTROL_RETRY_MS|NORMAL_MAX_SPEED_RPM|"
                         r"SPEED_PI_SEGMENT_COUNT)\s+[^\n]+", OLD, re.M)
    (folder / "constants.inc").write_text("\n".join(defines), encoding="utf8")
    (folder / "types.inc").write_text(OLD[OLD.index("typedef struct motor_comm "):OLD.index("static motor_state_t motor_;")],
                                      encoding="utf8")
    def execute(source, candidate):
        entries = list(ENTRY) if candidate else ["homing_phase_active", *ENTRY]
        (folder / "case.inc").write_text("\n".join(source_fn(source, n) for n in entries), encoding="utf8")
        exe = folder / ("owner.exe" if candidate else "baseline.exe")
        subprocess.run([cc, "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-variable",
                        *(["-DOWNER_DIAGNOSTIC"] if candidate else []),
                        *[f"-I{x}" for x in (folder, D, D/"include", C/"common/contracts/include")],
                        str(folder/"h.c"), str(D/"m0603_homing.c"), "-o", str(exe)], check=True, timeout=45)
        records = exe.with_suffix(".bin")
        subprocess.run([str(exe), str(records)], check=True, timeout=15)
        return records
    reference, actual = execute(OLD, False), execute(NEW, True)
    size = reference.stat().st_size
    cases = 15*7*128
    assert size == actual.stat().st_size and size > 0 and size % cases == 0
    width = size // cases
    with reference.open("rb") as expected, actual.open("rb") as candidate:
        for vector in range(cases):
            assert expected.read(width) == candidate.read(width), divmod(vector, 7*128)
print("PASS: 13,440 coordinator transition vectors: state, results, IO order, wraparound, STOP/recovery and diagnostic cause.")
