'''Compare new actual mode and parameter-sync transitions to the pre-extraction driver.'''
from pathlib import Path
from legacy_names import rename_legacy_source
import re,shutil,subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
C=ROOT/'components';D=C/'drivers/m0603'
baseline=rename_legacy_source(subprocess.check_output(['git','-c',f'safe.directory={ROOT.as_posix()}','-C',str(ROOT),'show','02dc7df:components/drivers/m0603/drv_m0603b223_motor.c'],encoding='utf8'))
def fun(n):
 m=re.search(r'^static[^;\n]*\b'+n+r'\([^;]*?\)\s*\{.*?^}',baseline,re.M|re.S)
 assert m,n;return m.group()
old=re.search(r'^typedef struct motor_control \{.*?^}\s*motor_control_t;',baseline,re.M|re.S).group().replace('struct motor_control {','struct old_motor_control {').replace('motor_control_t;','old_motor_control_t;')
names=('request_loop_mode','log_current_loop_restored','process_mode_control','get_config_selector','reset_config_sync_state','process_config_sync')
defs=[fun(n) for n in names]
defs[-1]=defs[-1].replace('process_config_sync(','baseline_config_sync(',1)
constants=[]
for n in ('MOTOR_ID','MODE_COMMAND_RETRY_MS','MODE_COMMAND_RETRY_MAX','CURRENT_MODE_CONFIRM_TIMEOUT_MS','MODE_SWITCH_POWER_OFF_DELAY_MS','MODE_FAILED_RETRY_MS','ID_SETTLE_MS','SPEED_PI_SEGMENT_COUNT','SPEED_PI_CONFIG_RETRY_MS','SPEED_PI_CONFIG_RETRY_MAX'):
 constants.append(re.search(r'^#define '+n+r'\s+[^\n]+',baseline,re.M).group())
H=r'''
#include <assert.h>
#include <string.h>
#include <stddef.h>
#include "m0603_mode.h"
#include "m0603_config_sync.h"
#include "app_log.h"
static const char *TAG="test";
#include "constants.inc"
#include "oldtype.inc"
enum {MOTOR_HOMING_FAILED=5};
static struct {
 old_motor_control_t control;
 drv_m0603b223_telemetry_t telemetry;
 drv_m0603_config_t config;
 struct {unsigned phase;} homing;
 struct {bool fault_latched;} motion;
 struct {unsigned id_frames_pending;bool id_write_failed;uint32_t id_done_ms;int tx;} comm;
} motor_;
static unsigned trace[64],ntrace;
static bool sdk_ok,contains;
static void mark(unsigned v){ assert(ntrace<64);trace[ntrace++]=v; }
static bool elapsed(uint32_t n,uint32_t d){return (int32_t)(n-d)>=0;}
static void m0603_tx_clear(int *q){(void)q;mark(1);}
static bool m0603_tx_contains_action(int *q,uint8_t id,uint8_t cmd,uint8_t arg){(void)q;(void)id;(void)cmd;(void)arg;mark(2);return contains;}
static bool enqueue_motor_action(m0603b223_proto_motor_action_t a){mark(100+a);return sdk_ok;}
static bool enqueue_mode(m0603b223_proto_mode_t m){mark(200+m);return sdk_ok;}
static bool stop_motion_safely(void){mark(3);return sdk_ok;}
static void process_config_sync(uint32_t n){(void)n;mark(4);}
static bool uart_log_enabled(void){return false;}
static bool enqueue_speed_pi_config(const m0603b223_speed_pi_config_t *r){
 mark(500+r->segment*2+r->integral);mark(r->value);return sdk_ok;
}
#include "old.inc"
static void clear(void){m0603_tx_clear(NULL);}
static bool queued(void){return m0603_tx_contains_action(NULL,1,0,0);}
static const m0603_mode_ops_t ops={clear,queued,enqueue_motor_action,enqueue_mode,stop_motion_safely,process_config_sync};
static unsigned rng=91;
static unsigned rnd(void){rng=rng*1664525U+1013904223U;return rng;}
#define SAME(f) assert(motor_.control.f==mode.f)
#define SAMECFG(f) assert(motor_.control.f==sync.f)
static void parity_mode(motor_control_t mode,drv_m0603b223_telemetry_t t){
 SAME(confirmed_mode);SAME(desired_mode);SAME(mode_requested_ms);SAME(last_mode_command_ms);SAME(mode_failed_since_ms);
 SAME(mode_retry_count);SAME(mode_failed);SAME(mode_switch_phase);SAME(mode_switch_started_ms);
 assert(t.mode_ready==motor_.telemetry.mode_ready);
}
static void parity_cfg(motor_config_sync_t sync){
 SAMECFG(config_index);SAMECFG(config_retry_count);SAMECFG(last_config_command_ms);
 SAMECFG(config_command_pending);SAMECFG(config_sync_done);SAMECFG(config_sync_failed);
}
int main(void){
 for(unsigned i=0;i<8000;++i){
  memset(&motor_,0,sizeof(motor_));uint32_t now=rnd();
  motor_control_t mode={.confirmed_mode=rnd()%3,.desired_mode=rnd()%3,.mode_requested_ms=now-rnd()%700,
    .last_mode_command_ms=now-rnd()%700,.mode_failed_since_ms=now-rnd()%1000,.mode_retry_count=rnd()%5,
    .mode_failed=rnd()%2,.mode_switch_phase=rnd()%7,.mode_switch_started_ms=now-rnd()%100};
  motor_.control.confirmed_mode=mode.confirmed_mode;motor_.control.desired_mode=mode.desired_mode;
  motor_.control.mode_requested_ms=mode.mode_requested_ms;motor_.control.last_mode_command_ms=mode.last_mode_command_ms;
  motor_.control.mode_failed_since_ms=mode.mode_failed_since_ms;motor_.control.mode_retry_count=mode.mode_retry_count;
  motor_.control.mode_failed=mode.mode_failed;motor_.control.mode_switch_phase=mode.mode_switch_phase;
  motor_.control.mode_switch_started_ms=mode.mode_switch_started_ms;
  motor_.telemetry.motor_enabled=(rnd()>>16)%2;motor_.telemetry.mode=(rnd()>>16)%3;motor_.telemetry.mode_ready=(rnd()>>16)%2;
  motor_.homing.phase=(rnd()>>16)%7;motor_.motion.fault_latched=(rnd()>>16)%2;
  motor_.comm.id_frames_pending=(rnd()>>16)%3==0;motor_.comm.id_write_failed=(rnd()>>16)%5==0;
  motor_.comm.id_done_ms=now-rnd()%100;motor_.control.config_sync_done=(rnd()>>16)%2;
  drv_m0603b223_telemetry_t t=motor_.telemetry;
  m0603_mode_context_t context={.state=&mode,.telemetry=&t,.ops=&ops,.homing_failed=motor_.homing.phase==MOTOR_HOMING_FAILED,
   .id_busy=motor_.comm.id_frames_pending||motor_.comm.id_write_failed,.fault_latched=motor_.motion.fault_latched,
   .config_sync_done=motor_.control.config_sync_done,.id_done_ms=motor_.comm.id_done_ms};
  sdk_ok=(rnd()>>16)%3!=0;contains=(rnd()>>16)%2;
  motor_loop_mode_t request=rnd()%3;unsigned oldtrace[64],count;
  ntrace=0;request_loop_mode(request,"diff",now);count=ntrace;memcpy(oldtrace,trace,count*sizeof(unsigned));
  ntrace=0;m0603_mode_request(&context,&(m0603_mode_request_t){request,"diff",now});
  assert(ntrace==count&&!memcmp(trace,oldtrace,count*sizeof(unsigned)));parity_mode(mode,t);
  ntrace=0;process_mode_control(now+100);count=ntrace;memcpy(oldtrace,trace,count*sizeof(unsigned));
  ntrace=0;m0603_mode_step(&context,now+100);
  assert(ntrace==count&&!memcmp(trace,oldtrace,count*sizeof(unsigned)));parity_mode(mode,t);
  motor_config_sync_t sync={.config_index=rnd()%18,.config_retry_count=rnd()%5,.last_config_command_ms=now-rnd()%400,
    .config_command_pending=(rnd()>>16)%2,.config_sync_done=(rnd()>>16)%2,.config_sync_failed=(rnd()>>16)%2};
  motor_.control.config_index=sync.config_index;motor_.control.config_retry_count=sync.config_retry_count;
  motor_.control.last_config_command_ms=sync.last_config_command_ms;motor_.control.config_command_pending=sync.config_command_pending;
  motor_.control.config_sync_done=sync.config_sync_done;motor_.control.config_sync_failed=sync.config_sync_failed;
  for(unsigned j=0;j<8;++j){motor_.config.speed_i_num[j]=rnd()%10000;motor_.config.speed_p_num[j]=rnd();}
  m0603_config_sync_context_t cfg={.state=&sync,.config=&motor_.config,.motor_id=1,.send=enqueue_speed_pi_config,.stop=stop_motion_safely};
  ntrace=0;baseline_config_sync(now);count=ntrace;memcpy(oldtrace,trace,count*sizeof(unsigned));
  ntrace=0;m0603_config_sync_step(&cfg,now);assert(ntrace==count&&!memcmp(trace,oldtrace,count*sizeof(unsigned)));parity_cfg(sync);
  reset_config_sync_state();m0603_config_sync_reset(&sync);parity_cfg(sync);
 }
 motor_config_sync_t sync={.config_index=3,.config_command_pending=true,.config_retry_count=1};
 m0603_config_sync_accept(&sync,0x52);assert(sync.config_index==3&&sync.config_command_pending);
 m0603_config_sync_accept(&sync,0x53);assert(sync.config_index==4&&!sync.config_command_pending&&!sync.config_retry_count);
 return 0;
}
'''
with tempfile.TemporaryDirectory(prefix='od2-mode-') as f:
 t=Path(f);(t/'old.inc').write_text('\n'.join(defs),encoding='utf8');(t/'oldtype.inc').write_text(old,encoding='utf8')
 (t/'constants.inc').write_text('\n'.join(constants),encoding='utf8');(t/'h.c').write_text(H,encoding='utf8')
 (t/'app_log.h').write_text('#pragma once\n'+''.join(f'#define APP_LOG{k}(tag,...) ((void)(tag))\n' for k in 'EWID'),encoding='utf8')
 cc=shutil.which('gcc') or shutil.which('clang');assert cc
 exe=t/'h.exe';inc=[t,D,D/'include',C/'common/contracts/include']
 subprocess.run([cc,'-std=c11','-Wall','-Wextra','-Werror','-Wno-unused-variable','-Wno-unused-parameter',*[f'-I{x}' for x in inc],str(t/'h.c'),str(D/'m0603_mode.c'),str(D/'m0603_config_sync.c'),'-o',str(exe)],check=True,timeout=45)
 subprocess.run([str(exe)],check=True,timeout=10)
print('PASS: 8000 baseline-vs-new mode and PI-sync sequences; state and emitted action order identical.')
