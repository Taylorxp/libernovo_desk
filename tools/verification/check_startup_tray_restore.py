'''Actual Core restore scheduling and Keyboard domain startup using fake device/clock/persistence.'''
from pathlib import Path
from state_fixtures import read_fixture_source
import re,shutil,subprocess,tempfile
C=Path(__file__).resolve().parents[2]/'components'
core=read_fixture_source((C/'application/core/app_control.c'))
parts=[re.search(r'^static [A-Za-z_]\w*[ \t]+\b'+name+r'\s*\([^;{}]*\)\s*\{.*?^}',core,re.M|re.S).group() for name in ('apply_restored_tray_speed','service_startup_restore')]
H=r'''
#include <assert.h>
#include <math.h>
#include "app_control_settings.h"
#include "follow_service.h"
#include "keyboard_service.h"
#include "osal_api.h"
#define APP_LOGI(tag,...) ((void)(tag))
#define APP_LOGW(tag,...) ((void)(tag))
static const char *TAG="restore";
static app_control_settings_t settings_;
static bool maintenance_active_,controls_idle=true,follow_active,pressure_blocked;
static unsigned homes,stops,targets,speed_calls,writes,pressure_checks;
static uint16_t last_rpm;
static app_status_t speed_result;
static keyboard_service_snapshot_t sample={.online=true,.position_mm=-1};
app_status_t start(void *p){(void)p;return APP_OK;}
void shutdown(void *p){(void)p;}
app_status_t home(void *p){(void)p;++homes;return APP_OK;}
app_status_t stop(void *p){(void)p;++stops;return APP_OK;}
app_status_t target(void *p,int32_t um){(void)p;(void)um;++targets;return APP_OK;}
app_status_t speed(void *p,uint16_t rpm){(void)p;++speed_calls;last_rpm=rpm;return speed_result;}
bool snapshot(void *p,keyboard_service_snapshot_t *out){(void)p;*out=sample;return true;}
void osal_critical_enter(osal_critical_t *p){(void)p;}
void osal_critical_exit(osal_critical_t *p){(void)p;}
osal_ticks_t osal_tick_count(void){return 0;}
uint32_t osal_ticks_to_ms(osal_ticks_t t){return t;}
const char *app_status_name(app_status_t s){(void)s;return "test";}
static bool submit(const app_persist_request_t *r){(void)r;++writes;return true;}
static bool pressure_controls_are_idle(void){return controls_idle;}
static bool pressure_guard_blocks_command(const app_command_t *c){assert(c->type==APP_CMD_KEYBOARD_SPEED);++pressure_checks;return pressure_blocked;}
follow_schedule_mode_t follow_service_schedule_mode(void){return follow_active?APP_FOLLOW_SCHEDULE_ACTIVE:APP_FOLLOW_SCHEDULE_OFF;}
static const keyboard_service_driver_ops_t ops={.start=start,.stop=shutdown,.home=home,.stop_motion=stop,
 .emergency_stop=stop,.set_target_um=target,.set_speed_rpm=speed,.get_snapshot=snapshot};
static const keyboard_service_driver_t drv={.identifier="fake",.command_max_mm=225,.structural_max_mm=230,.ops=&ops};
#include "core.inc"
static void run_tick(uint32_t now,bool pressure){
 if(sample.origin_valid){sample.position_sampled_ms=now;sample.velocity_sampled_ms=now;}
 keyboard_service_tick(now);keyboard_service_snapshot_t k={0};assert(keyboard_service_snapshot(&k));
 service_startup_restore(&k,pressure,now);
}
static void arm(uint16_t rpm,uint32_t now){
 const app_control_config_t conf={.keyboard_speed_rpm=rpm};
 app_control_settings_init(&settings_,&conf,submit);
 app_control_settings_online(&settings_,true);
 app_control_settings_restore_begin(&settings_,now,apply_restored_tray_speed);
}
int main(void){
 assert(keyboard_service_start(&drv)==APP_OK);arm(143,0);
 assert(settings_.tray_restore.state==APP_TRAY_RESTORE_PENDING&&!settings_.scalars[APP_SCALAR_TRAY_SPEED-1U].applied_valid);
 run_tick(1000,false);assert(homes==1&&keyboard_service_is_homing()&&!speed_calls);
 const app_command_t user={.type=APP_CMD_KEYBOARD_SPEED,.int_value=100};
 assert(keyboard_service_handle(&user)==APP_ERR_INVALID_STATE&&!speed_calls);
 run_tick(150000,false);assert(settings_.tray_restore.state==APP_TRAY_RESTORE_PENDING&&!settings_.tray_restore.attempts&&!speed_calls);
 unsigned prior_homes=homes;
 assert(keyboard_service_handle(&(app_command_t){.type=APP_CMD_KEYBOARD_EMERGENCY_STOP})==APP_OK);
 run_tick(151000,false);assert(stops==1&&homes==prior_homes&&!speed_calls&&!keyboard_service_is_homing());
 assert(!keyboard_service_is_ready()); /* canceled homing still needs a real origin */
 assert(keyboard_service_handle(&(app_command_t){.type=APP_CMD_KEYBOARD_HOME})==APP_OK);
 sample.origin_valid=true;sample.position_mm=0;sample.idle_mode_verified=true;
 maintenance_active_=true;run_tick(152000,false);
 assert(keyboard_service_is_ready()&&!keyboard_service_is_homing()&&!speed_calls);
 maintenance_active_=false;run_tick(152001,true);assert(!speed_calls);
 controls_idle=false;run_tick(152002,false);assert(!speed_calls);controls_idle=true;
 follow_active=true;run_tick(152003,false);assert(!speed_calls);follow_active=false;
 settings_.pending=true;run_tick(152004,false);assert(!speed_calls);settings_.pending=false;
 keyboard_service_snapshot_t stale={0};assert(keyboard_service_snapshot(&stale));
 service_startup_restore(&stale,false,153000);assert(!speed_calls);
 speed_result=APP_ERR_NOT_FINISHED;run_tick(153000,false);
 assert(speed_calls==1&&last_rpm==143&&settings_.tray_restore.attempts==1&&settings_.tray_restore.last_error==APP_ERR_NOT_FINISHED);
 assert(!settings_.scalars[APP_SCALAR_TRAY_SPEED-1U].applied_valid&&!writes);
 run_tick(153499,false);assert(speed_calls==1);
 speed_result=APP_OK;run_tick(153500,false);
 assert(speed_calls==2&&settings_.tray_restore.state==APP_TRAY_RESTORE_APPLIED&&settings_.tray_restore.last_error==APP_OK);
 assert(settings_.scalars[APP_SCALAR_TRAY_SPEED-1U].applied_valid&&settings_.scalars[APP_SCALAR_TRAY_SPEED-1U].applied==143);
 assert(!settings_.scalars[APP_SCALAR_TRAY_SPEED-1U].save_attempted&&!writes);
 run_tick(160000,false);assert(speed_calls==2&&!targets);

 /* Fresh user-applied speed owns the intent even if its save is not yet settled. */
 arm(140,160000);assert(keyboard_service_handle(&user)==APP_OK&&speed_calls==3&&last_rpm==100);
 app_control_settings_applied(&settings_,user.type,(uint16_t)user.int_value);
 assert(settings_.tray_restore.state==APP_TRAY_RESTORE_SUPERSEDED);
 run_tick(161000,false);assert(speed_calls==3&&last_rpm==100&&!writes);

 /* Explicit failure after bounded actual attempts; no blind retry every Control tick. */
 arm(120,161000);speed_result=APP_ERR_INVALID_STATE;unsigned before=speed_calls;
 for(unsigned i=0;i<5;i++){run_tick(161000+i*500,false);run_tick(161001+i*500,false);}
 assert(speed_calls==before+5&&settings_.tray_restore.attempts==5&&settings_.tray_restore.state==APP_TRAY_RESTORE_FAILED);
 assert(settings_.tray_restore.last_error==APP_ERR_INVALID_STATE&&!settings_.scalars[APP_SCALAR_TRAY_SPEED-1U].applied_valid);
 speed_result=APP_OK;run_tick(170000,false);assert(speed_calls==before+5&&!writes);
 arm(121,170000);speed_result=APP_ERR_NOT_SUPPORTED;run_tick(170000,false);
 assert(settings_.tray_restore.state==APP_TRAY_RESTORE_FAILED&&settings_.tray_restore.attempts==1);
 arm(122,170001);app_control_settings_restore_cancel(&settings_);
 run_tick(171000,false);assert(settings_.tray_restore.state==APP_TRAY_RESTORE_CANCELED&&settings_.tray_restore.attempts==0);
 assert(!writes&&!targets);
 keyboard_service_stop();return 0;
}
'''
with tempfile.TemporaryDirectory(prefix='od2-startup-restore-') as folder:
 t=Path(folder)
 (t/'h.c').write_text(H,encoding='utf8')
 (t/'core.inc').write_text('\n'.join(parts),encoding='utf8')
 (t/'esp_err.h').write_text('#pragma once\ntypedef int esp_err_t;\n',encoding='utf8')
 (t/'app_log.h').write_text('#pragma once\n'+''.join(f'#define APP_LOG{k}(tag,...) ((void)(tag))\n' for k in 'EWID'),encoding='utf8')
 cc=shutil.which('gcc') or shutil.which('clang');assert cc
 inc=[t,C/'application/core',*C.rglob('include')]
 exe=t/'h.exe'
 files=[C/'application/core/app_control_settings.c',C/'application/core/command_traits.c',C/'application/domain_services/keyboard_service.c',C/'common/contracts/app_contracts_legacy.c']
 subprocess.run([cc,'-std=c11','-Wall','-Wextra','-Werror','-Wno-unused-variable',*[f'-I{x}' for x in inc],str(t/'h.c'),*[str(f) for f in files],'-lm','-o',str(exe)],check=True,timeout=45)
 subprocess.run([str(exe)],check=True,timeout=15)
print('PASS: real Keyboard WAIT_READY/homing/stop/ready and Core deferred restore; blocked gates, bounded retries, user supersession, no NVS or motion output.')
