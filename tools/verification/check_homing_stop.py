'''Host exercise of production motor mailbox and keyboard startup/stop interlock.'''
from pathlib import Path
import shutil, subprocess, tempfile
C=Path(__file__).resolve().parents[2]/'components'
H=r'''
#include <assert.h>
#include "m0603_link_mailbox.h"
#include "keyboard_service.h"
#include "osal_api.h"
static unsigned homes,stops,targets;
static bool allow=true;
static keyboard_service_snapshot_t sample={.online=true,.position_mm=-1};
app_status_t start(void *p){(void)p;return APP_OK;}
void shutdown(void *p){(void)p;}
app_status_t home(void *p){(void)p;++homes;return APP_OK;}
app_status_t stop(void *p){(void)p;++stops;return allow?APP_OK:APP_FAIL;}
app_status_t target(void *p,int32_t um){(void)p;(void)um;++targets;return APP_OK;}
bool snapshot(void *p,keyboard_service_snapshot_t *out){(void)p;*out=sample;return true;}
void osal_critical_enter(osal_critical_t *p){(void)p;}
void osal_critical_exit(osal_critical_t *p){(void)p;}
osal_ticks_t osal_tick_count(void){return 0;}
uint32_t osal_ticks_to_ms(osal_ticks_t t){return t;}
const char *app_status_name(app_status_t s){(void)s;return "test";}
static const keyboard_service_driver_ops_t ops={.start=start,.stop=shutdown,.home=home,.stop_motion=stop,.emergency_stop=stop,.set_target_um=target,.get_snapshot=snapshot};
static const keyboard_service_driver_t drv={.identifier="fake",.command_max_mm=225,.structural_max_mm=230,.ops=&ops};
static void keyboard_test(void){
 assert(keyboard_service_start(&drv)==APP_OK);
 keyboard_service_tick(1000);assert(homes==1&&keyboard_service_is_homing());
 allow=false;assert(keyboard_service_emergency_stop()==APP_FAIL&&keyboard_service_is_homing());
 allow=true;assert(keyboard_service_handle(&(app_command_t){.type=APP_CMD_KEYBOARD_EMERGENCY_STOP})==APP_OK);
 for(unsigned t=2000;t<10000;t+=1000)keyboard_service_tick(t);
 assert(homes==1&&stops==2&&!keyboard_service_is_homing());
 assert(keyboard_service_set_target_mm(10)==APP_ERR_INVALID_STATE&&!targets);
 /* A raw controller mode bit is diagnostic only; it cannot unlock a canceled home. */
 sample.origin_valid=true;sample.position_mm=0;sample.current_loop_active=true;sample.idle_mode_verified=false;
 keyboard_service_tick(10000);assert(keyboard_service_set_target_mm(10)==APP_ERR_INVALID_STATE&&!targets);
 /* An alternate device may confirm the idle mode without implementing a current loop. */
 sample.current_loop_active=false;sample.idle_mode_verified=true;
 keyboard_service_tick(11000);assert(keyboard_service_set_target_mm(10)==APP_OK&&targets==1);
 assert(keyboard_service_handle(&(app_command_t){.type=APP_CMD_KEYBOARD_HOME})==APP_OK&&homes==2);
 sample.origin_valid=false;sample.idle_mode_verified=false;
 keyboard_service_tick(12000);assert(keyboard_service_is_homing());
 keyboard_service_stop();
}
static void mailbox_test(void){
 m0603_link_mailbox_t m={0};
 const link_command_t t={.type=LINK_COMMAND_TARGET,.value=1},t2={.type=LINK_COMMAND_TARGET,.value=2},
  s={.type=LINK_COMMAND_STOP},e={.type=LINK_COMMAND_EMERGENCY_STOP},c={.type=LINK_COMMAND_CONFIG_SET},
  h={.type=LINK_COMMAND_HOME},f={.type=LINK_COMMAND_CLEAR_FAULT};
 assert(m0603_link_mailbox_submit(&m,&t,false)==APP_OK);
 assert(m0603_link_mailbox_submit(&m,&c,false)==APP_ERR_NOT_FINISHED);
 assert(m0603_link_mailbox_submit(&m,&t2,false)==APP_OK);
 assert(m0603_link_mailbox_take(&m,false).value==2);
 assert(m0603_link_mailbox_submit(&m,&h,false)==APP_OK);
 assert(m0603_link_mailbox_submit(&m,&e,true)==APP_OK && m.normal.type==LINK_COMMAND_NONE);
 assert(m0603_link_mailbox_submit(&m,&s,true)==APP_OK && m.urgent.type==LINK_COMMAND_EMERGENCY_STOP);
 assert(m0603_link_mailbox_submit(&m,&f,true)==APP_ERR_INVALID_ARG);
 assert(m0603_link_mailbox_submit(&m,&h,false)==APP_ERR_INVALID_STATE);
 assert(m0603_link_mailbox_take(&m,false).type==LINK_COMMAND_EMERGENCY_STOP);
 assert(m0603_link_mailbox_submit(&m,&t,false)==APP_ERR_INVALID_STATE);
 assert(m0603_link_mailbox_take(&m,false).type==LINK_COMMAND_NONE);
 m0603_link_mailbox_finish_stop(&m);
 assert(m0603_link_mailbox_submit(&m,&c,false)==APP_OK);
 assert(m0603_link_mailbox_submit(&m,&s,true)==APP_OK && m.normal.type==LINK_COMMAND_CONFIG_SET);
 assert(m0603_link_mailbox_take(&m,false).type==LINK_COMMAND_STOP);
 m0603_link_mailbox_finish_stop(&m);
 assert(m0603_link_mailbox_take(&m,false).type==LINK_COMMAND_CONFIG_SET);
}
int main(void){keyboard_test();mailbox_test();return 0;}
'''
with tempfile.TemporaryDirectory(prefix='od2-homing-') as folder:
 t=Path(folder)
 (t/'h.c').write_text(H,encoding='utf8')
 (t/'esp_err.h').write_text('#pragma once\ntypedef int esp_err_t;\n',encoding='utf8')
 (t/'app_log.h').write_text('#pragma once\n'+''.join(f'#define APP_LOG{k}(tag,...) ((void)(tag))\n' for k in 'EWID'),encoding='utf8')
 cc=shutil.which('gcc') or shutil.which('clang')
 assert cc
 inc=[t,C/'drivers/m0603',*C.rglob('include')]
 exe=t/'h.exe'
 subprocess.run([cc,'-std=c11','-Wall','-Wextra','-Werror','-Wno-unused-variable',*[f'-I{x}' for x in inc],str(t/'h.c'),str(C/'drivers/m0603/m0603_link_mailbox.c'),str(C/'application/domain_services/keyboard_service.c'),str(C/'common/contracts/app_contracts_legacy.c'),'-lm','-o',str(exe)],check=True,timeout=40)
 subprocess.run([str(exe)],check=True,timeout=10)
print('PASS: real keyboard homing-stop latch and mailbox overwrite/urgent barriers.')
