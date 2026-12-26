'''Host exercise of production motor mailbox and keyboard startup/stop interlock.'''
from pathlib import Path
import shutil, subprocess, tempfile
C=Path(__file__).resolve().parents[2]/'components'
H=r'''
#include <assert.h>
#include "m0603_link_mailbox.h"
#include "od2_keyboard.h"
#include "osal_api.h"
static unsigned homes,stops,targets;
static bool allow=true;
static od2_keyboard_snapshot_t sample={.online=true,.position_mm=-1};
od2_status_t start(void *p){(void)p;return OD2_OK;}
void shutdown(void *p){(void)p;}
od2_status_t home(void *p){(void)p;++homes;return OD2_OK;}
od2_status_t stop(void *p){(void)p;++stops;return allow?OD2_OK:OD2_FAIL;}
od2_status_t target(void *p,int32_t um){(void)p;(void)um;++targets;return OD2_OK;}
bool snapshot(void *p,od2_keyboard_snapshot_t *out){(void)p;*out=sample;return true;}
void osal_critical_enter(osal_critical_t *p){(void)p;}
void osal_critical_exit(osal_critical_t *p){(void)p;}
osal_ticks_t osal_tick_count(void){return 0;}
uint32_t osal_ticks_to_ms(osal_ticks_t t){return t;}
const char *od2_status_name(od2_status_t s){(void)s;return "test";}
static const od2_keyboard_driver_ops_t ops={.start=start,.stop=shutdown,.home=home,.stop_motion=stop,.emergency_stop=stop,.set_target_um=target,.get_snapshot=snapshot};
static const od2_keyboard_driver_t drv={.identifier="fake",.command_max_mm=225,.structural_max_mm=230,.ops=&ops};
static void keyboard_test(void){
 assert(od2_keyboard_start(&drv)==OD2_OK);
 od2_keyboard_tick(1000);assert(homes==1&&od2_keyboard_is_homing());
 allow=false;assert(od2_keyboard_emergency_stop()==OD2_FAIL&&od2_keyboard_is_homing());
 allow=true;assert(od2_keyboard_handle(&(od2_command_t){.type=OD2_CMD_KEYBOARD_EMERGENCY_STOP})==OD2_OK);
 for(unsigned t=2000;t<10000;t+=1000)od2_keyboard_tick(t);
 assert(homes==1&&stops==2&&!od2_keyboard_is_homing());
 assert(od2_keyboard_set_target_mm(10)==OD2_ERR_INVALID_STATE&&!targets);
 /* A raw controller mode bit is diagnostic only; it cannot unlock a canceled home. */
 sample.origin_valid=true;sample.position_mm=0;sample.current_loop_active=true;sample.idle_mode_verified=false;
 od2_keyboard_tick(10000);assert(od2_keyboard_set_target_mm(10)==OD2_ERR_INVALID_STATE&&!targets);
 /* An alternate device may confirm the idle mode without implementing a current loop. */
 sample.current_loop_active=false;sample.idle_mode_verified=true;
 od2_keyboard_tick(11000);assert(od2_keyboard_set_target_mm(10)==OD2_OK&&targets==1);
 assert(od2_keyboard_handle(&(od2_command_t){.type=OD2_CMD_KEYBOARD_HOME})==OD2_OK&&homes==2);
 sample.origin_valid=false;sample.idle_mode_verified=false;
 od2_keyboard_tick(12000);assert(od2_keyboard_is_homing());
 od2_keyboard_stop();
}
static void mailbox_test(void){
 m0603_link_mailbox_t m={0};
 const link_command_t t={.type=LINK_COMMAND_TARGET,.value=1},t2={.type=LINK_COMMAND_TARGET,.value=2},
  s={.type=LINK_COMMAND_STOP},e={.type=LINK_COMMAND_EMERGENCY_STOP},c={.type=LINK_COMMAND_CONFIG_SET},
  h={.type=LINK_COMMAND_HOME},f={.type=LINK_COMMAND_CLEAR_FAULT};
 assert(m0603_link_mailbox_submit(&m,&t,false)==OD2_OK);
 assert(m0603_link_mailbox_submit(&m,&c,false)==OD2_ERR_NOT_FINISHED);
 assert(m0603_link_mailbox_submit(&m,&t2,false)==OD2_OK);
 assert(m0603_link_mailbox_take(&m,false).value==2);
 assert(m0603_link_mailbox_submit(&m,&h,false)==OD2_OK);
 assert(m0603_link_mailbox_submit(&m,&e,true)==OD2_OK && m.normal.type==LINK_COMMAND_NONE);
 assert(m0603_link_mailbox_submit(&m,&s,true)==OD2_OK && m.urgent.type==LINK_COMMAND_EMERGENCY_STOP);
 assert(m0603_link_mailbox_submit(&m,&f,true)==OD2_ERR_INVALID_ARG);
 assert(m0603_link_mailbox_submit(&m,&h,false)==OD2_ERR_INVALID_STATE);
 assert(m0603_link_mailbox_take(&m,false).type==LINK_COMMAND_EMERGENCY_STOP);
 assert(m0603_link_mailbox_submit(&m,&t,false)==OD2_ERR_INVALID_STATE);
 assert(m0603_link_mailbox_take(&m,false).type==LINK_COMMAND_NONE);
 m0603_link_mailbox_finish_stop(&m);
 assert(m0603_link_mailbox_submit(&m,&c,false)==OD2_OK);
 assert(m0603_link_mailbox_submit(&m,&s,true)==OD2_OK && m.normal.type==LINK_COMMAND_CONFIG_SET);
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
 subprocess.run([cc,'-std=c11','-Wall','-Wextra','-Werror','-Wno-unused-variable',*[f'-I{x}' for x in inc],str(t/'h.c'),str(C/'drivers/m0603/m0603_link_mailbox.c'),str(C/'application/domain_services/od2_keyboard.c'),str(C/'common/contracts/od2_contracts.c'),'-lm','-o',str(exe)],check=True,timeout=40)
 subprocess.run([str(exe)],check=True,timeout=10)
print('PASS: real keyboard homing-stop latch and mailbox overwrite/urgent barriers.')
