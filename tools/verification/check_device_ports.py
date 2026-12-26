"""Execute production desk/pressure adapters and desk state machine with simulated device IO."""
from pathlib import Path
import shutil, subprocess, tempfile
ROOT=Path(__file__).resolve().parents[2]
C=ROOT/'components'
HARNESS=r"""
#include <assert.h>
#include <string.h>
#include "od2_device_adapters.h"
#include "od2_desk_service.h"
#include "drv_jcb35n_desk.h"
#include "bsp_pressure_film.h"
#include "osal_api.h"
static unsigned calls[11], starts, stops;
static uint16_t last_arg;
static uint32_t ms;
static bool fail, have;
static drv_jcb35n_sts_t raw;
bool drv_jcb35n_desk_init(void){++starts;return !fail;}
void drv_jcb35n_desk_deinit(void){++stops;}
#define CMD0(name,id) bool drv_jcb35n_desk_##name(void){++calls[id];return !fail;}
#define CMD1(name,id,type) bool drv_jcb35n_desk_##name(type v){++calls[id];last_arg=v;return !fail;}
CMD0(move_up,0) CMD0(move_down,1) CMD0(stop,2) CMD0(emergency_stop,3)
CMD1(move_to_height,4,uint16_t) CMD1(run_memory,5,uint8_t) CMD1(save_memory,6,uint8_t)
CMD1(set_spd_limit,7,uint8_t) CMD1(set_run_spd,8,uint8_t)
CMD0(obstacle_retract,9) CMD0(query_sts,10)
bool drv_jcb35n_desk_poll_sts(drv_jcb35n_sts_t *s){if(!have)return false;*s=raw;have=false;return true;}
bool bsp_pressure_film_read(bsp_pressure_film_sample_t *s){*s=(bsp_pressure_film_sample_t){.raw_a=-1,.raw_b=4095,.saturated_mask=2};return false;}
void osal_critical_enter(osal_critical_t *p){(void)p;}
void osal_critical_exit(osal_critical_t *p){(void)p;}
osal_ticks_t osal_tick_count(void){return ms;}
uint32_t osal_ticks_to_ms(osal_ticks_t t){return t;}
static od2_status_t command(od2_command_type_t type,int v,bool b){
    return od2_desk_service_handle(&(od2_command_t){.type=type,.int_value=v,.bool_value=b});
}
int main(void){
    assert(od2_desk_service_start(NULL)==OD2_ERR_INVALID_ARG);
    fail=true;assert(od2_desk_service_start(od2_desk_device())==OD2_FAIL);
    fail=false;assert(od2_desk_service_start(od2_desk_device())==OD2_OK && starts==2);
    od2_desk_service_tick(1999);assert(!calls[10]);
    ms=2000;od2_desk_service_tick(ms);assert(calls[10]==1);
    assert(command(OD2_CMD_DESK_UP,0,true)==OD2_OK && calls[0]==1);
    ms=2200;od2_desk_service_tick(ms);assert(calls[0]==2);
    fail=true;ms=2400;od2_desk_service_tick(ms);assert(calls[3]==1);
    fail=false;raw=(drv_jcb35n_sts_t){.height_valid=true,.curr_height_mm=800};have=true;
    od2_desk_service_tick(++ms);
    assert(command(OD2_CMD_DESK_HEIGHT,900,false)==OD2_OK && last_arg==900 && calls[4]==1);
    assert(command(OD2_CMD_DESK_HEIGHT,1222,false)==OD2_ERR_INVALID_ARG && calls[4]==1);
    raw.curr_height_mm=900;have=true;od2_desk_service_tick(++ms);
    od2_desk_snapshot_t snap;assert(od2_desk_service_snapshot(&snap)&&!snap.moving&&snap.height_mm==900&&calls[2]==1);
    assert(command(OD2_CMD_DESK_SPEED_LIMIT,255,false)==OD2_OK&&last_arg==255);
    assert(command(OD2_CMD_DESK_SPEED_LIMIT,256,false)==OD2_ERR_INVALID_ARG);
    assert(command(OD2_CMD_DESK_MEMORY_SAVE,4,false)==OD2_OK&&last_arg==4);
    assert(command(OD2_CMD_DESK_OBSTACLE_RETRACT,0,false)==OD2_OK&&calls[9]==1);
    const uint8_t codes[]={1,13,14,15,16,0x77};
    const char *labels[]={"E01","E13","H01","H01","LOC","ERR"};
    for(unsigned i=0;i<6;i++){raw=(drv_jcb35n_sts_t){.err_valid=true,.raw_err=codes[i]};have=true;
        od2_desk_service_tick(++ms);assert(od2_desk_service_snapshot(&snap)&&snap.error_valid&&!strcmp(snap.display_fault,labels[i]));}
    od2_desk_service_stop();assert(stops==1 && calls[3]==8 && !od2_desk_service_snapshot(&snap));
    od2_pressure_sample_t pressure;
    assert(!od2_pressure_device_read(&pressure)&&pressure.raw_a==-1&&pressure.raw_b==4095&&pressure.saturated_mask==2);
    assert(!od2_pressure_device_read(NULL));
    return 0;
}
"""
with tempfile.TemporaryDirectory(prefix="od2-device-ports-") as folder:
    t=Path(folder)
    (t/'h.c').write_text(HARNESS,encoding='utf-8')
    (t/'app_log.h').write_text('#pragma once\n'+''.join(f'#define APP_LOG{k}(tag,...) ((void)(tag))\n' for k in 'EWID'),encoding='utf-8')
    cc=shutil.which('gcc') or shutil.which('clang')
    assert cc
    inc=[t,*C.rglob('include')]
    exe=t/'ports.exe'
    src=[C/'hardware/device'/x for x in ('od2_desk_device.c','od2_pressure_device.c')]+[C/'application/domain_services/od2_desk_service.c']
    subprocess.run([cc,'-std=c11','-Wall','-Wextra','-Werror','-Wno-unused-variable',*[f'-I{x}' for x in inc],str(t/'h.c'),*[str(x) for x in src],'-o',str(exe)],check=True,timeout=40)
    subprocess.run([str(exe)],check=True,timeout=10)
print('PASS: device-owned desk feedback/outputs, exact start/refresh/failure/time/target path, pressure invalid/saturation.')
