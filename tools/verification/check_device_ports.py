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
bool bsp_pressure_film_read_raw(bsp_pressure_channel_t c,int *v){if(c==BSP_PRESSURE_CHANNEL_A)return false;*v=4095;return true;}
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

# The concrete M0603 adapter maps real mode facts; raw status is kept for diagnostics.
# Only the lower link and console registration are simulated, not the mapping itself.
TRAY=r"""
#include <assert.h>
#include "od2_tray_device.h"
#include "od2_m0603_link.h"
static od2_m0603_snapshot_t raw;
static bool valid=true;
od2_status_t od2_m0603_link_prepare(void (*wake)(void)){(void)wake;return OD2_OK;}
void od2_m0603_link_request_stop(void){}
void od2_m0603_link_release(void){}
bool od2_m0603_link_step(void){return true;}
bool od2_m0603_link_store_start(void (*wake)(void)){(void)wake;return true;}
void od2_m0603_link_store_stop(void){}
void od2_m0603_link_store_step(uint32_t now_ms){(void)now_ms;}
#define CMD0(name) od2_status_t od2_m0603_link_##name(void){return OD2_OK;}
#define CMD1(name,type) od2_status_t od2_m0603_link_##name(type value){(void)value;return OD2_OK;}
CMD0(home) CMD0(stop_motion) CMD0(emergency_stop) CMD0(clear_fault)
CMD1(set_target_mm,float) CMD1(set_motion,const od2_m0603_motion_request_t *)
CMD1(set_speed_rpm,uint16_t) CMD1(set_acceleration_ms_per_rpm,uint8_t)
CMD1(set_speed_loop_stall_bus_current_raw,uint16_t)
bool od2_m0603_link_get_snapshot(od2_m0603_snapshot_t *s){if(!valid)return false;*s=raw;return true;}
/* Optional read-only diagnostics of the concrete link; this fixture tests snapshot mapping only. */
struct od2_m0603_rx_stats;
void od2_m0603_link_rx_statistics(struct od2_m0603_rx_stats *out){(void)out;}
od2_status_t od2_m0603_driver_adapter_register_console(od2_console_register_fn r){(void)r;return OD2_OK;}
static void wake(void){}
int main(void){
    const od2_keyboard_driver_t *driver=od2_tray_device_driver(wake);assert(driver);
    for(unsigned bits=0;bits<64;++bits){
        raw=(od2_m0603_snapshot_t){.online=true,.origin_valid=true,.current_loop_active=!!(bits&1),
            .speed_loop_active=!!(bits&2),.moving=!!(bits&4),.fault=!!(bits&8),.iq_current_raw=77,.iq_current_valid=!!(bits&16),.bus_current_valid=!!(bits&32),
            .position_sampled_ms=11,.velocity_sampled_ms=23};
        od2_keyboard_snapshot_t out;
        assert(driver->ops->get_snapshot(driver->context,&out));
        assert(out.current_loop_active==raw.current_loop_active&&out.idle_mode_verified==raw.current_loop_active);
        assert(out.iq_current_valid==raw.iq_current_valid&&out.bus_current_valid==raw.bus_current_valid);
        assert(out.moving==raw.moving&&out.fault==raw.fault&&out.speed_loop_active==raw.speed_loop_active);
        assert(out.iq_current_raw==77&&out.position_sampled_ms==11&&out.velocity_sampled_ms==23);
    }
    valid=false;od2_keyboard_snapshot_t out={0};
    assert(!driver->ops->get_snapshot(driver->context,&out));
    return 0;
}
"""
with tempfile.TemporaryDirectory(prefix="od2-tray-fact-") as folder:
    t=Path(folder)
    (t/'h.c').write_text(TRAY,encoding='utf8')
    (t/'app_log.h').write_text('#pragma once\n'+''.join(f'#define APP_LOG{k}(tag,...) ((void)(tag))\n' for k in 'EWID'),encoding='utf8')
    cc=shutil.which('gcc') or shutil.which('clang');assert cc
    inc=[t,*C.rglob('include')]
    exe=t/'tray.exe'
    subprocess.run([cc,'-std=c11','-Wall','-Wextra','-Werror','-Wno-unused-variable',*[f'-I{x}' for x in inc],str(t/'h.c'),
        str(C/'hardware/device/od2_m0603_driver_adapter.c'),str(C/'common/contracts/od2_contracts.c'),
        '-lm','-o',str(exe)],check=True,timeout=40)
    subprocess.run([str(exe)],check=True,timeout=10)
print('PASS: concrete M0603 idle-mode mapping exactly preserves existing mode confirmation across moving/fault states; raw diagnostics unchanged.')
