"""Link actual Access CLI/Device diagnostics/Tasks status printers with deterministic read-only facts."""
from pathlib import Path
import shutil
import subprocess
import tempfile

C = Path(__file__).resolve().parents[2] / "components"
H=r"""
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "od2_control_console.h"
#include "od2_console.h"
#include "od2_exchange.h"
#include "od2_supervisor.h"
#include "od2_ble_unpair.h"
#include "od2_device_diagnostics.h"
#include "od2_tray_device.h"
#include "od2_tof_service.h"
#include "od2_io_tasks.h"
#include "od2_task_table.h"
#include "od2_control_task.h"
#include "od2_work_pool.h"
#include "osal_api.h"

static const od2_console_command_t *cmds[20];
static unsigned n,queued,view_state;
static bool queue_ok=true,tof_available=true;
od2_status_t od2_console_register_command(const od2_console_command_t *c){
    assert(n<20&&c&&c->handler);cmds[n++]=c;return OD2_OK;
}
static void run(const char *name,const char *line){
    char input[128];snprintf(input,sizeof input,"%s",line);
    for(unsigned i=0;i<n;++i)if(!strcmp(name,cmds[i]->name)){cmds[i]->handler(input);return;}
    assert(false);
}
bool od2_exchange_command(const od2_command_t *c){
    assert(c->source==OD2_SOURCE_USB_CONSOLE&&c->type==OD2_CMD_DESK_HEIGHT&&c->int_value==801);
    ++queued;return queue_ok;
}
bool od2_exchange_read_view(od2_observation_t *v){
    if(!view_state){memset(v,0,sizeof *v);return false;}
    *v=(od2_observation_t){.published_ms=90,.desk_valid=true,.keyboard_valid=view_state==2,.follow_valid=view_state==2};
    v->desk=(od2_desk_snapshot_t){.online=true,.height_valid=view_state==2,.height_mm=801,
        .target_valid=view_state==2,.target_mm=850,.error_valid=view_state==2,.error_code=0,.sampled_ms=80,.error_sampled_ms=70};
    v->keyboard=(od2_keyboard_snapshot_t){.online=true,.position_valid=true,.origin_valid=true,.position_mm=11,
        .target_mm=22,.velocity_rpm=33,.iq_current_valid=true,.current_ma=44,.iq_current_raw=55,.sampled_ms=99,
        .position_sampled_ms=90,.velocity_sampled_ms=89,.iq_current_sampled_ms=88,.idle_mode_verified=true,
        .health=OD2_KEYBOARD_HEALTH_HOMING_FAILED,.motion_failure=OD2_KEYBOARD_MOTION_BLOCKED};
    v->pressure.delta_raw=view_state==2?400:0;v->pressure.raw_a=51;
    return true;
}
void od2_exchange_statistics(od2_endpoint_t ep,od2_route_stats_t *r){(void)ep;*r=(od2_route_stats_t){.full=3};}
bool od2_supervisor_snapshot(od2_system_snapshot_t *s){*s=(od2_system_snapshot_t){.initialized_mask=3};return true;}
const char *od2_supervisor_step_name(od2_boot_step_t step){return step==OD2_BOOT_TASK_TABLE?"task-table":"other";}
bool od2_supervisor_step_snapshot(od2_boot_step_t step,od2_boot_step_view_t *v){
    *v=(od2_boot_step_view_t){0};
    if(step==OD2_BOOT_TASK_TABLE)*v=(od2_boot_step_view_t){.attempts=2,.current_error=OD2_OK,
        .first_error=OD2_ERR_NO_MEM,.last_error=OD2_ERR_TIMEOUT,.first_error_ms=11,.last_error_ms=12,.updated_ms=13};
    return true;
}
const char *od2_status_name(od2_status_t e){return e==OD2_OK?"OK":e==OD2_ERR_NO_MEM?"NO_MEM":"TIMEOUT";}
void od2_ble_unpair_status(od2_ble_unpair_status_t *s){
    *s=(od2_ble_unpair_status_t){.phase=OD2_BLE_UNPAIR_DRAINING,.generation=8,
        .reason="drain-wait",.deadline_ms=150,.deadline_armed=true};
}
void od2_tray_device_rx_statistics(od2_tray_rx_stats_t *s){
    *s=(od2_tray_rx_stats_t){.valid_frames=9,.discarded_bytes=3,.resync_events=1,.read_errors=2,.last_valid_ms=96};
}
bool od2_tof_service_get_status(od2_tof_status_t *s){
    if(!tof_available)return false;
    *s=(od2_tof_status_t){.slot_count=2,.slots={{.ready=true,.sample_present=true,.distance_valid=true,
        .distance_mm=42,.sample_sequence=3,.sampled_ms=97},{.sample_present=false,.distance_valid=false}}};return true;
}
bool od2_tof_service_slot_health(size_t slot,od2_tof_slot_health_t *s){
    if(slot)return false;
    *s=(od2_tof_slot_health_t){.attempts=7,.read_failures=1,.no_new_frame=1,.new_frames=5,.valid_ranges=4,
        .last_attempt_ms=98,.last_frame_ms=97,.last_valid_ms=95};return true;
}
static const od2_task_descriptor_t fake_row={.worker={.name="m0603_link",.priority=7,.stack_bytes=4096}};
const od2_task_table_t od2_tasks={.rows=&fake_row,.count=1};
const od2_work_member_spec_t *od2_work_pool_member_spec(od2_work_slot_t id){
    (void)id;static const od2_work_member_spec_t spec={.name="hand",.lane_name="fast",.budget_us=1000};return &spec;
}
void od2_work_pool_statistics(od2_work_slot_t slot,od2_work_stats_t *s){(void)slot;*s=(od2_work_stats_t){0};}
uint32_t od2_work_pool_fast_stack_free(void){return 31;}
uint32_t od2_work_pool_stack_free(void){return 32;}
void od2_control_cycle_statistics(od2_control_cycle_stats_t *s){*s=(od2_control_cycle_stats_t){.cycles=4};}
void od2_motor_task_statistics(od2_motor_cycle_stats_t *s){*s=(od2_motor_cycle_stats_t){.steps=7,.max_gap_us=20000,.max_step_us=80,.missed_intervals=1};}
bool osal_worker_measure(const osal_worker_t *w,uint32_t *free){assert(w==&fake_row.worker);*free=42;return true;}
bool osal_worker_read_health(const osal_worker_t *w,osal_worker_health_t *h){assert(w==&fake_row.worker);*h=(osal_worker_health_t){.running=false,.returned=true};return true;}
void od2_tasks_supervise(uint32_t ms){(void)ms;}
uint32_t osal_now_ms(void){return 100;}
int64_t osal_now_us(void){return 100000;}
osal_ticks_t osal_ticks_from_ms(uint32_t ms){return ms;}
void osal_delay_ticks(osal_ticks_t ms){(void)ms;}
size_t osal_heap_free_bytes(osal_heap_scope_t s){(void)s;return 1000;}
size_t osal_heap_minimum_bytes(osal_heap_scope_t s){(void)s;return 500;}
uint32_t osal_task_stack_high_water_mark(osal_task_handle_t t){(void)t;return 42;}
int main(void){
    assert(od2_control_register_console_commands(od2_tasks_print_diagnostics,od2_device_diagnostics_read)==OD2_OK&&n==6);
    assert(od2_control_register_console_commands(od2_tasks_print_diagnostics,od2_device_diagnostics_read)==OD2_OK&&n==6);
    puts("BEGIN ingress");run("height","height 801");queue_ok=false;run("height","height 801");assert(queued==2);
    puts("BEGIN invalid");run("status","status");
    puts("BEGIN partial");view_state=1;run("status","status");
    puts("BEGIN valid");view_state=2;run("status","status");
    puts("BEGIN boot");run("diag","diag boot");
    puts("BEGIN timing");run("diag","diag timing");
    puts("BEGIN fault");run("diag","diag fault");
    puts("BEGIN fault-no-tof");tof_available=false;run("diag","diag fault");
    puts("BEGIN usage");run("diag","diag timing extra");run("diag","diag nonsense");
    assert(queued==2);
    return 0;
}
"""
with tempfile.TemporaryDirectory(prefix="od2-diagnostic-console-") as td:
    t=Path(td);(t/"h.c").write_text(H,encoding="utf8")
    cc=shutil.which("gcc") or shutil.which("clang");assert cc
    inc=[t,C/"application/tasks/src/io_tasks",*C.rglob("include")]
    src=[C/"application/access/diagnostics/od2_control_console.c",C/"application/access/diagnostics/od2_diagnostic_console.c",
         C/"hardware/device/od2_device_diagnostics.c",C/"application/tasks/src/core/od2_task_diagnostics.c",
         C/"common/contracts/od2_contracts.c"]
    exe=t/"diag.exe"
    subprocess.run([cc,"-std=c11","-Wall","-Wextra","-Werror",*[f"-I{x}" for x in inc],str(t/"h.c"),
                    *[str(x) for x in src],"-lm","-o",str(exe)],check=True,timeout=40)
    result=subprocess.run([str(exe)],capture_output=True,text=True,check=True,timeout=10).stdout
    sections={}
    for block in result.split("BEGIN ")[1:]:
        name,body=block.split("\n",1);sections[name]=body
    assert "height: queued" in sections["ingress"] and "height: rejected-at-ingress" in sections["ingress"]
    assert "observation: valid=0" in sections["invalid"] and "desk:" not in sections["invalid"] and "keyboard:" not in sections["invalid"]
    assert "height=unavailable" in sections["partial"] and "target=unavailable" in sections["partial"] and "height_age_ms=unavailable" in sections["partial"]
    assert "keyboard: valid=0" in sections["partial"] and "pressure_protection: valid=0" in sections["partial"]
    assert "observation: valid=1 published_ms=90 age_ms=10" in sections["valid"] and "height=801mm" in sections["valid"]
    assert "height_age_ms=20" in sections["valid"] and "error_age_ms=30" in sections["valid"]
    assert "position=11.0mm" in sections["valid"] and "velocity_age_ms=11" in sections["valid"] and "iq_age_ms=12" in sections["valid"]
    assert "health_reason=homing-failed motion_failure_reason=blocked" in sections["valid"]
    assert "boot.task-table: attempts=2 current_error=OK(0)" in sections["boot"]
    assert "first_error=NO_MEM(257) first_error_ms=11 last_error=TIMEOUT(263) last_error_ms=12" in sections["boot"]
    assert "attempts=0 state=not-attempted" in sections["boot"]
    assert "m0603_link.cycle: steps=7 max_gap_us=20000 max_step_us=80 missed_intervals=1" in sections["timing"]
    assert "task.m0603_link: running=0 priority=7 stack_bytes=4096 stack_free_bytes=42 handle_present=1 health_valid=1" in sections["timing"]
    assert "control.cycle: cycles=4" in sections["timing"] and "internal_min_heap=500" in sections["timing"]
    assert "tray.rx: valid_frames=9 discarded_bytes=3 resync_events=1 read_errors=2 last_valid_age_ms=4" in sections["fault"]
    assert "tof.0.health: attempts=7 read_failures=1" in sections["fault"] and "last_valid_age_ms=5" in sections["fault"]
    assert "tof.1.health: available=0" in sections["fault"] and "distance_mm=unavailable" in sections["fault"]
    assert "ble.unpair: phase=3 generation=8 reason=drain-wait deadline_armed=1 deadline_ms=150" in sections["fault"]
    assert "tof: available=0" in sections["fault-no-tof"] and "tof.0:" not in sections["fault-no-tof"]
    assert sections["usage"].count("usage: diag boot|timing|fault")==2 and "m0603_link.cycle:" not in sections["usage"]
print("PASS: actual CLI queue labels, invalid/partial/valid snapshots, boot error evidence, Control/P7 timing, read-only Device health and unpair reason, malformed diagnostic commands.")
