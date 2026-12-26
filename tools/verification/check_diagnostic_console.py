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
#include "od2_trace.h"
#include "od2_maintenance.h"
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
static bool queue_ok=true,tof_available=true,homing_available=true;
od2_status_t od2_console_register_command(const od2_console_command_t *c){
    assert(n<20&&c&&c->handler);cmds[n++]=c;return OD2_OK;
}
static void run(const char *name,const char *line){
    char input[128];snprintf(input,sizeof input,"%s",line);
    for(unsigned i=0;i<n;++i)if(!strcmp(name,cmds[i]->name)){cmds[i]->handler(input);return;}
    assert(false);
}
od2_admission_t od2_exchange_submit(const od2_command_t *c,uint32_t *id){
    assert(c->source==OD2_SOURCE_USB_CONSOLE&&c->type==OD2_CMD_DESK_HEIGHT&&c->int_value==801);
    ++queued;*id=41+queued;return queue_ok?OD2_ADMISSION_QUEUED:OD2_ADMISSION_RECEIPT_UNAVAILABLE;
}
bool od2_exchange_read_view(od2_observation_t *v){
    if(!view_state){memset(v,0,sizeof *v);return false;}
    *v=(od2_observation_t){.published_ms=90,.desk_valid=true,.keyboard_valid=view_state>=2,.follow_valid=view_state>=2};
    v->desk=(od2_desk_snapshot_t){.online=true,.height_valid=view_state>=2,.height_mm=801,
        .target_valid=view_state>=2,.target_mm=850,.error_valid=view_state>=2,.error_code=0,.sampled_ms=80,.error_sampled_ms=70};
    v->keyboard=(od2_keyboard_snapshot_t){.online=true,.position_valid=true,.origin_valid=true,.position_mm=11,
        .target_mm=22,.velocity_rpm=33,.iq_current_valid=view_state==2,.bus_current_valid=view_state==3,.current_ma=44,.iq_current_raw=55,.sampled_ms=99,
        .position_sampled_ms=90,.velocity_sampled_ms=89,.iq_current_sampled_ms=88,.idle_mode_verified=true,
        .health=OD2_KEYBOARD_HEALTH_HOMING_FAILED,.motion_failure=OD2_KEYBOARD_MOTION_BLOCKED};
    v->pressure.delta_raw=view_state>=2?400:0;v->pressure.raw_a=51;
    v->pressure.diagnostic=(od2_pressure_diagnostic_t){.started=true,.phase=OD2_PRESSURE_PHASE_FAILED,
       .last_failure=OD2_PRESSURE_FAILURE_TRAY_STOP_TIMEOUT,.last_failure_ms=82,.sample_age_ms=11,
       .last_failure_trigger_mask=2,.sample_present_mask=1};
    v->config[0]=(od2_setting_diag_t){.type=OD2_CMD_KEYBOARD_SPEED,.requested=120,.applied=120,
       .applied_known=true,.restart_baseline_known=true,.restart_value=80,.dirty=true,.save_attempted=true,
       .save_error=OD2_ERR_TIMEOUT};
    v->config[1]=(od2_setting_diag_t){.type=OD2_CMD_FOLLOW_HEIGHT_DELTA,.requested=20};
    v->tray_restore=(od2_tray_restore_diag_t){.state=OD2_TRAY_RESTORE_FAILED,.value=80,.attempts=2,
       .last_error=OD2_ERR_TIMEOUT,.started_ms=10,.last_attempt_ms=20};
    return true;
}
void od2_trace_snapshot(od2_trace_bounds_t *b){
    *b=(od2_trace_bounds_t){.first_sequence=10,.last_sequence=15,.overwritten=9,.admissions={[OD2_ADMISSION_RECEIPT_UNAVAILABLE]=1}};
}
bool od2_trace_read(uint64_t seq,od2_trace_entry_t *e){
    if(seq==12)return false; /* reader's earlier bound covered a stale overwritten slot */
    *e=(od2_trace_entry_t){.sequence=seq,.trace_id=seq<13?42:43,.request_id=7,.timestamp_ms=88,
        .source=OD2_SOURCE_BLE_DIRECT,.command_type=OD2_CMD_DESK_HEIGHT,.stage=OD2_TRACE_ADMISSION,
        .error=OD2_OK,.detail=OD2_ADMISSION_QUEUED};
    if(seq==11){e->stage=OD2_TRACE_DEQUEUE;e->detail=OD2_TRACE_DEQUEUE_URGENT;}
    if(seq==13){e->stage=OD2_TRACE_CONTROL_RESULT;e->error=OD2_ERR_TIMEOUT;e->os_error=OD2_ERROR_HOMING_IN_PROGRESS;
                e->detail=OD2_TRACE_TERMINAL_EXPECTED|OD2_TRACE_RECEIPT_LOST;}
    if(seq==14){e->stage=OD2_TRACE_TERMINAL;e->detail=OD2_COMMAND_OUTCOME_CANCELED_BY_STOP|OD2_TRACE_NO_RECEIPT;}
    if(seq==15){e->stage=OD2_TRACE_SDK_SETTLED;e->detail=OD2_NOTICE_OUTCOME;}
    return true;
}
od2_maintenance_view_t od2_maintenance_read(void){
    return (od2_maintenance_view_t){.token=5,.phase=OD2_MAINTENANCE_IDLE,
        .last_outcome=OD2_MAINTENANCE_REVOKED,.reason=OD2_MAINT_REASON_TRAY_VELOCITY_STALE};
}
bool od2_tray_device_homing_diagnostic(od2_tray_homing_diagnostic_t *h){
    if(!homing_available)return false;
    *h=(od2_tray_homing_diagnostic_t){.phase=OD2_TRAY_HOMING_RECOVERING,
       .last_reason="limit-recovery",.sampled_ms=94};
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
void od2_work_pool_statistics(od2_work_slot_t slot,od2_work_stats_t *s){(void)slot;*s=(od2_work_stats_t){.calls=9,.enabled=false,.active=true,.closing=true,.active_started_ms=UINT32_MAX-4,.last_start_ms=80};}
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
    puts("BEGIN invalid");run("status","status");run("diag","diag config");
    puts("BEGIN partial");view_state=1;run("status","status");
    puts("BEGIN valid");view_state=2;run("status","status");
     puts("BEGIN valid-bus");view_state=3;run("status","status");
    puts("BEGIN boot");run("diag","diag boot");
    puts("BEGIN timing");run("diag","diag timing");
    puts("BEGIN fault");run("diag","diag fault");
    puts("BEGIN fault-no-tof");tof_available=false;homing_available=false;run("diag","diag fault");
    puts("BEGIN trace");run("diag","diag trace");
    puts("BEGIN config");run("diag","diag config");
    puts("BEGIN usage");run("diag","diag timing extra");run("diag","diag nonsense");
    assert(queued==2);
    return 0;
}
"""
with tempfile.TemporaryDirectory(prefix="od2-diagnostic-console-") as td:
    t=Path(td);(t/"h.c").write_text(H,encoding="utf8")
    cc=shutil.which("gcc") or shutil.which("clang");assert cc
    inc=[t,C/"application/tasks/src/io_tasks",*C.rglob("include")]
    src=[C/"application/access/diagnostics/od2_control_console.c",C/"application/access/diagnostics/od2_diagnostic_console.c",C/"application/access/diagnostics/od2_trace_console.c",C/"application/access/diagnostics/od2_control_diagnostic_console.c",
         C/"hardware/device/od2_device_diagnostics.c",C/"application/tasks/src/core/od2_task_diagnostics.c",
         C/"common/contracts/od2_contracts.c"]
    exe=t/"diag.exe"
    subprocess.run([cc,"-std=c11","-Wall","-Wextra","-Werror",*[f"-I{x}" for x in inc],str(t/"h.c"),
                    *[str(x) for x in src],"-lm","-o",str(exe)],check=True,timeout=40)
    result=subprocess.run([str(exe)],capture_output=True,text=True,check=True,timeout=10).stdout
    sections={}
    for block in result.split("BEGIN ")[1:]:
        name,body=block.split("\n",1);sections[name]=body
    assert "height: queued reason=queued trace_id=42" in sections["ingress"] and "height: rejected-at-ingress reason=receipt-unavailable trace_id=43" in sections["ingress"]
    assert "observation: valid=0" in sections["invalid"] and "desk:" not in sections["invalid"] and "keyboard:" not in sections["invalid"]
    assert "height=unavailable" in sections["partial"] and "target=unavailable" in sections["partial"] and "height_age_ms=unavailable" in sections["partial"]
    assert "config: observation_valid=0" in sections["invalid"] and "config.KEYBOARD_SPEED" not in sections["invalid"]
    assert "keyboard: valid=0" in sections["partial"] and "pressure_protection: valid=0" in sections["partial"]
    assert "observation: valid=1 published_ms=90 age_ms=10" in sections["valid"] and "height=801mm" in sections["valid"]
    assert "height_age_ms=20" in sections["valid"] and "error_age_ms=30" in sections["valid"]
    assert "position=11.0mm" in sections["valid"] and "velocity_age_ms=11" in sections["valid"] and "iq_age_ms=12" in sections["valid"]
    assert "health_reason=homing-failed motion_failure_reason=blocked" in sections["valid"]
    assert "bus_current_valid=0 current=unavailable" in sections["valid"] and "iq_raw=55" in sections["valid"]
    assert "bus_current_valid=1 current=44mA current_kind=bus" in sections["valid-bus"] and "iq_raw=unavailable" in sections["valid-bus"]
    assert "boot.task-table: attempts=2 current_error=OK(0)" in sections["boot"]
    assert "first_error=NO_MEM(257) first_error_ms=11 last_error=TIMEOUT(263) last_error_ms=12" in sections["boot"]
    assert "attempts=0 state=not-attempted" in sections["boot"]
    assert "m0603_link.cycle: steps=7 max_gap_us=20000 max_step_us=80 missed_intervals=1" in sections["timing"]
    assert "task.m0603_link: running=0 priority=7 stack_bytes=4096 stack_free_bytes=42 handle_present=1 health_valid=1" in sections["timing"]
    assert "control.cycle: cycles=4" in sections["timing"] and "internal_min_heap=500" in sections["timing"]
    assert "enabled=0 active=1 closing=1 active_age_ms=105 last_start_age_ms=20" in sections["timing"]
    assert "tray.rx: valid_frames=9 discarded_bytes=3 resync_events=1 read_errors=2 last_valid_age_ms=4" in sections["fault"]
    assert "tof.0.health: attempts=7 read_failures=1" in sections["fault"] and "last_valid_age_ms=5" in sections["fault"]
    assert "tof.1.health: available=0" in sections["fault"] and "distance_mm=unavailable" in sections["fault"]
    assert "ble.unpair: phase=3 generation=8 reason=drain-wait deadline_armed=1 deadline_ms=150" in sections["fault"]
    assert "pressure.diagnostic: started=1 phase=failed last_failure=tray-stop-timeout last_failure_ms=82" in sections["fault"]
    assert "maintenance: token=5 phase=idle current_reason=not-applicable last_outcome=revoked last_reason=tray-velocity-stale" in sections["fault"]
    assert "tray.homing: available=1 phase=recovering last_reason=limit-recovery sample_age_ms=6" in sections["fault"]
    assert "tray.homing: available=0" in sections["fault-no-tof"] and "limit-recovery" not in sections["fault-no-tof"]
    trace=sections["trace"]
    assert "first_sequence=10 last_sequence=15 overwritten=9" in trace
    assert "trace.admission.receipt-unavailable=1" in trace and "seq=12" not in trace and "skipped_stale=1 read_attempts=6" in trace
    assert "trace_id=42 request_id=7" in trace and "trace_id=43 request_id=7" in trace
    assert "command=DESK_HEIGHT" in trace and "source=ble-direct" in trace and "detail=urgent" in trace
    assert "stage=control-result" in trace and "error=TIMEOUT(263)" in trace and "os_error=homing-in-progress" in trace
    assert "receipt=lost" in trace and "detail=canceled-by-stop" in trace and "receipt=no-contract" in trace and "detail=terminal-sdk-settled" in trace
    config=sections["config"]
    assert "restart_baseline=not-NVS-proof" in config and "config.KEYBOARD_SPEED: requested=120 applied_known=1 applied=120 restart_baseline_known=1 restart_baseline=80" in config
    assert "dirty=1 save_attempted=1 saved_this_boot=0 save_error=TIMEOUT(263)" in config
    assert "config.FOLLOW_HEIGHT_DELTA: requested=20 applied_known=0 applied=unavailable restart_baseline_known=0 restart_baseline=unavailable" in config
    assert "config.tray_restore: state=failed attempts=2 value=80 started_ms=10 last_error=TIMEOUT(263) last_attempt_ms=20" in config
    assert "tof: available=0" in sections["fault-no-tof"] and "tof.0:" not in sections["fault-no-tof"]
    assert sections["usage"].count("usage: diag boot|timing|fault")==2 and "m0603_link.cycle:" not in sections["usage"]
print("PASS: five actual diag views, typed CLI queue labels, invalid/partial/valid snapshots, boot error evidence, Control/P7 timing, read-only Device health and unpair reason, malformed diagnostic commands.")
