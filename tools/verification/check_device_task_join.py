"""Exercise production M0603 and TOF owner start/stop with paused fake device I/O; no motors or bus."""
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
C = ROOT / "components"
HARNESS = r"""
#include <assert.h>
#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include "app_task_table.h"
#include "app_io_tasks.h"
#include "drv_m0603_link.h"
#include "drv_m0603b223_motor.h"
#include "tof_service.h"
#include "drv_gp2ap04vt.h"
#define STUB_TASK(f) void f(void *x){(void)x;assert(0);}
STUB_TASK(app_work_pool_fast_run) STUB_TASK(app_work_pool_slow_run) STUB_TASK(app_control_run) STUB_TASK(app_usb_task_run)
static pthread_t target;
static _Thread_local bool on_worker;
static atomic_bool in_io, blocked, suspended, observed_active;
static unsigned init_calls, deinit_calls, create_calls, deletes, notifies;
static bool fail_create, fail_init;
static bool diagnostics_mode;
static int64_t clock_us;
static unsigned sample_case,motor_steps,motor_waits;
static uint32_t run_lengths[]={100,300,35}, inter_start[]={2500,35400,7000};
static osal_task_entry_t run;
static void *entry(void *ctx){on_worker=true;run(ctx);return NULL;}
osal_task_handle_t osal_task_create_static(const osal_task_config_t *cfg){
    assert(cfg && cfg->task_storage && cfg->stack_buffer);
    ++create_calls;if(fail_create)return NULL;
    atomic_store(&suspended,false);run=cfg->entry;assert(!pthread_create(&target,NULL,entry,cfg->parameter));
    return &target;
}
osal_task_handle_t osal_task_current(void){return on_worker?&target:NULL;}
void osal_task_notify_give(osal_task_handle_t h){assert(h==&target);++notifies;}
uint32_t osal_task_notify_take(bool clear,osal_ticks_t timeout){if(diagnostics_mode){
    assert(clear && timeout==10 && motor_waits < 3);
    clock_us+=inter_start[motor_waits]-run_lengths[motor_waits];++motor_waits;return 1;}
    assert(on_worker && clear && timeout==10);return 1;}
void osal_task_suspend(osal_task_handle_t h){assert(on_worker && !h);atomic_store(&suspended,true);}
bool osal_task_is_suspended(osal_task_handle_t h){
    assert(!on_worker && h==&target);bool v=atomic_load(&suspended);if(!v)atomic_store(&observed_active,true);return v || atomic_load(&in_io); /* Some backends report a driver wait as suspended. */
}
void osal_task_delete(osal_task_handle_t h){assert(h==&target && atomic_load(&suspended) && !atomic_load(&in_io));
    assert(!pthread_join(target,NULL));++deletes;}
uint32_t osal_task_stack_high_water_mark(osal_task_handle_t h){(void)h;return 311;}
void osal_delay_ticks(osal_ticks_t t){assert((on_worker && t==20)||(!on_worker && t==1));if(!on_worker)atomic_store(&observed_active,true);sched_yield();}
void osal_critical_enter(osal_critical_t *p){(void)p;extern pthread_mutex_t guard;assert(!pthread_mutex_lock(&guard));}
void osal_critical_exit(osal_critical_t *p){(void)p;extern pthread_mutex_t guard;assert(!pthread_mutex_unlock(&guard));}
pthread_mutex_t guard=PTHREAD_MUTEX_INITIALIZER;
int64_t osal_now_us(void){return diagnostics_mode?clock_us:29000;}
osal_ticks_t osal_ticks_from_ms(uint32_t t){return t;}
const char *app_status_name(app_status_t s){(void)s;return "test";}
static void hold_io(void){
    atomic_store(&in_io,true);while(atomic_load(&blocked))sched_yield();atomic_store(&in_io,false);
}
bool drv_gp2ap04vt_init(void){++init_calls;return !fail_init;}
bool drv_m0603b223_motor_init(void){++init_calls;return !fail_init;}
static void deinit(void){assert(!atomic_load(&in_io));++deinit_calls;}
void drv_gp2ap04vt_deinit(void){deinit();}
void drv_m0603b223_motor_deinit(void){deinit();}
bool drv_gp2ap04vt_read_slot(size_t slot,drv_gp2ap04vt_samp_t *s){if(diagnostics_mode){
    assert(slot<2&&s);
    if(slot==1) return false;
    if(sample_case==0||sample_case==7)return false;
    *s=(drv_gp2ap04vt_samp_t){.rdy=sample_case!=1,.new_frm=sample_case==3||sample_case==4||sample_case==6,.distance_valid=sample_case==4||sample_case==5};
    return true;}
    assert(!slot&&s);hold_io();return false;}
size_t drv_gp2ap04vt_sensor_cnt(void){return diagnostics_mode?2:1;}
void drv_m0603b223_motor_poll(void){hold_io();}
bool drv_m0603b223_motor_get_telemetry(drv_m0603b223_telemetry_t *v){(void)v;return false;}
bool drv_m0603b223_motor_get_config(drv_m0603_config_t *v){(void)v;return false;}
#define UNUSED_BOOL(f,args) bool drv_m0603b223_motor_##f args {return false;}
UNUSED_BOOL(set_target,(int32_t x)) UNUSED_BOOL(set_motion,(const drv_m0603b223_motion_request_t *r))
UNUSED_BOOL(start_homing,(void)) UNUSED_BOOL(set_speed_limit_rpm,(uint16_t v)) UNUSED_BOOL(stop,(void))
UNUSED_BOOL(speed_loop_stall_stop,(drv_m0603b223_speed_loop_stop_reason_t r))
UNUSED_BOOL(clear_fault,(void)) UNUSED_BOOL(query_status,(void)) UNUSED_BOOL(set_uart_log_enabled,(bool b))
UNUSED_BOOL(get_uart_log_enabled,(void)) UNUSED_BOOL(set_speed_pi,(uint8_t s,bool i,uint32_t v))
UNUSED_BOOL(reset_speed_pi,(void)) UNUSED_BOOL(set_config_param,(drv_m0603_config_param_t p,int32_t v))
UNUSED_BOOL(reset_config,(void)) UNUSED_BOOL(save_snapshot,(drv_m0603_config_t *s))
app_status_t drv_m0603_config_save(const drv_m0603_config_t *c){(void)c;assert(0);return APP_FAIL;}
bool tray_device_step(void){
    if(diagnostics_mode){
        if(motor_steps==3)return false;
        clock_us+=run_lengths[motor_steps++];return true;
    }
    return drv_m0603_link_step();
}
static const app_task_descriptor_t *owner_row;
static app_status_t (*prepare_owner)(void);
static void (*stop_owner)(void),(*release_owner)(void);
static app_status_t fixture_prepare(const osal_worker_t *w){(void)w;return prepare_owner();}
static bool fixture_stop(const osal_worker_t *w){(void)w;stop_owner();return true;}
static void fixture_release(const osal_worker_t *w){(void)w;release_owner();}
#define APP_FIXTURE_START(w) fixture_prepare(w)
#define APP_FIXTURE_STOP(w) fixture_stop(w)
#define APP_FIXTURE_RELEASE(w) fixture_release(w)
#define APP_FIXTURE_CAN_STOP(w) ((void)(w),true)
static void *end_owner(void *unused){(void)unused;assert(app_task_row_stop(owner_row));return NULL;}
static void test_owner(app_task_role_t id, app_status_t (*start)(void), void (*stop)(void),void (*release)(void)){
    const osal_worker_t *r=&app_task_table[id].worker; const unsigned base=deinit_calls, dbase=deletes;
    const unsigned initial_create=create_calls, initial_init=init_calls;
    owner_row=&app_task_table[id];prepare_owner=start;stop_owner=stop;release_owner=release;
    assert(init_calls==initial_init);
    fail_init=true;assert(app_task_row_start(owner_row)==APP_FAIL && create_calls==initial_create);fail_init=false;
    fail_create=true;assert(app_task_row_start(owner_row)==APP_ERR_NO_MEM && deinit_calls==base+1);fail_create=false;
    assert(!osal_worker_running(r));assert(app_task_row_stop(owner_row));
    for(unsigned pass=0;pass<2;pass++){
        atomic_store(&in_io,false);atomic_store(&blocked,true);atomic_store(&observed_active,false);
        assert(app_task_row_start(owner_row)==APP_OK && app_task_row_start(owner_row)==APP_OK);while(!atomic_load(&in_io))sched_yield();
        pthread_t stopper;assert(!pthread_create(&stopper,NULL,end_owner,NULL));
        while(!atomic_load(&observed_active))sched_yield();
        assert(deletes==dbase+pass && deinit_calls==base+1+pass && !osal_worker_running(r));
        atomic_store(&blocked,false);assert(!pthread_join(stopper,NULL));
        assert(deletes==dbase+pass+1 && deinit_calls==base+pass+2 && !osal_worker_running(r));assert(app_task_row_stop(owner_row));
    }
}
static app_status_t prepare_motor(void){return drv_m0603_link_prepare(app_motor_task_wake);}
static void test_data_diagnostics(void){
    diagnostics_mode=true;
    const uint64_t rollover_ms=(uint64_t)UINT32_MAX+1U;
    tof_slot_health_t h;
    assert(!tof_service_slot_health(0,&h));
    assert(tof_service_prepare()==APP_OK);
    assert(tof_service_slot_health(0,&h)&&!h.attempts);
    assert(!tof_service_slot_health(2,&h)&&!tof_service_slot_health(0,NULL));
    for(sample_case=0;sample_case<=7;sample_case++){
        clock_us=(int64_t)(rollover_ms-3+sample_case)*1000;
        assert(tof_service_step());
    }
    assert(tof_service_slot_health(0,&h)&&h.attempts==8&&h.read_failures==2&&h.not_ready==1&&
           h.no_new_frame==2&&h.new_frames==3&&h.valid_ranges==1&&h.last_attempt_ms==4&&h.last_frame_ms==3&&h.last_valid_ms==1);
    assert(tof_service_slot_health(1,&h)&&h.attempts==8&&h.read_failures==8&&!h.new_frames&&!h.valid_ranges);
    tof_service_request_stop();tof_service_release();
    assert(!tof_service_slot_health(0,&h));
    assert(tof_service_prepare()==APP_OK&&tof_service_slot_health(0,&h)&&!h.attempts&&!h.valid_ranges);
    tof_service_request_stop();tof_service_release();
    app_motor_cycle_stats_t m;
    for(unsigned generation=0;generation<2;generation++){
        clock_us=1000000000LL*generation;motor_steps=motor_waits=0;
        app_motor_task_run((void*)&app_task_table[APP_TASK_MOTOR].worker);
        app_motor_task_statistics(&m);
        assert(motor_waits==3&&m.steps==3&&m.max_step_us==300&&m.max_gap_us==35400&&m.missed_intervals==2);
    }
    diagnostics_mode=false;
}
int main(void){
    assert(drv_m0603_link_prepare(NULL)==APP_ERR_INVALID_ARG);
    test_owner(APP_TASK_MOTOR,prepare_motor,drv_m0603_link_request_stop,drv_m0603_link_release);
    test_owner(APP_TASK_TOF,tof_service_prepare,tof_service_request_stop,tof_service_release);
    assert(notifies==2 && deletes==4);test_data_diagnostics();return 0;
}
"""
with tempfile.TemporaryDirectory(prefix="od2-owner-join-") as td:
    d=Path(td)
    (d/"esp_err.h").write_text("#pragma once\ntypedef int esp_err_t;\n",encoding="utf-8")
    (d/"app_log.h").write_text("#pragma once\nstatic inline void test_log(const char*t,const char*f,...){}\n"+"".join(f"#define APP_LOG{k}(...) do {{if(0) test_log(__VA_ARGS__);}} while(0)\n" for k in "EWDI"),encoding="utf-8")
    (d/"test.c").write_text(HARNESS+"\n"+(ROOT/"tools/verification/task_owner_fixture.h").read_text(encoding="utf-8"),encoding="utf-8")
    cc=shutil.which("gcc") or shutil.which("clang")
    assert cc,"Install a C11 host compiler"
    incs=[d,ROOT/"main", C/"application/tasks/src/core",C/"application/tasks/src/io_tasks",C/"drivers/m0603",*sorted(C.rglob("include"))]
    exe=d/"join.exe"
    subprocess.run([cc,"-std=c11","-Wall","-Werror","-Wno-unused-const-variable","-Wno-unused-variable","-pthread",
                    *[f"-I{i}" for i in incs], str(d/"test.c"),str(ROOT/"components/application/tasks/src/core/app_task_table.c"),
                    str(C/"application/tasks/src/core/app_task_manager.c"),str(C/"middleware/osal/src/osal_worker.c"), str(C/"drivers/m0603/drv_m0603_link.c"),str(C/"drivers/m0603/m0603_link_mailbox.c"),str(C/"drivers/m0603/m0603_config_jobs.c"),str(C/"drivers/m0603/m0603_monitor.c"),
                    str(C/"hardware/device/tof_service.c"),str(C/"application/tasks/src/io_tasks/app_motor_task.c"),str(C/"application/tasks/src/io_tasks/app_tof_task.c"),"-lm","-o",str(exe)],check=True,timeout=45)
    subprocess.run([str(exe)],check=True,timeout=15)
print("PASS: real M0603/TOF owner rollback, idempotence and restart; deinit waits for paused bus/poll and actual worker exit; relative P7 timing and two-slot data freshness across timestamp rollover/restart.")

# Exercise the real measurement owner, not the service's driver substitute.
# The vendor I2C operations below are deterministic fakes: no sensor or motor I/O.
DRIVER_HARNESS = r"""
#include <assert.h>
#include <math.h>
#include <string.h>
#include "drv_gp2ap04vt_internal.h"
#include "osal_api.h"

static drv_gp2ap04vt_slot_t slot;
static bool ranging, locked, failed, start_fail, restore_ok, data_ready;
static unsigned starts, stops, restores, reads;
static int64_t clock_us;
size_t drv_gp2ap04vt_sensor_cnt(void){return 1;}
drv_gp2ap04vt_slot_t *drv_gp2ap04vt_slots(void){return &slot;}
bool drv_gp2ap04vt_ranging_active(void){return ranging;}
void drv_gp2ap04vt_porting_lock(void){assert(!locked);locked=true;}
void drv_gp2ap04vt_porting_unlock(void){assert(locked);locked=false;}
void drv_gp2ap04vt_porting_clear_err(void){assert(locked);failed=false;}
bool drv_gp2ap04vt_porting_failed(void){assert(locked);return failed;}
int64_t osal_now_us(void){return clock_us;}
bool drv_gp2ap04vt_configure_and_start_ranging(drv_gp2ap04vt_slot_t *entry){
    assert(locked&&entry==&slot);restores++;return restore_ok;
}
void gp2ap04vt_stop_ranging(struct gp2ap04vt_sensor *dev){
    assert(locked&&dev==&slot.dev);stops++;
}
void gp2ap04vt_perform_offset_calibration(struct gp2ap04vt_sensor *dev){
    assert(locked&&dev==&slot.dev);starts++;
    dev->data.offset_user=444;dev->data.sensor_status=0;
    failed=start_fail;
}
uint8_t gp2ap04vt_read_flag(struct gp2ap04vt_sensor *dev){
    assert(locked&&dev==&slot.dev);reads++;return data_ready;
}
void gp2ap04vt_get_offset_data(struct gp2ap04vt_sensor *dev){
    assert(locked&&dev==&slot.dev);dev->data.offset_user=22;dev->data.sensor_status=USER_OFFSET_CALIBRATION_DONE;
}
void gp2ap04vt_get_range_data(struct gp2ap04vt_sensor *dev){
    assert(locked&&dev==&slot.dev);dev->data.range=300;dev->data.range_status=0;
}
void gp2ap04vt_get_signal_data(struct gp2ap04vt_sensor *dev){assert(locked&&dev==&slot.dev);}
void gp2ap04vt_clear_flag(struct gp2ap04vt_sensor *dev){assert(locked&&dev==&slot.dev);}
int main(void){
    ranging=true;slot.dev.data.offset_user=20;slot.dev.data.offset_0p1mm=30;
    slot.dev.data.sensor_status=USER_OFFSET_CALIBRATION_DONE;clock_us=1000;
    assert(!drv_gp2ap04vt_start_offs_cal(1)&&!locked&&!starts);
    for(unsigned i=0;i<2;i++){
        start_fail=true;restore_ok=(i==0);
        /* Restore success cannot turn a failed calibration start into success. */
        assert(!drv_gp2ap04vt_start_offs_cal(0));
        assert(!slot.calibrating&&!locked&&starts==i+1&&stops==i+1&&restores==i+1);
        assert(slot.dev.data.offset_user==20&&slot.dev.data.offset_0p1mm==30);
        assert(slot.dev.data.sensor_status==USER_OFFSET_CALIBRATION_DONE);
        assert(!drv_gp2ap04vt_cal_did_done(0,NULL));
    }
    start_fail=false;restore_ok=true;
    assert(drv_gp2ap04vt_start_offs_cal(0)&&slot.calibrating&&!locked);
    assert(!drv_gp2ap04vt_start_offs_cal(0)&&starts==3);
    drv_gp2ap04vt_samp_t sample;
    assert(drv_gp2ap04vt_read_slot(0,&sample)&&sample.calibrating&&!locked);
    data_ready=true;clock_us=2000;
    assert(drv_gp2ap04vt_read_slot(0,&sample)&&!sample.calibrating&&sample.calibrated&&!locked);
    int32_t offset=0;assert(drv_gp2ap04vt_cal_did_done(0,&offset)&&offset==22&&!locked);
    assert(!drv_gp2ap04vt_cal_did_done(0,&offset));
    data_ready=false;assert(drv_gp2ap04vt_read_slot(0,&sample)&&sample.rdy&&!sample.new_frm&&!locked);
    assert(!drv_gp2ap04vt_read_slot(1,&sample)&&!locked);
    assert(!drv_gp2ap04vt_read_slot(0,NULL)&&!locked);
    data_ready=true;
    for(unsigned i=0;i<3;i++)assert(drv_gp2ap04vt_read_slot(0,&sample)&&sample.new_frm&&!locked);
    assert(sample.distance_valid&&fabsf(sample.distance_mm-30.0F)<0.01F&&reads==6);
    return 0;
}
"""
with tempfile.TemporaryDirectory(prefix="tof-measurement-") as td:
    d=Path(td)
    (d/"app_log.h").write_text("#pragma once\nstatic inline void test_log(const char*t,const char*f,...){}\n"+"".join(f"#define APP_LOG{k}(...) do {{if(0) test_log(__VA_ARGS__);}} while(0)\n" for k in "EWDI"),encoding="utf-8")
    (d/"probe.c").write_text(DRIVER_HARNESS,encoding="utf-8")
    driver=C/"drivers/gp2ap04vt";exe=d/"probe.exe"
    subprocess.run([cc,"-std=c11","-Wall","-Werror",
                    *[f"-I{i}" for i in (d,driver,driver/"include",driver/"gp2ap04vt_api",C/"middleware/osal/include")],
                    str(d/"probe.c"),str(driver/"drv_gp2ap04vt_measurement.c"),"-lm","-o",str(exe)],check=True,timeout=45)
    subprocess.run([str(exe)],check=True,timeout=15)
print("PASS: actual TOF measurement C with fake vendor I/O: failed calibration start never succeeds after restore, successful retry, one-shot result, locked poll and three-frame distance.")
