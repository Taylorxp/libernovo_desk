"""Execute the real composition root, manifest, phase manager and owner wrappers against fake devices."""
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
C = ROOT / "components"
HARNESS = r"""
#include <assert.h>
#include <setjmp.h>
#include <stdlib.h>
#include <string.h>
#include "app_task_table.h"
#include "app_io_tasks.h"
#include "ble_access.h"
#include "app_console.h"
#include "app_control_task.h"
#include "app_control_console.h"
#include "desk_service.h"
#include "device_adapters.h"
#include "app_exchange.h"
#include "follow_service.h"
#include "hand_controller.h"
#include "keyboard_service.h"
#include "tray_device.h"
#include "bsp_platform.h"
#include "d2_serial_protocol.h"
#include "app_supervisor.h"
#include "tof_service.h"
#include "app_work_pool.h"
#include "storage_backend.h"

enum {EXCHANGE,FAST,SLOW,STORE,PLATFORM,DESK,ADAPTER,MOTOR,MOTOR_CONSOLE,FOLLOW,CONTROL_CONSOLE,
      CONTROL,HAND,BLE,BLE_CONSOLE,TOF,D2,USB,CONFIRM,TASK_PREPARE,CONSOLE_BIND,DESK_STOP};
static unsigned trace[32], count, failures[APP_COMPONENT_COUNT], observed;
static uint32_t fake_ms;
volatile unsigned lock_depth;
static bool running[APP_TASK_COUNT], degraded,desk_uart_fail,desk_service_fail,pressure_adc_fail;
static bool console_fail,executor_fail,exchange_fail,control_fail,late_control_return,ble_fail,storage_fail;
static unsigned summary;
void test_log(const char *tag,const char *format,...){
    if(strcmp(tag,"app_startup"))return;
    assert(!summary);
    if(!strcmp(format,"Startup complete"))summary=1;
    else if(!strcmp(format,"Startup complete in degraded mode; see diag boot"))summary=2;
    else if(!strcmp(format,"Startup halted: task assembly failed"))summary=3;
    else assert(0);
}
const char *app_status_name(app_status_t status){(void)status;return "status";}
static jmp_buf done;
static void mark(unsigned event){assert(count<32);trace[count++]=event;}
static unsigned row_id(const osal_worker_t *worker){
    for(unsigned i=0;i<APP_TASK_COUNT;i++)if(worker==&app_task_table[i].worker)return i;
    assert(0);return 0;
}
static bool launch(const osal_worker_t *worker,unsigned role,unsigned event,bool fail){
    assert(row_id(worker)==role && !running[role]);mark(event);
    if(fail)return false;
    return true;
}
void app_main(void);
#define RUN(name) void name(void *ctx){(void)ctx;assert(!"no worker or device execution in composition test");}
RUN(app_work_pool_fast_run) RUN(app_work_pool_slow_run) RUN(app_motor_task_run)
RUN(app_control_run) RUN(app_tof_task_run) RUN(app_usb_task_run)
void app_motor_task_wake(void){}
static const unsigned prepared_prefix[]={PLATFORM,STORE,EXCHANGE,CONSOLE_BIND,DESK,TASK_PREPARE};
bool osal_worker_start(const osal_worker_t *w,osal_task_entry_t expected){
    assert(count>=sizeof(prepared_prefix)/sizeof(*prepared_prefix) && !memcmp(trace,prepared_prefix,sizeof(prepared_prefix)));
    assert(!executor_fail && w->entry==expected&&!running[row_id(w)]);
    running[row_id(w)]=true;return true;
}
void osal_worker_join(const osal_worker_t *w){assert(running[row_id(w)]);running[row_id(w)]=false;}
bool osal_worker_running(const osal_worker_t *worker){return running[row_id(worker)];}
bool osal_worker_read_health(const osal_worker_t *worker,osal_worker_health_t *out){
    const bool returned=late_control_return && row_id(worker)==APP_TASK_CONTROL && count && trace[count-1]==USB;
    *out=(osal_worker_health_t){.running=running[row_id(worker)]&&!returned,.returned=returned};
    return true;
}
bool osal_worker_is_current(const osal_worker_t *worker){(void)worker;return false;}
bool osal_worker_check_health(const osal_worker_t *worker,uint32_t now){assert(now==0);assert(row_id(worker)==observed++);return false;}
int64_t osal_now_us(void){return (int64_t)fake_ms*1000;}
void osal_critical_enter(osal_critical_t *l){(void)l;assert(!lock_depth++);}
void osal_critical_exit(osal_critical_t *l){(void)l;assert(lock_depth--==1);}
bool app_exchange_fault(const app_component_fault_event_t *event){assert(!lock_depth);++failures[event->component];return false;}
osal_ticks_t osal_ticks_from_ms(uint32_t ms){return ms;}
void osal_delay_ticks(osal_ticks_t ticks){assert(ticks==1000 && observed==APP_TASK_COUNT);longjmp(done,1);}
bool app_exchange_start(void){mark(EXCHANGE);return !exchange_fail;}
bool app_work_pool_fast_prepare(const osal_worker_t *w){return launch(w,APP_TASK_FAST,FAST,degraded);}
bool app_work_pool_prepare(const osal_worker_t *w){return launch(w,APP_TASK_BACKGROUND,SLOW,false);}
bool app_work_pool_can_stop(const osal_worker_t *w){(void)w;return true;}
bool app_work_pool_request_stop(const osal_worker_t *w){(void)w;return true;}
app_status_t storage_backend_start(void){mark(STORE);return storage_fail?APP_FAIL:APP_OK;}
bsp_platform_init_result_t bsp_platform_init(void){
    mark(PLATFORM);return (bsp_platform_init_result_t){.desk_uart=!desk_uart_fail,.tray_uart=true,.limit_gpio=true,.pressure_adc=!pressure_adc_fail,.tray_bridge=true};
}
static const desk_port_t fake_desk;
static const keypad_port_t fake_keypad;
const desk_port_t *desk_device(void){return &fake_desk;}
const keypad_port_t *keypad_device(void){return &fake_keypad;}
bool pressure_device_read(pressure_sample_t *sample){(void)sample;return false;}
app_status_t desk_service_start(const desk_port_t *port){assert(port==&fake_desk);mark(DESK);return desk_service_fail?APP_FAIL:APP_OK;}
void desk_service_stop(void){mark(DESK_STOP);}
static const keyboard_service_driver_t dummy;
const keyboard_service_driver_t *tray_device_driver(void (*wake)(void)){
    assert(wake==app_motor_task_wake);mark(ADAPTER);return &dummy;
}
app_status_t keyboard_service_start(const keyboard_service_driver_t *driver){
    assert(driver==&dummy);return launch(&app_task_table[APP_TASK_MOTOR].worker,APP_TASK_MOTOR,MOTOR,degraded)?APP_OK:APP_FAIL;
}
void keyboard_service_stop(void){}
void tray_device_release(void){}
void app_work_pool_kick(void){}
static bool bound;
bool app_work_pool_enable(app_work_slot_t id){assert(id==APP_WORK_TRAY_STORE&&!bound&&running[APP_TASK_BACKGROUND]);bound=true;return true;}
void app_work_pool_unbind(app_work_slot_t id){assert(id==APP_WORK_TRAY_STORE&&bound);bound=false;}
bool tray_device_store_start(void (*wake)(void)){assert(wake==app_work_pool_kick&&bound);return true;}
void tray_device_store_stop(void){assert(!bound);}
void app_tasks_print_diagnostics(void){}
void app_tasks_supervise_forever(void){app_tasks_supervise(0);osal_delay_ticks(1000);}
bool app_work_pool_attach_access(void){mark(TASK_PREPARE);return !executor_fail;}
void app_control_release(void){}
void tof_service_release(void){}
void app_console_release(void){}
bool app_console_bind_transport(const app_console_transport_t *port){assert(port&&port->start&&port->stop&&port->read&&port->write);mark(CONSOLE_BIND);return true;}
app_status_t bsp_serial_port_start(void){return APP_OK;}
void bsp_serial_port_stop(void){}
int bsp_serial_port_read_bytes(void *buf,uint32_t n,uint32_t t){(void)buf;(void)n;(void)t;return 0;}
app_status_t bsp_serial_port_write_binary(const uint8_t *buf,size_t n,uint32_t t){(void)buf;(void)n;(void)t;return APP_OK;}
app_status_t app_console_register_command(const app_console_command_t *command){(void)command;return APP_OK;}
app_status_t tray_device_register_console(app_console_register_fn fn){assert(fn==app_console_register_command);mark(MOTOR_CONSOLE);return APP_OK;}
app_status_t follow_service_start(void){mark(FOLLOW);return APP_OK;}
void device_diagnostics_read(device_diagnostic_t *out){(void)out;}
app_status_t app_control_register_console_commands(void (*diagnostics)(void),device_diag_read_t read_devices){
    assert(diagnostics==app_tasks_print_diagnostics&&read_devices==device_diagnostics_read);mark(CONTROL_CONSOLE);return console_fail?APP_ERR_NO_MEM:APP_OK;
}
app_status_t app_control_task_prepare(const osal_worker_t *w,pressure_read_t read){assert(read==pressure_device_read);return launch(w,APP_TASK_CONTROL,CONTROL,degraded||control_fail)?APP_OK:APP_FAIL;}
void app_control_request_stop(void){}
void app_control_close_ingress(void){}
app_status_t hand_controller_start(const keypad_port_t *port){assert(port==&fake_keypad);mark(HAND);return APP_OK;}
app_status_t ble_access_start(void){mark(BLE);return ble_fail?APP_FAIL:APP_OK;}
app_status_t ble_access_register_console_commands(void){mark(BLE_CONSOLE);return APP_OK;}
app_status_t tof_service_prepare(void){return launch(&app_task_table[APP_TASK_TOF].worker,APP_TASK_TOF,TOF,false)?APP_OK:APP_FAIL;}
void tof_service_request_stop(void){}
app_status_t d2_serial_protocol_register(void){mark(D2);return APP_OK;}
app_status_t app_console_prepare(void){return launch(&app_task_table[APP_TASK_USB].worker,APP_TASK_USB,USB,false)?APP_OK:APP_FAIL;}
void app_console_request_stop(void){}
void ble_access_confirm_running_image(void){assert(app_supervisor_ota_boot_allowed());mark(CONFIRM);}
static bool component_ready(app_component_t component){
    app_system_snapshot_t view;
    assert(app_supervisor_snapshot(&view));
    return (view.initialized_mask&(1U<<component))!=0;
}
static int verify_gate(unsigned omitted,bool missing,bool workers){
    /* Independent expected critical set; every step denied alone or omitted alone. */
    const app_boot_step_t required[]={APP_BOOT_TASK_TABLE,APP_BOOT_EXCHANGE,APP_BOOT_FAST_POOL,
        APP_BOOT_SLOW_POOL,APP_BOOT_STORAGE,APP_BOOT_PRESSURE_ADC,APP_BOOT_DESK_SERVICE,
        APP_BOOT_TRAY_STORE,APP_BOOT_MOTOR_TASK,APP_BOOT_CONTROL_TASK,APP_BOOT_HAND};
    bool blocked=!workers;
    for(unsigned j=0;j<sizeof(required)/sizeof(*required);++j)if(omitted==required[j])blocked=true;
    assert(!app_supervisor_ota_boot_allowed());
    for(unsigned i=0;i<APP_BOOT_STEP_COUNT;++i){
        if(i==omitted && missing)continue;
        app_supervisor_record_step((app_boot_step_t)i,i==omitted?APP_FAIL:APP_OK);
    }
    assert(!app_supervisor_ota_boot_allowed()); /* even all evidence cannot open before boot completion */
    assert(app_supervisor_finish_boot(workers)==!blocked);
    assert(app_supervisor_ota_boot_allowed()==!blocked);
    if(omitted<APP_BOOT_STEP_COUNT)app_supervisor_record_step((app_boot_step_t)omitted,APP_OK);
    assert(app_supervisor_ota_boot_allowed()==!blocked); /* later telemetry cannot upgrade boot approval */
    return 0;
}
int main(int argc,char **argv){
    if(argc==4 && !strcmp(argv[1],"gate-step"))return verify_gate((unsigned)atoi(argv[2]),atoi(argv[3])!=0,true);
    if(argc==2 && !strcmp(argv[1],"gate-workers"))return verify_gate(APP_BOOT_STEP_COUNT,false,false);
    assert(!app_supervisor_ota_boot_allowed());
    for(int i=1;i<argc;i++){
        if(!strcmp(argv[i],"degraded"))degraded=true;
        else if(!strcmp(argv[i],"desk-uart-fail"))desk_uart_fail=true;
        else if(!strcmp(argv[i],"desk-service-fail"))desk_service_fail=true;
        else if(!strcmp(argv[i],"pressure-adc-fail"))pressure_adc_fail=true;
        else if(!strcmp(argv[i],"console-fail"))console_fail=true;
        else if(!strcmp(argv[i],"executor-fail"))executor_fail=true;
        else if(!strcmp(argv[i],"exchange-fail"))exchange_fail=true;
        else if(!strcmp(argv[i],"control-fail"))control_fail=true;
        else if(!strcmp(argv[i],"late-control-return"))late_control_return=true;
        else if(!strcmp(argv[i],"ble-fail"))ble_fail=true;
        else if(!strcmp(argv[i],"storage-fail"))storage_fail=true;
        else assert(0);
    }
    if(setjmp(done)==0){
        app_main();
        assert(executor_fail && summary==3 && observed==0 && !app_supervisor_ota_boot_allowed());
        assert(count==sizeof(prepared_prefix)/sizeof(*prepared_prefix)+1U && !memcmp(trace,prepared_prefix,sizeof(prepared_prefix)));
        assert(trace[count-1]==DESK_STOP);
        assert(failures[APP_COMPONENT_SYSTEM]==1+(unsigned)exchange_fail);
        app_boot_step_view_t table;
        assert(app_supervisor_step_snapshot(APP_BOOT_TASK_TABLE,&table)&&table.attempts==1);
        assert(table.current_error==APP_ERR_INVALID_STATE);
        for(unsigned i=0;i<APP_TASK_COUNT;++i)assert(!running[i]);
        return 0;
    }
    assert(!executor_fail);
    assert(summary==(degraded||desk_uart_fail||desk_service_fail||pressure_adc_fail||console_fail||exchange_fail||control_fail||late_control_return||ble_fail||storage_fail?2U:1U));
    const unsigned sequence[]={PLATFORM,STORE,EXCHANGE,CONSOLE_BIND,DESK,TASK_PREPARE,FAST,SLOW,ADAPTER,MOTOR,MOTOR_CONSOLE,FOLLOW,
                               CONTROL_CONSOLE,CONTROL,HAND,BLE,BLE_CONSOLE,TOF,D2,USB,CONFIRM};
    unsigned j=0;
    const bool allow_confirmation=!(degraded||desk_service_fail||pressure_adc_fail||exchange_fail||control_fail||late_control_return||storage_fail);
    assert(app_supervisor_ota_boot_allowed()==allow_confirmation);
    for(unsigned i=0;i<sizeof(sequence)/sizeof(*sequence);++i){
        if(sequence[i]==CONFIRM && !allow_confirmation)continue;
        assert(j<count && trace[j++]==sequence[i]);
    }
    assert(j==count);
    if(degraded){
        assert(!running[APP_TASK_FAST] && !running[APP_TASK_MOTOR] && !running[APP_TASK_CONTROL]);
        assert(running[APP_TASK_BACKGROUND] && running[APP_TASK_TOF] && running[APP_TASK_USB]);
        assert(failures[APP_COMPONENT_KEYBOARD_DRIVER]==1 && failures[APP_COMPONENT_KEYBOARD]==1 &&
               failures[APP_COMPONENT_SYSTEM]==2);
    }else{
        for(unsigned i=0;i<APP_TASK_COUNT;++i)assert(running[i]==!(control_fail&&i==APP_TASK_CONTROL));
        for(unsigned i=0;i<APP_COMPONENT_COUNT;++i){
            const unsigned expected=i==APP_COMPONENT_DESK?(unsigned)desk_service_fail:
                (i==APP_COMPONENT_PLATFORM?(unsigned)(desk_uart_fail||pressure_adc_fail):
                 (i==APP_COMPONENT_SYSTEM?(unsigned)exchange_fail+(unsigned)control_fail:
                  (i==APP_COMPONENT_BLE?(unsigned)ble_fail:(i==APP_COMPONENT_STORAGE?(unsigned)storage_fail:0U))));
            assert(failures[i]==expected);
        }
    }
    app_system_snapshot_t snapshot;
    assert(app_supervisor_snapshot(&snapshot));
    const bool platform_fail = desk_uart_fail || pressure_adc_fail;
    assert(component_ready(APP_COMPONENT_DESK)==!desk_service_fail);
    assert(component_ready(APP_COMPONENT_PLATFORM)==!platform_fail);
    assert(!!(snapshot.failed_mask&(1U<<APP_COMPONENT_DESK))==desk_service_fail);
    assert(!!(snapshot.failed_mask&(1U<<APP_COMPONENT_PLATFORM))==platform_fail);
    app_boot_step_view_t uart,service,platform,adc;
    assert(app_supervisor_step_snapshot(APP_BOOT_DESK_UART,&uart)&&uart.attempts==1);
    assert(app_supervisor_step_snapshot(APP_BOOT_DESK_SERVICE,&service)&&service.attempts==1);
    assert(app_supervisor_step_snapshot(APP_BOOT_PLATFORM,&platform)&&platform.attempts==1);
    assert(app_supervisor_step_snapshot(APP_BOOT_PRESSURE_ADC,&adc)&&adc.attempts==1);
    assert(uart.current_error==(desk_uart_fail?APP_FAIL:APP_OK)&&uart.first_error==uart.current_error&&uart.last_error==uart.current_error);
    assert(service.current_error==(desk_service_fail?APP_FAIL:APP_OK));
    assert(platform.current_error==(platform_fail?APP_FAIL:APP_OK));
    assert(adc.current_error==(pressure_adc_fail?APP_FAIL:APP_OK));
    app_boot_step_view_t control_console,control_task;
    assert(app_supervisor_step_snapshot(APP_BOOT_CONTROL_CONSOLE,&control_console)&&control_console.attempts==1);
    assert(app_supervisor_step_snapshot(APP_BOOT_CONTROL_TASK,&control_task)&&control_task.attempts==1);
    assert(control_console.current_error==(console_fail?APP_ERR_NO_MEM:APP_OK));
    assert(control_task.current_error==((degraded||control_fail)?APP_FAIL:APP_OK));
    if(console_fail && !degraded && !control_fail)assert(running[APP_TASK_CONTROL]);
    if(degraded){
        assert(snapshot.failed_mask & (1U<<APP_COMPONENT_SYSTEM));
        assert(snapshot.failed_mask & (1U<<APP_COMPONENT_KEYBOARD));
        assert(!(snapshot.initialized_mask & (1U<<APP_COMPONENT_SYSTEM)));
        app_boot_step_view_t first, second;
        assert(app_supervisor_step_snapshot(APP_BOOT_FAST_POOL,&first) && first.attempts==1 && first.first_error!=APP_OK);
        assert(app_supervisor_step_snapshot(APP_BOOT_USB_TASK,&second) && second.current_error==APP_OK);
        fake_ms=123;
        app_supervisor_record_step(APP_BOOT_FAST_POOL,APP_OK);
        assert(app_supervisor_step_snapshot(APP_BOOT_FAST_POOL,&second)&&second.attempts==2&&second.first_error==first.first_error&&second.current_error==APP_OK);
        assert(!component_ready(APP_COMPONENT_SYSTEM)); /* independent Control failure remains */
        app_supervisor_record_step(APP_BOOT_CONTROL_TASK,APP_OK);
        assert(component_ready(APP_COMPONENT_SYSTEM));
    }else assert(component_ready(APP_COMPONENT_SYSTEM)==!(exchange_fail||control_fail));
    assert(app_task_table_stop_group(&app_tasks,APP_TASK_GROUP_APPLICATION));
    assert(app_task_table_stop_group(&app_tasks,APP_TASK_GROUP_BACKGROUND));
    for(unsigned i=0;i<APP_TASK_COUNT;++i)assert(!running[i]);
    return 0;
}
"""
cc = shutil.which("gcc") or shutil.which("clang")
assert cc, "Install a C11 host compiler"
with tempfile.TemporaryDirectory(prefix="od2-boot-phases-") as folder:
    t = Path(folder)
    (t/"boot.c").write_text(HARNESS,encoding="utf-8")
    (t/"app_log.h").write_text("#pragma once\nvoid test_log(const char *,const char *,...);\n"+"".join(f"#define APP_LOG{k}(tag,...) test_log(tag,__VA_ARGS__)\n" for k in "EWID"),encoding="utf-8")
    inc = [t, ROOT/"main", C/"application/tasks/src/core",C/"application/tasks/src/io_tasks", *sorted(C.rglob("include"))]
    exe = t/"boot.exe"
    src = [ROOT/"main/app_main.c", ROOT/"main/app_startup.c", C/"application/tasks/src/core/app_task_table.c", C/"application/tasks/src/core/app_task_owners.c"]
    subprocess.run([cc,"-std=c11","-Wall","-Werror",*[f"-I{x}" for x in inc],str(t/"boot.c"),*[str(x) for x in src],
                    str(C/"application/tasks/src/core/app_task_manager.c"),str(C/"application/governance/app_supervisor.c"),"-o",str(exe)],check=True,timeout=40)
    for params in ([],["degraded"],["desk-uart-fail"],["desk-uart-fail","desk-service-fail"],
                   ["desk-uart-fail","pressure-adc-fail"],["desk-service-fail"],["pressure-adc-fail"],
                   ["console-fail"],["executor-fail"],["exchange-fail"],["console-fail","degraded"],
                   ["control-fail"],["late-control-return"],["ble-fail"],["storage-fail"],
                   ["executor-fail","desk-service-fail","pressure-adc-fail"]):
        subprocess.run([str(exe),*params],check=True,timeout=10)
    for step in range(25):
        for missing in ("0","1"):
            subprocess.run([str(exe),"gate-step",str(step),missing],check=True,timeout=10)
    subprocess.run([str(exe),"gate-workers"],check=True,timeout=10)
print("PASS: real app_main + boot approval; 16 boot scenarios and 51 individual failed/missing-step/worker gate cases; normal/degraded/halted boot and desk retry; no device execution.")
