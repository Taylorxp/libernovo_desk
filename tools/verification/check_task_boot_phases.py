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
#include <string.h>
#include "od2_task_table.h"
#include "od2_io_tasks.h"
#include "od2_ble.h"
#include "od2_console.h"
#include "od2_control_task.h"
#include "od2_control_console.h"
#include "od2_desk_service.h"
#include "od2_device_adapters.h"
#include "od2_exchange.h"
#include "od2_follow_service.h"
#include "od2_hand_controller.h"
#include "od2_keyboard.h"
#include "od2_tray_device.h"
#include "od2_platform.h"
#include "od2_serial_protocol.h"
#include "od2_supervisor.h"
#include "od2_tof_service.h"
#include "od2_work_pool.h"
#include "storage_backend.h"

enum {EXCHANGE,FAST,SLOW,STORE,PLATFORM,DESK,ADAPTER,MOTOR,MOTOR_CONSOLE,FOLLOW,CONTROL_CONSOLE,
      CONTROL,HAND,BLE,BLE_CONSOLE,TOF,D2,USB,CONFIRM};
static unsigned trace[32], count, failures[OD2_COMPONENT_COUNT], observed;
static uint32_t fake_ms;
volatile unsigned lock_depth;
static bool running[OD2_TASK_COUNT], degraded,desk_uart_fail,desk_service_fail,pressure_adc_fail;
static jmp_buf done;
static void mark(unsigned event){assert(count<32);trace[count++]=event;}
static unsigned row_id(const osal_worker_t *worker){
    for(unsigned i=0;i<OD2_TASK_COUNT;i++)if(worker==&od2_task_table[i].worker)return i;
    assert(0);return 0;
}
static bool launch(const osal_worker_t *worker,unsigned role,unsigned event,bool fail){
    assert(row_id(worker)==role && !running[role]);mark(event);
    if(fail)return false;
    return true;
}
void app_main(void);
#define RUN(name) void name(void *ctx){(void)ctx;assert(!"no worker or device execution in composition test");}
RUN(od2_work_pool_fast_run) RUN(od2_work_pool_slow_run) RUN(od2_motor_task_run)
RUN(od2_control_run) RUN(od2_tof_task_run) RUN(od2_usb_task_run)
void od2_motor_task_wake(void){}
bool osal_worker_start(const osal_worker_t *w,osal_task_entry_t expected){assert(w->entry==expected&&!running[row_id(w)]);running[row_id(w)]=true;return true;}
void osal_worker_join(const osal_worker_t *w){assert(running[row_id(w)]);running[row_id(w)]=false;}
bool osal_worker_running(const osal_worker_t *worker){return running[row_id(worker)];}
bool osal_worker_read_health(const osal_worker_t *worker,osal_worker_health_t *out){*out=(osal_worker_health_t){.running=running[row_id(worker)]};return true;}
bool osal_worker_is_current(const osal_worker_t *worker){(void)worker;return false;}
bool osal_worker_check_health(const osal_worker_t *worker,uint32_t now){assert(now==0);assert(row_id(worker)==observed++);return false;}
int64_t osal_now_us(void){return (int64_t)fake_ms*1000;}
void osal_critical_enter(osal_critical_t *l){(void)l;assert(!lock_depth++);}
void osal_critical_exit(osal_critical_t *l){(void)l;assert(lock_depth--==1);}
bool od2_exchange_fault(const od2_component_fault_event_t *event){assert(!lock_depth);++failures[event->component];return false;}
osal_ticks_t osal_ticks_from_ms(uint32_t ms){return ms;}
void osal_delay_ticks(osal_ticks_t ticks){assert(ticks==1000 && observed==OD2_TASK_COUNT);longjmp(done,1);}
bool od2_exchange_start(void){mark(EXCHANGE);return true;}
bool od2_work_pool_fast_prepare(const osal_worker_t *w){return launch(w,OD2_TASK_FAST,FAST,degraded);}
bool od2_work_pool_prepare(const osal_worker_t *w){return launch(w,OD2_TASK_BACKGROUND,SLOW,false);}
bool od2_work_pool_can_stop(const osal_worker_t *w){(void)w;return true;}
bool od2_work_pool_request_stop(const osal_worker_t *w){(void)w;return true;}
od2_status_t storage_backend_start(void){mark(STORE);return OD2_OK;}
od2_platform_init_result_t od2_platform_init(void){
    mark(PLATFORM);return (od2_platform_init_result_t){.desk_uart=!desk_uart_fail,.tray_uart=true,.limit_gpio=true,.pressure_adc=!pressure_adc_fail,.tray_bridge=true};
}
static const od2_desk_port_t fake_desk;
static const od2_keypad_port_t fake_keypad;
const od2_desk_port_t *od2_desk_device(void){return &fake_desk;}
const od2_keypad_port_t *od2_keypad_device(void){return &fake_keypad;}
bool od2_pressure_device_read(od2_pressure_sample_t *sample){(void)sample;return false;}
od2_status_t od2_desk_service_start(const od2_desk_port_t *port){assert(port==&fake_desk);mark(DESK);return desk_service_fail?OD2_FAIL:OD2_OK;}
static const od2_keyboard_driver_t dummy;
const od2_keyboard_driver_t *od2_tray_device_driver(void (*wake)(void)){
    assert(wake==od2_motor_task_wake);mark(ADAPTER);return &dummy;
}
od2_status_t od2_keyboard_start(const od2_keyboard_driver_t *driver){
    assert(driver==&dummy);return launch(&od2_task_table[OD2_TASK_MOTOR].worker,OD2_TASK_MOTOR,MOTOR,degraded)?OD2_OK:OD2_FAIL;
}
void od2_keyboard_stop(void){}
void od2_tray_device_release(void){}
void od2_work_pool_kick(void){}
static bool bound;
bool od2_work_pool_enable(od2_work_slot_t id){assert(id==OD2_WORK_TRAY_STORE&&!bound);bound=true;return true;}
void od2_work_pool_unbind(od2_work_slot_t id){assert(id==OD2_WORK_TRAY_STORE&&bound);bound=false;}
bool od2_tray_device_store_start(void (*wake)(void)){assert(wake==od2_work_pool_kick&&bound);return true;}
void od2_tray_device_store_stop(void){assert(!bound);}
void od2_tasks_print_diagnostics(void){}
void od2_tasks_supervise_forever(void){od2_tasks_supervise(0);osal_delay_ticks(1000);}
bool od2_work_pool_attach_access(void){return true;}
void od2_control_release(void){}
void od2_tof_service_release(void){}
void od2_console_release(void){}
bool od2_console_bind_transport(const od2_console_transport_t *port){assert(port&&port->start&&port->stop&&port->read&&port->write);return true;}
od2_status_t od2_serial_port_start(void){return OD2_OK;}
void od2_serial_port_stop(void){}
int od2_serial_port_read_bytes(void *buf,uint32_t n,uint32_t t){(void)buf;(void)n;(void)t;return 0;}
od2_status_t od2_serial_port_write_binary(const uint8_t *buf,size_t n,uint32_t t){(void)buf;(void)n;(void)t;return OD2_OK;}
od2_status_t od2_console_register_command(const od2_console_command_t *command){(void)command;return OD2_OK;}
od2_status_t od2_tray_device_register_console(od2_console_register_fn fn){assert(fn==od2_console_register_command);mark(MOTOR_CONSOLE);return OD2_OK;}
od2_status_t od2_follow_service_start(void){mark(FOLLOW);return OD2_OK;}
void od2_device_diagnostics_read(od2_device_diagnostic_t *out){(void)out;}
od2_status_t od2_control_register_console_commands(void (*diagnostics)(void),od2_device_diag_read_t read_devices){
    assert(diagnostics==od2_tasks_print_diagnostics&&read_devices==od2_device_diagnostics_read);mark(CONTROL_CONSOLE);return degraded?OD2_ERR_NO_MEM:OD2_OK;
}
od2_status_t od2_control_task_prepare(const osal_worker_t *w,od2_pressure_read_t read){assert(read==od2_pressure_device_read);return launch(w,OD2_TASK_CONTROL,CONTROL,false)?OD2_OK:OD2_FAIL;}
void od2_control_request_stop(void){}
void od2_control_close_ingress(void){}
od2_status_t od2_hand_controller_start(const od2_keypad_port_t *port){assert(port==&fake_keypad);mark(HAND);return OD2_OK;}
od2_status_t od2_ble_start(void){mark(BLE);return OD2_OK;}
od2_status_t od2_ble_register_console_commands(void){mark(BLE_CONSOLE);return OD2_OK;}
od2_status_t od2_tof_service_prepare(void){return launch(&od2_task_table[OD2_TASK_TOF].worker,OD2_TASK_TOF,TOF,false)?OD2_OK:OD2_FAIL;}
void od2_tof_service_request_stop(void){}
od2_status_t od2_serial_protocol_register(void){mark(D2);return OD2_OK;}
od2_status_t od2_console_prepare(void){return launch(&od2_task_table[OD2_TASK_USB].worker,OD2_TASK_USB,USB,false)?OD2_OK:OD2_FAIL;}
void od2_console_request_stop(void){}
void od2_ble_confirm_running_image(void){mark(CONFIRM);}
int main(int argc,char **argv){
    for(int i=1;i<argc;i++){
        if(!strcmp(argv[i],"degraded"))degraded=true;
        else if(!strcmp(argv[i],"desk-uart-fail"))desk_uart_fail=true;
        else if(!strcmp(argv[i],"desk-service-fail"))desk_service_fail=true;
        else if(!strcmp(argv[i],"pressure-adc-fail"))pressure_adc_fail=true;
        else assert(0);
    }
    if(setjmp(done)==0){app_main();assert(!"app_main rejected valid table");}
    const unsigned sequence[]={EXCHANGE,FAST,SLOW,STORE,PLATFORM,DESK,ADAPTER,MOTOR,MOTOR_CONSOLE,FOLLOW,
                               CONTROL_CONSOLE,CONTROL,HAND,BLE,BLE_CONSOLE,TOF,D2,USB,CONFIRM};
    unsigned j=0;
    for(unsigned i=0;i<sizeof(sequence)/sizeof(*sequence);++i){
        if(degraded && sequence[i]==CONTROL)continue;
        assert(j<count && trace[j++]==sequence[i]);
    }
    assert(j==count);
    if(degraded){
        assert(!running[OD2_TASK_FAST] && !running[OD2_TASK_MOTOR] && !running[OD2_TASK_CONTROL]);
        assert(running[OD2_TASK_BACKGROUND] && running[OD2_TASK_TOF] && running[OD2_TASK_USB]);
        assert(failures[OD2_COMPONENT_KEYBOARD_DRIVER]==1 && failures[OD2_COMPONENT_KEYBOARD]==1 &&
               failures[OD2_COMPONENT_SYSTEM]==2);
    }else{
        for(unsigned i=0;i<OD2_TASK_COUNT;++i)assert(running[i]);
        for(unsigned i=0;i<OD2_COMPONENT_COUNT;++i){
            const unsigned expected=i==OD2_COMPONENT_DESK?(unsigned)desk_service_fail:
                (i==OD2_COMPONENT_PLATFORM?(unsigned)(desk_uart_fail||pressure_adc_fail):0U);
            assert(failures[i]==expected);
        }
    }
    od2_system_snapshot_t snapshot;
    assert(od2_supervisor_snapshot(&snapshot));
    const bool platform_fail = desk_uart_fail || pressure_adc_fail;
    assert(od2_supervisor_component_ready(OD2_COMPONENT_DESK)==!desk_service_fail);
    assert(od2_supervisor_component_ready(OD2_COMPONENT_PLATFORM)==!platform_fail);
    assert(!!(snapshot.failed_mask&(1U<<OD2_COMPONENT_DESK))==desk_service_fail);
    assert(!!(snapshot.failed_mask&(1U<<OD2_COMPONENT_PLATFORM))==platform_fail);
    od2_boot_step_view_t uart,service,platform,adc;
    assert(od2_supervisor_step_snapshot(OD2_BOOT_DESK_UART,&uart)&&uart.attempts==1);
    assert(od2_supervisor_step_snapshot(OD2_BOOT_DESK_SERVICE,&service)&&service.attempts==1);
    assert(od2_supervisor_step_snapshot(OD2_BOOT_PLATFORM,&platform)&&platform.attempts==1);
    assert(od2_supervisor_step_snapshot(OD2_BOOT_PRESSURE_ADC,&adc)&&adc.attempts==1);
    assert(uart.current_error==(desk_uart_fail?OD2_FAIL:OD2_OK)&&uart.first_error==uart.current_error&&uart.last_error==uart.current_error);
    assert(service.current_error==(desk_service_fail?OD2_FAIL:OD2_OK));
    assert(platform.current_error==(platform_fail?OD2_FAIL:OD2_OK));
    assert(adc.current_error==(pressure_adc_fail?OD2_FAIL:OD2_OK));
    if(degraded){
        assert(snapshot.failed_mask & (1U<<OD2_COMPONENT_SYSTEM));
        assert(snapshot.failed_mask & (1U<<OD2_COMPONENT_KEYBOARD));
        assert(!(snapshot.initialized_mask & (1U<<OD2_COMPONENT_SYSTEM)));
        od2_boot_step_view_t first, second;
        assert(od2_supervisor_step_snapshot(OD2_BOOT_FAST_POOL,&first) && first.attempts==1 && first.first_error!=OD2_OK);
        assert(od2_supervisor_step_snapshot(OD2_BOOT_USB_TASK,&second) && second.current_error==OD2_OK);
        fake_ms=123;
        od2_supervisor_record_step(OD2_BOOT_FAST_POOL,OD2_OK);
        assert(od2_supervisor_step_snapshot(OD2_BOOT_FAST_POOL,&second)&&second.attempts==2&&second.first_error==first.first_error&&second.current_error==OD2_OK);
        assert(!od2_supervisor_component_ready(OD2_COMPONENT_SYSTEM)); /* independent Control failure remains */
        od2_supervisor_record_step(OD2_BOOT_CONTROL_TASK,OD2_OK);
        assert(od2_supervisor_component_ready(OD2_COMPONENT_SYSTEM));
    }else assert(od2_supervisor_component_ready(OD2_COMPONENT_SYSTEM));
    assert(od2_task_table_stop_group(&od2_tasks,OD2_TASK_GROUP_APPLICATION));
    assert(od2_task_table_stop_group(&od2_tasks,OD2_TASK_GROUP_BACKGROUND));
    for(unsigned i=0;i<OD2_TASK_COUNT;++i)assert(!running[i]);
    return 0;
}
"""
cc = shutil.which("gcc") or shutil.which("clang")
assert cc, "Install a C11 host compiler"
with tempfile.TemporaryDirectory(prefix="od2-boot-phases-") as folder:
    t = Path(folder)
    (t/"boot.c").write_text(HARNESS,encoding="utf-8")
    (t/"app_log.h").write_text("#pragma once\n"+"".join(f"#define APP_LOG{k}(tag,...) ((void)(tag))\n" for k in "EWID"),encoding="utf-8")
    inc = [t, ROOT/"main", C/"application/tasks/src/core",C/"application/tasks/src/io_tasks", *sorted(C.rglob("include"))]
    exe = t/"boot.exe"
    src = [ROOT/"main/app_main.c", C/"application/tasks/src/core/od2_task_table.c", C/"application/tasks/src/core/od2_task_owners.c"]
    subprocess.run([cc,"-std=c11","-Wall","-Werror",*[f"-I{x}" for x in inc],str(t/"boot.c"),*[str(x) for x in src],
                    str(C/"application/tasks/src/core/od2_task_manager.c"),str(C/"application/exchange/od2_supervisor.c"),"-o",str(exe)],check=True,timeout=40)
    for params in ([],["degraded"],["desk-uart-fail"],["desk-uart-fail","desk-service-fail"],
                   ["desk-uart-fail","pressure-adc-fail"],["desk-service-fail"],["pressure-adc-fail"]):
        subprocess.run([str(exe),*params],check=True,timeout=10)
print("PASS: real app_main + owner adapters + phase table; normal/degraded boot, desk retry and retained preflight/independent platform failure evidence; no device execution.")
