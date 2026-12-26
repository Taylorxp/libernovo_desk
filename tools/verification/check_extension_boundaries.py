"""Negative layer gates and positive replacement/ingress probes through real Core."""
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

ROOT=Path(__file__).resolve().parents[2]
C=ROOT/'components'
sys.path.insert(0,str(ROOT/'tools/py'))
from project_sources import source_paths
from architecture_check import architecture_violations

assert not architecture_violations(ROOT,source_paths(ROOT))
with tempfile.TemporaryDirectory(prefix="od2-boundary-negative-") as folder:
    temp=Path(folder)
    for part in ("components","main","cmake"):
        shutil.copytree(ROOT/part,temp/part)
    shutil.copy2(ROOT/"CMakeLists.txt",temp/"CMakeLists.txt")
    samples=[
        ("application/access","od2_hand_controller.c","od2_control.h","core"),
        ("application/access","od2_hand_controller.c","od2_m0603_link.h","m0603"),
        ("application/domain_services","od2_desk_service.c","drv_jcb35n_desk.h","jcb35n"),
        ("application/core","od2_control.c","osal_api.h","osal"),
        ("application/core","od2_control.c","od2_device_adapters.h","device"),
        ("application/preferences","od2_persist_jobs.c","od2_work_pool.h","tasks"),
        ("hardware/device","od2_desk_device.c","od2_console.h","access"),
        ("application/access","od2_hand_controller.c","od2_work_pool.h","tasks"),
    ]
    for component,name,header,dependency in samples:
        directory=temp/"components"/component
        source=next(directory.rglob(name));cmake=directory/"CMakeLists.txt"
        before=source.read_text(encoding="utf-8");config=cmake.read_text(encoding="utf-8")
        source.write_text(before+f'\n#include "{header}"\n',encoding="utf-8")
        cmake.write_text(config.replace("PRIV_REQUIRES ","PRIV_REQUIRES "+dependency+" ",1),encoding="utf-8")
        violations=architecture_violations(temp,source_paths(temp))
        assert any("reverse-layer include" in x and header in x for x in violations),(name,violations)
        assert any("forbidden layer dependency" in x and dependency in x for x in violations),(name,violations)
        source.write_text(before,encoding="utf-8");cmake.write_text(config,encoding="utf-8")
    f=temp/"components/application/access/od2_hand_controller.c"
    before=f.read_text(encoding="utf-8")
    f.write_text(before+"\nvoid forbidden(void){osal_worker_start(0,0);gpio_set_level(1,0);}\n",encoding="utf-8")
    errors=architecture_violations(temp,source_paths(temp))
    assert any("task lifecycle outside" in e for e in errors)
    assert any("board resource SDK operation outside" in e for e in errors)
    f.write_text(before,encoding="utf-8")
    # A second arbitrary Access source using only the typed route is legal.
    f=temp/"components/application/access/extension_probe.c"
    f.write_text('#include "od2_exchange.h"\nbool extension_probe(const od2_command_t *command){return od2_exchange_command(command);}\n',encoding="utf-8")
    assert not architecture_violations(temp,source_paths(temp))
    f.unlink()

# An independently implemented device port does not require any existing device or driver target.
H=r"""
#include <assert.h>
#include <string.h>
#include "od2_desk_service.h"
#include "od2_exchange.h"
#include "osal_api.h"
static bool started;
static unsigned height;
static bool start(void){started=true;return true;}
static void stop(void){started=false;}
static bool send(od2_desk_output_kind_t kind,uint16_t value){
    assert(started);if(kind==OD2_DESK_OUTPUT_HEIGHT)height=value;return true;
}
static bool poll(od2_desk_feedback_t *feedback){
    if(!height)return false;
    *feedback=(od2_desk_feedback_t){.height_valid=true,.height_mm=(int32_t)height};return true;
}
static const od2_desk_port_t alternate={.start=start,.stop=stop,.send=send,.poll=poll,.startup_guard_ms=2000,.manual_refresh_ms=200};
/* Synthetic new access uses value contract, not Core or Device headers. */
extern bool extension_probe(int32_t height);
int main(void){
    assert(od2_desk_service_start(&alternate)==OD2_OK);
    assert(od2_exchange_start());od2_exchange_open(OD2_ENDPOINT_CONTROL,true);
    assert(extension_probe(801));
    od2_delivery_t delivery;bool urgent;
    assert(od2_exchange_take_priority(&delivery,0,&urgent)&&!urgent);
    assert(delivery.command.type==OD2_CMD_DESK_HEIGHT&&delivery.command.int_value==801);
    assert(od2_desk_service_handle(&delivery.command)==OD2_OK&&height==801);
    od2_desk_service_tick(2400);
    od2_desk_snapshot_t snapshot;assert(od2_desk_service_snapshot(&snapshot)&&snapshot.height_mm==801&&!snapshot.moving);
    od2_desk_service_stop();assert(!started);
    return 0;
}
"""
INGRESS=r"""
#include "od2_exchange.h"
bool extension_probe(int32_t height){
    const od2_command_t c={.type=OD2_CMD_DESK_HEIGHT,.source=OD2_SOURCE_UNKNOWN,.int_value=height};
    return od2_exchange_command(&c);
}
"""
with tempfile.TemporaryDirectory(prefix="od2-extend-") as folder:
    t=Path(folder)
    (t/"h.c").write_text(H,encoding="utf-8")
    (t/"ingress.c").write_text(INGRESS,encoding="utf-8")
    (t/"app_log.h").write_text("#pragma once\n#include <stdio.h>\n"+"".join(f"#define APP_LOG{k}(tag,...) do {{ (void)(tag); if(0) printf(__VA_ARGS__); }} while(0)\n" for k in "EWID"),encoding="utf-8")
    cc=shutil.which("gcc") or shutil.which("clang");assert cc
    inc=[t,C/"application/domain_services/include",C/"application/exchange/include",C/"common/contracts/include",C/"middleware/osal/include",C/"middleware/ipc/include"]
    # No BSP, drivers, hardware, core, preferences or SDK paths on this link.
    sources=[C/"application/domain_services/od2_desk_service.c",C/"application/exchange/od2_exchange.c",C/"application/exchange/od2_receipts.c",C/"application/exchange/od2_trace.c",
             C/"middleware/osal/src/osal_freertos.c",C/"middleware/osal/src/osal_od2.c"]
    exe=t/"extend.exe"
    subprocess.run([cc,"-std=c11","-Wall","-Wextra","-Werror","-Wno-unused-variable",*[f"-I{x}" for x in inc],str(t/"h.c"),str(t/"ingress.c"),*[str(x) for x in sources],"-o",str(exe)],check=True,timeout=45)
    subprocess.run([str(exe)],check=True,timeout=10)
# The minimal link above proves the isolated desk port. This second executable includes all
# production Core/Domain modules, not a Core stub. Simulated capabilities are supplied by the
# fixture; no concrete device, Access transport, RTOS scheduler, SDK or physical motor is linked.
FULL=r"""
#include <assert.h>
#include <string.h>
#include "od2_control.h"
#include "od2_desk_service.h"
#include "od2_exchange.h"
#include "od2_follow_service.h"
#include "od2_keyboard.h"
#include "osal_api.h"

static unsigned height=750, height_outputs, query_outputs, direction_outputs;
static bool started;
static uint32_t sample_ms=0;
static bool desk_start(void){started=true;return true;}
static void desk_stop(void){started=false;}
static bool desk_send(od2_desk_output_kind_t kind,uint16_t value){
    assert(started);
    if(kind==OD2_DESK_OUTPUT_HEIGHT){height=value;++height_outputs;}
    if(kind==OD2_DESK_OUTPUT_QUERY)++query_outputs;
    if(kind==OD2_DESK_OUTPUT_UP)++direction_outputs;
    return true;
}
static bool desk_poll(od2_desk_feedback_t *out){
    *out=(od2_desk_feedback_t){.height_valid=true,.height_mm=(int32_t)height};
    return true;
}
/* Alternate controller with a distinct explicit timing contract. */
static const od2_desk_port_t alternate={.start=desk_start,.stop=desk_stop,.send=desk_send,
    .poll=desk_poll,.startup_guard_ms=80,.manual_refresh_ms=35};
static od2_keyboard_snapshot_t tray={.online=true,.origin_valid=true,.position_mm=20,.position_valid=true,.idle_mode_verified=true};
static od2_status_t tray_start(void *ctx){(void)ctx;return OD2_OK;}
static void tray_shutdown(void *ctx){(void)ctx;}
static od2_status_t tray_target(void *ctx,int32_t um){(void)ctx;(void)um;return OD2_OK;}
static od2_status_t tray_stop(void *ctx){(void)ctx;return OD2_OK;}
static bool tray_snapshot(void *ctx,od2_keyboard_snapshot_t *out){
    (void)ctx;*out=tray;out->velocity_sampled_ms=sample_ms;out->position_sampled_ms=sample_ms;return true;
}
static const od2_keyboard_driver_ops_t tray_ops={.start=tray_start,.stop=tray_shutdown,
    .set_target_um=tray_target,.stop_motion=tray_stop,.get_snapshot=tray_snapshot};
static const od2_keyboard_driver_t tray_port={.identifier="alternate",.command_max_mm=225,
    .structural_max_mm=230,.capabilities=OD2_KEYBOARD_CAP_POSITION,.ops=&tray_ops};
static uint32_t now(void){return sample_ms;}
static bool read_pressure(od2_pressure_sample_t *s){
    *s=(od2_pressure_sample_t){.raw_a=100,.raw_b=100,.valid_mask=3};return true;
}
static bool read_tof(od2_tof_status_t *s){memset(s,0,sizeof *s);return false;}
static bool persist(const od2_persist_request_t *r){(void)r;return false;}
static unsigned accepted_results, rejected_results, completions;
static bool note_result(const od2_command_result_t *r){
    if(r->error==OD2_OK)++accepted_results;else ++rejected_results;
    return od2_exchange_result(r);
}
static bool note_outcome(const od2_operation_outcome_t *r){
    if(r->outcome==OD2_COMMAND_OUTCOME_COMPLETED)++completions;
    return od2_exchange_outcome(r);
}
static const od2_control_io_t io={.now_ms=now,.read_tof=read_tof,.publish_view=od2_exchange_publish_view,
    .result=note_result,.outcome=note_outcome,.state=od2_exchange_state,.gear=od2_exchange_gear,.persist=persist};
extern bool extension_probe(int32_t height);
extern bool extension_rule(void);
static bool consume(void){
    od2_delivery_t d;bool urgent;
    assert(od2_exchange_take_priority(&d,0,&urgent)&&!urgent&&!d.canceled);
    return od2_control_process(&d.command,d.canceled);
}
static void tick(uint32_t t){
    osal_delay_ticks(t-sample_ms);sample_ms=t;od2_desk_service_tick(t);od2_keyboard_tick(t);od2_control_tick(t);
}
int main(void){
    od2_desk_port_t invalid=alternate;invalid.manual_refresh_ms=0;
    assert(od2_desk_service_start(&invalid)==OD2_ERR_INVALID_ARG);
    assert(od2_desk_service_start(&alternate)==OD2_OK);
    assert(od2_keyboard_start(&tray_port)==OD2_OK);
    assert(od2_follow_service_start()==OD2_OK);
    assert(od2_exchange_start());od2_exchange_open(OD2_ENDPOINT_CONTROL,true);
    const od2_control_config_t cfg={.keyboard_follow_height_delta_mm=20,.keyboard_follow_safe_distance_mm=30,
        .keyboard_speed_rpm=40,.pressure_read=read_pressure,.pressure_delta_raw=400,.pressure_restore_error=OD2_OK};
    assert(od2_control_prepare(&cfg,&io));od2_control_activate(false);
    tick(79);assert(!query_outputs);
    tick(80);assert(query_outputs==1);
    /* A real Core gate rejects a newly introduced one-way ingress while maintenance is closed. */
    od2_control_maintenance_set(true);
    assert(extension_probe(801)&&!consume()&&!height_outputs);
    od2_control_maintenance_set(false);
    assert(extension_probe(801)&&consume()&&height_outputs==1&&height==801);
    tick(300);assert(completions==1);
    od2_observation_t view;assert(od2_exchange_read_view(&view)&&view.desk.height_mm==801&&!view.desk.moving);
    /* A synthetic business rule reads the published observation and reuses the existing command contract.
       It does not modify Core or Driver; a new native capability/real arbitration rule could legitimately do so. */
    assert(extension_rule()&&consume()&&height==850&&height_outputs==2);
    tick(530);assert(completions==2&&od2_exchange_read_view(&view)&&view.desk.height_mm==850&&!view.desk.moving);
    assert(rejected_results==1&&accepted_results==2);
    assert(od2_control_maintenance_reason(530)==OD2_MAINT_REASON_NONE);
    tray.idle_mode_verified=false;tray.current_loop_active=true;
    od2_keyboard_tick(530);assert(od2_control_maintenance_reason(530)!=OD2_MAINT_REASON_NONE);
    tray.idle_mode_verified=true;tray.current_loop_active=false;od2_keyboard_tick(530);
    assert(od2_control_maintenance_reason(530)==OD2_MAINT_REASON_NONE);
    od2_exchange_open(OD2_ENDPOINT_DIRECT,true);
    const od2_command_t direct={.type=OD2_CMD_DESK_HEIGHT,.source=OD2_SOURCE_BLE_DIRECT,.request_id=17,.request_text="trace-real",.int_value=860};
    uint32_t trace_id=0;
    assert(od2_exchange_submit(&direct,&trace_id)==OD2_ADMISSION_QUEUED&&trace_id&&consume());
    od2_notice_t notice;
    assert(od2_exchange_peek_receipt(&notice)&&notice.kind==OD2_NOTICE_RESULT&&notice.data.result.trace_id==trace_id);
    assert(od2_exchange_finish_receipt(17,trace_id,OD2_NOTICE_RESULT));
    tick(800);
    assert(od2_exchange_peek_receipt(&notice)&&notice.kind==OD2_NOTICE_OUTCOME&&notice.data.outcome.trace_id==trace_id);
    assert(od2_exchange_finish_receipt(17,trace_id,OD2_NOTICE_OUTCOME));
    /* Actual desk service honors the alternate device timing; no 200 ms hard-coded refresh remains. */
    assert(od2_desk_service_handle(&(od2_command_t){.type=OD2_CMD_DESK_UP,.bool_value=true})==OD2_OK);
    assert(direction_outputs==1);
    tick(834);assert(direction_outputs==1);
    tick(835);assert(direction_outputs==2);
    od2_control_deactivate();od2_follow_service_stop();od2_keyboard_stop();od2_desk_service_stop();
    assert(!started);
    return 0;
}
"""
RULE=r"""
#include "od2_exchange.h"
bool extension_rule(void){
    od2_desk_snapshot_t desk;
    if(!od2_exchange_read_desk(&desk)||!desk.height_valid||desk.height_mm!=801||desk.moving)return false;
    return od2_exchange_command(&(od2_command_t){.type=OD2_CMD_DESK_HEIGHT,.source=OD2_SOURCE_UNKNOWN,.int_value=850});
}
"""
with tempfile.TemporaryDirectory(prefix="od2-core-extension-") as folder:
    t=Path(folder)
    (t/"full.c").write_text(FULL,encoding="utf-8")
    (t/"ingress.c").write_text(INGRESS,encoding="utf-8")
    (t/"rule.c").write_text(RULE,encoding="utf-8")
    (t/"app_log.h").write_text("#pragma once\n#include <stdio.h>\n"+"".join(f"#define APP_LOG{k}(tag,...) do {{ (void)(tag); if(0) printf(__VA_ARGS__); }} while(0)\n" for k in "EWID"),encoding="utf-8")
    cc=shutil.which("gcc") or shutil.which("clang");assert cc
    inc=[t,C/"application/core/include",C/"application/domain_services/include",C/"application/exchange/include",
         C/"common/contracts/include",C/"middleware/osal/include",C/"middleware/ipc/include"]
    src=[*sorted((C/"application/core").glob("*.c")),*sorted((C/"application/domain_services").glob("*.c")),
         C/"common/contracts/od2_contracts.c",C/"application/exchange/od2_exchange.c",C/"application/exchange/od2_receipts.c",C/"application/exchange/od2_trace.c",
         C/"middleware/osal/src/osal_freertos.c",C/"middleware/osal/src/osal_od2.c"]
    exe=t/"core.exe"
    # GCC host reports the legacy pressure diagnostic ternary signedness (ESP compiler uses different flags).
    subprocess.run([cc,"-std=c11","-Wall","-Wextra","-Werror","-Wno-unused-variable","-Wno-sign-compare",*[f"-I{x}" for x in inc],str(t/"full.c"),
                    str(t/"ingress.c"),str(t/"rule.c"),*[str(x) for x in src],"-lm","-o",str(exe)],check=True,timeout=45)
    subprocess.run([str(exe)],check=True,timeout=10)
print("PASS: negative layer/worker/GPIO gates; alternate desk and ingress isolated link, real Core admission, maintenance rejection, simulated feedback/observation, reused business command and device-owned timing.")
