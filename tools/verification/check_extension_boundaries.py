"""Architecture extension and negative gate checks, with production desk domain and Exchange."""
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
static const od2_desk_port_t alternate={start,stop,send,poll};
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
    (t/"app_log.h").write_text("#pragma once\n"+"".join(f"#define APP_LOG{k}(tag,...) ((void)(tag))\n" for k in "EWID"),encoding="utf-8")
    cc=shutil.which("gcc") or shutil.which("clang");assert cc
    inc=[t,C/"application/domain_services/include",C/"application/exchange/include",C/"common/contracts/include",C/"middleware/osal/include",C/"middleware/ipc/include"]
    # No BSP, drivers, hardware, core, preferences or SDK paths on this link.
    sources=[C/"application/domain_services/od2_desk_service.c",C/"application/exchange/od2_exchange.c",C/"application/exchange/od2_receipts.c",
             C/"middleware/osal/src/osal_freertos.c",C/"middleware/osal/src/osal_od2.c"]
    exe=t/"extend.exe"
    subprocess.run([cc,"-std=c11","-Wall","-Wextra","-Werror","-Wno-unused-variable",*[f"-I{x}" for x in inc],str(t/"h.c"),str(t/"ingress.c"),*[str(x) for x in sources],"-o",str(exe)],check=True,timeout=45)
    subprocess.run([str(exe)],check=True,timeout=10)
print("PASS: eight forbidden dependency mutations plus worker/GPIO boundary violations rejected; alternate desk port and new ingress linked without concrete drivers or Core.")
