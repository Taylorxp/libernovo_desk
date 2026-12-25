"""Run production OD2 typed routes with deterministic host RTOS shims; no firmware or device I/O."""
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
CC = shutil.which("gcc") or shutil.which("clang")
if not CC:
    raise SystemExit("Install a C11 host gcc or clang on PATH")
with tempfile.TemporaryDirectory(prefix="od2-routes-") as td:
    tmp = Path(td)
    (tmp / "freertos").mkdir()
    (tmp / "esp_err.h").write_text("typedef int esp_err_t;\n", encoding="utf-8")
    (tmp / "freertos" / "FreeRTOS.h").write_text(
        "#pragma once\n#include <stdint.h>\n"
        "typedef uint32_t TickType_t; typedef int portMUX_TYPE;\n"
        "#define portMUX_INITIALIZER_UNLOCKED 0\n"
        "#define portENTER_CRITICAL(p) ((void)(p))\n#define portEXIT_CRITICAL(p) ((void)(p))\n"
        "#define pdMS_TO_TICKS(v) (v)\n#define pdTICKS_TO_MS(v) (v)\n", encoding="utf-8")
    (tmp / "freertos" / "task.h").write_text(
        "extern TickType_t clock_tick; static inline TickType_t xTaskGetTickCount(void) {return clock_tick;}\n",
        encoding="utf-8")
    (tmp / "freertos" / "semphr.h").write_text(
        "typedef unsigned StaticSemaphore_t;typedef unsigned *SemaphoreHandle_t;\n"
        "static inline unsigned *xSemaphoreCreateBinaryStatic(unsigned *s){*s=0;return s;}\n"
        "static inline int xSemaphoreGive(unsigned *s){*s=1;return 1;}\n"
        "static inline int xSemaphoreTake(unsigned *s,TickType_t t){(void)t;unsigned old=*s;*s=0;return old;}\n",
        encoding="utf-8")
    test = r"""
#include <assert.h>
#include <string.h>
#include "od2_exchange.h"
uint32_t clock_tick;
static bool normal_take(od2_command_t *c, uint32_t timeout) {
    od2_delivery_t d; if (!od2_exchange_take_command(&d,timeout)) return false;
    assert(!d.canceled);*c=d.command; return true;
}
int main(void) {
    od2_command_t x={.type=OD2_CMD_STATE_QUERY},y={0};
    od2_route_stats_t stats;
    assert(od2_exchange_start()); assert(!od2_exchange_command(&x));
    od2_exchange_open(OD2_ENDPOINT_CONTROL,true);
    for(unsigned round=0; round<100; ++round){
        for(unsigned i=0; i<8; ++i){x.request_id=i; assert(od2_exchange_command(&x));}
        assert(!od2_exchange_command(&x)); x.type=OD2_CMD_DESK_EMERGENCY_STOP;
        assert(od2_exchange_command(&x));assert(!od2_exchange_command(&x));
        x.type=OD2_CMD_KEYBOARD_EMERGENCY_STOP; assert(od2_exchange_command(&x));assert(!od2_exchange_command(&x));
        ++clock_tick;
        for(unsigned i=0; i<8; ++i){assert(normal_take(&y,0)&&y.request_id==i&&y.type==OD2_CMD_STATE_QUERY);}
        assert(normal_take(&y,0)&&y.type==OD2_CMD_DESK_EMERGENCY_STOP);
        assert(normal_take(&y,0)&&y.type==OD2_CMD_KEYBOARD_EMERGENCY_STOP);
        assert(!normal_take(&y,0));x.type=OD2_CMD_STATE_QUERY;
    }
    assert(od2_exchange_command(&x));od2_exchange_open(OD2_ENDPOINT_CONTROL,false);
    od2_exchange_open(OD2_ENDPOINT_CONTROL,true);assert(!normal_take(&y,0));
    od2_exchange_statistics(OD2_ENDPOINT_CONTROL,&stats);
    assert(stats.closed==1 && stats.full==300 && stats.peak==10 && stats.discarded==1 && stats.delivered==1000 && stats.max_wait_ms==1);
    od2_mesh_gear_event_t gear={0},out={0}; od2_exchange_open(OD2_ENDPOINT_MESH,true);
    for(unsigned i=0;i<4;++i){gear.gear=i+1;assert(od2_exchange_gear(&gear));}
    assert(!od2_exchange_gear(&gear)); for(unsigned i=0;i<4;++i){assert(od2_exchange_take_gear(&out)&&out.gear==i+1);}
    od2_exchange_open(OD2_ENDPOINT_DIRECT,true); od2_notice_t notice;
    od2_command_result_t first={.source=OD2_SOURCE_BLE_DIRECT,.request_id=1,.error=7};
    od2_operation_outcome_t last={.source=OD2_SOURCE_BLE_DIRECT,.request_id=1,.os_error=22};
    strcpy(last.action_id,"a/b"); assert(od2_exchange_result(&first)); assert(od2_exchange_outcome(&last));
    last.action_id[0]='x';od2_state_changed_event_t state={.sequence=5};assert(od2_exchange_state(&state));
    od2_component_fault_event_t fault={.os_error=23};assert(od2_exchange_fault(&fault));
    assert(od2_exchange_take_notice(&notice)&&notice.kind==OD2_NOTICE_RESULT&&notice.data.result.error==7);
    assert(od2_exchange_take_notice(&notice)&&notice.kind==OD2_NOTICE_OUTCOME&&!strcmp("a/b",notice.data.outcome.action_id));
    assert(od2_exchange_take_notice(&notice)&&notice.kind==OD2_NOTICE_STATE&&notice.data.state.sequence==5);
    assert(od2_exchange_take_notice(&notice)&&notice.kind==OD2_NOTICE_FAULT&&notice.data.fault.os_error==23);
    first.source=OD2_SOURCE_HAND_CONTROLLER;assert(od2_exchange_result(&first));assert(!od2_exchange_take_notice(&notice));
    for(int i=0;i<8;++i)assert(od2_exchange_state(&state));assert(!od2_exchange_state(&state));
    od2_exchange_open(OD2_ENDPOINT_DIRECT,false); assert(!od2_exchange_fault(&fault));
    /* During persistence, STOP can overtake, but old motor intents never restart afterwards. */
    x.type=OD2_CMD_KEYBOARD_POSITION; assert(od2_exchange_command(&x));
    x.type=OD2_CMD_STATE_QUERY; assert(od2_exchange_command(&x));
    x.type=OD2_CMD_DESK_GEAR_RUN; x.int_value=2; assert(od2_exchange_command(&x));
    x.type=OD2_CMD_DESK_STOP; assert(od2_exchange_command(&x));
    x.type=OD2_CMD_DESK_UP;x.bool_value=true;assert(od2_exchange_command(&x));
    assert(od2_exchange_take_stop(&y)&&y.type==OD2_CMD_DESK_STOP);
    x.type=OD2_CMD_KEYBOARD_HOME;assert(od2_exchange_command(&x)); /* concurrent newer intent */
    od2_exchange_finish_stop(true);
    od2_delivery_t d;
    assert(od2_exchange_take_command(&d,0)&&d.canceled&&d.command.type==OD2_CMD_KEYBOARD_POSITION);
    assert(normal_take(&y,0)&&y.type==OD2_CMD_STATE_QUERY);
    assert(od2_exchange_take_command(&d,0)&&d.canceled&&d.command.type==OD2_CMD_DESK_GEAR_RUN);
    assert(normal_take(&y,0)&&y.type==OD2_CMD_DESK_UP);
    assert(normal_take(&y,0)&&y.type==OD2_CMD_KEYBOARD_HOME);
    assert(!od2_exchange_take_stop(&y));
    x.type=OD2_CMD_FOLLOW_SET;x.bool_value=true;assert(od2_exchange_command(&x));
    x.type=OD2_CMD_KEYBOARD_EMERGENCY_STOP;assert(od2_exchange_command(&x));
    assert(od2_exchange_take_stop(&y)); od2_exchange_finish_stop(false);
    assert(normal_take(&y,0)&&y.type==OD2_CMD_FOLLOW_SET);
    x.type=OD2_CMD_STATE_QUERY;for(int i=0;i<8;i++)assert(od2_exchange_command(&x));
    x.type=OD2_CMD_DESK_DOWN;x.bool_value=false;assert(od2_exchange_command(&x));
    x.type=OD2_CMD_KEYBOARD_STOP;assert(od2_exchange_command(&x));
    x.type=OD2_CMD_DESK_EMERGENCY_STOP;assert(od2_exchange_command(&x));
    x.type=OD2_CMD_KEYBOARD_EMERGENCY_STOP;assert(od2_exchange_command(&x));
    assert(od2_exchange_take_stop(&y)&&y.type==OD2_CMD_DESK_DOWN&&!y.bool_value);
    od2_exchange_finish_stop(true);
    od2_exchange_statistics(OD2_ENDPOINT_CONTROL,&stats);assert(stats.peak==12);
    return 0;
}"""
    src = tmp / "test.c"
    src.write_text(test, encoding="utf-8")
    exe = tmp / "routes.exe"
    ex = ROOT / "components"
    subprocess.run([CC, "-std=c11", "-Wall", "-Werror", "-Wno-misleading-indentation",
                    "-I", str(tmp), "-I", str(ex / "common/contracts/include"), "-I", str(ex / "application/exchange/include"),
                    str(ex / "application/exchange/od2_exchange.c"), str(src), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
print("OD2 production exchange host contract PASS: capacity, FIFO, isolation, ownership, stats and replay.")
