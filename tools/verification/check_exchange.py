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
    (tmp / "esp_err.h").write_text("typedef int esp_err_t;\n", encoding="utf-8")
    test = r"""
#include <assert.h>
#include <string.h>
#include "od2_exchange.h"
#include "od2_maintenance.h"
#include "osal_api.h"
static bool normal_take(od2_command_t *c, uint32_t timeout) {
    od2_delivery_t d; if (!od2_exchange_take_command(&d,timeout)) return false;
    assert(!d.canceled);*c=d.command; return true;
}
int main(void) {
    uint32_t permit=od2_maintenance_request();
    assert(permit&&!od2_maintenance_request()&&!od2_maintenance_granted(permit));
    assert(!od2_maintenance_decide(permit+1,true)&&od2_maintenance_decide(permit,true));
    assert(od2_maintenance_granted(permit));od2_maintenance_revoke(permit);
    assert(!od2_maintenance_granted(permit)&&!od2_maintenance_request());
    od2_maintenance_release(permit+1);assert(!od2_maintenance_request());od2_maintenance_release(permit);
    uint32_t next=od2_maintenance_request();assert(next&&next!=permit&&!od2_maintenance_decide(permit,true));
    assert(od2_maintenance_decide(next,false)&&!od2_maintenance_granted(next));od2_maintenance_release(next);
    od2_command_t x={.type=OD2_CMD_STATE_QUERY},y={0};
    od2_route_stats_t stats;
    assert(od2_exchange_start()); assert(!od2_exchange_command(&x));
    od2_observation_t view={.desk={.height_mm=700},.desk_valid=true,.keyboard_valid=true,
          .keyboard={.position_mm=14.5f},.follow_valid=true,.hand_saved_gear=2,.hand_save_sequence=9,.keyboard_max_mm=225};
    od2_observation_t read;
    assert(!od2_exchange_read_view(&read));
    od2_exchange_publish_view(&view);assert(!od2_exchange_read_view(&read));
    od2_exchange_open(OD2_ENDPOINT_CONTROL,true);
    od2_exchange_publish_view(&view);view.desk.height_mm=999;
    assert(od2_exchange_read_view(&read)&&read.desk.height_mm==700&&read.keyboard.position_mm==14.5f);
    od2_desk_snapshot_t desk;assert(od2_exchange_read_desk(&desk)&&desk.height_mm==700);
    uint8_t g;uint32_t seq;assert(od2_exchange_read_hand_save(&g,&seq)&&g==2&&seq==9);
    assert(od2_exchange_keyboard_max_mm()==225);
    od2_exchange_open(OD2_ENDPOINT_CONTROL,false);od2_exchange_publish_view(&view);
    assert(!od2_exchange_read_view(&read)&&!read.desk_valid&&!read.keyboard_valid);
    od2_exchange_open(OD2_ENDPOINT_CONTROL,true);assert(!od2_exchange_read_view(&read));
    for(unsigned round=0; round<100; ++round){
        for(unsigned i=0; i<8; ++i){x.request_id=i; assert(od2_exchange_command(&x));}
        assert(!od2_exchange_command(&x)); x.type=OD2_CMD_DESK_EMERGENCY_STOP;
        assert(od2_exchange_command(&x));assert(!od2_exchange_command(&x));
        x.type=OD2_CMD_KEYBOARD_EMERGENCY_STOP; assert(od2_exchange_command(&x));assert(!od2_exchange_command(&x));
        osal_delay_ticks(1);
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
    od2_command_t direct={.type=OD2_CMD_STATE_QUERY,.source=OD2_SOURCE_BLE_DIRECT,.request_id=1};
    assert(od2_exchange_command(&direct)&&normal_take(&y,0));
    od2_command_result_t first={.source=OD2_SOURCE_BLE_DIRECT,.request_id=1,.command_type=y.type,.trace_id=y.trace_id,.terminal_expected=true};
    od2_operation_outcome_t last={.source=OD2_SOURCE_BLE_DIRECT,.request_id=1,.command_type=y.type,.trace_id=y.trace_id,.os_error=22};
    strcpy(last.action_id,"a/b"); assert(od2_exchange_result(&first)); assert(od2_exchange_outcome(&last));
    last.action_id[0]='x';od2_state_changed_event_t state={.sequence=5};assert(od2_exchange_state(&state));
    od2_component_fault_event_t fault={.os_error=23};assert(od2_exchange_fault(&fault));
    assert(od2_exchange_peek_receipt(&notice)&&notice.kind==OD2_NOTICE_RESULT);
    assert(od2_exchange_peek_receipt(&notice)&&notice.kind==OD2_NOTICE_RESULT);
    assert(od2_exchange_finish_receipt(1,y.trace_id,OD2_NOTICE_RESULT));
    assert(od2_exchange_peek_receipt(&notice)&&notice.kind==OD2_NOTICE_OUTCOME&&!strcmp("a/b",notice.data.outcome.action_id));
    assert(od2_exchange_finish_receipt(1,y.trace_id,OD2_NOTICE_OUTCOME)&&!od2_exchange_peek_receipt(&notice));
    assert(od2_exchange_take_notice(&notice)&&notice.kind==OD2_NOTICE_FAULT&&notice.data.fault.os_error==23);
    assert(od2_exchange_take_notice(&notice)&&notice.kind==OD2_NOTICE_STATE&&notice.data.state.sequence==5);
    first.source=OD2_SOURCE_HAND_CONTROLLER;assert(od2_exchange_result(&first));assert(!od2_exchange_take_notice(&notice));
    for(int i=0;i<100;i++){state.sequence=i;state.changed_mask=1U<<(i%4);assert(od2_exchange_state(&state));}
    first.source=OD2_SOURCE_BLE_DIRECT;first.terminal_expected=false;
    for(int i=0;i<8;++i){
        direct.request_id=first.request_id=i+2;
        assert(od2_exchange_command(&direct)&&normal_take(&y,0));
        first.command_type=y.type;first.trace_id=y.trace_id;assert(od2_exchange_result(&first));
    }
    direct.request_id=99;assert(!od2_exchange_command(&direct));
    direct.type=OD2_CMD_KEYBOARD_EMERGENCY_STOP;assert(od2_exchange_command(&direct)&&normal_take(&y,0));
    first.request_id=99;first.command_type=y.type;first.trace_id=y.trace_id;assert(od2_exchange_result(&first));
    direct.request_id=100;assert(!od2_exchange_command(&direct));
    direct.request_id=0;assert(od2_exchange_command(&direct)&&normal_take(&y,0));
    assert(od2_exchange_fault(&fault));
    for(int i=0;i<8;++i){
        assert(od2_exchange_peek_receipt(&notice)&&notice.kind==OD2_NOTICE_RESULT&&notice.data.result.request_id==(unsigned)i+2);
        assert(od2_exchange_finish_receipt(i+2,notice.data.result.trace_id,OD2_NOTICE_RESULT));
    }
    assert(od2_exchange_peek_receipt(&notice)&&notice.data.result.request_id==99);
    assert(od2_exchange_finish_receipt(99,notice.data.result.trace_id,OD2_NOTICE_RESULT));
    assert(od2_exchange_take_notice(&notice)&&notice.kind==OD2_NOTICE_FAULT);
    assert(od2_exchange_take_notice(&notice)&&notice.kind==OD2_NOTICE_STATE&&notice.data.state.sequence==99&&notice.data.state.changed_mask==15U);
    od2_exchange_statistics(OD2_ENDPOINT_DIRECT,&stats);assert(stats.coalesced==99&&stats.peak>=11);
    od2_exchange_open(OD2_ENDPOINT_DIRECT,false); assert(!od2_exchange_fault(&fault));
    /* A normal control iteration selects urgent atomically, and only cancels affected older motion after actual dispatch. */
    x.type=OD2_CMD_DESK_HEIGHT;assert(od2_exchange_command(&x));
    x.type=OD2_CMD_KEYBOARD_POSITION;assert(od2_exchange_command(&x));
    x.type=OD2_CMD_DESK_GEAR_RUN;x.int_value=2;assert(od2_exchange_command(&x));
    x.type=OD2_CMD_DESK_EMERGENCY_STOP;assert(od2_exchange_command(&x));
    bool urgent=false;od2_delivery_t urgent_delivery;
    assert(od2_exchange_take_priority(&urgent_delivery,0,&urgent)&&urgent&&urgent_delivery.command.type==OD2_CMD_DESK_EMERGENCY_STOP);
    od2_exchange_finish_stop(true);
    assert(od2_exchange_take_priority(&urgent_delivery,0,&urgent)&&!urgent&&urgent_delivery.canceled&&urgent_delivery.command.type==OD2_CMD_DESK_HEIGHT);
    assert(od2_exchange_take_priority(&urgent_delivery,0,&urgent)&&!urgent&&!urgent_delivery.canceled&&urgent_delivery.command.type==OD2_CMD_KEYBOARD_POSITION);
    assert(od2_exchange_take_priority(&urgent_delivery,0,&urgent)&&!urgent&&urgent_delivery.canceled&&urgent_delivery.command.type==OD2_CMD_DESK_GEAR_RUN);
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
    assert(od2_exchange_take_stop(&y)&&y.type==OD2_CMD_DESK_EMERGENCY_STOP);
    od2_exchange_finish_stop(true);
    assert(od2_exchange_take_stop(&y)&&y.type==OD2_CMD_KEYBOARD_EMERGENCY_STOP);
    od2_exchange_finish_stop(true);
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
                    "-I", str(ex / "middleware/ipc/include"), "-I", str(ex / "middleware/osal/include"),
                    str(ex / "middleware/osal/src/osal_freertos.c"), str(ex / "middleware/osal/src/osal_od2.c"),
                    str(ex / "application/exchange/od2_exchange.c"),str(ex / "application/exchange/od2_receipts.c"),str(ex / "application/exchange/od2_trace.c"),str(ex / "application/exchange/od2_maintenance.c"), str(src), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
print("OD2 production exchange host contract PASS: capacity, FIFO, isolation, ownership, stats and replay.")
