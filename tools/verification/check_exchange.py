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
#include "app_exchange.h"
#include "app_maintenance.h"
#include "osal_api.h"
static bool normal_take(app_command_t *c, uint32_t timeout) {
    app_delivery_t d;bool urgent=false;if(!app_exchange_take_priority(&d,timeout,&urgent))return false;
    if(urgent)app_exchange_finish_stop(true);
    assert(!d.canceled);*c=d.command; return true;
}
int main(void) {
    uint32_t permit=app_maintenance_request();
    assert(permit&&!app_maintenance_request()&&!app_maintenance_granted(permit));
    assert(!app_maintenance_decide_reason(permit+1,APP_MAINT_REASON_NONE)&&app_maintenance_decide_reason(permit,APP_MAINT_REASON_NONE));
    assert(app_maintenance_granted(permit));app_maintenance_revoke_reason(permit,APP_MAINT_REASON_UNSPECIFIED);
    assert(!app_maintenance_granted(permit)&&!app_maintenance_request());
    app_maintenance_release(permit+1);assert(!app_maintenance_request());app_maintenance_release(permit);
    uint32_t next=app_maintenance_request();assert(next&&next!=permit&&!app_maintenance_decide_reason(permit,APP_MAINT_REASON_NONE));
    assert(app_maintenance_decide_reason(next,APP_MAINT_REASON_UNSPECIFIED)&&!app_maintenance_granted(next));app_maintenance_release(next);
    app_command_t x={.type=APP_CMD_STATE_QUERY},y={0};
    app_route_stats_t stats;
    /* Board preflight emits fault evidence before Exchange is initialized; closed route must refuse safely. */
    app_component_fault_event_t early_boot_fault={.os_error=77};
    assert(!app_exchange_fault(&early_boot_fault));
    app_exchange_statistics(APP_ENDPOINT_DIRECT,&stats);assert(stats.closed==1);
    assert(app_exchange_start()); assert(!app_exchange_command(&x));
    app_observation_t view={.desk={.height_mm=700},.desk_valid=true,.keyboard_valid=true,
          .keyboard={.position_mm=14.5f},.follow_valid=true,.hand_saved_gear=2,.hand_save_sequence=9,.keyboard_max_mm=225};
    app_observation_t read;
    assert(!app_exchange_read_view(&read));
    app_exchange_publish_view(&view);assert(!app_exchange_read_view(&read));
    app_exchange_open(APP_ENDPOINT_CONTROL,true);
    app_exchange_publish_view(&view);view.desk.height_mm=999;
    assert(app_exchange_read_view(&read)&&read.desk.height_mm==700&&read.keyboard.position_mm==14.5f);
    desk_snapshot_t desk;assert(app_exchange_read_desk(&desk)&&desk.height_mm==700);
    uint8_t g;uint32_t seq;assert(app_exchange_read_hand_save(&g,&seq)&&g==2&&seq==9);
    assert(app_exchange_keyboard_max_mm()==225);
    app_exchange_open(APP_ENDPOINT_CONTROL,false);app_exchange_publish_view(&view);
    assert(!app_exchange_read_view(&read)&&!read.desk_valid&&!read.keyboard_valid);
    app_exchange_open(APP_ENDPOINT_CONTROL,true);assert(!app_exchange_read_view(&read));
    for(unsigned round=0; round<100; ++round){
        for(unsigned i=0; i<8; ++i){x.request_id=i; assert(app_exchange_command(&x));}
        assert(!app_exchange_command(&x)); x.type=APP_CMD_DESK_EMERGENCY_STOP;
        assert(app_exchange_command(&x));assert(!app_exchange_command(&x));
        x.type=APP_CMD_KEYBOARD_EMERGENCY_STOP; assert(app_exchange_command(&x));assert(!app_exchange_command(&x));
        osal_delay_ticks(1);
        /* Exercise actual Control dequeue: independent urgent reservation overtakes ordinary FIFO. */
        bool priority=false;app_delivery_t picked;
        assert(app_exchange_take_priority(&picked,0,&priority)&&priority&&picked.command.type==APP_CMD_DESK_EMERGENCY_STOP);
        app_exchange_finish_stop(true);
        assert(app_exchange_take_priority(&picked,0,&priority)&&priority&&picked.command.type==APP_CMD_KEYBOARD_EMERGENCY_STOP);
        app_exchange_finish_stop(true);
        for(unsigned i=0;i<8;++i){assert(app_exchange_take_priority(&picked,0,&priority)&&!priority&&!picked.canceled&&
            picked.command.request_id==i&&picked.command.type==APP_CMD_STATE_QUERY);}
        assert(!normal_take(&y,0));x.type=APP_CMD_STATE_QUERY;
    }
    assert(app_exchange_command(&x));app_exchange_open(APP_ENDPOINT_CONTROL,false);
    app_exchange_open(APP_ENDPOINT_CONTROL,true);assert(!normal_take(&y,0));
    app_exchange_statistics(APP_ENDPOINT_CONTROL,&stats);
    assert(stats.closed==1 && stats.full==300 && stats.peak==10 && stats.discarded==1 && stats.delivered==1000 && stats.max_wait_ms==1);
    app_mesh_gear_event_t gear={0},out={0}; app_exchange_open(APP_ENDPOINT_MESH,true);
    for(unsigned i=0;i<4;++i){gear.gear=i+1;assert(app_exchange_gear(&gear));}
    assert(!app_exchange_gear(&gear)); for(unsigned i=0;i<4;++i){assert(app_exchange_take_gear(&out)&&out.gear==i+1);}
    app_exchange_open(APP_ENDPOINT_DIRECT,true); app_notice_t notice;
    app_command_t direct={.type=APP_CMD_STATE_QUERY,.source=APP_SOURCE_BLE_DIRECT,.request_id=1};
    assert(app_exchange_command(&direct)&&normal_take(&y,0));
    app_command_result_t first={.source=APP_SOURCE_BLE_DIRECT,.request_id=1,.command_type=y.type,.trace_id=y.trace_id,.terminal_expected=true};
    operation_outcome_t last={.source=APP_SOURCE_BLE_DIRECT,.request_id=1,.command_type=y.type,.trace_id=y.trace_id,.os_error=22};
    strcpy(last.action_id,"a/b"); assert(app_exchange_result(&first)); assert(app_exchange_outcome(&last));
    last.action_id[0]='x';app_state_changed_event_t state={.sequence=5};assert(app_exchange_state(&state));
    app_component_fault_event_t fault={.os_error=23};assert(app_exchange_fault(&fault));
    assert(app_exchange_peek_receipt(&notice)&&notice.kind==APP_NOTICE_RESULT);
    assert(app_exchange_peek_receipt(&notice)&&notice.kind==APP_NOTICE_RESULT);
    assert(app_exchange_finish_receipt(1,y.trace_id,APP_NOTICE_RESULT));
    assert(app_exchange_peek_receipt(&notice)&&notice.kind==APP_NOTICE_OUTCOME&&!strcmp("a/b",notice.data.outcome.action_id));
    assert(app_exchange_finish_receipt(1,y.trace_id,APP_NOTICE_OUTCOME)&&!app_exchange_peek_receipt(&notice));
    assert(app_exchange_take_notice(&notice)&&notice.kind==APP_NOTICE_FAULT&&notice.data.fault.os_error==23);
    assert(app_exchange_take_notice(&notice)&&notice.kind==APP_NOTICE_STATE&&notice.data.state.sequence==5);
    first.source=APP_SOURCE_HAND_CONTROLLER;assert(app_exchange_result(&first));assert(!app_exchange_take_notice(&notice));
    for(int i=0;i<100;i++){state.sequence=i;state.changed_mask=1U<<(i%4);assert(app_exchange_state(&state));}
    first.source=APP_SOURCE_BLE_DIRECT;first.terminal_expected=false;
    for(int i=0;i<8;++i){
        direct.request_id=first.request_id=i+2;
        assert(app_exchange_command(&direct)&&normal_take(&y,0));
        first.command_type=y.type;first.trace_id=y.trace_id;assert(app_exchange_result(&first));
    }
    direct.request_id=99;assert(!app_exchange_command(&direct));
    direct.type=APP_CMD_KEYBOARD_EMERGENCY_STOP;assert(app_exchange_command(&direct)&&normal_take(&y,0));
    first.request_id=99;first.command_type=y.type;first.trace_id=y.trace_id;assert(app_exchange_result(&first));
    direct.request_id=100;assert(!app_exchange_command(&direct));
    direct.request_id=0;assert(app_exchange_command(&direct)&&normal_take(&y,0));
    assert(app_exchange_fault(&fault));
    for(int i=0;i<8;++i){
        assert(app_exchange_peek_receipt(&notice)&&notice.kind==APP_NOTICE_RESULT&&notice.data.result.request_id==(unsigned)i+2);
        assert(app_exchange_finish_receipt(i+2,notice.data.result.trace_id,APP_NOTICE_RESULT));
    }
    assert(app_exchange_peek_receipt(&notice)&&notice.data.result.request_id==99);
    assert(app_exchange_finish_receipt(99,notice.data.result.trace_id,APP_NOTICE_RESULT));
    assert(app_exchange_take_notice(&notice)&&notice.kind==APP_NOTICE_FAULT);
    assert(app_exchange_take_notice(&notice)&&notice.kind==APP_NOTICE_STATE&&notice.data.state.sequence==99&&notice.data.state.changed_mask==15U);
    app_exchange_statistics(APP_ENDPOINT_DIRECT,&stats);assert(stats.coalesced==99&&stats.peak>=11);
    app_exchange_open(APP_ENDPOINT_DIRECT,false); assert(!app_exchange_fault(&fault));
    /* A normal control iteration selects urgent atomically, and only cancels affected older motion after actual dispatch. */
    x.type=APP_CMD_DESK_HEIGHT;assert(app_exchange_command(&x));
    x.type=APP_CMD_KEYBOARD_POSITION;assert(app_exchange_command(&x));
    x.type=APP_CMD_DESK_GEAR_RUN;x.int_value=2;assert(app_exchange_command(&x));
    x.type=APP_CMD_DESK_EMERGENCY_STOP;assert(app_exchange_command(&x));
    bool urgent=false;app_delivery_t urgent_delivery;
    assert(app_exchange_take_priority(&urgent_delivery,0,&urgent)&&urgent&&urgent_delivery.command.type==APP_CMD_DESK_EMERGENCY_STOP);
    app_exchange_finish_stop(true);
    assert(app_exchange_take_priority(&urgent_delivery,0,&urgent)&&!urgent&&urgent_delivery.canceled&&urgent_delivery.command.type==APP_CMD_DESK_HEIGHT);
    assert(app_exchange_take_priority(&urgent_delivery,0,&urgent)&&!urgent&&!urgent_delivery.canceled&&urgent_delivery.command.type==APP_CMD_KEYBOARD_POSITION);
    assert(app_exchange_take_priority(&urgent_delivery,0,&urgent)&&!urgent&&urgent_delivery.canceled&&urgent_delivery.command.type==APP_CMD_DESK_GEAR_RUN);
    /* During persistence, STOP can overtake, but old motor intents never restart afterwards. */
    x.type=APP_CMD_KEYBOARD_POSITION; assert(app_exchange_command(&x));
    x.type=APP_CMD_STATE_QUERY; assert(app_exchange_command(&x));
    x.type=APP_CMD_DESK_GEAR_RUN; x.int_value=2; assert(app_exchange_command(&x));
    x.type=APP_CMD_DESK_STOP; assert(app_exchange_command(&x));
    x.type=APP_CMD_DESK_UP;x.bool_value=true;assert(app_exchange_command(&x));
    assert(app_exchange_take_stop(&y)&&y.type==APP_CMD_DESK_STOP);
    x.type=APP_CMD_KEYBOARD_HOME;assert(app_exchange_command(&x)); /* concurrent newer intent */
    app_exchange_finish_stop(true);
    app_delivery_t d;
    assert(app_exchange_take_priority(&d,0,&urgent)&&!urgent&&d.canceled&&d.command.type==APP_CMD_KEYBOARD_POSITION);
    assert(normal_take(&y,0)&&y.type==APP_CMD_STATE_QUERY);
    assert(app_exchange_take_priority(&d,0,&urgent)&&!urgent&&d.canceled&&d.command.type==APP_CMD_DESK_GEAR_RUN);
    assert(normal_take(&y,0)&&y.type==APP_CMD_DESK_UP);
    assert(normal_take(&y,0)&&y.type==APP_CMD_KEYBOARD_HOME);
    assert(!app_exchange_take_stop(&y));
    x.type=APP_CMD_FOLLOW_SET;x.bool_value=true;assert(app_exchange_command(&x));
    x.type=APP_CMD_KEYBOARD_EMERGENCY_STOP;assert(app_exchange_command(&x));
    assert(app_exchange_take_stop(&y)); app_exchange_finish_stop(false);
    assert(normal_take(&y,0)&&y.type==APP_CMD_FOLLOW_SET);
    x.type=APP_CMD_STATE_QUERY;for(int i=0;i<8;i++)assert(app_exchange_command(&x));
    x.type=APP_CMD_DESK_DOWN;x.bool_value=false;assert(app_exchange_command(&x));
    x.type=APP_CMD_KEYBOARD_STOP;assert(app_exchange_command(&x));
    x.type=APP_CMD_DESK_EMERGENCY_STOP;assert(app_exchange_command(&x));
    x.type=APP_CMD_KEYBOARD_EMERGENCY_STOP;assert(app_exchange_command(&x));
    assert(app_exchange_take_stop(&y)&&y.type==APP_CMD_DESK_EMERGENCY_STOP);
    app_exchange_finish_stop(true);
    assert(app_exchange_take_stop(&y)&&y.type==APP_CMD_KEYBOARD_EMERGENCY_STOP);
    app_exchange_finish_stop(true);
    assert(app_exchange_take_stop(&y)&&y.type==APP_CMD_DESK_DOWN&&!y.bool_value);
    app_exchange_finish_stop(true);
    app_exchange_statistics(APP_ENDPOINT_CONTROL,&stats);assert(stats.peak==12);
    return 0;
}"""
    src = tmp / "test.c"
    src.write_text(test, encoding="utf-8")
    exe = tmp / "routes.exe"
    ex = ROOT / "components"
    subprocess.run([CC, "-std=c11", "-Wall", "-Werror", "-Wno-misleading-indentation",
                    "-I", str(tmp), "-I", str(ex / "common/contracts/include"), "-I", str(ex / "application/exchange/include"), "-I", str(ex / "application/governance/include"),
                    "-I", str(ex / "middleware/ipc/include"), "-I", str(ex / "middleware/osal/include"),
                    str(ex / "middleware/osal/src/osal_freertos.c"), str(ex / "middleware/osal/src/osal_rtos_port.c"),
                    str(ex / "application/exchange/app_exchange.c"),str(ex / "application/exchange/app_receipts.c"),str(ex / "application/exchange/app_trace.c"),str(ex / "application/governance/app_maintenance.c"), str(src), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
print("OD2 production exchange host contract PASS: capacity, FIFO, isolation, ownership, stats and replay.")
