"""Byte-level differential check of real BLE projection and Legacy mapping versus pre-split Direct code."""
from pathlib import Path
from legacy_names import rename_legacy_source
import re
import shutil
import subprocess
import tempfile
R=Path(__file__).resolve().parents[2]
D=R/"components/application/access/ble"
base=rename_legacy_source(subprocess.check_output(["git","-C",str(R),"show","cf94d98:components/application/access/ble/od2_ble_protocol.c"],encoding="utf-8"))
a=base.index("static const char *desk_motion_text")
b=base.index("/* 组装当前状态",a)
state=base[a:b]
state=re.sub(r"typedef struct state_native_builder \{.*?} state_native_builder_t;","",state,flags=re.S).replace("static bool fill_native_state","bool ref_native")
a=base.index("    const desk_snapshot_t",b)
b=base.index("    desk_ble_message_t message =",a)
projection=base[a:b].replace("    (void)app_supervisor_snapshot(&system);","    system = system_value;").replace("        return;\n","        return NULL;\n")
a=base.index("/* 严格解析桌面运动字符串")
b=base.index("/* 命令结果事件",a)
legacy=base[a:b].replace("static bool dispatch_legacy","bool ref_dispatch")
REFERENCE=r"""
#include "ble_direct_state_codec.h"
#include "ble_direct_legacy_command.h"
#include "desk_ble_legacy.h"
#include "app_product_limits.h"
#include "app_log.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#define TAG "ref"
extern app_status_t submit_direct_command(const direct_command_request_t *);
extern void send_command_response(const char *, uint32_t, const char *);
extern bool followup_state_;
extern float app_exchange_keyboard_max_mm(void);
"""+state+"\ncJSON *ref_json(app_observation_t observation,app_system_snapshot_t system_value){\n"+projection+"\nreturn root;}\n"+legacy
HARNESS=r"""
#include "ble_direct_state_codec.h"
#include "ble_direct_legacy_command.h"
#include "desk_ble_legacy.h"
#include "desk_ble_wire.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
cJSON *ref_json(app_observation_t,app_system_snapshot_t);
bool ref_native(state_native_builder_t *);
bool ref_dispatch(const desk_ble_message_t *);
typedef struct result {
    unsigned submitted,replies,state;
    app_command_type_t type;
    int32_t value;
    float mm;
    bool b;
    uint32_t result;
    char request[65],action[65],error[40];
} result_t;
static result_t output;
bool followup_state_;
static bool reject;
app_status_t submit_direct_command(const direct_command_request_t *req){
    ++output.submitted;output.type=req->type;output.value=req->int_value;output.mm=req->float_value;output.b=req->bool_value;
    snprintf(output.request,sizeof output.request,"%s",req->request_id?req->request_id:"");
    snprintf(output.action,sizeof output.action,"%s",req->action_id?req->action_id:"");return reject?APP_FAIL:APP_OK;
}
void send_command_response(const char *id,uint32_t val,const char *err){
    ++output.replies;output.result=val;snprintf(output.request,sizeof output.request,"%s",id);
    snprintf(output.error,sizeof output.error,"%s",err);}
float app_exchange_keyboard_max_mm(void){return 225.0f;}
static void state_request(void){++output.state;}
static void check_legacy(const char *json){
    cJSON *root=cJSON_Parse(json);assert(root);uint8_t wire[4096];desk_ble_legacy_output_t enc={wire,sizeof wire,0};
    assert(desk_ble_legacy_encode(root,&enc));cJSON_Delete(root);
    desk_ble_message_t m={.legacy_object={wire,enc.size},.request_id={(const uint8_t*)"id42",4}};
    const ble_direct_legacy_io_t port={submit_direct_command,send_command_response,state_request,app_exchange_keyboard_max_mm};
    memset(&output,0,sizeof output);followup_state_=false;bool old=ref_dispatch(&m);output.state=followup_state_?1:0;result_t prior=output;
    memset(&output,0,sizeof output);bool now=ble_direct_legacy_dispatch(&m,&port);
    assert(old==now&&!memcmp(&prior,&output,sizeof output));
}
static void check_state(const app_observation_t *view,const app_system_snapshot_t *system,cJSON **previous_a,cJSON **previous_b,bool full){
    cJSON *a=ref_json(*view,*system),*b=ble_direct_state_build_json(view,system);assert(a&&b);
    char *ja=cJSON_PrintUnformatted(a),*jb=cJSON_PrintUnformatted(b);assert(ja&&jb&&!strcmp(ja,jb));cJSON_free(ja);cJSON_free(jb);
    desk_ble_message_t ma={.kind=DESK_BLE_MESSAGE_STATE,.message_id=1,.online=true,.is_delta=!full,.state_seq=2,.base_state_seq=full?0:1,.device_id={(const uint8_t*)"device",6},.boot_id={(const uint8_t*)"boot",4}},mb=ma;
    state_native_builder_t aa={.current=a,.previous=*previous_a,.message=&ma,.full=full},bb={.current=b,.previous=*previous_b,.message=&mb,.full=full};
    assert(ref_native(&aa)==ble_direct_state_fill_native(&bb)&&aa.changed==bb.changed);
    uint8_t legacy_a[8192],legacy_b[8192],wire_a[8192],wire_b[8192];
    if(full){desk_ble_legacy_output_t ea={legacy_a,sizeof legacy_a,0},eb={legacy_b,sizeof legacy_b,0};
        assert(desk_ble_legacy_encode(a,&ea)&&desk_ble_legacy_encode(b,&eb)&&ea.size==eb.size&&!memcmp(legacy_a,legacy_b,ea.size));
        ma.legacy_object=(desk_ble_bytes_t){legacy_a,ea.size};mb.legacy_object=(desk_ble_bytes_t){legacy_b,eb.size};
    }
    desk_ble_message_output_t oa={wire_a,sizeof wire_a,0},ob={wire_b,sizeof wire_b,0};
    assert(desk_ble_message_encode(&ma,&oa)&&desk_ble_message_encode(&mb,&ob)&&oa.size==ob.size&&!memcmp(wire_a,wire_b,oa.size));
    cJSON_Delete(*previous_a);cJSON_Delete(*previous_b);*previous_a=a;*previous_b=b;
}

static void wire_boundaries(void) {
    const uint64_t values[]={0,127,128,16383,16384,UINT32_MAX,UINT64_MAX};
    for(size_t i=0;i<sizeof values/sizeof *values;i++){
        uint8_t bytes[10]; desk_ble_wire_writer_t w={bytes,sizeof bytes,0};
        assert(desk_ble_wire_write_varint(&w,values[i]));
        for(size_t size=0;size<=w.size;size++){
            desk_ble_wire_reader_t r={bytes,size,0};uint64_t result=42;
            assert(desk_ble_wire_read_varint(&r,&result)==(size==w.size));
            if(size==w.size) assert(result==values[i]); else assert(result==42);
            assert(r.position==size);
            uint8_t partial[10];desk_ble_wire_writer_t short_w={partial,size,0};
            assert(desk_ble_wire_write_varint(&short_w,values[i])==(size==w.size));
            assert(short_w.size==size&&!memcmp(bytes,partial,size));
        }
    }
    const uint8_t overflow[]={0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,2};
    desk_ble_wire_reader_t r={overflow,sizeof overflow,0};uint64_t result=42;
    assert(!desk_ble_wire_read_varint(&r,&result)&&r.position==10&&result==42);
    const uint8_t nonminimal[]={0x80,0};r=(desk_ble_wire_reader_t){nonminimal,2,0};
    assert(desk_ble_wire_read_varint(&r,&result)&&result==0);
    const uint8_t good[]={0,0x7f,0xc2,0x80,0xe0,0xa0,0x80,0xf4,0x8f,0xbf,0xbf};
    const uint8_t bad[][4]={{0xc0,0x80},{0xe0,0x80,0x80},{0xed,0xa0,0x80},{0xf4,0x90,0x80,0x80},{0x80},{0xe2,0x28,0xa1}};
    assert(desk_ble_wire_valid_utf8(good,sizeof good));
    assert(!desk_ble_wire_valid_utf8(good,sizeof good-1));
    for(size_t i=0;i<sizeof bad/sizeof *bad;i++)assert(!desk_ble_wire_valid_utf8(bad[i],sizeof bad[i]));
    for(size_t n=127;n<=128;n++) {
        uint8_t buffer[132];size_t offset;desk_ble_wire_writer_t w={buffer,sizeof buffer,0};
        assert(desk_ble_wire_begin_message(&w,10,&offset));
        memset(buffer+w.size,0xaa,n);w.size+=n;
        assert(desk_ble_wire_end_message(&w,offset));
        r=(desk_ble_wire_reader_t){buffer,w.size,0};
        assert(desk_ble_wire_read_varint(&r,&result)&&result==10);
        assert(desk_ble_wire_read_varint(&r,&result)&&result==n&&w.size-r.position==n);
        for(size_t j=r.position;j<w.size;j++)assert(buffer[j]==0xaa);
        w=(desk_ble_wire_writer_t){buffer,n+2,0};
        assert(desk_ble_wire_begin_message(&w,10,&offset));w.size+=n;
        assert(desk_ble_wire_end_message(&w,offset)==(n==127));
    }
}

int main(void){
    wire_boundaries();
    const char *jsons[]={
      "{\"desk_height_mm\":820,\"desk_motion\":\"stop\",\"action_id\":\"x\"}","{\"desk_motion\":\"up\"}","{\"desk_motion\":\"unknown\"}",
      "{\"keyboard_position_mm\":12.5}","{\"keyboard_motion\":\"forward\"}","{\"keyboard_motion\":\"reverse\"}","{\"keyboard_motion\":\"query\",\"desk_height_mm\":1000}",
      "{\"keyboard_motion\":\"zero\"}","{\"keyboard_speed_rpm\":45}","{\"keyboard_motor_target_speed_rpm\":80}",
      "{\"keyboard_stepper_acceleration_ms_per_rpm\":2}","{\"keyboard_speed_loop_stall_current_raw\":300,\"keyboard_speed_loop_stall_level\":3}",
      "{\"keyboard_speed_loop_stall_level\":2}","{\"keyboard_follow_safe_distance_mm\":100}","{\"keyboard_follow_height_delta_mm\":40}",
      "{\"keyboard_follow_enabled\":false}","{\"keyboard_follow_start\":true}","{\"keyboard_follow_mode\":false}",
      "{\"keyboard_stepper_clear_fault\":true}","{\"desk_emergency_stop\":true}","{\"desk_memory_run\":2}","{\"desk_memory_save\":1}",
      "{\"desk_speed_limit\":30}","{\"desk_run_speed\":10}","{\"gear_run\":2,\"gear_request_id\":\"g1\"}","{\"gear_cancel_request_id\":\"g1\"}",
      "{\"action\":\"save\",\"gear\":3}","{\"unknown\":true}","{\"keyboard_motion\":1}"};
    for(unsigned i=0;i<sizeof jsons/sizeof *jsons;i++){reject=false;check_legacy(jsons[i]);reject=true;check_legacy(jsons[i]);}
    app_observation_t view={0};app_system_snapshot_t system={0};cJSON *a=NULL,*b=NULL;
    snprintf(view.keyboard_model,sizeof view.keyboard_model,"m0603b223");view.keyboard_max_mm=225;view.tof.slot_count=1;
    for(unsigned i=0;i<125;i++){
        view.desk.height_mm=630+(i/3)*10;view.desk.target_mm=1000;view.desk.target_valid=i%3!=0;
        view.desk.moving=i%4==0;view.desk.error_valid=true;view.desk.error_code=(uint8_t)(i%5);
        view.keyboard.position_mm=(float)(i*2);view.keyboard.moving=i%2;view.keyboard.fault=i%13==0;
        view.keyboard.origin_valid=i%3!=0;view.keyboard.position_valid=i%4!=0;view.keyboard.speed_loop_active=i%2;
        view.control.keyboard_speed_rpm=30+i;view.control.hand_child_lock=i%2;
        view.control.gear_action.gear=(uint8_t)(i%3+1);view.control.gear_action.status=(gear_action_status_t)(i%4);
        view.control.gear_action.target_height_mm=800;view.control.gear_action.target_keyboard_mm=23.5f;
        view.follow.follow_enabled=i%2;view.follow.state=(follow_state_t)(i%9);
        view.tof.slots[0].distance_valid=i%4!=0;view.tof.slots[0].distance_mm=10+i;
        system.failed_mask=i%11==0;system.component_error[0]=i%11==0?-1:0;
        check_state(&view,&system,&a,&b,i%5==0);check_state(&view,&system,&a,&b,false);
    }
    cJSON_Delete(a);cJSON_Delete(b);return 0;
}
"""
with tempfile.TemporaryDirectory(prefix="od2-ble-projection-") as folder:
    t=Path(folder)
    (t/"reference.c").write_text(REFERENCE,encoding="utf-8")
    (t/"h.c").write_text(HARNESS,encoding="utf-8")
    (t/"app_log.h").write_text("#pragma once\n"+ "".join(f"#define APP_LOG{k}(tag,...) ((void)(tag))\n" for k in "EWID"),encoding="utf-8")
    cc=shutil.which("gcc") or shutil.which("clang");assert cc
    exe=t/"test.exe"
    comp=R/"components";wire=comp/"middleware/desk_ble_protocol"
    inc=[t,D,comp/"common/contracts/include",comp/"third_party/cjson",wire/"include",wire]
    files=[D/"ble_direct_state_codec.c",D/"ble_direct_legacy_command.c",comp/"third_party/cjson/cJSON.c",next(wire.rglob("desk_ble_legacy.c")),next(wire.rglob("desk_ble_message.c")),wire/"desk_ble_wire.c"]
    subprocess.run([cc,"-std=c11","-Wall","-Wextra","-Werror",*[f"-I{i}" for i in inc],str(t/"h.c"),str(t/"reference.c"),*[str(f) for f in files],"-lm","-o",str(exe)],check=True,timeout=45)
    subprocess.run([str(exe)],check=True,timeout=15)
print("PASS: 58 Legacy command maps/replies and 250 full/delta state projections, real Legacy and DeskMessage bytes match pre-split.")
