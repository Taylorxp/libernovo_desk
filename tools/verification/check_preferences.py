"""Check production persistence dispatch against A's real writers from local Git history.

No device or actual NVS is touched. The in-memory backend instruments namespace,
operation order, key type, lengths, value bytes, metadata and failures. An ESP32
power failure or physical motion cannot be simulated by this test.
"""
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "components"
BASE = "fb06f62c65bd9db47009582a2109f3d6096281be"
CC = shutil.which("gcc") or shutil.which("clang")
if not CC:
    raise SystemExit("Host GCC or Clang required")


def find(name):
    paths = list(SRC.rglob(name))
    if len(paths) != 1:
        raise RuntimeError(f"Cannot uniquely locate {name}: {paths}")
    return paths[0]


def original(path):
    return subprocess.check_output(["git", "-c", f"safe.directory={ROOT.as_posix()}", "-C", str(ROOT),
                                    "show", f"{BASE}:{path}"], timeout=15)


NVS = r"""
#pragma once
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
typedef unsigned nvs_handle_t;
enum { NVS_READONLY, NVS_READWRITE };
esp_err_t nvs_open(const char*,int,nvs_handle_t*);
void nvs_close(nvs_handle_t);
esp_err_t nvs_set_blob(nvs_handle_t,const char*,const void*,size_t);
esp_err_t nvs_get_blob(nvs_handle_t,const char*,void*,size_t*);
esp_err_t nvs_set_u16(nvs_handle_t,const char*,uint16_t);
esp_err_t nvs_set_u8(nvs_handle_t,const char*,uint8_t);
esp_err_t nvs_get_u16(nvs_handle_t,const char*,uint16_t*);
esp_err_t nvs_get_u8(nvs_handle_t,const char*,uint8_t*);
esp_err_t nvs_commit(nvs_handle_t);
"""
HARNESS = r"""
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "od2_persist_jobs.h"
#include "od2_app_stored.h"
#include "od2_work_pool.h"
#include "nvs.h"

int lock_depth;
typedef struct {char ns[16],key[24],type; size_t n; unsigned char bytes[96];} record_t;
static record_t db[12], txn;
static unsigned used, io_calls, checks;
static const char *ns, *fail_set, *fail_commit;
static bool opened, writable;
static od2_work_step_t dispatch;
static od2_persist_request_t request_probe;
static void io(void) {
    assert(!lock_depth); ++io_calls;
#ifndef REFERENCE
    if(dispatch) {
        esp_err_t err; od2_persist_request_t out;
        assert(!od2_persist_jobs_submit(&request_probe));  /* WRITING owns the single slot */
        assert(!od2_persist_jobs_take(&out,&err)); ++checks;
    }
#endif
}
static record_t *lookup(const char *key) {
    for(unsigned i=0;i<used;i++) if(!strcmp(db[i].ns,ns)&&!strcmp(db[i].key,key)) return &db[i];
    return NULL;
}
esp_err_t nvs_open(const char* name,int mode,nvs_handle_t* h) {
    io();assert(!opened); ns=name; opened=true; writable=mode==NVS_READWRITE; *h=1;
    txn=(record_t){0}; printf("open %s %d\n",ns,mode); return ESP_OK;
}
void nvs_close(nvs_handle_t h) {io(); assert(h==1 && opened); opened=false; printf("close\n");}
static esp_err_t put(nvs_handle_t h,const char *key,char tag,const void *v,size_t n) {
    io(); assert(h==1 && opened && writable && n<=sizeof(txn.bytes));
    printf("set %s %s %c %zu ",ns,key,tag,n); for(size_t i=0;i<n;i++)printf("%02x",((const unsigned char*)v)[i]);puts("");
    if(fail_set && !strcmp(fail_set,key)) return -70;
    strcpy(txn.ns,ns); strcpy(txn.key,key); txn.type=tag; txn.n=n; memcpy(txn.bytes,v,n); return ESP_OK;
}
static esp_err_t get(nvs_handle_t h,const char *key,char tag,void *v,size_t *n) {
    io(); assert(h==1 && opened); printf("get %s %s %c\n",ns,key,tag); record_t *r=lookup(key);
    if(!r) return ESP_ERR_NOT_FOUND; assert(r->type==tag && *n>=r->n); *n=r->n;memcpy(v,r->bytes,*n);return ESP_OK;
}
esp_err_t nvs_commit(nvs_handle_t h) {
    io(); assert(h==1 && opened && writable && txn.key[0]); printf("commit %s %s\n",ns,txn.key);
    if(fail_commit&&!strcmp(fail_commit,txn.key))return -71;
    record_t *r=lookup(txn.key);if(!r){assert(used<12);r=&db[used++];}*r=txn;return ESP_OK;
}
esp_err_t nvs_set_blob(nvs_handle_t h,const char *key,const void*v,size_t n){return put(h,key,'b',v,n);}
esp_err_t nvs_get_blob(nvs_handle_t h,const char *key,void*v,size_t*n){return get(h,key,'b',v,n);}
esp_err_t nvs_set_u16(nvs_handle_t h,const char *k,uint16_t v){return put(h,k,'w',&v,sizeof(v));}
esp_err_t nvs_set_u8(nvs_handle_t h,const char *k,uint8_t v){return put(h,k,'c',&v,sizeof(v));}
esp_err_t nvs_get_u16(nvs_handle_t h,const char *k,uint16_t *v){size_t n=sizeof(*v);return get(h,k,'w',v,&n);}
esp_err_t nvs_get_u8(nvs_handle_t h,const char *k,uint8_t*v){size_t n=sizeof(*v);return get(h,k,'c',v,&n);}
bool od2_work_pool_bind(od2_work_slot_t id,od2_work_step_t step){
    assert(id==OD2_WORK_PREFS && step && !lock_depth);if(dispatch)return false;dispatch=step;return true;}
void od2_work_pool_kick(void){assert(!lock_depth);}
void od2_work_pool_unbind(od2_work_slot_t id){assert(!lock_depth && id==OD2_WORK_PREFS);dispatch=NULL;}

#ifdef REFERENCE
#include "old_pressure.inc"
static esp_err_t transact(od2_persist_request_t r) {
    switch(r.type) {
    case OD2_CMD_KEYBOARD_SPEED: return od2_app_stored_save_speed(r.value);
    case OD2_CMD_FOLLOW_SAFE_DISTANCE: return od2_app_stored_save_follow_safe_distance((uint8_t)r.value);
    case OD2_CMD_FOLLOW_HEIGHT_DELTA: return od2_app_stored_save_follow_height_delta(r.value);
    case OD2_CMD_DESK_SPEED_LIMIT: return od2_app_stored_save_desk_speed_limit((uint8_t)r.value);
    case OD2_CMD_DESK_RUN_SPEED: return od2_app_stored_save_desk_run_speed((uint8_t)r.value);
    case OD2_CMD_DESK_GEAR_SAVE: return od2_app_stored_save_gears(r.heights,r.positions);
    case OD2_CMD_PRESSURE_LEVEL: return old_pressure(r.value);
    default: return ESP_ERR_NOT_SUPPORTED;
    }
}
#else
static esp_err_t transact(od2_persist_request_t r) {
    od2_persist_request_t in=r,out={0}; esp_err_t error=123; const unsigned before=io_calls;
    assert(od2_persist_jobs_submit(&in)); memset(&in,0,sizeof(in));
    assert(!od2_persist_jobs_submit(&request_probe)); assert(!od2_persist_jobs_take(&out,&error));
    assert(before==io_calls); dispatch(123); const unsigned after=io_calls; dispatch(124); assert(io_calls==after);
    assert(!od2_persist_jobs_submit(&request_probe)); assert(od2_persist_jobs_take(&out,&error));
    assert(out.type==r.type && out.value==r.value);
    assert(!memcmp(out.heights,r.heights,sizeof(out.heights)) && !memcmp(out.positions,r.positions,sizeof(out.positions)));
    assert(!od2_persist_jobs_take(&in,&error)); return error;
}
#endif
int main(void) {
    (void)request_probe;(void)checks;
#ifndef REFERENCE
    assert(!od2_persist_jobs_submit(&request_probe)); assert(od2_persist_jobs_start());
    assert(!od2_persist_jobs_submit(NULL)); assert(!od2_persist_jobs_take(NULL,NULL));
#endif
    const od2_command_type_t types[]={OD2_CMD_KEYBOARD_SPEED,OD2_CMD_FOLLOW_SAFE_DISTANCE,OD2_CMD_FOLLOW_HEIGHT_DELTA,
        OD2_CMD_DESK_SPEED_LIMIT,OD2_CMD_DESK_RUN_SPEED,OD2_CMD_DESK_GEAR_SAVE,OD2_CMD_PRESSURE_LEVEL};
    const uint16_t values[]={150,OD2_KEYBOARD_FOLLOW_SAFE_DISTANCE_DEFAULT_MM+1,110,2,3,0,470};
    for(unsigned i=0;i<7;i++){
        od2_persist_request_t r={.type=types[i],.value=values[i],.heights={645,790,1000,1220},
                                .positions={0.0f,5.5f,111.5f,225.0f}};
        assert(transact(r)==ESP_OK);
    }
    od2_persist_request_t p={.type=OD2_CMD_PRESSURE_LEVEL,.value=505};
    fail_set="delta"; assert(transact(p)==-70); fail_set=NULL;
    fail_commit="delta"; assert(transact(p)==-71); fail_commit=NULL;
    ns="od2_press";record_t *a=lookup("delta");uint16_t d;assert(a&&a->type=='w'&&a->n==sizeof(d));
    memcpy(&d,a->bytes,sizeof(d));assert(d==470);
    /* Value and modification metadata are two A commits, not magically atomic. */
    od2_persist_request_t speed={.type=OD2_CMD_KEYBOARD_SPEED,.value=155};
    fail_commit="config_meta";assert(transact(speed)==-71); fail_commit=NULL;
    ns="od2_prefs";a=lookup("tray_speed");memcpy(&d,a->bytes,sizeof(d));assert(d==155);
    speed.value=156; assert(transact(speed)==ESP_OK);
    p.type=OD2_CMD_DESK_GEAR_SAVE; p.heights[0]=400; unsigned n=io_calls;
    assert(transact(p)==ESP_ERR_INVALID_ARG && io_calls==n);
    p.type=OD2_CMD_STATE_QUERY; assert(transact(p)==ESP_ERR_NOT_SUPPORTED);
    assert(!opened);
#ifndef REFERENCE
    assert(checks>0);od2_persist_jobs_stop();assert(!od2_persist_jobs_submit(&p));
    assert(od2_persist_jobs_start());od2_persist_jobs_stop();
#endif
    return 0;
}
"""
with tempfile.TemporaryDirectory(prefix="od2-prefs-") as td:
    t = Path(td)
    (t / "freertos").mkdir()
    (t / "freertos/FreeRTOS.h").write_text("#include <assert.h>\nextern int lock_depth;\ntypedef int portMUX_TYPE;\n"
        "#define portMUX_INITIALIZER_UNLOCKED 0\n#define configASSERT(x) assert(x)\n"
        "#define portENTER_CRITICAL(p) do { (void)(p); assert(!lock_depth++); } while(0)\n"
        "#define portEXIT_CRITICAL(p) do { (void)(p); assert(lock_depth--==1); } while(0)\n", encoding="utf-8")
    (t / "esp_err.h").write_text("#pragma once\ntypedef int esp_err_t;\n#define ESP_OK 0\n"
        "#define ESP_ERR_INVALID_ARG 1\n#define ESP_ERR_NOT_FOUND 2\n#define ESP_ERR_INVALID_VERSION 3\n"
        "#define ESP_ERR_NOT_SUPPORTED 4\n", encoding="utf-8")
    (t / "nvs.h").write_text(NVS, encoding="utf-8")
    (t / "test.c").write_text(HARNESS, encoding="utf-8")
    (t / "old").mkdir()
    pairs = [("od2_AppStored", "od2_app_stored"), ("od2_config_store", "od2_config_store")]
    for component, unit in pairs:
        for loc, ext in [("include", "h"), ("src", "c")]:
            (t / "old" / f"{unit}.{ext}").write_bytes(original(f"applications/{component}/{loc}/{unit}.{ext}"))
    (t / "old/od2_contracts.h").write_bytes(original("applications/od2_contracts/include/od2_contracts.h"))
    pressure = original("applications/od2_pressure_guard/src/od2_pressure_guard.c").decode("utf-8")
    region = re.search(r'nvs_handle_t handle = 0;\s*esp_err_t error = nvs_open\(PRESSURE_FILM_NVS_NAMESPACE, NVS_READWRITE, &handle\);.*?nvs_close\(handle\);\s*}', pressure, re.S)
    if not region:
        raise RuntimeError("A pressure writer source was not found")
    names = [re.search(r'^#define\s+' + key + r'\s+.*$', pressure, re.M).group()
             for key in ("PRESSURE_FILM_NVS_NAMESPACE", "PRESSURE_FILM_NVS_KEY_DELTA")]
    (t / "old_pressure.inc").write_text("\n".join(names) + "\nstatic esp_err_t old_pressure(uint16_t delta_raw){\n" +
                                       region.group() + "\nreturn error;}\n", encoding="utf-8")
    outputs = {}
    for reference in (True, False):
        includes = [t] + ([t / "old"] if reference else [])
        includes += [find(h).parent for h in ["od2_persist_jobs.h","od2_work_pool.h","od2_app_stored.h",
                                               "od2_config_store.h","od2_contracts.h"]]
        files = [t / "old" / f"{name}.c" for _,name in pairs] if reference else [
            find("od2_persist_jobs.c"),find("od2_app_stored.c"),find("od2_config_store.c")]
        exe = t / ("reference.exe" if reference else "current.exe")
        subprocess.run([CC,"-std=c11","-Wall","-Wextra","-Werror","-Wno-misleading-indentation"] +
                       (["-DREFERENCE"] if reference else []) +
                       [a for p in includes for a in ("-I",str(p))] + [str(p) for p in files] +
                       [str(t/"test.c"),"-lm","-o",str(exe)],check=True,timeout=45)
        outputs[reference] = subprocess.check_output([str(exe)],timeout=15)
    if outputs[True] != outputs[False]:
        raise AssertionError("A and refactor-od NVS operation/value transcripts differ")
print(f"PASS: seven job types; write/commit/metadata failures; slot/ownership; {len(outputs[True].splitlines())} "
      "NVS trace operations identical to A (not a power-loss or hardware test).")
