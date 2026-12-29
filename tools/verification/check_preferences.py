"""Check production persistence dispatch against A's real writers from local Git history.

No device or actual NVS is touched. The in-memory backend instruments namespace,
operation order, key type, lengths, value bytes, metadata and failures. An ESP32
power failure or physical motion cannot be simulated by this test.
"""
from pathlib import Path
from legacy_names import rename_legacy_source, renamed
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
esp_err_t nvs_set_str(nvs_handle_t,const char*,const char*);
esp_err_t nvs_commit(nvs_handle_t);
"""
HARNESS = r"""
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "app_persist_jobs.h"
#include "app_stored.h"
#include "app_work_pool.h"
#include "nvs.h"

int lock_depth;
typedef struct {char ns[16],key[24],type; size_t n; unsigned char bytes[256];} record_t;
static record_t db[12], txn;
static unsigned used, io_calls, checks;
static int open_error, init_results[2], init_calls, erase_result, erase_calls;
static const char *ns, *fail_set, *fail_commit;
static bool opened, writable;
static app_work_step_t dispatch;
static app_persist_request_t request_probe;
static void io(void) {
    assert(!lock_depth); ++io_calls;
#ifndef REFERENCE
    if(dispatch) {
        esp_err_t err; app_persist_request_t out;
        assert(!app_persist_jobs_submit(&request_probe));  /* WRITING owns the single slot */
        assert(!app_persist_jobs_take(&out,&err)); ++checks;
    }
#endif
}
static record_t *lookup(const char *key) {
    for(unsigned i=0;i<used;i++) if(!strcmp(db[i].ns,ns)&&!strcmp(db[i].key,key)) return &db[i];
    return NULL;
}
esp_err_t nvs_open(const char* name,int mode,nvs_handle_t* h) {
    io();assert(!opened); if(open_error){printf("open error %d\n",open_error);return open_error;} ns=name; opened=true; writable=mode==NVS_READWRITE; *h=1;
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
    if(!r) return ESP_ERR_NVS_NOT_FOUND; if(r->type!=tag)return -73; if(*n<r->n)return -74; *n=r->n;memcpy(v,r->bytes,*n);return ESP_OK;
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
esp_err_t nvs_set_str(nvs_handle_t h,const char*k,const char*s){return put(h,k,'s',s,strlen(s)+1);}
esp_err_t nvs_flash_init(void){assert(init_calls<2);return init_results[init_calls++];}
esp_err_t nvs_flash_erase(void){assert(init_calls==1);++erase_calls;return erase_result;}
#ifndef REFERENCE
#include "osal_api.h"
#include "storage_backend.h"
void osal_critical_enter(osal_critical_t *l){assert(l&&!lock_depth++);}
void osal_critical_exit(osal_critical_t *l){assert(l&&lock_depth--==1);}
static void port_cases(void){
    const int cases[][4]={{0,0,0,1},{-46,0,-46,1},{ESP_ERR_NVS_NO_FREE_PAGES,-47,-47,2},
        {ESP_ERR_NVS_NEW_VERSION_FOUND,0,0,2}};
    for(unsigned i=0;i<sizeof(cases)/sizeof(cases[0]);i++){
        init_results[0]=cases[i][0];init_results[1]=cases[i][1];init_calls=erase_calls=0;
        erase_result=-55;assert(storage_backend_start()==cases[i][2] && init_calls==cases[i][3]);
        assert(erase_calls==init_calls-1);
    }
    storage_backend_session_t session={0};
    assert(storage_backend_commit(&session)==APP_ERR_INVALID_ARG);storage_backend_close(&session);
    assert(storage_backend_open(&session,"p",STORAGE_BACKEND_READ_WRITE)==APP_OK);
    const storage_backend_record_t r={.session=&session,.key_name="str"};
    assert(storage_backend_set_string(&r,"v1")==APP_OK && storage_backend_commit(&session)==APP_OK);
    storage_backend_close(&session);assert(!session.opened);record_t *v=lookup("str");
    assert(v && v->type=='s' && v->n==3 && !memcmp(v->bytes,"v1",3));
}
#endif
#include "drv_m0603_config.c"
#include "legacy_records.inc"

bool app_work_pool_bind(app_work_slot_t id,app_work_step_t step){
    assert(id==APP_WORK_PREFS && step && !lock_depth);if(dispatch)return false;dispatch=step;return true;}
void app_work_pool_kick(void){assert(!lock_depth);}
void app_work_pool_unbind(app_work_slot_t id){assert(!lock_depth && id==APP_WORK_PREFS);dispatch=NULL;}

#ifdef REFERENCE
#include "old_pressure.inc"
static esp_err_t transact(app_persist_request_t r) {
    switch(r.type) {
    case APP_CMD_KEYBOARD_SPEED: return app_stored_save_speed(r.value);
    case APP_CMD_FOLLOW_SAFE_DISTANCE: return app_stored_save_follow_safe_distance((uint8_t)r.value);
    case APP_CMD_FOLLOW_HEIGHT_DELTA: return app_stored_save_follow_height_delta(r.value);
    case APP_CMD_DESK_SPEED_LIMIT: return app_stored_save_desk_speed_limit((uint8_t)r.value);
    case APP_CMD_DESK_RUN_SPEED: return app_stored_save_desk_run_speed((uint8_t)r.value);
    case APP_CMD_DESK_GEAR_SAVE: return app_stored_save_gears(r.heights,r.positions);
    case APP_CMD_PRESSURE_LEVEL: return old_pressure(r.value);
    default: return ESP_ERR_NOT_SUPPORTED;
    }
}
#else
static esp_err_t transact(app_persist_request_t r) {
    app_persist_request_t in=r,out={0}; esp_err_t error=123; const unsigned before=io_calls;
    assert(app_persist_jobs_submit(&in)); memset(&in,0,sizeof(in));
    assert(!app_persist_jobs_submit(&request_probe)); assert(!app_persist_jobs_take(&out,&error));
    assert(before==io_calls); dispatch(123); const unsigned after=io_calls; dispatch(124); assert(io_calls==after);
    assert(!app_persist_jobs_submit(&request_probe)); assert(app_persist_jobs_take(&out,&error));
    assert(out.type==r.type && out.value==r.value);
    assert(!memcmp(out.heights,r.heights,sizeof(out.heights)) && !memcmp(out.positions,r.positions,sizeof(out.positions)));
    assert(!app_persist_jobs_take(&in,&error)); return error;
}
#endif
int main(int argc,char **argv) {
    if(argc>1){if(!strcmp(argv[1],"motor"))motor_cases();
#ifndef REFERENCE
        else if(!strcmp(argv[1],"port"))port_cases();
#endif
        else return 1;
        return 0;
    }
    (void)request_probe;(void)checks;
#ifndef REFERENCE
    assert(!app_persist_jobs_submit(&request_probe)); assert(app_persist_jobs_start());dispatch=app_persist_jobs_step;
    assert(!app_persist_jobs_submit(NULL)); assert(!app_persist_jobs_take(NULL,NULL));
#endif
    const app_command_type_t types[]={APP_CMD_KEYBOARD_SPEED,APP_CMD_FOLLOW_SAFE_DISTANCE,APP_CMD_FOLLOW_HEIGHT_DELTA,
        APP_CMD_DESK_SPEED_LIMIT,APP_CMD_DESK_RUN_SPEED,APP_CMD_DESK_GEAR_SAVE,APP_CMD_PRESSURE_LEVEL};
    const uint16_t values[]={150,APP_KEYBOARD_FOLLOW_SAFE_DISTANCE_DEFAULT_MM+1,110,2,3,0,470};
    for(unsigned i=0;i<7;i++){
        app_persist_request_t r={.type=types[i],.value=values[i],.heights={645,790,1000,1220},
                                .positions={0.0f,5.5f,111.5f,225.0f}};
        assert(transact(r)==ESP_OK);
    }
    app_persist_request_t p={.type=APP_CMD_PRESSURE_LEVEL,.value=505};
    fail_set="delta"; assert(transact(p)==-70); fail_set=NULL;
    fail_commit="delta"; assert(transact(p)==-71); fail_commit=NULL;
    ns="od2_press";record_t *a=lookup("delta");uint16_t d;assert(a&&a->type=='w'&&a->n==sizeof(d));
    memcpy(&d,a->bytes,sizeof(d));assert(d==470);
    /* Value and modification metadata are two A commits, not magically atomic. */
    app_persist_request_t speed={.type=APP_CMD_KEYBOARD_SPEED,.value=155};
    fail_commit="config_meta";assert(transact(speed)==-71); fail_commit=NULL;
    ns="od2_prefs";a=lookup("tray_speed");memcpy(&d,a->bytes,sizeof(d));assert(d==155);
    speed.value=156; assert(transact(speed)==ESP_OK);
    p.type=APP_CMD_DESK_GEAR_SAVE; p.heights[0]=400; unsigned n=io_calls;
    assert(transact(p)==ESP_ERR_INVALID_ARG && io_calls==n);
    p.type=APP_CMD_STATE_QUERY; assert(transact(p)==ESP_ERR_NOT_SUPPORTED);
    assert(!opened);
#ifndef REFERENCE
    assert(checks>0);app_persist_jobs_stop();assert(!app_persist_jobs_submit(&p));
    assert(app_persist_jobs_start());app_persist_jobs_stop();
#endif
    return 0;
}
"""
with tempfile.TemporaryDirectory(prefix="od2-prefs-") as td:
    t = Path(td)
    (t / "nvs_flash.h").write_text('#include "nvs.h"\nesp_err_t nvs_flash_init(void);\nesp_err_t nvs_flash_erase(void);\n',encoding="utf-8")
    (t / "esp_err.h").write_text("#pragma once\ntypedef int esp_err_t;\n#define ESP_OK 0\n"
        "#define ESP_ERR_INVALID_ARG 0x102\n#define ESP_ERR_NOT_FOUND 0x105\n#define ESP_ERR_INVALID_VERSION 0x10A\n"
        "#define ESP_ERR_NOT_SUPPORTED 0x106\n#define ESP_ERR_NVS_NOT_FOUND 0x1102\n#define ESP_ERR_NVS_NO_FREE_PAGES 0x110d\n#define ESP_ERR_NVS_NEW_VERSION_FOUND 0x1110\n", encoding="utf-8")
    (t / "nvs.h").write_text(NVS, encoding="utf-8")
    (t / "test.c").write_text(HARNESS, encoding="utf-8")
    (t / "old").mkdir()
    pairs = [("od2_AppStored", "od2_app_stored"), ("od2_config_store", "od2_config_store")]
    for component, unit in pairs:
        for loc, ext in [("include", "h"), ("src", "c")]:
            (t / "old" / f"{renamed(unit)}.{ext}").write_text(rename_legacy_source(original(f"applications/{component}/{loc}/{unit}.{ext}").decode("utf-8")), encoding="utf-8")
    (t / "old/app_persistence_contract.h").write_text(find("app_persistence_contract.h").read_text(encoding="utf-8").replace('#include "app_command_contract.h"', '#include "app_contracts_legacy.h"').replace('#include "app_product_limits.h"', ""), encoding="utf-8")
    (t / "old/app_contracts_legacy.h").write_text(rename_legacy_source(original("applications/od2_contracts/include/od2_contracts.h").decode("utf-8")), encoding="utf-8")
    pressure = original("applications/od2_pressure_guard/src/od2_pressure_guard.c").decode("utf-8")
    region = re.search(r'nvs_handle_t handle = 0;\s*esp_err_t error = nvs_open\(PRESSURE_FILM_NVS_NAMESPACE, NVS_READWRITE, &handle\);.*?nvs_close\(handle\);\s*}', pressure, re.S)
    if not region:
        raise RuntimeError("A pressure writer source was not found")
    names = [re.search(r'^#define\s+' + key + r'\s+.*$', pressure, re.M).group()
             for key in ("PRESSURE_FILM_NVS_NAMESPACE", "PRESSURE_FILM_NVS_KEY_DELTA")]
    (t / "old_pressure.inc").write_text("\n".join(names) + "\nstatic esp_err_t old_pressure(uint16_t delta_raw){\n" +
                                       region.group() + "\nreturn error;}\n", encoding="utf-8")
    # Fixtures come from frozen A declarations, independent of the current production layout.
    old_motor = rename_legacy_source(original("drivers/od2_m0603/od2_m0603_config.c").decode("utf-8"))
    (t / "old/drv_m0603_config.c").write_text(old_motor,encoding="utf-8")
    (t / "old/drv_m0603_config.h").write_text(rename_legacy_source(original("drivers/od2_m0603/include/od2_m0603_config.h").decode("utf-8")), encoding="utf-8")
    fixtures = []
    for rev in (2,3,11):
        fields = re.search(r"typedef struct m0603_config_v"+str(rev)+r" \{(.*?)\} m0603_config_v",old_motor,re.S)[1]
        names = re.findall(r"\b(?:u?int(?:8|16|32)_t)\s+(\w+)",fields)
        assert len(names) >= 15
        lines = [f"static void seed_v{rev}(unsigned ver,const drv_m0603_config_t *d){{",
                 f"m0603_stored_config_v{rev}_t v;memset(&v,0,sizeof(v));",
                 "v.magic=M0603_CONFIG_MAGIC;v.version=ver;v.size=sizeof(v.config);"]
        for k in names:
            if k=="outward_stall_current_ma":
                lines.append("v.config.outward_stall_current_ma=500;")
            elif k in ("speed_p_num","speed_i_num"):
                lines.append(f"memcpy(v.config.{k},d->{k},sizeof(v.config.{k}));")
            else:
                lines.append(f"v.config.{k}=d->{k};")
        lines += [f"v.checksum=fixture_checksum(&v.config,sizeof(v.config));seed(&v,sizeof(v));","}"]
        fixtures.append("\n".join(lines))
    legacy = """
static uint32_t fixture_checksum(const void *record,size_t n){
    const unsigned char *p=record;
    uint32_t h=UINT32_C(2166136261);
    while(n--)h=(h^*p++)*UINT32_C(16777619);
    return h;
}
static void seed(const void*p,size_t n){
    assert(n<=sizeof(db[0].bytes));used=1;record_t*r=&db[0];memset(r,0,sizeof(*r));
    strcpy(r->ns,"od2_m0603");strcpy(r->key,"config");r->type='b';r->n=n;memcpy(r->bytes,p,n);
}
""" + "\n".join(fixtures) + """
static void seed_version(unsigned v,const drv_m0603_config_t *d){
    if(v<=2)seed_v2(v,d);else if(v<=6)seed_v3(v,d);else if(v<=11)seed_v11(v,d);
    else {m0603_stored_config_t r={0};r.config=*d;r.version=v;r.magic=M0603_CONFIG_MAGIC;
        r.size=sizeof(r.config);r.checksum=fixture_checksum(&r.config,sizeof(r.config));seed(&r,sizeof(r));}
}
static void motor_cases(void){
    drv_m0603_config_t cfg,d;drv_m0603_config_set_defaults(&d);
    assert(drv_m0603_config_load(&cfg)==ESP_ERR_NVS_NOT_FOUND && !opened);
    open_error=-82;assert(drv_m0603_config_load(&cfg)==-82 && !opened);open_error=0;
    for(unsigned v=2;v<=13;v++){
        seed_version(v,&d);
        unsigned before=io_calls;memset(&cfg,0,sizeof(cfg));
        assert(drv_m0603_config_load(&cfg)==ESP_OK && !opened && drv_m0603_config_validate(&cfg));
        assert(io_calls-before==(v<13?7U:3U));
        const unsigned char*raw=(const unsigned char*)&cfg;printf("loaded %u ",v);
        for(size_t i=0;i<sizeof(cfg);i++)printf("%02x",raw[i]);puts("");
        _Static_assert(offsetof(m0603_stored_config_t,checksum)==offsetof(m0603_stored_config_v2_t,checksum) &&
                       offsetof(m0603_stored_config_t,checksum)==offsetof(m0603_stored_config_v3_t,checksum) &&
                       offsetof(m0603_stored_config_t,checksum)==offsetof(m0603_stored_config_v11_t,checksum),"checksum layout");
        seed_version(v,&d);db[0].bytes[offsetof(m0603_stored_config_t,checksum)]^=0x01;
        assert(drv_m0603_config_load(&cfg)==ESP_ERR_INVALID_VERSION && !opened);
    }
    seed_version(13,&d);db[0].bytes[0]^=0xff;assert(drv_m0603_config_load(&cfg)==ESP_ERR_INVALID_VERSION);
    db[0].type='s';assert(drv_m0603_config_load(&cfg)==-73);db[0].type='b';
    db[0].n=sizeof(m0603_stored_config_t)+1;assert(drv_m0603_config_load(&cfg)==-74);
    /* Preserve A's migration rule: old value still applies in RAM when write-back fails. */
    seed_v2(2,&d);fail_commit="config";assert(drv_m0603_config_load(&cfg)==ESP_OK && !opened);fail_commit=NULL;
}
"""
    (t / "legacy_records.inc").write_text(legacy,encoding="utf-8")
    outputs, motor_outputs = {}, {}
    for reference in (True, False):
        includes = [t] + ([t / "old"] if reference else [])
        includes += [find(h).parent for h in ["app_persist_jobs.h","app_work_pool.h","app_stored.h",
                                               "config_store.h","app_command_contract.h","app_status.h","drv_m0603_config.h","osal_api.h"]]
        includes.append(find("drv_m0603_config.c").parent)
        files = [t / "old" / f"{renamed(name)}.c" for _,name in pairs] if reference else [
            find("app_persist_jobs.c"),find("app_stored.c"),find("config_store.c"),find("storage_backend_nvs.c")]
        exe = t / ("reference.exe" if reference else "current.exe")
        subprocess.run([CC,"-std=c11","-Wall","-Wextra","-Werror","-Wno-misleading-indentation"] +
                       (["-DREFERENCE"] if reference else []) +
                       [a for p in includes for a in ("-I",str(p))] + [str(p) for p in files] +
                       [str(t/"test.c"),"-lm","-o",str(exe)],check=True,timeout=45)
        outputs[reference] = subprocess.check_output([str(exe)],timeout=15)
        motor_outputs[reference] = subprocess.check_output([str(exe),"motor"],timeout=15)
        if not reference:
            subprocess.run([str(exe),"port"],stdout=subprocess.DEVNULL,check=True,timeout=15)
    if motor_outputs[True] != motor_outputs[False]:
        raise AssertionError("Legacy M0603 configuration operation/value transcripts differ from A")
    if outputs[True] != outputs[False]:
        raise AssertionError("A and refactor-od NVS operation/value transcripts differ")
print(f"PASS: seven job types; write/commit/metadata failures; slot/ownership; {len(outputs[True].splitlines())} "
      "NVS trace operations identical to A; M0603 v2..v13 records and failures matched; boot retry checked (host only).")
