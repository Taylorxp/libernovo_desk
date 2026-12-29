"""OD2 Mesh policy and OTA writer, linked to instrumented port/SDK/storage fakes, not hardware."""
from pathlib import Path
import shutil, subprocess, tempfile

ROOT=Path(__file__).resolve().parents[2]
COMP=ROOT/"components"
def one(name):
    paths=list(COMP.rglob(name))
    assert len(paths)==1, (name,paths)
    return paths[0]

STUBS={
"esp_err.h":'#pragma once\n#include "app_status.h"\ntypedef app_status_t esp_err_t;\n#define ESP_OK 0\n#define ESP_ERR_NOT_FOUND APP_ERR_NOT_FOUND\n#define ESP_ERR_NOT_SUPPORTED APP_ERR_NOT_SUPPORTED\n',
"osal_api.h":'''#pragma once
#include <stdint.h>
typedef int osal_critical_t;
#define OSAL_CRITICAL_INITIALIZER 0
void osal_critical_enter(osal_critical_t *);
void osal_critical_exit(osal_critical_t *);
int64_t osal_now_us(void);
''',
"esp_ota_ops.h":'''#pragma once
#include <stddef.h>
#include <stdint.h>
typedef uint32_t esp_ota_handle_t;
typedef struct {uint32_t size;} esp_partition_t;
typedef enum {ESP_OTA_IMG_UNDEFINED, ESP_OTA_IMG_PENDING_VERIFY} esp_ota_img_states_t;
const esp_partition_t *esp_ota_get_next_update_partition(const esp_partition_t *);
int esp_ota_begin(const esp_partition_t *,size_t,esp_ota_handle_t *);
int esp_ota_write(esp_ota_handle_t,const void *,size_t);
int esp_ota_end(esp_ota_handle_t);
int esp_ota_set_boot_partition(const esp_partition_t *);
int esp_ota_abort(esp_ota_handle_t);
int esp_ota_mark_app_valid_cancel_rollback(void);
const esp_partition_t *esp_ota_get_running_partition(void);
int esp_ota_get_state_partition(const esp_partition_t *,esp_ota_img_states_t *);
''',
"psa/crypto.h":'''#pragma once
#include <stdint.h>
#include <stddef.h>
enum {PSA_SUCCESS=0,PSA_ALG_SHA_256=7};
typedef int psa_hash_operation_t;
static inline psa_hash_operation_t psa_hash_operation_init(void){return 0;}
int psa_crypto_init(void);
int psa_hash_setup(psa_hash_operation_t *,int);
int psa_hash_update(psa_hash_operation_t *,const uint8_t *,size_t);
int psa_hash_finish(psa_hash_operation_t *,uint8_t *,size_t,size_t *);
int psa_hash_abort(psa_hash_operation_t *);
'''}
HARNESS=r'''
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "ble_mesh_protocol.h"
#include "mesh_port.h"
#include "mesh_uuid.h"
#include "osal_api.h"
#include "platform.h"
#include "ble_access_internal.h"
#include "ble_ota_internal.h"
#include "app_exchange.h"
#include "app_supervisor.h"
#include "app_access_executor.h"
#include "desk_service.h"
#include "keyboard_service.h"
#include "storage_backend.h"
#include "esp_err.h"
#include "esp_ota_ops.h"
#include "psa/crypto.h"

static uint32_t now, depth;
static bool prov,bound=true,opened,gear,admit=true;
static unsigned starts,stops,enabled,paused,resets,replies,tx,cmd;
static const mesh_port_callbacks_t *hooks;
static void (*slow)(uint32_t);
static uint8_t last[7];
void osal_critical_enter(osal_critical_t *p){assert(p && !depth++);}
void osal_critical_exit(osal_critical_t *p){assert(p && depth--==1);}
int64_t osal_now_us(void){return (int64_t)now*1000;}
bool platform_bt_address(uint8_t out[6]){memset(out,0xa1,6);return true;}
bool app_mesh_derive_static_oob(const uint8_t uuid[16],uint8_t oob[16]){
    assert(uuid[0]==0x32 && uuid[1]==0x10 && uuid[2]==0xa1);memset(oob,5,16);return true;
}
bool mesh_port_provisioned(void){return prov;}
bool mesh_port_app_key(uint16_t *k){*k=42;return bound;}
int mesh_port_start(uint8_t uuid[16],uint8_t oob[16],const mesh_port_callbacks_t *h){
    assert(opened && uuid[2]==0xa1 && oob[0]==5 && h);hooks=h;++starts;return 0;
}
int mesh_port_set_name(const char *s){assert(!strcmp(s,"ODM_A1A1A1A1A1A1"));return 0;}
int mesh_port_enable_provisioning(void){++enabled;return 0;}
int mesh_port_pause_adv(void){++paused;return 0;}
int mesh_port_reset(void){assert(prov && !depth);++resets;return 0;}
void mesh_port_stop(void){++stops;}
int mesh_port_reply(const mesh_port_packet_t *rx,uint8_t *p,size_t l){
    assert(!depth && l==7 && rx->source==17 && p[0]==7 && p[5]==BLE_MESH_GEAR_CMD_STATUS);
    ++replies;return 0;
}
int mesh_port_broadcast(uint16_t k,uint8_t *p,size_t l){
    assert(!depth && k==42 && l==7 && p[5]==BLE_MESH_GEAR_CMD_SET && p[6]==2);
    if(tx)assert(!memcmp(p,last,7));memcpy(last,p,7);++tx;return -77;
}
bool app_access_work_enable(app_access_member_t id){
    void (*cb)(uint32_t)=ble_mesh_tick;assert(id==APP_ACCESS_MESH && !slow);slow=cb;return true;}
void app_access_work_disable(app_access_member_t id){assert(id==APP_ACCESS_MESH && slow);slow=NULL;}
void app_access_work_kick(app_access_member_t id){assert(id==APP_ACCESS_MESH&&!depth);}
void app_exchange_open(app_endpoint_t id,bool state){assert(id==APP_ENDPOINT_MESH);opened=state;}
bool app_exchange_take_gear(app_mesh_gear_event_t *out){if(!gear)return false;gear=false;out->gear=2;return true;}
bool app_exchange_command(const app_command_t *c){
    assert(!depth && c->type==APP_CMD_DESK_GEAR_RUN && c->source==APP_SOURCE_BLE_MESH && c->int_value==2);
    assert(c->intent_flags==APP_INTENT_SUPPRESS_REBROADCAST);
    assert(c->request_id==37 || c->request_id==38);++cmd;return admit;
}
void app_supervisor_record(app_component_t c,app_status_t e){assert(c==APP_COMPONENT_MESH && e==APP_OK);}
static void tick(uint32_t t){now=t;slow(now);}
static void mesh(void){
    assert(ble_mesh_start()==APP_OK && starts==1 && enabled==1 && slow && opened);
    ble_mesh_set_direct_connection(true);assert(paused==0);tick(0);assert(paused==1);
    ble_mesh_set_direct_connection(false);assert(enabled==1);tick(0);assert(enabled==2);
    prov=true;hooks->provisioning(MESH_PORT_PROVISIONED);
    uint8_t raw[7];assert(ble_mesh_gear_encode(BLE_MESH_GEAR_PACKET_SET,37,2,raw,7));
    mesh_port_packet_t p={.source=17,.data=raw,.length=7,.local=true};
    hooks->received(NULL);hooks->received(&p);p.local=false;p.length=6;hooks->received(&p);
    assert(!cmd && !replies);p.length=7;hooks->received(&p);hooks->received(&p);
    assert(cmd==1 && replies==2);admit=false;raw[1]=38;hooks->received(&p);assert(cmd==2 && replies==2);
    hooks->received(&p);assert(cmd==3 && replies==2); /* A full queue never records a false acceptance. */
    admit=true;hooks->received(&p);assert(cmd==4&&replies==3);hooks->received(&p);assert(cmd==4&&replies==4);raw[6]=3;hooks->received(&p);assert(cmd==4&&replies==4);raw[6]=2;
    gear=true;bound=false;tick(0);assert(!tx);gear=bound=true;tick(5);assert(tx==1 && last[1]==1);
    for(unsigned i=1;i<=4;i++){tick(5+i*200-1);assert(tx==i);tick(5+i*200);assert(tx==i+1);}
    tick(4000);assert(tx==5);assert(ble_mesh_request_reset()==0);tick(4001);assert(resets==1);
    assert(!ble_mesh_take_reset_success());prov=false;hooks->provisioning(MESH_PORT_RESET);
    assert(!ble_mesh_take_reset_success());tick(4001);assert(ble_mesh_take_reset_success() && !ble_mesh_take_reset_success());
    tick(6000);assert(enabled==2);tick(6001);assert(enabled==3);
    ble_mesh_stop();assert(stops==1 && !slow && !opened);
}

/* Hardware substitutes record ownership, storage types, operation order, and failure stage. */
enum {F_NONE,F_BEGIN,F_SHA,F_WRITE,F_UPDATE,F_HASH,F_END,F_BOOT,F_QUERY,F_QUERY_ABSENT,
      F_QUERY_UNSUPPORTED,F_MARK,F_STORAGE_OPEN,F_STORAGE_FLAG,F_STORAGE_ID,F_STORAGE_VERSION,F_STORAGE_COMMIT};
typedef struct { uint8_t confirmed; char id[65], version[65]; } ota_metadata_t;
static ota_metadata_t durable, staged;
static unsigned metadata_open_attempts, metadata_writes[3], metadata_commit_attempts;
static int fail;static bool moving,pending,has_part=true,boot_allowed;
bool app_supervisor_ota_boot_allowed(void){return boot_allowed;}
static unsigned begin,write_calls,hashabort,aborts,boots,marks,metadata;
static esp_partition_t partition={16};
static unsigned nvs_step;
const esp_partition_t *esp_ota_get_next_update_partition(const esp_partition_t *p){assert(!p);return has_part?&partition:NULL;}
int esp_ota_begin(const esp_partition_t *p,size_t n,esp_ota_handle_t *h){assert(p==&partition && n==3);++begin;if(fail==F_BEGIN||pending)return -7;*h=42;return 0;}
int esp_ota_write(esp_ota_handle_t h,const void *p,size_t n){assert(h==42 && p && n==3);++write_calls;return -(fail==F_WRITE);}
int esp_ota_abort(esp_ota_handle_t h){assert(h==42);++aborts;return 0;}
int esp_ota_end(esp_ota_handle_t h){assert(h==42);return -(fail==F_END);}
int esp_ota_set_boot_partition(const esp_partition_t *p){assert(p==&partition && !nvs_step && metadata_open_attempts>boots);++boots;return -(fail==F_BOOT);}
int esp_ota_mark_app_valid_cancel_rollback(void){
    assert(pending);++marks;if(fail==F_MARK)return -7;pending=false;return 0;
}
const esp_partition_t *esp_ota_get_running_partition(void){return &partition;}
int esp_ota_get_state_partition(const esp_partition_t *p,esp_ota_img_states_t *s){
    assert(p==&partition);*s=pending?ESP_OTA_IMG_PENDING_VERIFY:ESP_OTA_IMG_UNDEFINED;
    if(fail==F_QUERY_ABSENT)return ESP_ERR_NOT_FOUND;
    if(fail==F_QUERY_UNSUPPORTED)return ESP_ERR_NOT_SUPPORTED;
    return -(fail==F_QUERY);
}
int psa_crypto_init(void){return 0;}
int psa_hash_setup(psa_hash_operation_t *op,int alg){assert(!*op && alg==PSA_ALG_SHA_256);*op=1;return -(fail==F_SHA);}
int psa_hash_update(psa_hash_operation_t *op,const uint8_t *d,size_t n){assert(*op==1 && d && n==3);return -(fail==F_UPDATE);}
int psa_hash_finish(psa_hash_operation_t *op,uint8_t *out,size_t n,size_t *len){
    assert(*op==1 && n==32);memset(out,7,n);*len=n;return -(fail==F_HASH);}
int psa_hash_abort(psa_hash_operation_t *op){assert(op);++hashabort;return 0;}
#include "app_maintenance.h"
static uint32_t lease_token;
static app_maintenance_phase_t lease_phase;
uint32_t app_maintenance_request(void){assert(lease_phase==APP_MAINTENANCE_IDLE);++lease_token;lease_phase=moving?APP_MAINTENANCE_DENIED:APP_MAINTENANCE_GRANTED;return lease_token;}
app_maintenance_view_t app_maintenance_read(void){return (app_maintenance_view_t){.token=lease_token,.phase=lease_phase};}
bool app_maintenance_granted(uint32_t t){return t&&t==lease_token&&lease_phase==APP_MAINTENANCE_GRANTED;}
void app_maintenance_release(uint32_t t){if(t&&t==lease_token)lease_phase=APP_MAINTENANCE_IDLE;}
static bool ota, confirming;static int missing;static size_t blob_len=6;
static uint8_t data[6]={1,2,3,4,5,0xc1};
app_status_t storage_backend_open(storage_backend_session_t *s,const char *ns,storage_backend_access_t a){
    assert(!nvs_step && !s->opened);ota=!strcmp(ns,"od2_ota");
    if(ota){
        assert(a==STORAGE_BACKEND_READ_WRITE);++metadata_open_attempts;
        if(fail==F_STORAGE_OPEN)return APP_FAIL;
        staged=durable;
    }else assert(!strcmp(ns,"od2_ble"));
    if(missing)return STORAGE_BACKEND_NOT_FOUND;
    s->opened=true; nvs_step=1;return 0;
}
void storage_backend_close(storage_backend_session_t *s){
    assert(s->opened && (!ota || nvs_step==(confirming?3U:5U)));s->opened=false;nvs_step=0;
}
app_status_t storage_backend_commit(const storage_backend_session_t *s){
    assert(s->opened && nvs_step==(ota&&!confirming?4U:2U));++nvs_step;
    if(ota){
        ++metadata_commit_attempts;
        if(fail==F_STORAGE_COMMIT)return APP_FAIL;
        durable=staged;++metadata;
    }
    return 0;
}
app_status_t storage_backend_set_u8(const storage_backend_record_t *r,uint8_t value){
    assert(ota && r->session->opened && !strcmp(r->key_name,"confirmed") && nvs_step++==1 && value<=1);
    confirming=value==1;++metadata_writes[0];
    if(fail==F_STORAGE_FLAG)return APP_FAIL;
    staged.confirmed=value;return 0;
}
app_status_t storage_backend_set_string(const storage_backend_record_t *r,const char *value){
    assert(ota && !confirming && r->session->opened && nvs_step>=2 && nvs_step<=3);
    const bool id=nvs_step++==2;
    assert(!strcmp(r->key_name,id?"update_id":"version"));
    assert(strlen(value)<sizeof(staged.id));
    ++metadata_writes[id?1:2];
    if(fail==(id?F_STORAGE_ID:F_STORAGE_VERSION))return APP_FAIL;
    snprintf(id?staged.id:staged.version,sizeof(staged.id),"%s",value);return 0;
}
app_status_t storage_backend_get_blob_into(const storage_backend_record_t *r,void *out,size_t *length){
    assert(!ota && r->session->opened && *length==6 && !strcmp(r->key_name,"mesh_addr"));*length=blob_len;memcpy(out,data,6);return 0;
}
app_status_t storage_backend_set_blob(const storage_backend_record_t *r,const void *in,size_t length){
    assert(!ota && r->session->opened && nvs_step++==1 && length==6 && !strcmp(r->key_name,"mesh_addr"));memcpy(data,in,6);return 0;
}
static void image(void){
    desk_ble_message_t m={0};uint32_t result=0;uint8_t hash[32];memset(hash,7,32);
    m.component=(desk_ble_bytes_t){(const uint8_t*)"esp32",5};
    m.image_sha256=(desk_ble_bytes_t){hash,32};m.image_size_bytes=3;
    m.chunk_data=(desk_ble_bytes_t){(const uint8_t*)"123",3};
    m.update_id=(desk_ble_bytes_t){(const uint8_t*)"u1",2};m.image_version=(desk_ble_bytes_t){(const uint8_t*)"v1",2};
    moving=true;assert(ble_ota_begin(&m,&result)==APP_ERR_INVALID_STATE && result==3 && !begin);moving=false;
    has_part=false;assert(ble_ota_begin(&m,&result)==APP_ERR_INVALID_SIZE && !begin);has_part=true;
    m.image_size_bytes=17;assert(ble_ota_begin(&m,&result)==APP_ERR_INVALID_SIZE);m.image_size_bytes=3;
    pending=true;assert(ble_ota_begin(&m,&result)==APP_FAIL && !ble_ota_active() && !metadata);pending=false;
    for(fail=F_BEGIN;fail<=F_BOOT;fail++){
        if(fail<=F_SHA){assert(ble_ota_begin(&m,&result)==APP_FAIL && !ble_ota_active());continue;}
        assert(ble_ota_begin(&m,&result)==APP_OK && ble_ota_active() && result==1);
        m.chunk_offset=1;assert(ble_ota_chunk(&m,&result)==APP_ERR_INVALID_ARG);m.chunk_offset=0;
        if(fail<=F_UPDATE){assert(ble_ota_chunk(&m,&result)==APP_FAIL && !ble_ota_active());continue;}
        assert(ble_ota_chunk(&m,&result)==APP_OK);
        assert(ble_ota_finish(&m,&result)==(fail==F_HASH?APP_ERR_INVALID_CRC:APP_FAIL));assert(!ble_ota_active());
    }
    assert(hashabort>=2 && aborts>=3 && boots==1 && metadata==1 && durable.confirmed==0);
    fail=0;hash[0]=6;assert(!ble_ota_begin(&m,&result) && !ble_ota_chunk(&m,&result));
    assert(ble_ota_finish(&m,&result)==APP_ERR_INVALID_CRC && boots==1);hash[0]=7;
    assert(!ble_ota_begin(&m,&result));lease_phase=APP_MAINTENANCE_REVOKED;
    ble_ota_poll();assert(!ble_ota_active()&&lease_phase==APP_MAINTENANCE_IDLE);
    /* The historical metadata is best-effort and must not veto a valid boot selection.
       Exercise each failure individually; preserve exact record types/order and close on every error. */
    const ota_metadata_t original=durable;
    const unsigned initial_boots=boots;
    for(fail=F_STORAGE_OPEN;fail<=F_STORAGE_COMMIT;fail++){
        durable=original;
        m.update_id=(desk_ble_bytes_t){(const uint8_t*)"u2",2};m.image_version=(desk_ble_bytes_t){(const uint8_t*)"v2",2};
        const unsigned open_before=metadata_open_attempts, flag_before=metadata_writes[0];
        const unsigned id_before=metadata_writes[1], version_before=metadata_writes[2], commit_before=metadata_commit_attempts;
        assert(!ble_ota_begin(&m,&result) && !ble_ota_chunk(&m,&result) && !ble_ota_finish(&m,&result));
        assert(result==1 && lease_phase==APP_MAINTENANCE_GRANTED && !nvs_step);
        assert(metadata_open_attempts==open_before+1);
        const unsigned writes=fail!=F_STORAGE_OPEN;
        assert(metadata_writes[0]==flag_before+writes && metadata_writes[1]==id_before+writes);
        assert(metadata_writes[2]==version_before+writes && metadata_commit_attempts==commit_before+writes);
        const bool no_commit=fail==F_STORAGE_OPEN || fail==F_STORAGE_COMMIT;
        assert(!strcmp(durable.id,(no_commit||fail==F_STORAGE_ID)?"u1":"u2"));
        assert(!strcmp(durable.version,(no_commit||fail==F_STORAGE_VERSION)?"v1":"v2"));
        ble_ota_reset();assert(lease_phase==APP_MAINTENANCE_IDLE);
    }
    assert(boots==initial_boots+5);
    fail=0;
    m.update_id=(desk_ble_bytes_t){(const uint8_t*)"u1",2};m.image_version=(desk_ble_bytes_t){(const uint8_t*)"v1",2};
    assert(!ble_ota_begin(&m,&result) && !ble_ota_chunk(&m,&result) && !ble_ota_finish(&m,&result));
    assert(lease_phase==APP_MAINTENANCE_GRANTED); /* boot selected: hold until reboot/stop */
    assert(boots==initial_boots+6 && !ble_ota_active());
    assert(!durable.confirmed && !strcmp(durable.id,"u1") && !strcmp(durable.version,"v1"));
    const unsigned before=metadata;
    ble_ota_confirm_running();assert(!marks && metadata==before);
    uint8_t addr[6]={0};assert(net_ble_mesh_address_save(addr)==APP_ERR_INVALID_ARG);
    missing=1;assert(net_ble_mesh_address_load(addr)==STORAGE_BACKEND_NOT_FOUND);missing=0;
    blob_len=4;assert(net_ble_mesh_address_load(addr)==APP_ERR_INVALID_SIZE && !addr[0]);blob_len=6;
    assert(!net_ble_mesh_address_load(addr) && !memcmp(addr,data,6));addr[0]=77;
    assert(!net_ble_mesh_address_save(addr) && data[0]==77);
}
static void persist_fixture(const char *path){
    FILE *file=fopen(path,"wb");assert(file);
    assert(fwrite(&durable,sizeof(durable),1,file)==1);assert(!fclose(file));
}
static void restore_fixture(const char *path){
    FILE *file=fopen(path,"rb");assert(file);
    assert(fread(&durable,sizeof(durable),1,file)==1);assert(!fclose(file));
}
static void cold_confirm(const char *mode){
    /* This function runs in a new process: no OTA BEGIN and no prior OTA RAM state. */
    const char *const modes[]={"none","query","query_absent","query_unsupported","mark","open","flag","commit"};
    const int errors[]={F_NONE,F_QUERY,F_QUERY_ABSENT,F_QUERY_UNSUPPORTED,F_MARK,F_STORAGE_OPEN,F_STORAGE_FLAG,F_STORAGE_COMMIT};
    bool found=false;
    for(unsigned i=0;i<sizeof(modes)/sizeof(modes[0]);i++){
        if(!strcmp(mode,modes[i])){fail=errors[i];found=true;break;}
    }
    assert(found && !marks && !durable.confirmed);
    assert(!strcmp(durable.id,"u1") && !strcmp(durable.version,"v1"));
    assert(!ble_ota_active() && lease_phase==APP_MAINTENANCE_IDLE);
    pending=true;
    ble_ota_confirm_running(); /* before/failed boot, no SDK mark or writes */
    assert(pending && !marks && !metadata_open_attempts && !durable.confirmed);
    boot_allowed=true;
    ble_ota_confirm_running();
    const bool query_failure=fail>=F_QUERY && fail<=F_QUERY_UNSUPPORTED;
    const bool sdk_failure=query_failure || fail==F_MARK;
    assert(marks==(query_failure?0U:1U) && pending==sdk_failure);
    assert(metadata_open_attempts==(sdk_failure?0U:1U));
    const bool attempted_write=!sdk_failure && fail!=F_STORAGE_OPEN;
    assert(metadata_commit_attempts==(unsigned)attempted_write && metadata_writes[0]==(unsigned)attempted_write);
    assert(!metadata_writes[1] && !metadata_writes[2]); /* identity cannot be written from cold RAM. */
    assert(!strcmp(durable.id,"u1") && !strcmp(durable.version,"v1"));
    assert(durable.confirmed==(unsigned)(fail==F_NONE) && !nvs_step);
    if(!sdk_failure){
        /* Successful SDK confirmation survives metadata failure; not eligible for another SDK mark. */
        fail=F_NONE;ble_ota_confirm_running();
        assert(marks==1 && metadata_open_attempts==1);
    }
}
int main(int argc,char **argv){
    if(argc==4 && !strcmp(argv[1],"confirm")){
        restore_fixture(argv[2]);cold_confirm(argv[3]);persist_fixture(argv[2]);return 0;
    }
    assert(argc==2);mesh();image();persist_fixture(argv[1]);
    puts("PASS: real OD2 Mesh policy + OTA access/writer + address records; fake SDK/clock/storage, no RF/flash.");
    return 0;
}
'''
with tempfile.TemporaryDirectory(prefix="od2-network-ports-") as tmp:
    t=Path(tmp)
    for name,src in STUBS.items():
        path=t/name;path.parent.mkdir(exist_ok=True,parents=True);path.write_text(src,encoding="utf-8")
    (t/"probe.c").write_text(HARNESS,encoding="utf-8")
    cc=shutil.which("gcc") or shutil.which("clang")
    if not cc: raise SystemExit("Install host C11 compiler")
    names=["ble_mesh.c","ble_mesh_protocol.c","ble_ota.c","ble_ota_port_esp_idf.c","net_ble_mesh_address.c"]
    inc=[t,*sorted(COMP.rglob("include")),one("ble_access_internal.h").parent]
    args=[cc,"-std=c11","-DCONFIG_APP_ENABLE_BLE_MESH=1","-DCONFIG_APP_LOG_BACKEND_NONE=1","-Wall","-Wextra","-Werror",
          "-Wno-misleading-indentation","-Wno-unused-parameter","-Wno-unused-variable"]
    for d in inc:args+=["-I",str(d)]
    exe=t/"probe.exe"
    subprocess.run(args+list(map(str,map(one,names)))+[str(t/"probe.c"),"-o",str(exe)],check=True,timeout=45)
    fixture=t/"ota-before-reboot.bin"
    subprocess.run([str(exe),str(fixture)],check=True,timeout=10)
    original=fixture.read_bytes()
    assert len(original)==131 and original[0]==0
    for failure in ("none","query","query_absent","query_unsupported","mark","open","flag","commit"):
        reboot_record=t/f"ota-reboot-{failure}.bin"
        reboot_record.write_bytes(original)
        subprocess.run([str(exe),"confirm",str(reboot_record),failure],check=True,timeout=10)
        confirmed=reboot_record.read_bytes()
        assert confirmed[1:]==original[1:] and confirmed[0]==(failure=="none")
    print("PASS: fresh-process OTA confirmation preserves update identity; SDK success independent of metadata failures.")

    # The common Direct Host always links mesh_link, including a product without Mesh.
    (t/"disabled.c").write_text("""#include <assert.h>
#include "ble_access_internal.h"
int main(void) {
    assert(ble_mesh_start()==APP_ERR_NOT_SUPPORTED);
    ble_mesh_set_direct_connection(true);
    ble_mesh_set_direct_connection(false);
    ble_mesh_tick(25);
    assert(ble_mesh_request_reset()==APP_ERR_NOT_SUPPORTED);
    assert(!ble_mesh_take_reset_success());
    ble_mesh_stop();
    return 0;
}
""",encoding="utf-8")
    off=t/"mesh-off.exe"
    off_args=["-DCONFIG_APP_ENABLE_BLE_MESH=0" if x=="-DCONFIG_APP_ENABLE_BLE_MESH=1" else x for x in args]
    subprocess.run(off_args+[str(one("ble_mesh.c")),str(t/"disabled.c"),"-o",str(off)],check=True,timeout=45)
    subprocess.run([str(off)],check=True,timeout=10)
    print("PASS: Mesh-disabled build links all common Direct hooks (no Mesh resources).")
