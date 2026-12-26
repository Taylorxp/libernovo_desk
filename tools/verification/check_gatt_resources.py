"""Execute real GATT/advertising resource modules with mocked NimBLE primitives, not RF."""
from pathlib import Path
import shutil
import subprocess
import tempfile
R=Path(__file__).resolve().parents[2]
D=R/"components/services/network"
HEADERS={
"host/ble_uuid.h":"""
#pragma once
#include <stdint.h>
typedef struct {uint8_t type;} ble_uuid_t;
typedef struct {ble_uuid_t u;uint8_t value[16];} ble_uuid128_t;
#define BLE_UUID128_INIT(...) {{128},{__VA_ARGS__}}
""",
"host/ble_att.h":"""
#pragma once
enum {BLE_ATT_ERR_READ_NOT_PERMITTED=2,BLE_ATT_ERR_WRITE_NOT_PERMITTED=3,BLE_ATT_ERR_INSUFFICIENT_RES=17,BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN=13,BLE_ATT_ERR_UNLIKELY=14};
""",
"os/os_mbuf.h":"""
#pragma once
#include <stdint.h>
#include <stddef.h>
struct os_mbuf {uint16_t len;uint8_t bytes[520];};
#define OS_MBUF_PKTLEN(m) ((m)->len)
int os_mbuf_append(struct os_mbuf*,const void*,size_t);
int os_mbuf_copydata(const struct os_mbuf*,uint16_t,uint16_t,void*);
struct os_mbuf *os_msys_get_pkthdr(int,int);
void os_mbuf_free_chain(struct os_mbuf*);
""",
"host/ble_gatt.h":"""
#pragma once
#include "host/ble_uuid.h"
#include "os/os_mbuf.h"
enum {BLE_GATT_ACCESS_OP_READ_CHR=1,BLE_GATT_ACCESS_OP_WRITE_CHR=2,BLE_GATT_SVC_TYPE_PRIMARY=1,
BLE_GATT_CHR_F_READ=1,BLE_GATT_CHR_F_READ_ENC=2,BLE_GATT_CHR_F_WRITE=4,BLE_GATT_CHR_F_WRITE_ENC=8,
BLE_GATT_CHR_F_NOTIFY=16,BLE_GATT_CHR_F_NOTIFY_INDICATE_ENC=32};
struct ble_gatt_access_ctxt {int op;uint16_t offset;struct os_mbuf *om;};
struct ble_gatt_chr_def {const ble_uuid_t *uuid;int (*access_cb)(uint16_t,uint16_t,struct ble_gatt_access_ctxt*,void*);int flags;uint16_t *val_handle;};
struct ble_gatt_svc_def {int type;const ble_uuid_t *uuid;const struct ble_gatt_chr_def *characteristics;};
int ble_gatts_count_cfg(const struct ble_gatt_svc_def *);
int ble_gatts_add_svcs(const struct ble_gatt_svc_def *);
""",
"host/ble_gap.h":"""
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "os/os_mbuf.h"
struct ble_gap_event {int type;};
typedef int ble_gap_event_fn(struct ble_gap_event*,void*);
struct ble_gap_ext_adv_params {int legacy_pdu,connectable,scannable,own_addr_type,primary_phy,secondary_phy,tx_power,itvl_min,itvl_max;};
enum {BLE_OWN_ADDR_PUBLIC=0,BLE_HCI_LE_PHY_1M=1};
bool ble_gap_ext_adv_active(uint8_t);
int ble_gap_ext_adv_configure(uint8_t,const struct ble_gap_ext_adv_params*,int8_t*,ble_gap_event_fn*,void*);
int ble_gap_ext_adv_rsp_set_data(uint8_t,struct os_mbuf*);
int ble_gap_ext_adv_set_data(uint8_t,struct os_mbuf*);
int ble_gap_ext_adv_start(uint8_t,int,int);
int ble_gap_ext_adv_stop(uint8_t);
int ble_gap_ext_adv_remove(uint8_t);
""",
"host/ble_hs.h":"#pragma once\n#define BLE_HS_ENOMEM 6\n",
"host/ble_hs_adv.h":"""
#pragma once
#include "host/ble_uuid.h"
#include "os/os_mbuf.h"
enum {BLE_HS_ADV_F_DISC_GEN=2,BLE_HS_ADV_F_BREDR_UNSUP=4};
struct ble_hs_adv_fields {const ble_uuid128_t *uuids128;uint8_t num_uuids128,uuids128_is_complete,flags;const uint8_t *name;uint8_t name_len,name_is_complete;};
int ble_hs_adv_set_fields_mbuf(const struct ble_hs_adv_fields*,struct os_mbuf*);
""",
"sdkconfig.h":"#pragma once\n#define CONFIG_APP_ENABLE_BLE_MESH 1\n#define CONFIG_BT_NIMBLE_MAX_EXT_ADV_INSTANCES 3\n#define CONFIG_BLE_MESH_ADV_INST_ID 0\n#define CONFIG_BLE_MESH_PROXY_ADV_INST_ID 1\n",
"app_log.h":"#pragma once\n#define APP_LOGI(tag,...) ((void)(tag))\n#define APP_LOGW(tag,...) ((void)(tag))\n"
}
H=r"""
#include <assert.h>
#include <string.h>
#include "od2_ble_gatt.h"
#include "od2_ble_advertising.h"
#include "host/ble_att.h"
#include "host/ble_gatt.h"
#include "host/ble_hs_adv.h"
static const struct ble_gatt_svc_def *service;
static bool subscribed,fail,active,adv_config,fail_start,fail_fields,fail_data,fail_remove;
static uint16_t mtu=23;
static unsigned reads,writes,starts,configs,stops,frees,adv_data;
static struct os_mbuf allocated;
static bool owns;
int ble_gatts_count_cfg(const struct ble_gatt_svc_def *s){assert(s&&!s[1].type);service=s;return 0;}
int ble_gatts_add_svcs(const struct ble_gatt_svc_def *s){assert(s==service);for(unsigned i=0;i<3;i++)*s->characteristics[i].val_handle=(uint16_t)(i+2);return 0;}
int os_mbuf_append(struct os_mbuf *m,const void *p,size_t n){assert(n<=sizeof(m->bytes));memcpy(m->bytes,p,n);m->len=(uint16_t)n;return 0;}
int os_mbuf_copydata(const struct os_mbuf *m,uint16_t off,uint16_t n,void *p){assert(off==0&&n<=m->len);memcpy(p,m->bytes,n);return 0;}
static bool connected(uint16_t h){return h==7;}
static bool is_subscribed(void){return subscribed;}
static uint16_t get_mtu(uint16_t h){assert(h==7);return mtu;}
static od2_status_t identity(uint8_t *b,size_t c,size_t *n){assert(c==512);++reads;memcpy(b,"abc",3);*n=3;return OD2_OK;}
static od2_status_t receive(const uint8_t *p,size_t n){assert(n==5&&!memcmp(p,"hello",5));++writes;return fail?OD2_FAIL:OD2_OK;}
struct os_mbuf *os_msys_get_pkthdr(int a,int b){assert(!a&&!b&&!owns);owns=true;return &allocated;}
void os_mbuf_free_chain(struct os_mbuf *m){assert(m==&allocated&&owns);owns=false;++frees;}
int ble_hs_adv_set_fields_mbuf(const struct ble_hs_adv_fields *f,struct os_mbuf *m){
    assert(m==&allocated&&owns);if(f->name){assert(f->name_len==5&&!memcmp(f->name,"OD_AB",5)&&f->name_is_complete);}
    else{assert(f->uuids128==od2_ble_gatt_service_uuid()&&f->num_uuids128==1&&f->uuids128_is_complete);}
    ++adv_data;return fail_fields?-6:0;
}
bool ble_gap_ext_adv_active(uint8_t id){assert(id==2);return active;}
static int event(struct ble_gap_event *e,void *a){(void)e;(void)a;return 0;}
int ble_gap_ext_adv_configure(uint8_t id,const struct ble_gap_ext_adv_params *p,int8_t *selected,ble_gap_event_fn *fn,void *arg){
    assert(id==2&&!adv_config&&p->tx_power==12&&p->itvl_min==96&&p->itvl_max==160&&p->connectable&&p->scannable&&p->legacy_pdu&&fn==event&&!arg);
    ++configs;adv_config=true;*selected=9;return 0;
}
int ble_gap_ext_adv_set_data(uint8_t id,struct os_mbuf *m){assert(id==2&&m==&allocated&&owns&&adv_config);owns=false;return fail_data?-7:0;}
int ble_gap_ext_adv_rsp_set_data(uint8_t id,struct os_mbuf *m){return ble_gap_ext_adv_set_data(id,m);}
int ble_gap_ext_adv_start(uint8_t id,int a,int b){assert(id==2&&!a&&!b&&adv_config&&!active);++starts;if(fail_start)return -1;active=true;return 0;}
int ble_gap_ext_adv_stop(uint8_t id){assert(id==2&&active);++stops;active=false;return 0;}
int ble_gap_ext_adv_remove(uint8_t id){assert(id==2&&adv_config&&!active);if(fail_remove)return -8;adv_config=false;return 0;}
int main(void){
    const od2_ble_gatt_port_t port={connected,is_subscribed,get_mtu,identity,receive};
    assert(!od2_ble_gatt_register(NULL)&&od2_ble_gatt_register(&port)&&od2_ble_gatt_response_handle()==4);
    uint8_t uuid[16]={0x7c,0x11,0x4a,0xea,0x77,0,0x92,0xa2,0x0e,0x48,0x90,0xd7,0xd2,0x66,0x9e,0x92};
    assert(!memcmp(od2_ble_gatt_service_uuid()->value,uuid,16));
    const struct ble_gatt_chr_def *ch=service->characteristics;
    assert(ch[0].flags==(BLE_GATT_CHR_F_READ|BLE_GATT_CHR_F_READ_ENC));
    assert(ch[1].flags==(BLE_GATT_CHR_F_WRITE|BLE_GATT_CHR_F_WRITE_ENC));
    assert(ch[2].flags==(BLE_GATT_CHR_F_NOTIFY|BLE_GATT_CHR_F_NOTIFY_INDICATE_ENC));
    struct os_mbuf m={0};struct ble_gatt_access_ctxt ctx={BLE_GATT_ACCESS_OP_READ_CHR,1,&m};
    assert(ch[0].access_cb(8,2,&ctx,NULL)==BLE_ATT_ERR_READ_NOT_PERMITTED&&!reads);
    assert(ch[0].access_cb(7,2,&ctx,NULL)==0&&m.len==2&&!memcmp(m.bytes,"bc",2));
    ctx.offset=4;assert(ch[0].access_cb(7,2,&ctx,NULL)==BLE_ATT_ERR_UNLIKELY);
    ctx=(struct ble_gatt_access_ctxt){BLE_GATT_ACCESS_OP_WRITE_CHR,0,&m};m.len=5;memcpy(m.bytes,"hello",5);
    assert(ch[1].access_cb(7,3,&ctx,NULL)==BLE_ATT_ERR_WRITE_NOT_PERMITTED);subscribed=true;
    assert(ch[1].access_cb(7,3,&ctx,NULL)==BLE_ATT_ERR_INSUFFICIENT_RES&&!writes);mtu=160;
    assert(ch[1].access_cb(7,3,&ctx,NULL)==0&&writes==1);fail=true;
    assert(ch[1].access_cb(7,3,&ctx,NULL)==BLE_ATT_ERR_INSUFFICIENT_RES&&writes==2);
    m.len=510;assert(ch[1].access_cb(7,3,&ctx,NULL)==BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN);
    assert(od2_ble_adv_start("OD_AB",event)==0&&active&&starts==1&&configs==1&&adv_data==2);
    assert(od2_ble_adv_start("OD_AB",event)==0&&starts==1);
    assert(!od2_ble_adv_stop()&&!active&&stops==1);assert(!od2_ble_adv_stop()&&stops==1);
    fail_start=true;assert(od2_ble_adv_start("OD_AB",event)!=0&&!adv_config);fail_start=false;
    assert(!od2_ble_adv_start("OD_AB",event)&&configs==2&&adv_data==4);
    assert(!od2_ble_adv_stop());od2_ble_adv_reset();adv_config=false;
    assert(!od2_ble_adv_start("OD_AB",event)&&configs==3&&!owns&&!frees);
    assert(!od2_ble_adv_stop());od2_ble_adv_reset();adv_config=false;
    fail_fields=true;assert(od2_ble_adv_start("OD_AB",event)!=0&&!adv_config&&!owns&&frees==1);fail_fields=false;
    fail_data=true;fail_remove=true;assert(od2_ble_adv_start("OD_AB",event)!=0&&adv_config&&!owns&&frees==1);
    unsigned cfgs=configs;assert(od2_ble_adv_start("OD_AB",event)!=0&&configs==cfgs); /* no reconfigure until cleanup */
    fail_remove=false;fail_data=false;assert(!od2_ble_adv_start("OD_AB",event)&&active&&configs==cfgs+1&&!owns);
    return 0;
}
"""
with tempfile.TemporaryDirectory(prefix="od2-gatt-resources-") as folder:
    t=Path(folder)
    for name,body in HEADERS.items():
        p=t/name;p.parent.mkdir(parents=True,exist_ok=True);p.write_text(body,encoding="utf-8")
    (t/"h.c").write_text(H,encoding="utf-8")
    cc=shutil.which("gcc") or shutil.which("clang");assert cc
    inc=[t,D,R/"components/common/contracts/include",R/"components/middleware/desk_ble_protocol/include"]
    exe=t/"test.exe"
    subprocess.run([cc,"-std=c11","-Wall","-Wextra","-Werror",*[f"-I{x}" for x in inc],str(t/"h.c"),str(D/"od2_ble_gatt.c"),str(D/"od2_ble_advertising.c"),"-o",str(exe)],check=True,timeout=45)
    subprocess.run([str(exe)],check=True,timeout=10)
print("PASS: real GATT UUID/permissions, ATT gate/offset/MTU/admission; advertising instance, power/interval, start/stop/restart.")
