"""Run the production product manifest and static-slot lifecycle on a deterministic fake scheduler."""
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
COMP = ROOT / "components"
SOURCE = r"""
#include <assert.h>
#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include <stdint.h>
#include <string.h>
#include "od2_task_table.h"
#define STUB(name) void name(void *ctx) {(void)ctx;}
STUB(od2_work_pool_fast_run) STUB(od2_work_pool_slow_run) STUB(od2_control_run)
STUB(od2_motor_task_run) STUB(od2_tof_task_run) STUB(od2_usb_task_run)
static unsigned attempts, deletes, wakes;
static bool fail;
static uint32_t now_ms;
int64_t osal_now_us(void){return (int64_t)now_ms*1000;}
static osal_task_config_t saved, configs[OD2_TASK_COUNT];
static osal_task_handle_t current_handle;
void osal_task_suspend(osal_task_handle_t h){assert(!h);}
static void run_to_park(void){saved.entry(saved.parameter);}
static atomic_bool hold_notify;
static atomic_bool blocked, pinned, stop_wait;
static pthread_mutex_t critical=PTHREAD_MUTEX_INITIALIZER;
void osal_critical_enter(osal_critical_t *l){(void)l; assert(!pthread_mutex_lock(&critical));}
void osal_critical_exit(osal_critical_t *l){(void)l; assert(!pthread_mutex_unlock(&critical));}
osal_task_handle_t osal_task_current(void){return current_handle;}
void osal_task_notify_give(osal_task_handle_t h){assert(h);++wakes;if(atomic_load(&hold_notify)){atomic_store(&pinned,true);while(atomic_load(&hold_notify))sched_yield();}}
bool osal_task_is_suspended(osal_task_handle_t h){assert(h);return true;}
void osal_delay_ticks(osal_ticks_t t){assert(t==1);atomic_store(&stop_wait,true);sched_yield();}
void osal_task_delete(osal_task_handle_t h){assert(h && !atomic_load(&blocked));++deletes;}
uint32_t osal_task_stack_high_water_mark(osal_task_handle_t h){
    assert(h);if(atomic_load(&blocked)){atomic_store(&pinned,true);while(atomic_load(&blocked))sched_yield();} return 733;
}
osal_task_handle_t osal_task_create_static(const osal_task_config_t *cfg){
    ++attempts;
    assert(cfg && cfg->name && cfg->entry && cfg->parameter);
    bool found=false;
    for(unsigned i=0;i<OD2_TASK_COUNT;i++){
        const osal_worker_t *r=&od2_task_table[i].worker;
        if(cfg->parameter!=r)continue;
        assert(cfg->entry!=r->entry); /* one OSAL trampoline ACKs the real owner return */
        assert(!strcmp(cfg->name,r->name) && cfg->priority==r->priority && cfg->stack_size_bytes==r->stack_bytes);
        assert(cfg->stack_buffer==r->stack && cfg->task_storage==&r->state->storage);configs[i]=*cfg;found=true;
    }
    assert(found);
    saved=*cfg;return fail ? NULL : cfg->task_storage;
}
static void *read_diag(void *row){assert(osal_worker_stack_free(row)==733);return NULL;}
static void *notify_row(void *row){osal_worker_kick(row);return NULL;}
static void *join_task(void *row){osal_worker_join(row);return NULL;}
static unsigned start_order[32], stop_order[32], start_count, stop_count;
static int reject_start=-1, reject_stop=-1, reject_preflight=-1;
static unsigned row_id(const osal_worker_t *row){
    for(unsigned i=0;i<OD2_TASK_COUNT;i++)if(row==&od2_task_table[i].worker)return i;
    assert(0);return 0;
}
static od2_status_t fixture_start(const osal_worker_t *row){
    unsigned id=row_id(row);start_order[start_count++]=id;
    if((int)id==reject_start)return OD2_ERR_NO_MEM;
    return OD2_OK;
}
static bool fixture_stop(const osal_worker_t *row){
    unsigned id=row_id(row);if((int)id==reject_stop)return false;
    stop_order[stop_count++]=id;configs[id].entry(configs[id].parameter);return true;
}
static bool fixture_can_stop(const osal_worker_t *row){return (int)row_id(row)!=reject_preflight;}
static unsigned close_count;
static void fixture_close_group(od2_task_group_t group){assert(group<OD2_TASK_GROUP_COUNT);++close_count;}
#define OD2_FIXTURE_CLOSE_GROUP(group) fixture_close_group(group)
#define OD2_FIXTURE_START(worker) fixture_start(worker)
#define OD2_FIXTURE_STOP(worker) fixture_stop(worker)
#define OD2_FIXTURE_CAN_STOP(worker) fixture_can_stop(worker)
static void test_manager(void){
    assert(od2_task_table_validate(&od2_tasks));
    od2_task_descriptor_t invalid[OD2_TASK_COUNT];memcpy(invalid,od2_task_table,sizeof invalid);
    od2_task_table_t copy={.rows=invalid,.count=OD2_TASK_COUNT,.state=od2_tasks.state};
    invalid[1].worker.stack=invalid[0].worker.stack;assert(!od2_task_table_validate(&copy));
    invalid[1]=od2_task_table[1];invalid[1].stop_rank=invalid[0].stop_rank;assert(!od2_task_table_validate(&copy));
    invalid[1]=od2_task_table[1];invalid[1].id=invalid[0].id;assert(!od2_task_table_validate(&copy));
    invalid[1]=od2_task_table[1];invalid[1].phase=OD2_TASK_PHASE_USB;assert(!od2_task_table_validate(&copy));
    invalid[1]=od2_task_table[1];invalid[1].worker.name=invalid[0].worker.name;assert(!od2_task_table_validate(&copy));
    assert(!od2_task_table_start_phase(&od2_tasks,OD2_TASK_PHASE_MOTOR)&&start_count==0);
    reject_start=OD2_TASK_FAST;
    assert(!od2_task_table_start_phase(&od2_tasks,OD2_TASK_PHASE_POOLS));
    assert(start_count==2 && start_order[0]==OD2_TASK_FAST && start_order[1]==OD2_TASK_BACKGROUND);
    assert(od2_task_table_start_phase(&od2_tasks,OD2_TASK_PHASE_MOTOR)); /* failed pool does not stop device startup */
    reject_start=-1;assert(od2_task_table_start_phase(&od2_tasks,OD2_TASK_PHASE_POOLS));
    assert(start_count==4 && start_order[3]==OD2_TASK_FAST); /* only failed row retries */
    assert(od2_task_table_start_phase(&od2_tasks,OD2_TASK_PHASE_CONTROL));
    assert(od2_task_table_start_phase(&od2_tasks,OD2_TASK_PHASE_TOF));
    assert(od2_task_table_start_phase(&od2_tasks,OD2_TASK_PHASE_USB));
    assert(start_count==7);
    const uint32_t expected_faults=(1U<<OD2_TASK_FAST)|(1U<<OD2_TASK_MOTOR)|(1U<<OD2_TASK_CONTROL)|(1U<<OD2_TASK_TOF);
    assert(od2_task_table_check_health(&od2_tasks,now_ms+3001)==expected_faults);
    assert(od2_task_table_check_health(&od2_tasks,now_ms+4000)==0);
    assert(!od2_task_table_stop_group(&od2_tasks,OD2_TASK_GROUP_BACKGROUND)&&stop_count==0);
    current_handle=&od2_task_table[OD2_TASK_CONTROL].worker.state->storage;
    assert(!od2_task_table_stop_group(&od2_tasks,OD2_TASK_GROUP_APPLICATION)&&stop_count==0);
    current_handle=&od2_task_table[OD2_TASK_BACKGROUND].worker.state->storage;
    assert(!od2_task_table_stop_group(&od2_tasks,OD2_TASK_GROUP_APPLICATION)&&stop_count==0);current_handle=NULL;
    assert(close_count==0);
    reject_stop=OD2_TASK_CONTROL;
    assert(!od2_task_table_stop_group(&od2_tasks,OD2_TASK_GROUP_APPLICATION));
    assert(close_count==1 && stop_count==1 && stop_order[0]==OD2_TASK_USB && osal_worker_running(&od2_task_table[OD2_TASK_TOF].worker));
    reject_stop=-1;assert(od2_task_table_stop_group(&od2_tasks,OD2_TASK_GROUP_APPLICATION));
    assert(close_count==2 && stop_count==4 && stop_order[1]==OD2_TASK_CONTROL && stop_order[2]==OD2_TASK_TOF && stop_order[3]==OD2_TASK_MOTOR);
    reject_preflight=OD2_TASK_FAST;
    assert(!od2_task_table_stop_group(&od2_tasks,OD2_TASK_GROUP_BACKGROUND)&&stop_count==4);
    reject_preflight=-1;assert(od2_task_table_stop_group(&od2_tasks,OD2_TASK_GROUP_BACKGROUND));
    assert(close_count==3 && stop_count==6 && stop_order[4]==OD2_TASK_BACKGROUND && stop_order[5]==OD2_TASK_FAST);
    assert(!od2_tasks.state->attempted_phases);
    assert(!od2_task_table_start_phase(&od2_tasks,OD2_TASK_PHASE_USB));
    assert(od2_task_table_start_phase(&od2_tasks,OD2_TASK_PHASE_POOLS));
    assert(od2_task_table_stop_group(&od2_tasks,OD2_TASK_GROUP_BACKGROUND));
}
int main(void){
    struct expect {const char *name;unsigned prio,bytes,period,timeout;osal_task_entry_t entry;};
    const struct expect expected[]={
        [OD2_TASK_FAST]={"od2_fast",5,8192,5,3000,od2_work_pool_fast_run},
        [OD2_TASK_BACKGROUND]={"od2_bg",3,8192,10,0,od2_work_pool_slow_run},
        [OD2_TASK_CONTROL]={"od2_control",6,6144,10,3000,od2_control_run},
        [OD2_TASK_MOTOR]={"m0603_link",7,4096,10,3000,od2_motor_task_run},
        [OD2_TASK_TOF]={"tof_service",4,4096,20,3000,od2_tof_task_run},
        [OD2_TASK_USB]={"usb_console",5,4096,100,0,od2_usb_task_run}
    };
    assert(sizeof(expected)/sizeof(*expected)==OD2_TASK_COUNT && OD2_TASK_COUNT==6);
    unsigned total=0;
    for(unsigned i=0;i<OD2_TASK_COUNT;i++){
        const osal_worker_t *r=&od2_task_table[i].worker;
        assert(!strcmp(r->name,expected[i].name) && r->priority==expected[i].prio && r->stack_bytes==expected[i].bytes
               && r->period_ms==expected[i].period && r->heartbeat_timeout_ms==expected[i].timeout
               && r->entry==expected[i].entry && r->stack && r->state);
        assert((uintptr_t)r->stack % OSAL_STACK_ALIGNMENT == 0);
        total+=r->stack_bytes;
        for(unsigned j=0;j<i;j++){
            const osal_worker_t *p=&od2_task_table[j].worker;
            uintptr_t a=(uintptr_t)r->stack,b=(uintptr_t)p->stack;
            assert(r->state!=p->state && (a+r->stack_bytes<=b || b+p->stack_bytes<=a));
        }
        assert(!osal_worker_running(r) && !osal_worker_stack_free(r));osal_worker_kick(r);osal_worker_join(r);
        unsigned prev=attempts;
        assert(!osal_worker_start(r,expected[(i+1)%OD2_TASK_COUNT].entry) && attempts==prev);
        fail=true;assert(!osal_worker_start(r,r->entry));assert(!osal_worker_running(r));fail=false;
        assert(osal_worker_start(r,r->entry) && osal_worker_start(r,r->entry) && attempts==prev+2);
        assert(osal_worker_stack_free(r)==733);osal_worker_kick(r);run_to_park();
        osal_worker_join(r);assert(!osal_worker_running(r));osal_worker_join(r);
        assert(osal_worker_start(r,r->entry));run_to_park();osal_worker_join(r);
    }
    assert(total==34816 && wakes==6 && deletes==12);
    const osal_worker_t *r=&od2_task_table[OD2_TASK_TOF].worker; assert(osal_worker_start(r,r->entry));run_to_park();
    atomic_store(&blocked,true);pthread_t d,j;
    assert(!pthread_create(&d,NULL,read_diag,(void*)r));while(!atomic_load(&pinned))sched_yield();
    assert(!pthread_create(&j,NULL,join_task,(void*)r));while(!atomic_load(&stop_wait))sched_yield();
    assert(!osal_worker_start(r,r->entry) && !osal_worker_running(r));osal_worker_kick(r);
    assert(wakes==6 && deletes==12);atomic_store(&blocked,false);
    assert(!pthread_join(d,NULL) && !pthread_join(j,NULL));assert(deletes==13 && !osal_worker_running(r));
    assert(osal_worker_start(r,r->entry));run_to_park();
    atomic_store(&pinned,false);atomic_store(&stop_wait,false);atomic_store(&hold_notify,true);
    assert(!pthread_create(&d,NULL,notify_row,(void*)r));while(!atomic_load(&pinned))sched_yield();
    assert(!pthread_create(&j,NULL,join_task,(void*)r));while(!atomic_load(&stop_wait))sched_yield();
    assert(!osal_worker_running(r) && wakes==7 && deletes==13);atomic_store(&hold_notify,false);
    assert(!pthread_join(d,NULL) && !pthread_join(j,NULL));assert(deletes==14);
    /* Definitive wrap, startup grace, one-time latch, no-timeout lane, restart. */
    osal_worker_health_t health;
    assert(!osal_worker_check_health(r,100000));
    now_ms=UINT32_MAX-100;assert(osal_worker_start(r,r->entry));
    assert(osal_worker_read_health(r,&health) && health.running && !health.seen && !health.expired);
    assert(!osal_worker_check_health(r,now_ms+3000));
    now_ms+=150;osal_worker_heartbeat(r);
    assert(osal_worker_read_health(r,&health) && health.seen && health.last_heartbeat_ms==now_ms);
    assert(!osal_worker_check_health(r,now_ms-1)); /* observer sampled before latest heartbeat */
    assert(!osal_worker_check_health(r,now_ms+3000));
    assert(osal_worker_check_health(r,now_ms+3001) && !osal_worker_check_health(r,now_ms+4000));
    now_ms+=5000;osal_worker_heartbeat(r);
    assert(osal_worker_read_health(r,&health) && health.expired); /* latch survives recovery */
    run_to_park();osal_worker_join(r);
    assert(osal_worker_start(r,r->entry) && osal_worker_read_health(r,&health) && !health.expired && !health.seen);
    run_to_park();assert(osal_worker_check_health(r,now_ms));osal_worker_join(r);
    const osal_worker_t *slow=&od2_task_table[OD2_TASK_BACKGROUND].worker;
    assert(osal_worker_start(slow,slow->entry));assert(!osal_worker_check_health(slow,now_ms+100000));
    run_to_park();osal_worker_join(slow);
    test_manager();
    return 0;
}
"""
cc = shutil.which("gcc") or shutil.which("clang")
assert cc, "Install a C11 host compiler"
with tempfile.TemporaryDirectory(prefix="od2-task-table-") as folder:
    tmp = Path(folder)
    (tmp / "test.c").write_text(SOURCE + "\n" + (ROOT/"tools/verification/task_owner_fixture.h").read_text(encoding="utf-8"), encoding="utf-8")
    (tmp / "app_log.h").write_text("#pragma once\n#define APP_LOGW(...) ((void)0)\n",encoding="utf-8")
    (tmp / "esp_err.h").write_text("#pragma once\ntypedef int esp_err_t;\n", encoding="utf-8")
    exe = tmp / "test.exe"
    incs = [tmp, ROOT / "main", ROOT / "components/application/tasks/src/core", ROOT / "components/application/tasks/src/io_tasks", *sorted(COMP.rglob("include"))]
    subprocess.run([cc, "-std=c11", "-pthread", "-Wall", "-Werror", *[f"-I{p}" for p in incs],
                    str(tmp / "test.c"), str(ROOT / "components/application/tasks/src/core/od2_task_table.c"),
                    str(COMP / "middleware/osal/src/osal_worker.c"), str(COMP/"application/tasks/src/core/od2_task_manager.c"), "-o", str(exe)], check=True, timeout=40)
    subprocess.run([str(exe)], check=True, timeout=15)

# Compile the *real* ESP-IDF port with the normal-vs-SMP SDK API split and a controllable core handoff.
with tempfile.TemporaryDirectory(prefix="od2-idf-park-") as folder:
    tmp=Path(folder)
    headers={
        "esp_heap_caps.h":"""#pragma once
#include <stddef.h>
typedef struct {size_t total_free_bytes, minimum_free_bytes, largest_free_block;} multi_heap_info_t;
#define MALLOC_CAP_INTERNAL 1
#define MALLOC_CAP_8BIT 2
static inline void heap_caps_get_info(multi_heap_info_t*i,unsigned c){(void)i;(void)c;}
""",
        "esp_timer.h":"#include <stdint.h>\nstatic inline int64_t esp_timer_get_time(void){return 0;}\n",
        "freertos/FreeRTOS.h":"""#pragma once
typedef void *TaskHandle_t;typedef int BaseType_t;
#define portENTER_CRITICAL_SAFE(l) ((void)l)
#define portEXIT_CRITICAL_SAFE(l) ((void)l)
""",
        "freertos/task.h":"""#pragma once
#include "freertos/FreeRTOS.h"
enum {eRunning,eSuspended};
int eTaskGetState(TaskHandle_t h);
static inline unsigned uxTaskGetStackHighWaterMark(TaskHandle_t h){(void)h;return 0;}
#if CONFIG_FREERTOS_SMP
TaskHandle_t xTaskGetCurrentTaskHandleForCore(BaseType_t i);
#endif
""",
        "freertos/idf_additions.h":"""#pragma once
#include "freertos/FreeRTOS.h"
#if !CONFIG_FREERTOS_SMP
TaskHandle_t xTaskGetCurrentTaskHandleForCore(BaseType_t i);
#endif
"""
    }
    for name,body in headers.items():
        h=tmp/name;h.parent.mkdir(exist_ok=True);h.write_text(body,encoding="utf-8")
    (tmp/"core.c").write_text("""
#include <assert.h>
#include "freertos/task.h"
#include "osal_freertos_port.h"
static int obj,other,state,queries;
static const void *curr[2];
int eTaskGetState(TaskHandle_t h){assert(h==&obj);return state;}
TaskHandle_t xTaskGetCurrentTaskHandleForCore(BaseType_t i){assert(i==0 || i==1);++queries;return (void*)curr[i];}
int main(void){
    curr[0]=curr[1]=&other;state=eRunning;
    assert(!osal_freertos_port_task_is_suspended(NULL) && !osal_freertos_port_task_is_suspended(&obj) && !queries);
    state=eSuspended;curr[1]=&obj;assert(!osal_freertos_port_task_is_suspended(&obj) && queries==2);
    curr[0]=&obj;curr[1]=&other;assert(!osal_freertos_port_task_is_suspended(&obj) && queries==3);
    curr[0]=&other;assert(osal_freertos_port_task_is_suspended(&obj) && queries==5);
    return 0;
}
""",encoding="utf-8")
    o=COMP/"middleware/osal"
    for smp in (0,1):
        exe=tmp/f"core-{smp}.exe"
        subprocess.run([cc,"-std=c11","-Wall","-Werror","-DCONFIG_FREERTOS_NUMBER_OF_CORES=2",
                        f"-DCONFIG_FREERTOS_SMP={smp}",f"-I{tmp}",f"-I{o/'include'}",f"-I{o/'src'}",
                        str(tmp/"core.c"),str(o/"src/backends/esp_idf/osal_freertos_port.c"),"-o",str(exe)],check=True,timeout=40)
        subprocess.run([str(exe)],check=True,timeout=10)
print("PASS: six real, distinct manifest rows, 34816 stack bytes, isolated failure/retry, idempotence, "
      "stop/restart, health wrap/latch, stage order, isolated retry, group preflight/dependency order, in-flight readers/notifications and normal/SMP dual-core suspension handoff.")
