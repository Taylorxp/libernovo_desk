'''Exercise the real ordered eligibility, Control lease service, reason retention, and shutdown.'''
from pathlib import Path
import re,shutil,subprocess,tempfile
C=Path(__file__).resolve().parents[2]/'components'
task=(C/'application/tasks/src/control_task/od2_control_task.c').read_text(encoding='utf8')
core=(C/'application/core/od2_control.c').read_text(encoding='utf8')
entry=re.search(r'^static void service_maintenance\(.*?^}',task,re.M|re.S).group()
reason=re.search(r'^od2_maintenance_reason_t od2_control_maintenance_reason\(.*?^}',core,re.M|re.S).group()
close=re.search(r'^void od2_control_close_ingress\(.*?^}',task,re.M|re.S).group()
H=r'''
#include <assert.h>
#include <math.h>
#include "od2_maintenance.h"
#include "od2_exchange.h"
#include "osal_api.h"
static bool settings_,idle,homing,pressure,desk_ok,tray_ok,follow_ok,closed,closing_;
static unsigned desk_reads,tray_reads,follow_reads,close_calls;
static od2_desk_snapshot_t d;
static od2_keyboard_snapshot_t k;
static od2_follow_status_t f;
static bool od2_control_settings_pending(const bool*s){return *s;}
static bool pressure_controls_are_idle(void){return idle;}
static bool od2_keyboard_is_homing(void){return homing;}
static bool od2_pressure_guard_maintenance_safe(void){return pressure;}
static bool od2_desk_service_snapshot(od2_desk_snapshot_t*out){++desk_reads;*out=d;return desk_ok;}
static bool od2_keyboard_snapshot(od2_keyboard_snapshot_t*out){++tray_reads;*out=k;return tray_ok;}
static bool od2_follow_service_get_status(od2_follow_status_t*out){++follow_reads;*out=f;return follow_ok;}
static void od2_control_maintenance_set(bool active){
    od2_maintenance_view_t v=od2_maintenance_read();
    if(active && v.phase==OD2_MAINTENANCE_REQUESTED) assert(!od2_maintenance_granted(v.token));
    closed=active;
}
void od2_exchange_open(od2_endpoint_t endpoint,bool open){assert(endpoint==OD2_ENDPOINT_CONTROL&&!open);++close_calls;}
#include "step.inc"
enum { NOW=2000 };
static void reset(void){
 settings_=false;idle=pressure=desk_ok=tray_ok=follow_ok=true;homing=false;
 d=(od2_desk_snapshot_t){.online=true,.height_valid=true,.sampled_ms=500};
 k=(od2_keyboard_snapshot_t){.online=true,.origin_valid=true,.position_valid=true,.idle_mode_verified=true,
     .velocity_sampled_ms=1500,.position_sampled_ms=1500,.velocity_rpm=0.01f};
 f=(od2_follow_status_t){0};desk_reads=tray_reads=follow_reads=0;
}
#define CHECK(change,cause,desks,trays,follows) do{reset();change;assert(od2_control_maintenance_reason(NOW)==OD2_MAINT_REASON_##cause);assert(desk_reads==desks&&tray_reads==trays&&follow_reads==follows);}while(0)
static void check_reasons(void){
 CHECK(settings_=true;idle=false,PERSISTENCE_PENDING,0,0,0);
 CHECK(idle=false;homing=true,CONTROL_BUSY,0,0,0);
 CHECK(homing=true;pressure=false,TRAY_HOMING,0,0,0);
 CHECK(pressure=false,PRESSURE_GUARD,0,0,0);
 CHECK(desk_ok=false,DESK_SNAPSHOT,1,0,0);
 CHECK(d.online=false,DESK_OFFLINE,1,0,0);
 CHECK(d.height_valid=false,DESK_HEIGHT,1,0,0);
 CHECK(d.moving=true,DESK_MOVING,1,0,0);
 CHECK(d.error_valid=true;d.error_code=1,DESK_FAULT,1,0,0);
 CHECK(d.sampled_ms=499,DESK_STALE,1,0,0);
 CHECK(tray_ok=false,TRAY_SNAPSHOT,1,1,0);
 CHECK(k.online=false,TRAY_OFFLINE,1,1,0);
 CHECK(k.origin_valid=false,TRAY_ORIGIN,1,1,0);
 CHECK(k.position_valid=false,TRAY_POSITION,1,1,0);
 CHECK(k.fault=true,TRAY_FAULT,1,1,0);
 CHECK(k.moving=true,TRAY_MOVING,1,1,0);
 CHECK(k.idle_mode_verified=false,TRAY_IDLE_MODE,1,1,0);
 CHECK(k.velocity_sampled_ms=0,TRAY_VELOCITY_MISSING,1,1,0);
 CHECK(k.velocity_sampled_ms=1499,TRAY_VELOCITY_STALE,1,1,0);
 CHECK(k.position_sampled_ms=0,TRAY_POSITION_MISSING,1,1,0);
 CHECK(k.position_sampled_ms=1499,TRAY_POSITION_STALE,1,1,0);
 CHECK(k.velocity_rpm=NAN,TRAY_NOT_STOPPED,1,1,0);
 CHECK(k.velocity_rpm=-0.011f,TRAY_NOT_STOPPED,1,1,0);
 CHECK(follow_ok=false,FOLLOW_SNAPSHOT,1,1,1);
 CHECK(f.cycle_active=true,FOLLOW_ACTIVE,1,1,1);
 CHECK(d.error_code=1;d.error_valid=false,NONE,1,1,1); /* preserve invalid fault-field semantics */
 reset();assert(od2_control_maintenance_reason(NOW)==OD2_MAINT_REASON_NONE);
 d.sampled_ms=UINT32_MAX-500; k.velocity_sampled_ms=UINT32_MAX-100; k.position_sampled_ms=UINT32_MAX-200;
 assert(od2_control_maintenance_reason(100)==OD2_MAINT_REASON_NONE); /* native unsigned elapsed */
}
int main(void){
 check_reasons();reset();
 uint32_t token=od2_maintenance_request();assert(token);
 idle=false;service_maintenance(NOW);assert(!closed&&!od2_maintenance_granted(token));
 od2_maintenance_view_t v=od2_maintenance_read();
 assert(v.phase==OD2_MAINTENANCE_DENIED&&v.last_outcome==OD2_MAINTENANCE_DENIED&&v.reason==OD2_MAINT_REASON_CONTROL_BUSY);
 od2_maintenance_release(token);
 v=od2_maintenance_read();assert(v.phase==OD2_MAINTENANCE_IDLE&&v.reason==OD2_MAINT_REASON_CONTROL_BUSY);
 const uint32_t previous=token;
 reset();token=od2_maintenance_request();assert(token&&token!=previous&&!closed);
 v=od2_maintenance_read();assert(v.last_outcome==OD2_MAINTENANCE_IDLE&&v.reason==OD2_MAINT_REASON_NONE);
 assert(!od2_maintenance_decide_reason(previous,OD2_MAINT_REASON_SHUTDOWN));
 service_maintenance(NOW);assert(closed&&od2_maintenance_granted(token));
 od2_maintenance_revoke_reason(previous,OD2_MAINT_REASON_SHUTDOWN);
 assert(od2_maintenance_granted(token));
 k.velocity_sampled_ms=1499;service_maintenance(NOW);assert(closed&&!od2_maintenance_granted(token));
 v=od2_maintenance_read();assert(v.last_outcome==OD2_MAINTENANCE_REVOKED&&v.reason==OD2_MAINT_REASON_TRAY_VELOCITY_STALE);
 reset();service_maintenance(NOW);assert(closed&&!od2_maintenance_request()); /* revoked, SDK still owns lease */
 od2_maintenance_release(token);service_maintenance(NOW);assert(!closed);
 v=od2_maintenance_read();assert(v.phase==OD2_MAINTENANCE_IDLE&&v.reason==OD2_MAINT_REASON_TRAY_VELOCITY_STALE);
 token=od2_maintenance_request();od2_control_close_ingress();
 v=od2_maintenance_read();assert(closing_&&close_calls==1&&v.phase==OD2_MAINTENANCE_DENIED&&v.reason==OD2_MAINT_REASON_SHUTDOWN);
 od2_maintenance_release(token);
 token=od2_maintenance_request();service_maintenance(NOW);assert(closed&&od2_maintenance_granted(token));
 od2_control_close_ingress();v=od2_maintenance_read();
 assert(v.phase==OD2_MAINTENANCE_REVOKED&&v.reason==OD2_MAINT_REASON_SHUTDOWN&&close_calls==2);
 od2_maintenance_release(token);service_maintenance(NOW);assert(!closed);
 /* Legacy callers still have the original boolean semantics. */
 token=od2_maintenance_request();assert(od2_maintenance_decide(token,true)&&od2_maintenance_granted(token));
 od2_maintenance_revoke(token);v=od2_maintenance_read();
 assert(v.phase==OD2_MAINTENANCE_REVOKED&&v.reason==OD2_MAINT_REASON_UNSPECIFIED);
 od2_maintenance_release(token);
 return 0;
}
'''
with tempfile.TemporaryDirectory(prefix='od2-maintenance-') as f:
 t=Path(f);(t/'step.inc').write_text(reason+'\n'+entry+'\n'+close,encoding='utf8');(t/'h.c').write_text(H,encoding='utf8')
 cc=shutil.which('gcc') or shutil.which('clang');assert cc
 inc=[t,C/'application/exchange/include',C/'common/contracts/include',C/'middleware/ipc/include',C/'middleware/osal/include']
 exe=t/'h.exe'
 subprocess.run([cc,'-std=c11','-Wall','-Wextra','-Werror',*[f'-I{x}' for x in inc],str(t/'h.c'),str(C/'application/exchange/od2_maintenance.c'),str(C/'middleware/osal/src/osal_freertos.c'),'-lm','-o',str(exe)],check=True,timeout=40)
 subprocess.run([str(exe)],check=True,timeout=10)
print('PASS: production ordered maintenance eligibility and short-circuit; typed decision/revoke/shutdown, retained reason, stale tokens, legacy API and close-until-release.')
