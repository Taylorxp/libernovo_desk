'''Exercise the real ordered eligibility, Control lease service, reason retention, and shutdown.'''
from pathlib import Path
from state_fixtures import read_fixture_source
import re,shutil,subprocess,tempfile
C=Path(__file__).resolve().parents[2]/'components'
task=read_fixture_source((C/'application/tasks/src/control_task/app_control_task.c'))
core=read_fixture_source((C/'application/core/app_control.c'))
entry=re.search(r'^static void service_maintenance\(.*?^}',task,re.M|re.S).group()
reason=re.search(r'^app_maintenance_reason_t app_control_maintenance_reason\(.*?^}',core,re.M|re.S).group()
close=re.search(r'^void app_control_close_ingress\(.*?^}',task,re.M|re.S).group()
H=r'''
#include <assert.h>
#include <math.h>
#include "app_maintenance.h"
#include "app_exchange.h"
#include "osal_api.h"
static bool settings_,idle,homing,pressure,desk_ok,tray_ok,follow_ok,closed,closing_;
static unsigned desk_reads,tray_reads,follow_reads,close_calls;
static desk_snapshot_t d;
static keyboard_service_snapshot_t k;
static follow_service_status_t f;
static bool app_control_settings_pending(const bool*s){return *s;}
static bool pressure_controls_are_idle(void){return idle;}
static bool keyboard_service_is_homing(void){return homing;}
static bool pressure_guard_maintenance_safe(void){return pressure;}
static bool desk_service_snapshot(desk_snapshot_t*out){++desk_reads;*out=d;return desk_ok;}
static bool keyboard_service_snapshot(keyboard_service_snapshot_t*out){++tray_reads;*out=k;return tray_ok;}
static bool follow_service_get_status(follow_service_status_t*out){++follow_reads;*out=f;return follow_ok;}
static void app_control_maintenance_set(bool active){
    app_maintenance_view_t v=app_maintenance_read();
    if(active && v.phase==APP_MAINTENANCE_REQUESTED) assert(!app_maintenance_granted(v.token));
    closed=active;
}
void app_exchange_open(app_endpoint_t endpoint,bool open){assert(endpoint==APP_ENDPOINT_CONTROL&&!open);++close_calls;}
#include "step.inc"
enum { NOW=2000 };
static void reset(void){
 settings_=false;idle=pressure=desk_ok=tray_ok=follow_ok=true;homing=false;
 d=(desk_snapshot_t){.online=true,.height_valid=true,.sampled_ms=500};
 k=(keyboard_service_snapshot_t){.online=true,.origin_valid=true,.position_valid=true,.idle_mode_verified=true,
     .velocity_sampled_ms=1500,.position_sampled_ms=1500,.velocity_rpm=0.01f};
 f=(follow_service_status_t){0};desk_reads=tray_reads=follow_reads=0;
}
#define CHECK(change,cause,desks,trays,follows) do{reset();change;assert(app_control_maintenance_reason(NOW)==APP_MAINT_REASON_##cause);assert(desk_reads==desks&&tray_reads==trays&&follow_reads==follows);}while(0)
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
 reset();assert(app_control_maintenance_reason(NOW)==APP_MAINT_REASON_NONE);
 d.sampled_ms=UINT32_MAX-500; k.velocity_sampled_ms=UINT32_MAX-100; k.position_sampled_ms=UINT32_MAX-200;
 assert(app_control_maintenance_reason(100)==APP_MAINT_REASON_NONE); /* native unsigned elapsed */
}
int main(void){
 check_reasons();reset();
 uint32_t token=app_maintenance_request();assert(token);
 idle=false;service_maintenance(NOW);assert(!closed&&!app_maintenance_granted(token));
 app_maintenance_view_t v=app_maintenance_read();
 assert(v.phase==APP_MAINTENANCE_DENIED&&v.last_outcome==APP_MAINTENANCE_DENIED&&v.reason==APP_MAINT_REASON_CONTROL_BUSY);
 app_maintenance_release(token);
 v=app_maintenance_read();assert(v.phase==APP_MAINTENANCE_IDLE&&v.reason==APP_MAINT_REASON_CONTROL_BUSY);
 const uint32_t previous=token;
 reset();token=app_maintenance_request();assert(token&&token!=previous&&!closed);
 v=app_maintenance_read();assert(v.last_outcome==APP_MAINTENANCE_IDLE&&v.reason==APP_MAINT_REASON_NONE);
 assert(!app_maintenance_decide_reason(previous,APP_MAINT_REASON_SHUTDOWN));
 service_maintenance(NOW);assert(closed&&app_maintenance_granted(token));
 app_maintenance_revoke_reason(previous,APP_MAINT_REASON_SHUTDOWN);
 assert(app_maintenance_granted(token));
 k.velocity_sampled_ms=1499;service_maintenance(NOW);assert(closed&&!app_maintenance_granted(token));
 v=app_maintenance_read();assert(v.last_outcome==APP_MAINTENANCE_REVOKED&&v.reason==APP_MAINT_REASON_TRAY_VELOCITY_STALE);
 reset();service_maintenance(NOW);assert(closed&&!app_maintenance_request()); /* revoked, SDK still owns lease */
 app_maintenance_release(token);service_maintenance(NOW);assert(!closed);
 v=app_maintenance_read();assert(v.phase==APP_MAINTENANCE_IDLE&&v.reason==APP_MAINT_REASON_TRAY_VELOCITY_STALE);
 token=app_maintenance_request();app_control_close_ingress();
 v=app_maintenance_read();assert(closing_&&close_calls==1&&v.phase==APP_MAINTENANCE_DENIED&&v.reason==APP_MAINT_REASON_SHUTDOWN);
 app_maintenance_release(token);
 token=app_maintenance_request();service_maintenance(NOW);assert(closed&&app_maintenance_granted(token));
 app_control_close_ingress();v=app_maintenance_read();
 assert(v.phase==APP_MAINTENANCE_REVOKED&&v.reason==APP_MAINT_REASON_SHUTDOWN&&close_calls==2);
 app_maintenance_release(token);service_maintenance(NOW);assert(!closed);
 /* Unspecified denial/revocation remains explicit in the typed contract. */
 token=app_maintenance_request();assert(app_maintenance_decide_reason(token,APP_MAINT_REASON_NONE)&&app_maintenance_granted(token));
 app_maintenance_revoke_reason(token,APP_MAINT_REASON_UNSPECIFIED);v=app_maintenance_read();
 assert(v.phase==APP_MAINTENANCE_REVOKED&&v.reason==APP_MAINT_REASON_UNSPECIFIED);
 app_maintenance_release(token);
 return 0;
}
'''
with tempfile.TemporaryDirectory(prefix='od2-maintenance-') as f:
 t=Path(f);(t/'step.inc').write_text(reason+'\n'+entry+'\n'+close,encoding='utf8');(t/'h.c').write_text(H,encoding='utf8')
 cc=shutil.which('gcc') or shutil.which('clang');assert cc
 inc=[t,C/'application/exchange/include',C/'application/governance/include',C/'common/contracts/include',C/'middleware/ipc/include',C/'middleware/osal/include']
 exe=t/'h.exe'
 subprocess.run([cc,'-std=c11','-Wall','-Wextra','-Werror',*[f'-I{x}' for x in inc],str(t/'h.c'),str(C/'application/governance/app_maintenance.c'),str(C/'middleware/osal/src/osal_freertos.c'),'-lm','-o',str(exe)],check=True,timeout=40)
 subprocess.run([str(exe)],check=True,timeout=10)
print('PASS: production ordered maintenance eligibility and short-circuit; typed decision/revoke/shutdown, retained reason, stale tokens, explicit unspecified reason and close-until-release.')
