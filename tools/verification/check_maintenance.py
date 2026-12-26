'''Exercise the real Control task maintenance exchange with deterministic device eligibility.'''
from pathlib import Path
import re,shutil,subprocess,tempfile
C=Path(__file__).resolve().parents[2]/'components'
task=(C/'application/tasks/src/control_task/od2_control_task.c').read_text(encoding='utf8')
entry=re.search(r'^static void service_maintenance\(.*?^}',task,re.M|re.S).group()
H=r'''
#include <assert.h>
#include "od2_maintenance.h"
#include "osal_api.h"
static bool safe,closed;
static unsigned samples;
static bool od2_control_maintenance_safe(uint32_t now){assert(now);++samples;return safe;}
static void od2_control_maintenance_set(bool active){
    od2_maintenance_view_t v=od2_maintenance_read();
    if(active && v.phase==OD2_MAINTENANCE_REQUESTED) assert(!od2_maintenance_granted(v.token));
    closed=active;
}
#include "step.inc"
int main(void){
 uint32_t token=od2_maintenance_request();assert(token);
 service_maintenance(1);assert(!closed&&!od2_maintenance_granted(token));
 od2_maintenance_release(token);
 safe=true;token=od2_maintenance_request();assert(token&&!closed);
 service_maintenance(2);assert(closed&&od2_maintenance_granted(token));
 safe=false;service_maintenance(3);assert(closed&&!od2_maintenance_granted(token));
 service_maintenance(4);assert(closed&&!od2_maintenance_request()); /* revoked, SDK still owns lease */
 od2_maintenance_release(token);service_maintenance(5);assert(!closed);
 safe=true;token=od2_maintenance_request();service_maintenance(6);assert(closed&&od2_maintenance_granted(token));
 od2_maintenance_release(token);service_maintenance(7);assert(!closed&&samples==4);
 return 0;
}
'''
with tempfile.TemporaryDirectory(prefix='od2-maintenance-') as f:
 t=Path(f);(t/'step.inc').write_text(entry,encoding='utf8');(t/'h.c').write_text(H,encoding='utf8')
 cc=shutil.which('gcc') or shutil.which('clang');assert cc
 inc=[t,C/'application/exchange/include',C/'middleware/ipc/include',C/'middleware/osal/include']
 exe=t/'h.exe'
 subprocess.run([cc,'-std=c11','-Wall','-Wextra','-Werror',*[f'-I{x}' for x in inc],str(t/'h.c'),str(C/'application/exchange/od2_maintenance.c'),str(C/'middleware/osal/src/osal_freertos.c'),'-o',str(exe)],check=True,timeout=40)
 subprocess.run([str(exe)],check=True,timeout=10)
print('PASS: actual Control service grants after gate closes, revocation remains closed until SDK owner releases, stale token rejected.')
