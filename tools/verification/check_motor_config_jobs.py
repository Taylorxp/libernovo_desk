'''Production M0603 store slot: snapshot immutable, SDK outside locks, actual completion.'''
from pathlib import Path
import shutil,subprocess,tempfile
C=Path(__file__).resolve().parents[2]/'components'
H=r'''
#include <assert.h>
#include "m0603_config_jobs.h"
#include "osal_api.h"
static unsigned lock,wakes,writes;
static od2_status_t status;
static od2_m0603_config_t written;
void osal_critical_enter(osal_critical_t *p){(void)p;assert(!lock);lock=1;}
void osal_critical_exit(osal_critical_t *p){(void)p;assert(lock);lock=0;}
void wake(void){assert(!lock);++wakes;}
od2_status_t od2_m0603_config_save(const od2_m0603_config_t *s){
 assert(!lock);++writes;written=*s;assert(!m0603_config_jobs_submit(s));return status;
}
int main(void){
 od2_m0603_config_t cfg={.assist_min_um=10};od2_status_t actual;
 assert(!m0603_config_jobs_submit(&cfg));assert(!m0603_config_jobs_start(NULL));
 assert(m0603_config_jobs_start(wake)&&!m0603_config_jobs_start(wake));
 assert(m0603_config_jobs_submit(&cfg)&&!m0603_config_jobs_submit(&cfg)&&wakes==1&&!writes);
 cfg.assist_min_um=99;assert(!m0603_config_jobs_take(&actual));
 m0603_config_jobs_step(5);assert(writes==1&&written.assist_min_um==10);
 assert(!m0603_config_jobs_submit(&cfg)&&m0603_config_jobs_take(&actual)&&actual==OD2_OK);
 status=OD2_FAIL;assert(m0603_config_jobs_submit(&cfg));m0603_config_jobs_step(6);
 assert(writes==2&&written.assist_min_um==99&&m0603_config_jobs_take(&actual)&&actual==OD2_FAIL);
 assert(m0603_config_jobs_submit(&cfg));m0603_config_jobs_stop();m0603_config_jobs_step(7);
 assert(writes==2&&!m0603_config_jobs_take(&actual)&&!m0603_config_jobs_submit(&cfg));
 assert(m0603_config_jobs_start(wake));m0603_config_jobs_stop();return 0;
}
'''
with tempfile.TemporaryDirectory(prefix='od2-motor-store-') as f:
 t=Path(f);(t/'h.c').write_text(H,encoding='utf8')
 cc=shutil.which('gcc') or shutil.which('clang');assert cc
 exe=t/'h.exe';inc=[C/'drivers/m0603',C/'drivers/m0603/include',C/'common/contracts/include',C/'middleware/osal/include']
 subprocess.run([cc,'-std=c11','-Wall','-Wextra','-Werror',*[f'-I{x}' for x in inc],str(t/'h.c'),str(C/'drivers/m0603/m0603_config_jobs.c'),'-o',str(exe)],check=True,timeout=40)
 subprocess.run([str(exe)],check=True,timeout=10)
print('PASS: real motor configuration snapshot, one bounded slow job, SDK outside lock, failure response and administrative stop/restart.')
