'''Actual Direct association and receipt completion; mocked wireless/Exchange boundary.'''
from pathlib import Path
from state_fixtures import read_fixture_source
import re,shutil,subprocess,tempfile
C=Path(__file__).resolve().parents[2]/'components'
source=read_fixture_source((C/'application/access/ble/ble_direct_protocol.c'))
names=('prune_pending_requests','remember_request','find_pending','forget_request','finish_receipt_tx')
defs=[]
for name in names:
 m=re.search(r'^static[^;\n]*\b'+name+r'\([^;]*?\)\s*\{.*?^}',source,re.M|re.S)
 assert m,name;defs.append(m.group())
H=r'''
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "app_exchange.h"
typedef enum {APP_TX_WAIT,APP_TX_DONE,APP_TX_FAILED} app_tx_result_t;
enum {BLE_PENDING_COUNT=APP_DIRECT_RECEIPT_COUNT,BLE_RECEIPT_RETRY_MS=100U};
typedef struct {bool used;uint32_t token,session,trace_id;char request_id[65];} pending_request_t;
static pending_request_t pending_[BLE_PENDING_COUNT];
static uint32_t next_request_token_,receipt_retry_ms_;
static bool receipt_retry_pending_;
static struct {uint32_t id,trace_id;app_notice_kind_t kind;bool final;} after_receipt_;
static unsigned drops,sends;
bool app_exchange_drop_receipt(uint32_t id,uint32_t trace){assert(id&&trace);++drops;return true;}
bool app_exchange_finish_receipt(uint32_t id,uint32_t trace,app_notice_kind_t k){assert(id&&trace&&(k==APP_NOTICE_RESULT||k==APP_NOTICE_OUTCOME));++sends;return true;}
#include "step.inc"
int main(void){
 uint32_t a=remember_request("same",1),b=remember_request("same",1);assert(a&&b&&a!=b);
 next_request_token_=UINT32_MAX;
 for(unsigned i=2;i<BLE_PENDING_COUNT;++i){uint32_t token=remember_request("q",1);assert(token&&token!=a&&token!=b);}
 for(unsigned i=0;i<BLE_PENDING_COUNT;++i)pending_[i].trace_id=pending_[i].token+100U;
 assert(!remember_request("overflow",1)&&!drops);
 after_receipt_.id=a;after_receipt_.trace_id=a+100U;after_receipt_.kind=APP_NOTICE_RESULT;
 finish_receipt_tx(APP_TX_FAILED,100);assert(!sends&&find_pending(a)&&receipt_retry_ms_==200);
 after_receipt_.id=a;after_receipt_.trace_id=a+100U;after_receipt_.kind=APP_NOTICE_RESULT;finish_receipt_tx(APP_TX_DONE,200);
 assert(sends==1&&find_pending(a));
 after_receipt_.id=a;after_receipt_.trace_id=a+100U;after_receipt_.kind=APP_NOTICE_OUTCOME;after_receipt_.final=true;
 finish_receipt_tx(APP_TX_DONE,201);assert(sends==2&&!find_pending(a)&&find_pending(b));
 assert(remember_request("new",2));assert(!find_pending(b)&&drops==BLE_PENDING_COUNT-1);
 return 0;
}
'''
with tempfile.TemporaryDirectory(prefix='od2-receipt-') as f:
 t=Path(f);(t/'step.inc').write_text('\n'.join(defs),encoding='utf8');(t/'h.c').write_text(H,encoding='utf8')
 cc=shutil.which('gcc') or shutil.which('clang');assert cc
 exe=t/'h.exe';inc=[t,C/'common/contracts/include',C/'application/exchange/include']
 subprocess.run([cc,'-std=c11','-Wall','-Wextra','-Werror',*[f'-I{x}' for x in inc],str(t/'h.c'),'-o',str(exe)],check=True,timeout=40)
 subprocess.run([str(exe)],check=True,timeout=10)
print('PASS: production receipt correlation, no active overwrite, failed TX retains, success settles, stale session drops.')
