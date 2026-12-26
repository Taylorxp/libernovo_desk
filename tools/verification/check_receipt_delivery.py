'''Actual Direct association and receipt completion; mocked wireless/Exchange boundary.'''
from pathlib import Path
import re,shutil,subprocess,tempfile
C=Path(__file__).resolve().parents[2]/'components'
source=(C/'application/access/ble/od2_ble_protocol.c').read_text(encoding='utf8')
names=('prune_pending_requests','remember_request','find_pending','forget_request','finish_receipt_tx')
defs=[]
for name in names:
 m=re.search(r'^static[^;\n]*\b'+name+r'\([^;]*?\)\s*\{.*?^}',source,re.M|re.S)
 assert m,name;defs.append(m.group())
H=r'''
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "od2_exchange.h"
typedef enum {OD2_TX_WAIT,OD2_TX_DONE,OD2_TX_FAILED} od2_tx_result_t;
enum {BLE_PENDING_COUNT=OD2_DIRECT_RECEIPT_COUNT,BLE_RECEIPT_RETRY_MS=100U};
typedef struct {bool used;uint32_t token,session;char request_id[65];} pending_request_t;
static pending_request_t pending_[BLE_PENDING_COUNT];
static uint32_t next_request_token_,receipt_retry_ms_;
static bool receipt_retry_pending_;
static struct {uint32_t id;od2_notice_kind_t kind;bool final;} after_receipt_;
static unsigned drops,sends;
void od2_exchange_drop_receipt(uint32_t id){assert(id);++drops;}
bool od2_exchange_finish_receipt(uint32_t id,od2_notice_kind_t k){assert(id&&(k==OD2_NOTICE_RESULT||k==OD2_NOTICE_OUTCOME));++sends;return true;}
#include "step.inc"
int main(void){
 uint32_t a=remember_request("same",1),b=remember_request("same",1);assert(a&&b&&a!=b);
 for(unsigned i=2;i<BLE_PENDING_COUNT;++i)assert(remember_request("q",1));
 assert(!remember_request("overflow",1)&&!drops);
 after_receipt_.id=a;after_receipt_.kind=OD2_NOTICE_RESULT;
 finish_receipt_tx(OD2_TX_FAILED,100);assert(!sends&&find_pending(a)&&receipt_retry_ms_==200);
 after_receipt_.id=a;after_receipt_.kind=OD2_NOTICE_RESULT;finish_receipt_tx(OD2_TX_DONE,200);
 assert(sends==1&&find_pending(a));
 after_receipt_.id=a;after_receipt_.kind=OD2_NOTICE_OUTCOME;after_receipt_.final=true;
 finish_receipt_tx(OD2_TX_DONE,201);assert(sends==2&&!find_pending(a)&&find_pending(b));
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
