'''Real session generation/connection/subscription state; lock mocked, no radio.'''
from pathlib import Path
import shutil,subprocess,tempfile
C=Path(__file__).resolve().parents[2]/'components';N=C/'services/network'
H=r'''
#include <assert.h>
#include "od2_ble_session.h"
int main(void){
 assert(od2_ble_session_connection()==65535&&!od2_ble_session_subscribed());
 uint32_t a=od2_ble_session_advance(7);assert(a&&od2_ble_session_claim_connection(a)==7);
 assert(od2_ble_session_set_subscription(7,true)&&od2_ble_session_subscribed());
 uint32_t b=od2_ble_session_advance(8);assert(b!=a&&!od2_ble_session_subscribed()&&od2_ble_session_claim_connection(a)==65535);
 assert(!od2_ble_session_set_subscription(7,true)&&!od2_ble_session_subscribed());
 assert(od2_ble_session_set_subscription(8,true)&&od2_ble_session_subscribed());
 uint32_t c=od2_ble_session_advance(65535);assert(c!=b&&!od2_ble_session_subscribed());
 assert(od2_ble_session_set_subscription(65535,true)&&!od2_ble_session_subscribed());
 return 0;
}
'''
with tempfile.TemporaryDirectory(prefix='od2-session-') as f:
 t=Path(f);(t/'h.c').write_text(H,encoding='utf8')
 (t/'host').mkdir();(t/'freertos').mkdir()
 (t/'host/ble_hs.h').write_text('#pragma once\n#define BLE_HS_CONN_HANDLE_NONE 65535U\n',encoding='utf8')
 (t/'freertos/FreeRTOS.h').write_text('#pragma once\n#include <assert.h>\ntypedef int portMUX_TYPE;\n#define portMUX_INITIALIZER_UNLOCKED 0\n#define portENTER_CRITICAL(p) do{assert(!*(p));*(p)=1;}while(0)\n#define portEXIT_CRITICAL(p) do{assert(*(p));*(p)=0;}while(0)\n',encoding='utf8')
 cc=shutil.which('gcc') or shutil.which('clang');assert cc
 exe=t/'h.exe'
 subprocess.run([cc,'-std=c11','-Wall','-Wextra','-Werror',f'-I{t}',f'-I{N}',str(t/'h.c'),str(N/'od2_ble_session.c'),'-o',str(exe)],check=True,timeout=40)
 subprocess.run([str(exe)],check=True,timeout=10)
print('PASS: actual BLE session generation, stale subscription rejection and generation-bound connection claim.')
