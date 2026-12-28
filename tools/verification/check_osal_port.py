"""Build the production HOST OSAL without SDK stubs; not an RTOS concurrency or timing test."""
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
OSAL = ROOT / "components/middleware/osal"
TEST = r"""
#include <assert.h>
#include <stdint.h>
#include <string.h>
#include "app_log.h"
#include "app_status.h"
#include "osal_api.h"

_Static_assert(APP_OK == 0 && APP_FAIL == -1 && APP_ERR_TIMEOUT == 0x107, "public ABI");
int main(void) {
    int count = 0;
    APP_LOGI("test", "%d", ++count);
    APP_LOG_BUFFER_HEX_INFO("test", (const void *)(uintptr_t)++count, ++count);
    assert(count == 0 && strcmp(app_status_name(APP_ERR_TIMEOUT),"ESP_ERR_TIMEOUT") == 0);
    assert(strcmp(app_status_name(54321),"UNKNOWN ERROR") == 0);
    uint32_t in = 41, out = 0xfeed;
    uint8_t bytes[2 * sizeof(in)];
    osal_queue_storage_t slot;
    assert(!osal_queue_create_static(0, sizeof(in), bytes, &slot));
    assert(!osal_queue_create_static(SIZE_MAX, 2, bytes, &slot));
    osal_queue_handle_t q = osal_queue_create_static(2, sizeof(in), bytes, &slot);
    assert(q && !osal_queue_receive(q, &out, 0) && out == 0xfeed);
    assert(osal_queue_send(q, &in, 0)); ++in;
    assert(osal_queue_send(q, &in, 0)); ++in;
    assert(!osal_queue_send(q, &in, 0));
    assert(osal_queue_receive(q, &out, 0) && out == 41);
    assert(osal_queue_send(q, &in, 0));
    assert(osal_queue_receive(q, &out, 0) && out == 42);
    assert(osal_queue_receive(q, &out, 0) && out == 43);
    assert(!osal_queue_receive(q, &out, 0));
    osal_queue_delete(q);
    assert(osal_queue_create_static(2, sizeof(in), bytes, &slot) == q);
    assert(!osal_queue_receive(q, &out, 0));
    osal_semaphore_storage_t wake;
    osal_semaphore_handle_t sem = osal_binary_semaphore_create_static(&wake);
    assert(sem && !osal_semaphore_take(sem, 0) && osal_semaphore_give(sem));
    assert(!osal_semaphore_give(sem) && osal_semaphore_take(sem, 0) && !osal_semaphore_take(sem, 0));
    osal_semaphore_delete(sem);
    osal_delay_ticks(osal_ticks_from_ms(37));
    assert(osal_now_ms() == 37 && osal_now_us() == 37000 && osal_ticks_to_ms(osal_tick_count()) == 37);
    return 0;
}
"""
cc = shutil.which("gcc") or shutil.which("clang")
if not cc:
    raise SystemExit("Install a C11 host compiler")
with tempfile.TemporaryDirectory(prefix="od2-osal-") as td:
    temp = Path(td)
    src, exe = temp / "main.c", temp / "port.exe"
    src.write_text(TEST, encoding="utf-8")
    args = [cc, "-std=c11", "-Wall", "-Wextra", "-Werror", "-DCONFIG_APP_LOG_BACKEND_NONE=1",
            "-I", str(OSAL / "include"), "-I", str(ROOT / "components/middleware/logging/include"),
            "-I", str(ROOT / "components/common/contracts/include"), str(src), str(OSAL / "src/osal_freertos.c"),
            str(OSAL / "src/osal_rtos_port.c"), str(ROOT / "components/middleware/logging/src/app_status_name.c"), "-o", str(exe)]
    subprocess.run(args, check=True, timeout=30)
    subprocess.run([str(exe)], check=True, timeout=10)
print("PASS: SDK-free OSAL queue wrap/copy/full/recreate, virtual clock, binary wake, status ABI and no-log side effects.")
