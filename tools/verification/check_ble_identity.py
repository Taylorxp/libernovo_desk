"""Verify consolidated identity constants against actual pre-consolidation wire encoder."""
from pathlib import Path
from state_fixtures import read_fixture_source
import re
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / "components/application/access/ble/ble_direct_protocol.c"
CURRENT = read_fixture_source(SOURCE)
PREVIOUS = subprocess.check_output(
    ["git", "-c", f"safe.directory={ROOT.as_posix()}", "-C", str(ROOT), "show",
     "d093cbf:components/application/access/ble/ble_direct_protocol.c"], encoding="utf-8"
)


def actual(source, name):
    match = re.search(r"^(?:static\s+)?(?:bool|app_status_t)\s+" + name + r"\s*\([^;{}]*\)\s*\{.*?^}",
                      source, re.M | re.S)
    assert match, name
    return match.group()


types = []
for name in ("protobuf_writer", "protobuf_field"):
    match = re.search(r"^typedef struct " + name + r" \{.*?^} " + name + r"_t;", CURRENT, re.M | re.S)
    assert match
    types.append(match.group())
helpers = []
for name in ("write_varint", "write_field_bytes", "write_capability"):
    before, after = actual(PREVIOUS, name), actual(CURRENT, name)
    assert before == after
    helpers.append(after)
reference = actual(PREVIOUS, "ble_direct_protocol_encode_identity").replace(
    "ble_direct_protocol_encode_identity(", "reference_encode(", 1
)
candidate = actual(CURRENT, "ble_direct_protocol_encode_identity")
# Extract actual device-ID output statement from both revisions, not a duplicate formula.
def id_statement(source):
    found = re.search(r"\(void\)snprintf\(\s*device_id_, sizeof\(device_id_\),.*?\);", source, re.S)
    assert found
    return found.group()


pre = r"""
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "app_status.h"
#include "desk_ble_identity.h"
#include "desk_ble_frame.h"
#include "platform.h"
enum { BLE_MESSAGE_LIMIT = 8192U };
static char device_id_[65], boot_id_[17]="1234abcd1234abcd";
static bool available_;
bool platform_fw_identity(platform_fw_identity_t *out) {
    out->version_str = "v1.0.1-fixture";
    return available_;
}
"""
post = r"""
static void compare_ids(void) {
    for (unsigned x=0; x<256; ++x) {
        uint8_t mac[6] = {(uint8_t)x,0,1,0xff,0x12,0xe5};
        char reference[65];
        old_device_id(mac);
        strcpy(reference,device_id_);
        new_device_id(mac);
        assert(strcmp(reference,device_id_)==0);
        if(x==0xab) assert(strcmp(device_id_,"liber_od2_AB0001FF12E5")==0);
    }
}
int main(void) {
    compare_ids();
    uint8_t a[512], b[512];
    for (unsigned ready=0; ready<2; ready++) {
        available_=ready!=0;
        for (size_t capacity=0; capacity<=sizeof(a); ++capacity) {
            memset(a,0xa5,sizeof(a));memset(b,0xa5,sizeof(b));
            size_t la=123, lb=123;
            app_status_t x=reference_encode(a,capacity,&la);
            app_status_t y=ble_direct_protocol_encode_identity(b,capacity,&lb);
            assert(x==y && la==lb && memcmp(a,b,sizeof(a))==0);
            if(capacity==sizeof(a)) assert(y==APP_OK && lb>0 && lb<sizeof(b));
        }
    }
    assert(ble_direct_protocol_encode_identity(NULL,512,NULL)==APP_ERR_INVALID_ARG);
    return 0;
}
"""
code = "\n".join([pre, *types, *helpers, reference, candidate,
                  "static void old_device_id(const uint8_t *mac) {" + id_statement(PREVIOUS) + "}",
                  "static void new_device_id(const uint8_t *mac) {" + id_statement(CURRENT) + "}", post])
cc = shutil.which("gcc") or shutil.which("clang")
assert cc, "C11 host compiler required"
with tempfile.TemporaryDirectory(prefix="identity-contract-") as folder:
    folder = Path(folder)
    (folder / "identity.c").write_text(code, encoding="utf-8")
    includes = ["components/common/contracts/include", "components/middleware/desk_ble_protocol/include",
                "components/middleware/platform/include"]
    exe = folder / "identity.exe"
    subprocess.run([cc, "-std=c11", "-Wall", "-Wextra", "-Werror",
                    *[f"-I{ROOT / directory}" for directory in includes],
                    str(folder / "identity.c"), "-o", str(exe)], check=True, timeout=45)
    subprocess.run([str(exe)], check=True, timeout=15)
print("PASS: 256 real device-ID format cases; 1026 real identity encoder capacities, byte output, result and length identical to d093cbf.")
