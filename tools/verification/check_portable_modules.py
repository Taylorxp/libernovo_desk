"""Verify OD2 portable module sources and public headers with a real host C compiler.

No SDK paths/shims are added; OSAL host types and LOG_NONE are real project
headers. This is syntax/type-dependency coverage, not a host-linked firmware,
FreeRTOS runtime, hardware, or another platform's port.
"""
from argparse import ArgumentParser
from pathlib import Path
import os
import re
import shlex
import shutil
import subprocess
import sys

parser = ArgumentParser(description=__doc__)
parser.add_argument("--root", type=Path, default=Path(__file__).resolve().parents[2])
args = parser.parse_args()
ROOT = args.root.resolve()
CC = shutil.which("gcc") or shutil.which("clang")
if not CC:
    raise SystemExit("Host GCC or Clang required")
# Do not inherit extra headers from a developer's IDF installation.
ENV = os.environ.copy()
for key in ("CPATH", "C_INCLUDE_PATH", "CPLUS_INCLUDE_PATH", "OBJC_INCLUDE_PATH"):
    ENV.pop(key, None)

# Parse the literal component declarations (same constrained CMake structure
# used by the project architecture gate). Never add SDK include directories.
FIELDS = {"SRCS", "SRC_DIRS", "EXCLUDE_SRCS", "INCLUDE_DIRS", "PRIV_INCLUDE_DIRS",
          "REQUIRES", "PRIV_REQUIRES", "EMBED_FILES", "EMBED_TXTFILES",
          "REQUIRED_IDF_TARGETS", "LDFRAGMENTS", "WHOLE_ARCHIVE"}
COMPONENTS = {}
for cmake in sorted((ROOT / "components").rglob("CMakeLists.txt")) + [ROOT / "main/CMakeLists.txt"]:
    body = re.sub(r"#[^\n]*", "", cmake.read_text(encoding="utf-8"))
    match = re.search(r"\bidf_component_register\s*\(([^)]*)\)", body, re.S)
    if not match:
        raise AssertionError(f"Non-literal registration: {cmake}")
    fields, key = {}, None
    for token in shlex.split(match[1]):
        if token in FIELDS:
            key = token
            fields.setdefault(key, [])
        elif key is not None:
            fields[key].append(token)
    name = cmake.parent.name
    assert name not in COMPONENTS, f"Duplicate component {name}"
    COMPONENTS[name] = (cmake.parent, fields)

def includes(name, public=False):
    names, result = set(), []
    def visit(comp, include_private=False):
        if comp not in COMPONENTS or comp in names:
            return
        names.add(comp)
        path, f = COMPONENTS[comp]
        dirs = list(f.get("INCLUDE_DIRS", []))
        deps = list(f.get("REQUIRES", []))
        if include_private:
            dirs += f.get("PRIV_INCLUDE_DIRS", [])
            deps += f.get("PRIV_REQUIRES", [])
        for d in dirs:
            p = (path / d).resolve()
            assert p.is_dir() and p.is_relative_to(ROOT), f"Invalid local include directory {p}"
            result.append(p)
        for dependency in deps:
            visit(dependency)
    visit(name, not public)
    return tuple(dict.fromkeys(result))

# Source spelling checks also cover inactive preprocessor branches. Denying
# dynamic/unknown include directives prevents silently hiding SDK use in macros.
SDK = re.compile(r"^(?:esp(?:_|32)|nvs(?:[_.\/])|freertos/|FreeRTOS\.h$|sdkconfig\.h$|"
                 r"portmacro\.h$|driver/|hal/|soc/|rom/|xtensa/|riscv/|nimble/|host/|"
                 r"syscfg/|mesh/|os/|lwip/|mbedtls/|psa/|bootloader_support|"
                 r"backends/(?:esp_idf|osal_freertos)|osal_freertos_|app_log_backend_esp_idf)", re.I)
SDK_SYMBOL = re.compile(
    r"\b(?:esp_err_t|esp_err_to_name|esp_(?:timer|heap_caps|ota|ble_mesh|read_mac|random|restart|app_get|"
    r"get_free_heap|get_minimum_free_heap)\w*|ESP_(?:ERR_\w+|OK|FAIL|PLATFORM|LOG\w*|ERROR_CHECK\w*)|"
    r"nvs_(?:flash_\w+|open\w*|close|commit|get_\w+|set_\w+|erase_\w+|handle_t)|NVS_READ(?:ONLY|WRITE)|"
    r"(?:x|v|ux|e)Task\w+|(?:x|v|ux)Queue\w+|(?:x|v)Semaphore\w+|"
    r"port(?:ENTER|EXIT)_CRITICAL\w*|pdMS_TO_TICKS|pdTICKS_TO_MS|configASSERT|"
    r"TickType_t|TaskHandle_t|StackType_t|portMUX_TYPE|Static(?:Task|Queue|Semaphore)_t)\b")
PROTECTED = ["components/application", "components/common", "components/hardware/device", "components/drivers", "main"]
roots = [ROOT / x for x in PROTECTED]
all_files = sorted(p for r in roots for p in r.rglob("*") if p.suffix in (".c", ".h") and p.is_file() and "gp2ap04vt_api" not in p.parts)
errors, checked_c, checked_h = [], 0, 0
for path in all_files:
    source = path.read_text(encoding="utf-8").replace("\\\n", "")
    source = re.sub(r"/\*.*?\*/|//[^\n]*", lambda m:"\n" * m[0].count("\n"), source, flags=re.S)
    for m in re.finditer(r'^\s*#\s*(?:include|include_next|import)\s*([^\n]+)', source, re.M):
        inc = re.match(r'["<]([^">]+)[">]', m[1].strip())
        if not inc or SDK.match(inc[1]):
            errors.append(f"{path.relative_to(ROOT).as_posix()}: forbidden SDK or dynamic include: {m[1]}")
    # Wire members named esp_error are intentional, not SDK operations.
    code = re.sub(r'"(?:\\.|[^"\\])*"|\'(?:\\.|[^\'\\])*\'', "", source)
    # Include tokens can also be strings, so spelling checks above remain separate.
    for token in sorted(set(SDK_SYMBOL.findall(code))):
        errors.append(f"{path.relative_to(ROOT)}: direct SDK symbol {token}")
tof = re.search(r"\bset\s*\(CONFIG_APP_TOF_SENSOR_COUNT\s+([123])\s*\)",
                (ROOT / "features.cmake").read_text(encoding="utf-8"))
assert tof, "Read configured TOF sensor count from features.cmake"
base = [CC, "-std=gnu11", "-fsyntax-only", "-Werror=implicit-function-declaration",
        "-Werror=implicit-int", "-Werror=incompatible-pointer-types", "-DCONFIG_OSAL_BACKEND_HOST=1",
        "-DCONFIG_APP_LOG_BACKEND_NONE=1"]
def compile_file(owner, path, mesh, header=False):
    options = [i for p in includes(owner, header) for i in ("-I", str(p))]
    # Test both feature branches; TOF configuration is the product value.
    command = base + [f"-DCONFIG_APP_ENABLE_BLE_MESH={mesh}", f"-DCONFIG_APP_TOF_SENSOR_COUNT={tof[1]}"] + options
    if header:
        command += ["-x", "c", "-"]
        result = subprocess.run(command, input=f'#include "{path.name}"\n', text=True, capture_output=True,
                                cwd=ROOT, env=ENV, timeout=45)
    else:
        result = subprocess.run(command + [str(path)], text=True, capture_output=True,
                                cwd=ROOT, env=ENV, timeout=45)
    if result.returncode:
        diagnostic = next((x.strip() for x in result.stderr.splitlines()
                           if "error:" in x or "fatal error:" in x), result.stderr[:320])
        errors.append(f"{path.relative_to(ROOT)}: Mesh={mesh}: {diagnostic}")

for name, (directory, fields) in sorted(COMPONENTS.items()):
    if not any(directory.is_relative_to(r) for r in roots):
        continue
    for kind in ("REQUIRES", "PRIV_REQUIRES"):
        for dep in fields.get(kind, []):
            if dep not in COMPONENTS:
                errors.append(f"{directory.relative_to(ROOT)}: non-project dependency in {kind}: {dep}")
    for p in sorted(directory.rglob("*.c")):
        for feature in (0, 1):
            compile_file(name, p, feature)
            checked_c += 1
    for inc in fields.get("INCLUDE_DIRS", []):
        for h in sorted((directory / inc).rglob("*.h")):
            for feature in (0, 1):
                compile_file(name, h, feature, header=True)
                checked_h += 1
if errors:
    print("\n".join(errors), file=sys.stderr)
    raise SystemExit(f"FAIL: {len(errors)} portability issues; {checked_c} source, {checked_h} header variants checked")
print(f"PASS: SDK-free host syntax, {checked_c} source and {checked_h} isolated public-header variants "
      "(Mesh OFF/ON); direct includes checked even in inactive branches. No platform linking/hardware test.")
