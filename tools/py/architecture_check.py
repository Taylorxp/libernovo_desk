"""Structural checks for OD2's concrete IDF component graph and device-owned wire codecs."""
from pathlib import Path
import re

# key -> dependency layers which cannot call up into the product/control plane
FORBIDDEN = {
    "access": {"core", "domain", "device", "driver", "runtime", "bsp"},
    "core": {"access", "driver", "network", "runtime", "device", "exchange", "preferences", "bsp", "governance"},
    "device": {"access", "core", "network", "runtime", "governance"},
    "domain": {"access", "core", "network", "runtime", "driver", "bsp", "device", "exchange", "preferences", "governance"},
    "network": {"access", "core", "device", "domain", "driver", "preferences", "runtime", "governance"},
    "runtime": {"network", "driver", "bsp"},
    "bsp": {"driver", "device", "core", "domain", "access", "network", "runtime", "preferences", "exchange", "governance"},
    "driver": {"device", "core", "domain", "access", "network", "runtime", "preferences", "exchange", "governance"},
    "middleware": {"core", "domain", "device", "driver", "access", "network", "runtime", "preferences", "exchange", "governance"},
    "exchange": {"core", "domain", "device", "driver", "access", "network", "runtime", "preferences", "governance"},
    "governance": {"core", "domain", "device", "driver", "access", "network", "runtime", "preferences", "bsp"},
    "preferences": {"core", "domain", "device", "driver", "access", "network", "runtime", "governance"},
}
GROUPS = {"application", "bsp", "common", "drivers", "hardware", "middleware", "services", "third_party"}
APPLICATION = {"access", "core", "domain_services", "exchange", "governance", "preferences", "tasks"}
PRIVATE = {"m0603b223_proto.h": "m0603", "m0603_calibration.h": "m0603",
           "jcb35n_proto.h": "jcb35n", "gp2ap04vt_logic.h": "gp2ap04vt",
           "gp2ap04vt_api.h": "gp2ap04vt", "gp2ap04vt_firmware.h": "gp2ap04vt",
           "ble_mesh_protocol.h": "access", "desk_ble_wire.h": "desk_ble_protocol"}
FORBIDDEN["common"] = set(FORBIDDEN) | {"third_party"}
ROLES = {"bsp": "bsp", "common": "common", "drivers": "driver", "hardware": "device",
         "middleware": "middleware", "services": "network", "third_party": "third_party",
         "tasks": "runtime", "domain_services": "domain"}


def portable_source(name):
    return name in {"access", "core", "domain_services", "exchange", "governance", "preferences", "tasks", "contracts", "device", "main", "m0603", "gp2ap04vt", "jcb35n", "gn1650"}

# Allow the C library (including the existing POSIX strings.h console ABI) and local interfaces,
# rather than guessing SDK header prefixes. Conditional SDK includes are still product dependencies.
C_LIBRARY = {
    "assert.h", "complex.h", "ctype.h", "errno.h", "fenv.h", "float.h", "inttypes.h",
    "iso646.h", "limits.h", "locale.h", "math.h", "setjmp.h", "signal.h", "stdalign.h",
    "stdarg.h", "stdatomic.h", "stdbool.h", "stddef.h", "stdint.h", "stdio.h", "stdlib.h",
    "stdnoreturn.h", "string.h", "strings.h", "tgmath.h", "threads.h", "time.h", "uchar.h",
    "wchar.h", "wctype.h",
}


def architecture_violations(root: Path, paths: list[Path]) -> list[str]:
    """Check the active registry, direction of declared dependencies and actual public/private includes."""
    registry = root / "cmake/app_component_paths.cmake"
    root_cmake = (root / "CMakeLists.txt").read_text(encoding="utf-8")
    if not registry.is_file() or "cmake/app_component_paths.cmake" not in root_cmake:
        return ["Missing active component registry"]
    listed = re.findall(r"^\s*(components/[a-z0-9_/]+)\s*$", registry.read_text(encoding="utf-8"), re.M)
    directories = {p.parent.relative_to(root).as_posix() for p in (root / "components").rglob("CMakeLists.txt")}
    errors = []
    if len(listed) != len(set(listed)) or set(listed) != directories:
        errors.append("Component registry differs from on-disk CMake roots: " + str(sorted(set(listed) ^ directories)))
    if {d.split("/")[1] for d in directories} != GROUPS:
        errors.append("Unexpected or missing top-level source group")
    if {d.split("/")[-1] for d in directories if d.startswith("components/application/")} != APPLICATION:
        errors.append("Unexpected or missing application owner")
    roots = sorted((root / d for d in directories), key=lambda d: -len(d.parts)) + [root / "main"]
    owners = {d.name: d / "CMakeLists.txt" for d in roots}
    if len(owners) != len(roots):
        errors.append("Component basenames must be unique")
    layers = {}
    for d in roots:
        parts = d.relative_to(root).parts
        group = parts[1] if len(parts) > 1 else "main"
        key = d.name if group == "application" else group
        layers[d.name] = ROLES.get(key, key)
    def owner(path):
        return next((d for d in roots if path.is_relative_to(d)), None)
    all_headers = {}
    for d in roots:
        for h in d.rglob("*.h"):
            if h.name in all_headers and all_headers[h.name] != h:
                errors.append(f"Ambiguous project header: {h.name}")
            all_headers[h.name] = h
    required = set()
    for path in paths:
        rel = path.relative_to(root).as_posix()
        # Product identity belongs to product data and legacy wire/NVS literals, not C identifiers.
        # Preserve comments and strings as non-code; inspect include paths separately.
        text = path.read_text(encoding="utf-8")
        lexical = re.sub(r'//[^\n]*|/\*[\s\S]*?\*/|"(?:\\.|[^"\\])*"|\x27(?:\\.|[^\x27\\])*\x27', " ", text)
        if re.search(r'\b(?:od2_|OD2_)[A-Za-z0-9_]+\b|\bosal_od2\b', lexical):
            errors.append(f"{rel}: product prefix in C identifier; use an owner-based namespace")
        if re.search(r'^(?:od2_|OD2_)|^osal_od2\.', path.name) or re.search(r'^\s*#\s*include\s*["<](?:[^">]*/)?(?:od2_|OD2_|osal_od2)', text, re.M):
            errors.append(f"{rel}: product prefix in owned filename or include")
        if path.suffix == ".c":
            code = re.sub(r"/\*.*?\*/|//[^\n]*", "", path.read_text(encoding="utf-8"), flags=re.S)
            if re.search(r"\bosal_worker_(?:start|join)\s*\(", code) and rel not in {
                "components/application/tasks/src/core/app_task_manager.c",
                "components/middleware/osal/src/osal_worker.c",
            }:
                errors.append(f"{rel}: task lifecycle outside the sole manager")
            if re.search(r"\bosal_worker_(?:heartbeat|kick|running|measure|stack_free|is_current|read_health|check_health)\s*\(", code) and not rel.startswith(("components/application/tasks/", "components/middleware/osal/")):
                errors.append(f"{rel}: worker scheduling or diagnostics outside Tasks")
            if re.search(r"\bdrv_m0603_config_save\s*\(", code) and rel not in {
                "components/drivers/m0603/drv_m0603_config.c",
                "components/drivers/m0603/m0603_config_jobs.c",
            }:
                errors.append(f"{rel}: motor config Flash save outside storage owner")
            if re.search(r"\b(?:gpio_config|gpio_set_level|gpio_get_level|uart_driver_install|uart_write_bytes|adc_oneshot_read|i2c_driver_install)\s*\(", code) and not rel.startswith("components/bsp/"):
                errors.append(f"{rel}: board resource SDK operation outside BSP")
        src = owner(path)
        if not src:
            errors.append(f"Source outside registered component: {path.relative_to(root)}")
            continue
        for inc in re.findall(r'^\s*#\s*include\s*["<]([^">]+)[">]', path.read_text(encoding="utf-8"), re.M):
            name = inc.rsplit("/", 1)[-1]
            if name == "app_contracts_legacy.h":
                errors.append(f"{path.relative_to(root)}: use a specific command/model/device contract instead of the legacy umbrella")
            if name not in all_headers:
                if portable_source(src.name) and inc not in C_LIBRARY:
                    errors.append(f"{path.relative_to(root)}: nonportable external include {inc}")
                continue
            dest = all_headers[name]
            target = owner(dest)
            if name in PRIVATE and (target.name != PRIVATE[name] or dest.is_relative_to(target / "include")):
                errors.append(f"Misplaced device/product-private header {name}: {dest.relative_to(root)}")
            if target == src:
                continue
            required.add((src.name, target.name, path.is_relative_to(src / "include")))
            if not dest.is_relative_to(target / "include") and target.name != "cjson":
                errors.append(f"{path.relative_to(root)}: private header {name} from {target.name}")
            if (src.name == "core" and target.name not in {"contracts", "domain_services", "logging"}) or layers[target.name] in FORBIDDEN.get(layers[src.name], set()):
                errors.append(f"{path.relative_to(root)}: reverse-layer include of {name}")
    edges = {name: set() for name in owners}
    published = {name: set() for name in owners}
    for name, path in owners.items():
        body = re.sub(r"#[^\n]*", "", path.read_text(encoding="utf-8"))
        match = re.search(r"\bidf_component_register\s*\(([^)]*)\)", body, re.S)
        if not match:
            errors.append(f"{path.relative_to(root)}: missing literal idf_component_register")
            continue
        groups = re.split(r"\b([A-Z_]{2,})\b", match.group(1))
        for key, value in zip(groups[1::2], groups[2::2]):
            if key not in {"REQUIRES", "PRIV_REQUIRES"}:
                continue
            for dep in re.findall(r"[\w.-]+", value):
                if dep not in owners:
                    if portable_source(name):
                        errors.append(f"{name}: nonportable CMake dependency {dep}")
                    continue
                edges[name].add(dep)
                if key == "REQUIRES":
                    published[name].add(dep)
                if (name == "core" and dep not in {"contracts", "domain_services", "logging"}) or layers[dep] in FORBIDDEN.get(layers[name], set()):
                    errors.append(f"{name} -> {dep}: forbidden layer dependency")
    for source, dest, public in sorted(required):
        allowed = published if public else edges
        if dest not in allowed[source]:
            kind = "public header" if public else "source"
            errors.append(f"{source} -> {dest}: missing direct {kind} dependency")
    pending = {k: set(v) for k, v in edges.items()}
    while pending:
        ready = {n for n, v in pending.items() if not v}
        if not ready:
            errors.append("Cyclic local CMake dependencies among " + ", ".join(sorted(pending)))
            break
        for n in ready:
            del pending[n]
        for deps in pending.values():
            deps.difference_update(ready)
    return sorted(set(errors))
