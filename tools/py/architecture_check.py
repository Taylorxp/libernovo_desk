"""Structural checks for OD2's concrete IDF component graph and device-owned wire codecs."""
from pathlib import Path
import re

# key -> dependency layers which cannot call up into the product/control plane
FORBIDDEN = {
    "core": {"access", "driver", "network", "runtime"},
    "device": {"access", "core", "network", "runtime"},
    "domain": {"access", "core", "network", "runtime"},
    "network": {"access", "core", "device", "domain", "driver", "preferences", "runtime"},
    "runtime": {"access", "core", "device", "domain", "driver", "network", "preferences"},
    "bsp": {"driver", "device", "core", "domain", "access", "network", "runtime", "preferences", "exchange"},
    "driver": {"device", "core", "domain", "access", "network", "runtime", "preferences", "exchange"},
    "middleware": {"core", "domain", "device", "driver", "access", "network", "runtime", "preferences", "exchange"},
    "exchange": {"core", "domain", "device", "driver", "access", "network", "runtime", "preferences"},
    "preferences": {"core", "domain", "device", "driver", "access", "network", "runtime"},
}
CODECS = {"m0603b223_proto.h": "components/driver/od2_m0603/",
          "jcb35n_proto.h": "components/driver/od2_jcb35n/"}


def architecture_violations(root: Path, paths: list[Path]) -> list[str]:
    """Check literal local REQUIRES/PRIV_REQUIRES and codec includes; SDK transitive edges are not inferred."""
    files = sorted(p for p in (root / "components").glob("*/*/CMakeLists.txt"))
    files += [root / "main/CMakeLists.txt"]
    owners = {p.parent.name: p for p in files}
    errors = []
    if len(owners) != len(files):
        errors.append("Component basenames must be unique")
    layers = {name: (p.parent.parent.name if name != "main" else "main") for name, p in owners.items()}
    header_layer = {}
    for p in paths:
        if p.suffix == ".h":
            rel = p.relative_to(root).parts
            header_layer.setdefault(p.name, set()).add(rel[1] if rel[0] == "components" else "main")
    for path in paths:
        rel = path.relative_to(root).as_posix()
        layer = rel.split("/")[1] if rel.startswith("components/") else "main"
        for m in re.finditer(r'^\s*#\s*include\s*["<]([^">]+)[">]', path.read_text(encoding="utf-8"), re.M):
            inc = m.group(1).rsplit("/", 1)[-1]
            if inc in CODECS and not rel.startswith(CODECS[inc]):
                errors.append(f"{rel}: device-private protocol {inc} belongs to {CODECS[inc]}")
            found = header_layer.get(inc, set())
            pool_port = layer == "preferences" and found == {"runtime"} and inc == "od2_work_pool.h"
            if found and not pool_port and found.issubset(FORBIDDEN.get(layer, set())):
                errors.append(f"{rel}: reverse-layer include of {inc} ({','.join(sorted(found))})")
    edges = {name: set() for name in owners}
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
                    continue
                edges[name].add(dep)
                pool_port = layers[name] == "preferences" and dep == "od2_work_pool"
                if not pool_port and layers[dep] in FORBIDDEN.get(layers[name], set()):
                    errors.append(f"{name} -> {dep}: forbidden layer dependency")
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
