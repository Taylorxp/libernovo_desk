"""Single source inventory for formatting, structure and B-style #endif checks."""
from pathlib import Path
from hashlib import sha256

# Upstream content carried by ble_access fb06f62. Normalize checkout CRLF/LF only.
VENDOR_SOURCES = {
    "components/third_party/cjson/cJSON.c": "298581a04a36c0165da4b0aade235c23088cb2faa58651d720ea2f3706ed0b0d",
    "components/third_party/cjson/cJSON.h": "25b0145150d500498e4d209cec69c18c42cf818bffcc54690be3b895a2a16dee",
}
SENSOR_VENDOR_DIR = "components/drivers/gp2ap04vt/gp2ap04vt_api/"
VENDOR_SOURCES.update({SENSOR_VENDOR_DIR + name: digest for name, digest in {
    "gp2ap04vt_api.c": "f337b7b287f28243c21713b3a54e1dd547a64a0afadd4a8cfa1911a183c05640",
    "gp2ap04vt_api.h": "f344590c2aa7eba1eeae25a1b1183ee9fe59f039236d25d85ada22a6e484d486",
    "gp2ap04vt_firmware.c": "f76d5b15121acd08dfa392fe8e1758c659f70287cb1a30c1bfd82989117b4856",
    "gp2ap04vt_firmware.h": "0d928853eec9d8be0696a3c799f70f4faa3a9925123503afa844701e154f9e7e",
}.items()})


def source_paths(root: Path) -> list[Path]:
    """Include new (even untracked) code; omit just the six documented third-party units."""
    files = sorted(path for name in ("components", "main") for path in (root / name).rglob("*")
                   if path.is_file() and path.suffix.lower() in {".h", ".c"})
    rels = {p.relative_to(root).as_posix() for p in files}
    missing = set(VENDOR_SOURCES) - rels
    if missing:
        raise ValueError("Incomplete vendor baseline: " + ", ".join(sorted(missing)))
    for rel, digest in VENDOR_SOURCES.items():
        normalized = (root / rel).read_bytes().replace(b"\r\n", b"\n")
        if sha256(normalized).hexdigest() != digest:
            raise ValueError(f"Vendor source changed (baseline fb06f62): {rel}")
    owned = [p for p in files if p.relative_to(root).as_posix() not in VENDOR_SOURCES]
    if not any(p.suffix == ".c" and p.is_relative_to(root / "components") for p in owned):
        raise ValueError("No owned component implementation found")
    return owned


if __name__ == "__main__":
    base = Path(__file__).resolve().parents[2]
    print("\n".join(p.relative_to(base).as_posix() for p in source_paths(base)))
