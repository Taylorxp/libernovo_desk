#!/usr/bin/env python3
"""Check mechanically decidable B C-style rules in OD2 owned sources.

This complements clang-format and the reviewed structure gate; it is not a
complete semantic, naming, Doxygen or runtime review.
"""
from pathlib import Path
import argparse
import re
import sys

from check_code_structure import mask_non_code, source_structure
from project_sources import source_paths

ROOT = Path(__file__).resolve().parents[2]


def findings(path: Path, source: str) -> list[str]:
    """Report precise violations; skip comments and literals for code checks."""
    errors = []
    header = re.match(r"\s*/\*\*([\s\S]*?)\*/", source)
    if not header or not re.search(r"@file\s+" + re.escape(path.name) + r"(?:\s|$)", header[1]) or not re.search(r"@brief\s+\S", header[1]):
        errors.append("missing or incorrect Doxygen @file/@brief")
    if path.suffix == ".h":
        pragmas = re.findall(r"(?m)^[ \t]*#pragma[ \t]+once[ \t]*$", source)
        after_header = source[header.end():] if header else source
        if len(pragmas) != 1 or not re.match(r"\s*#pragma[ \t]+once\b", after_header):
            errors.append("owned headers must start with exactly one #pragma once after the file header")
        if re.match(r"\s*#pragma[ \t]+once\s*\n\s*#ifndef[ \t]+(\w+)\s*\n\s*#define[ \t]+\1\b", after_header):
            errors.append("duplicate header protection")
    code = mask_non_code(source)
    for match in re.finditer(r"\btypedef\s+(?:struct|union|enum)\s*\{", code):
        errors.append(f"line {code.count(chr(10), 0, match.start()) + 1}: anonymous typedef")
    for name in sorted(set(re.findall(r"\bs_[a-z][A-Za-z0-9_]*\b", code))):
        errors.append(f"legacy static-name prefix: {name}")
    if path.suffix == ".c":
        _, variables = source_structure(source)
        # This project adopts B §4.4's limit as a production gate: regroup by
        # ownership rather than grandfathering dispersed global state.
        if len(variables) > 5:
            errors.append(f"file-scope mutable static count {len(variables)} > 5; consolidate by responsibility")
        if "TAG" in variables:
            errors.append("log TAG pointer must be immutable (static const char *const TAG)")

        for name in sorted(set(variables)):
            if not name.endswith("_") and name != "TAG":
                errors.append(f"file-scope mutable static must end with _: {name}")
    return errors


def self_test() -> None:
    """Exercise exact rule boundaries with positive and intentionally bad input."""
    header = "/** @file sample.h @brief Header. */\n"
    assert not findings(Path("sample.h"), header + "#pragma once\n/** typedef struct { ignored; } s_old; */\ntypedef struct sample { int value; } sample_t;\n")
    assert findings(Path("sample.h"), header + "#ifndef SAMPLE_H\n#define SAMPLE_H\n#endif\n")
    assert findings(Path("sample.h"), header + "#pragma once\n#ifndef SAMPLE_H\n#define SAMPLE_H\n#endif\n")
    assert findings(Path("sample.h"), header + "#pragma once\ntypedef enum { SAMPLE } sample_t;\n")
    impl = "/** @file sample.c @brief Implementation. */\n"
    assert findings(Path("sample.c"), impl + "static int count;\n")
    assert findings(Path("sample.c"), impl + "static int s_count;\n")
    assert not findings(Path("sample.c"), impl + 'static int count_;\nstatic const char *const TAG = "s_name";\n')
    assert findings(Path("other.c"), impl + "static int count_;\n")
    five = "".join(f"static int v{i}_;\n" for i in range(5))
    assert not findings(Path("sample.c"), impl + five)
    assert any("count 6 > 5" in x for x in findings(Path("sample.c"), impl + five + "static int v5_;\n"))
    assert any("TAG pointer" in x for x in findings(Path("sample.c"), impl + 'static const char *TAG = "tag";\n'))
    assert not findings(Path("sample.c"), impl + five + 'static const char *const TAG = "tag";\n')



def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    if args.self_test:
        self_test()
        print("Style contract positive/negative fixtures passed")
    try:
        paths = source_paths(ROOT)
        issues = [(path.relative_to(ROOT).as_posix(), item) for path in paths
                  for item in findings(path, path.read_text(encoding="utf-8"))]
    except (OSError, ValueError) as exc:
        print(f"Style contract failed: {exc}", file=sys.stderr)
        return 1
    for path, issue in issues:
        print(f"{path}: {issue}")
    print(f"B style contracts: owned={len(paths)} violations={len(issues)}")
    return int(bool(issues))


if __name__ == "__main__":
    sys.exit(main())
