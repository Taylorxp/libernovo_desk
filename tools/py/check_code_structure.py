#!/usr/bin/env python3
"""扫描自有 C/H 的结构候选，并要求保留项具有当前源码的职责审查记录。

函数正文超过 60 行、文件作用域可变 static 超过 5 个时提示审查；
源文件超过 600 行仅作为文件职责审查信号，不是新增编码上限。
词法扫描不代替调用链、并发、资源及职责的人工审查，也不预处理宏分支。
同时核对自有 CMake 组件直接依赖是否成环、基础层逆向引用及电机线协议归属。不分析间接调用或完整运行时状态。
"""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import re
import sys


REPOSITORY_ROOT = Path(__file__).resolve().parents[2]
NON_CODE = re.compile(r'//[^\n]*|/\*[\s\S]*?\*/|"(?:\\.|[^"\\])*"|\x27(?:\\.|[^\x27\\])*\x27')
DIRECTIVE = re.compile(r"^\s*#(?:[^\n]*\\\n)*[^\n]*", re.MULTILINE)
FUNCTION = re.compile(r"\b(\w+)\s*\([^;{}]*\)\s*$")
VARIABLE = re.compile(r"\b(\w+)\s*(?:\[[^\]]*\]\s*)*$")
DECL_ATTRIBUTE = re.compile(r"\b(?:__attribute__|__declspec)\b")
from project_sources import source_paths
from architecture_check import architecture_violations


def mask_non_code(source: str) -> str:
    """保留原行号，屏蔽注释、字面量与预处理指令。"""
    mask = lambda match: re.sub(r"[^\n]", " ", match.group())
    return DIRECTIVE.sub(mask, NON_CODE.sub(mask, source))


def strip_decl_attributes(prefix: str) -> str:
    """移除声明修饰符及其配对参数，避免其被误识别为函数名。

    只处理 __attribute__/__declspec 标记后紧跟的括号组；参数按括号深度
    配对跳过，不依赖正则的嵌套层数限制。
    """
    result = []
    index = 0
    while index < len(prefix):
        match = DECL_ATTRIBUTE.match(prefix, index)
        if match is None:
            result.append(prefix[index])
            index += 1
            continue
        cursor = match.end()
        while cursor < len(prefix) and prefix[cursor].isspace():
            cursor += 1
        if cursor >= len(prefix) or prefix[cursor] != "(":
            result.append(prefix[index:match.end()])
            index = match.end()
            continue
        open_index = cursor
        depth = 0
        while cursor < len(prefix):
            if prefix[cursor] == "(":
                depth += 1
            elif prefix[cursor] == ")":
                depth -= 1
                if depth == 0:
                    cursor += 1
                    break
            cursor += 1
        if depth != 0:
            # 未闭合的参数组不吞掉后续签名，保留原文让既有匹配继续生效，
            # 避免畸形输入把真实函数从候选中静默移除。
            result.append(prefix[index:open_index])
            index = open_index
            continue
        result.append(" ")
        index = cursor
    return "".join(result)


def variable_names(statement: str) -> list[str]:
    """识别文件作用域声明，跳过函数原型和只读声明。"""
    if not re.match(r"\s*static\b", statement):
        return []
    segments = []
    start = depth = 0
    for index, character in enumerate(statement):
        if character in "([{":
            depth += 1
        elif character in ")]}":
            depth -= 1
        elif character == "," and depth == 0:
            segments.append(statement[start:index])
            start = index + 1
    segments.append(statement[start:])
    result = []
    base_type = segments[0].split("=", 1)[0].split("*", 1)[0]
    base_const = re.search(r"\bconst\b", base_type) is not None
    for segment in segments:
        declaration = segment.split("=", 1)[0].strip()
        opening = declaration.find("(")
        function_pointer = opening >= 0 and declaration[opening + 1:].lstrip().startswith("*")
        if declaration.endswith(")") and not function_pointer:
            continue
        pointer = re.search(r"\(\s*\*\s*((?:(?:const|volatile|restrict)\s+)*)(\w+)\s*\)", declaration)
        if pointer:
            object_const = re.search(r"\bconst\b", pointer.group(1)) is not None
        elif "*" in declaration:
            object_const = re.search(r"\bconst\b", declaration.rsplit("*", 1)[1]) is not None
        else:
            object_const = base_const
        if object_const:
            continue
        match = VARIABLE.search(declaration)
        if pointer:
            result.append(pointer.group(2))
        elif match:
            result.append(match.group(1))
    return result


def source_structure(source: str) -> tuple[list[dict], list[str]]:
    """提取顶层函数范围和可变状态；无法配对时拒绝静默通过。"""
    code = mask_non_code(source)
    depth = start = 0
    current = None
    functions, variables = [], []
    for index, character in enumerate(code):
        if character == "{":
            if depth == 0:
                prefix = strip_decl_attributes(code[start:index]).strip()
                match = FUNCTION.search(prefix)
                if match and "=" not in prefix:
                    current = {"name": match.group(1), "line": code.count("\n", 0, index) + 1}
            depth += 1
        elif character == "}":
            depth -= 1
            if depth < 0:
                raise ValueError("Closing brace without matching opening brace")
            if depth == 0 and current is not None:
                current["body_lines"] = max(0, code.count("\n", 0, index) - current["line"])
                functions.append(current)
                current = None
                start = index + 1
        elif character == ";" and depth == 0:
            variables.extend(variable_names(code[start:index]))
            start = index + 1
    if depth != 0:
        raise ValueError("Unbalanced source braces require manual syntax review")
    return functions, variables


def inspect_source(path: Path, root: Path) -> dict:
    """统计单文件并产生带内容指纹的审查项。"""
    source = path.read_text(encoding="utf-8")
    relative = path.relative_to(root).as_posix()
    digest = hashlib.sha256(source.encode("utf-8")).hexdigest()
    try:
        functions, variables = source_structure(source)
    except ValueError as error:
        raise ValueError(f"{relative}: {error}") from error
    findings = []
    for function in functions:
        if function["body_lines"] > 60:
            findings.append({"kind": "function", "key": f'function:{relative}:{function["name"]}',
                             "line": function["line"], "value": function["body_lines"], "sha256": digest})
    if path.suffix == ".c" and len(variables) > 5:
        findings.append({"kind": "state", "key": f"state:{relative}", "line": 1,
                         "value": len(variables), "symbols": variables, "sha256": digest})
    line_count = len(source.splitlines())
    if path.suffix == ".c" and line_count > 600:
        findings.append({"kind": "file", "key": f"file:{relative}", "line": 1,
                         "value": line_count, "sha256": digest})
    return {"path": relative, "lines": line_count, "functions": functions,
            "mutable_static": variables, "findings": findings}


def inspect_repository(root: Path) -> dict:
    """全量扫描并保留每个文件的状态和函数证据。"""
    paths = source_paths(root)
    if not paths:
        raise ValueError("No owned source files found")
    files = [inspect_source(path, root) for path in paths]
    return {"source_files": len(files), "files": files,
            "findings": [finding for item in files for finding in item["findings"]]}


def unresolved_findings(findings: list[dict], review_path: Path) -> list[dict]:
    """保留项须有具体理由且源码指纹一致，旧理由不能覆盖新改动。"""
    records = {}
    if review_path.exists():
        records = json.loads(review_path.read_text(encoding="utf-8"))["files"]
    unresolved = []
    for finding in findings:
        # One digest per file, but no blanket file allowance: each actual finding
        # must have its own kind/symbol-specific review and non-empty rationale.
        kind, name, *symbol = finding["key"].split(":")
        review = records.get(name, {})
        key = ":".join([kind] + symbol)
        reason = review.get("findings", {}).get(key, "").strip()
        if review.get("sha256") != finding["sha256"] or not reason:
            unresolved.append(finding)
    return unresolved



def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=REPOSITORY_ROOT)
    parser.add_argument("--reviews", type=Path)
    parser.add_argument("--report", action="store_true", help="输出完整词法候选 JSON，不读取审查记录")
    args = parser.parse_args()
    try:
        report = inspect_repository(args.root)
        boundaries = architecture_violations(args.root, source_paths(args.root))
        report["architecture_violations"] = boundaries
        if args.report:
            print(json.dumps(report, ensure_ascii=False, indent=2))
            return int(bool(boundaries))
        review_path = args.reviews or args.root / "docs/development/code_structure_review.json"
        unresolved = unresolved_findings(report["findings"], review_path)
    except (OSError, ValueError, KeyError) as error:
        print(f"Structure check failed: {error}", file=sys.stderr)
        return 1
    print(f'Structure sources={report["source_files"]} review_candidates={len(report["findings"])} unresolved={len(unresolved)}')
    for finding in unresolved:
        print(f'{finding["key"]}:{finding["line"]} value={finding["value"]}')
    print(f"Architecture violations={len(boundaries)}")
    for violation in boundaries:
        print(violation)
    return int(bool(unresolved or boundaries))


if __name__ == "__main__":
    sys.exit(main())
