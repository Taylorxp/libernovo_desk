#!/usr/bin/env python3
"""为裸 #endif 追加条件尾注，并核对/规范既有 #endif 尾注。

规范化规则（与 docs/development/coding_style.md §2.3 一致）：
- #ifdef X            -> #endif /* X */
- #ifndef X           -> #endif /* !X */
- #if defined(A) && defined(B) -> #endif /* A && B */（去 defined() 包裹，空白折叠）
- #if 0               -> #endif /* 0 */
- 豁免：extern "C" 语言链接保护三行式（#ifdef __cplusplus / extern "C" { 或 } / #endif）
  不加尾注；apply 模式会移除其既有尾注，check 模式要求其不带尾注。

用法：
    python tools/py/add_endif_comments.py --dry     # 只统计，不写文件
    python tools/py/add_endif_comments.py --check   # 校验模式：所有 #endif 注释须与配对条件一致
    python tools/py/add_endif_comments.py           # 实际写回
"""

from __future__ import annotations

import argparse
import re
import sys
import textwrap
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]

from project_sources import source_paths

PP_RE = re.compile(r"^(\s*)#\s*(if|ifdef|ifndef|elif|else|endif)\b(.*)$")
DEFINED_RE = re.compile(r"\bdefined\s*\(\s*(\w+)\s*\)")
TAUTOLOGY_RE = re.compile(r"\b(\w+)\s*&&\s*\1\b")
CONTINUATION_RE = re.compile(r"\\\s*$")
EXISTING_COMMENT_RE = re.compile(r"^\s*#\s*endif\s*(/\*(?:(?!\*/).)*\*/|//[^\r\n]*)?$", re.DOTALL)


def iter_source_files() -> list[Path]:
    return source_paths(REPO_ROOT)


def normalize_condition(directive: str, expr: str) -> str:
    """把 #if/#ifdef/#ifndef 的条件规范化为注释文本。"""
    expr = expr.strip()
    expr = DEFINED_RE.sub(r"\1", expr)
    expr = re.sub(r"\s+", " ", expr).strip()
    expr = re.sub(r"\(\s+", "(", expr)
    expr = re.sub(r"\s+\)", ")", expr)
    # defined(X) && X 惯用形的等价化简（X && X ≡ X），避免注释徒增长度
    while TAUTOLOGY_RE.search(expr):
        expr = TAUTOLOGY_RE.sub(r"\1", expr)
    if directive == "ifdef":
        return expr
    if directive == "ifndef":
        return "!" + expr
    return expr  # #if 表达式原样（已去 defined、折叠空白）


def split_trailing_comment(line: str) -> tuple[str, str | None]:
    """拆出行尾注释（仅用于 #endif 行，格式固定，不做完整词法分析）。"""
    m = EXISTING_COMMENT_RE.match(line)
    if not m or not m.group(1):
        return line, None
    comment = m.group(1)
    code = line[: len(line) - len(comment)].rstrip()
    return code, comment


def strip_comment_syntax(comment: str) -> str:
    inner = comment.strip()
    if inner.startswith("/*"):
        inner = inner[2:]
    elif inner.startswith("//"):
        inner = inner[2:]
    if inner.endswith("*/"):
        inner = inner[:-2]
    return re.sub(r"\s+", " ", inner).strip()


def format_endif(indent: str, condition: str, eol: str) -> str:
    """按 120 列折行条件尾注，不拆断条件标识符。"""
    lines = textwrap.wrap(
        f"{indent}#endif /* {condition} */",
        width=120,
        subsequent_indent=indent + "          ",
        break_long_words=False,
        break_on_hyphens=False,
    )
    return eol.join(lines)


def is_extern_c_guard(lines: list[str], if_lineno: int, endif_lineno: int) -> bool:
    """判断 #ifdef __cplusplus 块是否为 extern "C" 语言链接保护的标准三行式。

    if_lineno/endif_lineno 为 1 起始行号；块内（去除空行）恰好一行
    `extern "C" {` 或 `}` 视为该惯用形。
    """
    inner = [ln.strip() for ln in lines[if_lineno:endif_lineno - 1] if ln.strip()]
    return len(inner) == 1 and inner[0] in ('extern "C" {', "}")


def process_file(path: Path, apply: bool) -> dict:
    with open(path, "r", encoding="utf-8", newline="") as fh:
        text = fh.read()
    lines = text.splitlines(keepends=True)
    stats = {
        "file": path.relative_to(REPO_ROOT).as_posix(),
        "added": 0,
        "normalized": 0,
        "stripped": 0,
        "already_ok": 0,
        "mismatch": [],  # (lineno, existing, expected)
        "unbalanced": [],  # 栈非空或 #endif 多于 #if
        "max_width": 0,
        "max_width_line": "",
        "over_width": [],  # 超过 120 列的结果行
        "changed": False,
    }

    # 先做块注释状态跟踪，避免把注释内的 #if/#endif 当真
    in_block_comment = False
    events = []  # (lineno, indent, directive, expr, orig_line)
    pending = None  # 处理续行: (lineno, indent, directive, expr_parts)

    for idx, raw in enumerate(lines):
        lineno = idx + 1
        line = raw.rstrip("\r\n")

        if pending is not None:
            # 上一行以反斜杠结尾的续行
            part = CONTINUATION_RE.sub("", line).strip()
            pending[3].append(part)
            if CONTINUATION_RE.search(line):
                continue
            expr = normalize_condition(pending[2], " ".join(pending[3]))
            events.append((pending[0], pending[1], pending[2], expr, ""))
            pending = None
            # 续行内容不再做注释状态跟踪（罕见场景，条件里不会开块注释）
            continue

        # 块注释状态跟踪（粗粒度：逐行扫描 /* 与 */ 的开闭）
        line_for_pp = None
        if not in_block_comment:
            pp_m = PP_RE.match(line)
            if pp_m:
                line_for_pp = line
        # 更新块注释状态
        pos = 0
        while pos < len(line):
            if in_block_comment:
                end = line.find("*/", pos)
                if end < 0:
                    pos = len(line)
                else:
                    in_block_comment = False
                    pos = end + 2
            else:
                start = line.find("/*", pos)
                line_comment = line.find("//", pos)
                if line_comment >= 0 and (start < 0 or line_comment < start):
                    break
                if start < 0:
                    break
                end = line.find("*/", start + 2)
                if end < 0:
                    in_block_comment = True
                    pos = len(line)
                else:
                    pos = end + 2

        if line_for_pp is None:
            continue
        indent, directive, rest = pp_m.groups()
        if directive in ("if", "ifdef", "ifndef"):
            if CONTINUATION_RE.search(line):
                pending = [lineno, indent, directive, [rest.replace("\\", " ").strip()]]
            else:
                events.append(
                    (lineno, indent, directive, normalize_condition(directive, rest), line)
                )
        elif directive == "endif":
            if rest.lstrip().startswith("/*") and "*/" not in rest:
                end_idx = idx + 1
                while end_idx < len(lines):
                    if "*/" in lines[end_idx]:
                        line = "".join(lines[idx:end_idx + 1]).rstrip("\r\n")
                        break
                    end_idx += 1
            events.append((lineno, indent, directive, None, line))
        # else/elif 不改变栈深度，不生成事件

    if pending is not None:
        expr = normalize_condition(pending[2], " ".join(pending[3]))
        events.append((pending[0], pending[1], pending[2], expr, ""))

    # 第二遍：配对并改写
    stack: list[tuple[int, str]] = []
    for lineno, indent, directive, expr, orig_line in events:
        if directive in ("if", "ifdef", "ifndef"):
            stack.append((lineno, expr))
        else:  # endif
            if not stack:
                stats["unbalanced"].append(f"line {lineno}: #endif without #if")
                continue
            if_lineno, expected = stack.pop()
            if EXISTING_COMMENT_RE.fullmatch(orig_line) is None:
                stats["unbalanced"].append(f"line {lineno}: unsupported #endif suffix")
                continue
            _, comment = split_trailing_comment(orig_line)
            eol = lines[lineno - 1][len(lines[lineno - 1].rstrip("\r\n")):] or "\n"
            original_lines = orig_line.splitlines()
            if expected == "__cplusplus" and is_extern_c_guard(lines, if_lineno, lineno):
                # 语言链接保护三行式豁免：不加尾注；既有尾注移除
                if comment is None:
                    stats["already_ok"] += 1
                else:
                    lines[lineno - 1] = f"{indent}#endif" + eol
                    for offset in range(1, len(original_lines)):
                        lines[lineno - 1 + offset] = ""
                    stats["stripped"] += 1
                    stats["changed"] = True
                continue
            if comment is None:
                stats["added"] += 1
            else:
                existing = strip_comment_syntax(comment)
                within_width = all(len(line.expandtabs(4)) <= 120 for line in original_lines)
                if existing == expected and within_width:
                    stats["already_ok"] += 1
                    continue
                stats["normalized"] += 1
                if existing != expected:
                    stats["mismatch"].append((lineno, existing, expected))
            new_line = format_endif(indent, expected, eol)
            for offset, result_line in enumerate(new_line.splitlines()):
                width = len(result_line.expandtabs(4))
                if width > stats["max_width"]:
                    stats["max_width"] = width
                    stats["max_width_line"] = result_line
                if width > 120:
                    stats["over_width"].append((lineno + offset, width, result_line))
            lines[lineno - 1] = new_line + eol
            for offset in range(1, len(original_lines)):
                lines[lineno - 1 + offset] = ""
            stats["changed"] = True

    if stack:
        stats["unbalanced"].append("#if without #endif at EOF")

    if apply and stats["changed"]:
        with open(path, "w", encoding="utf-8", newline="") as fh:
            fh.write("".join(lines))
    return stats


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--dry", action="store_true", help="只统计，不写文件")
    parser.add_argument("--check", action="store_true", help="校验模式：不写文件，报告所有不一致")
    args = parser.parse_args()

    total_added = total_norm = total_ok = total_stripped = 0
    all_mismatch = []
    all_unbalanced = []
    all_over_width = []
    max_width = 0
    max_width_line = ""
    files_changed = 0

    source_files = iter_source_files()
    if not source_files:
        print("No source files found", file=sys.stderr)
        return 1
    for path in source_files:
        stats = process_file(path, apply=not (args.dry or args.check))
        if stats["changed"]:
            files_changed += 1
        total_added += stats["added"]
        total_norm += stats["normalized"]
        total_ok += stats["already_ok"]
        total_stripped += stats["stripped"]
        all_mismatch.extend((stats["file"],) + m for m in stats["mismatch"])
        all_unbalanced.extend((stats["file"],) + (u,) for u in stats["unbalanced"])
        all_over_width.extend((stats["file"],) + o for o in stats["over_width"])
        if stats["max_width"] > max_width:
            max_width = stats["max_width"]
            max_width_line = stats["max_width_line"]

    mode = "CHECK" if args.check else ("DRY" if args.dry else "APPLY")
    print(f"[{mode}] files_changed={files_changed} added={total_added} "
          f"normalized={total_norm} stripped={total_stripped} already_ok={total_ok}")
    print(f"max resulting line width: {max_width}")
    if max_width_line:
        print(f"  {max_width_line}")
    if all_over_width:
        print(f"\nlines over 120 cols ({len(all_over_width)}):")
        for f, lineno, width, content in all_over_width:
            print(f"  {f}:{lineno} ({width}) {content[:100]}")
    if all_mismatch:
        print(f"\nexisting-comment mismatches ({len(all_mismatch)}):")
        for f, lineno, existing, expected in all_mismatch:
            print(f"  {f}:{lineno}  '{existing}' -> '{expected}'")
    if all_unbalanced:
        print(f"\nUNBALANCED conditionals ({len(all_unbalanced)}):")
        for item in all_unbalanced:
            print(f"  {item[0]}: {item[1]}")
        return 1
    if all_over_width or (args.check and files_changed):
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
