# SPDX-License-Identifier: MIT
# Copyright (c) 2026 MW Autonomous Systems (MW-AS)
"""Size and recursion gate for the source tree (repository limits).

Purpose: fail when a C, header or Python file has more than 500 lines, a line is longer than
100 characters, a C function is longer than 50 lines, or a C function calls itself directly.
Generated files under gen/ are skipped. A C function is a `{` in column 0 after a line that
holds `)` and ends at the next `}` in column 0 (the style of this tree).

Usage: size_limits.py ROOT. Prints one status line; exit 1 on any violation.
"""

from __future__ import annotations

import re
import sys
from pathlib import Path

MAX_FILE_LINES = 500
MAX_LINE_CHARS = 100
MAX_FUNC_LINES = 50
SKIP_DIRS = {"gen", "out", "reports", "__pycache__", "iop", "golden_py", "third_party"}
# Reason: iop has its own tree and limits; golden_py holds generated tables
# (tools/ost_frame.py); third_party holds the vendor register headers with their own style.
NAME_RE = re.compile(r"([A-Za-z_][A-Za-z0-9_]*)\s*\(")


def files(root: Path) -> list[Path]:
    """List the C, header and Python files under root, skipping generated and output dirs."""
    found = [
        p
        for p in sorted(root.rglob("*"))
        if p.suffix in {".c", ".h", ".py"} and not (SKIP_DIRS & set(p.relative_to(root).parts))
    ]
    return found


def check_c(path: Path, lines: list[str]) -> list[str]:
    """Check function length and direct recursion in one C file."""
    errs: list[str] = []
    i = 0
    while i < len(lines):
        if lines[i].startswith("{") and i > 0:
            head = i - 1
            while head > 0 and not lines[head].strip():
                head -= 1
            sig = " ".join(lines[max(head - 3, 0) : head + 1])
            m = NAME_RE.findall(lines[head]) or NAME_RE.findall(sig)
            name = m[-1] if m else "?"
            end = i
            while end < len(lines) and not lines[end].startswith("}"):
                end += 1
            body = lines[i : end + 1]
            if len(body) + 1 > MAX_FUNC_LINES:
                errs.append(f"{path}:{i + 1}: function {name} has {len(body) + 1} lines")
            calls = sum(len(re.findall(rf"\b{re.escape(name)}\s*\(", ln)) for ln in body)
            if name != "?" and calls:
                errs.append(f"{path}:{i + 1}: function {name} calls itself")
            i = end
        i += 1
    return errs


def main() -> int:
    """Run the gate over the tree given as argument; returns the exit code."""
    root = Path(sys.argv[1])
    errs: list[str] = []
    count = 0
    for path in files(root):
        lines = path.read_text().splitlines()
        count += 1
        if len(lines) > MAX_FILE_LINES:
            errs.append(f"{path}: {len(lines)} lines")
        for n, ln in enumerate(lines, 1):
            if len(ln) > MAX_LINE_CHARS:
                errs.append(f"{path}:{n}: line of {len(ln)} chars")
        if path.suffix in {".c", ".h"}:
            errs += check_c(path, lines)
    for e in errs[:40]:
        print(e)
    print(f"size_limits: {count} files, {len(errs)} violations")
    return 1 if errs else 0


if __name__ == "__main__":
    sys.exit(main())
