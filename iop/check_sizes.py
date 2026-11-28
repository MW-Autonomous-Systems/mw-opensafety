# SPDX-License-Identifier: MIT
# Copyright (c) 2026 MW Autonomous Systems (MW-AS)
"""Size limits of the reference peer and the interop harness (repository limits): file <= 500 lines, line
<= 100 chars, function <= 50 lines. Test tool only. Prints one status line; exit code 1
on a breach.

A function is a block that opens with `{` in column 0 (or ends its signature line with `{` at
column 0 start) and closes with `}` in column 0.
"""

import ast
import sys
from pathlib import Path

MAX_FILE = 500
MAX_LINE = 100
MAX_FUNC = 50


def check_file(path: Path) -> list[str]:
    """Return the breaches found in one C source or header."""
    problems: list[str] = []
    lines = path.read_text().splitlines()
    if len(lines) > MAX_FILE:
        problems.append(f"{path}: {len(lines)} lines")
    start = None
    for number, line in enumerate(lines, 1):
        if len(line) > MAX_LINE:
            problems.append(f"{path}:{number}: line of {len(line)} chars")
        if line.startswith("{"):
            start = number
        elif line.startswith("}") and start is not None:
            if number - start + 1 > MAX_FUNC:
                problems.append(f"{path}:{start}: function of {number - start + 1} lines")
            start = None
    return problems


def check_python(path: Path) -> list[str]:
    """Return the breaches found in one Python source (file, line and function length)."""
    problems: list[str] = []
    text = path.read_text()
    lines = text.splitlines()
    if len(lines) > MAX_FILE:
        problems.append(f"{path}: {len(lines)} lines")
    for number, line in enumerate(lines, 1):
        if len(line) > MAX_LINE:
            problems.append(f"{path}:{number}: line of {len(line)} chars")
    for node in ast.walk(ast.parse(text)):
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            size = (node.end_lineno or node.lineno) - node.lineno + 1
            if size > MAX_FUNC:
                problems.append(f"{path}:{node.lineno}: function {node.name} of {size} lines")
    return problems


def main() -> int:
    """Check every file under peer/ and harness/ and print one status line."""
    files = sorted(list(Path("peer").rglob("*.[ch]")) + list(Path("harness").glob("*.[ch]")) +
                   list(Path("harness").glob("*.py")))
    problems = [p for f in files for p in (check_python(f) if f.suffix == ".py" else check_file(f))]
    for problem in problems:
        print(problem)
    print(f"sizes: {len(files)} files, {len(problems)} breaches")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
