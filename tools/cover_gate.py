# SPDX-License-Identifier: MIT
# Copyright (c) 2026 MW Autonomous Systems (MW-AS)
"""Coverage gate: statement and branch coverage of the os_* sources must be 100 % (OST-VER-10).

Purpose: read the text report of `make cover` (gcovr), take the sections headed "merged" (both
variants merged: a line or branch counts when either build ran it) and fail when a
source file is below 100 % in a line that the reason file does not list. The reason file holds
one entry per uncoverable line or range, `FILE:LINES reason`, LINES like `57,59,61-62`; the
same text goes into README.md "Coverage gaps". Without an entry a gap fails the build.

Usage: cover_gate.py REPORT REASONS      Prints one status line; exit 1 on an unlisted gap.
"""

from __future__ import annotations

import re
import sys
from pathlib import Path

ROW_RE = re.compile(r"^(src/\S+)\s+(\d+)\s+(\d+)\s+(\d+)%\s*(.*)$")


def expand(spec: str) -> set[int]:
    """Expand a line list such as `57,59,61-62` to a set of numbers."""
    out: set[int] = set()
    for part in spec.split(","):
        part = part.strip()
        if not part:
            continue
        if "-" in part:
            lo, hi = part.split("-", 1)
            out.update(range(int(lo), int(hi) + 1))
        else:
            out.add(int(part))
    return out


def load_reasons(path: Path) -> dict[str, set[int]]:
    """Read `FILE:LINES reason` entries. Returns: file -> listed lines."""
    reasons: dict[str, set[int]] = {}
    if not path.exists():
        return reasons
    for line in path.read_text().splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        head = line.split(None, 1)[0]
        name, _, spec = head.partition(":")
        reasons.setdefault(name, set()).update(expand(spec))
    return reasons


def gaps(report: str) -> list[tuple[str, str, set[int]]]:
    """Rows below 100 % of the merged sections: (section, file, missing lines)."""
    found: list[tuple[str, str, set[int]]] = []
    section = ""
    for line in report.splitlines():
        if line.startswith("## "):
            section = line
            continue
        m = ROW_RE.match(line.strip())
        if "merged" in section and m and int(m.group(4)) < 100:
            found.append((section, m.group(1), expand(m.group(5))))
    return found


def main() -> int:
    """Entry point. Returns: exit status."""
    if len(sys.argv) != 3:
        print(__doc__)
        return 2
    report = Path(sys.argv[1]).read_text()
    reasons = load_reasons(Path(sys.argv[2]))
    bad = 0
    for section, name, missing in gaps(report):
        open_lines = missing - reasons.get(name, set())
        if open_lines:
            bad += len(open_lines)
            kind = "branch" if "branch" in section else "line"
            print(f"UNLISTED {kind} gap {name}: {sorted(open_lines)}")
    print(f"cover_gate: {bad} unlisted gap line(s) in the merged report")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
