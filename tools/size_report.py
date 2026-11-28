# SPDX-License-Identifier: MIT
# Copyright (c) 2026 MW Autonomous Systems (MW-AS)
"""Size report of the target libraries per module.

Purpose: read the objects `make target` built (out/tgt-<VARIANT>-<isa>/**/*.o), run
`arm-none-eabi-size` on them, group them by module and write out/report-size.txt (text, data, bss
in byte per module, per variant and instruction set, with totals) and out/report-ram.txt (RAM per
variant: data + bss of the modules and the stack budget key). The totals of the stack modules
(without the board seam under port/tms570) are written as the measured sizes.

Usage: size_report.py OUTDIR [--budget-header gen/os_params_gen.h]
Prints one status line. Exit 1 when no object is found.
"""

from __future__ import annotations

import re
import subprocess
import sys
from pathlib import Path

VARIANTS = ("DEVICE", "CONTROLLER")
ISAS = ("thumb", "arm")
SIZE = "arm-none-eabi-size"
# Module of a source file: first matching prefix wins; the board seam is listed apart.
MODULES = (
    ("os_frame", ("os_frame", "os_crc")),
    ("os_spdo", ("os_spdo",)),
    ("os_sod", ("os_sod",)),
    ("os_ssdo", ("os_ssdo",)),
    ("os_snmt", ("os_snmt", "os_scm")),
    ("os_port", ("os_port.",)),
    ("os_stack", ("os_stack",)),
    ("seam_tms570", ("os_port_hw_tms570", "os_f021")),
)
SEAM = "seam_tms570"
BUDGET_RE = re.compile(r"#define\s+OS_STACK_BUDGET_BYTES\s+(\d+)u?")


def module_of(name: str) -> str:
    """Module of an object file name. Args: name file name."""
    for mod, prefixes in MODULES:
        if name.startswith(prefixes):
            return mod
    return "other"


def measure(root: Path) -> dict[str, dict[str, list[int]]]:
    """Sizes per library key `<VARIANT> <isa>` and module: [text, data, bss]."""
    out: dict[str, dict[str, list[int]]] = {}
    for v in VARIANTS:
        for isa in ISAS:
            d = root / f"tgt-{v}-{isa}"
            objs = sorted(d.rglob("*.o"))
            if not objs:
                continue
            res = subprocess.run(
                [SIZE, *map(str, objs)], capture_output=True, text=True, check=True
            )
            mods: dict[str, list[int]] = {}
            for line in res.stdout.splitlines()[1:]:
                f = line.split()
                if len(f) < 6 or not f[0].isdigit():
                    continue
                row = mods.setdefault(module_of(Path(f[5]).name), [0, 0, 0])
                for i in range(3):
                    row[i] += int(f[i])
            out[f"{v} {isa}"] = mods
    return out


def main() -> int:
    """Entry point. Returns: exit status."""
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    root = Path(sys.argv[1])
    data = measure(root)
    if not data:
        print("size_report: no target objects found")
        return 1
    budget = 0
    if "--budget-header" in sys.argv:
        m = BUDGET_RE.search(Path(sys.argv[sys.argv.index("--budget-header") + 1]).read_text())
        budget = int(m.group(1)) if m else 0
    size_lines = [f"# size report, {SIZE} (Berkeley, byte), per module of the stack libraries"]
    ram_lines = ["# RAM per variant: .data + .bss of the stack modules (byte), no board seam"]
    for key, mods in data.items():
        size_lines.append(f"## {key}")
        size_lines.append(f"{'module':<14}{'text':>8}{'data':>8}{'bss':>8}")
        tot = [0, 0, 0]
        for mod in [m for m, _ in MODULES] + ["other"]:
            if mod in mods:
                r = mods[mod]
                size_lines.append(f"{mod:<14}{r[0]:>8}{r[1]:>8}{r[2]:>8}")
                if mod != SEAM:
                    tot = [a + b for a, b in zip(tot, r, strict=True)]
        size_lines.append(f"{'total stack':<14}{tot[0]:>8}{tot[1]:>8}{tot[2]:>8}"
                          "   (without seam_tms570)")
        variant, isa = key.split()
        if isa == "thumb":
            flash = tot[0] + tot[1]
            size_lines.append(f"flash text+data {flash} B")
            ram = tot[1] + tot[2]
            ram_lines.append(f"{variant}: modules {ram} B (data {tot[1]} + bss {tot[2]}); "
                             "per module:")
            for mod, r in mods.items():
                if mod != SEAM and r[1] + r[2]:
                    ram_lines.append(f"  {mod:<12}{r[1] + r[2]:>6} B (data {r[1]}, bss {r[2]})")
    if budget:
        ram_lines.append(f"stack budget key stack_budget_bytes = {budget} B (not summed)")
    (root / "report-size.txt").write_text("\n".join(size_lines) + "\n")
    (root / "report-ram.txt").write_text("\n".join(ram_lines) + "\n")
    print(f"size_report: {len(data)} libraries, reports {root}/report-size.txt, report-ram.txt")
    return 0


if __name__ == "__main__":
    sys.exit(main())
