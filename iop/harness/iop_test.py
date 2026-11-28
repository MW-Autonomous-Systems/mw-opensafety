# SPDX-License-Identifier: MIT
# Copyright (c) 2026 MW Autonomous Systems (MW-AS)
"""Runner of the interoperation tests OST-IOP-nn.

Usage: python3 iop_test.py --out DIR [--only OST-IOP-04,OST-IOP-05]. Every test builds its own
rig (our nodes and the 1.4 peer as processes on UDP loopback, virtual clock, no network), so a
run is scripted and repeatable. Prints one line per test (ID, verdict, first mismatch or notes),
then one summary line, and writes DIR/report-iop.txt. Exit status 1 if a test FAILs or the
harness breaks; DIFF-SPEC rows (the 1.4 stack differs from V1.5.0, see README) do not fail the run.
Test tool only.
"""

from __future__ import annotations

import argparse
import sys
import traceback
from pathlib import Path

import iop_t_basic  # noqa: F401  (registers the tests)
import iop_t_snmt  # noqa: F401
import iop_t_ssdo  # noqa: F401
import iop_t_err  # noqa: F401
import iop_t_long  # noqa: F401
from iop_lib import TESTS, Ctx, DiffSpec, Fail
from iop_rig import RigError

MAX_NOTE = 6000  # characters of notes printed per test


def run_one(tid: str, out: Path) -> tuple[str, str]:
    """Run one test. Returns: (verdict, text)."""
    roles, title, fn = TESTS[tid]
    ctx = Ctx(tid, out)
    try:
        fn(ctx)
        verdict, text = "PASS", "; ".join(ctx.notes)
    except Fail as e:
        verdict, text = "FAIL", f"{e}"
    except DiffSpec as e:
        verdict, text = "DIFF-SPEC", f"{e}"
    except RigError as e:
        verdict, text = "FAIL", f"harness: {e}"
    except Exception as e:  # noqa: BLE001  (a test bug must not stop the others)
        verdict, text = "FAIL", f"harness error: {e!r}\n{traceback.format_exc(limit=6)}"
    finally:
        ctx.close()
    return verdict, text


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="out/iop")
    ap.add_argument("--only", default="")
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    ids = [i for i in sorted(TESTS) if not a.only or i in a.only.split(",")]
    counts: dict[str, int] = {}
    lines: list[str] = []
    for tid in ids:
        roles, title, _ = TESTS[tid]
        verdict, text = run_one(tid, out)
        counts[verdict] = counts.get(verdict, 0) + 1
        line = f"{tid} {verdict:9} [{roles}] {title}"
        if text:
            line += f"\n      {text[:MAX_NOTE]}"
        lines.append(line)
        print(line, flush=True)
    summary = "iop: " + " ".join(f"{k}={v}" for k, v in sorted(counts.items())) + f" of {len(ids)}"
    print(summary)
    (out / "report-iop.txt").write_text("\n".join(lines) + "\n" + summary + "\n")
    return 1 if counts.get("FAIL", 0) else 0


if __name__ == "__main__":
    sys.exit(main())
