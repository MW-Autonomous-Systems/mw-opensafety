# SPDX-License-Identifier: MIT
# Copyright (c) 2026 MW Autonomous Systems (MW-AS)
"""Residual error probability Rs of the safety frame (WDP 304 V1.5.0 Eq. 4-9), regression check.

Purpose: the function `rs` (equations 4 to 9 of the spec), a regression of every row of Tab. 124
(both BER columns) and of the extra reference rows, and the hourly rate of the example links
against the 1e-9 per hour limit. Test IDs: OST-VER-02 (Tab. 124 within 0.5 %), OST-VER-03
(rates from the YAML, exit 1 above the limit).

Usage:
  rs_check.py                      regression of Tab. 124 and the extra rows (OST-VER-02)
  rs_check.py --rates [--yaml Y]   rates of CMD and STS at the YAML refresh period (OST-VER-03)
  rs_check.py --report             also print Rs per case (the table of)

Prints one status line (more with --report). Exit 1 on a mismatch or a rate above the limit.
"""

from __future__ import annotations

import argparse
import re
import sys
from collections.abc import Callable
from math import comb
from pathlib import Path

REL_TOL = 0.005  # relative tolerance against Tab. 124 (OST-VER-02: 0.5 %)
LIMIT_PER_HOUR = 1e-9  # safety integrity target of the rate check, per hour
SECONDS_PER_HOUR = 3600.0
BER_RADIO = 0.01  # transport quality unknown (sensitivity row)
BER_CABLE = 0.001  # cable Ethernet (column of Tab. 124 only)
HD = 4  # Hamming distance of CRC-8 0x12F and CRC-16 0x1755B (reproduces Tab. 124)
UPPER = 6  # error counts summed up to d + UPPER (Eq. 7)
CRC8_MAX_PAYLOAD = 8  # payload up to 8 byte uses CRC-8
M1, M2 = 12, 28  # Eq. 8 constants of sub frame 1 and 2 (bit)
YAML_KEY_REFRESH = ("spdo", "refresh_ms")
CMD_PAYLOAD, STS_PAYLOAD = 9, 12  # payload bytes of the two example frames
CONTROLLER_DEVICES = 7  # links of the controller configuration

# Tab. 124 of the spec: payload, Rs at 1/Framelength, Rs at BER 0.001.
TAB124: tuple[tuple[int, float, float], ...] = (
    (1, 8.32e-15, 2.61e-22), (2, 7.49e-15, 7.34e-22), (3, 5.89e-15, 1.56e-21),
    (4, 4.37e-15, 2.78e-21), (5, 3.17e-15, 4.45e-21), (6, 2.29e-15, 6.57e-21),
    (7, 1.65e-15, 9.14e-21), (8, 1.21e-15, 1.22e-20), (9, 9.34e-21, 2.65e-25),
    (10, 6.96e-21, 3.21e-25), (11, 5.24e-21, 3.83e-25), (12, 3.98e-21, 4.48e-25),
    (13, 3.06e-21, 5.19e-25), (14, 2.37e-21, 5.92e-25), (15, 1.86e-21, 6.70e-25),
    (16, 1.47e-21, 7.52e-25), (17, 1.17e-21, 8.36e-25), (18, 9.39e-22, 9.24e-25),
    (19, 7.59e-22, 1.02e-24), (20, 6.18e-22, 1.11e-24), (21, 5.07e-22, 1.21e-24),
    (22, 4.18e-22, 1.30e-24), (23, 3.47e-22, 1.41e-24), (24, 2.89e-22, 1.51e-24),
    (25, 2.43e-22, 1.62e-24), (26, 2.05e-22, 1.73e-24), (27, 1.74e-22, 1.84e-24),
    (28, 1.48e-22, 1.95e-24), (29, 1.26e-22, 2.06e-24), (30, 1.08e-22, 2.18e-24),
    (31, 9.34e-23, 2.30e-24), (32, 8.08e-23, 2.42e-24), (40, 2.85e-23, 3.42e-24),
    (44, 1.80e-23, 3.95e-24), (48, 1.18e-23, 4.48e-24), (52, 8.01e-24, 5.02e-24),
    (56, 5.57e-24, 5.57e-24), (60, 3.96e-24, 6.11e-24), (64, 2.87e-24, 6.65e-24),
    (96, 3.78e-25, 1.06e-23), (128, 8.94e-26, 1.33e-23), (160, 2.94e-26, 1.45e-23),
    (192, 1.20e-26, 1.45e-23), (240, 4.02e-27, 1.28e-23),
)

# Extra regression rows (payload, ber, Rs): values recorded in the project history, they pin
# the behaviour of `rs` and are not spec figures. ber "fl" is 1/Framelength.
K_ROWS: tuple[tuple[int, float | str, float], ...] = (
    (7, 0.01, 1.616e-13), (8, 0.01, 1.863e-13), (9, "fl", 9.343e-21), (9, 0.001, 2.645e-25),
    (9, 0.01, 3.478e-18), (10, "fl", 6.959e-21), (10, 0.001, 3.212e-25),
    (10, 0.01, 3.666e-18), (12, "fl", 3.984e-21), (12, 0.001, 4.485e-25),
    (12, 0.01, 3.855e-18),
)


def rs(
    pl: int,
    ber: float | str,
    framelen: Callable[[int, int], int] | None = None,
    upper: int = UPPER,
    d: int | None = None,
) -> float:
    """Residual error probability per accepted message (Eq. 4 to 9).

    Args:
        pl: payload bytes.
        ber: bit error rate, or "fl" for 1/Framelength (needs framelen).
        framelen: function (N1, N2) -> Framelength, used when ber == "fl".
        upper: error counts are summed up to d + upper.
        d: Hamming distance (default HD).

    Returns:
        Rs for one message.
    """
    short = pl <= CRC8_MAX_PAYLOAD
    crc_bits = 8 if short else 16
    cb = crc_bits // 8
    hd = d or HD
    n1 = 8 * (pl + 4 + cb)
    n2 = 8 * (pl + 5 + cb)
    dbits = 8 * pl + 16
    if ber == "fl":
        if framelen is None:
            raise ValueError("ber 'fl' needs a framelen function")
        p = 1 / framelen(n1, n2)
    else:
        p = float(ber)

    def bc(e: int) -> float:
        return (0.0 if e % 2 else 2.0 ** -(crc_bits - 1)) if short else 2.0**-crc_bits

    def sub(n: int, m: int, e: int, i: int) -> float:
        if e > n or e < i:
            return 0.0
        r_ = comb(n, e) * p**e * (1 - p) ** (n - e)
        ba = comb(dbits, i) * comb(n - dbits, e - i) / comb(n, e)
        bd = (
            comb(n - m, e) / comb(n, e) * (1 - comb(crc_bits, e) / comb(n - m, e))
            if comb(n - m, e)
            else 0.0
        )
        return r_ * ba * bc(e) * bd

    tot = 0.0
    for i in range(1, hd + upper + 1):
        s1 = sum(sub(n1, M1, e, i) for e in range(max(i, hd), hd + upper + 1))
        s2 = sum(sub(n2, M2, e, i) for e in range(max(i, hd), hd + upper + 1))
        tot += s1 * s2 / comb(dbits, i)
    return tot


def _fl(a: int, b: int) -> int:
    """Framelength of Tab. 124: N1 + N2."""
    return a + b


def regress() -> tuple[int, list[str]]:
    """Compare every Tab. 124 row and every extra row. Returns (rows checked, mismatches)."""
    bad: list[str] = []
    rows = 0
    for pl, want_fl, want_c in TAB124:
        for ber, want in (("fl", want_fl), (BER_CABLE, want_c)):
            rows += 1
            got = rs(pl, ber, _fl)
            if abs(got - want) > REL_TOL * want:
                bad.append(f"payload {pl} ber {ber}: got {got:.3e} want {want:.3e}")
    for pl, ber, want in K_ROWS:
        rows += 1
        got = rs(pl, ber, _fl)
        if abs(got - want) > REL_TOL * want:
            bad.append(f"extra row payload {pl} ber {ber}: got {got:.3e} want {want:.3e}")
    return rows, bad


def yaml_refresh_ms(path: Path) -> int:
    """Read spdo.refresh_ms from the YAML without a YAML library (indent keys)."""
    want = list(YAML_KEY_REFRESH)
    stack: list[tuple[int, str]] = []
    for line in path.read_text().splitlines():
        m = re.match(r"^(\s*)([A-Za-z0-9_]+):\s*(.*?)\s*(#.*)?$", line)
        if not m:
            continue
        indent, key, val = len(m.group(1)), m.group(2), m.group(3)
        while stack and stack[-1][0] >= indent:
            stack.pop()
        stack.append((indent, key))
        if [k for _, k in stack] == want and val:
            return int(val)
    raise ValueError(f"key {'.'.join(want)} not found in {path}")


def rates(refresh_ms: int, report: bool) -> int:
    """Hourly rate of the example cases; returns the number above the limit."""
    f = 1000.0 / refresh_ms
    r5 = rs(CMD_PAYLOAD, "fl", _fl)
    r7 = rs(STS_PAYLOAD, "fl", _fl)
    r5s, r7s = rs(CMD_PAYLOAD, BER_RADIO), rs(STS_PAYLOAD, BER_RADIO)
    cases = (
        ("DEVICE consumes CMD", f, r5, r5s),
        ("DEVICE produces STS", f, r7, r7s),
        ("one device link CMD+STS", 2 * f, (r5 + r7), (r5s + r7s)),
        (
            "CONTROLLER consumes 7 STS",
            CONTROLLER_DEVICES * f,
            CONTROLLER_DEVICES * r7,
            CONTROLLER_DEVICES * r7s,
        ),
        (
            "CONTROLLER 7 CMD + 7 STS",
            2 * CONTROLLER_DEVICES * f,
            CONTROLLER_DEVICES * (r5 + r7),
            CONTROLLER_DEVICES * (r5s + r7s),
        ),
    )
    over = 0
    for name, fps, rsum, rsum_s in cases:
        h, hs = rsum * f * SECONDS_PER_HOUR, rsum_s * f * SECONDS_PER_HOUR
        # Reason: rsum already adds the Rs of each frame of one period; times f gives per hour.
        over += int(h > LIMIT_PER_HOUR) + int(hs > LIMIT_PER_HOUR)
        if report:
            print(f"{name}: {fps:.0f}/s  1/FL {h:.2e} ({h / LIMIT_PER_HOUR:.2e} of limit)  "
                  f"0.01 {hs:.2e} ({hs / LIMIT_PER_HOUR:.2e})")
    return over


def main() -> int:
    """Entry point. Returns: exit status."""
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0] if __doc__ else "")
    ap.add_argument("--rates", action="store_true", help="hourly rates against 1e-9 (OST-VER-03)")
    ap.add_argument(
        "--yaml",
        type=Path,
        default=Path(__file__).resolve().parents[1] / "config" / "opensafety.yaml",
    )
    ap.add_argument("--report", action="store_true", help="print every case")
    a = ap.parse_args()
    rows, bad = regress()
    for b in bad:
        print("MISMATCH " + b)
    if a.rates or a.report:
        ms = yaml_refresh_ms(a.yaml)
        over = rates(ms, a.report)
        print(f"rs_check: {rows} rows, {len(bad)} mismatches; refresh {ms} ms, "
              f"{over} case(s) above 1e-9 per hour")
        return 1 if (bad or over) else 0
    print(f"rs_check: {rows} rows (Tab. 124 and extra), {len(bad)} mismatches")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
