# SPDX-License-Identifier: MIT
# Copyright (c) 2026 MW Autonomous Systems (MW-AS)
"""UDP fault proxy of the verification layer.

Purpose: sit between two UDP ports (a simulation, or the bench: board on the switch, proxy PC,
device under test) and change, drop, duplicate or delay the datagrams from one scenario text and
one seed. It reads the same scenario grammar as the in-process injector test/fi/fi.c and uses
the same xorshift32 generator and the same event log hash, so the same text and seed give the
same frames on both (`--selftest` proves it against the hash the C test OST_VER_04B holds).

Scenario text, one rule per line ('#' starts a comment); the datagram counter starts at 0:
  seed S
  N drop | pass | dup | delay K | jitter K | trunc L | extend L | flip B [B ...] | replace HEX
  every M <action>
Bit B counts from bit 0 of byte 0. K is in ticks of --tick-us microseconds (default 100).

Usage:
  ost_proxy.py --listen PORT --to HOST:PORT --scenario FILE [--seed S] [--max N]
  (one direction per proxy process: run a second one for the return direction)
  ost_proxy.py --selftest
Prints one status line on exit. Stop with Ctrl-C or --max N datagrams.
"""

from __future__ import annotations

import argparse
import heapq
import re
import socket
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

FNV_OFFSET = 2166136261
FNV_PRIME = 16777619
DGRAM_MAX = 48  # OS_HW_DGRAM_MAX of the seam
MASK32 = 0xFFFFFFFF
SELFTEST_HASH = 0x4621AB32  # same constant as test_os_ver.c OST_VER_04B (see --print-hash)
SELFTEST_SCENARIO = (
    "seed 5\n1 flip 3 20\n2 trunc 7\n4 extend 5\n5 drop\n6 dup\n7 replace 0A0B0C0D\n"
    "every 4 jitter 9\n"
)
SELFTEST_FRAMES = 12
SELFTEST_LEN = 20

KINDS = {"pass": 0, "drop": 1, "dup": 2, "delay": 3, "trunc": 4, "extend": 5, "flip": 6,
         "replace": 7, "jitter": 8}


@dataclass
class Action:
    """One action of a rule."""

    kind: str
    arg: int = 0
    bits: list[int] = field(default_factory=list)
    data: bytes = b""


@dataclass
class Rule:
    """A rule: an action for datagram `at`, or for every multiple of `at`."""

    every: bool
    at: int
    action: Action


class Injector:
    """Scenario engine; mirrors test/fi/fi.c."""

    def __init__(self, text: str, seed: int | None = None) -> None:
        self.rules: list[Rule] = []
        self.rng = 1
        self.count = 0
        self.log = FNV_OFFSET
        self.parse(text)
        if seed is not None:
            self.rng = seed or 1

    def rand(self) -> int:
        """xorshift32 (13, 17, 5), the generator of fi.c."""
        r = self.rng
        r ^= (r << 13) & MASK32
        r ^= r >> 17
        r ^= (r << 5) & MASK32
        self.rng = r
        return r

    def below(self, n: int) -> int:
        """Random value below n."""
        return 0 if n == 0 else self.rand() % n

    def parse(self, text: str) -> None:
        """Parse a scenario text. Raises ValueError on a bad line."""
        for ln, raw in enumerate(text.splitlines(), 1):
            line = raw.split("#", 1)[0].strip()
            if not line:
                continue
            if line.startswith("seed"):
                self.rng = int(line.split()[1]) or 1
                continue
            m = re.match(r"^(every\s+)?(\d+)\s+(\w+)\s*(.*)$", line)
            if not m or m.group(3) not in KINDS:
                raise ValueError(f"scenario line {ln}: {raw!r}")
            kind, rest = m.group(3), m.group(4).strip()
            a = Action(kind)
            if kind in ("delay", "jitter", "trunc", "extend"):
                a.arg = int(rest or "0")
            elif kind == "flip":
                a.bits = [int(x) for x in rest.split()]
            elif kind == "replace":
                a.data = bytes.fromhex(rest.replace(" ", ""))
            self.rules.append(Rule(bool(m.group(1)), int(m.group(2)), a))

    def _log(self, buf: bytes, kind: int, deliver: bool) -> None:
        h = ((self.log ^ (kind + (0x80 if deliver else 0))) * FNV_PRIME) & MASK32
        h = ((h ^ len(buf)) * FNV_PRIME) & MASK32
        for b in buf:
            h = ((h ^ b) * FNV_PRIME) & MASK32
        self.log = h

    def apply(self, dg: bytes) -> tuple[list[tuple[int, bytes]], int]:
        """Act on one datagram. Returns ([(delay_ticks, bytes)] to send, log kind code)."""
        n = self.count
        self.count += 1
        act = next(
            (r.action for r in self.rules
             if ((r.at != 0 and n % r.at == 0) if r.every else r.at == n)),
            None,
        )
        buf = bytearray(dg)
        out: list[tuple[int, bytes]] = []
        kind = "pass" if act is None else act.kind
        if act is None or kind == "pass":
            out = [(0, bytes(buf))]
        elif kind == "dup":
            out = [(0, bytes(buf)), (0, bytes(buf))]
        elif kind == "delay":
            out = [(act.arg, bytes(buf))]
        elif kind == "jitter":
            out = [(self.below(act.arg + 1), bytes(buf))]
        elif kind == "trunc":
            buf = buf[: act.arg]
            out = [(0, bytes(buf))]
        elif kind == "extend":
            for _ in range(act.arg):
                if len(buf) < DGRAM_MAX:
                    buf.append(self.rand() & 0xFF)
            out = [(0, bytes(buf))]
        elif kind == "flip":
            for bit in act.bits:
                buf[bit // 8] ^= 1 << (bit % 8)
            out = [(0, bytes(buf))]
        elif kind == "replace":
            buf = bytearray(act.data)
            out = [(0, bytes(buf))]
        # Reason: the C filter logs the buffer after the action and "delivered now" as 0x80.
        delivered_now = kind not in ("drop", "delay", "jitter")
        self._log(bytes(buf), KINDS[kind], delivered_now)
        return out, KINDS[kind]


def selftest() -> int:
    """Run the fixed scenario over fixed datagrams and compare the log hash. Returns: status."""
    inj = Injector(SELFTEST_SCENARIO)
    for i in range(SELFTEST_FRAMES):
        inj.apply(bytes((i * 16 + j) & 0xFF for j in range(SELFTEST_LEN)))
    ok = inj.log == SELFTEST_HASH
    print(f"ost_proxy: selftest {'ok' if ok else 'FAILED'} hash {inj.log:#010x}")
    return 0 if ok else 1


def run(a: argparse.Namespace) -> int:
    """Forward datagrams through the injector. Returns: status."""
    host, port = a.to.rsplit(":", 1)
    dst = (host, int(port))
    inj = Injector(Path(a.scenario).read_text(), a.seed)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("", a.listen))
    sock.settimeout(0.001)
    due: list[tuple[float, int, bytes]] = []
    seq = 0
    seen = 0
    try:
        while a.max is None or seen < a.max:
            now = time.monotonic()
            while due and due[0][0] <= now:
                sock.sendto(heapq.heappop(due)[2], dst)
            try:
                dg, _src = sock.recvfrom(2048)
            except TimeoutError:
                continue
            seen += 1
            sends, _kind = inj.apply(dg)
            for ticks, b in sends:
                seq += 1
                heapq.heappush(due, (time.monotonic() + ticks * a.tick_us / 1e6, seq, b))
    except KeyboardInterrupt:
        pass
    print(f"ost_proxy: {seen} datagrams, log hash {inj.log:#010x}")
    return 0


def main() -> int:
    """Entry point. Returns: exit status."""
    ap = argparse.ArgumentParser(description="UDP fault proxy with a scenario and a seed")
    ap.add_argument("--listen", type=int)
    ap.add_argument("--to")
    ap.add_argument("--scenario")
    ap.add_argument("--seed", type=int)
    ap.add_argument("--tick-us", type=int, default=100)
    ap.add_argument("--max", type=int)
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--print-hash", action="store_true")
    a = ap.parse_args()
    if a.print_hash:
        inj = Injector(SELFTEST_SCENARIO)
        for i in range(SELFTEST_FRAMES):
            inj.apply(bytes((i * 16 + j) & 0xFF for j in range(SELFTEST_LEN)))
        print(f"{inj.log:#010x}")
        return 0
    if a.selftest:
        return selftest()
    if a.listen is None or not a.to or not a.scenario:
        ap.error("--listen, --to and --scenario are required (or --selftest)")
    return run(a)


if __name__ == "__main__":
    sys.exit(main())
