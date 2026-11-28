# SPDX-License-Identifier: MIT
# Copyright (c) 2026 MW Autonomous Systems (MW-AS)
"""Test library of the interop harness: verdicts, registry and the scenario wrapper.

A test is a function `fn(ctx)` registered with `@test("OST-IOP-04", "C", "title")`. It returns
normally for PASS, raises `Fail` for the first mismatch (FAIL) or `DiffSpec` when the 1.4 stack
differs from V1.5.0 in a way that blocks the row (DIFF-SPEC, README "1.4 against V1.5.0"). Every
test builds its own rig from `Scn` (fresh processes, virtual clock, loopback only) and closes it.
Test tool only.
"""

from __future__ import annotations

import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable

from iop_frame import Frame, decode, parse_trace
from iop_pyscm import PyScm
from iop_rig import OUR_BASE_PORT, PASS_US, Proc, Rig, kv, peer_log
from iop_topo import P_PEER_PORT, peer_sn_args, SCM_UDID, SDN, Setup, build

SCM_UDID_B = bytes.fromhex(SCM_UDID)
OP_MAX_MS = 3000  # a chain to OPERATIONAL must finish inside this (role B takes about 0.5 s)


class Fail(AssertionError):
    """A test criterion is not met (first mismatch in the message)."""


class DiffSpec(Exception):
    """The 1.4 stack differs from V1.5.0 and the row cannot pass as written."""


@dataclass
class Ctx:
    """Per test: output folder, notes (printed with the verdict) and the open rigs."""

    tid: str
    out: Path
    notes: list[str] = field(default_factory=list)
    scns: list["Scn"] = field(default_factory=list)
    seq: int = 0

    def note(self, text: str) -> None:
        self.notes.append(text)

    def expect(self, cond: bool, msg: str) -> None:
        if not cond:
            raise Fail(msg)

    def diff(self, msg: str) -> None:
        raise DiffSpec(msg)

    def scn(self, setup: Setup) -> "Scn":
        self.close()  # Reason: a scenario owns the fixed ports; cases run one at a time
        self.seq += 1
        d = self.out / f"{self.tid}-{self.seq}"
        d.mkdir(parents=True, exist_ok=True)
        s = Scn(d, setup)
        self.scns.append(s)
        return s

    def close(self) -> None:
        for s in self.scns:
            s.close()
        self.scns.clear()


TESTS: dict[str, tuple[str, str, Callable[[Ctx], None]]] = {}


Deco = Callable[[Callable[[Ctx], None]], Callable[[Ctx], None]]


def test(tid: str, roles: str, title: str) -> Deco:
    def deco(fn: Callable[[Ctx], None]) -> Callable[[Ctx], None]:
        TESTS[tid] = (roles, title, fn)
        return fn
    return deco


@dataclass
class Ev:
    """A frame of a trace with its direction and decode."""

    t: int
    d: str
    f: Frame
    raw: bytes


class Scn:
    """A running scenario of role A or B: our node(s), the peer(s) and the readers."""

    def __init__(self, outdir: Path, setup: Setup) -> None:
        self.setup = setup
        self.rig, self.procs = build(outdir, setup)
        self.ours: Proc = self.procs.get("ours")
        self.out = outdir
        self.py: PyScm | None = None
        if setup.kind in ("PO", "PP"):
            port = OUR_BASE_PORT if setup.kind == "PO" else P_PEER_PORT
            self.py = PyScm(self.rig, port, SDN, SCM_UDID_B)

    # -- time ------------------------------------------------------------------------------
    def run_ms(self, ms: float, step: int = 1) -> None:
        self.rig.run_ms(ms, step)

    @property
    def t_ms(self) -> float:
        return self.rig.now_ms

    # -- readers ---------------------------------------------------------------------------
    def state(self) -> dict[str, list[int]]:
        return kv(self.ours.ask("state"))

    def stat(self) -> dict[str, list[int]]:
        return kv(self.ours.ask("stat"))

    def sn(self, i: int = 0) -> int:
        return self.state()["sn"][i]

    def link(self, i: int = 0) -> int:
        return self.state()["link"][i]

    def until(self, pred: Callable[[], bool], max_ms: float, step: int = 1) -> bool:
        return self.rig.until(pred, max_ms, step)

    def until_op(self, max_ms: float = OP_MAX_MS, link: bool = True) -> bool:
        """Run until our SN 0 is OPERATIONAL (and, if `link`, its SPDO link is up)."""
        def ok() -> bool:
            s = self.state()
            return s["sn"][0] == 2 and (not link or s["link"][0] == 1)
        return self.until(ok, max_ms, 10)

    def trace(self, name: str = "ours") -> list[Ev]:
        out: list[Ev] = []
        for t, d, raw in parse_trace(str(self.out / f"{name}.trace")):
            out.append(Ev(t, d, decode(raw, SCM_UDID_B, SDN), raw))
        return out

    def log(self, name: str = "peer") -> str:
        return peer_log(self.rig, name)

    def events(self, name: str = "peer") -> list[tuple[int, str]]:
        res: list[tuple[int, str]] = []
        for line in self.log(name).splitlines():
            m = re.match(r"\[(\d+) us\] (.*)", line)
            if m:
                res.append((int(m.group(1)), m.group(2)))
        return res

    def restart_peer(self, k: int = 0) -> None:
        """Stop the 1.4 SN k of role B and start a fresh process of it (a power cycle)."""
        old = self.procs[f"peer{k}"]
        self.rig.procs.remove(old)
        old.close()
        self.procs[f"peer{k}"] = self.rig.start_peer(
            f"peer{k}r", "sn-device", peer_sn_args(self.setup, k))

    def close(self) -> None:
        if self.py is not None:
            self.py.close()
        self.rig.close()


def kinds(evs: list[Ev], d: str | None = None, prefix: str = "") -> list[Ev]:
    """Events of a direction whose frame kind starts with `prefix`."""
    return [e for e in evs if (d is None or e.d == d) and e.f.kind.startswith(prefix)]


def bad_frames(evs: list[Ev]) -> list[Ev]:
    """Frames that do not decode clean (length, CRC, SDN, ID and data checks of iop_frame)."""
    return [e for e in evs if e.f.problems]


def first_after(evs: list[Ev], t: int, d: str, prefix: str) -> Ev | None:
    for e in evs:
        if e.t >= t and e.d == d and e.f.kind.startswith(prefix):
            return e
    return None


PASS_US_ = PASS_US
