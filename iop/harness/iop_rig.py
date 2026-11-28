# SPDX-License-Identifier: MIT
# Copyright (c) 2026 MW Autonomous Systems (MW-AS)
"""Process rig of the interop harness.

A rig is a set of lockstep processes on UDP loopback with a virtual clock: our nodes (`ostn`,
one DEVICE or CONTROLLER build each) and the 1.4 peer (`ost_peer`, roles sn-device and scm-controller). Time
moves only when the rig sends `tick`, one process after the other, so a run is repeatable
(loopback delivers a datagram before the sender's next call returns). Test tool only.
"""

from __future__ import annotations

import os
import select
import subprocess
from dataclasses import dataclass, field
from pathlib import Path

PASS_US = 500  # one scripted pass in microseconds
# Reason: the nodes run one after the other, so a datagram sent in pass k is read in the next pass
# of the receiver. With n passes per hand-over a frame of one node can reach the other up to n - 1
# passes before its send time (a negative latency); the 1.4 receiver then flags the frame as too
# early (SPDO delay below the minimum, error 0x2823), drops its time sync and holds connection
# valid at 0 for 1.2 s, and our receiver does the same (EARLY). No network does this, so the
# rig hands over every pass (README finding F); `step` of run() is only the polling interval.
HANDOVER_PASSES = 1
IO_TIMEOUT_S = 30.0  # a node that does not answer within this is a harness failure
PEER_BASE_PORT = 19200  # peer SCM bind port; peer SNs and our nodes count up from here
OUR_BASE_PORT = 19300
HEX_DIGITS_UDID = 12  # a UDID is 6 bytes, 12 hex digits
BIN_DIR = Path("out/bin")
PEER_BIN = Path("out/ost_peer")
LOOPBACK = "127.0.0.1"


class RigError(RuntimeError):
    """A harness fault (process died, no answer): never a test verdict."""


class Proc:
    """One lockstep process: a command per line on stdin, one answer line on stdout."""

    def __init__(self, name: str, argv: list[str], logdir: Path) -> None:
        self.name = name
        self.log = logdir / f"{name}.err"
        self._err = self.log.open("w")
        self.p = subprocess.Popen(
            argv, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=self._err, text=True,
            bufsize=1,
        )
        self.alive = True

    def readline(self) -> str:
        assert self.p.stdout is not None
        ready, _, _ = select.select([self.p.stdout], [], [], IO_TIMEOUT_S)
        if not ready:
            raise RigError(f"{self.name}: no answer within {IO_TIMEOUT_S} s")
        line = self.p.stdout.readline()
        if not line:
            self._err.flush()
            tail = self.log.read_text()[-1200:]
            raise RigError(f"{self.name}: process ended ({self.p.poll()}); log tail: {tail}")
        return line.strip()

    def ask(self, line: str) -> str:
        assert self.p.stdin is not None
        self.p.stdin.write(line + "\n")
        self.p.stdin.flush()
        return self.readline()

    def close(self) -> None:
        if not self.alive:
            return
        self.alive = False
        try:
            assert self.p.stdin is not None
            self.p.stdin.write("quit\n")
            self.p.stdin.flush()
            self.p.wait(timeout=5)
        except (OSError, subprocess.TimeoutExpired):
            self.p.kill()
            self.p.wait()
        self._err.close()


def kv(line: str) -> dict[str, list[int]]:
    """Parse `name k=v,v k=v` lines of the node into lists of ints (hex-free decimal)."""
    out: dict[str, list[int]] = {}
    for tok in line.split()[1:]:
        if "=" not in tok:
            continue
        k, v = tok.split("=", 1)
        try:
            out[k] = [int(x) for x in v.split(",") if x != ""]
        except ValueError:
            continue
    return out


@dataclass
class Rig:
    """A set of nodes stepped together. `ours` and `peers` keep creation order."""

    outdir: Path
    procs: list[Proc] = field(default_factory=list)
    passes: int = 0

    def add(self, name: str, argv: list[str]) -> Proc:
        pr = Proc(name, argv, self.outdir)
        self.procs.append(pr)
        return pr

    def start_ours(self, name: str, variant: str, args: list[str]) -> Proc:
        pr = self.add(name, [str(BIN_DIR / f"ostn-{variant}"), *args,
                            "--trace", str(self.outdir / f"{name}.trace")])
        ready = pr.readline()
        if not ready.startswith("ready"):
            raise RigError(f"{name}: {ready}")
        return pr

    def start_peer(self, name: str, role: str, args: list[str]) -> Proc:
        return self.add(name, [str(PEER_BIN), role, *args, "--clock", "virtual", "--verbose",
                               "--trace", str(self.outdir / f"{name}.trace")])

    def run(self, passes: int, step: int = 1) -> None:
        """Advance every process by `passes` passes, one pass per hand-over (HANDOVER_PASSES).

        `step` is kept for the callers' polling interval (`until`) and does not change the
        hand-over: a coarser one is not causal (see HANDOVER_PASSES).
        """
        left = passes
        while left > 0:
            n = min(HANDOVER_PASSES, left)
            for pr in self.procs:
                pr.ask(f"tick {n}")
            left -= n
            self.passes += n

    def run_ms(self, ms: float, step: int = 1) -> None:
        self.run(int(ms * 1000 / PASS_US), step)

    @property
    def now_ms(self) -> float:
        return self.passes * PASS_US / 1000.0

    def until(self, pred, max_ms: float, step: int = 1) -> bool:
        """Run until pred() is true or max_ms passed. Returns: whether pred became true."""
        end = self.passes + int(max_ms * 1000 / PASS_US)
        while self.passes < end:
            if pred():
                return True
            self.run(step, step)
        return bool(pred())

    def close(self) -> None:
        for pr in self.procs:
            pr.close()


def udid_hex(b: bytes) -> str:
    return b.hex().upper()


def peer_log(rig: Rig, name: str) -> str:
    """The stderr text of a process (the peer's verbose log of stack errors and SCM events)."""
    for pr in rig.procs:
        if pr.name == name:
            return pr.log.read_text()
    return ""


def env_ok() -> bool:
    return PEER_BIN.exists() and (BIN_DIR / "ostn-device").exists() and os.getcwd() != ""
