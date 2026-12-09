# SPDX-License-Identifier: MIT
# Copyright (c) 2026 MW Autonomous Systems (MW-AS)
"""OST-IOP-51: steady state for 10 minutes at a 100 ms and at a 50 ms SPDO period.

Roles A and B, so the CMD and STS exchange (role C) runs in both directions. The clock is
virtual and the seam drops 1 % of the datagrams both ways and delays the rest (both seeded).
Pass: no state change, our node rejects nothing except the frames the 1.4 stack marks
"connection valid 0", late copies of a TRes and the odd frame outside the delay window, and the
1.4 SN takes most of our frames.
Test tool only.

Jitter is a FIFO queue delay in the seam (`fi jitter`): 0 to 2 ms on every datagram and 2 % of
them up to the 160 ms peak. The rig hands the two processes over every pass
(0.5 ms, iop_rig.HANDOVER_PASSES): a larger hand-over step puts a frame of one node ahead of
the clock of the other, a negative latency that no network has, and the 1.4 receiver then
rejects it as too early (SPDO delay below the minimum, error 0x2823), loses its time sync and
sets connection valid 0 for 1.2 s (README finding F). A real board has a 0.5 ms pass and a
causal wire, so this was a harness artefact and not a jitter model.

The four cases run twice: with the default wait after a good sync (`ts_ct` 2,100, the rule 7
minimum 2,015 rounded up) and with `ts_ct` 5,000. A fail at the default value with a clean run
at 5,000 is DIFF-SPEC (README finding F: the 1.4 SN answers every TReq with a train of TRes and
gives its own TReq no slot).
"""

from __future__ import annotations

import re
from collections import Counter

from iop_frame import decode, parse_trace
from iop_lib import SCM_UDID_B, Ctx, Fail, Scn, test
from iop_rig import PASS_US
from iop_topo import SDN, Setup

RUN_S = 600  # ten minutes of virtual time
SAMPLE_MS = 100  # state sample interval (a flap shorter than this still shows in the counters)
SEED = 20261128
LOSS_PERMILLE = 10  # 1 % loss
JITTER_TICKS = 20  # every datagram waits 0 to 2 ms (100 us ticks)
SPIKE_PERMILLE = 20  # 2 % of the datagrams wait up to the peak instead
SPIKE_TICKS = 1600  # 160 ms peak (delay window 3,225 ticks)
PASSES_PER_S = 2000
DESIGN_TS_CT = 2100  # spdo.ts_ct default (rule 7: >= 2,015 at P = 100 ms)
INTEROP_TS_CT = 5000  # wait after a good sync that leaves the 1.4 SN room for its own TReq
# Reason: the stack sends m = 2 TReq per round and answers each with n = 3 TRes, so a
# round survives any single lost frame; the peer stand-ins of peer_params.c (1 and 1) do not, and
# one lost TReq or TRes then leaves the 1.4 SN with connection valid 0 for its 1.2 s recovery
# (README finding F: 1 to 2 flaps per 600 s in role B with 1 and 1)
M_TREQ = 2
N_TRES = 3
SPDO_MASK, SPDO_ID, CONN_BIT = 0x38, 0x30, 0x01
TYPE_MASK, TREQ_TYPE = 0x3E, 0x02  # frame ID bits without the connection valid bit; TReq
NOT_SYNCED = 11
TR_IGNORED = 15  # a late TRes copy of a set that was left: ignored for sync, not a fault
# Reason: when the first TRes copy is lost the reference is taken from copy k, which the producer
# built k x P later, so every later delay reads k x P too long; with the 160 ms peak on both legs
# (2 x 160 ms + k x P against the 322.5 ms window) a single frame can then be LATE. One frame is
# rejected and the link stays up (1 frame in 600 s in role B at 100 ms)
LATE = 10
TAIL_LINES = 40  # frames of the excerpt in the verdict of the first state change
TAIL_BYTES = 40000  # bytes of the trace file the excerpt reads
PEER_TAIL_S = 6  # seconds of the 1.4 log in the excerpt
TRACE_FIRST = 1  # state changes that get an excerpt
# Reason: with 1 % loss both ways the 1.4 cannot take every frame, and it logs a mapped payload
# for only part of our TReq and TRes frames (measured 79 to 86 % of all frames); the floor
# catches a 1.4 receiver that has gone deaf without a state change
TAKEN_FLOOR_PERCENT = 70
ALLOWED_EDGE = 3  # frames of difference at the two ends of the window
ADR = {"A": {"TX": 2, "RX": 3}, "B": {"TX": 100, "RX": 200}}
PEER = {"A": "peer", "B": "peer0"}


def spdo_counts(s: Scn, kind: str) -> tuple[int, int, int]:
    """(our SPDO frames sent, peer SPDO frames delivered to us, of those with valid bit 0)."""
    tx = rx = low = 0
    for _, d, raw in parse_trace(str(s.out / "ours.trace")):
        fid = raw[1] >> 2
        if (fid & SPDO_MASK) != SPDO_ID:
            continue
        adr = raw[0] | ((raw[1] & 3) << 8)
        if d == "TX" and adr == ADR[kind]["TX"]:
            tx += 1
        elif d == "RX" and adr == ADR[kind]["RX"]:
            rx += 1
            low += 0 if fid & CONN_BIT else 1
    return tx, rx, low


def peer_treq_gap(s: Scn, kind: str) -> float:
    """Longest time in seconds between two TReq of the 1.4 SN (it should send one per cycle)."""
    times = [t for t, d, raw in parse_trace(str(s.out / "ours.trace"))
             if d == "RX" and (raw[1] >> 2) & TYPE_MASK == SPDO_ID | TREQ_TYPE
             and (raw[0] | ((raw[1] & 3) << 8)) == ADR[kind]["RX"]]
    return max((b - a for a, b in zip(times, times[1:])), default=0) / 1e6


def trace_tail(s: Scn, kind: str) -> str:
    """Last frames of the first device link in our trace, compact (t dir type ct valid, lost)."""
    out: list[str] = []
    with open(s.out / "ours.trace", "rb") as fh:
        fh.seek(0, 2)
        fh.seek(max(0, fh.tell() - TAIL_BYTES))
        rows = fh.read().decode().splitlines()[1:]
    for ln in rows:
        p = ln.split()
        f = decode(bytes.fromhex(p[-1]), SCM_UDID_B, SDN)
        if f.kind.startswith("spdo") and f.adr1 in ADR[kind].values():
            lost = "LOST " if p[1].startswith("DROP") else ""
            out.append(f"{int(p[0]) / 1e6:.3f} {lost}{p[1][-2:]} {f.kind[5:]} ct={f.ct} "
                       f"v={f.fid & 1}")
    return " | ".join(out[-TAIL_LINES:])


def peer_tail(s: Scn, kind: str) -> str:
    """The 1.4 node's log lines (errors, SCM events) of the last PEER_TAIL_S seconds."""
    now = s.rig.passes * PASS_US
    return " | ".join(f"{t / 1e6:.3f} {e}" for t, e in s.events(PEER[kind])
                      if t >= now - PEER_TAIL_S * 1_000_000 and not e.startswith("rx-spdo"))


def soak(s: Scn, kind: str) -> list[str]:
    """Run RUN_S seconds under loss and jitter. Returns: one line per state change."""
    s.ours.ask(f"fi loss both {LOSS_PERMILLE} {SEED}")
    s.ours.ask(f"fi jitter both {JITTER_TICKS} {SEED} {SPIKE_PERMILLE} {SPIKE_TICKS}")
    when: list[str] = []
    last = s.state()
    for _ in range(RUN_S * 1000 // SAMPLE_MS):
        s.rig.run(SAMPLE_MS * PASSES_PER_S // 1000)
        cur = s.state()
        if cur["sn"][0] != last["sn"][0] or cur["link"][0] != last["link"][0]:
            line = (f"{s.t_ms / 1000:.1f}s sn{last['sn'][0]}>{cur['sn'][0]} "
                    f"link{last['link'][0]}>{cur['link'][0]}")
            if not when:
                line += f" [{trace_tail(s, kind)}] 1.4: {peer_tail(s, kind)}"
            when.append(line)
        last = cur
    return when


def long_case(ctx: Ctx, kind: str, period_ms: int, ts_ct: int) -> str:
    """One case. Returns: the result line. Raises: Fail on the first criterion not met."""
    ours = [f"refresh={period_ms * 10}", f"ts={ts_ct}"]
    peer = {"spdo_period_us": str(period_ms * 1000), "consec_treq": str(M_TREQ),
            "num_tres": str(N_TRES)}
    tag = f"role {kind} at {period_ms} ms, ts_ct {ts_ct}"
    s = ctx.scn(Setup(kind, ours=ours, peer=peer))
    ctx.expect(s.until_op(), f"{tag}: no OPERATIONAL: {s.state()}")
    s.run_ms(1000)
    when = soak(s, kind)
    ctx.expect(not when, f"{tag}: {len(when)} state changes in {RUN_S} s: {when}")
    stat = s.stat()
    tx, rx, low = spdo_counts(s, kind)
    allowed = (NOT_SYNCED, TR_IGNORED, LATE)
    others = [(i, v) for i, v in enumerate(stat["rej"]) if v and i not in allowed]
    ctx.expect(not others, f"{tag}: our node rejected frames: {others}")
    ctx.expect(stat["rej"][NOT_SYNCED] <= low + ALLOWED_EDGE,
               f"{tag}: NOT_SYNCED {stat['rej'][NOT_SYNCED]} exceeds the {low} frames with valid 0")
    log = s.log(PEER[kind])
    taken = log.count("rx-spdo")
    ctx.expect(taken * 100 >= tx * TAKEN_FLOOR_PERCENT,
               f"{tag}: the 1.4 SN accepted {taken} of {tx} frames sent; "
               f"its errors {dict(Counter(re.findall(r'code=(0x[0-9A-Fa-f]+)', log)))}")
    ctx.expect("code=0x2822" not in log, f"{tag}: 1.4 SPDO timeout during the run")
    return (f"{tag}: no state change; ours sent {tx}, 1.4 took {taken * 100 // max(tx, 1)} %; "
            f"1.4 sent {rx}, {low} with valid 0; longest gap between 1.4 TReq "
            f"{peer_treq_gap(s, kind):.1f} s")


def run_cases(ctx: Ctx, ts_ct: int) -> tuple[list[str], list[str]]:
    """The four cases at one ts_ct. Returns: (result lines, failure lines)."""
    ok: list[str] = []
    failed: list[str] = []
    for period in (100, 50):
        for kind in ("A", "B"):
            try:
                ok.append(long_case(ctx, kind, period, ts_ct))
            except Fail as e:  # run every case: the four results are one finding together
                failed.append(str(e))
    return ok, failed


@test("OST-IOP-51", "A,B,C", "steady state 10 minutes at 100 ms and 50 ms, jitter and 1 % loss")
def t51(ctx: Ctx) -> None:
    ok_d, failed_d = run_cases(ctx, DESIGN_TS_CT)
    ok_i, failed_i = run_cases(ctx, INTEROP_TS_CT)
    if failed_i:
        raise Fail("; ".join(failed_i))
    for line in ok_i:
        ctx.note(line)
    if failed_d:
        ctx.diff(f"at the default ts_ct {DESIGN_TS_CT} the 1.4 SN loses its time sync (README "
                 f"finding F): {'; '.join(failed_d)}; clean at ts_ct {INTEROP_TS_CT}: "
                 f"{'; '.join(ok_i)}")
    for line in ok_d:
        ctx.note(line)
