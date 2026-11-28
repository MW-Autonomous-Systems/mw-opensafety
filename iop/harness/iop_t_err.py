# SPDX-License-Identifier: MIT
# Copyright (c) 2026 MW Autonomous Systems (MW-AS)
"""OST-IOP-52: the OST-ERR fault set run against the 1.4 receiver (role A, our sender).

Our node sends its STS SPDO to the 1.4 SN. A man in the middle in our seam (`fi tx hold`, then
`take` and `put`) hands every SPDO frame of ours to this script, which damages it independently
(bit flips, other producer, other SDN, other SCM UDID, address sweep, duplicate, swap, drop) and
sends it on; the 1.4 log line "rx-spdo inst seq ..." says which frames the 1.4 stack accepted.
A delay sweep uses the seam. Where the row names an exhaustive sweep (all double and triple
flips) a seeded sample runs here; the exhaustive sweeps run host-side in OST-ERR-02 and -03.
Test tool only.
"""

from __future__ import annotations

import random
import re
from typing import Callable

from iop_frame import decode, encode
from iop_lib import SCM_UDID_B, Ctx, Scn, test
from iop_topo import SDN, Setup

PERIOD_TICKS = 100  # 10 ms between STS frames, so a sweep needs few seconds
PEER_PERIOD_US = 10000
SEED = 20261128  # the seeded sample of the double and triple flips
N_DOUBLE = 600
N_TRIPLE = 600
HOLD_ALL = "fi tx hold 0 0 0 48 56"  # park every SPDO frame (IDs 0x30 to 0x37)
RELEASE = "fi off"
DROP_STEPS = (1, 10, 90)  # OST-ERR-20: frames dropped in a row (N = 100 frames per SCT)
SILENCE_PASSES = 3000  # OST-ERR-21: 1.5 s of silence, a little over the 1 s SCT
SERR_SPDO = re.compile(r"serr inst=1 code=0x28[0-9A-F]{2}")  # 1.4 SPDO unit errors: Rx SCT elapsed
FIRST_ADR, LAST_ADR = 1, 1023
OUR_ADR = 2  # the producer SADR the 1.4 SN accepts
OTHER_PRODUCER = 9
OTHER_SDN = 8
STS_FRAME_BYTES = 37  # 12 byte payload: 2 x 12 + 13 (CRC-16 frame)
SEQ_AT = 4 + 10  # offset of the STS sequence byte in a frame (4 header bytes, payload byte 10)
SWEEP_CHUNK = 100  # frames per read of the 1.4 log in the address sweep (below 256 seqs)
DELAYS = (0, 600, 1200, 2000, 3000, 3225, 3226, 3500, 4500, 6450)  # ticks; window is 3225
DELAY_RUN_MS = 4500
DELAY_MIN_ACCEPT = 10  # frames the 1.4 SN must take in 2 s for the delay to count as accepted
Handler = Callable[[bytes], list[bytes]]


def err_scn(ctx: Ctx) -> Scn:
    s = ctx.scn(Setup("A", ours=[f"refresh={PERIOD_TICKS}"],
                      peer={"spdo_period_us": str(PEER_PERIOD_US)}))
    ctx.expect(s.state()["init"][0] == 0, f"our node refused the 10 ms profile: {s.state()}")
    ctx.expect(s.until_op(), f"role A with a 10 ms period: no OPERATIONAL: {s.state()}")
    s.run_ms(1500)
    return s


def timeouts(s: Scn) -> int:
    """Number of SPDO unit errors the 1.4 SN logged (0x2822 first SCT, 0x281E/F while it lasts)."""
    return len(SERR_SPDO.findall(s.log()))


def log_seqs(s: Scn, start: int = 0) -> tuple[list[int], int]:
    """Sequence numbers of the frames the 1.4 SN took (log lines from `start`) and the end."""
    lines = s.log().splitlines()
    seqs = [int(m.group(1)) for ln in lines[start:] if (m := re.search(r"rx-spdo .*seq=(\d+)", ln))]
    return seqs, len(lines)


def pump(s: Scn, passes: int, handler: Handler) -> None:
    """Run `passes` passes with every SPDO frame of ours parked, handled and sent on in order."""
    for _ in range(passes):
        s.rig.run(1)
        while True:
            r = s.ours.ask("take")
            if r == "held none":
                break
            for out in handler(bytes.fromhex(r.split()[1])):
                s.ours.ask("put " + out.hex())


def is_data(raw: bytes) -> bool:
    """A Data Only frame (ID 0x30 or 0x31): the ones the sweeps damage."""
    return (raw[1] >> 2) & 0x3E == 0x30


def flip(raw: bytes, bits: list[int]) -> bytes:
    b = bytearray(raw)
    for bit in bits:
        b[bit // 8] ^= 1 << (bit % 8)
    return bytes(b)


class Window:
    """One batch: frames damaged by `fn`, the rest passed on; counts what the 1.4 SN took."""

    def __init__(self, s: Scn, fn: Callable[[bytes, int], list[bytes]], n: int,
                 every_frame: bool = False) -> None:
        self.s, self.fn, self.n, self.every = s, fn, n, every_frame
        self.i = 0  # frames damaged so far
        self.sent = 0  # frames put in place of the damaged ones
        self.passed = 0  # frames passed on unchanged
        self.seq_of: dict[int, int] = {}  # original sequence byte of a damaged frame -> index

    def handle(self, raw: bytes) -> list[bytes]:
        if self.i < self.n and (self.every or is_data(raw)):
            out = self.fn(raw, self.i)
            self.seq_of[raw[SEQ_AT]] = self.i
            self.i += 1
            self.sent += len(out)
            return out
        self.passed += 1
        return [raw]

    def run(self, ctx: Ctx, what: str, tail: int = 40) -> int:
        """Run until n frames are damaged. Returns: frames of the batch the 1.4 SN accepted."""
        start = log_seqs(self.s)[1]
        guard = 0
        while self.i < self.n and guard < self.n * 40 + 400:
            pump(self.s, 4, self.handle)
            guard += 4
        pump(self.s, tail, self.handle)
        ctx.expect(self.i == self.n, f"{what}: only {self.i} of {self.n} frames could be damaged")
        taken = len(log_seqs(self.s, start)[0])
        return max(0, taken - self.passed)  # unchanged frames are all accepted (baseline below)


def baseline(ctx: Ctx, s: Scn) -> None:
    w = Window(s, lambda raw, i: [raw], 0)
    start = log_seqs(s)[1]
    pump(s, 300, w.handle)
    taken = len(log_seqs(s, start)[0])
    ctx.expect(taken >= w.passed - 2, f"unchanged frames through the man in the middle: "
               f"{taken} accepted of {w.passed}")
    ctx.note(f"baseline: {w.passed} frames passed on, {taken} accepted by the 1.4 SN")


def flips(ctx: Ctx, s: Scn, what: str, sets: list[list[int]]) -> None:
    w = Window(s, lambda raw, i: [flip(raw, sets[i])], len(sets))
    took = w.run(ctx, what)
    ctx.expect(took == 0, f"the 1.4 SN accepted {took} of {len(sets)} frames with {what}")
    ctx.note(f"{what}: all rejected")


def replay_and_swap(ctx: Ctx, s: Scn) -> None:
    t0 = timeouts(s)
    w = Window(s, lambda raw, i: [raw, raw], 40)
    took = w.run(ctx, "OST-ERR-10")
    ctx.expect(38 <= took <= 42, f"resend at once: the 1.4 SN accepted {took} of 80 sent (want 40)")
    held: list[bytes] = []

    def pair(raw: bytes, i: int) -> list[bytes]:
        if i % 2 == 0:
            held.append(raw)
            return []
        return [raw, held.pop()]  # the later frame first, then the older one
    w = Window(s, pair, 60)
    took = w.run(ctx, "OST-ERR-15")
    ctx.expect(28 <= took <= 32, f"swap: the 1.4 SN accepted {took} of 60 sent (want 30)")
    ctx.expect(timeouts(s) == t0, "safe state (SCT) after resend or swap")
    ctx.note("OST-ERR-10 resend at once: second copy ignored; OST-ERR-15 swap: older frame ignored")


def drops(ctx: Ctx, s: Scn) -> None:
    for n in DROP_STEPS:
        t0 = timeouts(s)
        w = Window(s, lambda raw, i: [], n, every_frame=True)
        w.run(ctx, f"OST-ERR-20 drop {n}", tail=60)
        ctx.expect(timeouts(s) == t0,
            f"OST-ERR-20: dropping {n} frames in a row caused a 1.4 timeout")
        pump(s, 300, Window(s, lambda raw, i: [raw], 0).handle)
    ctx.note("OST-ERR-20 drop 1, 10 and 90 frames (N = 100 per SCT): tolerated")
    before = timeouts(s)
    pump(s, SILENCE_PASSES, lambda raw: [])
    ctx.expect(timeouts(s) > before, "OST-ERR-21: no 1.4 timeout while silent")
    pump(s, 3000, Window(s, lambda raw, i: [raw], 0).handle)
    ctx.note("OST-ERR-21 silence: the 1.4 SN timed out at SCT and took the frames again")


def rebuilt(raw: bytes, adr: int | None = None, sdn: int | None = None,
            udid: bytes | None = None) -> bytes:
    f = decode(raw, SCM_UDID_B, SDN)
    return encode(f.adr1 if adr is None else adr, f.fid, f.ct, f.tadr, f.tr, f.db,
                  SDN if sdn is None else sdn, SCM_UDID_B if udid is None else udid)


def addresses(ctx: Ctx, s: Scn) -> None:
    other_udid = bytes(b ^ 0xA5 for b in SCM_UDID_B)
    for what, kw in (("OST-ERR-40 other producer SADR", {"adr": OTHER_PRODUCER}),
                     ("OST-ERR-41 other SDN", {"sdn": OTHER_SDN}),
                     ("OST-ERR-42 other SCM UDID", {"udid": other_udid})):
        w = Window(s, lambda raw, i, kw=kw: [rebuilt(raw, **kw)], 20)
        took = w.run(ctx, what)
        ctx.expect(took == 0, f"the 1.4 SN accepted {took} of 20 frames: {what}")
        ctx.note(f"{what}: rejected")
    accepted: list[int] = []
    for lo in range(FIRST_ADR, LAST_ADR + 1, SWEEP_CHUNK):
        adrs = list(range(lo, min(lo + SWEEP_CHUNK, LAST_ADR + 1)))
        w = Window(s, lambda raw, i, adrs=adrs: [rebuilt(raw, adr=adrs[i])], len(adrs))
        start = log_seqs(s)[1]
        w.run(ctx, f"OST-ERR-60 ADR {adrs[0]}..{adrs[-1]}")
        seqs = set(log_seqs(s, start)[0])
        accepted += [adrs[w.seq_of[q]] for q in seqs if q in w.seq_of]
    ctx.expect(accepted == [OUR_ADR], f"OST-ERR-60: the 1.4 SN accepted producers {accepted}")
    ctx.note("OST-ERR-60 ADR 1..1023 with valid CRCs: only SADR 2 accepted")


def delay_sweep(ctx: Ctx) -> None:
    out: dict[int, bool] = {}
    for d in DELAYS:
        s = ctx.scn(Setup("A"))
        ctx.expect(s.until_op(), "no OPERATIONAL for the delay sweep")
        s.run_ms(500)
        s.ours.ask(f"fi tx delay {d} 0 0 48 56")
        s.run_ms(DELAY_RUN_MS)
        before = len(log_seqs(s)[0])
        s.run_ms(2000)
        out[d] = len(log_seqs(s)[0]) - before >= DELAY_MIN_ACCEPT
    ctx.expect(out[0] and out[1200], f"frames with a small delay are not accepted: {out}")
    ctx.expect(not out[6450], f"frames delayed 2 x the window were accepted: {out}")
    ctx.note(f"OST-ERR-30 delay d (ticks) -> accepted by the 1.4 SN: {out}")


@test("OST-IOP-52", "A",
    "OST-ERR set against the 1.4 receiver: flips, replay, swap, drop, address, delay")
def t52(ctx: Ctx) -> None:
    s = err_scn(ctx)
    s.ours.ask(HOLD_ALL)
    baseline(ctx, s)
    nbits = STS_FRAME_BYTES * 8
    rng = random.Random(SEED)
    flips(ctx, s, "OST-ERR-01 every single-bit flip", [[b] for b in range(nbits)])
    flips(ctx, s, f"OST-ERR-02 {N_DOUBLE} seeded double flips",
          [rng.sample(range(nbits), 2) for _ in range(N_DOUBLE)])
    flips(ctx, s, f"OST-ERR-03 {N_TRIPLE} seeded triple flips",
          [rng.sample(range(nbits), 3) for _ in range(N_TRIPLE)])
    replay_and_swap(ctx, s)
    drops(ctx, s)
    addresses(ctx, s)
    s.ours.ask(RELEASE)
    delay_sweep(ctx)
