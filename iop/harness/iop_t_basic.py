# SPDX-License-Identifier: MIT
# Copyright (c) 2026 MW Autonomous Systems (MW-AS)
"""OST-IOP-00 to -02 and -04 to -11: baseline, CRC, UDID coding, SPDO data, time synchronisation.

Roles: A = 1.4 SCM drives our DEVICE SN, B = our CONTROLLER SCM drives a 1.4 SN, C = the SPDO exchange
between our SN and a 1.4 SN under one SCM (observed in both A and B). See README "Interop
harness" for what each row checks and what it leaves to the bench. Test tool only.
"""

from __future__ import annotations

import re
from pathlib import Path

from iop_frame import decode, encode, udid_coded
from iop_lib import (Ctx, DiffSpec, Fail, Scn, SCM_UDID_B, bad_frames, kinds, test)
from iop_topo import SDN, Setup

REJ_CRC1, REJ_CRC2, REJ_OLD_CT, REJ_LATE, REJ_NOT_SYNCED, REJ_EARLY = 1, 2, 9, 10, 11, 12
SPDO_CONN_BIT = 0x01
SPDO_ID_MASK = 0x38
SPDO_ID = 0x30
CT_MOD = 1 << 16
SERR_SPDO_TIMEOUT = "code=0x2822"  # 1.4 SPDO unit: Rx SCT elapsed (observed, SPDOerr.h)
SCT_TICKS = 6000  # 600 ms: the smallest SCT os_spdo accepts here is 5225 (rule 1: max delay + 2 P)
STEADY_MS = 1500  # steady state observed after OPERATIONAL and link up
README_PATH = Path("README.md")


def roles_scn(ctx: Ctx, kind: str, **kw: object) -> Scn:
    """A scenario of role `kind` brought to OPERATIONAL with the SPDO link up."""
    s = ctx.scn(Setup(kind, **kw))
    ctx.expect(s.until_op(), f"role {kind}: not OPERATIONAL with link up in time: {s.state()}")
    return s


def clean(ctx: Ctx, s: Scn, what: str) -> None:
    """Every frame of our trace decodes clean with the independent decoder."""
    bad = bad_frames(s.trace())
    ctx.expect(not bad, f"{what}: frame at {bad[0].t} us {bad[0].f.kind} has {bad[0].f.problems}"
               if bad else "")


def ct_gap(a: int, b: int) -> int:
    return (b - a) % CT_MOD


@test("OST-IOP-00", "peer", "baseline: 1.4 SCM and 1.4 SN reach OPERATIONAL; V1.4/V1.5 diff filed")
def t00(ctx: Ctx) -> None:
    s = ctx.scn(Setup("PX"))
    s.run_ms(1500)
    ev = s.events("peer")
    for sadr in (2, 3):
        ok = any(re.search(rf"scm-status sadr={sadr} \d+->129", t) for _, t in ev)
        ctx.expect(ok, f"1.4 SCM never reported SADR {sadr} OPERATIONAL (status 129): {ev[-4:]}")
    text = README_PATH.read_text()
    sec = text.split("## 1.4 against V1.5.0", 1)
    ctx.expect(len(sec) == 2, "README has no section '1.4 against V1.5.0'")
    rows = re.findall(r"^\| \d+ \|", sec[1].split("\n## ", 1)[0], re.M)
    ctx.expect(len(rows) >= 10, f"README table of differences has {len(rows)} rows, want >= 10")
    ctx.expect(Path("golden/README.md").exists(), "golden/README.md missing")
    ctx.note(f"both SN OPERATIONAL; {len(rows)} differences filed in README")


def crc_case(ctx: Ctx, kind: str) -> None:
    s = roles_scn(ctx, kind)
    s.run_ms(STEADY_MS)
    evs = s.trace()
    clean(ctx, s, f"role {kind}")
    for d in ("TX", "RX"):
        short = [e for e in evs if e.d == d and e.f.le <= 8]
        long_ = [e for e in evs if e.d == d and e.f.le > 8]
        ctx.expect(short and long_, f"role {kind} {d}: need CRC-8 and CRC-16 frames, got "
                   f"{len(short)} and {len(long_)}")
    for e in evs:  # the independent encoder reproduces every frame byte for byte
        f = e.f
        again = encode(f.adr1, f.fid, f.ct, f.tadr, f.tr, f.db, f.sdn, SCM_UDID_B)
        ctx.expect(again == e.raw, f"encode(decode(x)) differs for {f.kind} at {e.t} us")
    st = s.stat()
    ctx.expect(st["rej"][REJ_CRC1] == 0 and st["rej"][REJ_CRC2] == 0,
               f"role {kind}: our node counted CRC rejects {st['rej']}")
    ctx.note(f"{kind}: {len(evs)} frames both ways, CRC-8 and CRC-16 (0x2F, 0x755B, low byte "
             "first) accepted by both stacks")


@test("OST-IOP-01", "A,B", "CRC: both polynomials and the byte order accepted both ways")
def t01(ctx: Ctx) -> None:
    crc_case(ctx, "A")
    crc_case(ctx, "B")


def udid_case(ctx: Ctx, kind: str) -> set[int]:
    s = roles_scn(ctx, kind)
    s.run_ms(STEADY_MS)
    lens: set[int] = set()
    for e in s.trace():
        f = e.f
        lens.add(f.le)
        none = decode(e.raw, None, SDN)
        if udid_coded(f.fid):
            ctx.expect("crc2" in none.problems,
                       f"role {kind}: {f.kind} at {e.t} us is not UDID coded after the CRC")
        else:
            ctx.expect(not none.problems, f"role {kind}: SNMT frame {f.kind} must not be coded")
    clean(ctx, s, f"role {kind}")
    return lens


@test("OST-IOP-02", "A,B", "SDN and UDID coding after the CRC; n = 0, 1, 8, 9 each way")
def t02(ctx: Ctx) -> None:
    lens = udid_case(ctx, "A") | udid_case(ctx, "B")
    ctx.expect({0, 1, 8, 9} <= lens, f"payload sizes seen {sorted(lens)}, want 0, 1, 8, 9")
    ctx.note("SF2 coded with SCM UDID bytes 0..5 after the CRC on SPDO and SSDO, not on SNMT; "
             "no SPDO or SSDO frame of n = 0 exists in the profile (bench)")


def payload_case(ctx: Ctx, kind: str) -> None:
    peer_set = {"cmd_flags": "1", "sts_state": "3", "sts_fault": "17185"}  # 0x4321
    s = ctx.scn(Setup(kind, peer=peer_set))
    ctx.expect(s.until_op(), f"role {kind}: no OPERATIONAL link: {s.state()}")
    if kind == "A":
        s.ours.ask("status 2 1234")  # state CONTROL, fault 0x1234: ours -> peer in STS
    else:
        s.ours.ask("cmd 0 1")  # enable flag: ours -> peer in CMD
    s.run_ms(1500)
    log = s.events("peer" if kind == "A" else "peer0")
    rx = [t for _, t in log if t.startswith("rx-spdo")]
    ctx.expect(rx, f"role {kind}: the 1.4 peer logged no accepted SPDO from our node: {log[-3:]}")
    last = rx[-1]
    if kind == "A":
        ctx.expect("device=0102" in last and "install=A1B2C3D4" in last and "a=02" in last
                   and "b=1234" in last, f"1.4 SN took a wrong STS from us: {last}")
        ctx.expect(s.state()["en"][0] == 1, f"our node did not take the CMD enable: {s.state()}")
    else:
        ctx.expect("device=0102" in last and "install=A1B2C3D4" in last and "a=01" in last,
                   f"1.4 SN took a wrong CMD from us: {last}")
        st = s.state()
        ctx.expect(st["ret_state"][0] == 3 and st["ret_fault"][0] == 17185,
                   f"our CONTROLLER took a wrong STS: {st['ret_state']} {st['ret_fault']}")
    spdo = [e for e in s.trace() if e.f.kind.startswith("spdo")]
    for d in ("TX", "RX"):
        cts = [e.f.ct for e in spdo if e.d == d]
        steps = [ct_gap(a, b) for a, b in zip(cts, cts[1:])]
        ctx.expect(cts and all(0 < g < CT_MOD // 2 for g in steps),
                   f"role {kind} {d}: CT does not increase: {steps[:8]}")
    ctx.note(f"{kind}: CMD (9 B) and STS (12 B) payload equal both ways, CT increasing")


@test("OST-IOP-04", "C", "SPDO Data Only, 9 byte CMD and 12 byte STS, both directions")
def t04(ctx: Ctx) -> None:
    payload_case(ctx, "A")
    payload_case(ctx, "B")


def treq_case(ctx: Ctx, kind: str) -> None:
    s = roles_scn(ctx, kind)
    s.run_ms(3000)
    evs = [e for e in s.trace() if e.f.kind in ("spdo.treq", "spdo.tres")]
    for d_req, d_res in (("TX", "RX"), ("RX", "TX")):
        reqs = [e for e in evs if e.d == d_req and e.f.kind == "spdo.treq"]
        ress = [e for e in evs if e.d == d_res and e.f.kind == "spdo.tres"]
        ctx.expect(reqs and ress, f"role {kind}: TReq {d_req} {len(reqs)}, TRes {d_res} "
                   f"{len(ress)}: need both")
        trs = {e.f.tr for e in reqs}
        ctx.expect(all(e.f.tr in trs for e in ress),
                   f"role {kind}: TRes {d_res} echoes a TR no TReq carried: "
                   f"{[e.f.tr for e in ress][:6]} vs {sorted(trs)[:6]}")
        first = ress[0]
        ctx.expect(any(r.t < first.t and r.f.tr == first.f.tr for r in reqs),
                   f"role {kind}: first TRes {d_res} answers no earlier TReq")


@test("OST-IOP-05", "C", "SPDO with Time Request: the TRes echoes TR, both directions")
def t05(ctx: Ctx) -> None:
    treq_case(ctx, "A")
    treq_case(ctx, "B")
    ctx.note("every TRes carries the TR of an earlier TReq; seen both ways in both roles")


SN_ADR = {"A": {"TX": 2, "RX": 3}, "B": {"TX": 100, "RX": 200}}  # SPDO producer per direction


def conn_bits(evs: list, d: str, kind: str = "") -> list[tuple[int, int]]:
    """(time, connection valid bit) of the SPDO frames of one link and direction."""
    return [(e.t, e.f.fid & SPDO_CONN_BIT) for e in evs if e.d == d
            and e.f.kind.startswith("spdo") and (not kind or e.f.adr1 == SN_ADR[kind][d])]


SETTLE_MS = 4000  # the 1.4 SN holds connection valid at 0 for about 2.5 s after start-up


def sync_case(ctx: Ctx, kind: str) -> tuple[int, int, float]:
    """Returns: (peer frames with valid bit 0 after SETTLE_MS, peer frames then, settle ms)."""
    s = roles_scn(ctx, kind)
    s.run_ms(SETTLE_MS + 3000)
    evs = s.trace()
    st = s.state()
    ctx.expect(st["link"][0] == 1, f"role {kind}: our SPDO link is not up: {st}")
    for d in ("TX", "RX"):
        bits = conn_bits(evs, d, kind)
        ctx.expect(bits and any(b for _, b in bits), f"role {kind} {d}: connection valid bit "
                   f"never 1: {bits[:8]}")
    rx = conn_bits(evs, "RX", kind)
    ours = [b for t, b in conn_bits(evs, "TX", kind) if t > 1_000_000]
    ctx.expect(all(ours), f"role {kind}: our connection valid bit fell to 0 after sync")
    late = [b for t, b in rx if t > SETTLE_MS * 1000]
    settle = max((t for t, b in rx if b == 0), default=0) / 1000
    return len(late) - sum(late), len(late), settle


@test("OST-IOP-06", "C", "SPDO with Time Response: sync completes both ways, valid bit agrees")
def t06(ctx: Ctx) -> None:
    la, na, ta = sync_case(ctx, "A")
    lb, nb, tb = sync_case(ctx, "B")
    # the delay check passes: no LATE or EARLY rejects in a clean 2 s of steady state
    s = roles_scn(ctx, "A")
    before = s.stat()["rej"]
    s.run_ms(2000)
    after = s.stat()["rej"]
    for idx, name in ((REJ_LATE, "LATE"), (REJ_EARLY, "EARLY")):
        ctx.expect(after[idx] == before[idx],
            f"{name} rejects grew in steady state: {before} {after}")
    if la or lb:
        ctx.diff(f"the 1.4 SN sends connection valid 0 on {la} of {na} (A) and {lb} of {nb} (B) "
                 f"data frames after {SETTLE_MS} ms; ours rejects them NOT_SYNCED (README 11)")
    ctx.note(f"sync completes both ways, delay check passes; the 1.4 valid bit settles at 1 "
             f"after {ta:.0f} ms (A) and {tb:.0f} ms (B), ours stays at 1 after 1 s")


def bit_case(ctx: Ctx, kind: str) -> None:
    s = roles_scn(ctx, kind)
    s.run_ms(500)
    evs = s.trace()
    for e in evs:
        if e.f.kind.startswith("spdo"):
            ctx.expect((e.f.fid & SPDO_ID_MASK) == SPDO_ID,
                f"{e.f.kind} ID {e.f.fid:02X} not 110xxx")
    for d in ("TX", "RX"):
        bits = conn_bits(evs, d, kind)
        ctx.expect(bits[0][1] == 0 and any(b for _, b in bits),
                   f"role {kind} {d}: connection valid bit goes {[b for _, b in bits][:6]}..., "
                   "want 0 before sync and 1 after")
        falls = sum(1 for (_, b0), (_, b1) in zip(bits, bits[1:]) if b0 > b1)
        if d == "TX":
            ctx.expect(falls == 0, f"role {kind}: our bit falls back to 0 {falls} times")
        else:
            ctx.note(f"{kind}: the 1.4 bit falls back to 0 {falls} times while it re-syncs")


@test("OST-IOP-07", "C", "SPDO ID bit 2 (connection valid) 0 before sync, 1 after; type mask")
def t07(ctx: Ctx) -> None:
    bit_case(ctx, "A")
    bit_case(ctx, "B")
    ctx.note("ID field bit 2 (6 bit ID bit 0) is 0 until sync, 1 after, both stacks; "
             "type bits 4,3 = 00 data, 01 TReq, 10 TRes")


@test("OST-IOP-08", "C", "TR in SPDO frames: packing with TADR bits 8 and 9, Data Only TR")
def t08(ctx: Ctx) -> None:
    big = ["tx_sadr@0=301", "rx_sadr@0=300", "r_sadr@0=300"]
    # SADR above 255 so TADR bits 8 and 9 are used (the last --sadr of the peer wins)
    s = ctx.scn(Setup("B", ours=big, peer_args=["--sadr", "300", "--peer-sadr", "301"]))
    ctx.expect(s.until_op(max_ms=4000), f"role B with SADR 300/301: no OPERATIONAL: {s.state()}")
    s.run_ms(1500)
    evs = s.trace()
    clean(ctx, s, "role B")
    sync = [e for e in evs if e.f.kind in ("spdo.treq", "spdo.tres")]
    ctx.expect(sync, "no TReq or TRes seen")
    for e in sync:
        ctx.expect(e.f.tadr in (300, 301), f"{e.f.kind} {e.d} at {e.t} us carries TADR {e.f.tadr}")
    data = [e for e in evs if e.f.kind == "spdo.data"]
    trs = {d: {e.f.tr for e in data if e.d == d} for d in ("TX", "RX")}
    ctx.expect(data and trs["RX"] == trs["TX"],
               "TR of Data Only frames differs between the two stacks")
    ctx.note("TADR 300/301 (bits 8, 9) packed alike; Data Only TR = "
             f"{sorted({e.f.tr for e in data})}")


@test("OST-IOP-09", "C", "CT wrap (65,536 ticks = 6.55 s): accepted, a replay is ignored")
def t09(ctx: Ctx) -> None:
    s = roles_scn(ctx, "A")
    s.run_ms(6000)
    s.ours.ask("fi rx dup 0 0 6 48 62")  # Data Only frames 0x30/0x31 arrive twice (a replay)
    ups = []
    for _ in range(14):
        s.run_ms(100)
        ups.append(s.state()["link"][0])
    ctx.expect(all(ups), f"link dropped around the CT wrap: {ups}")
    ctx.expect(s.t_ms > 6600, "the run did not pass the CT wrap")
    rej = s.stat()["rej"]
    ctx.expect(rej[REJ_OLD_CT] >= 1, f"the replayed frame was not rejected OLD_CT: {rej}")
    ctx.expect(s.state()["sn"][0] == 2, "SN left OPERATIONAL")
    ctx.note("link stayed up through the wrap at 6.55 s; replayed frames rejected OLD_CT "
             f"x{rej[REJ_OLD_CT]}")


@test("OST-IOP-10", "C", "time sync failure: peer silent, our reaction, return to sync")
def t10(ctx: Ctx) -> None:
    s = roles_scn(ctx, "A", ours=[f"sct={SCT_TICKS}"])
    t0 = s.t_ms
    s.ours.ask("fi rx drop 0 0 0 48 56")  # every SPDO frame from the peer (IDs 0x30..0x37)
    down = None
    for i in range(30):
        s.run_ms(100)
        if s.state()["link"][0] == 0:
            down = s.t_ms - t0
            break
    ctx.expect(down is not None, "our link never went down with the peer silent")
    ctx.expect(down <= SCT_TICKS / 10 + 250,
        f"link down after {down} ms, SCT is {SCT_TICKS / 10:.0f} ms")
    s.run_ms(1500)
    s.ours.ask("fi off")
    back = s.until(lambda: s.state()["link"][0] == 1, 5000, 10)
    ctx.expect(back, "no return to a synchronised link after the silence")
    ctx.note(f"link down {down:.0f} ms after the last frame (SCT {SCT_TICKS / 10:.0f} ms); "
             "resynchronised")


def sct_measure(ctx: Ctx, kind: str, sct: int, peer_side: bool) -> float:
    """Time from the last frame the receiver got to its timeout reaction, in ms."""
    s = roles_scn(ctx, kind, ours=[f"sct={sct}"], peer={"sct": str(sct)})
    s.run_ms(STEADY_MS)
    t0 = s.t_ms
    if peer_side:  # silence ours towards the peer: the 1.4 SN times out
        s.ours.ask("fi tx drop 0 0 0 48 56")
        name = "peer" if kind == "A" else "peer0"
        for _ in range(60):
            s.run_ms(100)
            ev = [(t, x) for t, x in s.events(name) if t / 1000 > t0 and SERR_SPDO_TIMEOUT in x]
            if ev:
                return ev[0][0] / 1000 - t0
        raise Fail(f"role {kind}: the 1.4 SN logged no timeout while our SPDO was silent")
    s.ours.ask("fi rx drop 0 0 0 48 56")
    for i in range(60):
        s.run_ms(100)
        if s.state()["link"][0] == 0:
            return s.t_ms - t0
    raise Fail(f"role {kind}: our link stayed up with the peer silent")


@test("OST-IOP-11", "C", "SCT, delay window and refresh prescale: same timeout in both stacks")
def t11(ctx: Ctx) -> None:
    sct = SCT_TICKS
    period = 100.0
    ours_t = sct_measure(ctx, "A", sct, False)
    peer_t = sct_measure(ctx, "A", sct, True)
    for who, t in (("ours", ours_t), ("1.4", peer_t)):
        ctx.expect(sct / 10 - period <= t <= sct / 10 + 2 * period,
                   f"{who} timeout {t:.0f} ms, SCT is {sct / 10:.0f} ms (+/- one period)")
    if abs(ours_t - peer_t) > 2 * period:
        ctx.diff(f"SCT semantics differ: ours {ours_t:.0f} ms, 1.4 {peer_t:.0f} ms "
                 "(1400h/2 v 1C00h/2)")
    ctx.note(f"SCT {sct / 10:.0f} ms: our timeout {ours_t:.0f} ms, 1.4 timeout {peer_t:.0f} ms")
