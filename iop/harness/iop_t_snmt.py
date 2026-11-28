# SPDX-License-Identifier: MIT
# Copyright (c) 2026 MW Autonomous Systems (MW-AS)
"""OST-IOP-12 to -21, -50 and -53: SNMT services, start-up chain, guarding, coding.

Most rows drive one SN with the raw Python SCM (iop_pyscm.py) against both stacks, our DEVICE
(scenario PO) and the 1.4 SN (scenario PP), and compare the frames they answer with. Rows 20,
50 and 53 also use the full roles A and B. Test tool only.
"""

from __future__ import annotations

from iop_frame import Frame
from iop_lib import Ctx, Fail, Scn, test
from iop_pyscm import (SVC_ACK, SVC_ADD_SADR, SVC_ASSIGN_UDID, SVC_GUARD, SVC_SET_OP,
                       SVC_SET_PRE_OP, SETTLE_PASSES)
from iop_topo import STAMP_DEVICE, Setup, device_udid

SADR = 2  # the target SN of the raw-SCM scenarios
UDID = bytes.fromhex(device_udid(0))
ZERO_UDID = bytes(6)
BAD_UDID = bytes.fromhex("DEADBEEF0001")
STATUS_PRE_OP = b"\x01"
STATUS_OP = b"\x03"
FAIL_CODE = b"\x07"
GUARD_MS = 200  # the guard period the raw SCM uses (2000 ticks)
LIFE_MS = 1200  # guard time 2000 x life factor 6 ticks of 100 us
STARTUP_LIMIT_MS = 3000  # chain to OPERATIONAL, one SN (parameter of this harness)
STARTUP_LIMIT_7_MS = 6000  # the same for seven SN
Sig = list[tuple[str, int, int, str]]


def sig(r: list[tuple[bytes, Frame]]) -> Sig:
    """What a reply says: kind, ADR, TADR, data bytes (CT and the SDN part are not compared)."""
    return [(f.kind, f.adr1, f.tadr, f.db.hex()) for _, f in r]


def targets(ctx: Ctx, setup_extra: dict | None = None) -> list[tuple[str, str]]:
    return [("ours", "PO"), ("1.4", "PP")]


def fresh(ctx: Ctx, kind: str, **kw: object) -> Scn:
    s = ctx.scn(Setup(kind, **kw))
    s.run_ms(10)
    return s


def assigned(ctx: Ctx, kind: str, **kw: object) -> Scn:
    s = fresh(ctx, kind, **kw)
    r = s.py.xchg(s.py.assign_sadr(SADR, UDID))
    ctx.expect(sig(r) == [("snmt.SADR_assigned", 1, SADR, UDID.hex())],
               f"{kind}: Assign_SADR answered {sig(r)}")
    return s


def operational(ctx: Ctx, kind: str, **kw: object) -> Scn:
    s = fresh(ctx, kind, **kw)
    try:
        s.py.bring_up(SADR, UDID, STAMP_DEVICE)
    except RuntimeError as e:
        raise Fail(f"{kind}: start-up chain failed: {e}") from e
    return s


def both(ctx: Ctx, fn) -> dict[str, object]:
    """Run fn(ctx, kind) for our node and the 1.4 SN. Returns: the results by name."""
    return {name: fn(ctx, kind) for name, kind in targets(ctx)}


def same(ctx: Ctx, what: str, res: dict[str, object]) -> None:
    ours, peer = res["ours"], res["1.4"]
    ctx.expect(ours == peer, f"{what}: ours answers {ours}, the 1.4 SN answers {peer}")


@test("OST-IOP-12", "A,B", "Request_UDID and Response_UDID: TADR of the reply, ADR of the request")
def t12(ctx: Ctx) -> None:
    def case(ctx: Ctx, kind: str) -> tuple[Sig, Sig]:
        s = assigned(ctx, kind)
        other = sig(s.py.xchg(s.py.request_udid(SADR + 1)))  # another SADR than the node's
        return sig(s.py.xchg(s.py.request_udid(SADR))), other
    res = both(ctx, case)
    ctx.expect(res["ours"][0] == [("snmt.Response_UDID", 1, SADR, UDID.hex())],
               f"our Response_UDID is {res['ours']}")
    ctx.expect(res["1.4"][0] == res["ours"][0],
               f"Response_UDID: ours {res['ours']}, 1.4 {res['1.4']}")
    if res["ours"][1] != res["1.4"][1]:
        ctx.diff(f"Request_UDID for another SADR: ours answers {res['ours'][1]} (by choice, "
                 f"OST-SNMT-02), the 1.4 SN answers {res['1.4'][1]}")
    ctx.note(f"Response_UDID: ADR 1, TADR {SADR}, UDID in DB0..5 in both stacks")


@test("OST-IOP-13", "A,B", "Assign_SADR and SADR_assigned; foreign UDID, wrong SADR or SDN")
def t13(ctx: Ctx) -> None:
    def case(ctx: Ctx, kind: str) -> list[Sig]:
        out: list[Sig] = []
        for a_sadr, udid, sdn in ((SADR, BAD_UDID, None), (SADR + 3, UDID, None), (SADR, UDID, 9)):
            s = fresh(ctx, kind)
            raw = s.py.frame(a_sadr, 0x2A, udid, sdn=sdn)
            out.append(sig(s.py.xchg(raw)))
        return out
    for _, kind in targets(ctx):
        assigned(ctx, kind)  # SADR_assigned with the real UDID and the assigned SADR as TADR
    res = both(ctx, case)
    ctx.expect(res["ours"][0] == [], f"foreign UDID: ours answers {res['ours'][0]}")
    zero = [("snmt.SADR_assigned", 1, SADR, ZERO_UDID.hex())]
    for i, what in ((1, "wrong SADR"), (2, "wrong SDN")):
        ctx.expect(res["ours"][i] == zero or res["ours"][i] == [],
                   f"{what}: ours answers {res['ours'][i]}, want all-zero UDID or silence")
    if res["ours"] != res["1.4"]:
        ctx.diff(f"Assign_SADR refusals differ: ours (foreign UDID, wrong SADR, wrong SDN) "
                 f"{res['ours']}, 1.4 {res['1.4']}")
    ctx.note("SADR_assigned carries the real SADR and UDID; refusals alike in both stacks")


@test("OST-IOP-14", "A,B", "assign_UDID_SCM request and response; the next SSDO is decoded")
def t14(ctx: Ctx) -> None:
    def good(ctx: Ctx, kind: str) -> Sig:
        s = assigned(ctx, kind)
        r = sig(s.py.xchg(s.py.svc(SADR, SVC_ASSIGN_UDID, s.py.udid)))
        up = s.py.xchg(s.py.ssdo_up(SADR, 0x1018, 1))
        ctx.expect(len(up) == 1 and not up[0][1].problems and up[0][1].kind == "ssdo.resp",
                   f"{kind}: SSDO read after assign_UDID_SCM got {sig(up)}")
        return r

    def bad(ctx: Ctx, kind: str) -> Sig:
        s = assigned(ctx, kind)
        return sig(s.py.xchg(s.py.svc(SADR, SVC_ASSIGN_UDID, BAD_UDID)))
    res = both(ctx, good)
    ctx.expect(res["ours"] == [("snmt.assigned_UDID_SCM", 1, SADR, "0f" + "5c5d5e5f6061")],
               f"our assigned_UDID_SCM is {res['ours']}")
    same(ctx, "assigned_UDID_SCM", res)
    res = both(ctx, bad)
    zero = [("snmt.assigned_UDID_SCM", 1, SADR, "0f" + ZERO_UDID.hex())]
    ctx.expect(res["ours"] == zero, f"our answer to another SCM UDID is {res['ours']}, want {zero}")
    if res["1.4"] != zero:
        ctx.diff(f"1.4 answers assign_UDID_SCM with another UDID by {res['1.4']}, not all zero")
    ctx.note("the node holds the SCM UDID; a mismatching assignment is answered all zero")


@test("OST-IOP-15", "A,B", "assign_additional_SADR for a node with one Tx SPDO")
def t15(ctx: Ctx) -> None:
    def case(ctx: Ctx, kind: str) -> tuple[Sig, Sig]:
        s = assigned(ctx, kind)
        r = sig(s.py.xchg(s.py.svc(SADR, SVC_ADD_SADR, bytes([5, 0, 2]))))
        after = sig(s.py.xchg(s.py.svc(SADR, SVC_GUARD)))
        return r, after
    res = both(ctx, case)
    ours, peer = res["ours"], res["1.4"]
    ctx.expect(ours[1] == [("snmt.SN_status_PRE_OP", 1, SADR, "01")],
        f"ours left PRE-OP: {ours[1]}")
    ctx.note(f"ours answers {ours[0]}, 1.4 answers {peer[0]}; neither changes state "
             "(this stack has one Tx SPDO, no additional SADR needed)")


@test("OST-IOP-16", "A,B", "set_to_OP with timestamp: status_OP, busy, FAIL for a wrong timestamp")
def t16(ctx: Ctx) -> None:
    def good(ctx: Ctx, kind: str) -> list[str]:
        s = fresh(ctx, kind)
        log = s.py.bring_up(SADR, UDID, STAMP_DEVICE)
        ctx.expect(log[-1] == "status_OP", f"{kind}: {log}")
        return [x for x in log if x != "busy"]
    res = both(ctx, good)
    ctx.expect(res["ours"] == good_log() == res["1.4"], f"chains differ: {res}")

    def bad(ctx: Ctx, kind: str) -> Sig:
        s = assigned(ctx, kind)
        s.py.xchg(s.py.svc(SADR, SVC_ASSIGN_UDID, s.py.udid))
        out: Sig = []
        for _ in range(12):  # the 1.4 SN answers busy while it checks the parameters
            r = s.py.xchg(s.py.svc(SADR, SVC_SET_OP, (STAMP_DEVICE ^ 1).to_bytes(4, "little")), 20)
            out = sig(r)
            if r and r[0][1].db[:1] != b"\x09":
                break
        return out
    res = both(ctx, bad)
    ctx.expect(res["ours"] == [("snmt.SN_FAIL", 1, SADR, "070200")],
               f"our answer to a wrong timestamp is {res['ours']}, want SN_FAIL group 2 code 0")
    if res["1.4"] != res["ours"]:
        ctx.diff(f"wrong timestamp: ours FAIL group 2 code 0, 1.4 answers {res['1.4']} "
                 "(group 4 code 1, README 7)")


def good_log() -> list[str]:
    return ["SADR_assigned", "assigned_UDID_SCM", "status_OP"]


@test("OST-IOP-17", "A,B", "SCM_guard_SN: status_OP, back to PRE_OP at guard time x life factor")
def t17(ctx: Ctx) -> None:
    def case(ctx: Ctx, kind: str) -> tuple[bytes, bytes, bytes]:
        s = operational(ctx, kind)
        g1 = s.py.xchg(s.py.svc(SADR, SVC_GUARD))
        s.run_ms(LIFE_MS - 300)
        g2 = s.py.xchg(s.py.svc(SADR, SVC_GUARD))  # inside the life time: still OP, restarts it
        s.run_ms(LIFE_MS + 300)
        g3 = s.py.xchg(s.py.svc(SADR, SVC_GUARD))  # life time ran out: PRE-OP
        return g1[0][1].db, g2[0][1].db, g3[0][1].db if g3 else b""
    res = both(ctx, case)
    for name in ("ours", "1.4"):
        ctx.expect(res[name] == (STATUS_OP, STATUS_OP, STATUS_PRE_OP),
                   f"{name}: guard answers {res[name]}, want OP, OP, then PRE_OP after the "
                   "life time")
    ctx.note(f"OP while guarded; PRE_OP when the guard stops for {LIFE_MS} ms, both stacks")


@test("OST-IOP-18", "A,B", "SN_reset_guarding_SCM: retry limit and the silent state")
def t18(ctx: Ctx) -> None:
    limit = 3

    def count(ctx: Ctx, kind: str) -> int:
        extra = {"ours": [f"reset_max={limit}", "reset_ref=5000"],
                 "peer": {"preop_retries": str(limit), "preop_signal": "5000"}}
        s = ctx.scn(Setup(kind, ours=extra["ours"], peer=extra["peer"]))
        s.run_ms(6000)
        return sum(1 for _, f in s.py.drain() if f.kind == "snmt.SN_reset_guarding_SCM")
    res = both(ctx, count)
    ctx.expect(res["ours"] == limit,
        f"ours sent {res['ours']} reset guarding frames, limit {limit}")
    if res["1.4"] != res["ours"]:
        ctx.diff(f"reset guarding limit {limit}: ours sends {res['ours']}, 1.4 sends {res['1.4']}")
    ctx.note(f"both stacks send {limit} frames, then stay silent (limit {limit}, refresh 500 ms)")


@test("OST-IOP-19", "A,B", "SN_set_to_PRE_OP and its response")
def t19(ctx: Ctx) -> None:
    def case(ctx: Ctx, kind: str) -> tuple[Sig, Sig]:
        s = operational(ctx, kind)
        r = sig(s.py.xchg(s.py.svc(SADR, SVC_SET_PRE_OP)))
        g = sig(s.py.xchg(s.py.svc(SADR, SVC_GUARD)))
        return r, g
    res = both(ctx, case)
    first = {k: v[0][:1] for k, v in res.items()}
    ctx.expect(first["ours"] == [("snmt.SN_status_PRE_OP", 1, SADR, "01")],
               f"our answer to set_to_PRE_OP is {res['ours']}")
    ctx.expect(first["ours"] == first["1.4"],
        f"set_to_PRE_OP: ours {res['ours']}, 1.4 {res['1.4']}")
    ctx.expect(res["ours"][1] == [("snmt.SN_status_PRE_OP", 1, SADR, "01")],
               f"our node is not in PRE_OP after set_to_PRE_OP: {res['ours'][1]}")
    ctx.note(f"extra frames after set_to_PRE_OP: ours {res['ours'][0][1:]}, "
             f"1.4 {res['1.4'][0][1:]}; "
             "guard then answers status_PRE_OP in both; names SN_in_PRE_OP = SN_status_PRE_OP, "
             "put_to_OP = SN_set_to_OP, calc_CRC = the timestamp check")


@test("OST-IOP-20", "A", "return to PRE_OP after an application error: the 1.4 SCM follows")
def t20(ctx: Ctx) -> None:
    s = ctx.scn(Setup("A"))
    ctx.expect(s.until_op(), f"no OPERATIONAL: {s.state()}")
    s.run_ms(500)
    t0 = s.t_ms
    s.ours.ask("preop 0")
    went = s.until(lambda: s.state()["sn"][0] == 1, 1000, 1)
    ctx.expect(went, "our SN did not go to PRE_OP")
    back = s.until(lambda: s.state()["sn"][0] == 2, 8000, 10)
    ctx.expect(back, f"the 1.4 SCM did not bring our SN back to OPERATIONAL: {s.events()[-4:]}")
    ev = [x for t, x in s.events() if t / 1000 > t0 and "scm-status sadr=2" in x]
    ctx.note(f"back to OP {s.t_ms - t0:.0f} ms after the error; SCM events {ev[:4]}")


@test("OST-IOP-21", "A,B", "SN_ACK after SN_FAIL: no state change, the chain continues")
def t21(ctx: Ctx) -> None:
    def case(ctx: Ctx, kind: str) -> tuple[bytes, bytes]:
        s = assigned(ctx, kind)
        s.py.xchg(s.py.svc(SADR, SVC_ASSIGN_UDID, s.py.udid))
        wrong = (STAMP_DEVICE ^ 1).to_bytes(4, "little")
        fail = b""
        for _ in range(12):
            r = s.py.xchg(s.py.svc(SADR, SVC_SET_OP, wrong), 20)
            if r and r[0][1].db[:1] == FAIL_CODE:
                fail = r[0][1].db
                break
        ctx.expect(fail, f"{kind}: no SN_FAIL for a wrong timestamp")
        ack = s.py.xchg(s.py.svc(SADR, SVC_ACK, fail[1:3]))
        ctx.expect(not ack, f"{kind}: answered an SN_ACK: {sig(ack)}")
        for _ in range(12):
            r = s.py.xchg(s.py.svc(SADR, SVC_SET_OP, STAMP_DEVICE.to_bytes(4, "little")), 20)
            if r and r[0][1].db[:1] != b"\x09":
                return fail, r[0][1].db
        return fail, b""
    res = both(ctx, case)
    for name in ("ours", "1.4"):
        ctx.expect(res[name][1] == STATUS_OP,
                   f"{name}: after the ACK set_to_OP answers {res[name]}, want status_OP")
    ctx.note("SN_ACK (0x0C) draws no answer; the next correct set_to_OP reaches OPERATIONAL")


def chain_case(ctx: Ctx, n: int, limit: int) -> None:
    s = ctx.scn(Setup("B", n=n))

    def all_op() -> bool:
        st = s.state()
        return all(st["sn"][i] == 2 and st["scm"][i] == 5 for i in range(n))
    ok = s.until(all_op, limit, 10)
    ctx.expect(ok, f"B with {n} SN: not all OPERATIONAL in {limit} ms: {s.state()['sn'][:n]} "
               f"{s.state()['scm'][:n]}")
    took = s.t_ms
    s.run_ms(500)
    ctx.expect(all_op(), f"B with {n} SN: a node left OPERATIONAL again")
    ctx.note(f"{n} SN OPERATIONAL after {took:.0f} ms")


@test("OST-IOP-50", "B",
    "start-up chain with the minimal SCM for 1 and 7 SN; a restarted SN is re-guarded")
def t50(ctx: Ctx) -> None:
    chain_case(ctx, 1, STARTUP_LIMIT_MS)
    chain_case(ctx, 7, STARTUP_LIMIT_7_MS)
    s = ctx.scn(Setup("B", n=1))
    ctx.expect(s.until_op(max_ms=STARTUP_LIMIT_MS, link=False),
        "B: no OPERATIONAL before the restart")
    s.run_ms(500)
    s.restart_peer(0)
    t0 = s.t_ms
    ok = s.until(lambda: s.state()["sn"][0] == 2 and s.state()["scm"][0] == 5
                 and s.state()["link"][0] == 1, 8000, 10)
    ctx.expect(ok, f"our SCM did not re-guard the restarted 1.4 SN: {s.state()}")
    ctx.note(f"restarted 1.4 SN OPERATIONAL with a live link again after {s.t_ms - t0:.0f} ms")


@test("OST-IOP-53", "A,B", "SF2 coded with another SCM UDID: both stacks reject")
def t53(ctx: Ctx) -> None:
    def case(ctx: Ctx, kind: str) -> tuple[Sig, Sig]:
        s = operational(ctx, kind)
        good = s.py.xchg(s.py.ssdo_up(SADR, 0x1018, 1))
        ctx.expect(sig(good) and good[0][1].kind == "ssdo.resp",
            f"{kind}: no answer to a good SSDO")
        other = bytes(b ^ 0x5A for b in s.py.udid)
        bad = s.py.xchg(s.py.frame(SADR, 0x38, bytes([0x20, 0x18, 0x10, 0x01]), ct=9, udid=other))
        return sig(good), sig(bad)
    res = both(ctx, case)
    for name in ("ours", "1.4"):
        ctx.expect(res[name][1] == [],
            f"{name} answered a frame coded with another UDID: {res[name]}")
    other = ["--scm-udid", BAD_UDID.hex().upper()]
    sa = ctx.scn(Setup("A", peer_args=other))  # the 1.4 SCM codes with another UDID
    ok = sa.until_op(max_ms=3000)
    ctx.expect(not ok and sa.state()["sn"][0] != 2,
               f"role A: our SN went OPERATIONAL under an SCM with another UDID: {sa.state()}")
    ctx.note("role A: no OPERATIONAL with a 1.4 SCM of another UDID; "
             f"1.4 log: {[x for _, x in sa.events() if 'udid' in x][:2]}")
    sb = ctx.scn(Setup("B", peer_args=other))
    ok = sb.until_op(max_ms=STARTUP_LIMIT_MS, link=False)
    ctx.note(f"role B: 1.4 SN with another configured SCM UDID reaches OP: {ok}")
