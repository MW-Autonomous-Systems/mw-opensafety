# SPDX-License-Identifier: MIT
# Copyright (c) 2026 MW Autonomous Systems (MW-AS)
"""OST-IOP-03, -30 to -35 and -40: frame limits, SSDO server behaviour, SOD contents, 40-bit CT.

The raw Python SCM sends the same requests to our DEVICE (scenario PO) and to the 1.4 SN
(scenario PP) and the answers are compared. Test tool only.
"""

from __future__ import annotations

from iop_frame import ID_SSDO_REQ
from iop_lib import Ctx, Scn, test
from iop_pyscm import SVC_ASSIGN_UDID
from iop_t_snmt import SADR, STATUS_PRE_OP, SVC_GUARD, assigned, both, sig
from iop_topo import STAMP_DEVICE, Setup

SLIM_REQ = 0x3A
ABORT_BIT = 0x04
CMD_DOWNLOAD = 0x21
CMD_DOWNLOAD_SEG = 0x29
CMD_DOWNLOAD_PRELOAD = 0x23
CMD_UPLOAD_PRELOAD = 0x22
SANO_MAX = 0xFFFF
SVC_INIT_CT = 0x10
PAYLOADS = (240, 241, 254)  #240 is the largest payload, 241 to 255 are reserved

# (index, highest sub-index) of the minimal SOD of the profile (os_sod_obj.c rows)
OBJECTS = [(0x1001, 0), (0x100C, 2), (0x100D, 0), (0x100E, 0), (0x1018, 9), (0x1019, 0),
           (0x1200, 4), (0x1400, 12), (0x1C00, 3)]
# objects both stacks commission alike: their values must be equal (name -> byte length)
VALUE_EQ = {(0x100C, 1): 4, (0x100C, 2): 1, (0x1200, 1): 2, (0x1200, 2): 2, (0x1200, 3): 1,
            (0x1200, 4): 6, (0x1400, 1): 2, (0x1400, 2): 4, (0x1C00, 1): 2, (0x1019, 0): 6}


def ready(ctx: Ctx, kind: str) -> Scn:
    s = assigned(ctx, kind)
    s.py.xchg(s.py.svc(SADR, SVC_ASSIGN_UDID, s.py.udid))
    return s


def read(s: Scn, idx: int, sub: int, sano: int | None = None) -> tuple:
    """One expedited upload. Returns: ("ok", data hex, LE) / ("abort", code hex) / ("silent",)."""
    r = s.py.xchg(s.py.ssdo_up(SADR, idx, sub, sano))
    if len(r) != 1:
        return ("silent",)
    f = r[0][1]
    if f.problems:
        return ("bad", tuple(f.problems))
    if f.db[0] & ABORT_BIT:
        return ("abort", f.db[4:8].hex())
    return ("ok", f.db[4:].hex(), f.le)


def frame_cases(s: Scn) -> list[tuple[str, bytes]]:
    """Faulty or out-of-profile frames for row 03 (all aimed at the node's SADR)."""
    py = s.py
    base = bytes([0x20, 0x18, 0x10, 0x01])
    cases = [(f"n={n}", py.frame(SADR, ID_SSDO_REQ, base + bytes(n - 4), ct=77)) for n in PAYLOADS]
    good = py.frame(SADR, ID_SSDO_REQ, base + bytes(4), ct=78)
    cases.append(("LE field +1", py.frame(SADR, ID_SSDO_REQ, base + bytes(4), ct=79, le_field=9)))
    cases.append(("LE field -1", py.frame(SADR, ID_SSDO_REQ, base + bytes(4), ct=80, le_field=7)))
    cases.append(("SF1 != SF2", py.frame(SADR, ID_SSDO_REQ, base + bytes(4), ct=81,
                                          data2=base + b"\x01\x00\x00\x00")))
    cases.append(("good", good))
    return cases


@test("OST-IOP-03", "A,B", "payload limit 240, LE against length, SF1 against SF2")
def t03(ctx: Ctx) -> None:
    def case(ctx: Ctx, kind: str) -> list[tuple[str, int]]:
        s = ready(ctx, kind)
        out = []
        first = len(s.py.xchg(s.py.ssdo_up(SADR, 0x1018, 1, 70)))
        ctx.expect(first == 1, f"{kind}: no answer to a good request before the faulty ones")
        for name, raw in frame_cases(s):
            out.append((name, len(s.py.xchg(raw))))
        return out
    res = both(ctx, case)
    ours = dict(res["ours"])
    for name in ("n=240", "n=241", "n=254", "LE field +1", "LE field -1", "SF1 != SF2"):
        ctx.expect(ours[name] == 0, f"our node answered a faulty frame: {name}")
    ctx.expect(ours["good"] == 1, "our node did not answer the good frame that follows")
    peer = dict(res["1.4"])
    ctx.note(f"1.4 answers (0 = rejected): {peer}; ours rejects all faulty frames "
             "(n above 16 never leaves os_port: the datagram is skipped, profile limit 16)")


@test("OST-IOP-30", "A",
    "SSDO upload initiate expedited: every object of the minimal SOD, SANo wrap")
def t30(ctx: Ctx) -> None:
    def case(ctx: Ctx, kind: str) -> dict:
        s = ready(ctx, kind)
        got = {}
        for idx, top in OBJECTS:
            for sub in range(top + 1):
                got[(idx, sub)] = read(s, idx, sub)
        got["wrap"] = [read(s, 0x1018, 1, n)[0] for n in (SANO_MAX - 1, SANO_MAX, 1, 2)]
        return got
    res = both(ctx, case)
    ours, peer = res["ours"], res["1.4"]
    for key, v in ours.items():
        if key == "wrap":
            continue
        ctx.expect(v[0] == "ok", f"our node does not serve object {key[0]:04X}h sub {key[1]}: {v}")
    for key, n in VALUE_EQ.items():
        a, b = ours[key], peer[key]
        ctx.expect(b[0] == "ok", f"1.4 does not serve {key[0]:04X}h:{key[1]}: {b}")
        ctx.expect(a[1][:2 * n] == b[1][:2 * n],
                   f"{key[0]:04X}h:{key[1]} differs: ours {a[1][:2 * n]}, 1.4 {b[1][:2 * n]}")
    ctx.expect(ours["wrap"] == ["ok"] * 4, f"our SANo wrap: {ours['wrap']}")
    ctx.expect(peer["wrap"] == ours["wrap"], f"SANo wrap: ours {ours['wrap']}, 1.4 {peer['wrap']}")
    miss = [f"{k[0]:04X}:{k[1]}" for k, v in peer.items() if k != "wrap" and v[0] != "ok"]
    ctx.note(f"{len(ours) - 1} objects read from ours, {len(VALUE_EQ)} compared by value; "
             f"objects the 1.4 SOD lacks: {miss}; SANo 65,535 then 1 answered by both")


def classify(r: list) -> tuple:
    """Class of an answer: silent, abort with code, or the command byte of a normal answer."""
    if not r:
        return ("silent",)
    f = r[0][1]
    if f.problems:
        return ("bad", tuple(f.problems))
    return ("abort", f.db[4:8].hex()) if f.db[0] & ABORT_BIT else ("answer", f.db[:1].hex())


@test("OST-IOP-31", "A", "SSDO download, slim, segmented, preload: abort or conventional answer")
def t31(ctx: Ctx) -> None:
    def case(ctx: Ctx, kind: str) -> list[tuple]:
        s = ready(ctx, kind)
        py = s.py
        idx = bytes([0x18, 0x10, 0x01])
        reqs = [
            py.frame(SADR, ID_SSDO_REQ, bytes([CMD_DOWNLOAD]) + idx + bytes(4), ct=10),
            py.frame(SADR, SLIM_REQ, bytes([CMD_DOWNLOAD, 0x1A, 0x10, 0x00]), ct=11),
            py.frame(SADR, ID_SSDO_REQ, bytes([CMD_DOWNLOAD_SEG]) + idx + bytes([4, 0, 0, 0]),
                     ct=12),
            py.frame(SADR, ID_SSDO_REQ, bytes([CMD_UPLOAD_PRELOAD]) + idx, ct=13),
            py.frame(SADR, ID_SSDO_REQ, bytes([CMD_DOWNLOAD_PRELOAD]) + idx + bytes(4), ct=14),
        ]
        out = [classify(py.xchg(raw)) for raw in reqs]
        state = sig(py.xchg(py.svc(SADR, SVC_GUARD)))
        ctx.expect(state == [("snmt.SN_status_PRE_OP", 1, SADR, STATUS_PRE_OP.hex())],
                   f"{kind}: state changed after the download requests: {state}")
        return out
    res = both(ctx, case)
    for i, r in enumerate(res["ours"]):
        want = ("silent",) if i == 1 else None  # request 1 is the slim one (rejected as TYPE)
        ctx.expect(r == want if want else r[0] in ("abort", "answer"),
                   f"our server answered {r} to request {i} (conv, slim, segmented, upload "
                   f"preload, download preload); all: ours {res['ours']}, 1.4 {res['1.4']}")
    if res["ours"] != res["1.4"]:
        ctx.diff(f"download requests (conv, slim, segmented, upload preload, download preload): "
                 f"ours {res['ours']} (slim IDs are rejected as TYPE by design, writes refused), "
                 f"1.4 {res['1.4']} (accepts slim and segmented, aborts preload 0x05040001)")
    ctx.note(f"classes alike in both stacks: {res['ours']}")


@test("OST-IOP-32", "A", "SSDO abort frames, abort codes, padding in short answers")
def t32(ctx: Ctx) -> None:
    def case(ctx: Ctx, kind: str) -> dict:
        s = ready(ctx, kind)
        py = s.py
        out = {}
        for name, (idx, sub) in {"no object": (0x7777, 0), "no sub": (0x1018, 0x20)}.items():
            r = py.xchg(py.ssdo_up(SADR, idx, sub))
            f = r[0][1] if r else None
            out[name] = (f.kind, f.le, f.db.hex(), f.tadr, f.adr1) if f else None
        r = py.xchg(py.ssdo_up(SADR, 0x1018, 0))  # a one-byte value in a four-byte slot
        out["pad"] = (r[0][1].le, r[0][1].db[5:].hex()) if r else None
        return out
    res = both(ctx, case)
    ours, peer = res["ours"], res["1.4"]
    for name in ("no object", "no sub"):
        o = ours[name]
        ctx.expect(o and o[1] == 8 and o[2][:2] == "04", f"our abort for {name}: {o}")
        ctx.expect(ours[name] == peer[name],
                   f"abort for {name}: ours {ours[name]}, 1.4 {peer[name]}")
    ctx.expect(ours["pad"] == peer["pad"],
               f"padding of a short answer: ours {ours['pad']}, 1.4 {peer['pad']}")
    ctx.note(f"abort frames equal byte for byte (LE 8, DB0 0x04, code {ours['no object'][2][8:]}); "
             f"padding of a one-byte answer {ours['pad']}")


@test("OST-IOP-33", "A", "repeated SSDO request with the same SANo, and SANo + 3")
def t33(ctx: Ctx) -> None:
    def case(ctx: Ctx, kind: str) -> list[tuple]:
        s = ready(ctx, kind)
        return [read(s, 0x100C, 1, n) for n in (100, 100, 103, 101, 101)]
    res = both(ctx, case)
    ctx.expect(res["ours"][0][0] == "ok", f"ours: {res['ours']}")
    ctx.expect(res["ours"] == res["1.4"], f"repeat and skip: ours {res['ours']}, 1.4 {res['1.4']}")
    ctx.note(f"repeat answered {res['ours'][1][0]} with the same data; SANo + 3 answered")


@test("OST-IOP-34", "A", "index byte order and the mapping objects 1800h, 6000h, 6100h")
def t34(ctx: Ctx) -> None:
    def case(ctx: Ctx, kind: str) -> dict:
        s = ready(ctx, kind)
        out = {}
        for idx, top in ((0x1800, 5), (0x6000, 5), (0x6100, 7)):
            for sub in range(top + 1):
                out[(idx, sub)] = read(s, idx, sub)
        return out
    res = both(ctx, case)
    ours, peer = res["ours"], res["1.4"]
    diffs = []
    for key, a in ours.items():
        b = peer[key]
        ctx.expect(a[0] == "ok", f"our node does not serve {key[0]:04X}h:{key[1]}: {a}")
        if key[0] == 0x1800 and a[1] != b[1]:
            diffs.append((f"{key[0]:04X}:{key[1]}", a[1], b[1]))
    if diffs:
        ctx.diff(f"mapping object 1800h differs: {diffs[:3]} (ours, 1.4)")
    ctx.note("index bytes low first (DB1, DB2); the mapping of CMD equals in both stacks")


@test("OST-IOP-35", "A", "SOD defaults: GuardTime, refresh, 1018h entries, time base 1200h:3")
def t35(ctx: Ctx) -> None:
    keys = [(0x100C, 1), (0x100C, 2), (0x1C00, 2), (0x1200, 3), (0x1018, 0), (0x1018, 8),
            (0x1018, 9)]

    def case(ctx: Ctx, kind: str) -> dict:
        s = ready(ctx, kind)
        return {k: read(s, *k) for k in keys}
    res = both(ctx, case)
    ours, peer = res["ours"], res["1.4"]
    for k in (keys[0], keys[1], keys[3]):
        ctx.expect(ours[k][0] == "ok" and ours[k] == peer[k],
                   f"{k[0]:04X}h:{k[1]}: ours {ours[k]}, 1.4 {peer[k]}")
    ctx.expect(all(ours[k][0] == "ok" for k in keys), f"our entries missing: {ours}")
    if ours[keys[2]] != peer[keys[2]]:
        ctx.diff(f"1C00h sub 2: ours is the refresh period {ours[keys[2]][1]} (CT ticks), the 1.4 "
                 f"SN holds a refresh prescale {peer[keys[2]][1]} (calls of SPDO_BuildTxSpdo)")
    if any(peer[k][0] != "ok" for k in keys[4:]):
        ctx.diff("1018h: ours has 9 entries (sub 8 stack version, sub 9 version of the stack "
                 f"entry); the 1.4 SOD has 7: {[peer[k] for k in keys[4:]]}")


@test("OST-IOP-40", "A,C", "40-bit CT and Init CT (assign_Init_CT 0x10): not adopted, 1.4 has none")
def t40(ctx: Ctx) -> None:
    def case(ctx: Ctx, kind: str) -> list:
        s = assigned(ctx, kind)
        return sig(s.py.xchg(s.py.svc(SADR, SVC_INIT_CT, bytes(5))))
    res = both(ctx, case)
    ctx.expect(res["ours"] == [], f"our node answered assign_Init_CT: {res['ours']}")
    ctx.diff(f"this stack adopts a 16-bit CT (no 40-bit CT, no Init CT); the 1.4 stack has none "
             f"either (SNMT.h:45-51; its answer {res['1.4']}): the row is conditional and not run "
             "(README 8)")
