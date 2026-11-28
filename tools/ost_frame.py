# SPDX-License-Identifier: MIT
# Copyright (c) 2026 MW Autonomous Systems (MW-AS)
"""Independent openSAFETY frame builder for the tests.

Purpose: build any frame, good or faulty, from fields and from the spec tables only (WDP 304
V1.5.0 Tab. 1 byte layout, Tab. 5 frame IDs, Tab. 8 CRC polynomials, App. 1). It never imports
or reads the C stack, so one wrong reading of the spec cannot hide on both sides. Conventions
the spec leaves open follow these decisions: the CRC covers the bytes
after the SDN XOR and before the SCM UDID coding; the CRC-16 is stored low byte first. Both can
be switched (`udid_before_crc`, `crc16_big_endian`) like the stack's interop switches.

Usage:
  ost_frame.py --selftest              App. 1 vectors and frame (OST-VER-05); exit 1 on failure
  ost_frame.py --golden OUTDIR         write golden_py/*.hex and golden_py_gen.h (C table)
  ost_frame.py --iop INDIR OUTDIR      check the 1.4 peer's golden frames (iop/golden) with this
                                       builder's CRC rules and write golden_iop_gen.h (C table)
  ost_frame.py --hex ADR SDN ID6 CT N  print one frame (payload 10 20 30 ..., UDID A0..A5)
Prints one status line.
"""

from __future__ import annotations

import argparse
import sys
from dataclasses import dataclass, field
from pathlib import Path

POLY_CRC8 = 0x12F  # Tab. 8, payload up to 8 byte
POLY_CRC8_APP1 = 0x1D5  # App. 1 example, sub frame 2 (conflict C1, tests only)
POLY_CRC16 = 0x1755B  # Tab. 8, payload above 8 byte, all services but slim SSDO
POLY_CRC16_APP1 = 0x15935  # App. 1 example, sub frame 1
CRC8_MAX_N = 8
UDID_LEN = 6
ADDR_MASK = 0x3FF
DEFAULT_UDID = bytes([0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5])
GOLDEN_SDN = 5
GOLDEN_ADR = 0x123
GOLDEN_CT = 0xBEEF


def crc(data: bytes, poly: int, width: int) -> int:
    """CRC of App. 1: MSB first, no reflection, init 0, no final XOR. Args: data, poly, width."""
    reg = 0
    top = 1 << (width - 1)
    mask = (1 << width) - 1
    for b in data:
        reg ^= b << (width - 8)
        for _ in range(8):
            reg = ((reg << 1) ^ poly) & mask if reg & top else (reg << 1) & mask
    return reg


@dataclass
class Frame:
    """Fields of one frame, host values."""

    adr: int
    sdn: int
    id6: int
    ct: int
    payload: bytes
    tadr: int = 0
    tr: int = 0
    udid: bytes = DEFAULT_UDID
    sf2_payload: bytes | None = None  # a differing copy in sub frame 2 (compare fault)
    crc1_xor: int = 0  # XORed into CRC 1 after computing (a wrong CRC on request)
    crc2_xor: int = 0
    poly1: int | None = None
    poly2: int | None = None
    udid_before_crc: bool = False
    crc16_big_endian: bool = False
    extra: dict[str, int] = field(default_factory=dict)


def _crc_bytes(value: int, n: int, big_endian: bool) -> bytes:
    """CRC value as 1 byte or 2 bytes (low byte first unless big_endian)."""
    if n <= CRC8_MAX_N:
        return bytes([value & 0xFF])
    lo, hi = value & 0xFF, value >> 8
    return bytes([hi, lo]) if big_endian else bytes([lo, hi])


def build(f: Frame) -> bytes:
    """Build the datagram: sub frame 1 then sub frame 2 (Tab. 1). Returns: the bytes."""
    n = len(f.payload)
    p2 = f.payload if f.sf2_payload is None else f.sf2_payload
    short = n <= CRC8_MAX_N
    poly1 = f.poly1 or (POLY_CRC8 if short else POLY_CRC16)
    poly2 = f.poly2 or poly1
    width = 8 if short else 16
    sf1 = bytes([f.adr & 0xFF, ((f.id6 & 0x3F) << 2) | ((f.adr >> 8) & 3), n, f.ct & 0xFF])
    sf1 += f.payload
    sf1 += _crc_bytes(crc(sf1, poly1, width) ^ f.crc1_xor, n, f.crc16_big_endian)
    x = (f.adr ^ f.sdn) & ADDR_MASK  # SDN XOR on the 10 bit ADR
    sf2 = bytes([x & 0xFF, ((f.id6 & 0x3F) << 2) | ((x >> 8) & 3), (f.ct >> 8) & 0xFF,
                 f.tadr & 0xFF, ((f.tr & 0x3F) << 2) | ((f.tadr >> 8) & 3)])
    sf2 += p2
    # Reason: ID bits 7..5 are the type: 110 SPDO and 111 SSDO are coded, 101 SNMT is not.
    coded = (f.id6 >> 3) in (0b110, 0b111)
    if coded and f.udid_before_crc:
        sf2 = _xor_udid(sf2, f.udid)
    sf2 += _crc_bytes(crc(sf2, poly2, width) ^ f.crc2_xor, n, f.crc16_big_endian)
    if coded and not f.udid_before_crc:
        sf2 = _xor_udid(sf2, f.udid)
    return sf1 + sf2


def _xor_udid(sf2: bytes, udid: bytes) -> bytes:
    """XOR the UDID onto the first six bytes of a sub frame 2."""
    out = bytearray(sf2)
    for i in range(min(UDID_LEN, len(out))):
        out[i] ^= udid[i]
    return bytes(out)


def payload_steps(n: int) -> bytes:
    """Golden payload 10 20 30 ... (steps of 0x10, wraps). Args: n."""
    return bytes((0x10 * (i + 1)) & 0xFF for i in range(n))


# Golden cases: name, adr, sdn, id6, ct, n, tadr, tr, udid-coded or not follows the id6.
GOLDEN: tuple[tuple[str, int, int, int, int, int, int, int], ...] = (
    ("spdo_data_cmd", 0x020, GOLDEN_SDN, 0x31, 0x1234, 9, 0, 0),
    ("spdo_data_sts", 0x021, GOLDEN_SDN, 0x31, 0xFFFF, 12, 0, 0),
    ("spdo_data_invalid", 0x020, GOLDEN_SDN, 0x30, 0x0000, 9, 0, 0),
    ("spdo_treq_cmd", 0x010, GOLDEN_SDN, 0x32, 0x0102, 9, 0x20, 17),
    ("spdo_tres_sts", 0x020, GOLDEN_SDN, 0x35, 0x8000, 12, 0x10, 63),
    ("spdo_tres_tadr_hi", 0x3FF, 1023, 0x35, 0x7FFF, 12, 0x3FE, 5),
    ("n0_spdo", GOLDEN_ADR, GOLDEN_SDN, 0x30, GOLDEN_CT, 0, 0, 0),
    ("n1_spdo", GOLDEN_ADR, GOLDEN_SDN, 0x30, GOLDEN_CT, 1, 0, 0),
    ("n8_spdo", GOLDEN_ADR, GOLDEN_SDN, 0x30, GOLDEN_CT, 8, 0, 0),
    ("n9_spdo", GOLDEN_ADR, GOLDEN_SDN, 0x30, GOLDEN_CT, 9, 0, 0),
    ("n16_spdo", GOLDEN_ADR, GOLDEN_SDN, 0x30, GOLDEN_CT, 16, 0, 0),
    ("snmt_uncoded", 0x001, GOLDEN_SDN, 0x2F, 0x0000, 7, 0x002, 0),
    ("ssdo_request", 0x020, GOLDEN_SDN, 0x38, 0x00A5, 8, 0x001, 0),
    ("ssdo_response", 0x001, GOLDEN_SDN, 0x39, 0x00A5, 12, 0x020, 0),
)


def golden_frames() -> list[tuple[str, Frame, bytes]]:
    """Build every golden case. Returns: (name, fields, bytes) list."""
    out: list[tuple[str, Frame, bytes]] = []
    for name, adr, sdn, id6, ct, n, tadr, tr in GOLDEN:
        fr = Frame(adr, sdn, id6, ct, payload_steps(n), tadr, tr)
        out.append((name, fr, build(fr)))
    return out


def selftest() -> list[str]:
    """OST-VER-05: App. 1 vectors, App. 1 frame, wrong-CRC option, flip and UDID rules."""
    bad: list[str] = []
    sf1 = bytes([0x23, 0xC8, 0x08, 0x34, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88])
    sf2 = bytes([0x22, 0xC8, 0x12, 0x56, 0x30, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88])
    for name, data, poly, w, want in (
        ("sf1 crc8", sf1, 0x12F, 8, 0x3C), ("sf2 crc8", sf2, 0x1D5, 8, 0x4F),
        ("sf1 crc16", sf1, 0x15935, 16, 0x0374), ("sf2 crc16", sf2, 0x1755B, 16, 0x7031),
    ):
        got = crc(data, poly, w)
        if got != want:
            bad.append(f"App. 1 {name}: got {got:#x} want {want:#x}")
    # The App. 1 frame (SPDO ID 0x32 with TR 12, SDN 1, n 8) built by the frame function.
    app1 = Frame(0x23, 1, 0x32, 0x1234, sf1[4:], tadr=0x56, tr=0x0C, poly1=0x12F, poly2=0x1D5,
                 udid=bytes(UDID_LEN))
    raw = build(app1)
    if raw != sf1 + bytes([0x3C]) + sf2 + bytes([0x4F]):
        bad.append(f"App. 1 frame differs: {raw.hex()}")
    wrong = build(Frame(0x23, 1, 0x32, 0x1234, sf1[4:], tadr=0x56, tr=0x0C, poly1=0x12F,
                        poly2=0x12F, crc1_xor=0x5A, udid=bytes(UDID_LEN)))
    good = build(Frame(0x23, 1, 0x32, 0x1234, sf1[4:], tadr=0x56, tr=0x0C, poly1=0x12F,
                       poly2=0x12F, udid=bytes(UDID_LEN)))
    if wrong[12] != good[12] ^ 0x5A or wrong[:12] != good[:12] or wrong[13:] != good[13:]:
        bad.append("wrong-CRC option did not change exactly CRC 1")
    f9 = Frame(0x123, 5, 0x30, 0xBEEF, payload_steps(9), udid=DEFAULT_UDID)
    a, b = build(f9), build(Frame(0x123, 5, 0x30, 0xBEEF, payload_steps(9), udid=bytes(6)))
    if len(a) != 31 or a[:15] != b[:15]:
        bad.append("CMD length or sub frame 1 wrong")
    if bytes(x ^ y for x, y in zip(a[15:21], b[15:21], strict=True)) != DEFAULT_UDID:
        bad.append("UDID is not XORed on the first six bytes of sub frame 2")
    if len(build(Frame(0x123, 5, 0x30, 0xBEEF, payload_steps(12)))) != 37:
        bad.append("STS length is not 37")
    return bad


def write_golden(out: Path) -> int:
    """Write the golden .hex files and the C table header. Args: out directory."""
    out.mkdir(parents=True, exist_ok=True)
    rows: list[str] = []
    cases = golden_frames()
    for name, fr, raw in cases:
        (out / f"{name}.hex").write_text(
            f"# {name}: adr={fr.adr:#x} sdn={fr.sdn} id6={fr.id6:#04x} ct={fr.ct:#06x} "
            f"n={len(fr.payload)} tadr={fr.tadr:#x} tr={fr.tr} udid={fr.udid.hex()}\n"
            f"{raw.hex(' ')}\n"
        )
        pl = ", ".join(f"0x{b:02x}u" for b in fr.payload) or "0"
        by = ", ".join(f"0x{b:02x}u" for b in raw)
        ud = ", ".join(f"0x{b:02x}u" for b in fr.udid)
        rows.append(
            f'    {{"{name}", {fr.adr:#x}u, {fr.sdn}u, {fr.id6:#x}u, {fr.ct:#x}u, '
            f"{len(fr.payload)}u, {fr.tadr:#x}u, {fr.tr}u,\n     {{{ud}}},\n"
            f"     {{{pl}}},\n     {len(raw)}u, {{{by}}}}},"
        )
    (out / "golden_py_gen.h").write_text(
        "/* SPDX-License-Identifier: MIT\n * Copyright (c) 2026 MW Autonomous Systems (MW-AS)\n"
        " * GENERATED by tools/ost_frame.py --golden; do not edit. Golden frames built by the\n"
        " * independent Python builder. Checked in. */\n"
        "#ifndef GOLDEN_PY_GEN_H\n#define GOLDEN_PY_GEN_H\n\n#include <stdint.h>\n\n"
        "#define GPY_PAYLOAD_MAX 16u\n#define GPY_FRAME_MAX 48u\n\n"
        "typedef struct {\n    const char *name;\n    uint16_t adr;\n    uint16_t sdn;\n"
        "    uint8_t id6;\n    uint16_t ct;\n    uint8_t n;\n    uint16_t tadr;\n"
        "    uint8_t tr;\n    uint8_t udid[6];\n    uint8_t db[GPY_PAYLOAD_MAX];\n"
        "    uint8_t len;\n    uint8_t bytes[GPY_FRAME_MAX];\n} gpy_case_t;\n\n"
        "static const gpy_case_t gpy_cases[] = {\n" + "\n".join(rows) + "\n};\n"
        f"#define GPY_COUNT {len(cases)}u\n\n#endif /* GOLDEN_PY_GEN_H */\n"
    )
    return len(cases)


IOP_SDN = 1  # fixed values of the 1.4 peer (iop/golden/README.md)
IOP_UDID = bytes([0x02, 0x00, 0x00, 0x00, 0x00, 0x01])
IOP_FRAME_MAX = 48
SLIM_SSDO_IDS = (0x3A, 0x3B)  # Tab. 5: 111010, 111011


def check_frame(raw: bytes, udid: bytes) -> str:
    """Check both CRCs of a datagram under this builder's rules. Returns: "" or the fault."""
    if len(raw) < 11:
        return "too short"
    n = raw[2]
    cb = 1 if n <= CRC8_MAX_N else 2
    poly, width = (POLY_CRC8, 8) if n <= CRC8_MAX_N else (POLY_CRC16, 16)
    s1 = n + 4 + cb
    if len(raw) != 2 * n + 11 + (2 if cb == 2 else 0):
        return "length does not fit LE"
    if raw[s1 - cb : s1] != _crc_bytes(crc(raw[: s1 - cb], poly, width), n, False):
        return "CRC 1"
    sf2 = raw[s1:]
    if (raw[1] >> 5) in (0b110, 0b111):
        sf2 = _xor_udid(sf2, udid)  # SPDO and SSDO are coded
    if sf2[-cb:] != _crc_bytes(crc(sf2[:-cb], poly, width), n, False):
        return "CRC 2"
    return ""


def write_iop(indir: Path, out: Path) -> int:
    """Check the peer's frames and write the C table of the distinct ones. Returns: count."""
    frames: dict[str, None] = {}
    bad: list[str] = []
    for f in sorted(indir.glob("*.hex")):
        if f.name.startswith("crc_"):
            continue
        for line in f.read_text().splitlines():
            line = line.strip()
            if line and not line.startswith("#") and len(line) <= 2 * IOP_FRAME_MAX:
                if (bytes.fromhex(line)[1] >> 2) in SLIM_SSDO_IDS:
                    continue  # slim SSDO has no payload in sub frame 2: not in the subset (NO)
                err = check_frame(bytes.fromhex(line), IOP_UDID)
                if err:
                    bad.append(f"{f.name}: {err}: {line}")
                frames[line] = None
    if bad:
        print("\n".join(bad))
        return -1
    rows = [
        f"    {{{len(h) // 2}u, {{{', '.join(f'0x{b:02x}u' for b in bytes.fromhex(h))}}}}},"
        for h in frames
    ]
    out.mkdir(parents=True, exist_ok=True)
    (out / "golden_iop_gen.h").write_text(
        "/* SPDX-License-Identifier: MIT\n * Copyright (c) 2026 MW Autonomous Systems (MW-AS)\n"
        " * GENERATED by tools/ost_frame.py --iop; do not edit. Frames the openSAFETY 1.4 stack\n"
        " * sent (the iop/golden hex files), distinct, wire order.\n"
        " * SDN 1, SCM UDID 02 00 00 00 00 01. */\n"
        "#ifndef GOLDEN_IOP_GEN_H\n#define GOLDEN_IOP_GEN_H\n\n#include <stdint.h>\n\n"
        f"#define GIOP_FRAME_MAX {IOP_FRAME_MAX}u\n#define GIOP_SDN {IOP_SDN}u\n\n"
        "typedef struct {\n    uint8_t len;\n    uint8_t bytes[GIOP_FRAME_MAX];\n} giop_case_t;\n\n"
        "static const giop_case_t giop_cases[] = {\n" + "\n".join(rows) + "\n};\n"
        f"#define GIOP_COUNT {len(frames)}u\n\n#endif /* GOLDEN_IOP_GEN_H */\n"
    )
    return len(frames)


def main() -> int:
    """Entry point. Returns: exit status."""
    ap = argparse.ArgumentParser(description="independent openSAFETY frame builder")
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--golden", type=Path, metavar="OUTDIR")
    ap.add_argument("--hex", nargs=5, metavar=("ADR", "SDN", "ID6", "CT", "N"))
    ap.add_argument("--iop", nargs=2, type=Path, metavar=("INDIR", "OUTDIR"))
    a = ap.parse_args()
    if a.iop:
        n = write_iop(a.iop[0], a.iop[1])
        print(f"ost_frame: {n} distinct 1.4 frames checked and written" if n >= 0
              else "ost_frame: 1.4 frames FAILED the CRC rules")
        return 0 if n >= 0 else 1
    if a.hex:
        adr, sdn, id6, ct, n = (int(v, 0) for v in a.hex)
        print(build(Frame(adr, sdn, id6, ct, payload_steps(n))).hex(" "))
        return 0
    bad = selftest()
    for b in bad:
        print("FAIL " + b)
    if a.golden:
        if bad:
            return 1
        print(f"ost_frame: {write_golden(a.golden)} golden frames written to {a.golden}")
        return 0
    print(f"ost_frame: selftest {'FAILED' if bad else 'ok'} ({len(bad)} failures)")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
