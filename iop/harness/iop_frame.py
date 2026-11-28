# SPDX-License-Identifier: MIT
# Copyright (c) 2026 MW Autonomous Systems (MW-AS)
"""Independent openSAFETY frame decoder and encoder of the interop harness (spec V1.5.0 5.1, 5.3).

Written from the spec and from the golden frames of the 1.4 peer, not from our C code, so a test
that decodes a frame of our node with it checks the C code. Wire order: sub frame ONE, then sub
frame TWO. CRC-8 polynomial 0x2F for both sub frames, CRC-16 0x755B (0x5935 for SLIM SSDO), low
byte first on the wire (findings 1 to 3 of README "1.4 against V1.5.0"). Test tool only.
"""

from __future__ import annotations

from dataclasses import dataclass, field

SF1_HDR = 4  # ADR lo, ID<<2 | ADR hi, LE, CT lo
SF2_HDR = 5  # ADR^SDN lo, ID<<2 | hi, CT hi, TADR lo, TR<<2 | TADR hi
LE_SHORT_MAX = 8  # CRC-8 up to this many data bytes, CRC-16 above (Tab. 7)
UDID_BYTES = 6  # first bytes of sub frame TWO coded with the SCM UDID (5.1.2.6.1)
POLY8 = 0x2F
POLY16 = 0x755B
POLY16_SLIM = 0x5935
ID_SHIFT = 2
ADR_MASK = 0x3FF
HI_MASK = 0x03
HI_SHIFT = 8
TR_SHIFT = 2

# frame IDs (6 bit), spec 5.1.2.2 Tab. 5, and the 1.4 golden README
ID_SNMT_REQ_UDID = 0x28
ID_SNMT_RESP_UDID = 0x29
ID_SNMT_ASSIGN_SADR = 0x2A
ID_SNMT_SADR_ASSIGNED = 0x2B
ID_SNMT_SVC_REQ = 0x2C
ID_SNMT_SVC_RESP = 0x2D
ID_SNMT_RESET_GUARD = 0x2F
RESET_GUARD_SDN = 1
ID_SSDO_REQ = 0x38
ID_SSDO_RESP = 0x39
ID_SPDO = 0x30
SPDO_MASK = 0x38
SSDO_MASK = 0x3C
SPDO_TYPE_MASK = 0x06
SPDO_TREQ = 0x02
SPDO_TRES = 0x04
SLIM_ID_MASK = 0x3A
SPDO_CONN_VALID = 0x01  # bit 2 of the 8 bit ID field = bit 0 of the 6 bit ID (Tab. 9, 5.2.1)

SNMT_SVC = {
    0x00: "SN_set_to_PRE_OP", 0x01: "SN_status_PRE_OP", 0x02: "SN_set_to_OP",
    0x03: "SN_status_OP", 0x04: "SCM_set_to_STOP", 0x05: "assigned_additional_SADR",
    0x06: "SCM_set_to_OP", 0x07: "SN_FAIL", 0x08: "SCM_guard_SN", 0x09: "SN_busy",
    0x0A: "assign_additional_SADR", 0x0C: "SN_ACK", 0x0E: "assign_UDID_SCM",
    0x0F: "assigned_UDID_SCM", 0x10: "assign_Init_CT", 0x11: "assigned_Init_CT",
}
SNMT_OTHER = {
    ID_SNMT_REQ_UDID: "Request_UDID", ID_SNMT_RESP_UDID: "Response_UDID",
    ID_SNMT_ASSIGN_SADR: "Assign_SADR", ID_SNMT_SADR_ASSIGNED: "SADR_assigned",
    ID_SNMT_RESET_GUARD: "SN_reset_guarding_SCM",
}


def crc8(data: bytes, poly: int = POLY8) -> int:
    """CRC-8, MSB first, seed 0, no reflection, no final XOR (5.1.2.6.1)."""
    c = 0
    for b in data:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ poly) & 0xFF if c & 0x80 else (c << 1) & 0xFF
    return c


def crc16(data: bytes, poly: int = POLY16) -> int:
    """CRC-16, MSB first, seed 0, no reflection, no final XOR."""
    c = 0
    for b in data:
        c ^= b << 8
        for _ in range(8):
            c = ((c << 1) ^ poly) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF
    return c


def crc_of(body: bytes, le: int, slim: bool = False) -> bytes:
    """CRC bytes of a sub frame body, as they stand on the wire (CRC-16 low byte first)."""
    if le <= LE_SHORT_MAX:
        return bytes([crc8(body)])
    return crc16(body, POLY16_SLIM if slim else POLY16).to_bytes(2, "little")


def is_slim(fid: int) -> bool:
    """SLIM SSDO frame IDs (bits 5..1 of the 6 bit ID set, as the 1.4 stack tests it)."""
    return (fid & SLIM_ID_MASK) == SLIM_ID_MASK


def udid_coded(fid: int) -> bool:
    """Frames whose sub frame TWO carries the SCM UDID coding: SPDO and SSDO, not SNMT."""
    return (fid & SPDO_MASK) == ID_SPDO or (fid & SSDO_MASK) == ID_SSDO_REQ


@dataclass
class Frame:
    """A decoded frame. `ok` lists problems found while decoding (empty = well formed)."""

    raw: bytes
    adr1: int = 0
    fid: int = 0
    le: int = 0
    ct_lo: int = 0
    db: bytes = b""
    adr2: int = 0
    id2: int = 0
    ct_hi: int = 0
    tadr: int = 0
    tr: int = 0
    db2: bytes = b""
    sdn: int = 0
    problems: list[str] = field(default_factory=list)

    @property
    def ct(self) -> int:
        return (self.ct_hi << 8) | self.ct_lo

    @property
    def kind(self) -> str:
        f = self.fid
        if f in SNMT_OTHER:
            return "snmt." + SNMT_OTHER[f]
        if f in (ID_SNMT_SVC_REQ, ID_SNMT_SVC_RESP) and self.db:
            return "snmt." + SNMT_SVC.get(self.db[0], f"svc{self.db[0]:02X}")
        if (f & SPDO_MASK) == ID_SPDO:
            t = f & SPDO_TYPE_MASK
            return "spdo." + ("treq" if t == SPDO_TREQ else "tres" if t == SPDO_TRES else "data")
        if (f & SSDO_MASK) == ID_SSDO_REQ:
            return "ssdo." + ("resp" if f & 1 else "req")
        return f"other.{f:02X}"


def split(raw: bytes) -> tuple[bytes, bytes] | None:
    """Split a datagram into sub frame ONE and TWO by LE. Returns: None if the length is wrong."""
    if len(raw) < SF1_HDR + 1:
        return None
    le = raw[2]
    c = 1 if le <= LE_SHORT_MAX else 2
    l1 = SF1_HDR + le + c
    fid = raw[1] >> ID_SHIFT
    dl = 0 if is_slim(fid) else le
    l2 = SF2_HDR + dl + c
    if len(raw) != l1 + l2:
        return None
    return raw[:l1], raw[l1:]


def decode(raw: bytes, scm_udid: bytes | None, sdn: int | None = None) -> Frame:
    """Decode a wire frame. Problems found (length, CRC, SDN, address) go to `problems`."""
    f = Frame(raw)
    parts = split(raw)
    if parts is None:
        f.problems.append("length")
        return f
    s1, s2 = parts
    f.adr1 = s1[0] | ((s1[1] & HI_MASK) << HI_SHIFT)
    f.fid = s1[1] >> ID_SHIFT
    f.le = s1[2]
    f.ct_lo = s1[3]
    c = 1 if f.le <= LE_SHORT_MAX else 2
    f.db = s1[SF1_HDR:SF1_HDR + f.le]
    slim = is_slim(f.fid)
    if s1[SF1_HDR + f.le:] != crc_of(s1[:SF1_HDR + f.le], f.le, slim):
        f.problems.append("crc1")
    d = bytearray(s2)
    if scm_udid is not None and udid_coded(f.fid):
        for i in range(min(UDID_BYTES, len(d))):
            d[i] ^= scm_udid[i]
    body = bytes(d[:len(d) - c])
    if bytes(d[len(d) - c:]) != crc_of(body, f.le, slim):
        f.problems.append("crc2")
    f.adr2 = d[0] | ((d[1] & HI_MASK) << HI_SHIFT)
    f.id2 = d[1] >> ID_SHIFT
    f.ct_hi = d[2]
    f.tadr = d[3] | ((d[4] & HI_MASK) << HI_SHIFT)
    f.tr = d[4] >> TR_SHIFT
    f.db2 = bytes(d[SF2_HDR:len(d) - c])
    f.sdn = f.adr1 ^ f.adr2
    # Reason: SN_reset_guarding_SCM always carries ADR 1, TADR 1 and SDN 1 (Tab. 30,
    want = RESET_GUARD_SDN if f.fid == ID_SNMT_RESET_GUARD else sdn
    if want is not None and f.sdn != want:
        f.problems.append("sdn")
    if f.id2 != f.fid:
        f.problems.append("id")
    if not slim and f.db2 != f.db:
        f.problems.append("data")
    return f


def encode(adr: int, fid: int, ct: int, tadr: int, tr: int, data: bytes, sdn: int,
           scm_udid: bytes | None, data2: bytes | None = None,
           le_field: int | None = None) -> bytes:
    """Build a wire frame (used to feed a node with frames the peer cannot make).

    `data2` puts other payload bytes into sub frame TWO (a compare fault); `le_field` writes
    another LE value into the header (a length fault); both keep valid CRCs.
    """
    le = len(data) if le_field is None else le_field
    slim = is_slim(fid)
    a2 = adr ^ sdn
    s1 = bytes([adr & 0xFF, (fid << ID_SHIFT) | (adr >> HI_SHIFT), le, ct & 0xFF]) + data
    s1 += crc_of(s1, le, slim)
    d2 = data if data2 is None else data2
    s2 = bytes([a2 & 0xFF, (fid << ID_SHIFT) | (a2 >> HI_SHIFT), ct >> 8, tadr & 0xFF,
                (tr << TR_SHIFT) | (tadr >> HI_SHIFT)]) + (b"" if slim else d2)
    s2 += crc_of(s2, le, slim)
    if scm_udid is not None and udid_coded(fid):
        s2 = bytes(b ^ scm_udid[i] if i < UDID_BYTES else b for i, b in enumerate(s2))
    return s1 + s2


def parse_trace(path: str) -> list[tuple[int, str, bytes]]:
    """Read a trace file: (time us, "TX"|"RX", frame bytes). Both our and the peer's format."""
    out: list[tuple[int, str, bytes]] = []
    with open(path) as fh:
        for line in fh:
            parts = line.split()
            if len(parts) >= 3 and parts[1] in ("TX", "RX"):
                out.append((int(parts[0]), parts[1], bytes.fromhex(parts[-1])))
    return out
