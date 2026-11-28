# SPDX-License-Identifier: MIT
# Copyright (c) 2026 MW Autonomous Systems (MW-AS)
"""An independent third SCM for the interop harness: Python speaking raw frames over UDP.

It drives a single SN (ours or the 1.4 peer) through the SNMT start-up and sends any frame a
test needs (SSDO requests, faulty frames), so the same script runs against both stacks and
the answers can be compared byte for byte. It is written from the spec and the golden frames
of the 1.4 stack (iop_frame.py), not from our C code. Test tool only.
"""

from __future__ import annotations

import socket

from iop_frame import (Frame, ID_SNMT_ASSIGN_SADR, ID_SNMT_REQ_UDID, ID_SNMT_SVC_REQ,
                       ID_SSDO_REQ, decode, encode)
from iop_rig import LOOPBACK, PEER_BASE_PORT, Rig

SCM_SADR = 1
SVC_SET_PRE_OP = 0x00
SVC_SET_OP = 0x02
SVC_GUARD = 0x08
SVC_ASSIGN_UDID = 0x0E
SVC_ADD_SADR = 0x0A
SVC_ACK = 0x0C
SSDO_UPLOAD = 0x20
SETTLE_PASSES = 4  # passes the rig runs after a send so the target answers


class PyScm:
    """A UDP socket on the port the target treats as its SCM, plus frame builders."""

    def __init__(self, rig: Rig, target_port: int, sdn: int, scm_udid: bytes,
                 port: int = PEER_BASE_PORT) -> None:
        self.rig = rig
        self.target = (LOOPBACK, target_port)
        self.sdn = sdn
        self.udid = scm_udid
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((LOOPBACK, port))
        self.sock.setblocking(False)
        self.sano = 0

    def close(self) -> None:
        self.sock.close()

    # -- transport -------------------------------------------------------------------------
    def send(self, raw: bytes) -> None:
        self.sock.sendto(raw, self.target)

    def drain(self) -> list[tuple[bytes, Frame]]:
        out: list[tuple[bytes, Frame]] = []
        while True:
            try:
                raw, _ = self.sock.recvfrom(2048)
            except BlockingIOError:
                return out
            out.append((raw, decode(raw, self.udid, self.sdn)))

    def xchg(self, raw: bytes, passes: int = SETTLE_PASSES) -> list[tuple[bytes, Frame]]:
        """Send a frame, let the target run, return what came back."""
        self.drain()
        self.send(raw)
        self.rig.run(passes)
        return self.drain()

    # -- builders --------------------------------------------------------------------------
    def frame(self, adr: int, fid: int, data: bytes, ct: int = 0, tadr: int = SCM_SADR,
              tr: int = 0, sdn: int | None = None, udid: bytes | None = None,
              data2: bytes | None = None, le_field: int | None = None) -> bytes:
        return encode(adr, fid, ct, tadr, tr, data, self.sdn if sdn is None else sdn,
                      self.udid if udid is None else udid, data2, le_field)

    def svc(self, sadr: int, svc: int, payload: bytes = b"") -> bytes:
        return self.frame(sadr, ID_SNMT_SVC_REQ, bytes([svc]) + payload)

    def assign_sadr(self, sadr: int, udid: bytes) -> bytes:
        return self.frame(sadr, ID_SNMT_ASSIGN_SADR, udid)

    def request_udid(self, sadr: int) -> bytes:
        return self.frame(sadr, ID_SNMT_REQ_UDID, b"")

    def ssdo_up(self, sadr: int, idx: int, sub: int, sano: int | None = None) -> bytes:
        if sano is None:
            self.sano = self.sano % 0xFFFF + 1
            sano = self.sano
        return self.frame(sadr, ID_SSDO_REQ, bytes([SSDO_UPLOAD, idx & 0xFF, idx >> 8, sub]),
                          ct=sano)

    # -- the start-up chain ----------------------------------------------------------------
    def bring_up(self, sadr: int, udid: bytes, ts: int, max_try: int = 12) -> list[str]:
        """Assign SADR, assign SCM UDID, set_to_OP (resend on busy). Returns: the step log.

        Raises RuntimeError naming the first step that got no or a wrong answer.
        """
        log: list[str] = []
        r = self.xchg(self.assign_sadr(sadr, udid))
        if not r or r[0][1].kind != "snmt.SADR_assigned":
            raise RuntimeError(f"Assign_SADR: {[f.kind for _, f in r]}")
        log.append("SADR_assigned")
        r = self.xchg(self.svc(sadr, SVC_ASSIGN_UDID, self.udid))
        if not r or r[0][1].db[:1] != b"\x0f":
            raise RuntimeError(f"assign_UDID_SCM: {[f.kind for _, f in r]}")
        log.append("assigned_UDID_SCM")
        for _ in range(max_try):
            r = self.xchg(self.svc(sadr, SVC_SET_OP, ts.to_bytes(4, "little")), 20)
            code = r[0][1].db[:1] if r else b""
            if code == b"\x03":
                log.append("status_OP")
                return log
            if code != b"\x09":
                raise RuntimeError(f"set_to_OP: {[(f.kind, f.db.hex()) for _, f in r]}")
            log.append("busy")
        raise RuntimeError("set_to_OP: still busy")
