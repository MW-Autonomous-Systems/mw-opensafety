# SPDX-License-Identifier: MIT
# Copyright (c) 2026 MW Autonomous Systems (MW-AS)
"""Topologies of the interop harness: role A (1.4 SCM drives our DEVICE SN), role B (our CONTROLLER SCM
drives 1.4 SN) and role C (SPDO between our SN and a 1.4 SN under one SCM; it runs on either).

The commissioned values of our nodes are the defaults of the unit-test block builder
(test/tb_sod.c); this module repeats the ones the peer must agree on and passes them to the
peer, so a test can break one of them on one side only (see `Setup.ours` and `Setup.peer`).
Values the spec does not fix are parameters here, never hidden guesses. Test tool only.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

from iop_rig import (LOOPBACK, OUR_BASE_PORT, PEER_BASE_PORT, Proc, Rig)

SCM_SADR = 1
SCM_UDID = "5C5D5E5F6061"  # tb_inst_default scm_udid: 0x5C + j
DEVICE_UDID_PREFIX = "A8A9AAABAC"  # tb_inst_default udid for DEVICE: 0xA0 + role*8 + j, last byte k
CONTROLLER_UDID_PREFIX = "B0B1B2B3B4"  # the CONTROLLER's own SN records, last byte k
DEVICE_SADR0 = 200  # DEVICE k: 200 + k; its SPDO partner (CONTROLLER SN k) is 100 + k
CONTROLLER_SADR0 = 100
DEVICE_ID0 = 0x0102
INSTALL = 0xA1B2C3D4
SDN = 7
STAMP_DEVICE = 0x5F000000

# Role A: the 1.4 SCM fails SCM_Activate (serr 0xF107, SOD read error) when both SADRs of the
# device are 60 or more (observed, README "1.4 against V1.5.0" row 11), so role A uses 2 and 3,
# as the golden frames do. Role B keeps the block builder's 200 + k and 100 + k.
A_DEVICE_SADR = 2
A_CONTROLLER_SADR = 3
PEER_SN_BASE_PORT = 19210
N_LINKS = 7
CT_US = 100


@dataclass
class Setup:
    """One scenario. `ours`: extra --set of our node(s); `peer`: --set of the peer processes."""

    kind: str  # "A" or "B"
    n: int = 1  # B: number of 1.4 SN started (devices 0..n-1)
    ours: list[str] = field(default_factory=list)
    peer: dict[str, str] = field(default_factory=dict)
    peer_args: list[str] = field(default_factory=list)
    no_start: bool = False  # leave the peer processes unstarted (caller starts them)


def device_udid(k: int) -> str:
    return f"{DEVICE_UDID_PREFIX}{k:02X}"


def sets(pairs: dict[str, str]) -> list[str]:
    out: list[str] = []
    for k, v in pairs.items():
        out += ["--set", f"{k}={v}"]
    return out


def our_args(base: list[str], extra: list[str]) -> list[str]:
    out = list(base)
    for s in extra:
        out += ["--set", s]
    return out


def read_domain(node: Proc, inst: int = 0) -> tuple[int, int]:
    """Timestamp and CRC-32 word of object 1018h sub 6 of an instance of our node."""
    line = node.ask(f"sod {inst} 1018 6")
    data = line.split("data=")[1]
    raw = bytes.fromhex(data)
    return int.from_bytes(raw[0:4], "little"), int.from_bytes(raw[4:8], "little")


def read_dvi(node: Proc, inst: int = 0) -> tuple[int, int, int]:
    """Vendor ID, product code and revision (1018h sub 1 to 3) of an instance of our node."""
    vals = []
    for sub in (1, 2, 3):
        raw = bytes.fromhex(node.ask(f"sod {inst} 1018 {sub}").split("data=")[1])
        vals.append(int.from_bytes(raw[0:4], "little"))
    return vals[0], vals[1], vals[2]


def common_peer_sets(ts: int, crc: int, k: int, setup: Setup,
                     dvi: tuple[int, int, int] = (0, 0, 0)) -> dict[str, str]:
    """Values the peer commissions so it agrees with our node k (defaults of the builder)."""
    d = {
        "sdn": str(SDN), "device_id": str(DEVICE_ID0 + k), "install_code": str(INSTALL),
        "param_timestamp": str(ts), "param_crc": str(crc),
        "guard_time": "2000", "life_factor": "6", "sct": "10000",
        "vendor_id": str(dvi[0]), "product_code": str(dvi[1]), "revision": str(dvi[2]),
        # Reason: the 1.4 SCM repeats a lost SNMT request after snmt_timeout (its default 1 s in
        # peer_params.c is a stand-in). Against our life time of 1.2 s one lost guard then costs
        # the OPERATIONAL state; the minimal SCM here repeats after 250 ms.
        "snmt_timeout": "2500",
    }
    d.update(setup.peer)
    return d


def build_a(rig: Rig, setup: Setup) -> dict[str, Proc]:
    """Role A: our DEVICE (port OUR_BASE_PORT) under the 1.4 SCM (port PEER_BASE_PORT)."""
    ours = rig.start_ours(
        "ours", "device",
        our_args(["--bind", str(OUR_BASE_PORT), "--peer", f"0:{PEER_BASE_PORT}", "--idx", "0"],
                 [f"tx_sadr={A_DEVICE_SADR}", f"rx_sadr={A_CONTROLLER_SADR}", *setup.ours]))
    ts, crc = read_domain(ours)
    peer_args = [
        "--bind", f"{LOOPBACK}:{PEER_BASE_PORT}", "--scm-sadr", str(SCM_SADR),
        "--scm-udid", SCM_UDID, "--device",
        f"{A_DEVICE_SADR}:{device_udid(0)}:{A_CONTROLLER_SADR}:{CONTROLLER_UDID_PREFIX}00:{LOOPBACK}:"
        f"{OUR_BASE_PORT}",
        *sets(common_peer_sets(ts, crc, 0, setup, read_dvi(ours))), *setup.peer_args,
    ]
    peer = rig.start_peer("peer", "scm-controller", peer_args)
    return {"ours": ours, "peer": peer}


def peer_sn_args(setup: Setup, k: int) -> list[str]:
    """Command line of the 1.4 SN k of role B (also used to restart it)."""
    sd = {
        "sdn": str(SDN), "device_id": str(DEVICE_ID0 + k), "install_code": str(INSTALL),
        "param_timestamp": str(STAMP_DEVICE), "param_crc": "0",
        "guard_time": "2000", "life_factor": "6", "sct": "10000",
    }
    sd.update(setup.peer)
    return [
        "--bind", f"{LOOPBACK}:{PEER_SN_BASE_PORT + k}", "--remote",
        f"{LOOPBACK}:{OUR_BASE_PORT}", "--sadr", str(DEVICE_SADR0 + k), "--peer-sadr",
        str(CONTROLLER_SADR0 + k), "--udid", device_udid(k), "--scm-sadr",
        str(SCM_SADR), "--scm-udid", SCM_UDID, *sets(sd), *setup.peer_args,
    ]


def build_b(rig: Rig, setup: Setup) -> dict[str, Proc]:
    """Role B: our CONTROLLER (SCM, port OUR_BASE_PORT) over `n` 1.4 SN (ports PEER_SN_BASE_PORT+k)."""
    base = ["--bind", str(OUR_BASE_PORT)]
    for k in range(N_LINKS):
        base += ["--peer", f"{k}:{PEER_SN_BASE_PORT + k}"]
    ours = rig.start_ours("ours", "controller", our_args(base, setup.ours))
    procs = {"ours": ours}
    for k in range(setup.n):
        procs[f"peer{k}"] = rig.start_peer(f"peer{k}", "sn-device", peer_sn_args(setup, k))
    return procs


P_DEVICE_SADR = 2  # raw-SCM scenarios (PO, PP): the target SN is SADR 2, its partner SADR 3
P_PARTNER_SADR = 3
P_PEER_PORT = PEER_SN_BASE_PORT


def build_po(rig: Rig, setup: Setup) -> dict[str, Proc]:
    """Raw-SCM scenario with our DEVICE as target (the PySCM sits on the peer SCM port)."""
    ours = rig.start_ours(
        "ours", "device",
        our_args(["--bind", str(OUR_BASE_PORT), "--peer", f"0:{PEER_BASE_PORT}", "--idx", "0"],
                 [f"tx_sadr={P_DEVICE_SADR}", f"rx_sadr={P_PARTNER_SADR}", *setup.ours]))
    return {"ours": ours}


def build_pp(rig: Rig, setup: Setup) -> dict[str, Proc]:
    """Raw-SCM scenario with the 1.4 SN as target."""
    sd = {"sdn": str(SDN), "device_id": str(DEVICE_ID0), "install_code": str(INSTALL),
          "param_timestamp": str(STAMP_DEVICE), "param_crc": "0", "guard_time": "2000",
          "life_factor": "6", "sct": "10000"}
    sd.update(setup.peer)
    args = ["--bind", f"{LOOPBACK}:{P_PEER_PORT}", "--remote", f"{LOOPBACK}:{PEER_BASE_PORT}",
            "--sadr", str(P_DEVICE_SADR), "--peer-sadr", str(P_PARTNER_SADR), "--udid",
            device_udid(0), "--scm-sadr", str(SCM_SADR), "--scm-udid", SCM_UDID, *sets(sd),
            *setup.peer_args]
    return {"peer": rig.start_peer("peer", "sn-device", args)}


def build_px(rig: Rig, setup: Setup) -> dict[str, Proc]:
    """Baseline without our stack (OST-IOP-00): 1.4 SCM with a 1.4 DEVICE SN, both peers."""
    sd = common_peer_sets(STAMP_DEVICE, 0, 0, setup)
    sn_args = ["--bind", f"{LOOPBACK}:{OUR_BASE_PORT}", "--remote", f"{LOOPBACK}:{PEER_BASE_PORT}",
               "--sadr", str(A_DEVICE_SADR), "--peer-sadr", str(A_CONTROLLER_SADR), "--udid",
               device_udid(0), "--scm-sadr", str(SCM_SADR), "--scm-udid", SCM_UDID, *sets(sd)]
    sn = rig.start_peer("peer_sn", "sn-device", sn_args)
    scm_args = ["--bind", f"{LOOPBACK}:{PEER_BASE_PORT}", "--scm-sadr", str(SCM_SADR),
                "--scm-udid", SCM_UDID, "--device",
                f"{A_DEVICE_SADR}:{device_udid(0)}:{A_CONTROLLER_SADR}:{CONTROLLER_UDID_PREFIX}00:{LOOPBACK}:"
                f"{OUR_BASE_PORT}", *sets(sd)]
    return {"peer_sn": sn, "peer": rig.start_peer("peer", "scm-controller", scm_args)}


def build(outdir: Path, setup: Setup) -> tuple[Rig, dict[str, Proc]]:
    rig = Rig(outdir)
    fn = {"A": build_a, "B": build_b, "PO": build_po, "PP": build_pp,
          "PX": build_px}[setup.kind]
    return rig, fn(rig, setup)
