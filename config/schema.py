# SPDX-License-Identifier: MIT
# Copyright (c) 2026 MW Autonomous Systems (MW-AS)
"""Pydantic v2 schema of config/opensafety.yaml, the one parameter file of the stack.

Purpose: validate every timer, limit and size the openSAFETY safety-node stack reads, so a bad
value is refused at load and at firmware build time, never in the field. Each key states its
meaning, unit, type, range, default and example (Field description, ge/le, default, examples).
The unit is part of the key name.

Every key has a `use` tag in its schema extra:
  "build"  compiled into the firmware (gen/os_params_gen.h), a release change;
  "block"  default of a value the commissioning tool writes into the parameter block (os_sod),
           read at run time by the firmware; the generated header carries the default;
  "tool"   used only by the commissioning tool and this schema (checks, reports).

Cross-field rules (SPDO timing, SNMT lifetime, port) are model validators. Derived values
(SCT, delay window, cycle, SRT) are computed here, never typed. Spec: EPSG WDP 304 V1.5.0.
"""

from __future__ import annotations

from typing import Any

from pydantic import BaseModel, ConfigDict, Field, model_validator

# Reason: spec and format constants, not tunables (named so the rules below read plainly).
CT_PER_MS = 10  # one CT tick is 100 us (ConsecutiveTimeBase 1200h/3 = 2)
CT_SIGNED_MAX = 32767  # delays are signed 16 bit
US_SIGNED_MAX = 2**31  # u32 microsecond deadline compare holds below this
RTI_TICK_HZ = 10_000  # one time-base tick of os_port is 100 us
SLOT_MS_ALLOWED = (0.5, 10.0, 20.0)  # receive and build job period S
BUF_KB_ALLOWED = (1, 2, 4, 8, 16)  # W5500 socket buffer sizes
ECHO_WINDOW_LIMIT = 128  # the echo age is kept in a signed byte
SN_INSTANCES_MAX = 7  # the instance masks of os_stack are one byte; the tests cover 1 and 7


class _Strict(BaseModel):
    """Base: unknown key is an error, values are not coerced."""

    model_config = ConfigDict(extra="forbid", strict=True, frozen=True)


def _f(default: Any, description: str, use: str, example: Any, **kw: Any) -> Any:
    """Build a Field with the tag `use` and an example, so each key is documented the same way."""
    return Field(
        default,
        description=description,
        examples=[example],
        json_schema_extra={"use": use},
        **kw,
    )


class Build(_Strict):
    """Which parts of the stack one firmware build contains."""

    sn_instances: int = _f(
        1,
        "safety-node (SN) instances in the build, one per safety link (count, int, 1..7)",
        "build", 7, ge=1, le=SN_INSTANCES_MAX,
    )
    scm: bool = _f(
        False, "compile the minimal safety configuration manager, SCM (bool)", "build", True
    )


class Example(_Strict):
    """Keys of the worked example application (examples/two_frame_link)."""

    command_period_ms: int = _f(
        100, "period of the command frames while enable is held (ms, int, 50..100)", "build",
        100, ge=50, le=100,
    )
    return_loss_ms: int = _f(
        1000,
        "no good status frame for this long ends enable (ms, int, 300..5000); proposal: "
        "link_down_s x 1000",
        "build", 1000, ge=300, le=5000,
    )
    echo_window: int = _f(
        16, "accepted age of echo_seq on the controller (frames, int, 2..64)", "build", 16,
        ge=2, le=64,
    )


class Snmt(_Strict):
    """os_snmt timers; written to objects 100Ch, 100Dh, 100Eh."""

    guard_time_ms: int = _f(
        200, "GuardTime 100Ch/1 (ms, int, 100..1000)", "block", 200, ge=100, le=1000
    )
    life_time_factor: int = _f(
        6, "LifeTimeFactor 100Ch/2 (count, int, 3..255)", "block", 6, ge=3, le=255
    )
    reset_guard_refresh_ms: int = _f(
        500, "reset guarding refresh 100Dh (ms, int, 100..5000)", "block", 500, ge=100, le=5000
    )
    reset_guard_max_retries: int = _f(
        255, "reset guarding retries 100Eh (count, int, 0..255, 255 = endless)", "block", 255,
        ge=0, le=255,
    )
    response_timeout_ms: int = _f(
        250, "SCM wait per SNMT request T_r (ms, int, 100..1000)", "build", 250, ge=100, le=1000
    )
    request_retries: int = _f(
        2, "SCM resends per chain step R (count, int, 0..5)", "build", 2, ge=0, le=5
    )
    guard_miss_max: int = _f(
        2, "consecutive guard timeouts before MISSING M (count, int, 1..5)", "build", 2, ge=1, le=5
    )
    busy_retry_ms: int = _f(
        100, "wait before set_to_OP is resent after busy (ms, int, 50..500)", "build", 100,
        ge=50, le=500,
    )
    busy_max: int = _f(
        20, "busy resends before the step fails (count, int, 1..50)", "build", 20, ge=1, le=50
    )


class Spdo(_Strict):
    """os_spdo timers and limits; CT = 100 us."""

    refresh_ms: int = _f(
        100, "Tx refresh period P, 1C00h/2 (ms, int, 50..100)", "block", 100, ge=50, le=100
    )
    peak_latency_ms: int = _f(
        160, "worst one-way network latency assumed (ms, int, 20..500)", "tool", 160,
        ge=20, le=500,
    )
    slot_ms: float = _f(
        0.5, "receive and build job period S (ms, float, one of 0.5, 10, 20)", "build", 0.5
    )
    min_delay_ct: int = _f(
        1, "minimum SPDO delay, 1400h/6 and /8 (CT, int, 1..65535)", "block", 1, ge=1, le=65535
    )
    best_case_ct: int = _f(
        0, "best case TRes delay, 1400h/A (CT, int, 0..65535)", "block", 0, ge=0, le=65535
    )
    m_treq: int = _f(
        2, "consecutive TReq per set, 1400h/3 (count, int, 1..4)", "block", 2, ge=1, le=4
    )
    n_tres: int = _f(
        3, "TRes copies per TReq, 1C00h/3 (count, int, 1..255)", "block", 3, ge=1, le=255
    )
    td_ct: int = _f(
        0, "wait after a failed set, 1400h/4 (CT, int, 0..65535)", "block", 0, ge=0, le=65535
    )
    ts_ct: int = _f(
        2100,
        "wait after a good sync, 1400h/5 (CT, int, 1..65535); rule 7 needs at least "
        "(n_tres - 1) x (P + slot) + slot, 2,015 CT at the defaults, rounded up to 100 CT",
        "block", 2100, ge=1, le=65535,
    )
    seq_window: int = _f(
        16, "accepted forward step of the rolling sequence byte W (count, int, 1..64)", "block",
        16, ge=1, le=64,
    )
    confirm_frames: int = _f(
        2, "frames in order before data is mapped C (count, int, 1..8)", "block", 2, ge=1, le=8
    )
    ct_age_max_ct: int = _f(
        16384, "baseline reset after a gap of this length (CT, int, 1..32767)", "build", 16384,
        ge=1, le=CT_SIGNED_MAX,
    )
    xtal_ppm: int = _f(
        50, "tolerance per crystal for the Eq. 1 to 3 checks (ppm, int, 1..500)", "tool", 50,
        ge=1, le=500,
    )


class Frame(_Strict):
    """os_frame build switches."""

    payload_max_bytes: int = _f(
        16, "largest payload the stack handles (byte, int, 12..240)", "build", 16, ge=12, le=240
    )
    tx_selfcheck: bool = _f(
        True, "encode decodes its own output before sending (bool)", "build", True
    )


class Interop(_Strict):
    """Interop switches for test builds against the 1.4 peer; production: false."""

    udid_before_crc: bool = _f(
        False, "UDID coding applied before the CRC of sub frame 2 (bool, test builds only)",
        "build", False,
    )
    crc16_big_endian: bool = _f(
        False, "CRC-16 sent high byte first (bool, test builds only)", "build", False
    )


class Sod(_Strict):
    """os_sod keys."""

    recheck_period_ms: int = _f(
        1000, "time between two full background walks (ms, int, 100..60000)", "build", 1000,
        ge=100, le=60000,
    )
    recheck_bytes_per_pass: int = _f(
        64, "CRC bytes processed per 0.5 ms pass in a walk (byte, int, 16..256)", "build", 64,
        ge=16, le=256,
    )
    vendor_id: int = _f(
        0, "1018h/01 VendorID, 0 until an EPSG number exists (none, u32)", "block", 0,
        ge=0, le=2**32 - 1,
    )


class Ssdo(_Strict):
    """os_ssdo keys."""

    enabled: bool = _f(True, "answer SSDO reads (bool); false = never answer", "build", True)
    max_per_frame: int = _f(
        1, "requests answered per frame period (count, int, 1..4)", "build", 1, ge=1, le=4
    )


class Port(_Strict):
    """os_port keys; peers and the UDP address plan are site data (not here)."""

    rti_clk_hz: int = _f(
        80_000_000, "RTI clock; prescale = value / 10000 - 1 (Hz, u32, multiple of 10000)",
        "build", 80_000_000, ge=RTI_TICK_HZ, le=2**31 - 1,
    )
    local_port: int = _f(
        9000, "UDP port of the safety socket (none, u16, 1024..65535)", "build", 9000, ge=1024,
        le=65535,
    )
    rx_buf_kb: int = _f(
        4, "W5500 receive buffer of the safety socket (KB, enum 1,2,4,8,16)", "build", 4
    )
    tx_buf_kb: int = _f(
        2, "W5500 transmit buffer of the safety socket (KB, enum 1,2,4,8,16)", "build", 2
    )
    tx_stale_ms: int = _f(
        100, "a send queue slot older than this is dropped (ms, int, 10..1000)", "build", 100,
        ge=10, le=1000,
    )
    jobs_per_pass: int = _f(
        1, "os jobs per 0.5 ms pass (count, int, 1..7)", "build", 1, ge=1, le=7
    )
    flash_timeout_ms: int = _f(
        1000, "bound of one flash operation (ms, int, 100..10000)", "build", 1000,
        ge=100, le=10000,
    )
    flash_base_addr: int = _f(
        0xF0200000,
        "address of the first data flash byte used for the two commissioning slots; ASSUMED "
        "bank 7 base, confirm against the device data sheet (none, u32)",
        "build", 0xF0200000, ge=0, le=2**32 - 1,
    )
    flash_sector_bytes: int = _f(
        4096,
        "erase unit of that data flash; each commissioning slot gets one sector; ASSUMED, "
        "confirm against the device data sheet (byte, int, 1024..65536)",
        "build", 4096, ge=1024, le=65536,
    )
    flash_prog_unit_bytes: int = _f(
        4,
        "smallest programmable unit of that data flash (one ECC word); offset and length of a "
        "write must be multiples of it; ASSUMED, confirm against the device data sheet "
        "(byte, enum 4 or 8)",
        "build", 4, ge=4, le=8,
    )
    flash_bank: int = _f(
        7, "F021 flash bank number of the data flash; ASSUMED, confirm against the device "
        "data sheet (none, int, 0..7)", "build", 7, ge=0, le=7,
    )
    hclk_mhz: int = _f(
        80, "CPU clock handed to the F021 API at start-up (MHz, int, 16..180)", "build", 80,
        ge=16, le=180,
    )
    safety_socket: int = _f(
        1, "W5500 socket index of the safety socket; 0 is left to a console "
        "(none, int, 0..7)", "build", 1, ge=0, le=7,
    )


class Derived(_Strict):
    """Values computed from the keys (never typed). CT = 100 us."""

    link_down_ms: int
    slot_ct: int
    slot_us: int
    sct_ms: int
    sct_ct: int
    max_delay_ct: int
    cycle_ct: int
    srt_ct: int
    snmt_lifetime_ms: int


class Config(_Strict):
    """The whole of config/opensafety.yaml."""

    link_down_s: float = _f(
        1.0,
        "no valid cyclic frame for this long: the link is down; also the safety control time "
        "SCT (s, float, 0.3..5)",
        "build", 1.0, ge=0.3, le=5.0,
    )
    build: Build = Build()
    example: Example = Example()
    snmt: Snmt = Snmt()
    spdo: Spdo = Spdo()
    frame: Frame = Frame()
    interop: Interop = Interop()
    sod: Sod = Sod()
    ssdo: Ssdo = Ssdo()
    port: Port = Port()
    stack_budget_bytes: int = _f(
        2048, "stack depth the 0.5 ms pass may use, checked by the build (byte, int, 256..8192)",
        "build", 2048, ge=256, le=8192,
    )

    @property
    def derived(self) -> Derived:
        """Compute the derived values (rounded to whole CT, ms)."""
        link_ms = round(self.link_down_s * 1000)
        slot_ct = round(self.spdo.slot_ms * CT_PER_MS)
        sct_ct = link_ms * CT_PER_MS
        max_delay = 2 * self.spdo.peak_latency_ms * CT_PER_MS + 3 * slot_ct + 10
        return Derived(
            link_down_ms=link_ms,
            slot_ct=slot_ct,
            slot_us=slot_ct * 100,
            sct_ms=link_ms,
            sct_ct=sct_ct,
            max_delay_ct=max_delay,
            cycle_ct=2 * sct_ct,
            srt_ct=sct_ct + max_delay + self.spdo.best_case_ct,
            snmt_lifetime_ms=self.snmt.guard_time_ms * self.snmt.life_time_factor,
        )

    @model_validator(mode="after")
    def _rules(self) -> Config:
        """Apply the cross-field rules; each message names its rule (SPDO rules 1 to 7)."""
        d = self.derived
        s = self.spdo
        p_ct = s.refresh_ms * CT_PER_MS
        errs: list[str] = []
        if s.slot_ms not in SLOT_MS_ALLOWED:
            errs.append(f"spdo.slot_ms must be one of {SLOT_MS_ALLOWED}")
        if d.sct_ct < d.max_delay_ct + 2 * p_ct:
            errs.append(
                f"rule 1: SCT {d.sct_ct} CT < max delay {d.max_delay_ct} + 2 x P {p_ct}"
            )
        need = s.ts_ct + d.slot_ct + 2 * ((s.m_treq - 1) * p_ct + d.max_delay_ct) + 2 * s.td_ct
        if d.cycle_ct < need:
            errs.append(f"rule 2: cycle {d.cycle_ct} CT < {need} CT (two full request sets)")
        # Reason: Eq. 1 with TimeAccuracy = 2 x ppm x 1e-6, in integers: cycle x 2 x ppm / 1e6.
        drift_ct = (d.cycle_ct * 2 * s.xtal_ppm + 999_999) // 1_000_000
        if drift_ct > d.sct_ct - d.max_delay_ct:
            errs.append(f"rule 3 (Eq. 1): drift {drift_ct} CT > SCT - max delay")
        if d.max_delay_ct > CT_SIGNED_MAX:
            errs.append(f"rule 5: max delay {d.max_delay_ct} CT above {CT_SIGNED_MAX}")
        if d.sct_ct * 100 >= US_SIGNED_MAX:
            errs.append("rule 5: SCT in us must stay below 2^31")
        # Reason (rule 7): the last TRes copy leaves at most (n - 1) x (P + slot) after the first
        # and one more slot builds the next TReq; a shorter wait sends it while the producer
        # still answers, which ignores it, and the whole set is lost.
        need7 = (s.n_tres - 1) * (p_ct + d.slot_ct) + d.slot_ct
        if s.ts_ct < need7:
            errs.append(
                f"rule 7: ts {s.ts_ct} CT < {need7} CT ((n_tres - 1) x (P + slot) + slot, "
                "the producer's answer)"
            )
        errs += self._snmt_port_rules(d)
        if errs:
            raise ValueError("; ".join(errs))
        return self

    def _snmt_port_rules(self, d: Derived) -> list[str]:
        """Rules of os_snmt, os_port, os_frame and the example."""
        errs: list[str] = []
        g = self.snmt
        if d.snmt_lifetime_ms < d.link_down_ms + g.guard_time_ms:
            errs.append(
                f"snmt: guard_time x life_time_factor {d.snmt_lifetime_ms} ms < "
                f"link_down {d.link_down_ms} + guard_time {g.guard_time_ms}"
            )
        if d.snmt_lifetime_ms * 1000 >= US_SIGNED_MAX:
            errs.append("snmt: guard_time x life_time_factor in us must stay below 2^31")
        if self.port.rti_clk_hz % RTI_TICK_HZ:
            errs.append("port.rti_clk_hz must be a multiple of 10000")
        if self.port.tx_stale_ms > d.link_down_ms:
            errs.append("port.tx_stale_ms must not exceed link_down_s x 1000")
        for name, kb in (("rx_buf_kb", self.port.rx_buf_kb), ("tx_buf_kb", self.port.tx_buf_kb)):
            if kb not in BUF_KB_ALLOWED:
                errs.append(f"port.{name} must be one of {BUF_KB_ALLOWED}")
        if self.example.echo_window >= ECHO_WINDOW_LIMIT:
            errs.append("example.echo_window must be below 128")
        if self.spdo.ct_age_max_ct > CT_SIGNED_MAX:
            errs.append("spdo.ct_age_max_ct above 32767")
        return errs
