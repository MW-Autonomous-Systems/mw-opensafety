# Changelog

All notable changes are listed here. The format follows Keep a Changelog; versions follow
Semantic Versioning.

## [0.3.0] - 2026-12-11

No wire change: 0.2.0 and 0.3.0 nodes work together on one network. A configuration
with `ts_ct` below its rule 7 minimum is now refused: raise `ts_ct` (or lower `n_tres`)
before updating a node.

### Changed

- Behaviour change: a consumer now moves its TR base on by `m` (mod 64) when a request set fails
  (cycle deadline or an EARLY TRes) and when it enters OP, as it already did on the other ways
  into the request state. Before, the next set reused the TRs of the set that was left, so a
  late TRes copy of that set could match a request of the new set and become a wrong time
  reference (then later SPDOs could read as EARLY). Such a copy is now ignored for sync and
  counted as a TR reject; its data are handled as before. The first TReq after `enter_op` now
  carries TR `m` instead of 0. Tests: OST-SPDO-43, -44 (new), OST-SPDO-03, -05, -15 (changed).
- New configuration rule 7, checked by the schema (`config/schema.py`, message "rule 7") and at
  start-up by `os_spdo_cfg_check` (new result `OS_SPDO_CFG_RULE7`, appended, earlier codes keep
  their values): `ts_ct >= (n_tres - 1) x (P + slot) + slot`, P the refresh period of the Tx the
  Rx is bound to. A shorter wait after a good sync sends the next TReq while the producer still
  repeats its answer; the producer ignores it and the whole set goes unanswered (at the old
  default at least 30 % of the sets in OST-SPDO-45, none at the new one). Tests: OST-SPDO-45
  (two nodes, 60 s), OST-SPDO-46 (rule edge).
- Default `spdo.ts_ct` is 2,100 CT (was 1,000): the rule 7 minimum at the defaults is
  2 x (1,000 + 5) + 5 = 2,015 CT, rounded up. A configuration or commissioned block with
  `ts_ct` below its rule 7 minimum (for example the old default 1,000 at P = 100 ms and
  `n_tres` 3) is now refused by the schema and by `os_spdo_cfg_check`, which keeps the node out
  of OP: raise `ts_ct` or lower `n_tres`.
- Interoperation (OST-IOP-51, still DIFF-SPEC, 25 PASS, 8 DIFF-SPEC, 0 FAIL): at the new
  default the 1.4 SN starves its own TReq at P = 100 ms in roles A and B (8 state changes per
  600 s each); the 50 ms cases are clean. With a 1.4 node keep `ts_ct` 5,000, clean in all four
  cases (iop/README.md finding F).

## [0.2.0] - 2026-12-06

### Changed

- Wire change: the last SPDO payload byte (until now a reserved byte sent as 0) is `ct_hi`, the
  high byte of the frame's own CT. `os_spdo_tx` writes it in every SPDO type (Data_Only, TReq,
  TRes); `os_spdo_rx` rejects a frame whose `ct_hi` is not `(uint8_t)(ct >> 8)`, in the shape
  check, before the CT order, the TRes sync and the delay checks. A frame that fails two checks
  now counts the earlier one. SOD indexes, sub-indexes and payload lengths are unchanged.
  A 0.1.0 node and a 0.2.0 node reject each other's SPDOs whenever the CT high byte is not 0:
  update every node of a network together. An application on the openSAFETY 1.4 stack must
  write `ct_hi` itself, as the interop peer does.
- Reject cause `OS_REJ_RSVD` is renamed `OS_REJ_CT_HI` (same enum position, same counter index).
  The record field `rsv` of `os_cmd_t` and `os_sts_t` is renamed `ct_hi`; `os_stack_pass` writes
  the received frame's `ct_hi` into the SOD record. `OS_SPDO_RSV_VALUE` is removed.
- The openSAFETY 1.4 interop peer sets `ct_hi` before `SPDO_BuildTxSpdo`.

### Security

- Closed a sub frame splice: a network element that joined SF1 of one frame with SF2 of another
  frame with a byte-equal payload (two frames 256 frames apart share the sequence byte) produced a
  frame that passed both CRCs and the sub frame compare with a CT no sender produced (low byte of
  one frame, high byte of the other). `ct_hi` in the payload binds both CT halves under CRC1 and
  the compare forces the SF2 copy to match. Tests: OST-ERR-17B (changed), OST-ERR-17C (new),
  OST-SPDO-23 (changed), OST-SPDO-14B (new).

## [0.1.0] - 2026-11-28

First public release, from MW Autonomous Systems (MW-AS).

### Added

- Core library: frame codec (CRC-8, CRC-16, CRC-32 tables, SDN and SCM UDID coding), SPDO with
  time synchronisation, static SOD with a two-slot commissioning block, SSDO read server, SNMT
  safety node and an optional minimal SCM, the port layer with a host fake seam and a TMS570
  example port, and the single entry `os_stack`.
- One YAML file, `config/opensafety.yaml`, checked by a pydantic v2 schema, with a generator for
  the C header and a drift check. `build.sn_instances` and `build.scm` select the configuration.
- Application hooks (`os_stack_app_t`) and the worked example `examples/two_frame_link`.
- Tests and gates: unit tests in two configurations, a multi-node integration test with 600 s
  loss soaks, big-endian run under `qemu-armeb`, error-class sweeps, fuzzing, sanitizers, mutants,
  100 % statement and branch coverage of `src/os_*.c`, residual-error check, golden frames and
  static checks.
- Interoperation harness against the openSAFETY 1.4 reference stack (cloned only inside its
  image).
- Docker images for the toolchain and the interop run, a GitHub Actions workflow, and
  `tools/run-in-container.sh`.
