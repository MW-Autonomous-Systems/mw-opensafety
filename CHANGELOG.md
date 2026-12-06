# Changelog

All notable changes are listed here. The format follows Keep a Changelog; versions follow
Semantic Versioning.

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
