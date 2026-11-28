# Changelog

All notable changes are listed here. The format follows Keep a Changelog; versions follow
Semantic Versioning.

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
