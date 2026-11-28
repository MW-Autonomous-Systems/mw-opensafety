# Contributing

Thank you for helping. This project is from MW Autonomous Systems (MW-AS) and is open to
anyone: use it, report what you find, send fixes and ports. By contributing you agree that your
work is licensed under the MIT licence of this repository. Please read the
[Code of Conduct](CODE_OF_CONDUCT.md). Report safety or security defects privately, as
[SECURITY.md](SECURITY.md) describes.

## Build and test

Everything runs in a container, so nothing is installed on your machine but Docker.

```
docker build -t mwos-tool:0.1 -f docker/toolchain.Dockerfile docker   # once, needs network
tools/run-in-container.sh all                                          # every gate
tools/run-in-container.sh test                                         # fast unit tests only
```

`tools/run-in-container.sh` copies the working tree into a throw-away directory, runs `make`
in the image with no network, prints the tail of the log and deletes the copy. Reports go to
`reports/last/`. The interop run against the openSAFETY 1.4 reference stack needs its own image:

```
docker build -t mwos-iop:0.1 -f docker/iop.Dockerfile docker           # clones the 1.4 mirror
tools/run-in-container.sh -i mwos-iop:0.1 iop
```

With the toolchain installed on your host you can also run `make <target>` directly (see the
README for the targets).

## Gates a pull request must pass

1. `make all` (in the container): unit tests in both configurations, integration test, big-endian
   run, `make check`, `make cover`, `make ver`, `make err`, `make sanitize`, `make fuzz`,
   `make mutants`, `make rs`.
2. `make iop` when the change touches wire behaviour (frames, SPDO, SNMT, SSDO).
3. Coverage of every `src/os_*.c` stays at 100 % statement and branch, or each uncoverable
   line is listed with its reason in `tools/coverage_gaps.txt` (and in the README table).
4. New tests for new code. Tests are collected by grep: one `OS_SUITE(name)` line per test file
   and one `OS_TEST(OST_XXX_NN)` per test; a test only for one configuration uses
   `OS_TEST_DEVICE` (no SCM) or `OS_TEST_CONTROLLER` (SCM).

## Style and rules

- C11, no heap, no recursion, no `goto`, every loop bounded, every wait with a timeout.
- File <= 500 lines, function <= 50 lines, line <= 100 characters.
- Every file has the SPDX header (`SPDX-License-Identifier: MIT` and the copyright line), a
  module comment, a short Doxygen-style comment per public function, and a `Reason:` comment on
  tricky logic.
- No magic numbers. A tunable value is a key in `config/opensafety.yaml` with an entry in
  `config/schema.py` (meaning, unit, type, range, default, example); run `make gen-write` and
  commit `gen/`. A true constant gets a named constant.
- Python: 3.12 or newer, type hints, `mypy --strict` clean, double quotes, `ruff format` style.
- Errors are never silent: count them, return them, or log them with context.
- Cite the spec by section (for example "WDP 304 V1.5.0 5.4"); do not copy spec text.
- Commit messages: `feat:`, `fix:`, `refactor:`, `chore:`, `docs:`. Update the README, the
  CHANGELOG and the comments that your change touches in the same commit.

## Porting

See the README, section "Porting". A new port is a directory under `port/` that implements
`include/os_port_hw.h`; hardware facts that you did not read from a data sheet are YAML keys or
named constants, and are listed in the port's README under "Waits for the bench".
