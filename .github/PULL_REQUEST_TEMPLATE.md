## What and why

## Checklist

- [ ] `make all` passes in the toolchain container (`tools/run-in-container.sh all`)
- [ ] `make iop` passes if the change touches the wire behaviour
- [ ] New code has tests; `src/os_*.c` stays at 100 % statement and branch coverage, or each gap
      is listed with its reason in `tools/coverage_gaps.txt`
- [ ] Every tunable value is a key in `config/opensafety.yaml` with its schema entry and
      `make gen-write` was run
- [ ] File <= 500 lines, function <= 50 lines, line <= 100 characters, SPDX header in new files
- [ ] README, CHANGELOG and comments that the change affects are updated
