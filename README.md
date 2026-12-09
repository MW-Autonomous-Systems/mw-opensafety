# mw-opensafety: an openSAFETY safety-node stack

**From MW Autonomous Systems (MW-AS).** A small, open-source, general-purpose safety-node (SN)
stack for openSAFETY over UDP, written in C11 for microcontrollers (no OS, no heap), with a
minimal safety configuration manager (SCM), a host test bench, and an interoperation harness
against the openSAFETY 1.4 reference stack. Use it, break it, improve it: issues and pull
requests are welcome (see [CONTRIBUTING.md](CONTRIBUTING.md)).

**Inspired by the openSAFETY reference stack.** This is an independent implementation, written
from the specification (EPSG WDP 304 V1.5.0). It takes its inspiration, and its interoperation
test peer, from the original openSAFETY reference stack, the project of the Ethernet POWERLINK
Standardization Group (EPSG) and B&R:

- the mirror used as the test peer: <https://github.com/rknall/openSAFETY>
- the original project on SourceForge: <https://sourceforge.net/projects/opensafety/>

No code of the reference stack is part of this repository: the interop image clones it at a
pinned commit inside the image only. The specification is cited by section and is not
included; the only spec data in the tree are short identifiers (frame IDs, polynomials) and the
App. 1 test vectors.

## Status

Host-tested and interop-tested. **Not certified. No safety integrity level is claimed.** Do not
use it in a safety function without your own safety process, review and certification.

- Host tests, a big-endian run, error-class sweeps, fuzzing, sanitizers, mutants and 100 %
  statement and branch coverage of `src/os_*.c` (results below).
- Interoperation against the openSAFETY 1.4 stack on UDP loopback: 25 rows pass, 8 differ from
  the spec reading of the 1.4 stack, 0 fail (details in [iop/README.md](iop/README.md)).
- The TMS570 port is an example that compiles and passes static checks. It has not run on a
  board; every device fact that was not read from a data sheet is listed under "Waits for the
  bench" below.

## What it supports, and what it does not

The stack implements a subset of EPSG WDP 304 V1.5.0 (openSAFETY safety node):

| Area | Supported | Not supported |
|---|---|---|
| Frames | SPDO (Data_Only, TReq, TRes), SSDO (long ID), SNMT; SF1 and SF2 compare, SDN coding, SCM UDID coding; CRC-8, CRC-16, CRC-32 tables with init and roll check | slim SSDO (rejected as TYPE), 40-bit CT, Init CT, `assign_Init_CT` |
| SPDO | one Tx and one Rx SPDO per SN instance, time synchronisation, delay and sequence checks, connection valid bit; the last payload byte is `ct_hi`, the high byte of the frame's own CT, checked by the receiver (cause `OS_REJ_CT_HI`), so a splice of two sub frames of different frames is rejected | additional SPDOs, `assign_additional_SADR` |
| SSDO | server: upload initiate (expedited read) and aborts | any write (every download is refused), segments, client, slim upload |
| SOD | static dictionary, commissioned parameter block in two flash slots with CRC-32 blocks, background re-check | writing the SOD over the bus, additional parameter sets, user parameters, block transfer |
| SNMT | SN: INIT, PRE-OP, OPERATIONAL, assign SADR, assign UDID, set_to_OP/PRE-OP, guarding, reset guarding, SN_FAIL, SN_ACK | extended services of the full state machine beyond the list above |
| SCM | optional minimal SCM: start-up chain, guarding, retries for up to 7 remote nodes and the local SN instances | a full SCM (domain management, parameter download) |
| Transport | one openSAFETY frame per UDP datagram, polled receive | other transports |
| Payloads | the SOD carries two application records (6000h command, 6100h status) of 9 and 12 bytes; the frame codec handles payloads up to `frame.payload_max_bytes` | other record layouts without editing `src/os_sod_rec.c` (open point) |

Other limits: instance masks are one byte, so `build.sn_instances` is 1 to 7; the tested
configurations are 1 SN without SCM and 7 SN with SCM.

## Layout

| Path | What |
|---|---|
| `include/`, `src/` | the core library, one `os_<module>.c` per module: `os_frame` (+ `os_crc`), `os_spdo`, `os_sod`, `os_ssdo`, `os_snmt`, `os_scm`, `os_port`, `os_stack` |
| `include/os_stack.h` | the one entry for the application: init, one call per pass, readers, application hooks |
| `include/os_port_hw.h` | the hardware seam: time base, UDP datagrams, data flash, firmware CRC |
| `port/host/` | fake seam for the host (controllable clock, datagram queues, RAM flash, fault-injection hook) |
| `port/tms570/` | example target port: W5500 UDP, RTI time base, F021 data flash (TMS570LS1114, big-endian Cortex-R4) |
| `examples/two_frame_link/` | the worked example application above `os_stack`: a command frame and a status frame, enable and stop logic |
| `config/opensafety.yaml`, `config/schema.py` | the one configuration file and its pydantic v2 schema |
| `gen/` | generated, checked in: `os_params_gen.h`, `os_crc_tab_gen.h` |
| `test/` | unit tests, `test/stack/` integration tests, `test/be/` big-endian runtime, `test/fi/` fault injector and error bench |
| `tools/` | generators, gates and the container runner `run-in-container.sh` |
| `iop/` | the interoperation harness against the 1.4 reference stack |
| `docker/` | toolchain image and interop image |

## Quick start

Everything runs in containers; only Docker is needed.

```
docker build -t mwos-tool:0.1 -f docker/toolchain.Dockerfile docker   # once, needs network
tools/run-in-container.sh test                                         # unit tests
tools/run-in-container.sh all                                          # every gate
```

The runner copies the tree into a throw-away directory, runs `make` in the image with no
network and deletes the copy; reports are left in `reports/last/`. On a host that has the
toolchain (gcc, `arm-none-eabi-gcc`, `qemu-user`, cppcheck, gcovr, Python 3.12 with pydantic,
PyYAML and mypy) you can run `make <target>` directly.

Using the stack in a firmware:

```c
#include "os_stack.h"

os_port_cfg_t port = {...};                    /* peers, local port, RTI clock, key values */
os_stack_set_app(my_app_hooks());              /* optional: your application, see below */
int r = os_stack_init(&port, os_port_time_us());   /* BOOT: OS_STACK_OK or the first failed stage */
/* every 0.5 ms pass: */
/*   1 inputs, and your own commands (an urgent frame is built in the same pass) */
os_stack_pass(os_port_time_us());              /* 2 to 6: poll, jobs, timers, app tick, SOD walk */
/*   7 your logic reading the application state and os_stack_sn_state / os_stack_any_op */
```

The stack owns every module instance and wires them. The application above it is a table of
hooks (`os_stack_app_t`: init, tick, link up/down, urgent frame, first-frame offset). With no
hooks installed the stack runs the safety node and does nothing else. `examples/two_frame_link`
is a complete example: a controller sends a command frame (enable, stop flags, E-STOP) per link
and receives a status frame (state, fault, echo); the device side refuses a frame whose flags,
device ID or install code do not fit and never lets a flag remove a stop.

## Configuration

One YAML file, `config/opensafety.yaml`, holds every tunable value: timers, limits, sizes and the
build configuration. `config/schema.py` (pydantic v2) states for every key its meaning, unit,
type, range, default and an example, and refuses unknown keys and inconsistent combinations
(for example an SPDO cycle too short for two time-request sets). `tools/gen_params.py` renders
`gen/os_params_gen.h` from it; `make gen` fails on drift and `make gen-write` rewrites the header.

The two build keys select the configuration:

```yaml
build:
  sn_instances: 1     # count, 1..7: SN instances (safety links) in the build
  scm: false          # bool: compile the minimal SCM
```

The header defines them with `#ifndef`, so a command-line `-DOS_BUILD_SN_INSTANCES=7u
-DOS_BUILD_SCM=1u` overrides the file; the Makefile test matrix uses that to build the two
tested configurations, named `DEVICE` (1 SN, no SCM) and `CONTROLLER` (7 SN, SCM).

## Porting

A port implements the hardware seam `include/os_port_hw.h` in a new directory under `port/`:

1. Time: `os_hw_time_init`, `os_hw_ticks` (100 us ticks, free running), `os_hw_rti_raw`.
2. UDP: `os_hw_udp_open`, `os_hw_udp_rx` (polled, never blocks), `os_hw_udp_tx`, `os_hw_rx_resync`.
3. Data flash for the two commissioning slots: `os_hw_flash_read`, `_erase` (one slot),
   `_program`, `_verify`. Slot k starts at k x `OS_SOD_SLOT_STRIDE`.
4. `os_hw_fw_crc` (CRC-32 of the image as boot computed it) and `os_hw_crc_selfcheck`.

Then fill the key values in `config/opensafety.yaml` (clock, ports, flash geometry), build
`os_*.c` plus your port as a library, call `os_stack_set_app` and `os_stack_init`, and call
`os_stack_pass` every 0.5 ms. Rules for the target build: no libc in the libraries (`make check`
refuses libgcc and libc symbols; supply `memcpy` and `memset` in your firmware), no heap, and
nothing in the pass may wait. `port/tms570/` is the reference: it needs a W5500 driver and one
GPIO read from the integrator (`port/tms570/os_tms570_board.h`) and the TI F021 flash library
(`os_f021.h` declares the few calls used).

Hardware facts that are not read from a data sheet are YAML keys (`port.flash_base_addr`,
`flash_sector_bytes`, `flash_prog_unit_bytes`, `flash_bank`, `hclk_mhz`, `safety_socket`, the
RTI clock) or named constants; a port lists what remains unverified.

## Targets

Run as `make <target>` inside the image, or `tools/run-in-container.sh <target>`.

| Target | What |
|---|---|
| `test` | host gcc, both configurations, gcov flags, runs every suite |
| `stack-test` | integration test of whole nodes: one controller and seven devices in one process |
| `be-test` | `arm-none-eabi-gcc -mbig-endian -mbe32`, run under `qemu-armeb`: every suite and the integration test |
| `target` | static libraries for both configurations, ARM and Thumb-2, with size reports |
| `check` | headers compile alone, `gcc -fanalyzer`, cppcheck, banned constructs, libc-free libraries, size limits, direct recursion |
| `cover` | gcovr statement and branch coverage of `src/os_*.c`, both configurations merged, gated by `tools/coverage_gaps.txt` |
| `err` | the OST-ERR and OST-VER suites with every sweep in full (all flips, pairs, triples, 10^6 random patterns) |
| `ver` | wider warnings, bounded loops, Python tools (mypy strict, self-tests), golden table drift, stack depth against `stack_budget_bytes`, the two gate fixtures, `rs` |
| `sanitize` | every suite under AddressSanitizer and UndefinedBehaviorSanitizer |
| `fuzz` | `tools/fuzz_rx.c`, 10^6 seeded patterns on the receive chain and on a whole node |
| `rs` | residual error probability (spec Eq. 4 to 9): Tab. 124 regression and the hourly rates against 1e-9 |
| `mutants` | two hand-made mutants of the stack must be killed by the guarding tests |
| `gen`, `gen-write` | schema self-check and header drift check; rewrite the generated headers |
| `golden-py` | regenerate the golden tables of the independent Python frame builder |
| `iop` | interoperation run against the 1.4 stack (in the interop image) |
| `all` | every target above except `gen-write`, `golden-py` and `iop` |

## Test gates and results

Results of one `make all` run (2026-12-10, inside `mwos-tool:0.1`, every gate passed):

| Gate | Result |
|---|---|
| Unit tests, host | DEVICE 292 passed, CONTROLLER 303 passed, 0 failed (about 4.6 million checks each) |
| Integration | 14 of 14: one controller and seven devices in one process, including the 600 s loss and jitter soaks (OST-STK-13, -14) |
| Big-endian (`qemu-armeb`) | DEVICE 292, CONTROLLER 303, integration 14 of 14, 0 failed |
| Error classes (`make err`) | 64 tests per configuration, 104.7 million checks each, 0 failed |
| Sanitizers | every suite under ASan and UBSan, both configurations, clean |
| Fuzz | 10^6 seeded patterns per configuration on the receive chain and a whole node, clean |
| Mutants | both killed (`os_frame_dec` by OST_ERR_06, `os_spdo_rx` by OST_ERR_10) |
| Coverage of `src/os_*.c` | 100 % statement (2538 of 2538) and 100 % branch (1637 of 1637), both configurations merged; no gaps listed |
| Residual error (`make rs`) | 99 values (Tab. 124 and extra rows), 0 mismatches, 0 cases above 1e-9 per hour at the 100 ms refresh |
| Stack depth of the pass | device 644 B, controller 748 B, against the 2,048 B budget (`stack_budget_bytes`) |
| Static checks | headers alone, `-fanalyzer`, cppcheck, banned constructs, libc-free libraries, size limits: pass |
| Golden frames | independent Python builder and the 1.4 peer frames decode and re-encode to the same bytes; table drift check passes |

The residual-error figures are design checks, not an integrity claim.

## Sizes

Measured by `make target` (`arm-none-eabi-gcc -Os`, Cortex-R4, big-endian, Thumb-2), core
library without the example and without the TMS570 seam, bytes:

| Module | Device text | Controller text |
|---|---|---|
| os_frame (+ os_crc) | 4,313 | 4,313 |
| os_spdo | 2,514 | 2,514 |
| os_sod | 5,697 | 6,052 |
| os_ssdo | 566 | 566 |
| os_snmt (+ os_scm) | 1,144 | 2,694 |
| os_port | 1,302 | 1,326 |
| os_stack | 1,388 | 1,732 |
| **Total flash (text + data)** | **16,928** | **19,201** |
| **RAM (data + bss)** | **976** | **4,450** |

The TMS570 seam adds 698 B of text. The ARM-state libraries are built too; `reports/last/` holds
the full per-module report after a run.

## Interoperation with the openSAFETY 1.4 stack

`make iop` runs 33 rows against the 1.4 stack on UDP loopback with a virtual clock:
**25 PASS, 8 DIFF-SPEC, 0 FAIL**. A DIFF-SPEC row is a difference between the 1.4 stack and the
V1.5.0 text (or between the two stacks) that blocks the row as written; it is filed, not
hidden. The 1.4 source is cloned at a pinned commit inside the image only. Findings (full
table with file and line in [iop/README.md](iop/README.md)):

| # | Point | 1.4 stack | V1.5.0 / this stack |
|---|---|---|---|
| 1 | CRC-8 polynomial of sub frame two | 0x2F for both sub frames | App. 1 uses 0xD5 for sub frame two |
| 2 | CRC-16 polynomial of sub frame one | 0x755B for both | App. 1: 0x5935 for one, 0x755B for two |
| 3 | CRC-16 byte order | low byte first | App. 1 listing stores high byte first |
| 4 | 1.4 CRC library | table CRC-16 functions skip every second byte | the peer uses the App. 1 algorithm |
| 5 | Naming of the CRC hooks | swapped relative to the integration guide | follows the spec |
| 6 | Reset guarding after guard loss | not repeated after the life time ran out | repeated (unconfirmed against spec text) |
| 7 | SN_FAIL for a refused timestamp | group 4, code 1 | group 2, code 0 (unconfirmed against spec text) |
| 8 | Init CT and 40-bit CT | not implemented | not adopted either: 16-bit CT |
| 9 | 1018h entries | no stack-version entries (sub 8, 9) | nine entries |
| 10 | Additional SADR list read | probes C801h and up for 1023 SADRs | not compared |
| 11 | Request_UDID for another SADR | answers only its own SADR | answers any ADR |
| 12 | Assign_SADR refusals | takes the SDN of a wrong-SDN frame | all-zero UDID reply |
| 13 | assign_UDID_SCM with another UDID | copies and echoes it | holds the commissioned one, answers all zero |
| 14 | Download requests | accepts slim and segmented download initiates | refuses every write, slim IDs rejected |
| 15 | 1C00h sub 2 | prescale in calls per frame (1) | refresh period in CT ticks (1000) |
| 16 | Own TReq starved by TRes | at the default `ts_ct` 2,100 roles A and B at 100 ms lose their link (at the old 1,000 role A at 50 ms did), clean at 5,000 | configuration choice (rule 7 sets the minimum; 5,000 with a 1.4 node), see iop/README.md finding F |

## Waits for the bench

These cannot run on the host and are not claimed:

- Cycle counts of decode, encode and one SOD walk slice, and the pass time (needs the RTI
  counter on a board). The real 2.5 ms datagram-to-safe-state bound depends on the Ethernet
  chip and SPI timing.
- A real power cut during a data flash program (partial commit word, ECC), erase and program
  times against `port.flash_timeout_ms`, ECC error reporting on read (never returned today).
- TMS570 seam: RTI counter block layout and clock source, W5500 burst read across the end of the
  receive buffer, whether RECV re-raises INTn while data remains (the seam polls the chip once a
  second as a net), SPI clock limit, the F021 constants of `port/tms570/os_f021.h` (recalled, not
  read from the TI header), bank, base address, sector size and programming unit (YAML keys),
  the CRC engine register code (the boot code must provide `os_hw_tms570_boot`).
- Real switch latency and jitter, and the real restart time of a node over a radio link.

## Licence

MIT, see [LICENSE](LICENSE): Copyright (c) 2026 MW Autonomous Systems (MW-AS). The TI register
header in `port/tms570/third_party/` keeps its own BSD-2-Clause notice.
