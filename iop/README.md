# openSAFETY 1.4 reference peer (`iop/`)

A test peer built from the openSAFETY release 1.4 stack, golden frames made by it, and the harness
that runs our own safety-node stack (`os_*`) against it (rows
OST-IOP-nn). **Test tool only: no 1.4 code enters the firmware or this repository.**
The 1.4 source stays inside the image `mwos-iop:0.1`; this folder holds only our glue code, the
configuration headers and the generated golden frames.

Status: the peer, the golden frames and the harness (rows OST-IOP-00 to -53, 33 tests) are done;
`make iop` prints one verdict per row (see "Interop harness").

## Build and run

The image is built once from `docker/iop.Dockerfile` (Debian trixie slim, digest pinned; the 1.4 mirror
`rknall/openSAFETY` is cloned at commit `630495210c5aab1b39884b7b5c8feef62e95f245`, the hash is
checked and `.git` removed; network only at build time):

```
docker build -t mwos-iop:0.1 -f docker/iop.Dockerfile docker
```

Every make target runs in a throw-away container through the runner (no network, no host mounts):

```
tools/run-in-container.sh -i mwos-iop:0.1 -d iop <target>
```

| Target | What it does |
|---|---|
| `peer` | builds `out/ost_peer` (51 stack files, the 1.4 CRC library, 10 peer files) |
| `golden` | runs the in-process scenarios and writes `golden/*.hex` (check in with `RUN_COPYBACK`) |
| `smoke` | two processes on UDP loopback (`scm-controller` against `sn-device`, real clock, 3 s) and one run on the virtual clock; prints one status line |
| `sizes` | file, line and function size limits of `peer/` and `harness/` |
| `ostn` | builds our stack as two host programs, `out/bin/ostn-device` and `out/bin/ostn-controller` |
| `iop` | `peer ostn`, then every OST-IOP row (`IOP_ARGS='--only OST-IOP-04,OST-IOP-05'` runs some); report in `out/iop/report-iop.txt` |
| `all` | `peer golden golden-check smoke sizes` |
| `peek F=<file>` | debug aid: runs the emitter and prints the first lines of `golden/<file>` |

## Roles (`out/ost_peer <role> ...`)

| Role | What runs | Typical start |
|---|---|---|
| `sn-device` | one 1.4 SN with the DEVICE profile: Rx CMD (9 byte), Tx STS (12 byte); SADR assigned by the remote SCM | `ost_peer sn-device --bind 127.0.0.1:19201 --remote 127.0.0.1:19200 --sadr 2 --peer-sadr 3 --udid 020000000002 --scm-sadr 1 --scm-udid 020000000001 --clock real --run-ms 3000 --trace sn.txt` |
| `scm-controller` | the 1.4 SCM (instance 0) and, per device link, one local SN with the mirror profile (Tx CMD, Rx STS), up to 7; the SCM drives the remote DEVICE SN and the local SN | `ost_peer scm-controller --bind 127.0.0.1:19200 --scm-sadr 1 --scm-udid 020000000001 --device 2:020000000002:3:020000000003:127.0.0.1:19201 --clock real --run-ms 3000 --verbose` |
| `frames` | in-process SCM, CONTROLLER SN and DEVICE SN in six scenarios; writes the golden files | `ost_peer frames --out golden` |

`--device RSADR:RUDID:LSADR:LUDID:IP:PORT` names the remote DEVICE SN (SADR, 6 byte UDID in 12 hex
digits) and the local SN of the link (SADR, UDID) and the UDP address of the remote board. Repeat
up to 7 times. Transport is one frame per UDP datagram. Frame order on the wire: sub frame ONE,
then sub frame TWO.

Clock: `--clock virtual` (default) advances only on stdin commands `tick N` (N passes of
`cycle_us`, default 500 us = 5 CT ticks) and prints `t=<us> us tx=.. rx=.. err=..` after each;
`quit` ends. `--clock real` follows the monotonic clock. `--run-ms N` stops after N ms of peer
time. `--trace FILE` writes every frame as `<us> TX|RX inst=<n> link=<n> <hex>`.
`--verbose` logs stack errors and SCM events to stderr, and one `rx-spdo inst seq device install a b`
line for every SPDO the 1.4 stack accepted (how the harness sees what it took).

## Parameters

Every number the peer commissions into the 1.4 SOD is a named value with a default in
`peer/peer_params.c` and an override `--set key=value` (decimal or `0x` hex): `cycle_us`,
`guard_time`, `life_factor`, `preop_signal`, `preop_retries`, `sct`, `consec_treq`, `delay_treq`,
`delay_sync`, `min_sync_delay`, `max_sync_delay`, `min_spdo_delay`, `max_spdo_delay`,
`best_tres_delay`, `treq_cycle`, `refresh_prescale`, `spdo_period_us`, `num_tres`, `sdn`,
`snmt_timeout`, `snmt_retries`, `ssdo_timeout`, `ssdo_retries`, `max_ssdo_payload`,
`poll_interval`, `param_timestamp`, `param_crc`, `device_id`, `install_code`, `sts_state`,
`sts_fault`, `cmd_flags`, `vendor_id`, `product_code`, `revision`. Times in SOD objects are CT ticks
of 100 us (1200h sub 3 = 2). Values the spec does not fix are marked `unknown` in the source;
they are the 1.4 demo defaults or a stated stand-in and the bench settles them: `preop_retries`,
`consec_treq`, `delay_treq`, `delay_sync` (default 10,000 ticks, the demo has 1), `min_*`,
`best_tres_delay`, `treq_cycle`, `num_tres`, and the SCM-side timeouts and retries.

## Profile and stack scaling (`peer/cfg/EPLScfg.h`)

One SPDO pair per link. CMD 9 byte (device_id u16, flags u8, install_code u32, seq u8, ct_hi u8) and
STS 12 byte (device_id u16, install_code u32, state u8, fault_code u16, echo_seq u8, seq u8, ct_hi u8)
as SOD objects 6000h (5 entries) and 6100h (7 entries). Both are above 8 byte, so CRC-16 is used.
16-bit CT (the 1.4 stack has no 40-bit CT). `EPLS_cfg_MAX_INSTANCES` 8 (instance 0 = SCM node,
1 to 7 = SNs), `EPLS_cfg_MAX_PYLD_LEN` 12, SCM list of 14 nodes (both ends of 7 links). The
defaults of 6000h and 6100h are the example's safe image (CMD flags 02h, STS state FFh, fault FFFFh).

## Module map (`peer/`)

| File | Job |
|---|---|
| `cfg/EPLScfg.h`, `cfg/EPLStarget.h` | our scaling of the stack and the host target types (written for the peer) |
| `peer_hnf.c` | SHNF: App. 1 CRCs (`HNFiff_*`), transmit blocks, sub frame swap (TWO,ONE to ONE,TWO), frame length |
| `peer_sod.c` | SOD tables of all instances built at start-up; SCM lists (C400h, CC00h) |
| `peer_sapl.c` | SAPL callbacks: error log, parameter checksum accept, switch to OPERATIONAL, SCM events |
| `peer_app.c` | cyclic loop, receive queue, routing of frames between instances and UDP links, CMD/STS data |
| `peer_net.c`, `peer_net.h` | UDP socket, links, frame trace |
| `peer_params.c` | defaults and `--set` |
| `peer_main.c` | command line, roles, run loop |
| `peer_frames.c`, `peer_goldsel.c`, `peer_golden.c` | scenarios, selection of golden frames, decoder and CRC report |

## What the peer does not do

- It does not recompute the SOD CRC32. The parameter checksum domain 1018h sub 6 (timestamp and one
  CRC32 word) is commissioned from `param_timestamp` and `param_crc`; the SN accepts it
  (`peer_sapl.c`) and the SCM compares it with the same value. Our `os_sod` CRC block is checked
  in the os_sod tests, not here.
- No SOD download, no additional parameter sets, no block transfer, no user parameters.
- The SCM never acknowledges a UDID mismatch (`SAPL_ScmUdidMismatchClbk` only logs): the node
  stays out of the domain, which is what OST-IOP-53 wants.
- No fault injection of its own: `fi` of the fake seam sits in front of our stack, not here.
- It runs on a 64 bit host. The 1.4 stack keeps SOD entry handles in 32 bit (`dw_hdl`,
  `PTR_TYPE UINT32`), so the peer is linked non-PIE (all statics below 4 GB). Do not build it PIE.

## Golden frames

`golden/README.md` lists every file, how it was made and which spec table it checks. Regenerate
with `golden` and `RUN_COPYBACK="iop/golden"`.

## Interop harness (rows OST-IOP-00 to -53)

`make iop` (also `make iop` in the repository root, which delegates here) builds our stack as host programs and
runs the 33 rows against the 1.4 peer, all in the one container: processes on UDP loopback,
no network, a virtual clock, seeded random numbers. It prints one line per row (ID, PASS, FAIL or
DIFF-SPEC, first mismatch or what was measured), one summary line, and writes
`out/iop/report-iop.txt`; traces and peer logs stay in `out/iop/<row>-<n>/`. Exit status 1 only for
FAIL. The image `mwos-iop:0.1` is unchanged (gcc, make, python3 are enough).

| Piece | Job |
|---|---|
| `harness/ostn_*.c`, `udp_seam.[ch]` | one node of our stack per process: DEVICE (`ostn-device`) or CONTROLLER (`ostn-controller`) built from `../src`, `../port/host` and `../examples` (the fake seam keeps clock, flash and CRC check; its three UDP functions are renamed away and `udp_seam.c` supplies them over real sockets). Commissioned values come from the block builder of the unit tests (`../test/tb_sod.c`); `--set key=value` overrides any of them. Commands on stdin: `tick N` (N passes of 500 us), `state`, `stat`, `sod I IDX SUB`, `cmd I FLAGS`, `status STATE FAULT`, `preop I`, `fi ...`, `take`, `put HEX`, `quit` |
| fault injector (`fi`) | drop, flip a byte, cut or add bytes, duplicate, swap, delay, seeded random loss, FIFO jitter (`fi jitter DIR MAX_TICKS SEED [SPIKE_PERMILLE SPIKE_TICKS]`: every datagram waits 0 to MAX_TICKS of 100 us, a share of them up to SPIKE_TICKS; never reordered, never early), all per direction and optional frame ID; `hold` parks every matching frame for the script (`take`, `put`) |
| `harness/iop_rig.py` | starts the processes and steps them in lockstep (one `tick` after the other, one pass per hand-over), so a datagram sent in one pass is read in the next |
| `harness/iop_frame.py` | frame decoder and encoder written from the spec and the golden frames (CRC-8 0x2F, CRC-16 0x755B low byte first, SDN and UDID coding), independent of the C code |
| `harness/iop_pyscm.py` | a third SCM in Python: SNMT start-up chain and any raw frame, against our SN and the 1.4 SN alike |
| `harness/iop_topo.py` | role A (1.4 SCM drives our DEVICE), role B (our CONTROLLER drives a 1.4 SN, up to 7), raw-SCM scenarios PO (our DEVICE) and PP (1.4 SN), PX (1.4 SCM and 1.4 SN). Role C (SPDO between our SN and a 1.4 SN under one SCM) is observed inside A and B |
| `harness/iop_t_*.py` | the tests: `basic` (-00 to -11), `snmt` (-12 to -21, -50, -53), `ssdo` (-03, -30 to -35, -40), `err` (-52), `long` (-51) |

A run is repeatable: the clock moves only on `tick`, loss and jitter use fixed seeds, and loopback
delivers a datagram before the sender's next call returns. The rig hands the processes over every
pass (0.5 ms, `HANDOVER_PASSES` of `iop_rig.py`; the `step` argument of `run` is only a polling
interval). Reason (finding F): the processes run one after the other, so with n passes per
hand-over a frame of one node reaches the other up to n - 1 passes before its send time. That is a
negative latency, which no network has; the 1.4 receiver rejects such a frame as too early (SPDO
delay below the minimum, error 0x2823 of `SPDOerr.h`), drops its time sync and holds connection
valid at 0 for 1.2 s, our receiver does the same (EARLY). With a step of 5 ms (10 passes) role A
therefore lost its link every 11 s even without loss, and with random steps of 0.5 to 2 ms it
flapped 90 times in 200 s; this is a property of the rig, not of either stack. A real board has a
0.5 ms pass and a causal wire: a frame built in a pass is never read before that pass, so the
measured delay is at least the turnaround of the TRes (one pass) and the minimum of 1 tick holds.
Network jitter is modelled in the seam instead (`fi jitter`, FIFO, never early).

Verdicts of the last run (25 PASS, 8 DIFF-SPEC, 0 FAIL):

| Row | Roles | What it checks | Verdict |
|---|---|---|---|
| 00 | peer | 1.4 SCM and 1.4 SN reach OPERATIONAL; the findings table below has 10 or more rows | PASS |
| 01 | A, B | all frames both ways decode clean with the independent decoder; CRC-8 and CRC-16 frames both ways; encode(decode(x)) = x | PASS |
| 02 | A, B | SF2 coded with the SCM UDID after the CRC on SPDO and SSDO, not on SNMT; n = 0, 1, 8, 9 seen. No SPDO or SSDO frame of n = 0 exists in the profile (bench) | PASS |
| 03 | A, B | n = 240, 241, 254, LE against length, SF1 against SF2 sent by the raw SCM: ours rejects all; the 1.4 SN rejects all too (and then stays silent for a good request: finding D) | PASS |
| 04 | C | CMD (9 B) and STS (12 B) payload equal both ways, CT increasing | PASS |
| 05 | C | every TRes echoes the TR of an earlier TReq, both directions | PASS |
| 06 | C | sync completes both ways, no LATE or EARLY reject, valid bit agrees after the 1.4 SN settled (2.4 s in role A) | PASS |
| 07 | C | ID bit 2 (6 bit ID bit 0) is 0 before sync and 1 after, SPDO type bits alike | PASS |
| 08 | C | TADR 300 and 301 (bits 8, 9) packed alike; Data Only TR 0 both | PASS |
| 09 | C | link survives the CT wrap at 6.55 s; replayed frames rejected OLD_CT | PASS |
| 10 | C | peer silent: link down at SCT, resynchronised after | PASS |
| 11 | C | SCT 600 ms: our timeout 600 ms, 1.4 timeout 596 ms (1400h sub 2 is the SCT in both) | PASS |
| 12 | A, B | Response_UDID equal (ADR 1, TADR = SADR, UDID); Request_UDID for another SADR | DIFF-SPEC (row 11) |
| 13 | A, B | Assign_SADR: right values equal; foreign UDID silent in both; wrong SADR or SDN | DIFF-SPEC (row 12) |
| 14 | A, B | assign_UDID_SCM equal, next SSDO decoded; another UDID | DIFF-SPEC (row 13) |
| 15 | A, B | assign_additional_SADR: neither stack answers or changes state | PASS |
| 16 | A, B | chain to status_OP equal (busy resent); wrong timestamp: ours FAIL group 2 code 0, 1.4 group 4 code 1 | DIFF-SPEC (row 7) |
| 17 | A, B | guard answers 03, 03, then 01 after guard time x life factor (1.2 s), both stacks | PASS |
| 18 | A, B | reset guarding limit 3: both send 3 frames, then stay silent | PASS |
| 19 | A, B | set_to_PRE_OP answered by status_PRE_OP in both (ours adds one reset guarding frame, the 1.4 SN none) | PASS |
| 20 | A | forced PRE_OP: the 1.4 SCM re-runs the chain and our SN is OPERATIONAL again after 45 ms | PASS |
| 21 | A, B | SN_ACK draws no answer; the next correct set_to_OP reaches OPERATIONAL | PASS |
| 30 | A | 39 objects of our SOD read through SSDO, 10 compared by value, SANo 65,535 then 1 answered by both; the 1.4 SOD lacks 1018h sub 8 and 9 | PASS |
| 31 | A | download, slim, segmented, preload requests | DIFF-SPEC (row 14) |
| 32 | A | abort frames equal byte for byte (LE 8, DB0 0x04, 0x06020000); padding equal | PASS |
| 33 | A | repeated SANo and SANo + 3 answered alike | PASS |
| 34 | A | 1800h, 6000h, 6100h read: index bytes low first, CMD mapping equal | PASS |
| 35 | A | 100Ch, 1200h sub 3 equal; 1C00h sub 2 and 1018h sub 8, 9 differ | DIFF-SPEC (rows 15, 9) |
| 40 | A, C | not run as a test: this stack has a 16-bit CT and the 1.4 stack has no 40-bit CT or Init CT (both ignore assign_Init_CT) | DIFF-SPEC (row 8) |
| 50 | B | chain for 1 SN (795 ms) and 7 SN (545 ms) to OPERATIONAL with the minimal SCM; a restarted 1.4 SN is re-guarded (1.95 s) | PASS |
| 51 | A, B, C | 10 minutes at 100 ms and 50 ms, 1 % loss, 0 to 2 ms jitter and 2 % spikes to 160 ms, each case at the default `ts_ct` 2,100 and at 5,000: no state change, no unexpected reject | DIFF-SPEC (row 16, finding F): all four cases clean at 5,000; at 2,100 roles A and B at 100 ms lose their link 4 times each per 600 s, the 50 ms cases are clean; at the former default 1,000 role A at 50 ms lost its link twice |
| 52 | A | the OST-ERR set against the 1.4 receiver: every single flip and 600 seeded double and triple flips rejected, resend and swap ignored, drops tolerated, silence times out, other SADR, SDN and UDID rejected, ADR 1 to 1023 accepts only SADR 2, delay sweep (OST-ERR-30) | PASS |
| 53 | A, B | a frame coded with another SCM UDID is answered by neither stack; role A with a 1.4 SCM of another UDID never reaches OPERATIONAL | PASS |

Findings and observations (not rows of the table above):

- **A. 1.4 SCM list.** `SCM_Activate` fails (error 0xF107, SOD read) when both SADRs of a device are
  60 or more; role A therefore uses SADR 2 and 3, role B keeps 200 + k and 100 + k.
- **B. Peer defect (fixed).** `peer_app.c` could not route an SNMT or SSDO request to the local
  SN of a device link (the SN has a UDP link of its own); fixed, golden frames unchanged.
- **C. Parameters.** The 1.4 SCM repeats a lost SNMT request after `snmt_timeout`. Its stand-in of
  1 s runs past our life time of 1.2 s (one lost guard then drops our SN to PRE-OP); the harness
  sets 250 ms like the minimal SCM here (parameter, bench value open).
- **D. 1.4 SSDO server** answers nothing after the oversize frames of row 03 (peer state, not
  followed up).
- **E. 1.4 connection valid bit.** In role A the 1.4 SN holds it at 0 for about 2.4 s after
  start-up, and re-syncs on a 1.2 s cycle (observed from the SCT, `treq_cycle` and `delay_sync`
  stand-ins of `peer_params.c`); ours rejects frames with bit 0 as NOT_SYNCED (about 23 in the first
  seconds).
- **F. OST-IOP-51.** The first run counted 17 to 21 state changes in 600 s in role A and 34 to
  44 in role B. Four causes, three of them in the harness:
  1. *Hand-over skew of the rig.* The rig advanced the nodes in chunks of 1 to 4 passes, so a frame
     reached the other node up to 3 passes before its send time. The 1.4 receiver flags that as
     SPDO delay too short (`SPDOrxConsSm.c:429-445`, error 0x2823), drops its time sync and holds
     connection valid at 0 for 1.2 s; our receiver does the same (EARLY). Without any loss, steps
     of 4 passes gave 91 flaps in 200 s, steps of 2 passes with 1 % loss none. The rig now hands
     over every pass (`HANDOVER_PASSES`); the 5 ms step that made role A flap every 11 s models
     nothing a network does and our stack need not tolerate it (a real frame is built in a pass,
     sent after it and read in a later one, so the measured delay is at least one pass).
  2. *RTI wrap of the seam.* `udp_seam.c` took its tick as `os_hw_rti_raw() / 1000`; the 32 bit
     counter wraps after 429.5 s, a datagram parked at that moment stayed "not due" for another
     429 s and every case dropped its link once at 430 s. The seam now extends the counter to
     64 bit (`udp_seam_now_ticks`). The stack itself crosses the wrap without a flap (OST-STK-13,
     -14 run 600 s).
  3. *Peer stand-ins m = 1, n = 1.* The peer sent one TReq per round and answered with one TRes; one
     lost frame (1 % loss) then left the 1.4 SN without sync for its 1.2 s recovery, longer than
     our 1 s link-down time (1 to 2 flaps per 600 s in role B). Row 51 now sets the default values
     m = 2 and n = 3 (`consec_treq`, `num_tres`).
  4. *1.4 TReq starvation (DIFF-SPEC, row 16).* The 1.4 SN answers each TReq with a train of
     3 TRes at its refresh period, builds the TRes before its own TReq and sends one frame per
     call (`SPDOmain.c:295-312`), so its own TReq finds a slot only when our requests come more
     than n x P apart (150 ms at 50 ms, 300 ms at 100 ms). A 1.4 reference older than 6.5 s wraps
     the 16 bit CT difference, `ProcessData` reads it as a too-short delay
     (`SPDOrxConsSm.c:429-445`, `w_deltaTProd > w_deltaTCons`) and the SN sets connection valid
     0 until its next sync; our link is down while it does (frames with valid 0 are not mapped,
     link-down 1 s). At the default `ts_ct` 2,100 (the rule 7 minimum 2,015 rounded up) our
     consumer asks about every 300 ms, so the 1.4 SN starves at P = 100 ms in both roles (8
     state changes per 600 s) and the 50 ms cases are clean; at the former default 1,000 our
     requests often fell inside the 1.4 train and were ignored, which left it room at 100 ms but
     not at 50 ms (the longest gap between two 1.4 TReq was 9 s). With `ts_ct` 5,000 (YAML
     `spdo.ts_ct`, allowed by rule 2) all four cases are clean and the gap is 1.2 to 1.4 s. The
     value is a configuration decision of the project: the default between nodes of this stack,
     5,000 with a 1.4 node.
  Result: 4 cases x 600 s with no state change at `ts_ct` 5,000 and 2 of 4 at 2,100. One frame in
  600 s can be LATE in role B (the reference comes from a later TRes copy, which reads k x P too
  long, against 2 x 160 ms of jitter and a 322.5 ms window); one frame is rejected, the link stays.
- **G. 1.4 SN and the SCM UDID.** The 1.4 SN adopts the UDID of assign_UDID_SCM (row 13), so a 1.4
  SN configured with another SCM UDID reaches OPERATIONAL under our SCM; the coding check is
  OST-IOP-53 with raw frames.

Waits for the bench (cannot run on loopback): real switch latency and jitter; a 1.4 SCM driving
the real board; the 1.4 values the stand-ins stand for (`delay_sync`, `treq_cycle`,
`consec_treq`, `num_tres`, `snmt_timeout`, `snmt_retries`); an SPDO or SSDO frame of n = 0 (none in
the profile); the 40-bit CT rows (OST-IOP-40, not adopted).

## 1.4 against V1.5.0

No decision is taken here; each row is a finding for a ruling. "1.4 file:line" is in the 1.4 mirror
at the pinned commit; "spec" is EPSG WDP 304 V1.5.0, cited by section. Evidence files are in `golden/`.

| # | Point | 1.4 behaviour (file:line) | V1.5.0 (section, text line) | Evidence |
|---|---|---|---|---|
| 1 | CRC-8 polynomial of sub frame TWO | 0x2F for both sub frames: one macro `SHNF_Crc8Calc` for both calls (`SHNF.h:112`, `SFSser.c:282-285`, `SFSdeser.c:284-285`) | App. 1 reference code uses 0xD5 for sub frame two (`c_poly2`result 0x4F). Tab. 8 (5.1.2.6) lists one CRC-8 polynomial. The history of version 1.0.7b says both sub frames use the same polynomial since then: App. 1 looks stale | `crc_stack_polys.txt`: 851 short frames, sf2 matches 0x2F 851 times, 0xD5 never; `crc_app1.hex` vector 2 |
| 2 | CRC-16 polynomial of sub frame ONE | 0x755B for both sub frames, 0x5935 for both in SLIM SSDO frames (`SHNF.h:113-114`, `SFSser.c:262-273`, `SFSdeser.c:299-306`) | App. 1 uses 0x5935 for sub frame one and 0x755B for sub frame two (`c_poly3`, `c_poly4`: 0x0374 and 0x7031). Tab. 8 gives 0x5935 for SLIM SSDO only, 0x755B for all else, for both sub frames | `crc_stack_polys.txt`: 132 long frames, sf1 matches 0x755B 132 times, 0x5935 never; `crc_app1.hex` vectors 3 and 4 |
| 3 | CRC-16 byte order on the wire | low byte first (`SFSser.c:276-277` through `SFS_NET_CPY16` on a little endian host, `SFS.h:217-224`) | App. 1 listing stores the high byte first | all 132 long frames in `all_*.hex` report `lo-first`; note open point A5 of ext-S1 |
| 4 | The 1.4 CRC library | `tools/oschecksum/crc.c`: `crc16ChecksumPoly` (line 115-141) steps `pBuffer` twice per byte (lines 127/132 and 138), so the table CRC-16 functions `crc16Checksum`, `crc16Checksum_AC9A` (lines 143-152) skip every second byte; the bitwise `crc16ChecksumCalculator*` (lines 79-113) take the Koopman values 0xBAAD and 0xAC9A as the polynomial. `crc8Checksum` (line 175) is right for 0x2F only. `uc_openSAFETY_CRC8` and `ui_openSAFETY_CRC16` (`crc_protocol.c`) reproduce all four vectors. The stack itself has no CRC code: `HNFiff_*` are the integrator's (`SHNF.h:112-114`); the peer uses the App. 1 algorithm | App. 1 vectors| `crc_app1.hex`: per vector the result of each routine, ok or DIFF |
| 5 | Naming of the CRC hooks | `SHNF_Crc16Calc` maps to `HNFiff_Crc16_755B_CalcSwp`, `SHNF_Crc16CalcSlim` to `HNFiff_Crc16CalcSwp` (`SHNF.h:113-114`) | the 1.4 integration guide (`doc/integration_guide/integrate_sn_necessary.md:20,22`) describes the two the other way round (CRC16 and "755B for configuration data"); Tab. 8: 0x755B for all frames except SLIM SSDO | read in source; the peer follows `SHNF.h` |
| 6 | Reset guarding after guard loss | the refresh timer is checked only before the SADR is assigned (`SNMTSsnstate.c:432`, state `k_ST_WF_SADR_ASS_STEP1`); after the life time ran out the SN goes to PRE-OPERATIONAL (`SNMTSsnstate.c:1581-1595`) and waits for SN_set_to_OP, no SNMT_SN_reset_guarding_SCM follows | 5.6.4.6: the signal is sent "during operational and boot-up phases" | scenario `guard-loss`: SN left OPERATIONAL at 1,836,000 us, no frame from either SN until the end at 2.5 s; `no-scm` shows the signal before SADR assignment. Unconfirmed against the 5.7.6.2 figure |
| 7 | SN_FAIL for a refused checksum or timestamp | group 4 (openSAFETY stack), code 1 (`SNMTSsnstate.c:1157-1162`, `SNMTSapi.h:59-61,75`) | the SN power-up figure names group "Parameter" (2), code 0; Tab. 34/35: groups 0 to 5, code 0 default, 1 to 255 vendor specific | `snmt_fail_ack.hex`: DB = 07 04 01. Unconfirmed which figure branch applies |
| 8 | Init CT and 40-bit CT | no `SNMT_assign_Init_CT` (0x10/0x11), no 40-bit CT: the service table stops at the extended service request (`SNMT.h:45-51`); CT is 16 bit | Tab. 31lists 0x10 and 0x11;defines the 40-bit initial value | read in source; matches the design decision of a 16-bit CT |
| 9 | 1018h and the version check | the SCM reads 1018h sub 1, 2, 3 and 6 by SSDO (`SCMverDvi.c:57,65,176`); there is no stack version entry. The peer SOD holds 7 entries as the 1.4 demo does | 5.6.4.8: nine entries, sub 8 and 9 identify the stack version; 5.7.14 /the SCM reads the version entry | `ssdo_read_1018_06.hex`; reads of sub 1, 2, 3 and 6 in `all_startup.hex` |
| 10 | Additional SADR list read | at activation the SCM probes SOD objects C801h and up for each of 1023 SADRs (`SCMbase.c:457-494`) | not compared: C800h is not covered by the spec sections that were checked | read in source |
| 11 | Request_UDID for another SADR (OST-IOP-12) | the 1.4 SN answers only a request that names its own SADR (observed; filter not located in the source) |to -06: our design answers for any ADR (OST-SNMT-02; `os_snmt.c:236`) | `out/iop` run of OST-IOP-12 |
| 12 | Assign_SADR refusals (OST-IOP-13) | wrong SADR: silent. Wrong SDN: the SN takes the SDN of the frame as its own (`SDN_SetSdn`, `SNMTSsnstate.c:544-547`) and answers with its real UDID |UDID right, SADR or SDN wrong: all-zero UDID (ours does this for both) | OST-IOP-13 |
| 13 | assign_UDID_SCM with another UDID (OST-IOP-14) | the SN copies the UDID of the request and echoes it (`SNMTSsnstate.c:609-620`): the SCM UDID is assigned | ours holds the commissioned SCM UDID and answers all zero for another one | OST-IOP-14, -53 |
| 14 | Download requests (OST-IOP-31) | the SSDO server accepts a slim download and a segmented download initiate (answers 0x21, 0x29) and aborts the preload requests with 0x05040001 | ours rejects slim IDs as TYPE (no answer, by design), refuses every write with abort 0x06010002, answers upload preload like a plain upload, -21) | OST-IOP-31 |
| 15 | 1C00h sub 2 (OST-IOP-35) | refresh prescale: calls of `SPDO_BuildTxSpdo()` per frame (value 1) | ours: the refresh period in CT ticks (value 1000); 1400h sub 2 is the SCT in both (OST-IOP-11: 600 ms in ours, 596 ms in the 1.4 SN) | OST-IOP-35, -11 |
| 16 | Own TReq starved by TRes (OST-IOP-51) | one Tx frame per `SPDO_BuildTxSpdoIx` call, a pending TRes before a TReq before data (`SPDOmain.c:295-312`); every TReq restarts a train of n TRes at the refresh period; a reference older than 6.5 s wraps `w_deltaTCons`/`w_deltaTProd` and is flagged "too short" (`SPDOrxConsSm.c:429-445`) |: a TReq that arrives while the producer answers is ignored (ours: `os_spdo_rx.c` `producer_trigger`), so the producer ends its train and sends its own TReq | OST-IOP-51, role A at 50 ms, `ts_ct` 1,000: longest gap of the 1.4 TReq 9 s, error 0x2823 |

Findings that settle open points of the spec reading without being a difference:

- **UDID coding against the CRC (OST-IOP-02):** the SCM UDID is XORed onto the first 6 bytes of
  sub frame TWO after the CRC is computed on send (`SFSser.c:291`) and removed before the CRC is
  checked on receive (`SFSdeser.c:207`). CRC2 covers the SDN-coded bytes without the UDID. The
  golden files show it: CRC2 matches only over the decoded bytes. The UDID is applied to SPDO and
  SSDO frames only, not SNMT (`SFSmain.c:130`).
- **SDN coding:** byte 0 and byte 1 of sub frame TWO carry ADR and ID XOR the SDN; the decoded SDN
  is 1 in every golden frame.
- **Sub frame order in the stack's memory block (integration guide):** `SFS_FrmSerialize` builds sub
  frame TWO first and sub frame ONE second ("twisted", `SFSser.c` notes at the block set-up); the
  SHNF must send ONE first. The peer swaps them in `peer_hnf.c`. A SLIM SSDO frame carries no
  payload in sub frame TWO (header and CRC only), as 5.1.1.2 says.
- **Frame length:** wire bytes = 2 LE + 11 for LE up to 8 (CRC-8), 2 LE + 13 above (CRC-16); SLIM
  SSDO: LE + 9 + 2 CRC bytes.
- **Cyclic duties not named in the integration guide:** `SNMTM_BuildRequest()` and
  `SSDOC_BuildRequest()` must be called every pass when the SCM is built in, or response
  timeouts and retries never run. `SNMTS_PassParamChkSumValid()` and `SNMTS_EnterOpState()` must
  be called after the callback has returned; called inside it, the stack stays busy. The
  refresh-prescale object of a Tx SPDO counts calls of `SPDO_BuildTxSpdo()`, so the call rate is
  the SPDO rate (`SPDOapi.h` note).
- **Defaults are zeroed:** `SOD_Init` clears every object without a default value, so the SCM
  list rows are written after `SSC_InitAll()`.

Difference count: **16** (rows 1 to 16; rows 6, 7 and 10 are unconfirmed against the spec text).
