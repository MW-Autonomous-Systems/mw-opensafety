# Golden frames from the openSAFETY 1.4 reference peer

Frames the openSAFETY 1.4 stack put on the wire, for the `os_frame` unit tests (OST-FRM-nn) and the
interoperation rows OST-IOP-nn. Made by `make -C iop golden` (in the image `mwos-iop:0.1`, see
`../README.md`); regenerating gives byte-identical files (virtual clock, no random input).

## How they were made

- Stack: openSAFETY release 1.4, mirror `github.com/rknall/openSAFETY`, commit
  `630495210c5aab1b39884b7b5c8feef62e95f245`, SN and SCM sources unchanged.
- Configuration: `peer/cfg/EPLScfg.h` (our profile: one SPDO pair, CMD 9 byte Rx / STS 12 byte Tx,
  16-bit CT, SOD 6000h with 5 and 6100h with 7 entries, CRC-16 above 8 byte payload). CRC hooks:
  the App. 1 algorithm (`peer/peer_hnf.c`), polynomials as `SHNF.h` maps them (0x2F; 0x755B; 0x5935
  for SLIM SSDO).
- Fixed values: SDN 1; SADR 1 (SCM), 2 (DEVICE SN), 3 (CONTROLLER SN); SCM UDID `02 00 00 00 00 01`,
  DEVICE UDID `...02`, CONTROLLER UDID `...03`; device id 1, install code 0x11223344, STS state 0, fault 0.
  Timing: pass 500 us, frame period 100 ms, other values as in `peer/peer_params.c`.
- Six in-process scenarios on a virtual clock: `startup`, `param-mismatch` (the SCM expects another
  CRC32 word), `timestamp-refused` (the SCM sends another timestamp), `guard-loss` (the SCM stops
  guarding at 1.2 s), `udid-request` (the SCM expects an all-zero UDID and times out), `no-scm`
  (no SCM started).

## Format

One frame per pair of lines: a comment line (`# <scenario> t=<us> from instance <n>: <kind>: sf1
... | sf2 ... | sdn=.. sf1:<crc check> sf2:<crc check>`) and the frame as hex bytes. The comment names
every field: sub frame one (ADR, ID, LE, CT low byte, data bytes, CRC1) and sub frame two
(ADR xor SDN, ID, CT high byte, TADR, TR, data bytes, CRC2). Wire order: sub frame ONE first, then
TWO. CRC-16 is stored low byte first. For SPDO and SSDO frames sub frame two is shown with the SCM
UDID removed (the bytes on the wire carry it XORed onto the first 6 bytes); `sf2 over coded bytes`
shows the CRC does not cover the coded bytes. `crc check` says which polynomial reproduces the
stored CRC (`c8[2F=ok D5=no]`, `c16[5935=no 755B=lo-first]`).

## Files

| File | Content | Checks (spec V1.5.0) |
|---|---|---|
| `crc_app1.hex` | the four App. 1 sub frames with the reference CRC, and the result of the peer algorithm and of three 1.4 routines per vector | App. 1: 0x3C, 0x4F, 0x0374, 0x7031; Tab. 8 |
| `crc_stack_polys.txt` | which polynomial the 1.4 stack used per sub frame over all captured frames | 5.1.2.6, Tab. 8 (OST-IOP-01) |
| `snmt_assign_sadr.hex` | SNMT_Assign_SADR and SNMT_SADR_assigned | 5.4.2, Tab. 28 (OST-IOP-13) |
| `snmt_assign_udid_scm.hex` | SNMT_assign_UDID_SCM (0x0E) and the response (0x0F), LE 7 | 5.4.3.8, Tab. 42 (OST-IOP-14) |
| `snmt_set_to_op.hex` | SN_set_to_OP with timestamp, SN_busy (0x09), SN_status_OP (0x03) | 5.4.3.2, Tab. 33 (OST-IOP-16) |
| `snmt_set_to_pre_op.hex` | SN_set_to_PRE_OP (0x00) and SN_status_PRE_OP (0x01) | 5.4.3.1, Tab. 32 (OST-IOP-19) |
| `snmt_fail_ack.hex` | SN_FAIL (0x07, group and code) and SN_ACK (0x0C) | 5.4.3.2 Tab. 33, 5.4.3.3 Tab. 37 (OST-IOP-16, -21) |
| `snmt_guard.hex` | SCM_guard_SN (0x08) and the SN status response | 5.4.3.6, Tab. 40 (OST-IOP-17) |
| `snmt_reset_guarding.hex` | SNMT_SN_reset_guarding_SCM (ID 101111, ADR 1, TADR 1, LE 0) | 5.4.2, Tab. 30 (OST-IOP-18) |
| `snmt_request_udid.hex` | SNMT_Request_UDID and SNMT_Response_UDID | 5.4.1, Tab. 27 (OST-IOP-12) |
| `ssdo_read_1018_06.hex` | SSDO read request and response of 1018h sub 6 (timestamp and CRC32 domain, LE 12, CRC-16) | 5.3, 5.6.4.8 (OST-IOP-30) |
| `ssdo_slim_download.hex` | SLIM SSDO request and response (sub frame two without payload) | 5.1.1.2, Tab. 2 |
| `spdo_data_cmd.hex` | three SPDO Data_Only frames, CMD 9 byte payload, CRC-16 | 5.2, 5.1.1.1 (OST-IOP-04) |
| `spdo_data_sts.hex` | three SPDO Data_Only frames, STS 12 byte payload, CRC-16 | 5.2, 5.1.1.1 (OST-IOP-04) |
| `spdo_treq.hex` | SPDO with time request (TReq), CMD and STS payload | 5.2, Tab. on SPDO types (OST-IOP-05, -08) |
| `spdo_tres.hex` | SPDO with time response (TRes), CMD and STS payload | 5.2 (OST-IOP-06) |
| `all_<scenario>.hex` | the first 160 frames of each scenario in sending order | all of the above |
| `frame_keys.txt` | every distinct frame kind the stack sent and how often | coverage of the table above |

SSDO reads of 1018h sub 1, 2 and 3 (identity) and sub 7 are in `all_startup.hex` and
`all_timestamp-refused.hex`. The 1.4 stack does not build `SNMT_assign_additional_SADR` (no second
Tx SPDO) or `assign_Init_CT` (no 40-bit CT), so those two services have no
golden frame; see `../README.md`, "1.4 against V1.5.0".

The checks in the last column are the rows of the interoperation matrix.
