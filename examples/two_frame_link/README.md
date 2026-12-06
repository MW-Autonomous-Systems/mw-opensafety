# Example application: two-frame safety link

A worked example of an application above `os_stack`. A **controller** (SCM plus one SN instance
per link, up to seven) and a **device** (one SN instance) exchange two safety frames over the
stack's SPDO:

| Frame | Direction | Payload (little endian) |
|---|---|---|
| CMD, 9 bytes | controller to device | device ID u16, flags u8, install code u32, seq u8, ct_hi u8 |
| STS, 12 bytes | device to controller | device ID u16, install code u32, state u8, fault code u16, echo seq u8, seq u8, ct_hi u8 |

CMD flags: b0 enable held, b1 stop this device, b2 stop all devices, b3 E-STOP, b4 to b7 must
be 0. The two records are SOD objects 6000h (CMD) and 6100h (STS) of `os_sod`; `seq` and
`ct_hi` are the rolling sequence byte and the high byte of the frame's own CT, both owned by
the SPDO engine (a receiver rejects a frame whose `ct_hi` is not the high byte of its CT, which
closes a splice of two sub frames of different frames).

## Rules the example implements

- A flag only adds a stop: enable is never taken from a frame that is not live, a peeked frame
  can only add a stop, and a stale or all-zero record never enables.
- The device refuses a CMD whose reserved bits, device ID or install code do not fit its
  commissioned values and counts the reason per link.
- When the Rx data are not live (link loss, time sync lost, SN not OPERATIONAL, bad run of
  frames) the effective flags are "stop this device" and the cause is reported.
- Every timestamp older than 65.535 s is invalidated, so the wrap of the microsecond counter
  cannot make an old time look recent.
- The controller closes an echo loop: the STS carries the CMD sequence number it last saw, and
  an echo older than `example.echo_window` frames is refused.
- The controller writes the first CMD of each link with no enable and no stop, builds an urgent
  frame when a stop is newly set or enable is cleared, and spreads the first periodic CMD of
  its links over the refresh period.

The example reports; it never acts. The application's state machine reads `tfl_enable`,
`tfl_stop`, `tfl_link_up`, `tfl_arm_ok` and `tfl_class_s` and decides.

## Files

| File | What |
|---|---|
| `include/tfl.h` | the interface and the hook table `tfl_stack_app()` for `os_stack_set_app` |
| `src/tfl.c` | link state, enable and stop logic, readers |
| `src/tfl_device.c` | device side: CMD in, STS out |
| `src/tfl_controller.c` | controller side: CMD out, STS in, urgent events |
| `src/tfl_hooks.c` | the hook table that installs the example on `os_stack` |
| `test/` | unit tests (`test_tfl*.c`) and the bench `tb_tfl.[ch]` |

Keys: `example.command_period_ms`, `example.return_loss_ms`, `example.echo_window` in
`config/opensafety.yaml`. To write your own application, install your own `os_stack_app_t`; the
payload layout is fixed by `src/os_sod_rec.c` and the SPDO payload lengths (see the top-level
README, "What it supports").
