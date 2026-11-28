/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * tb_snmt.h: helpers of the os_snmt and os_scm tests: parameter sets, request builders, the
 * callback test double (counters and a steerable gate) and an encode round-trip check.
 * Test code only.
 */
#ifndef TB_SNMT_H
#define TB_SNMT_H

#include "os_snmt.h"
#include "tb_frame.h"

/** Number of parameter sets the helper holds (7 remote plus 7 local plus 2 spare). */
#define TB_NP 16u
/** Test timing: GuardTime 200 ms, LifeTimeFactor 6, reset refresh 500 ms. */
#define TB_GT_US 200000u
#define TB_LTF 6u
#define TB_REFRESH_US 500000u
#define TB_TS 0x11223344u

extern uint32_t tb_n_enter, tb_n_leave, tb_n_gate;
extern os_gate_t tb_gate_mode;
extern uint8_t tb_gate_g, tb_gate_c;
extern uint32_t tb_busy_left; /* gate answers BUSY this many times, then tb_gate_mode */

/** Reset counters, gate and hooks, os_frame_init. Installs the callback doubles. */
void tb_snmt_reset(void);
/** Parameter set i (0..TB_NP-1): UDID 10+i.., SADR 10+i, SDN 5, SCM UDID A0..A5, SCM SADR 1. */
os_snmt_params_t *tb_p(uint8_t i);
/** Service request to the SN of p: ADR = SADR, TADR = SCM, LE le, DB0 db0, rest 0. */
void tb_svc(os_frame_t *f, const os_snmt_params_t *p, uint8_t le, uint8_t db0);
/** Assign_SADR with UDID u, ADR adr, SDN sdn. */
void tb_assign(os_frame_t *f, const uint8_t *u, uint16_t adr, uint16_t sdn);
/** set_to_OP with timestamp ts. */
void tb_setop(os_frame_t *f, const os_snmt_params_t *p, uint32_t ts);
/** assign_UDID_SCM with UDID u. */
void tb_udid_scm(os_frame_t *f, const os_snmt_params_t *p, const uint8_t *u);
/** Run Assign_SADR, assign_UDID_SCM and set_to_OP on sn at now; returns 1 if it reached OP. */
int tb_to_op(os_sn_t *sn, uint32_t now);
/** Encode tx, decode it back and compare every field; checks CT 0 and TR 0. Returns: 1 if ok. */
int tb_roundtrip(const os_frame_t *tx);
/** Encode tx and compare the bytes with the independent builder. Returns: 1 if equal. */
int tb_bytes(const os_frame_t *tx);
#endif
