/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * tb_spdo.h: test bench of the SPDO engine tests .
 * Purpose: a node under test with default parameters (role A: Tx STS, Rx CMD; role B: the
 * reverse), a controllable microsecond clock, a peer frame builder and an ideal-link sync
 * helper. Time is driven by the test only; no hardware seam is used.
 */
#ifndef TB_SPDO_H
#define TB_SPDO_H

#include "os_spdo.h"

/** SADR of the role A node (DEVICE side: Tx STS) and of its peer (CONTROLLER side: Tx CMD). */
#define TBS_SADR_A 0x20u
#define TBS_SADR_B 0x10u
/** One way delay of the ideal link used by the sync helper: 24 ms = 240 CT. */
#define TBS_LEG_CT 240u /* default of tbs_node_t.leg */
/** Pass length in microseconds. */
#define TBS_PASS_US OS_PASS_US

/** A node: parameter snapshot, state, and the clock offset of its peer. */
typedef struct {
    os_spdo_cfg_t cfg;
    os_spdo_t s;
    uint8_t img[OS_SPDO_APP_MAX];
    uint16_t off; /* peer CT = our CT + off */
    uint16_t leg; /* one way delay of the ideal link in CT */
    uint8_t seq;  /* next sequence byte the peer sends */
} tbs_node_t;

/** Current microsecond time of the bench. */
extern uint32_t tbs_now;

/** Reset counters, clock and bench time (clock starts at CT 0, tbs_now 0). */
void tbs_boot(void);
/** Fill a snapshot with the YAML defaults. Args: n, role 0 = A (Tx STS), 1 = B (Tx CMD). */
void tbs_defaults(tbs_node_t *n, uint8_t role);
/** Defaults then os_spdo_init. Args: n, role. */
void tbs_node(tbs_node_t *n, uint8_t role);
/** Advance the bench time and the CT clock. Args: us. */
void tbs_adv(uint32_t us);
/** Run passes of 500 us with os_spdo_tick on the node. Args: n, passes. */
void tbs_passes(tbs_node_t *n, uint32_t passes);
/** Advance time by ct ticks (100 us) in steps of one pass, ticking the node. */
void tbs_run_ct(tbs_node_t *n, uint32_t ct);
/**
 * Fill a frame as the peer sends it. Args: f, n, id6 (with valid bit), peer ct, tr, tadr, seq,
 * ct_hi_xor (0: the right ct_hi, the high byte of ct; else XORed into it), app0 (app bytes
 * app0, app0+1, ...). adr is the Rx SADR, SDN 5.
 */
void tbs_pf(os_frame_t *f, const tbs_node_t *n, uint8_t id6, uint16_t ct, uint8_t tr,
            uint16_t tadr, uint8_t seq, uint8_t ct_hi_xor, uint8_t app0);
/** Set the CT of an SPDO frame and its ct_hi byte to match. Args: f, ct. */
void tbs_set_ct(os_frame_t *f, uint16_t ct);
/** Peer Data_Only frame now (valid bit v) with the next sequence number. Args: f, n, v. */
void tbs_pdata(os_frame_t *f, tbs_node_t *n, uint8_t v);
/** Feed a frame to the node at tbs_now. Returns: the os_spdo_rx result. */
os_rej_t tbs_feed(tbs_node_t *n, const os_frame_t *f);
/**
 * Build the next frame of the node (one call of os_spdo_tx_build). Returns: 1 if built, out
 * filled.
 */
int tbs_build(tbs_node_t *n, os_frame_t *out);
/**
 * Run build passes until a frame of the given id6 code (valid bit ignored) comes out.
 * Args: n, out, type base id6 (0x30, 0x32, 0x34), max passes. Returns: 1 if found.
 */
int tbs_build_until(tbs_node_t *n, os_frame_t *out, uint8_t type, uint32_t max_passes);
/**
 * Bring the node to OP and to a valid time reference with an ideal link (leg TBS_LEG_CT, peer
 * clock offset n->off): first peer frame, our TReq, the TRes. Leaves the node in WAIT_TS with
 * one baseline frame taken. Args: n.
 */
void tbs_sync(tbs_node_t *n);
/** After tbs_sync: feed peer data frames at the ideal delay until LIVE. Args: n. */
void tbs_live(tbs_node_t *n);
/** Peer data frame stamped for an ideal link now (ct = now - leg + off). Args: f, n, v. */
void tbs_pdata_ideal(os_frame_t *f, tbs_node_t *n, uint8_t v);
/** Encode a built frame with the bench SDN and decode it again by os_frame into g. */
os_rej_t tbs_roundtrip(const os_frame_t *f, uint8_t *dg, uint16_t *len, os_frame_t *g);

#endif /* TB_SPDO_H */
