/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * errbench.h: receive-path bench of the OST-ERR tests.
 * Purpose: one consumer node (os_spdo in LIVE state, the DEVICE's CMD Rx or the CONTROLLER's STS
 * Rx)
 * behind the real receive chain: fake seam with the fault injector (os_hw_fi_filter), os_port,
 * os_frame_decode, os_spdo_rx; the same steps os_stack_pass takes in rx_one. Good frames are
 * built byte by byte by the independent builder tb_build, so no input comes from the code under
 * test. It also holds the pass criteria PC-1 to PC-5 by name.
 */
#ifndef ERRBENCH_H
#define ERRBENCH_H

#include "fi.h"
#include "os_frame.h"
#include "os_port.h"
#include "tb_frame.h"
#include "tb_spdo.h"

/** Source of every datagram the bench injects (the configured peer). */
#define EB_PEER_PORT 7000u
#define EB_LOCAL_PORT 9000u
/** Event code for "nothing reached the decoder" (dropped by the injector or by os_port). */
#define EB_NO_EVENT ((os_rej_t)OS_REJ_COUNT)
/*
 * Size of the sweeps by build. FULL (make err: -O2, no coverage) runs every combination and
 * 10^6 random patterns as the full run does; the default host build samples them by a stride
 * so `make test` stays fast with gcov; the big-endian build under qemu samples more thinly.
 */
#if defined(OST_ERR_FULL)
#define EB_PAIR_STRIDE 1u
#define EB_TRIPLE_STRIDE 1u
#define EB_RND_N 1000000u
#elif defined(OS_BE_TEST)
#define EB_PAIR_STRIDE 17u
#define EB_TRIPLE_STRIDE 9973u
#define EB_RND_N 3000u
#else
#define EB_PAIR_STRIDE 1u
#define EB_TRIPLE_STRIDE 61u
#define EB_RND_N 50000u
#endif
/** Mask of every reject cause. */
#define EB_ANY_CAUSE ((1u << (uint32_t)OS_REJ_COUNT) - 2u)
/** Mask helper: bit of one cause. */
#define EB_CAUSE(c) (1u << (uint32_t)(c))

/** What the receive chain did with one datagram. */
typedef struct {
    uint8_t seen; /* 1 if a datagram reached the decoder */
    os_rej_t rej; /* OS_REJ_NONE = accepted by os_spdo, EB_NO_EVENT if not seen */
} eb_ev_t;

/** Everything a pass criterion looks at. */
typedef struct {
    uint32_t stat[OS_STAT_COUNT];
    uint32_t port_drop;
    uint32_t sct_deadline_us;
    uint16_t last_ct;
    uint8_t data[OS_SPDO_APP_MAX];
    uint8_t live, data_state, ts_state, seq_last;
} eb_snap_t;

/** Datagrams the run loop keeps for replay tests (ERR-14). */
#define EB_REC_MAX 128u

/** The bench: node, the peer's behaviour and the counters of a run. */
typedef struct {
    tbs_node_t n;
    uint8_t app0; /* first app byte of the next good frame; changes with each frame */
    uint8_t role; /* 0: consume CMD (DEVICE), 1: consume STS (CONTROLLER) */
    /* peer: cyclic data frames, answers to our TReq as TRes copies in the data stream */
    uint32_t next_data_us; /* time of the next cyclic frame */
    uint32_t period_ct;    /* frame period, 0 = no cyclic frames */
    uint32_t pend_due_us;  /* the peer starts the TRes copies at this time */
    uint8_t pend, pend_tr; /* an answer is waiting; TR to echo */
    uint8_t tres_left;     /* TRes copies still to send */
    uint8_t drop_tres;     /* test fault: the peer never answers a TReq */
    uint8_t keep_seq;      /* 1: frames made by eb_next_fields do not use up a sequence number */
    uint8_t sent_tres;     /* TRes copies sent since boot */
    uint32_t treq_seen;    /* TReq frames the node built since boot */
    uint8_t drop_treq;     /* test fault: bit i set = the peer misses TReq i of each set */
    uint8_t drop_copy;     /* test fault: bit q set = TRes copy q of an answer is lost */
    uint8_t copy_idx;      /* index of the next TRes copy within the answer */
    int32_t drift_ppm;     /* peer clock error against ours, applied to every frame's CT */
    int32_t step_ct;       /* constant CT step added to every frame the peer sends */
    uint32_t t0_us;        /* time the drift starts (end of boot) */
    /* counters of eb_run */
    uint32_t sent, accepted, no_event;
    uint8_t rec[EB_REC_MAX][TB_MAX];
    uint16_t rec_len[EB_REC_MAX];
    uint16_t rec_n; /* frames recorded; 0 = not recording */
    uint16_t rec_on;
} eb_t;

/** Bench instance used by the tests. */
extern eb_t eb;

/** Power up: reset seam, injector, counters; node LIVE with an ideal link. Args: role 0 or 1. */
void eb_boot(uint8_t role);
/** Advance bench time, node clock and fake seam clock. Args: us. */
void eb_adv(uint32_t us);
/** Next good Data_Only frame as datagram bytes (CT newer, sequence next). Returns: length. */
uint16_t eb_next(uint8_t *dg);
/** Datagram bytes of a frame description built by the independent builder. Returns: length. */
uint16_t eb_bytes(const os_frame_t *f, uint8_t *dg);
/** Frame fields of the next good frame without making bytes (for spliced and edited frames). */
void eb_next_fields(os_frame_t *f);
/** Inject a datagram from the peer and run the chain once. Returns: the event. */
eb_ev_t eb_deliver(const uint8_t *dg, uint16_t len);
/** Run the chain once on what the seam holds (after fi_pump released a datagram). */
eb_ev_t eb_poll(void);
/** Inject from another source address or port (peer filter tests). Returns: the event. */
eb_ev_t eb_deliver_from(const uint8_t ip[4], uint16_t port, const uint8_t *dg, uint16_t len);
/** Capture the observable state. Args: s out. */
void eb_snap(eb_snap_t *s);

/** PC-1: no valid-frame event reached tfl; the payload buffer is unchanged. */
void eb_pc1(const eb_snap_t *b, eb_ev_t ev);
/** PC-2: exactly one reject counter rose, by one, and it is one of the causes in mask. */
void eb_pc2(const eb_snap_t *b, uint32_t mask);
/** PC-3: the SCT was not restarted; no state change, no output change. */
void eb_pc3(const eb_snap_t *b);
/** PC-4: the next good frame is accepted (no latch-up). */
void eb_pc4(void);
/** PC-5: the data are in the safe state within one pass after the deadline; no valid frame. */
void eb_pc5(void);
/** Sum of the reject counters (not RX_OK and TX_OK). Returns: sum. */
uint32_t eb_rej_sum(void);
/** 1 if the last frame was mapped (the SCT was restarted): the data reached the application. */
uint8_t eb_mapped(const eb_snap_t *b);
/** Run passes until the next pass would reach the SCT deadline (PC-5 then takes that pass). */
void eb_to_deadline(void);
/** Run the passes of the consumer (os_spdo_tick) up to and including time t_us. Args: t_us. */
void eb_run_until(uint32_t t_us);
/**
 * Run the bench for ms milliseconds: passes of 500 us (os_spdo_tick), the peer's cyclic frames
 * every eb.period_ct through the seam (so the injector acts on them) and its answers to our
 * TReq. Frames of the cyclic stream are counted in eb.sent, eb.accepted, eb.no_event.
 */
void eb_run(uint32_t ms);
/** Same for a duration in microseconds; ends exactly at tbs_now + us. */
void eb_run_us(uint32_t us);
/** Start recording the cyclic frames (up to EB_REC_MAX) for a replay. */
void eb_record(void);
/** Frames per SCT at the cyclic period of the peer (SCT / period). Returns: count. */
uint32_t eb_n_per_sct(void);
/** Install the injector on the receive direction with the bench peer as source. */
void eb_fi_on(void);

/** Datagram of a frame description with an optional UDID for the coding. Returns: length. */
uint16_t eb_build_udid(const os_frame_t *f, const uint8_t *udid, uint8_t *dg);
/** Send a frame; it must be rejected with one of the causes in mask, PC-1 to PC-4 hold. */
void eb_rejected(const os_frame_t *f, const uint8_t *udid, uint32_t mask);

/* Scenario text builder (no libc): the text goes to fi_load, the same format the proxy reads. */
#define EB_SCN_MAX 1024u
#define EB_DEC 10u
/** Start an empty scenario text. */
void eb_scn_begin(void);
/** Append a string. Args: s. */
void eb_scn_put(const char *s);
/** Append a decimal number. Args: v. */
void eb_scn_num(uint32_t v);
/** Scenario: drop k datagrams in a row from index first. Args: first, k. */
void eb_scn_drops(uint32_t first, uint32_t k);
/** Load the scenario text into the injector. Returns: 0 ok, else the bad line. */
int eb_scn_load(void);

#endif /* ERRBENCH_H */
