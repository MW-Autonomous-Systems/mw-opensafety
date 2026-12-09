/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_spdo.h: public interface of the Tx and Rx SPDO engine: time synchronisation, safety
 * check time (SCT), rolling sequence byte, data mapping gate.
 *
 * One SPDO pair per SN instance: Tx = CMD (CONTROLLER) or STS (DEVICE), Rx the other one. The
 * last two payload bytes are the rolling sequence number and ct_hi, the high byte of the
 * frame's own CT (binds both CT halves under CRC1, closes the sub frame splice), owned by this
 * module.
 * Reject causes are counted through os_frame_reject (no array here).
 */
#ifndef OS_SPDO_H
#define OS_SPDO_H

#include "os_frame.h"
#include "os_types.h"

/** App bytes per SPDO: CMD 7 (payload 9), STS 10 (payload 12); then seq and ct_hi. */
#define OS_SPDO_APP_MAX 10u
/** Build-time cap on consecutive TReq per set (key spdo.m_treq, 1..4). */
#define OS_SPDO_M_MAX 4u
/**
 * Payload length of CMD (CONTROLLER to DEVICE), device_id u16, flags, install_code u32, seq, ct_hi.
 */
#define OS_SPDO_PAYLOAD_CMD 9u
/** Payload length of STS (DEVICE to CONTROLLER). */
#define OS_SPDO_PAYLOAD_STS 12u
/** App bytes of CMD and STS (payload less the sequence and ct_hi bytes). */
#define OS_SPDO_APP_CMD 7u
#define OS_SPDO_APP_STS 10u
/** App bytes of an unsynchronised frame kept for os_spdo_rx_peek (CMD only). */
#define OS_SPDO_PEEK_MAX 7u

/** Tx SPDO parameters, snapshot at start from 1C00h+n and C000h+n; 8 B. */
typedef struct {
    uint16_t sadr;        /* 1C00h/1, 0 = inactive */
    uint16_t refresh_ct;  /* 1C00h/2, 1..32767 */
    uint8_t n_tres;       /* 1C00h/3, 1..255 */
    uint8_t payload_len;  /* from C000h: 9 (CMD) or 12 (STS), checked against the mapping */
    uint8_t pad[2];
} os_spdo_tx_cfg_t;

/** Rx SPDO parameters, snapshot at start from 1400h+n and 1800h+n. */
typedef struct {
    uint32_t sct_ct;      /* 1400h/2 safety check time */
    uint32_t td_ct;       /* 1400h/4 */
    uint32_t ts_ct;       /* 1400h/5 */
    uint32_t cycle_ct;    /* 1400h/B time request cycle */
    uint16_t sadr;        /* 1400h/1 producer SADR, 0 = inactive */
    uint16_t min_ts;      /* 1400h/6 */
    uint16_t max_ts;      /* 1400h/7 */
    uint16_t min_spdo;    /* 1400h/8 */
    uint16_t max_spdo;    /* 1400h/9 */
    uint16_t best_case;   /* 1400h/A */
    uint16_t ct_age_max;  /* YAML spdo.ct_age_max_ct, from the block */
    uint8_t m;            /* 1400h/3, 1..OS_SPDO_M_MAX */
    uint8_t tx_no;        /* 1400h/C: index of the Tx that carries our TReq */
    uint8_t payload_len;  /* from 1800h: 9 or 12 */
    uint8_t seq_window;   /* YAML spdo.seq_window (not a SOD object) */
    uint8_t confirm_frames; /* YAML spdo.confirm_frames */
    uint8_t pad;
} os_spdo_rx_cfg_t;

/** Everything os_sod hands to os_spdo for one SN instance. */
typedef struct {
    os_spdo_tx_cfg_t tx[OS_SPDO_N_TX];
    os_spdo_rx_cfg_t rx[OS_SPDO_N_RX];
    const uint8_t *safe_image[OS_SPDO_N_RX]; /* os_sod safe default of the mapped objects */
} os_spdo_cfg_t;
/** Name used by os_sod (os_sod_spdo_params). */
typedef os_spdo_cfg_t os_spdo_params_t;

/** Rx data state. */
typedef enum { RXD_OFF = 0, RXD_SAFE = 1, RXD_LIVE = 2 } os_rx_data_t;
/** Time synchronisation state of one Rx. */
typedef enum { TS_WAIT_FIRST, TS_REQ, TS_WAIT_RES, TS_WAIT_TD, TS_WAIT_TS } os_ts_t;
/** Last reason an Rx went to SAFE. */
typedef enum { SAFE_NONE, SAFE_SCT, SAFE_SYNC_FAIL, SAFE_EARLY, SAFE_LEAVE_OP } os_safe_cause_t;

/** State of one Tx SPDO. */
typedef struct {
    const os_spdo_tx_cfg_t *cfg;
    uint32_t next_refresh_us;  /* refresh deadline, valid in OP */
    uint16_t last_tx_ct;       /* CT of the last frame built (CT must increase) */
    uint16_t tres_tadr;        /* requester SADR being answered */
    uint8_t flags;             /* b0 data_new, b1 answering, b2 treq_pending, b3 cvalid_last */
    uint8_t tres_left;         /* TRes frames still to send of n */
    uint8_t tres_tr;           /* TR to echo */
    uint8_t treq_tr;           /* TR of the pending TReq from the bound Rx */
    uint8_t seq;               /* rolling application sequence byte */
    uint8_t pad;
    uint16_t treq_tadr;        /* SADR of the producer asked (bound Rx cfg->sadr) */
    uint8_t app[OS_SPDO_APP_MAX]; /* app bytes written by tfl */
} os_spdo_tx_t;

/** State of one Rx SPDO. */
typedef struct {
    const os_spdo_rx_cfg_t *cfg;
    uint32_t sct_deadline_us;   /* restarted by every accepted data frame */
    uint32_t cycle_deadline_us; /* time request cycle, restarted by Sync Ok */
    uint32_t wait_deadline_us;  /* TRes window, td or ts, by state */
    uint32_t last_ok_us;        /* time of the last accepted frame (CT order age) */
    uint16_t last_ct, ref_p, ref_c; /* last accepted CT; TRefProducer; TRefConsumer */
    uint16_t t0[OS_SPDO_M_MAX]; /* CT at which each TReq of the set was built */
    uint8_t data_state;         /* os_rx_data_t */
    uint8_t ts_state;           /* os_ts_t */
    uint8_t flags;              /* b0 ref_valid b1 base_ok b2 cvalid_rx b3 peek_valid */
    uint8_t safe_cause;         /* os_safe_cause_t */
    uint8_t tr_base, m_sent;    /* TR of the first TReq of this set; count sent */
    uint8_t seq_last, confirm_n;
    uint8_t data[OS_SPDO_APP_MAX]; /* app bytes, meaningful only in LIVE */
    uint8_t peek[OS_SPDO_PEEK_MAX]; /* app bytes of a frame that failed only sync gating */
} os_spdo_rx_t;

/** One per SN instance. */
typedef struct {
    os_spdo_tx_t tx[OS_SPDO_N_TX];
    os_spdo_rx_t rx[OS_SPDO_N_RX];
    const uint8_t *safe_image[OS_SPDO_N_RX];
    uint8_t in_op; /* set by enter_op, cleared by leave_op */
} os_spdo_t;

/** Once per pass: advance the board CT clock from the microsecond counter. */
void os_spdo_clock_tick(uint32_t now_us);
/** Current consecutive time of this board, 100 us ticks. Returns: CT. */
os_ct_t os_spdo_ct(void);
/** Initialise one instance from its parameter snapshot. Args: s, cfg (kept by pointer). */
void os_spdo_init(os_spdo_t *s, const os_spdo_cfg_t *cfg);
/** SN entered OPERATIONAL: start producing and consuming. Args: s, now_us. */
void os_spdo_enter_op(os_spdo_t *s, uint32_t now_us);
/** SN left OPERATIONAL: Rx data to the safe image, Tx silent. Args: s. */
void os_spdo_leave_op(os_spdo_t *s);
/** Every pass: SCT, cycle, ts and td timers. Args: s, now_us. */
void os_spdo_tick(os_spdo_t *s, uint32_t now_us);
/**
 * Process one decoded SPDO frame (slot 1). Args: s, f decoded frame, now_us.
 * Returns: OS_REJ_NONE if accepted, else the cause (already counted).
 */
os_rej_t os_spdo_rx(os_spdo_t *s, const os_frame_t *f, uint32_t now_us);
/**
 * Build the next due frame on any Tx (slot 12). Args: s, out frame, tx_idx which Tx, now_us.
 * Returns: 1 and fills *out if a frame is due, else 0.
 */
int os_spdo_tx_build(os_spdo_t *s, os_frame_t *out, uint8_t *tx_idx, uint32_t now_us);
/** App side: set the app bytes of a Tx (data_new if changed). Args: s, tx, app bytes. */
void os_spdo_tx_put(os_spdo_t *s, uint8_t tx, const uint8_t app[OS_SPDO_APP_MAX]);
/**
 * Build a frame at once (CONTROLLER E-STOP, DEVICE fault reply); never waits for sync. It is always
 * a
 * Data_Only frame (a stale TRes copy would be dropped by the consumer together with its data,
 * so a stop never rides in one); the pending TReq and TRes turns stay with the periodic frames.
 * Returns: 1 and fills *out, or 0 if CT did not advance (retry next pass).
 */
int os_spdo_tx_now(os_spdo_t *s, uint8_t tx, os_frame_t *out, uint32_t now_us);
/**
 * App bytes of an Rx: the safe image unless LIVE. Args: s, rx index, live set to 1 only in
 * LIVE. Returns: pointer to the 7 (CMD) or 10 (STS) app bytes.
 */
const uint8_t *os_spdo_rx_get(const os_spdo_t *s, uint8_t rx, uint8_t *live);
/**
 * Unsynchronised bytes: only to ADD a stop, never to enable.
 * Returns: pointer to the bytes, or 0 (NULL) if none since reset.
 */
const uint8_t *os_spdo_rx_peek(const os_spdo_t *s, uint8_t rx);
/** Rx data state and the last reason for SAFE. Args: s, rx, why (may be NULL). */
os_rx_data_t os_spdo_rx_state(const os_spdo_t *s, uint8_t rx, os_safe_cause_t *why);
/** Returns 1 if the time reference of an Rx is valid (sync ok). */
uint8_t os_spdo_rx_sync_ok(const os_spdo_t *s, uint8_t rx);

/* ---- additional: start-up check of the parameter snapshot and host test reset ---- */
/** Results of os_spdo_cfg_check: 0 = fine, else the first failing rule (os_spdo 2.9, 2.11). */
typedef enum {
    OS_SPDO_CFG_OK = 0,
    OS_SPDO_CFG_NULL,   /* cfg or a safe image pointer is NULL */
    OS_SPDO_CFG_TX,     /* a Tx field is out of its range (refresh_ct 1..32767, n_tres >= 1) */
    OS_SPDO_CFG_RX,     /* an Rx field is out of its range (m, windows, YAML values) */
    OS_SPDO_CFG_BIND,   /* an active Rx names an inactive or missing Tx */
    OS_SPDO_CFG_LEN,    /* payload_len is not 9 (CMD) or 12 (STS),*/
    OS_SPDO_CFG_RULE5,  /* a window or timer above 32767 CT, or a timer above 2^31 us */
    OS_SPDO_CFG_RULE1,  /* SCT below max delay + 2 refresh periods */
    OS_SPDO_CFG_RULE2,  /* time request cycle too short for two request sets */
    OS_SPDO_CFG_RULE3,  /* Eq. 1: the quartz drift over one cycle uses the whole slack */
    OS_SPDO_CFG_RULE6,  /* SN lifetime below SCT + GuardTime (os_snmt 2.8) */
    OS_SPDO_CFG_RULE7   /* ts below the producer's answer: (n_tres - 1) x (P + slot) + slot */
} os_spdo_cfg_res_t;
/**
 * Check a snapshot against the rules 1, 2, 3, 5, 6 and 7 of os_spdo 2.9 and the ranges of the
 * objects. Run at start-up over the commissioned block (the pydantic schema runs the same
 * rules in the tool). os_spdo_init runs it; a failing snapshot keeps the instance out of OP.
 * Args: cfg snapshot. Returns: OS_SPDO_CFG_OK or the first failing rule.
 */
os_spdo_cfg_res_t os_spdo_cfg_check(const os_spdo_cfg_t *cfg);
/** Returns 1 if os_spdo_init accepted the snapshot (0: the node must stay in INIT, 2.11). */
uint8_t os_spdo_cfg_ok(const os_spdo_t *s);
#ifdef OS_HOST_TEST
/** Host build only: restart the CT clock at 0 as after power-up. */
void os_spdo_test_reset_clock(void);
#endif

#endif /* OS_SPDO_H */
