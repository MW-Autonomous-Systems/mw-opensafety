/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_snmt.h: public interface of the safety-node state machine (INIT, PRE-OP, OPERATIONAL),
 * the SNMT services and the minimal safety configuration manager (SCM) of the CONTROLLER.
 *
 * The SN path is the same code for a remote node (UDP) and for a local record of the SCM
 * (called in process), so the tested path is the one used. SCM SADR is 1.
 * Time is a uint32_t microsecond counter; deadlines use OS_TIME_REACHED.
 */
#ifndef OS_SNMT_H
#define OS_SNMT_H

#include "os_frame.h"
#include "os_types.h"

/** SCM SADR: reset guarding always carries ADR 1, TADR 1, SDN 1. */
#define OS_SNMT_SCM_SADR 1u
/** Remote SN records the CONTROLLER SCM can hold. */
#define OS_SCM_REMOTE_MAX 7u
/** SCM records: the remote ones plus one local record per SN instance of the build. */
#define OS_SCM_REC_MAX (OS_SCM_REMOTE_MAX + OS_SNMT_SN_INST)

/** SN state. */
typedef enum { OS_SN_INIT = 0, OS_SN_PREOP = 1, OS_SN_OP = 2 } os_sn_state_t;

/** Result of the set_to_OP gate callback. */
typedef enum { OS_GATE_OK = 0, OS_GATE_BUSY, OS_GATE_FAIL } os_gate_t;

/** Snapshot filled once by os_sod_snmt_params(); const afterwards. */
typedef struct {
    uint8_t udid[6], scm_udid[6];
    uint16_t sadr, scm_sadr, sdn;
    uint16_t tx2_sadr, tx2_spdo_no;  /* 0 / 0 when the node has one Tx SPDO */
    uint32_t guard_time_us;          /* 100Ch/1 x time base, saturated at 2^31-1 */
    uint32_t reset_refresh_us;       /* 100Dh x time base */
    uint32_t param_ts;               /* parameter timestamp */
    uint8_t life_factor;             /* 100Ch/2, 1..255 */
    uint8_t reset_max_retries;       /* 100Eh, 255 = endless */
    uint8_t param_ok;                /* block CRC-32 verified at start-up by os_sod */
} os_snmt_params_t;

/** One per SN instance. */
typedef struct {
    const os_snmt_params_t *p;
    uint32_t lifetime_deadline_us;   /* valid in OP only */
    uint32_t next_reset_us;
    uint8_t state;                   /* os_sn_state_t */
    uint8_t flags;                   /* b0 sadr_assigned b1 scm_udid_assigned b2 fail_latched
                                        b3 tx_pending */
    uint8_t retries;                 /* reset-guarding sends since PRE-OP entry */
    uint8_t fail_group, fail_code;   /* last SN_FAIL sent */
    uint8_t pend_kind;               /* 0 none, 1 reset guarding */
    uint16_t rx_ignored;             /* frames ignored (diagnosis) */
} os_sn_t;

/** SCM chain status per record. */
typedef enum {
    SCM_ST_MISSING, SCM_ST_VALID, SCM_ST_WRONG_SADR, SCM_ST_UDID_MISMATCH, SCM_ST_FAIL,
    SCM_ST_OP
} os_scm_status_t;

/** Static record of one remote DEVICE, flash format of os_sod (16 B, little endian). */
typedef struct {
    uint8_t udid[6];
    uint16_t sadr, tx2_sadr, tx2_spdo_no;
    uint32_t param_ts;
} os_scm_remote_t;

/** SCM configuration: remote records and timing (os_snmt 2.8). */
typedef struct {
    os_scm_remote_t remote[OS_SCM_REMOTE_MAX];
    uint8_t n_remote;                /* 0..OS_SCM_REMOTE_MAX */
    os_sn_t *local[OS_SNMT_SN_INST]; /* in-process SN instances guarded by local records */
    uint32_t guard_time_us;          /* GuardTime */
    uint32_t resp_timeout_us;        /* T_r, key snmt.response_timeout_ms */
    uint32_t busy_retry_us;          /* key snmt.busy_retry_ms */
    uint8_t life_factor;
    uint8_t request_retries;         /* R */
    uint8_t guard_miss_max;          /* M */
    uint8_t busy_max;
    uint16_t sdn;                    /* SDN of the remote records' domain (0 = take local[0]'s) */
    uint8_t scm_udid[6];             /* UDID of this SCM, sent in assign_UDID_SCM (all zero =
                                        take local[0]'s scm_udid) */
} os_scm_cfg_t;

/** One SCM record (remote or local). */
typedef struct {
    uint8_t udid[6];
    uint16_t sadr, tx2_sadr, tx2_spdo_no;
    uint32_t param_ts;
    uint32_t deadline_us;            /* next action (guard due, skip over, resend) */
    uint32_t resp_deadline_us;       /* response wait */
    os_sn_t *local;                  /* non-NULL: in-process SN */
    uint8_t step;                    /* chain step */
    uint8_t retry, miss, busy_n;
    uint8_t status;                  /* os_scm_status_t */
    uint8_t fail_group, fail_code;
    uint8_t conn;                    /* os_port connection index (remote) = index in remote[];
                                        OS_SCM_CONN_ANY for a local record */
} os_scm_rec_t;

/* ---- SN side (DEVICE and CONTROLLER) ---- */
/** INIT to PRE-OP, once. Args: sn, p parameter snapshot (kept by pointer). */
void os_snmt_sn_init(os_sn_t *sn, const os_snmt_params_t *p);
/**
 * Handle one SNMT frame addressed to the SN. Args: sn, rx, tx response, now_us.
 * Returns: 1 and fills *tx if a response is due, 0 for ignored or no-response frames.
 */
int os_snmt_sn_rx(os_sn_t *sn, const os_frame_t *rx, os_frame_t *tx, uint32_t now_us);
/** Lifetime and reset-guarding timers. Returns: 1 and fills *tx if a frame is due. */
int os_snmt_sn_tick(os_sn_t *sn, uint32_t now_us, os_frame_t *tx);
/** Current state. Returns: os_sn_state_t. */
os_sn_state_t os_snmt_sn_state(const os_sn_t *sn);
/** Force PRE-OP (os_sod walk fault, safety controller). Args: sn, group, code of SN_FAIL. */
void os_snmt_sn_force_preop(os_sn_t *sn, uint8_t group, uint8_t code);

/* Callbacks the integrator provides (tfl glue: os_spdo and tfl calls). */
/** SN entered OPERATIONAL: os_spdo starts producing and consuming. */
void os_snmt_cb_enter_op(os_sn_t *sn);
/** SN left OPERATIONAL: os_spdo and tfl move Rx data to the object defaults. */
void os_snmt_cb_leave_op(os_sn_t *sn);
/** set_to_OP gate: whole SOD check. Returns: OK, BUSY or FAIL (group, code filled). */
os_gate_t os_snmt_cb_op_gate(os_sn_t *sn, uint8_t *group, uint8_t *code);

#ifdef OS_HOST_TEST
/** Host test seam: non-NULL members replace the integrator callbacks above (zero = use them). */
typedef struct {
    void (*enter)(os_sn_t *sn);
    void (*leave)(os_sn_t *sn);
    os_gate_t (*gate)(os_sn_t *sn, uint8_t *group, uint8_t *code);
} os_snmt_test_cb_t;
extern os_snmt_test_cb_t os_snmt_test_cb;
#endif

#if OS_SNMT_WITH_SCM
/* ---- SCM side (CONTROLLER only) ---- */
/** Initialise n records from the configuration. Args: r array, n records, cfg. */
void os_scm_init(os_scm_rec_t *r, uint8_t n, const os_scm_cfg_t *cfg);
/** Handle an SNMT response or reset-guarding frame. Returns: 1 and fills *tx if a reply is due. */
int os_scm_rx(const os_frame_t *rx, os_frame_t *tx, uint32_t now_us);
/** os_scm_rx_conn value meaning "the connection is not known": matches every remote record. */
#define OS_SCM_CONN_ANY 0xFFu
/** os_scm_rx with the connection index the datagram came from (reset guarding carries ADR 1 and
 *  TADR 1, so only the connection says which record it belongs to). Args: rx, conn, tx, now_us.
 *  Returns: 1 and fills *tx if a reply is due (never: no ACK is sent). */
int os_scm_rx_conn(const os_frame_t *rx, uint8_t conn, os_frame_t *tx, uint32_t now_us);
/** Timers only; never sends. */
void os_scm_tick(uint32_t now_us);
/** One frame per call. Returns: 1 and fills *tx and *conn if a request is due. */
int os_scm_tx_poll(os_frame_t *tx, uint8_t *conn, uint32_t now_us);
/** Status of record rec for device_tab and the STS node state. Returns: os_scm_status_t. */
os_scm_status_t os_scm_status(uint8_t rec);
#endif

#endif /* OS_SNMT_H */
