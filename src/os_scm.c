/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_scm.c: minimal safety configuration manager (SCM) of the CONTROLLER: one machine per record
 * (remote DEVICE SN or in-process local SN) that assigns SADR and SCM UDID, sets the SN to
 * OPERATIONAL and guards it. Compiled only for OS_VARIANT_CONTROLLER (OS_SNMT_WITH_SCM).
 *
 * The SCM never waits: os_scm_tick only moves timers, os_scm_tx_poll builds one remote frame
 * per call, os_scm_rx_conn digests responses. A local record calls os_snmt_sn_rx in process, so
 * the tested SN path is the one used. One SCM instance per node (module state below).
 */
#include "os_snmt.h"

#include "os_snmt_priv.h"

#if OS_SNMT_WITH_SCM

#define SCM_DIV_BITS 32u /* bit count of the shift-subtract division (no libgcc call) */

static os_scm_rec_t *recs;
static uint8_t nrec;
static uint8_t rr; /* round-robin start of os_scm_tx_poll */
static const os_scm_cfg_t *cfg;
static uint16_t scm_sdn;
static uint8_t scm_udid[SNMT_UDID_LEN];
static uint32_t stagger_us; /* GuardTime / nrec: first-guard spacing of the records */

/** Unsigned division by shift and subtract (the ARM-mode target has no divide instruction). */
static uint32_t udiv32(uint32_t a, uint32_t b)
{
    uint32_t q = 0u;
    uint32_t r = 0u;
    uint8_t k;
    if (b == 0u) {
        return 0u;
    }
    for (k = 0u; k < SCM_DIV_BITS; k++) {
        uint32_t bit = (SCM_DIV_BITS - 1u) - k;
        r = (r << 1) | ((a >> bit) & 1u);
        if (r >= b) {
            r -= b;
            q |= (uint32_t)1u << bit;
        }
    }
    return q;
}

/** Set every field of a record to its start value (no libc memset). Args: r. */
static void rec_clear(os_scm_rec_t *r)
{
    uint8_t i;
    for (i = 0u; i < SNMT_UDID_LEN; i++) {
        r->udid[i] = 0u;
    }
    r->sadr = 0u;
    r->tx2_sadr = 0u;
    r->tx2_spdo_no = 0u;
    r->param_ts = 0u;
    r->deadline_us = 0u;
    r->resp_deadline_us = 0u;
    r->local = NULL;
    r->step = ST_SADR_TX;
    r->retry = 0u;
    r->miss = 0u;
    r->busy_n = 0u;
    r->status = (uint8_t)SCM_ST_MISSING;
    r->fail_group = 0u;
    r->fail_code = 0u;
    r->conn = OS_SCM_CONN_ANY;
}

void os_scm_init(os_scm_rec_t *r, uint8_t n, const os_scm_cfg_t *c)
{
    const os_snmt_params_t *first = NULL;
    uint8_t i;
    recs = r;
    cfg = c;
    nrec = 0u;
    rr = 0u;
    for (i = 0u; i < c->n_remote && i < OS_SCM_REMOTE_MAX && nrec < n; i++) {
        os_scm_rec_t *x = &r[nrec];
        rec_clear(x);
        os_snmt_x_cpy(x->udid, c->remote[i].udid);
        x->sadr = c->remote[i].sadr;
        x->tx2_sadr = c->remote[i].tx2_sadr;
        x->tx2_spdo_no = c->remote[i].tx2_spdo_no;
        x->param_ts = c->remote[i].param_ts;
        x->conn = i;
        nrec++;
    }
    for (i = 0u; i < OS_SNMT_SN_INST; i++) {
        os_scm_rec_t *x;
        if (c->local[i] == NULL || nrec >= n) {
            continue;
        }
        x = &r[nrec];
        first = (first == NULL) ? c->local[i]->p : first;
        rec_clear(x);
        x->local = c->local[i];
        os_snmt_x_cpy(x->udid, x->local->p->udid);
        x->sadr = x->local->p->sadr;
        x->tx2_sadr = x->local->p->tx2_sadr;
        x->tx2_spdo_no = x->local->p->tx2_spdo_no;
        x->param_ts = x->local->p->param_ts;
        nrec++;
    }
    /* Reason: cfg has no run-time source for SDN and SCM UDID other than the local SN's own
     * snapshot (1200h/1 and 1200h/4); an unset cfg value falls back to it, so a remote record
     * and the local SN share one domain. With no local SN and no cfg value both stay 0 and
     * os_frame_encode refuses the frames (counted INTERNAL), which is loud, not silent. */
    scm_sdn = (c->sdn != 0u || first == NULL) ? c->sdn : first->sdn;
    os_snmt_x_cpy(scm_udid, c->scm_udid);
    if (os_snmt_x_zero(scm_udid) != 0u && first != NULL) {
        os_snmt_x_cpy(scm_udid, first->scm_udid);
    }
    stagger_us = udiv32(c->guard_time_us, nrec);
}

os_scm_status_t os_scm_status(uint8_t rec)
{
    return rec < nrec ? (os_scm_status_t)recs[rec].status : SCM_ST_MISSING;
}

/** Start the wait for a response after the request of step s was built. Args: r, now. */
static void sent(os_scm_rec_t *r, uint32_t now)
{
    r->step++; /* *_TX -> *_WAIT */
    r->resp_deadline_us = now + cfg->resp_timeout_us;
}

/** Give up on the chain for one GuardTime (IDLE 2). Args: r, now, status. */
static void to_skip(os_scm_rec_t *r, uint32_t now, os_scm_status_t st)
{
    r->status = (uint8_t)st;
    r->step = ST_SKIP;
    r->deadline_us = now + cfg->guard_time_us;
    r->retry = 0u;
    r->miss = 0u;
    r->busy_n = 0u;
}

/** Returns 1 if the step sends a request at the next os_scm_tx_poll. Args: step. */
static uint8_t is_tx(uint8_t step)
{
    return (uint8_t)(step == ST_SADR_TX || step == ST_UDID_TX || step == ST_ADD_TX ||
                     step == ST_OP_TX || step == ST_GUARD_TX);
}

/** Build the request of a *_TX step (frame header: ADR = DSADR, TADR = SCM, Fig. 34). */
static void build(const os_scm_rec_t *r, os_frame_t *tx)
{
    const os_snmt_params_t *lp = (r->local != NULL) ? r->local->p : NULL;
    uint16_t sdn = (lp != NULL) ? lp->sdn : scm_sdn;
    const uint8_t *su = (lp != NULL) ? lp->scm_udid : scm_udid;
    uint8_t id = SNMT_ID_SVC_REQ;
    uint8_t le = SNMT_LE_CMD1;
    if (r->step == ST_SADR_TX) {
        id = SNMT_ID_ASSIGN_SADR; /*the SADR travels in ADR, the SDN by XOR */
        le = SNMT_LE_UDID;
    } else if (r->step == ST_UDID_TX) {
        le = SNMT_LE_UDID_SCM;
    } else if (r->step == ST_ADD_TX) {
        le = SNMT_LE_ADD_SADR;
    } else if (r->step == ST_OP_TX) {
        le = SNMT_LE_SET_OP;
    } /* else ST_GUARD_TX: the one byte request of the defaults above */
    os_snmt_x_new(tx, id, le, r->sadr, OS_SNMT_SCM_SADR, sdn);
    switch (r->step) {
    case ST_SADR_TX:
        os_snmt_x_cpy(tx->db, r->udid);
        break;
    case ST_UDID_TX:
        tx->db[0] = SNMT_CMD_UDID_SCM;
        os_snmt_x_cpy(&tx->db[SNMT_DB_UDID_SCM], su);
        break;
    case ST_ADD_TX:
        tx->db[0] = SNMT_CMD_ADD_SADR;
        os_put_u16(&tx->db[SNMT_DB_ADD_SADR], r->tx2_sadr);
        os_put_u16(&tx->db[SNMT_DB_ADD_NO], r->tx2_spdo_no);
        break;
    case ST_OP_TX:
        tx->db[0] = SNMT_CMD_SET_OP;
        os_put_u32(&tx->db[SNMT_DB_TS], r->param_ts);
        break;
    default:
        tx->db[0] = SNMT_CMD_GUARD;
        break;
    }
}

/** First guard of a record that just reached OP: staggered by index so the guards do not
 *  burst together. Args: r, idx its index, now. */
static void to_op(os_scm_rec_t *r, uint8_t idx, uint32_t now)
{
    r->status = (uint8_t)SCM_ST_OP;
    r->step = ST_GUARD_IDLE;
    r->deadline_us = now + (uint32_t)idx * stagger_us;
    r->retry = 0u;
    r->miss = 0u;
    r->busy_n = 0u;
}

/** Move a record to the next chain step and clear the retry count. Args: r, step. */
static void advance(os_scm_rec_t *r, uint8_t step)
{
    r->step = step;
    r->retry = 0u;
}

/** SADR_assigned: compare UDID and SADR. Args: r, rx, now. */
static void on_sadr(os_scm_rec_t *r, const os_frame_t *rx, uint32_t now)
{
    if (r->step != ST_SADR_WAIT || rx->le != SNMT_LE_UDID) {
        return;
    }
    if (os_snmt_x_zero(rx->db) != 0u) {
        to_skip(r, now, SCM_ST_WRONG_SADR); /* all-zero UDID: the SN refused the SADR or SDN */
    } else if (os_snmt_x_eq(rx->db, r->udid) != 0u) {
        r->status = (uint8_t)SCM_ST_VALID;
        advance(r, ST_UDID_TX);
    } else {
        to_skip(r, now, SCM_ST_UDID_MISMATCH);
    }
}

/** A FAIL or a refusal of the chain: record group and code, retry after one GuardTime. */
static void on_fail(os_scm_rec_t *r, uint32_t now, uint8_t g, uint8_t c)
{
    r->fail_group = g;
    r->fail_code = c;
    to_skip(r, now, SCM_ST_FAIL);
}

/** Service responses of the chain (assigned_UDID_SCM, assigned_additional_SADR). */
static void on_chain(os_scm_rec_t *r, const os_frame_t *rx, uint32_t now, uint8_t cmd)
{
    if (cmd == SNMT_CMD_UDID_SCM_RSP && r->step == ST_UDID_WAIT && rx->le == SNMT_LE_UDID_SCM) {
        const os_snmt_params_t *lp = (r->local != NULL) ? r->local->p : NULL;
        const uint8_t *su = (lp != NULL) ? lp->scm_udid : scm_udid;
        if (os_snmt_x_eq(&rx->db[SNMT_DB_UDID_SCM], su) != 0u) {
            advance(r, (r->tx2_sadr != 0u) ? ST_ADD_TX : ST_OP_TX);
        } else {
            on_fail(r, now, SNMT_FG_STACK, SNMT_FC_SCM_UDID); /* zero or other UDID */
        }
    } else if (cmd == SNMT_CMD_ADD_SADR_RSP && r->step == ST_ADD_WAIT &&
               rx->le == SNMT_LE_ADD_SADR) {
        if (os_get_u16(&rx->db[SNMT_DB_ADD_SADR]) == r->tx2_sadr &&
            os_get_u16(&rx->db[SNMT_DB_ADD_NO]) == r->tx2_spdo_no) {
            advance(r, ST_OP_TX);
        } else {
            on_fail(r, now, SNMT_FG_STACK, SNMT_FC_NO_ADDR);
        }
    }
}

/** Responses to set_to_OP and guard. */
static void on_state(os_scm_rec_t *r, uint8_t idx, const os_frame_t *rx, uint32_t now,
                     uint8_t cmd)
{
    if (cmd == SNMT_CMD_STATUS_OP && r->step == ST_OP_WAIT) {
        to_op(r, idx, now);
    } else if (cmd == SNMT_CMD_STATUS_OP && r->step == ST_GUARD_WAIT) {
        /* Reason: the guard interval restarts after the response (spec 5.6.4.5). */
        r->miss = 0u;
        r->deadline_us = now + cfg->guard_time_us;
        r->step = ST_GUARD_IDLE;
    } else if (cmd == SNMT_CMD_STATUS_PREOP && r->step == ST_GUARD_WAIT) {
        r->status = (uint8_t)SCM_ST_VALID; /* the SN restarted: redo the chain at once */
        r->miss = 0u;
        advance(r, ST_SADR_TX);
    } else if (cmd == SNMT_CMD_BUSY && r->step == ST_OP_WAIT) {
        if (r->busy_n < cfg->busy_max) {
            r->busy_n++;
            r->deadline_us = now + cfg->busy_retry_us;
            r->step = ST_OP_BUSY;
        } else {
            to_skip(r, now, SCM_ST_MISSING);
        }
    } else if (cmd == SNMT_CMD_FAIL && r->step == ST_OP_WAIT && rx->le == SNMT_LE_FAIL) {
        on_fail(r, now, rx->db[SNMT_DB_GROUP], rx->db[SNMT_DB_CODE]); /* no ACK is sent */
    }
}

/** Digest one response frame of record r (remote or local). Args: r, idx, rx, now. */
static void rec_rx(os_scm_rec_t *r, uint8_t idx, const os_frame_t *rx, uint32_t now)
{
    os_ftype_t t = os_frame_class(rx->id6);
    if (t == OS_FT_SNMT_SADR_ASSIGNED) {
        on_sadr(r, rx, now);
    } else if (t == OS_FT_SNMT_SVC_RSP && rx->le >= SNMT_LE_CMD1) {
        on_chain(r, rx, now, rx->db[0]);
        on_state(r, idx, rx, now, rx->db[0]);
    }
}

int os_scm_rx_conn(const os_frame_t *rx, uint8_t conn, os_frame_t *tx, uint32_t now_us)
{
    os_ftype_t t = os_frame_class(rx->id6);
    uint8_t i;
    (void)tx; /* no response is ever due: no ACK for a FAIL */
    for (i = 0u; i < nrec; i++) {
        os_scm_rec_t *r = &recs[i];
        /* Reason: with a known connection that alone picks the record, because an SN that
         * refuses the SADR answers with TADR = its own current SADR, which is not
         * the commissioned one; without it the TADR (the SN's SADR) picks the record. */
        uint8_t mine = (conn != OS_SCM_CONN_ANY) ? (uint8_t)(r->conn == conn)
                                                 : (uint8_t)(rx->tadr == r->sadr);
        if (r->local != NULL || (conn != OS_SCM_CONN_ANY && r->conn != conn)) {
            continue;
        }
        if (t == OS_FT_SNMT_RESET_GUARDING) {
            /*guard whatever ADR and SDN the frame carries; next action now. */
            if (r->step == ST_SKIP) {
                advance(r, ST_SADR_TX);
            } else if (r->step == ST_GUARD_IDLE) {
                r->deadline_us = now_us;
            }
        } else if (mine != 0u) {
            rec_rx(r, i, rx, now_us);
        }
    }
    return 0;
}

int os_scm_rx(const os_frame_t *rx, os_frame_t *tx, uint32_t now_us)
{
    return os_scm_rx_conn(rx, OS_SCM_CONN_ANY, tx, now_us);
}

/** Timer part of one record. Args: r, now. */
static void rec_tick(os_scm_rec_t *r, uint32_t now)
{
    uint8_t s = r->step;
    if (s == ST_SADR_WAIT || s == ST_UDID_WAIT || s == ST_ADD_WAIT || s == ST_OP_WAIT) {
        if (OS_TIME_REACHED(now, r->resp_deadline_us)) {
            if (r->retry < cfg->request_retries) {
                r->retry++;
                r->step--; /* *_WAIT -> *_TX: resend */
            } else {
                to_skip(r, now, SCM_ST_MISSING);
            }
        }
    } else if (s == ST_GUARD_WAIT) {
        if (OS_TIME_REACHED(now, r->resp_deadline_us)) {
            if (r->miss < cfg->guard_miss_max) {
                r->miss++;
                r->step = ST_GUARD_TX;
            } else {
                to_skip(r, now, SCM_ST_MISSING);
            }
        }
    } else if (s == ST_OP_BUSY && OS_TIME_REACHED(now, r->deadline_us)) {
        r->step = ST_OP_TX;
    } else if (s == ST_GUARD_IDLE && OS_TIME_REACHED(now, r->deadline_us)) {
        r->step = ST_GUARD_TX;
    } else if (s == ST_SKIP && OS_TIME_REACHED(now, r->deadline_us)) {
        advance(r, ST_SADR_TX);
    }
}

void os_scm_tick(uint32_t now_us)
{
    uint8_t i;
    for (i = 0u; i < nrec; i++) {
        rec_tick(&recs[i], now_us);
    }
}

int os_scm_tx_poll(os_frame_t *tx, uint8_t *conn, uint32_t now_us)
{
    uint8_t k;
    for (k = 0u; k < nrec; k++) {
        uint8_t idx = (uint8_t)(rr + k);
        os_scm_rec_t *r;
        idx = (idx >= nrec) ? (uint8_t)(idx - nrec) : idx;
        r = &recs[idx];
        if (is_tx(r->step) == 0u) {
            continue;
        }
        build(r, tx);
        sent(r, now_us);
        if (r->local != NULL) {
            /* Local record: the SN answers in process, zero delay. */
            os_frame_t resp;
            if (os_snmt_sn_rx(r->local, tx, &resp, now_us) != 0) {
                rec_rx(r, idx, &resp, now_us);
            }
            continue;
        }
        *conn = r->conn;
        rr = (uint8_t)(idx + 1u);
        return 1;
    }
    return 0;
}

#else
/* DEVICE build: no SCM code. A translation unit must not be empty (ISO C 6.9). */
typedef int os_scm_absent_in_device_t;
#endif /* OS_SNMT_WITH_SCM */
