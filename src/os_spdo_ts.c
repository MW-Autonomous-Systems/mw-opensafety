/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_spdo_ts.c: SPDO engine, time synchronisation consumer: the timers of the TS_* machine,
 * the failure path and the TRes handling for one Rx.
 *
 * Test ids: OST-SPDO-13 to 16, 20, 21, 35, 43.
 *
 * Deadlines are u32 microseconds (wrap safe, OS_TIME_REACHED), not CT, so they work past the
 * 16 bit CT range. Sync failure restarts at once.
 */
#include "os_spdo_priv.h"

void os_spdo_i_sync_fail(os_spdo_rx_t *r, uint32_t now_us)
{
    r->flags &= (uint8_t)~OS_SPDO_RXF_REF_VALID;
    os_spdo_i_rx_safe(r, SAFE_SYNC_FAIL);
    r->cycle_deadline_us = now_us + OS_SPDO_CT_TO_US(r->cfg->cycle_ct);
    r->m_sent = 0u;
    /* Reason: like every other way into REQ, the new set gets TRs of its own. A TRes copy of
     * the abandoned set, sent before the producer saw the new TReq, then has a TR of no request
     * of this set and can never become the time reference (OST-SPDO-43). */
    r->tr_base = (uint8_t)((r->tr_base + r->cfg->m) & OS_SPDO_TR_MASK);
    r->ts_state = (uint8_t)TS_REQ;
}

void os_spdo_i_rx_timers(os_spdo_rx_t *r, uint32_t now_us)
{
    const os_spdo_rx_cfg_t *c = r->cfg;
    os_ts_t st = (os_ts_t)r->ts_state;
    if (st == TS_WAIT_FIRST) {
        return;
    }
    if (st == TS_WAIT_TS) {
        if (OS_TIME_REACHED(now_us, r->wait_deadline_us)) {
            r->m_sent = 0u;
            r->tr_base = (uint8_t)((r->tr_base + c->m) & OS_SPDO_TR_MASK);
            r->ts_state = (uint8_t)TS_REQ;
        }
        return;
    }
    /* REQ, WAIT_RES, WAIT_TD: the time request cycle bounds them all. */
    if (OS_TIME_REACHED(now_us, r->cycle_deadline_us)) {
        os_spdo_i_sync_fail(r, now_us);
    } else if (st == TS_WAIT_RES && OS_TIME_REACHED(now_us, r->wait_deadline_us)) {
        r->wait_deadline_us = now_us + OS_SPDO_CT_TO_US(c->td_ct);
        r->tr_base = (uint8_t)((r->tr_base + c->m) & OS_SPDO_TR_MASK);
        r->ts_state = (uint8_t)TS_WAIT_TD;
    } else if (st == TS_WAIT_TD && OS_TIME_REACHED(now_us, r->wait_deadline_us)) {
        r->m_sent = 0u;
        r->ts_state = (uint8_t)TS_REQ;
    }
}

os_rej_t os_spdo_i_sync_rx(os_spdo_rx_t *r, const os_frame_t *f, uint32_t now_us)
{
    const os_spdo_rx_cfg_t *c = r->cfg;
    uint8_t i;
    uint16_t delay;
    /* Reason: in Wait ts and Wait td every TRes is ignored; the frame still counts
     * as a data frame, so the later copies of an answered TRes keep the link alive. */
    if (r->ts_state != (uint8_t)TS_REQ && r->ts_state != (uint8_t)TS_WAIT_RES) {
        return OS_REJ_NONE;
    }
    i = (uint8_t)((f->tr - r->tr_base) & OS_SPDO_TR_MASK);
    if (i >= r->m_sent) { /* TR of no request of the current set: stale or forged */
        os_frame_reject(OS_REJ_TR);
        return OS_REJ_TR;
    }
    delay = (uint16_t)(os_spdo_ct() - r->t0[i]); /* modular: wraps with CT */
    if (delay < c->min_ts) {
        os_frame_reject(OS_REJ_EARLY); /* faster than the best case: the clocks are wrong */
        os_spdo_i_sync_fail(r, now_us);
        return OS_REJ_EARLY;
    }
    if (delay > c->max_ts) {
        os_frame_reject(OS_REJ_TR); /* too old to be the answer: ignored like a stale TR */
        return OS_REJ_TR;
    }
    r->ref_p = f->ct;
    r->ref_c = (uint16_t)(r->t0[i] + c->best_case);
    r->flags |= OS_SPDO_RXF_REF_VALID;
    r->cycle_deadline_us = now_us + OS_SPDO_CT_TO_US(c->cycle_ct);
    r->wait_deadline_us = now_us + OS_SPDO_CT_TO_US(c->ts_ct);
    r->ts_state = (uint8_t)TS_WAIT_TS;
    return OS_REJ_NONE;
}
