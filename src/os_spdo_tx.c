/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_spdo_tx.c: SPDO engine, Tx producer: which frame is due, frame type choice (Data_Only,
 * TReq, TRes), the connection valid bit, payload with the sequence byte, and the immediate
 * build for a STOP event.
 * Implements
 *to -04, -06, -09, -11, -13, -14,to -03, -15, -16, -20.
 * Test ids: OST-SPDO-01 to 06, 28 to 32, 34.
 *
 * Every frame goes out through os_frame_encode in the caller (os_port); this module fills an
 * os_frame_t only. The SDN (frame field `sdn`) is left 0 here: it is a property of the node
 * (object 1200h/1), so os_port stamps it before encoding.
 */
#include "os_spdo_priv.h"

os_spdo_rx_t *os_spdo_i_treq_rx(os_spdo_t *s, uint8_t t)
{
    uint8_t i;
    for (i = 0u; i < OS_SPDO_N_RX; i++) {
        os_spdo_rx_t *r = &s->rx[i];
        if (r->cfg->sadr != 0u && r->cfg->tx_no == t && r->ts_state == (uint8_t)TS_REQ &&
            r->m_sent < r->cfg->m) {
            return r;
        }
    }
    return NULL;
}

uint8_t os_spdo_i_cvalid(const os_spdo_t *s, uint8_t t)
{
    uint8_t i;
    for (i = 0u; i < OS_SPDO_N_RX; i++) {
        const os_spdo_rx_t *r = &s->rx[i];
        if (r->cfg->sadr != 0u && r->cfg->tx_no == t &&
            (r->flags & OS_SPDO_RXF_REF_VALID) == 0u) {
            return 0u;
        }
    }
    return 1u;
}

/**
 * Is a frame due on Tx t? Data event, refresh deadline, a TReq to send (not while answering:
 * a TRes has priority, 2.7), or a change of the connection valid bit (announce it at once).
 * Args: s, t, now_us. Returns: 1 if due.
 */
static uint8_t is_due(os_spdo_t *s, uint8_t t, uint32_t now_us)
{
    const os_spdo_tx_t *x = &s->tx[t];
    uint8_t cv_last = (uint8_t)((x->flags & OS_SPDO_TXF_CVALID_LAST) != 0u);
    if ((x->flags & OS_SPDO_TXF_DATA_NEW) != 0u || OS_TIME_REACHED(now_us, x->next_refresh_us) ||
        os_spdo_i_cvalid(s, t) != cv_last) {
        return 1u;
    }
    return (uint8_t)((x->flags & OS_SPDO_TXF_ANSWERING) == 0u && os_spdo_i_treq_rx(s, t) != NULL);
}

/**
 * CT must increase from frame to frame of one Tx. The same tick is a normal skip
 * (two builds in one tick, retried next pass); a CT behind the last one is a clock fault and
 * is counted INTERNAL. Args: x, ct. Returns: 1 if a frame may be built.
 */
static uint8_t ct_advanced(const os_spdo_tx_t *x, os_ct_t ct)
{
    uint16_t d;
    if ((x->flags & OS_SPDO_TXF_CT_VALID) == 0u) {
        return 1u;
    }
    d = (uint16_t)(ct - x->last_tx_ct);
    if (d == 0u) {
        return 0u;
    }
    if (d >= OS_SPDO_CT_HALF) {
        os_frame_reject(OS_REJ_INTERNAL);
        return 0u;
    }
    return 1u;
}

/**
 * Choose the frame type and its TADR and TR (2.8 build table), updating the producer and
 * consumer state that the choice consumes. Args: s, t, x, out, now_us, ct, plain (1 = the
 * immediate build of os_spdo_tx_now: always Data_Only, no TRes or TReq state is touched).
 */
static void choose_type(os_spdo_t *s, uint8_t t, os_spdo_tx_t *x, os_frame_t *out, uint32_t now_us,
                        os_ct_t ct, uint8_t plain)
{
    os_spdo_rx_t *r = os_spdo_i_treq_rx(s, t);
    out->id6 = OS_SPDO_ID_DATA; /* Data_Only: TR 0, TADR 0 */
    out->tadr = 0u;
    out->tr = 0u;
    out->cls = (uint8_t)OS_FT_SPDO_DATA;
    /* Reason: a TRes copy that reaches a consumer which already began its next request set
     * has a stale TR, and os_spdo_rx drops such a frame with its data. A STOP or an
     * E-STOP built at once must not ride in a frame the consumer may drop, so it is always
     * Data_Only; the pending TRes copies keep their turn in the periodic frames. */
    if (plain != 0u) {
        return;
    }
    if ((x->flags & OS_SPDO_TXF_ANSWERING) != 0u) {
        out->id6 = OS_SPDO_ID_TRES;
        out->tadr = x->tres_tadr;
        out->tr = x->tres_tr;
        out->cls = (uint8_t)OS_FT_SPDO_TRES;
        x->tres_left--;
        if (x->tres_left == 0u) {
            x->flags &= (uint8_t)~OS_SPDO_TXF_ANSWERING;
        }
    } else if (r != NULL) {
        out->id6 = OS_SPDO_ID_TREQ;
        out->tadr = r->cfg->sadr;
        out->tr = (uint8_t)((r->tr_base + r->m_sent) & OS_SPDO_TR_MASK);
        out->cls = (uint8_t)OS_FT_SPDO_TREQ;
        x->treq_tadr = out->tadr;
        x->treq_tr = out->tr;
        r->t0[r->m_sent] = ct;
        r->m_sent++;
        if (r->m_sent == r->cfg->m) { /* set complete: wait for the answers up to max_ts */
            r->wait_deadline_us = now_us + OS_SPDO_CT_TO_US(r->cfg->max_ts);
            r->ts_state = (uint8_t)TS_WAIT_RES;
        }
    }
}

/**
 * Build one frame on Tx t now. Args: s, t, out, now_us, plain (see choose_type). Returns: 1 if
 * built, 0 if CT did not advance (nothing changed, retry next pass).
 */
static int build_frame(os_spdo_t *s, uint8_t t, os_frame_t *out, uint32_t now_us, uint8_t plain)
{
    os_spdo_tx_t *x = &s->tx[t];
    os_ct_t ct = os_spdo_ct();
    uint8_t len = x->cfg->payload_len;
    uint8_t i;
    if (ct_advanced(x, ct) == 0u) {
        return 0;
    }
    choose_type(s, t, x, out, now_us, ct, plain);
    if (os_spdo_i_cvalid(s, t) != 0u) {
        out->id6 |= OS_SPDO_ID_VALID;
        x->flags |= OS_SPDO_TXF_CVALID_LAST;
    } else {
        x->flags &= (uint8_t)~OS_SPDO_TXF_CVALID_LAST;
    }
    out->adr = x->cfg->sadr;
    out->sdn = 0u;
    out->ct = ct;
    out->le = len;
    for (i = 0u; i < OS_FRAME_PAYLOAD_MAX; i++) {
        out->db[i] = (i < len - OS_SPDO_TAIL_BYTES) ? x->app[i] : 0u;
    }
    out->db[len - OS_SPDO_TAIL_BYTES] = x->seq; /* every frame of any type counts up (2.5) */
    out->db[len - 1u] = (uint8_t)(ct >> OS_SPDO_CT_HI_SHIFT); /* ct_hi: splice guard */
    x->seq++;
    x->last_tx_ct = ct;
    x->flags |= OS_SPDO_TXF_CT_VALID;
    x->flags &= (uint8_t)~OS_SPDO_TXF_DATA_NEW;
    x->next_refresh_us = now_us + OS_SPDO_CT_TO_US(x->cfg->refresh_ct);
    return 1;
}

int os_spdo_tx_build(os_spdo_t *s, os_frame_t *out, uint8_t *tx_idx, uint32_t now_us)
{
    uint8_t t;
    if (s->in_op != OS_SPDO_OP_ON) {
        return 0;
    }
    for (t = 0u; t < OS_SPDO_N_TX; t++) {
        if (s->tx[t].cfg->sadr != 0u && is_due(s, t, now_us) != 0u &&
            build_frame(s, t, out, now_us, 0u) != 0) {
            *tx_idx = t;
            return 1;
        }
    }
    return 0;
}

int os_spdo_tx_now(os_spdo_t *s, uint8_t tx, os_frame_t *out, uint32_t now_us)
{
    if (s->in_op != OS_SPDO_OP_ON || tx >= OS_SPDO_N_TX || s->tx[tx].cfg->sadr == 0u) {
        return 0;
    }
    return build_frame(s, tx, out, now_us, 1u);
}
