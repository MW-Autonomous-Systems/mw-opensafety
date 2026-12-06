/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_spdo_rx.c: SPDO engine, Rx consumer pipeline: the 13 checks in order, the rolling
 * sequence rule, the producer trigger for a received TReq and the data mapping.
 * Test ids: OST-SPDO-07 to 09, 11, 12, 18 to 20, 22
 * to 27, 39, 41.
 *
 * The frame arrives already accepted by os_frame (both CRCs, sub frame compare, SDN). The first
 * failing check ends the frame and counts its cause through os_frame_reject. Only step 13
 * restarts the SCT, so a flood of invalid frames cannot keep a dead link alive (OST-ERR-45).
 */
#include "os_spdo_priv.h"

/** Signed 16 bit view of a modular difference (no implementation defined cast). */
static int32_t as_s16(uint16_t v)
{
    return (v >= OS_SPDO_CT_HALF) ? (int32_t)v - (int32_t)(OS_SPDO_CT_MASK + 1u) : (int32_t)v;
}

/** Count a cause and return it. Args: cause. Returns: cause. */
static os_rej_t reject(os_rej_t cause)
{
    os_frame_reject(cause);
    return cause;
}

/**
 * Checks 2 to 4 and the CT high byte: length, frame type, Data_Only reserved fields, ct_hi.
 * Args: r, f. Returns: NONE or the cause (counted).
 */
static os_rej_t check_shape(const os_spdo_rx_t *r, const os_frame_t *f)
{
    if (f->le != r->cfg->payload_len) {
        return reject(OS_REJ_LENGTH);
    }
    if (f->cls != (uint8_t)OS_FT_SPDO_DATA && f->cls != (uint8_t)OS_FT_SPDO_TREQ &&
        f->cls != (uint8_t)OS_FT_SPDO_TRES) {
        return reject(OS_REJ_TYPE);
    }
    /* Reason: no features are negotiated: TR and TADR of a
     * Data_Only frame must be 0, else the payload is not used. */
    if (f->cls == (uint8_t)OS_FT_SPDO_DATA && (f->tr != 0u || f->tadr != 0u)) {
        return reject(OS_REJ_TYPE);
    }
    /* Reason: the last payload byte must be the high byte of the frame's own CT. CT low is in
     * SF1 (CRC1), CT high in SF2 (CRC2); the sub frame compare never sees the CT, so a splice
     * of SF1 of one frame with SF2 of another with equal payload gives a CT no sender
     * produced. ct_hi in the payload binds both halves under CRC1. It is checked before the
     * CT order and the TRes sync so a spliced TRes never touches the time reference. */
    if (f->db[r->cfg->payload_len - 1u] != (uint8_t)(f->ct >> OS_SPDO_CT_HI_SHIFT)) {
        return reject(OS_REJ_CT_HI);
    }
    return OS_REJ_NONE;
}

/**
 * Check 5: CT order, with the age rule of 2.5: a gap above ct_age_max drops the
 * baseline. Args: r, f, now_us. Returns: NONE or OLD_CT (counted).
 */
static os_rej_t check_order(os_spdo_rx_t *r, const os_frame_t *f, uint32_t now_us)
{
    uint16_t d;
    if ((r->flags & OS_SPDO_RXF_BASE_OK) != 0u &&
        (now_us - r->last_ok_us) > OS_SPDO_CT_TO_US(r->cfg->ct_age_max)) {
        r->flags &= (uint8_t)~OS_SPDO_RXF_BASE_OK; /* CT order is ambiguous after a long gap */
    }
    if ((r->flags & OS_SPDO_RXF_BASE_OK) == 0u) {
        return OS_REJ_NONE;
    }
    d = (uint16_t)(f->ct - r->last_ct);
    if (d == 0u || d >= OS_SPDO_CT_HALF) {
        return reject(OS_REJ_OLD_CT);
    }
    return OS_REJ_NONE;
}

/**
 * Check 6 for a TReq: start answering it on the bound Tx (producer table of 2.7). A TReq
 * addressed to another SADR, or one that arrives while answering, is ignored.
 * Args: s, r, f.
 */
static void producer_trigger(os_spdo_t *s, const os_spdo_rx_t *r, const os_frame_t *f)
{
    os_spdo_tx_t *t = &s->tx[r->cfg->tx_no];
    if (f->cls != (uint8_t)OS_FT_SPDO_TREQ || f->tadr != t->cfg->sadr ||
        (t->flags & OS_SPDO_TXF_ANSWERING) != 0u) {
        return;
    }
    t->tres_tadr = f->adr;
    t->tres_tr = f->tr;
    t->tres_left = t->cfg->n_tres;
    t->flags |= (uint8_t)(OS_SPDO_TXF_ANSWERING | OS_SPDO_TXF_DATA_NEW);
}

/**
 * Checks 9 and 10: the delay ofagainst the window. EARLY also drops the time
 * reference. Args: r, f, now_us. Returns: NONE, EARLY or LATE (counted).
 */
static os_rej_t check_delay(os_spdo_rx_t *r, const os_frame_t *f, uint32_t now_us)
{
    int32_t delay = as_s16((uint16_t)((uint16_t)(os_spdo_ct() - r->ref_c) -
                                      (uint16_t)(f->ct - r->ref_p)));
    if (delay < (int32_t)r->cfg->min_spdo) {
        os_spdo_i_sync_fail(r, now_us);
        r->safe_cause = (uint8_t)SAFE_EARLY;
        return reject(OS_REJ_EARLY);
    }
    if (delay > (int32_t)r->cfg->max_spdo) {
        return reject(OS_REJ_LATE);
    }
    return OS_REJ_NONE;
}

/**
 * Check 12: the sequence rule of 2.5. Args: r, seq the received byte.
 * Returns: 1 if the frame may be mapped, 0 if it only built the baseline or counted a
 * confirmation, and sets *rej to SEQ when the byte is outside the window.
 */
static uint8_t check_seq(os_spdo_rx_t *r, uint8_t seq, os_rej_t *rej)
{
    uint8_t d = (uint8_t)((seq - r->seq_last) & OS_SPDO_SEQ_MASK);
    *rej = OS_REJ_NONE;
    if ((r->flags & OS_SPDO_RXF_BASE_OK) == 0u) {
        r->seq_last = seq; /* baseline: the first frame has no reference, never mapped */
        r->confirm_n = 1u;
        r->flags |= OS_SPDO_RXF_BASE_OK;
        return 0u;
    }
    if (d == 0u || d > r->cfg->seq_window) {
        if (r->confirm_n < r->cfg->confirm_frames) {
            /* Reason: while confirming, a gap restarts the count (OST-SPDO-25); once live the
             * frame is only rejected and the state is kept (2.5 table, last row). */
            r->flags &= (uint8_t)~OS_SPDO_RXF_BASE_OK;
        }
        *rej = reject(OS_REJ_SEQ);
        return 0u;
    }
    r->seq_last = seq;
    if (r->confirm_n < r->cfg->confirm_frames) {
        r->confirm_n++;
        return (uint8_t)(r->confirm_n == r->cfg->confirm_frames);
    }
    return 1u;
}

/** Step 13: map the app bytes, restart the SCT, data LIVE. Args: r, f, now_us. */
static void map_frame(os_spdo_rx_t *r, const os_frame_t *f, uint32_t now_us)
{
    uint8_t i;
    uint8_t napp = (uint8_t)(r->cfg->payload_len - OS_SPDO_TAIL_BYTES);
    for (i = 0u; i < napp; i++) {
        r->data[i] = f->db[i];
    }
    r->flags &= (uint8_t)~OS_SPDO_RXF_PEEK_VALID; /* live data supersede an unsynchronised copy */
    r->sct_deadline_us = now_us + OS_SPDO_CT_TO_US(r->cfg->sct_ct);
    r->data_state = (uint8_t)RXD_LIVE;
}

/**
 * Checks 6b, 7 and 8: no time reference or connection valid 0. The app bytes are kept for
 * os_spdo_rx_peek. Args: r, f.
 * Returns: NONE if the frame may go on, else NOT_SYNCED (counted).
 */
static os_rej_t check_sync(os_spdo_rx_t *r, const os_frame_t *f)
{
    uint8_t i;
    uint8_t valid = (uint8_t)(f->id6 & OS_SPDO_ID_VALID);
    if ((r->flags & OS_SPDO_RXF_REF_VALID) != 0u && valid != 0u) {
        return OS_REJ_NONE;
    }
    for (i = 0u; i < OS_SPDO_PEEK_MAX; i++) {
        r->peek[i] = f->db[i];
    }
    r->flags |= OS_SPDO_RXF_PEEK_VALID;
    return reject(OS_REJ_NOT_SYNCED);
}

/**
 * Checks 5 to 13 once the frame is known to be an SPDO of this Rx.
 * Args: s, r, f, now_us. Returns: NONE (accepted, mapped or counted as a confirmation) or cause.
 */
static os_rej_t consume(os_spdo_t *s, os_spdo_rx_t *r, const os_frame_t *f, uint32_t now_us)
{
    os_rej_t rej = check_order(r, f, now_us);
    uint8_t map;
    if (rej != OS_REJ_NONE) {
        return rej;
    }
    if (r->ts_state == (uint8_t)TS_WAIT_FIRST) { /* first frame from the producer: start sync */
        r->cycle_deadline_us = now_us + OS_SPDO_CT_TO_US(r->cfg->cycle_ct);
        r->m_sent = 0u;
        r->ts_state = (uint8_t)TS_REQ;
    }
    producer_trigger(s, r, f);
    if (f->cls == (uint8_t)OS_FT_SPDO_TRES && f->tadr == s->tx[r->cfg->tx_no].cfg->sadr) {
        rej = os_spdo_i_sync_rx(r, f, now_us);
        /* Reason: a TRes that is stale, late or of no request of the
         * current set is ignored FOR SYNC only; the frame is still the producer's cyclic
         * SPDO and carries live data. Dropping it lost one periodic data frame per sync
         * cycle, when the last TRes copy of an answer arrived after the consumer had left
         * Wait ts (the TR counter still counts the ignored response, os_types.h). */
        if (rej != OS_REJ_NONE && rej != OS_REJ_TR) {
            return rej;
        }
    }
    rej = check_sync(r, f);
    if (rej == OS_REJ_NONE) {
        rej = check_delay(r, f, now_us);
    }
    if (rej != OS_REJ_NONE) {
        return rej;
    }
    r->flags = (uint8_t)(r->flags | OS_SPDO_RXF_CVALID_RX);
    map = check_seq(r, f->db[r->cfg->payload_len - OS_SPDO_TAIL_BYTES], &rej);
    if (rej == OS_REJ_NONE) {
        r->last_ct = f->ct;
        r->last_ok_us = now_us;
        if (map != 0u) {
            map_frame(r, f, now_us);
        }
    }
    return rej;
}

os_rej_t os_spdo_rx(os_spdo_t *s, const os_frame_t *f, uint32_t now_us)
{
    uint8_t i;
    if (s->in_op != OS_SPDO_OP_ON) {
        return OS_REJ_NOT_SYNCED; /* not OPERATIONAL: dropped, not counted (check 1) */
    }
    for (i = 0u; i < OS_SPDO_N_RX; i++) {
        os_spdo_rx_t *r = &s->rx[i];
        if (r->cfg->sadr != 0u && r->cfg->sadr == f->adr) {
            os_rej_t rej = check_shape(r, f);
            return (rej != OS_REJ_NONE) ? rej : consume(s, r, f, now_us);
        }
    }
    return reject(OS_REJ_ADDR);
}
