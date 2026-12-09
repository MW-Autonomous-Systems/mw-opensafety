/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_spdo.c: SPDO engine, part 1: CT clock, instance life cycle (init, enter and leave OP),
 * the per-pass tick, the application side (tx_put, rx_get, rx_peek, rx_state) and the Rx data
 * state helpers. The Rx pipeline is in os_spdo_rx.c, the Tx build in os_spdo_tx.c and the
 * snapshot check in os_spdo_cfg.c.
 * Test ids: OST-SPDO-10, 17, 24, 30, 33-36, 44.
 *
 * No heap, no libc, no recursion. The module never drops a relay: it turns Rx data to the safe
 * image and reports state; the application acts on it.
 */
#include "os_spdo_priv.h"

OS_STATIC_ASSERT(OS_SPDO_APP_STS <= OS_SPDO_APP_MAX, "STS app bytes exceed the app array");
OS_STATIC_ASSERT(OS_SPDO_APP_MAX + OS_SPDO_TAIL_BYTES <= OS_FRAME_PAYLOAD_MAX,
                 "SPDO payload does not fit the frame");
OS_STATIC_ASSERT(OS_SPDO_PAYLOAD_CMD == OS_SPDO_APP_CMD + OS_SPDO_TAIL_BYTES, "CMD length");
OS_STATIC_ASSERT(OS_SPDO_PAYLOAD_STS == OS_SPDO_APP_STS + OS_SPDO_TAIL_BYTES, "STS length");

/* CT clock of the board: shared by every instance. */
static os_ct_t clk_ct;
static uint32_t clk_last_us;
static uint8_t clk_rem_us; /* microseconds not yet worth a tick, 0..OS_CT_US-1 */
static uint8_t clk_started;

void os_spdo_i_zero(void *p, size_t n)
{
    uint8_t *b = (uint8_t *)p;
    size_t i;
    for (i = 0u; i < n; i++) {
        b[i] = 0u;
    }
}

void os_spdo_clock_tick(uint32_t now_us)
{
    uint32_t total;
    if (clk_started == 0u) {
        clk_started = 1u; /* the first call fixes the origin: CT 0 at that time */
        clk_last_us = now_us;
        return;
    }
    /* Reason: unsigned subtraction is exact across the u32 microsecond wrap (4,295 s). */
    total = (now_us - clk_last_us) + clk_rem_us;
    clk_ct = (os_ct_t)(clk_ct + (os_ct_t)(total / OS_CT_US));
    clk_rem_us = (uint8_t)(total % OS_CT_US);
    clk_last_us = now_us;
}

os_ct_t os_spdo_ct(void)
{
    return clk_ct;
}

#ifdef OS_HOST_TEST
void os_spdo_test_reset_clock(void)
{
    clk_ct = 0u;
    clk_last_us = 0u;
    clk_rem_us = 0u;
    clk_started = 0u;
}
#endif

void os_spdo_init(os_spdo_t *s, const os_spdo_cfg_t *cfg)
{
    uint8_t i;
    os_spdo_i_zero(s, sizeof *s);
    if (os_spdo_cfg_check(cfg) != OS_SPDO_CFG_OK) {
        s->in_op = OS_SPDO_OP_BAD; /* 2.11: node stays in INIT, never produces or consumes */
        return;
    }
    for (i = 0u; i < OS_SPDO_N_TX; i++) {
        s->tx[i].cfg = &cfg->tx[i];
    }
    for (i = 0u; i < OS_SPDO_N_RX; i++) {
        s->rx[i].cfg = &cfg->rx[i];
        s->safe_image[i] = cfg->safe_image[i];
        s->rx[i].data_state = (uint8_t)RXD_OFF;
    }
}

uint8_t os_spdo_cfg_ok(const os_spdo_t *s)
{
    return (uint8_t)(s->in_op != OS_SPDO_OP_BAD);
}

void os_spdo_i_rx_enter(os_spdo_rx_t *r, uint32_t now_us)
{
    r->data_state = (uint8_t)RXD_SAFE;
    r->ts_state = (uint8_t)TS_WAIT_FIRST;
    r->flags = 0u;
    r->safe_cause = (uint8_t)SAFE_NONE;
    r->m_sent = 0u;
    /* Reason: a new OP session never reuses the TRs of the previous one, so a late TRes of that
     * session cannot match a request of the first set (OST-SPDO-44). */
    r->tr_base = (uint8_t)((r->tr_base + r->cfg->m) & OS_SPDO_TR_MASK);
    r->confirm_n = 0u;
    r->sct_deadline_us = now_us + OS_SPDO_CT_TO_US(r->cfg->sct_ct);
    r->last_ok_us = now_us;
}

void os_spdo_enter_op(os_spdo_t *s, uint32_t now_us)
{
    uint8_t i;
    if (s->in_op == OS_SPDO_OP_BAD) {
        return;
    }
    s->in_op = OS_SPDO_OP_ON;
    for (i = 0u; i < OS_SPDO_N_RX; i++) {
        if (s->rx[i].cfg->sadr != 0u) {
            os_spdo_i_rx_enter(&s->rx[i], now_us);
        }
    }
    for (i = 0u; i < OS_SPDO_N_TX; i++) {
        os_spdo_tx_t *t = &s->tx[i];
        t->next_refresh_us = now_us + OS_SPDO_CT_TO_US(t->cfg->refresh_ct);
        /* Reason: the first frame goes out at once; flags restart from "no CT yet" */
        t->flags = OS_SPDO_TXF_DATA_NEW;
        if (os_spdo_i_cvalid(s, i) != 0u) {
            t->flags |= OS_SPDO_TXF_CVALID_LAST;
        }
        t->tres_left = 0u;
    }
}

void os_spdo_leave_op(os_spdo_t *s)
{
    uint8_t i;
    if (s->in_op != OS_SPDO_OP_ON) {
        return;
    }
    s->in_op = OS_SPDO_OP_OFF;
    for (i = 0u; i < OS_SPDO_N_RX; i++) {
        os_spdo_rx_t *r = &s->rx[i];
        if (r->cfg->sadr != 0u) {
            r->data_state = (uint8_t)RXD_OFF;
            r->safe_cause = (uint8_t)SAFE_LEAVE_OP;
            r->flags = 0u; /* also drops a held peek: a new session starts clean */
        }
    }
    for (i = 0u; i < OS_SPDO_N_TX; i++) {
        s->tx[i].flags = 0u; /* Tx silent: no answering, no pending event */
        s->tx[i].tres_left = 0u;
    }
}

void os_spdo_i_rx_safe(os_spdo_rx_t *r, os_safe_cause_t cause)
{
    r->data_state = (uint8_t)RXD_SAFE;
    r->safe_cause = (uint8_t)cause;
    r->flags &= (uint8_t)~OS_SPDO_RXF_BASE_OK;
}

/**
 * SCT timer of one Rx: LIVE to SAFE at the deadline, then re-arm without repeating the cause.
 * Args: r, now_us.
 */
static void sct_timer(os_spdo_rx_t *r, uint32_t now_us)
{
    if (!OS_TIME_REACHED(now_us, r->sct_deadline_us)) {
        return;
    }
    if (r->data_state == (uint8_t)RXD_LIVE) {
        os_spdo_i_rx_safe(r, SAFE_SCT);
    }
    r->sct_deadline_us = now_us + OS_SPDO_CT_TO_US(r->cfg->sct_ct);
}

void os_spdo_tick(os_spdo_t *s, uint32_t now_us)
{
    uint8_t i;
    if (s->in_op != OS_SPDO_OP_ON) {
        return;
    }
    for (i = 0u; i < OS_SPDO_N_RX; i++) {
        if (s->rx[i].cfg->sadr != 0u) {
            sct_timer(&s->rx[i], now_us);
            os_spdo_i_rx_timers(&s->rx[i], now_us);
        }
    }
}

void os_spdo_tx_put(os_spdo_t *s, uint8_t tx, const uint8_t app[OS_SPDO_APP_MAX])
{
    os_spdo_tx_t *t;
    uint8_t i;
    uint8_t napp;
    if (tx >= OS_SPDO_N_TX || s->in_op == OS_SPDO_OP_BAD) {
        return; /* bad index or refused snapshot (no cfg pointers) */
    }
    t = &s->tx[tx];
    /* Reason: only the bytes that go on the wire count as a change (CMD uses 7 of 10); the
     * length is 9 or 12 after os_spdo_cfg_check, so the subtraction cannot wrap. */
    napp = (uint8_t)(t->cfg->payload_len - OS_SPDO_TAIL_BYTES);
    for (i = 0u; i < OS_SPDO_APP_MAX; i++) {
        if (i < napp && t->app[i] != app[i]) {
            t->flags |= OS_SPDO_TXF_DATA_NEW;
        }
        t->app[i] = app[i];
    }
}

const uint8_t *os_spdo_rx_get(const os_spdo_t *s, uint8_t rx, uint8_t *live)
{
    *live = 0u;
    if (rx >= OS_SPDO_N_RX) {
        return NULL;
    }
    if (s->rx[rx].data_state == (uint8_t)RXD_LIVE) {
        *live = 1u;
        return s->rx[rx].data;
    }
    return s->safe_image[rx];
}

const uint8_t *os_spdo_rx_peek(const os_spdo_t *s, uint8_t rx)
{
    if (rx >= OS_SPDO_N_RX || (s->rx[rx].flags & OS_SPDO_RXF_PEEK_VALID) == 0u) {
        return NULL;
    }
    return s->rx[rx].peek;
}

os_rx_data_t os_spdo_rx_state(const os_spdo_t *s, uint8_t rx, os_safe_cause_t *why)
{
    if (rx >= OS_SPDO_N_RX) {
        if (why != NULL) {
            *why = SAFE_NONE;
        }
        return RXD_OFF;
    }
    if (why != NULL) {
        *why = (os_safe_cause_t)s->rx[rx].safe_cause;
    }
    return (os_rx_data_t)s->rx[rx].data_state;
}

uint8_t os_spdo_rx_sync_ok(const os_spdo_t *s, uint8_t rx)
{
    if (rx >= OS_SPDO_N_RX) {
        return 0u;
    }
    return (uint8_t)((s->rx[rx].flags & OS_SPDO_RXF_REF_VALID) != 0u);
}
