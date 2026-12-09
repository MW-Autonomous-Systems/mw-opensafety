/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_spdo_cfg.c: start-up check of the SPDO parameter snapshot (the run-time twin of the
 * pydantic rules of the tool). The SPDO timing rules 1, 2, 3, 5, 6 and 7, the ranges of the
 * objects 1400h, 1800h, 1C00h, C000h and the length rule of 2.11.
 * Test ids: OST-SPDO-37, 38, 46.
 *
 * Integer arithmetic only; Eq. 1 uses 64 bit products so no value of the checked range wraps.
 */
#include "os_spdo_priv.h"

/**
 * Range check of one Tx snapshot. Args: t. Returns: 1 if inside the ranges of os_spdo 2.3.
 */
static uint8_t tx_ok(const os_spdo_tx_cfg_t *t)
{
    if (t->sadr == 0u) {
        return 1u; /* inactive Tx: no other field is used */
    }
    if (t->refresh_ct == 0u || t->refresh_ct > OS_SPDO_REFRESH_LIMIT || t->n_tres == 0u) {
        return 0u;
    }
    return 1u;
}

/**
 * Range check of the YAML and object values of one active Rx. Args: r. Returns: 1 if fine.
 */
static uint8_t rx_ok(const os_spdo_rx_cfg_t *r)
{
    if (r->m == 0u || r->m > OS_SPDO_M_MAX || r->tx_no >= OS_SPDO_N_TX) {
        return 0u;
    }
    if (r->seq_window == 0u || r->seq_window > OS_SPDO_SEQ_WINDOW_LIMIT) {
        return 0u;
    }
    if (r->confirm_frames == 0u || r->confirm_frames > OS_SPDO_CONFIRM_LIMIT) {
        return 0u;
    }
    if (r->ct_age_max == 0u || r->ct_age_max > OS_SPDO_CT_LIMIT) {
        return 0u;
    }
    return (uint8_t)(r->min_ts <= r->max_ts && r->min_spdo <= r->max_spdo && r->sct_ct != 0u);
}

/** Rule 5: every window and timer fits the signed delay and the wrap safe microsecond compare. */
static uint8_t rule5_ok(const os_spdo_rx_cfg_t *r)
{
    return (uint8_t)(r->max_ts <= OS_SPDO_CT_LIMIT && r->max_spdo <= OS_SPDO_CT_LIMIT &&
                     r->sct_ct <= OS_SPDO_TIMER_CT_LIMIT && r->cycle_ct <= OS_SPDO_TIMER_CT_LIMIT &&
                     r->td_ct <= OS_SPDO_TIMER_CT_LIMIT && r->ts_ct <= OS_SPDO_TIMER_CT_LIMIT);
}

/**
 * Rules 1, 2, 3 and 7 of os_spdo 2.9 for one Rx against its Tx: the refresh period P and the
 * TRes copies n stand for the peer's (one configuration builds every node of a link).
 * Args: r, t the Tx the Rx is bound to. Returns: OS_SPDO_CFG_OK or the failing rule.
 */
static os_spdo_cfg_res_t timing_rules(const os_spdo_rx_cfg_t *r, const os_spdo_tx_cfg_t *t)
{
    uint64_t p = t->refresh_ct;
    uint64_t need;
    uint64_t slack;
    /* Rule 1: a late frame still leaves two refresh periods before SCT. */
    if ((uint64_t)r->sct_ct < (uint64_t)r->max_spdo + 2u * (uint64_t)p) {
        return OS_SPDO_CFG_RULE1;
    }
    /* Rule 2: room for two full request sets, ts and one slot (os_spdo 2.9). */
    need = (uint64_t)r->ts_ct + OS_DERIVED_SLOT_CT +
           OS_SPDO_RULE2_SETS * ((uint64_t)(r->m - 1u) * p + r->max_ts) +
           OS_SPDO_RULE2_SETS * (uint64_t)r->td_ct;
    if ((uint64_t)r->cycle_ct < need) {
        return OS_SPDO_CFG_RULE2;
    }
    /* Rule 3, Eq. 1: cycle x (2 x ppm x 1e-6) <= SCT - max delay, scaled by 1e6 to integers. */
    slack = (uint64_t)r->sct_ct - r->max_spdo; /* >= 2p by rule 1, never negative */
    if ((uint64_t)r->cycle_ct * OS_SPDO_XTAL_COUNT * OS_SPDO_XTAL_PPM > slack * OS_SPDO_PPM_DIV) {
        return OS_SPDO_CFG_RULE3;
    }
    /* Rule 7: the wait after a good sync covers the producer's answer. Its last TRes copy
     * leaves at most (n - 1) x (P + slot) after the first; one more slot builds the next TReq.
     * A shorter wait sends the TReq while the producer still answers and it is ignored, so the
     * whole set goes unanswered. n >= 1 (tx_ok), no wrap. */
    need = ((uint64_t)t->n_tres - 1u) * (p + OS_DERIVED_SLOT_CT) + OS_DERIVED_SLOT_CT;
    if ((uint64_t)r->ts_ct < need) {
        return OS_SPDO_CFG_RULE7;
    }
    return OS_SPDO_CFG_OK;
}

/**
 * Checks of one active Rx and the Tx it is bound to. Args: cfg, i the Rx index.
 * Returns: OS_SPDO_CFG_OK or the first failing rule.
 */
static os_spdo_cfg_res_t rx_rules(const os_spdo_cfg_t *cfg, uint8_t i)
{
    const os_spdo_rx_cfg_t *r = &cfg->rx[i];
    const os_spdo_tx_cfg_t *t;
    if (cfg->safe_image[i] == NULL) {
        return OS_SPDO_CFG_NULL;
    }
    if (rx_ok(r) == 0u) {
        return OS_SPDO_CFG_RX;
    }
    t = &cfg->tx[r->tx_no];
    if (t->sadr == 0u) {
        return OS_SPDO_CFG_BIND;
    }
    if (r->payload_len != OS_SPDO_PAYLOAD_CMD && r->payload_len != OS_SPDO_PAYLOAD_STS) {
        return OS_SPDO_CFG_LEN;
    }
    if (rule5_ok(r) == 0u) {
        return OS_SPDO_CFG_RULE5;
    }
    /* Rule 6: lifetime of the SN (os_snmt 2.8) covers SCT and one GuardTime. */
    if ((uint64_t)OS_DERIVED_SNMT_LIFETIME_MS * OS_CT_PER_MS <
        (uint64_t)r->sct_ct + (uint64_t)OS_SNMT_GUARD_TIME_MS * OS_CT_PER_MS) {
        return OS_SPDO_CFG_RULE6;
    }
    return timing_rules(r, t);
}

os_spdo_cfg_res_t os_spdo_cfg_check(const os_spdo_cfg_t *cfg)
{
    uint8_t i;
    if (cfg == NULL) {
        return OS_SPDO_CFG_NULL;
    }
    for (i = 0u; i < OS_SPDO_N_TX; i++) {
        if (tx_ok(&cfg->tx[i]) == 0u) {
            return OS_SPDO_CFG_TX;
        }
        if (cfg->tx[i].sadr != 0u && cfg->tx[i].payload_len != OS_SPDO_PAYLOAD_CMD &&
            cfg->tx[i].payload_len != OS_SPDO_PAYLOAD_STS) {
            return OS_SPDO_CFG_LEN;
        }
    }
    for (i = 0u; i < OS_SPDO_N_RX; i++) {
        if (cfg->rx[i].sadr != 0u) {
            os_spdo_cfg_res_t r = rx_rules(cfg, i);
            if (r != OS_SPDO_CFG_OK) {
                return r;
            }
        }
    }
    return OS_SPDO_CFG_OK;
}
