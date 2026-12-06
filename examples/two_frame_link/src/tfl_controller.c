/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * tfl_controller.c: tfl, CONTROLLER side: writes the CMD per device (urgent for a stop or the end
 * of
 * enable) and checks the STS (device ID, install code, state, echo age). Only built into the
 * controller configuration.
 */
#include "tfl_priv.h"

#if OS_SNMT_WITH_SCM
/* ---- CONTROLLER: CMD out, STS in ------------------------------------------------------------ */

/** Event kind for a change of the wanted flags. Args: old sent flags, new flags. */
static uint8_t tx_kind(uint8_t old, uint8_t now)
{
    uint8_t newly_stopped = (uint8_t)(now & (uint8_t)~old & CMD_STOPS);
    uint8_t enable_cleared = (uint8_t)((old & OS_CMD_ENABLE) != 0u && (now & OS_CMD_ENABLE) == 0u);

    /* Reason: a stop or the end of enable must not wait for the periodic refresh. */
    return (newly_stopped != 0u || enable_cleared != 0u) ? TFL_TX_URGENT : TFL_TX_NORMAL;
}

void tfl_controller_cmd(uint8_t link, uint8_t flags)
{
    tfl_link_t *l;
    os_cmd_t f;
    uint8_t want = (uint8_t)(flags & CMD_FLAGS_MASK);
    uint8_t kind;

    if (tfl_i_link_ok(link) == 0u) {
        return;
    }
    l = &tfl_i_lk[link];
    l->cmd = want;
    if ((l->valid & TFL_V_REC) != 0u && want == l->sent) {
        return;
    }
    f.device_id = tfl_i_device[link];
    f.install_code = tfl_i_install[link];
    f.flags = want;
    f.seq = 0u; /* stamped by os_spdo */
    f.ct_hi = 0u; /* stamped by os_spdo */
    tfl_i_io.cmd_set(tfl_i_io.ctx, link, &f);
    tfl_i_io.tx_put(tfl_i_io.ctx, link);
    kind = tx_kind(l->sent, want);
    if (kind > l->pend) {
        l->pend = kind;
    }
    l->sent = want;
    l->valid |= TFL_V_REC;
}

uint8_t tfl_tx_take(uint8_t link)
{
    uint8_t k;

    if (tfl_i_link_ok(link) == 0u) {
        return TFL_TX_NONE;
    }
    k = tfl_i_lk[link].pend;
    tfl_i_lk[link].pend = TFL_TX_NONE;
    return k;
}

const tfl_ret_t *tfl_controller_ret(uint8_t link)
{
    return tfl_i_link_ok(link) != 0u ? &tfl_i_ret[link] : NULL;
}

/** Check an STS record. Args: i, f. Returns: TFL_REJ_NONE or the first failing reason. */
static tfl_rej_t sts_check(uint8_t i, const os_sts_t *f)
{
    /* Reason: age = frames sent since the echoed one; an echo ahead of what was sent wraps to
     * a large age and is refused with the stale ones (a replayed or forged return). */
    uint8_t age = (uint8_t)(tfl_i_io.tx_seq(tfl_i_io.ctx, i) - f->echo_seq);

    if (f->device_id != tfl_i_device[i]) {
        return TFL_REJ_DEVICE;
    }
    if (f->install_code != tfl_i_install[i]) {
        return TFL_REJ_INSTALL;
    }
    if (f->state > TFL_ST_MAX) {
        return TFL_REJ_STATE;
    }
    return age > OS_EXAMPLE_ECHO_WINDOW ? TFL_REJ_ECHO : TFL_REJ_NONE;
}

/** A good new STS: update the view. Args: i, f, now. */
static void sts_accept(uint8_t i, const os_sts_t *f, uint32_t now)
{
    tfl_link_t *l = &tfl_i_lk[i];

    l->acc = tfl_i_sat16(l->acc);
    l->last_ok_us = now;
    l->rej_run = 0u;
    l->echo_seq = f->echo_seq;
    l->live = 1u;
    l->valid |= TFL_V_OK;
    tfl_i_ret[i].last_ret_us = now;
    tfl_i_ret[i].ret_state = f->state;
    tfl_i_ret[i].ret_fault = f->fault_code;
    tfl_i_ret[i].ret_age = (uint8_t)(tfl_i_io.tx_seq(tfl_i_io.ctx, i) - f->echo_seq);
}

/** Receive step of link i. Args: i, now. */
void tfl_i_rx_sts(uint8_t i, uint32_t now)
{
    tfl_link_t *l = &tfl_i_lk[i];
    os_safe_cause_t why = SAFE_NONE;
    os_sts_t f;
    tfl_rej_t rc;

    if (tfl_i_io.rx_state(tfl_i_io.ctx, i, &why) != RXD_LIVE) {
        tfl_i_link_lost(l, tfl_i_loss_cause(why));
        return;
    }
    tfl_i_io.sts_get(tfl_i_io.ctx, i, &f);
    if ((l->valid & TFL_V_SEEN) != 0u && f.seq == l->seen_seq && f.echo_seq == l->sts_echo) {
        return; /* nothing new */
    }
    l->seen_seq = f.seq;
    l->sts_echo = f.echo_seq; /* last echo handled (the STS fields are unused on the CONTROLLER) */
    l->valid |= TFL_V_SEEN;
    rc = sts_check(i, &f);
    if (rc == TFL_REJ_NONE) {
        sts_accept(i, &f, now);
        return;
    }
    l->rej = tfl_i_sat16(l->rej);
    l->rej_cause = (uint8_t)rc;
    l->rej_run = (l->rej_run < U8_MAX) ? (uint8_t)(l->rej_run + 1u) : l->rej_run;
}

/** ret_ok: a recent good STS, SCM record in OPERATIONAL and a state that can take a device. */
void tfl_i_ret_update(uint8_t i)
{
    const tfl_link_t *l = &tfl_i_lk[i];
    uint8_t st = tfl_i_ret[i].ret_state;

    tfl_i_ret[i].ret_ok = (uint8_t)(
        l->live != 0u && (l->valid & TFL_V_OK) != 0u &&
        tfl_i_age_us(tfl_i_ret[i].last_ret_us) < RETURN_LOSS_US &&
        tfl_i_io.scm_op(tfl_i_io.ctx, i) != 0u && st != TFL_ST_STOPPED &&
        st != TFL_ST_BOOT && st != TFL_ST_LOCKOUT);
}
#endif

