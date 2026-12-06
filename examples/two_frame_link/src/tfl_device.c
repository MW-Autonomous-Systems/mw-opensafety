/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * tfl_device.c: tfl, DEVICE side: receives the CMD (enable, stop flags, device ID, install
 * code) and writes the STS (state, fault, echo). Only built into the device configuration.
 * A flag only adds a stop; enable is never taken from a peeked frame.
 */
#include "tfl_priv.h"

#if !OS_SNMT_WITH_SCM
/* ---- DEVICE: CMD in, STS out ------------------------------------------------ */

/** Check an CMD record. Args: i, f. Returns: TFL_REJ_NONE or the first failing reason. */
static tfl_rej_t cmd_check(uint8_t i, const os_cmd_t *f)
{
    if ((f->flags & OS_CMD_RESERVED) != 0u) {
        return TFL_REJ_FLAGS;
    }
    if (f->device_id != tfl_i_device[i]) {
        return TFL_REJ_DEVICE;
    }
    return f->install_code != tfl_i_install[i] ? TFL_REJ_INSTALL : TFL_REJ_NONE;
}

/** Take only the stop bits of an unsynchronised frame. Args: i. */
static void peek_stop(uint8_t i)
{
    const uint8_t *p = tfl_i_io.rx_peek(tfl_i_io.ctx, i);
    os_cmd_t f;

    tfl_i_lk[i].stop = 0u;
    if (p == NULL) {
        return;
    }
    f.device_id = os_get_u16(p);
    f.flags = p[CMD_OFF_FLAGS];
    f.install_code = os_get_u32(&p[CMD_OFF_INSTALL]);
    if (cmd_check(i, &f) == TFL_REJ_NONE) {
        tfl_i_lk[i].stop = (uint8_t)(f.flags & CMD_STOPS); /* enable is never taken from a peek */
    }
}

/** A good new CMD: take flags, timestamps and echo. Args: l, f, now. */
static void cmd_accept(tfl_link_t *l, const os_cmd_t *f, uint32_t now)
{
    l->acc = tfl_i_sat16(l->acc);
    l->last_ok_us = now;
    l->rej_run = 0u;
    l->echo_seq = f->seq;
    l->flags = (uint8_t)(f->flags & CMD_FLAGS_MASK);
    l->stop = (uint8_t)(f->flags & CMD_STOPS);
    l->cause = (uint8_t)tfl_i_stop_cause(l->stop);
    l->live = 1u;
    l->valid |= TFL_V_OK;
    if ((f->flags & OS_CMD_ENABLE) != 0u) {
        l->last_enable_us = now;
        l->valid |= TFL_V_EN;
    }
}

/** Receive step of link i. Args: i, now. */
void tfl_i_rx_cmd(uint8_t i, uint32_t now)
{
    tfl_link_t *l = &tfl_i_lk[i];
    os_safe_cause_t why = SAFE_NONE;
    os_cmd_t f;
    tfl_rej_t rc;

    if (tfl_i_io.rx_state(tfl_i_io.ctx, i, &why) != RXD_LIVE) {
        tfl_i_link_lost(l, tfl_i_loss_cause(why));
        peek_stop(i);
        return;
    }
    tfl_i_io.cmd_get(tfl_i_io.ctx, i, &f);
    if ((l->valid & TFL_V_SEEN) != 0u && f.seq == l->seen_seq) {
        return; /* nothing new */
    }
    l->seen_seq = f.seq; /* handled, also when refused: it must not count twice */
    l->valid |= TFL_V_SEEN;
    rc = cmd_check(i, &f);
    if (rc == TFL_REJ_NONE) {
        cmd_accept(l, &f, now);
        return;
    }
    l->rej = tfl_i_sat16(l->rej);
    l->rej_cause = (uint8_t)rc;
    l->rej_run = (l->rej_run < U8_MAX) ? (uint8_t)(l->rej_run + 1u) : l->rej_run;
}

void tfl_sc_status(uint8_t state, uint16_t fault)
{
    tfl_link_t *l = &tfl_i_lk[0];
    os_sts_t f;

    if (tfl_i_nl == 0u) {
        return;
    }
    f.state = state;
    f.fault_code = fault;
    f.echo_seq = l->echo_seq;
    if ((l->valid & TFL_V_REC) != 0u && f.state == l->sts_state && f.fault_code == l->sts_fault &&
        f.echo_seq == l->sts_echo) {
        return;
    }
    f.device_id = tfl_i_device[0];
    f.install_code = tfl_i_install[0];
    f.seq = 0u; /* written by os_spdo */
    f.ct_hi = 0u; /* stamped by os_spdo */
    tfl_i_io.sts_set(tfl_i_io.ctx, 0u, &f);
    tfl_i_io.tx_put(tfl_i_io.ctx, 0u);
    l->sts_state = state;
    l->sts_fault = fault;
    l->sts_echo = f.echo_seq;
    l->valid |= TFL_V_REC;
}
#endif

