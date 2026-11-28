/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * tb_tfl.c: fake tfl_io_t table and bench helpers of the tfl suites (see tb_tfl.h).
 */
#include "tb_tfl.h"

#include <string.h>

tba_link_t tba[TFL_LINKS];
uint32_t tba_now;

static void f_ident(void *c, uint8_t i, os_sod_ident_t *o)
{
    (void)c;
    *o = tba[i].id;
}

static os_rx_data_t f_state(void *c, uint8_t i, os_safe_cause_t *why)
{
    (void)c;
    *why = tba[i].why;
    return tba[i].st;
}

static const uint8_t *f_peek(void *c, uint8_t i)
{
    (void)c;
    return tba[i].peek_on != 0u ? tba[i].peek : NULL;
}

static void f_cmd_get(void *c, uint8_t i, os_cmd_t *o)
{
    (void)c;
    *o = tba[i].cmd;
}

static void f_cmd_set(void *c, uint8_t i, const os_cmd_t *v)
{
    (void)c;
    tba[i].last_cmd = *v;
    tba[i].cmd_sets++;
}

static void f_sts_get(void *c, uint8_t i, os_sts_t *o)
{
    (void)c;
    *o = tba[i].sts;
}

static void f_sts_set(void *c, uint8_t i, const os_sts_t *v)
{
    (void)c;
    tba[i].last_sts = *v;
    tba[i].sts_sets++;
}

static void f_tx_put(void *c, uint8_t i)
{
    (void)c;
    tba[i].puts++;
}

static uint8_t f_tx_seq(void *c, uint8_t i)
{
    (void)c;
    return tba[i].txseq;
}

static uint8_t f_scm_op(void *c, uint8_t i)
{
    (void)c;
    return tba[i].scm_op;
}

void tba_reset(void)
{
    static const tfl_io_t io = {NULL, f_ident, f_state, f_peek, f_cmd_get, f_cmd_set,
                                   f_sts_get, f_sts_set, f_tx_put, f_tx_seq, f_scm_op};
    uint8_t i;

    (void)memset(tba, 0, sizeof tba);
    for (i = 0u; i < TFL_LINKS; i++) {
        tba[i].id.device_id = (uint16_t)(TBA_DEVICE + i);
        tba[i].id.install_code = TBA_INSTALL;
        tba[i].scm_op = 1u;
    }
    tba_now = 1000u;
    tfl_bind(&io);
}

void tba_boot(uint8_t n)
{
    tba_reset();
    (void)tfl_init(n, tba_now);
}

void tba_tick(uint32_t ms)
{
    tba_now += ms * OS_US_PER_MS;
    tfl_tick(tba_now);
}

void tba_cmd(uint8_t i, uint8_t seq, uint8_t flags)
{
    tba[i].st = RXD_LIVE;
    tba[i].cmd.device_id = (uint16_t)(TBA_DEVICE + i);
    tba[i].cmd.install_code = TBA_INSTALL;
    tba[i].cmd.flags = flags;
    tba[i].cmd.seq = seq;
    tba_tick(1u);
}

void tba_sts(uint8_t i, uint8_t seq, uint8_t echo, uint8_t state)
{
    tba[i].st = RXD_LIVE;
    tba[i].sts.device_id = (uint16_t)(TBA_DEVICE + i);
    tba[i].sts.install_code = TBA_INSTALL;
    tba[i].sts.state = state;
    tba[i].sts.echo_seq = echo;
    tba[i].sts.seq = seq;
    tba_tick(1u);
}
