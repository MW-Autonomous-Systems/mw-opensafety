/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * tb_snmt.c: helpers of the os_snmt and os_scm tests, see tb_snmt.h. Also holds the WEAK
 * default integrator callbacks so a suite links without tfl.c (tfl.c defines the real,
 * strong ones; the tests route around both through os_snmt_test_cb).
 */
#include "tb_snmt.h"

#include <string.h>

uint32_t tb_n_enter, tb_n_leave, tb_n_gate;
os_gate_t tb_gate_mode;
uint8_t tb_gate_g, tb_gate_c;
uint32_t tb_busy_left;

static os_snmt_params_t params[TB_NP];

__attribute__((weak)) void os_snmt_cb_enter_op(os_sn_t *sn) { (void)sn; }
__attribute__((weak)) void os_snmt_cb_leave_op(os_sn_t *sn) { (void)sn; }
__attribute__((weak)) os_gate_t os_snmt_cb_op_gate(os_sn_t *sn, uint8_t *group, uint8_t *code)
{
    (void)sn;
    (void)group;
    (void)code;
    return OS_GATE_OK;
}

static void d_enter(os_sn_t *sn)
{
    (void)sn;
    tb_n_enter++;
}

static void d_leave(os_sn_t *sn)
{
    (void)sn;
    tb_n_leave++;
}

static os_gate_t d_gate(os_sn_t *sn, uint8_t *group, uint8_t *code)
{
    (void)sn;
    tb_n_gate++;
    *group = tb_gate_g;
    *code = tb_gate_c;
    if (tb_busy_left > 0u) {
        tb_busy_left--;
        return OS_GATE_BUSY;
    }
    return tb_gate_mode;
}

void tb_snmt_reset(void)
{
    uint8_t i;
    uint8_t k;
    os_frame_init();
    tb_n_enter = 0u;
    tb_n_leave = 0u;
    tb_n_gate = 0u;
    tb_gate_mode = OS_GATE_OK;
    tb_gate_g = 0u;
    tb_gate_c = 0u;
    tb_busy_left = 0u;
    os_snmt_test_cb.enter = d_enter;
    os_snmt_test_cb.leave = d_leave;
    os_snmt_test_cb.gate = d_gate;
    for (i = 0u; i < TB_NP; i++) {
        os_snmt_params_t *p = &params[i];
        memset(p, 0, sizeof *p);
        for (k = 0u; k < 6u; k++) {
            p->udid[k] = (uint8_t)(0x10u * (i + 1u) + k);
            p->scm_udid[k] = tb_ctx()->scm_udid[k];
        }
        p->sadr = (uint16_t)(10u + i);
        p->scm_sadr = OS_SNMT_SCM_SADR;
        p->sdn = tb_ctx()->sdn_expect;
        p->guard_time_us = TB_GT_US;
        p->reset_refresh_us = TB_REFRESH_US;
        p->param_ts = TB_TS;
        p->life_factor = TB_LTF;
        p->reset_max_retries = 255u;
        p->param_ok = 1u;
    }
}

os_snmt_params_t *tb_p(uint8_t i) { return &params[i]; }

void tb_svc(os_frame_t *f, const os_snmt_params_t *p, uint8_t le, uint8_t db0)
{
    memset(f, 0, sizeof *f);
    f->adr = p->sadr;
    f->tadr = OS_SNMT_SCM_SADR;
    f->sdn = p->sdn;
    f->id6 = 0x2Cu;
    f->le = le;
    f->db[0] = db0;
}

void tb_assign(os_frame_t *f, const uint8_t *u, uint16_t adr, uint16_t sdn)
{
    memset(f, 0, sizeof *f);
    f->adr = adr;
    f->tadr = OS_SNMT_SCM_SADR;
    f->sdn = sdn;
    f->id6 = 0x2Au;
    f->le = 6u;
    memcpy(f->db, u, 6u);
}

void tb_setop(os_frame_t *f, const os_snmt_params_t *p, uint32_t ts)
{
    tb_svc(f, p, 5u, 0x02u);
    os_put_u32(&f->db[1], ts);
}

void tb_udid_scm(os_frame_t *f, const os_snmt_params_t *p, const uint8_t *u)
{
    tb_svc(f, p, 7u, 0x0Eu);
    memcpy(&f->db[1], u, 6u);
}

int tb_to_op(os_sn_t *sn, uint32_t now)
{
    const os_snmt_params_t *p = sn->p;
    os_frame_t rx;
    os_frame_t tx;
    tb_assign(&rx, p->udid, p->sadr, p->sdn);
    (void)os_snmt_sn_rx(sn, &rx, &tx, now);
    tb_udid_scm(&rx, p, p->scm_udid);
    (void)os_snmt_sn_rx(sn, &rx, &tx, now);
    tb_setop(&rx, p, p->param_ts);
    (void)os_snmt_sn_rx(sn, &rx, &tx, now);
    return os_snmt_sn_state(sn) == OS_SN_OP;
}

int tb_roundtrip(const os_frame_t *tx)
{
    uint8_t buf[TB_MAX];
    os_frame_ctx_t c = *tb_ctx();
    os_frame_t back;
    uint16_t n;
    c.sdn_expect = tx->sdn;
    n = os_frame_encode(tx, &c, buf, sizeof buf);
    if (n == 0u || os_frame_decode(buf, n, &c, &back) != OS_REJ_NONE) {
        return 0;
    }
    return back.adr == tx->adr && back.tadr == tx->tadr && back.sdn == tx->sdn &&
           back.id6 == tx->id6 && back.le == tx->le && back.ct == 0u && back.tr == 0u &&
           memcmp(back.db, tx->db, tx->le) == 0;
}

int tb_bytes(const os_frame_t *tx)
{
    uint8_t a[TB_MAX];
    uint8_t b[TB_MAX];
    os_frame_ctx_t c = *tb_ctx();
    tb_t t;
    uint16_t na;
    uint16_t nb;
    c.sdn_expect = tx->sdn;
    na = os_frame_encode(tx, &c, a, sizeof a);
    memset(&t, 0, sizeof t);
    t.adr = tx->adr;
    t.sdn = tx->sdn;
    t.tadr = tx->tadr;
    t.id6 = tx->id6;
    t.n = tx->le;
    t.db = tx->db;
    t.udid = c.scm_udid;
    nb = tb_build(&t, b);
    return na != 0u && na == nb && memcmp(a, b, na) == 0;
}
