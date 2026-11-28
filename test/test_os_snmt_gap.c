/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * test_os_snmt_gap.c: gap tests of the SN side of os_snmt that bring the file to full statement
 * and branch coverage: real (weak) callback path, saturations, wrong LE and wrong addressing for
 * every service, set_to_OP while OPERATIONAL (OST-SNMT-38 to 47).
 */
#include <string.h>

#include "os_test.h"
#include "tb_snmt.h"

OS_SUITE(os_snmt_gap);

#define MS 1000u

static os_sn_t sn;
static os_frame_t rx, tx;

static void setup(void)
{
    tb_snmt_reset();
    os_snmt_sn_init(&sn, tb_p(0u));
    memset(&rx, 0, sizeof rx);
    memset(&tx, 0, sizeof tx);
}

OS_TEST(OST_SNMT_38)
{
    setup();
    os_snmt_test_cb.enter = NULL; /* the integrator callbacks (weak defaults in tb_snmt.c) */
    os_snmt_test_cb.leave = NULL;
    os_snmt_test_cb.gate = NULL;
    OS_CHECK(tb_to_op(&sn, 0u) != 0);
    tb_svc(&rx, sn.p, 1u, 0x00u);
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 1u) == 1);
    OS_CHECK(os_snmt_sn_state(&sn) == OS_SN_PREOP);
    OS_CHECK_EQ_U32(tb_n_enter + tb_n_leave + tb_n_gate, 0u); /* the doubles were bypassed */
}

OS_TEST(OST_SNMT_39)
{
    os_snmt_params_t *p;
    setup();
    p = tb_p(0u);
    p->guard_time_us = 0x7FFFFFFFu; /* saturated: product above 2^31 - 1 */
    p->life_factor = 255u;
    OS_CHECK(tb_to_op(&sn, 1000u) != 0);
    OS_CHECK_EQ_U32(sn.lifetime_deadline_us, 1000u + 0x7FFFFFFFu);
    setup();
    p = tb_p(0u);
    p->guard_time_us = 0u; /* lifetime 0 is a parameter fault */
    tb_assign(&rx, sn.p->udid, sn.p->sadr, sn.p->sdn);
    (void)os_snmt_sn_rx(&sn, &rx, &tx, 0u);
    tb_udid_scm(&rx, sn.p, sn.p->scm_udid);
    (void)os_snmt_sn_rx(&sn, &rx, &tx, 0u);
    tb_setop(&rx, sn.p, sn.p->param_ts);
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 0u) == 1 && os_snmt_sn_state(&sn) == OS_SN_PREOP);
    OS_CHECK(tx.db[0] == 0x07u && tx.db[1] == 2u && tx.db[2] == 0u);
}

OS_TEST(OST_SNMT_40)
{
    uint32_t i;
    uint32_t sent = 0u;
    setup();
    for (i = 0u; i < 300u; i++) { /* endless: the retry count saturates, never wraps to 0 */
        sent += (uint32_t)os_snmt_sn_tick(&sn, i * TB_REFRESH_US, &tx);
    }
    OS_CHECK_EQ_U32(sent, 300u);
    OS_CHECK_EQ_U32(sn.retries, 255u);
    OS_CHECK(os_snmt_sn_tick(&sn, 299u * TB_REFRESH_US + 1u, &tx) == 0);
}

OS_TEST(OST_SNMT_41)
{
    uint32_t i;
    setup();
    tb_svc(&rx, sn.p, 1u, 0x04u);
    for (i = 0u; i < 65540u; i++) {
        (void)os_snmt_sn_rx(&sn, &rx, &tx, 0u);
    }
    OS_CHECK_EQ_U32(sn.rx_ignored, 0xFFFFu);
}

OS_TEST(OST_SNMT_42)
{
    setup();
    OS_CHECK(tb_to_op(&sn, 0u) != 0);
    tb_setop(&rx, sn.p, sn.p->param_ts); /* in OP, checks pass: deadline reloaded, no enter */
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 500u * MS) == 1 && tx.db[0] == 0x03u);
    OS_CHECK_EQ_U32(sn.lifetime_deadline_us, 500u * MS + TB_GT_US * TB_LTF);
    OS_CHECK(tb_n_enter == 1u && os_snmt_sn_state(&sn) == OS_SN_OP);
    tb_busy_left = 1u; /* busy in OP: nothing changes */
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 600u * MS) == 1 && tx.db[0] == 0x09u);
    OS_CHECK_EQ_U32(sn.lifetime_deadline_us, 500u * MS + TB_GT_US * TB_LTF);
    tb_gate_mode = OS_GATE_FAIL; /* the gate fails in OP: FAIL and PRE-OP */
    tb_gate_g = 1u;
    tb_gate_c = 2u;
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 700u * MS) == 1 && tx.db[0] == 0x07u);
    OS_CHECK(os_snmt_sn_state(&sn) == OS_SN_PREOP && tb_n_leave == 1u);
}

OS_TEST(OST_SNMT_43)
{
    setup();
    OS_CHECK(tb_to_op(&sn, 0u) != 0);
    tb_svc(&rx, sn.p, 1u, 0x08u);
    rx.tadr = 9u; /* a guard from a node that is not the SCM */
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 100u * MS) == 0);
    OS_CHECK_EQ_U32(sn.rx_ignored, 1u);
    OS_CHECK_EQ_U32(sn.lifetime_deadline_us, TB_GT_US * TB_LTF);
}

OS_TEST(OST_SNMT_44)
{
    setup();
    tb_svc(&rx, sn.p, 0u, 0x08u); /* LE 0 */
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 0u) == 0);
    tb_svc(&rx, sn.p, 1u, 0x08u);
    rx.adr = (uint16_t)(sn.p->sadr + 1u); /* addressed to another SN */
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 0u) == 0);
    OS_CHECK_EQ_U32(sn.rx_ignored, 2u);
}

OS_TEST(OST_SNMT_45)
{
    static const struct {
        uint8_t cmd, le;
    } bad[] = {{0x00u, 2u}, {0x02u, 4u}, {0x08u, 2u}, {0x0Au, 4u},
               {0x0Eu, 6u}, {0x0Cu, 2u}};
    uint32_t i;
    setup();
    for (i = 0u; i < sizeof bad / sizeof bad[0]; i++) {
        tb_svc(&rx, sn.p, bad[i].le, bad[i].cmd);
        OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 0u) == 0);
    }
    rx.id6 = 0x28u; /* Request_UDID carries no payload */
    rx.le = 1u;
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 0u) == 0);
    OS_CHECK_EQ_U32(sn.rx_ignored, 7u);
}

OS_TEST(OST_SNMT_46)
{
    setup();
    tb_assign(&rx, sn.p->udid, sn.p->sadr, sn.p->sdn);
    (void)os_snmt_sn_rx(&sn, &rx, &tx, 0u);
    tb_setop(&rx, sn.p, sn.p->param_ts);
    (void)os_snmt_sn_rx(&sn, &rx, &tx, 0u); /* FAIL 4/1 */
    tb_svc(&rx, sn.p, 3u, 0x0Cu);
    rx.db[1] = 7u; /* group differs, code equals */
    rx.db[2] = 1u;
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 0u) == 0 && (sn.flags & 0x04u) != 0u);
}

OS_TEST(OST_SNMT_47)
{
    setup();
    os_snmt_sn_force_preop(&sn, 2u, 1u); /* from PRE-OP the schedule re-arms */
    OS_CHECK(os_snmt_sn_tick(&sn, 0u, &tx) == 1);
    OS_CHECK(os_snmt_sn_tick(&sn, 1u, &tx) == 0 && sn.pend_kind == 0u);
    OS_CHECK(sn.p->reset_max_retries == 255u);
}
