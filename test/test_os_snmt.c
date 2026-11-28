/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * test_os_snmt.c: unit tests of the SN side of os_snmt: services, state table, lifetime and
 * reset guarding.
 *
 * Frames come from tb_snmt.c (hand built), replies are checked through os_frame_encode.
 */
#include <string.h>

#include "os_test.h"
#include "tb_snmt.h"

OS_SUITE(os_snmt);

#define MS 1000u /* us per ms */

static os_sn_t sn;
static os_frame_t rx, tx;

/** Fresh reset and one SN on parameter set 0. */
static void setup(void)
{
    tb_snmt_reset();
    os_snmt_sn_init(&sn, tb_p(0u));
    memset(&rx, 0, sizeof rx);
    memset(&tx, 0, sizeof tx);
}

/** Check a one byte service response. Args: code DB0. */
static void chk_cmd(uint8_t code)
{
    OS_CHECK(tx.id6 == 0x2Du && tx.le == 1u && tx.db[0] == code);
    OS_CHECK(tx.adr == OS_SNMT_SCM_SADR && tx.tadr == sn.p->sadr && tx.sdn == sn.p->sdn);
    OS_CHECK(tb_roundtrip(&tx) != 0);
}

/** Check an SN_FAIL response. Args: group, code. */
static void chk_fail(uint8_t g, uint8_t c)
{
    OS_CHECK(tx.id6 == 0x2Du && tx.le == 3u && tx.db[0] == 0x07u);
    OS_CHECK(tx.db[1] == g && tx.db[2] == c);
    OS_CHECK(tb_roundtrip(&tx) != 0);
}

OS_TEST(OST_SNMT_01)
{
    setup();
    tb_svc(&rx, tb_p(0u), 1u, 0x08u);
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 5u * MS) == 1);
    chk_cmd(0x01u);
    OS_CHECK(os_snmt_sn_state(&sn) == OS_SN_PREOP);
    OS_CHECK_EQ_U32(sn.lifetime_deadline_us, 0u);
    OS_CHECK_EQ_U32(tb_n_enter, 0u);
}

OS_TEST(OST_SNMT_02)
{
    setup();
    memset(&rx, 0, sizeof rx);
    rx.adr = 0x77u; /* not the own SADR: the SN answers anyway */
    rx.tadr = OS_SNMT_SCM_SADR;
    rx.sdn = 5u;
    rx.id6 = 0x28u;
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 0u) == 1);
    OS_CHECK(tx.id6 == 0x29u && tx.le == 6u && tx.tadr == 0x77u && tx.adr == OS_SNMT_SCM_SADR);
    OS_CHECK_MEM(tx.db, sn.p->udid, 6u);
    OS_CHECK(tb_roundtrip(&tx) != 0);
}

OS_TEST(OST_SNMT_03)
{
    setup();
    tb_assign(&rx, sn.p->udid, sn.p->sadr, sn.p->sdn);
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 0u) == 1);
    OS_CHECK(tx.id6 == 0x2Bu && tx.le == 6u && tx.tadr == sn.p->sadr);
    OS_CHECK_MEM(tx.db, sn.p->udid, 6u);
    OS_CHECK((sn.flags & 0x01u) != 0u);
    OS_CHECK(tb_roundtrip(&tx) != 0);
}

OS_TEST(OST_SNMT_04)
{
    static const uint8_t zero[6];
    setup();
    tb_assign(&rx, sn.p->udid, (uint16_t)(sn.p->sadr + 1u), sn.p->sdn); /* SADR differs */
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 0u) == 1);
    OS_CHECK(tx.id6 == 0x2Bu && tx.tadr == sn.p->sadr);
    OS_CHECK_MEM(tx.db, zero, 6u);
    tb_assign(&rx, sn.p->udid, sn.p->sadr, (uint16_t)(sn.p->sdn + 1u)); /* SDN differs */
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 0u) == 1);
    OS_CHECK_MEM(tx.db, zero, 6u);
    OS_CHECK((sn.flags & 0x01u) == 0u);
}

OS_TEST(OST_SNMT_05)
{
    setup();
    tb_assign(&rx, tb_p(1u)->udid, sn.p->sadr, sn.p->sdn); /* another node's UDID */
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 0u) == 0);
    OS_CHECK_EQ_U32(sn.rx_ignored, 1u);
    rx.le = 5u; /* wrong LE */
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 0u) == 0);
    OS_CHECK_EQ_U32(sn.rx_ignored, 2u);
}

OS_TEST(OST_SNMT_06)
{
    static const uint8_t zero[6];
    setup();
    tb_udid_scm(&rx, sn.p, sn.p->scm_udid);
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 0u) == 1);
    OS_CHECK(tx.id6 == 0x2Du && tx.le == 7u && tx.db[0] == 0x0Fu);
    OS_CHECK_MEM(&tx.db[1], sn.p->scm_udid, 6u);
    OS_CHECK((sn.flags & 0x02u) != 0u);
    OS_CHECK(tb_roundtrip(&tx) != 0);
    setup();
    tb_udid_scm(&rx, sn.p, tb_p(1u)->udid); /* differs */
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 0u) == 1);
    OS_CHECK(tx.db[0] == 0x0Fu);
    OS_CHECK_MEM(&tx.db[1], zero, 6u);
    OS_CHECK((sn.flags & 0x02u) == 0u);
}

OS_TEST(OST_SNMT_07)
{
    os_snmt_params_t *p;
    setup();
    p = tb_p(0u);
    tb_svc(&rx, p, 5u, 0x0Au); /* node with one Tx SPDO: tx2 = 0 / 0 */
    os_put_u16(&rx.db[1], 0x0123u);
    os_put_u16(&rx.db[3], 2u);
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 0u) == 1);
    OS_CHECK(tx.id6 == 0x2Du && tx.le == 5u && tx.db[0] == 0x05u);
    OS_CHECK(os_get_u16(&tx.db[1]) == 0u && os_get_u16(&tx.db[3]) == 0u);
    OS_CHECK(tb_roundtrip(&tx) != 0);
    p->tx2_sadr = 0x0123u; /* node with two Tx SPDO */
    p->tx2_spdo_no = 2u;
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 0u) == 1); /* equal: echo */
    OS_CHECK(os_get_u16(&tx.db[1]) == 0x0123u && os_get_u16(&tx.db[3]) == 2u);
    os_put_u16(&rx.db[1], 0x0200u); /* differs: the current values */
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 0u) == 1);
    OS_CHECK(os_get_u16(&tx.db[1]) == 0x0123u && os_get_u16(&tx.db[3]) == 2u);
    os_put_u16(&rx.db[1], 0x0123u);
    os_put_u16(&rx.db[3], 3u); /* number differs */
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 0u) == 1);
    OS_CHECK(os_get_u16(&tx.db[3]) == 2u);
}

OS_TEST(OST_SNMT_08)
{
    setup();
    tb_setop(&rx, sn.p, sn.p->param_ts); /* before Assign_SADR */
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 0u) == 1);
    chk_fail(4u, 1u);
    OS_CHECK(os_snmt_sn_state(&sn) == OS_SN_PREOP);
    OS_CHECK((sn.flags & 0x04u) != 0u && sn.fail_group == 4u && sn.fail_code == 1u);
    OS_CHECK_EQ_U32(tb_n_gate, 0u);
}

/** Assign the SADR and the SCM UDID so only the later checks of set_to_OP remain. */
static void assigned(void)
{
    os_frame_t a;
    os_frame_t r;
    tb_assign(&a, sn.p->udid, sn.p->sadr, sn.p->sdn);
    (void)os_snmt_sn_rx(&sn, &a, &r, 0u);
    tb_udid_scm(&a, sn.p, sn.p->scm_udid);
    (void)os_snmt_sn_rx(&sn, &a, &r, 0u);
}

OS_TEST(OST_SNMT_09)
{
    setup();
    assigned();
    tb_setop(&rx, sn.p, sn.p->param_ts + 1u);
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 0u) == 1);
    chk_fail(2u, 0u);
    OS_CHECK(os_snmt_sn_state(&sn) == OS_SN_PREOP && tb_n_enter == 0u && tb_n_gate == 0u);
}

OS_TEST(OST_SNMT_10)
{
    setup();
    tb_p(0u)->param_ok = 0u;
    assigned();
    tb_setop(&rx, sn.p, sn.p->param_ts);
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 0u) == 1);
    chk_fail(2u, 0u);
    OS_CHECK(os_snmt_sn_state(&sn) == OS_SN_PREOP);
}

OS_TEST(OST_SNMT_11)
{
    setup();
    assigned();
    tb_busy_left = 1u;
    tb_setop(&rx, sn.p, sn.p->param_ts);
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 0u) == 1);
    chk_cmd(0x09u);
    OS_CHECK(os_snmt_sn_state(&sn) == OS_SN_PREOP && tb_n_enter == 0u);
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 0u) == 1);
    chk_cmd(0x03u);
    OS_CHECK(os_snmt_sn_state(&sn) == OS_SN_OP && tb_n_enter == 1u);
    OS_CHECK_EQ_U32(sn.lifetime_deadline_us, TB_GT_US * TB_LTF);
}

OS_TEST(OST_SNMT_12)
{
    setup();
    assigned();
    tb_gate_mode = OS_GATE_FAIL;
    tb_gate_g = 1u;
    tb_gate_c = 1u;
    tb_setop(&rx, sn.p, sn.p->param_ts);
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 0u) == 1);
    chk_fail(1u, 1u);
    OS_CHECK(os_snmt_sn_state(&sn) == OS_SN_PREOP && tb_n_enter == 0u && tb_n_leave == 0u);
}

OS_TEST(OST_SNMT_13)
{
    uint32_t t;
    uint32_t answered = 0u;
    setup();
    OS_CHECK(tb_to_op(&sn, 0u) != 0);
    for (t = 10u * MS; t <= 5000u * MS; t += 10u * MS) {
        OS_CHECK(os_snmt_sn_tick(&sn, t, &tx) == 0);
        if (t % TB_GT_US == 0u) {
            tb_svc(&rx, sn.p, 1u, 0x08u);
            OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, t) == 1);
            answered += (tx.db[0] == 0x03u) ? 1u : 0u;
        }
    }
    OS_CHECK_EQ_U32(answered, 25u);
    OS_CHECK(os_snmt_sn_state(&sn) == OS_SN_OP && tb_n_leave == 0u);
}

OS_TEST(OST_SNMT_14)
{
    setup();
    OS_CHECK(tb_to_op(&sn, 0u) != 0);
    OS_CHECK(os_snmt_sn_tick(&sn, 1199u * MS, &tx) == 0);
    OS_CHECK(os_snmt_sn_state(&sn) == OS_SN_OP);
    OS_CHECK(os_snmt_sn_tick(&sn, 1201u * MS, &tx) == 0);
    OS_CHECK(os_snmt_sn_state(&sn) == OS_SN_PREOP);
    OS_CHECK_EQ_U32(tb_n_leave, 1u);
    OS_CHECK(sn.fail_group == 4u && sn.fail_code == 3u); /* guard lost, local only */
    OS_CHECK(os_snmt_sn_tick(&sn, 1202u * MS, &tx) == 1); /* reset guarding resumes */
    OS_CHECK_EQ_U32(tb_n_leave, 1u);
}

OS_TEST(OST_SNMT_15)
{
    setup();
    OS_CHECK(tb_to_op(&sn, 0u) != 0);
    tb_svc(&rx, sn.p, 1u, 0x08u);
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 1100u * MS) == 1);
    OS_CHECK_EQ_U32(sn.lifetime_deadline_us, 2300u * MS);
    (void)os_snmt_sn_tick(&sn, 2299u * MS, &tx);
    OS_CHECK(os_snmt_sn_state(&sn) == OS_SN_OP);
    (void)os_snmt_sn_tick(&sn, 2301u * MS, &tx);
    OS_CHECK(os_snmt_sn_state(&sn) == OS_SN_PREOP);
}

OS_TEST(OST_SNMT_16)
{
    setup();
    OS_CHECK(tb_to_op(&sn, 0u) != 0);
    tb_svc(&rx, sn.p, 1u, 0x00u);
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 10u * MS) == 1);
    chk_cmd(0x01u);
    OS_CHECK(os_snmt_sn_state(&sn) == OS_SN_PREOP && tb_n_leave == 1u);
    OS_CHECK((sn.flags & 0x03u) == 0u);
    tb_assign(&rx, sn.p->udid, sn.p->sadr, sn.p->sdn); /* assigned again, then set_to_PRE_OP */
    (void)os_snmt_sn_rx(&sn, &rx, &tx, 20u * MS);
    tb_svc(&rx, sn.p, 1u, 0x00u);
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 30u * MS) == 1);
    chk_cmd(0x01u);
    OS_CHECK((sn.flags & 0x01u) != 0u && tb_n_leave == 1u); /* PRE-OP: no flag change */
}
