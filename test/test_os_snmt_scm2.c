/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * test_os_snmt_scm2.c: gap tests of the minimal SCM (CONTROLLER only): additional SADR step, UDID
 * refusal, timeouts in every wait step, initialisation limits and the filtering of wrong-step,
 * wrong-length and wrong-address responses (OST-SNMT-50 to 54). CONTROLLER only.
 */
#include <string.h>

#include "../src/os_snmt_priv.h"
#include "os_test.h"
#include "tb_scm.h"

OS_SUITE(os_snmt_scm2);

#if OS_SNMT_WITH_SCM

/** Number of records (of at most 14) whose status is OP. */
static uint32_t n_op_all(void)
{
    uint8_t i;
    uint32_t c = 0u;
    for (i = 0u; i < OS_SCM_REC_MAX; i++) {
        c += (os_scm_status(i) == SCM_ST_OP) ? 1u : 0u;
    }
    return c;
}

/** Give remote record 0 and its SN an additional SADR pair, then re-run os_scm_init. */
static void with_tx2(uint16_t sadr, uint16_t no_cfg)
{
    tb_p(0u)->tx2_sadr = 0x33u;
    tb_p(0u)->tx2_spdo_no = 2u;
    ts_cfg.remote[0].tx2_sadr = sadr;
    ts_cfg.remote[0].tx2_spdo_no = no_cfg;
    os_scm_init(ts_rec, 1u, &ts_cfg);
}

OS_TEST_CONTROLLER(OST_SNMT_50)
{
    ts_setup(1u, 0u);
    with_tx2(0x33u, 2u);
    ts_run(0u, 100u);
    OS_CHECK(os_scm_status(0u) == SCM_ST_OP && ts_count(0u, 0x0Au) == 1u);
    OS_CHECK(ts_time(0u, 0x0Eu, 0u) <= ts_time(0u, 0x0Au, 0u));
    OS_CHECK(ts_time(0u, 0x0Au, 0u) <= ts_time(0u, 0x02u, 0u));
    ts_setup(1u, 0u);
    with_tx2(0x33u, 3u); /* the SN answers its own number: mismatch */
    ts_run(0u, 100u);
    OS_CHECK(os_scm_status(0u) == SCM_ST_FAIL && ts_rec[0].fail_code == 1u);
    ts_setup(1u, 0u);
    with_tx2(0x34u, 2u); /* the SADR differs */
    ts_run(0u, 100u);
    OS_CHECK(os_scm_status(0u) == SCM_ST_FAIL && ts_count(0u, 0x02u) == 0u);
}

OS_TEST_CONTROLLER(OST_SNMT_51)
{
    ts_setup(1u, 0u);
    ts_cfg.scm_udid[0] ^= 0x01u; /* the SN holds another SCM UDID: it answers all zero */
    os_scm_init(ts_rec, 1u, &ts_cfg);
    ts_run(0u, 100u);
    OS_CHECK(os_scm_status(0u) == SCM_ST_FAIL);
    OS_CHECK(ts_rec[0].fail_group == 4u && ts_rec[0].fail_code == 2u);
    OS_CHECK_EQ_U32(ts_count(0u, 0x02u), 0u);
}

static uint8_t kill_cmd;

/** Make a service response unrecognisable (reserved ID 101110b): the SCM never sees it. */
static void mut_kill(os_frame_t *r)
{
    if (r->id6 == 0x2Du && r->db[0] == kill_cmd) {
        r->id6 = 0x2Eu;
    }
}

OS_TEST_CONTROLLER(OST_SNMT_52)
{
    static const uint8_t kill[3] = {0x0Fu, 0x05u, 0x03u};
    static const uint8_t req[3] = {0x0Eu, 0x0Au, 0x02u};
    uint8_t i;
    for (i = 0u; i < 3u; i++) { /* UDID_SCM, additional SADR, set_to_OP: R + 1 = 3 sends */
        ts_setup(1u, 0u);
        with_tx2(0x33u, 2u);
        kill_cmd = kill[i];
        ts_mutate = mut_kill;
        ts_run(0u, 800u);
        OS_CHECK_EQ_U32(ts_count(0u, req[i]), 3u);
        OS_CHECK(os_scm_status(0u) == SCM_ST_MISSING);
    }
}

OS_TEST_CONTROLLER(OST_SNMT_53)
{
    ts_setup(7u, 7u);
    os_scm_init(ts_rec, 3u, &ts_cfg); /* room for 3 of 14 records */
    OS_CHECK(os_scm_status(2u) == SCM_ST_MISSING && os_scm_status(3u) == SCM_ST_MISSING);
    ts_cfg.n_remote = 9u; /* more than OS_SCM_REMOTE_MAX: clamped to 7 */
    ts_cfg.local[2] = NULL; /* a gap in the local list: 13 records */
    os_scm_init(ts_rec, OS_SCM_REC_MAX, &ts_cfg);
    ts_run(0u, 100u);
    OS_CHECK_EQ_U32(n_op_all(), 13u);
    ts_setup(0u, 0u);
    os_scm_init(ts_rec, 0u, &ts_cfg); /* no record at all */
    ts_run(0u, 10u);
    OS_CHECK(os_scm_status(0u) == SCM_ST_MISSING);
    ts_setup(1u, 1u); /* SDN and SCM UDID of the remote record from the local SN */
    ts_cfg.sdn = 0u;
    memset(ts_cfg.scm_udid, 0, 6u);
    os_scm_init(ts_rec, 2u, &ts_cfg);
    ts_run(0u, 100u);
    OS_CHECK(os_scm_status(0u) == SCM_ST_OP && os_scm_status(1u) == SCM_ST_OP);
    ts_setup(1u, 0u); /* neither a cfg value nor a local SN: both stay 0, nothing is sent */
    ts_cfg.sdn = 0u;
    memset(ts_cfg.scm_udid, 0, 6u);
    os_scm_init(ts_rec, 1u, &ts_cfg);
    OS_CHECK(os_scm_status(0u) == SCM_ST_MISSING);
}
/** Feed one hand built response on connection conn. */
static void feed(uint8_t id6, uint8_t le, uint8_t db0, uint16_t t, uint8_t conn)
{
    os_frame_t f;
    os_frame_t d;
    memset(&f, 0, sizeof f);
    f.id6 = id6;
    f.le = le;
    f.adr = OS_SNMT_SCM_SADR;
    f.tadr = t;
    f.sdn = tb_ctx()->sdn_expect;
    f.db[0] = db0;
    (void)os_scm_rx_conn(&f, conn, &d, 0u);
}

/** Every response kind with its right length, at a record that waits for none of them. */
static void feed_all(uint16_t t)
{
    feed(0x2Bu, 6u, 0u, t, 0u);
    feed(0x2Du, 7u, 0x0Fu, t, 0u);
    feed(0x2Du, 5u, 0x05u, t, 0u);
    feed(0x2Du, 3u, 0x07u, t, 0u);
    feed(0x2Du, 1u, 0x03u, t, 0u);
    feed(0x2Du, 1u, 0x01u, t, 0u);
    feed(0x2Du, 1u, 0x09u, t, 0u);
}

OS_TEST_CONTROLLER(OST_SNMT_54)
{
    uint16_t t;
    ts_setup(1u, 0u);
    t = tb_p(0u)->sadr;
    ts_run(0u, 100u); /* OP, idle between guards */
    OS_CHECK(ts_rec[0].step == ST_GUARD_IDLE);
    feed_all(t); /* none of them is expected in this step */
    OS_CHECK(ts_rec[0].step == ST_GUARD_IDLE && os_scm_status(0u) == SCM_ST_OP);
    feed(0x2Du, 0u, 0u, t, 0u); /* a service response without DB0 */
    feed(0x2Du, 1u, 0x03u, 99u, OS_SCM_CONN_ANY); /* TADR of no record */
    OS_CHECK(ts_rec[0].step == ST_GUARD_IDLE);
    ts_setup(1u, 0u);
    ts_mute = 1u; /* waiting for SADR_assigned */
    ts_run(0u, 10u);
    OS_CHECK(ts_rec[0].step == ST_SADR_WAIT);
    feed(0x2Bu, 5u, 0u, t, 0u); /* wrong LE */
    feed(0x2Fu, 0u, 0u, 1u, 0u); /* reset guarding in a chain step changes nothing */
    OS_CHECK(ts_rec[0].step == ST_SADR_WAIT);
}

OS_TEST_CONTROLLER(OST_SNMT_55)
{
    static const uint8_t kill[3] = {0x0Fu, 0x05u, 0x03u};
    static const uint8_t wait[3] = {ST_UDID_WAIT, ST_ADD_WAIT, ST_OP_WAIT};
    static const uint8_t bad_le[3] = {6u, 4u, 2u};
    static const uint8_t bad_cmd[3] = {0x0Fu, 0x05u, 0x07u}; /* right DB0, wrong LE */
    uint8_t i;
    for (i = 0u; i < 3u; i++) {
        ts_setup(1u, 0u);
        with_tx2(0x33u, 2u);
        kill_cmd = kill[i];
        ts_mutate = mut_kill;
        ts_run(0u, 50u);
        OS_CHECK(ts_rec[0].step == wait[i]);
        feed(0x2Du, bad_le[i], bad_cmd[i], tb_p(0u)->sadr, 0u);
        OS_CHECK(ts_rec[0].step == wait[i]);
        feed(0x2Du, 1u, 0x01u, tb_p(0u)->sadr, 0u); /* PRE-OP status: only a guard reply */
        OS_CHECK(ts_rec[0].step == wait[i]);
    }
}

OS_TEST_CONTROLLER(OST_SNMT_56)
{
    ts_setup(0u, 1u);
    ts_lsn[0].state = (uint8_t)OS_SN_INIT; /* the local SN handles nothing: no response */
    ts_run(0u, 800u);
    OS_CHECK(os_scm_status(0u) == SCM_ST_MISSING);
}
#endif
