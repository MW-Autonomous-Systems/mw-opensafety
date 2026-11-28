/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * test_os_snmt_scm.c: tests of the minimal SCM (CONTROLLER only): chain order, guard loss and
 * retry,
 * PRE-OP reply, reset guarding, busy, FAIL, stagger, UDID checks and the restart sweep
 * (OST-SNMT-27 to 35). The DEVICE build has no SCM, so every
 * test here is registered for CONTROLLER only (OS_TEST_CONTROLLER) and the file body is CONTROLLER
 * only.
 */
#include <string.h>

#include "os_test.h"
#include "tb_scm.h"

OS_SUITE(os_snmt_scm);

#if OS_SNMT_WITH_SCM

#define NOT_SENT 0xFFFFFFFFu

/** Count of nodes whose status is OP. Args: n records. */
static uint32_t n_op(uint8_t n)
{
    uint8_t i;
    uint32_t c = 0u;
    for (i = 0u; i < n; i++) {
        c += (os_scm_status(i) == SCM_ST_OP) ? 1u : 0u;
    }
    return c;
}

OS_TEST_CONTROLLER(OST_SNMT_27)
{
    uint8_t i;
    ts_setup(7u, 7u); /* 14 records: the worst case of the CONTROLLER */
    ts_run(0u, 2000u);
    OS_CHECK_EQ_U32(n_op(14u), 14u);
    for (i = 0u; i < 7u; i++) {
        OS_CHECK(os_snmt_sn_state(&ts_rsn[i]) == OS_SN_OP);
        OS_CHECK(os_snmt_sn_state(&ts_lsn[i]) == OS_SN_OP);
        /* order: Assign_SADR, assign_UDID_SCM, set_to_OP (tx2 is 0: no additional SADR) */
        OS_CHECK(ts_time(i, 0x2Au, 0u) <= ts_time(i, 0x0Eu, 0u));
        OS_CHECK(ts_time(i, 0x0Eu, 0u) <= ts_time(i, 0x02u, 0u));
        OS_CHECK_EQ_U32(ts_count(i, 0x0Au), 0u);
        OS_CHECK_EQ_U32(ts_count(i, 0x2Au), 1u);
    }
    OS_CHECK(tb_n_enter == 14u && tb_n_leave == 0u);
}

OS_TEST_CONTROLLER(OST_SNMT_28)
{
    uint32_t lost;
    /* One record, no stagger: OP at 0 ms, guards at 1, 201, 401 ms (GT 200 ms, T_r 250 ms). */
    for (lost = 1u; lost <= 3u; lost++) {
        ts_setup(1u, 0u);
        ts_run(0u, 100u);
        OS_CHECK(os_scm_status(0u) == SCM_ST_OP);
        ts_drop = lost; /* the guard at 201 ms and its resends lose their responses */
        ts_run(100u, 960u);
        OS_CHECK_EQ_U32(ts_time(0u, 0x08u, 1u), 201u * TS_MS);
        OS_CHECK_EQ_U32(ts_time(0u, 0x08u, 2u), 451u * TS_MS); /* resend each T_r */
        if (lost == 3u) { /* third loss: MISSING at 951 ms (M = 2), chain restarts after GT */
            OS_CHECK_EQ_U32(ts_time(0u, 0x08u, 3u), 701u * TS_MS);
            OS_CHECK(os_scm_status(0u) == SCM_ST_MISSING);
            ts_run(960u, 1300u);
            OS_CHECK_EQ_U32(ts_time(0u, 0x2Au, 1u), 1151u * TS_MS);
        }
        if (lost < 3u) {
            OS_CHECK(os_scm_status(0u) == SCM_ST_OP);
        } else {
            OS_CHECK(os_scm_status(0u) == SCM_ST_OP && ts_count(0u, 0x2Au) == 2u);
        }
    }
}

OS_TEST_CONTROLLER(OST_SNMT_29)
{
    ts_setup(1u, 0u);
    tb_p(0u)->reset_max_retries = 0u; /* the SN does not announce itself: only the guard tells */
    ts_run(0u, 100u);
    os_snmt_sn_force_preop(&ts_rsn[0], 4u, 3u);
    ts_run(100u, 300u);
    OS_CHECK_EQ_U32(ts_time(0u, 0x2Au, 1u), 201u * TS_MS); /* chain restarts at the guard */
    OS_CHECK(os_scm_status(0u) == SCM_ST_OP && os_snmt_sn_state(&ts_rsn[0]) == OS_SN_OP);
}

/** A reset-guarding frame from a restarted SN: ADR 1, TADR 1, SDN 1 (Tab. 30). */
static void reset_guard(os_frame_t *f)
{
    memset(f, 0, sizeof *f);
    f->id6 = 0x2Fu;
    f->adr = 1u;
    f->tadr = 1u;
    f->sdn = 1u;
}

OS_TEST_CONTROLLER(OST_SNMT_30)
{
    os_frame_t f;
    os_frame_t d;
    reset_guard(&f);
    ts_setup(1u, 0u);
    ts_mute = 1u; /* the SN is silent: Assign_SADR at 0, 250, 500, then MISSING and S_SKIP */
    ts_run(0u, 800u);
    OS_CHECK(os_scm_status(0u) == SCM_ST_MISSING && ts_count(0u, 0x2Au) == 3u);
    OS_CHECK(os_scm_rx_conn(&f, 0u, &d, 800u * TS_MS) == 0); /* known connection */
    ts_step(800u);
    OS_CHECK_EQ_U32(ts_time(0u, 0x2Au, 3u), 800u * TS_MS); /* not 950 ms: next action now */
    ts_setup(1u, 0u);
    ts_run(0u, 100u);
    OS_CHECK(os_scm_rx(&f, &d, 100u * TS_MS) == 0); /* connection unknown: matches all */
    ts_step(100u);
    OS_CHECK_EQ_U32(ts_time(0u, 0x08u, 1u), 100u * TS_MS); /* guard now, not at 201 ms */
}

OS_TEST_CONTROLLER(OST_SNMT_31)
{
    ts_setup(1u, 0u);
    tb_busy_left = 3u;
    ts_run(0u, 1000u);
    OS_CHECK_EQ_U32(ts_count(0u, 0x02u), 4u); /* three busy answers, then the fourth is OK */
    OS_CHECK_EQ_U32(ts_time(0u, 0x02u, 1u) - ts_time(0u, 0x02u, 0u), 100u * TS_MS);
    OS_CHECK_EQ_U32(ts_time(0u, 0x02u, 3u) - ts_time(0u, 0x02u, 2u), 100u * TS_MS);
    OS_CHECK(os_scm_status(0u) == SCM_ST_OP);
    ts_setup(1u, 0u);
    tb_busy_left = 21u;
    ts_run(0u, 2100u);
    OS_CHECK_EQ_U32(ts_count(0u, 0x02u), 21u); /* busy_max 20: the 21st busy gives up */
    OS_CHECK(os_scm_status(0u) == SCM_ST_MISSING);
}

OS_TEST_CONTROLLER(OST_SNMT_32)
{
    ts_setup(1u, 0u);
    tb_gate_mode = OS_GATE_FAIL;
    tb_gate_g = 1u;
    tb_gate_c = 2u;
    ts_run(0u, 150u);
    OS_CHECK(os_scm_status(0u) == SCM_ST_FAIL);
    OS_CHECK(ts_rec[0].fail_group == 1u && ts_rec[0].fail_code == 2u);
    OS_CHECK_EQ_U32(ts_count(0u, 0x0Cu), 0u); /* no ACK */
    ts_run(150u, 250u);
    OS_CHECK_EQ_U32(ts_time(0u, 0x2Au, 1u), 200u * TS_MS); /* retry after one GuardTime */
    OS_CHECK_EQ_U32(ts_rec[0].fail_group, 1u); /* kept until the next answer */
}

OS_TEST_CONTROLLER(OST_SNMT_33)
{
    uint8_t i;
    ts_setup(7u, 1u); /* eight records start together */
    ts_run(0u, 300u);
    OS_CHECK_EQ_U32(n_op(8u), 8u);
    for (i = 1u; i < 7u; i++) { /* guard spacing GT / 8 = 25 ms */
        OS_CHECK_EQ_U32(ts_time(i, 0x08u, 0u), (uint32_t)i * 25u * TS_MS);
    }
}

/** Corrupt the UDID of a SADR_assigned response (another node answered). */
static void mut_other_udid(os_frame_t *r)
{
    if (r->id6 == 0x2Bu) {
        r->db[0] ^= 0x01u;
    }
}

/** Zero the UDID of a SADR_assigned response (the SN refused SADR or SDN). */
static void mut_zero_udid(os_frame_t *r)
{
    if (r->id6 == 0x2Bu) {
        memset(r->db, 0, 6u);
    }
}

OS_TEST_CONTROLLER(OST_SNMT_34)
{
    ts_setup(1u, 0u);
    ts_mutate = mut_other_udid;
    ts_run(0u, 50u);
    OS_CHECK(os_scm_status(0u) == SCM_ST_UDID_MISMATCH);
    ts_setup(1u, 0u);
    ts_mutate = mut_zero_udid;
    ts_run(0u, 50u);
    OS_CHECK(os_scm_status(0u) == SCM_ST_WRONG_SADR);
    ts_setup(1u, 0u);
    tb_p(0u)->sadr = 77u; /* the SN holds another SADR: it answers zero with TADR = 77 */
    ts_run(0u, 50u);
    OS_CHECK(os_scm_status(0u) == SCM_ST_WRONG_SADR && ts_count(0u, 0x0Eu) == 0u);
}

OS_TEST_CONTROLLER(OST_SNMT_35)
{
    uint32_t t;
    uint32_t back = 0u;
    ts_setup(1u, 0u);
    ts_lat_us = 60u * TS_MS; /* round trip 60 ms (host model; the bench measures the real one) */
    ts_run(0u, 1500u);
    OS_CHECK(os_scm_status(0u) == SCM_ST_OP);
    os_snmt_sn_init(&ts_rsn[0], tb_p(0u)); /* power cycle of the node */
    for (t = 1500u; t < 3000u && back == 0u; t++) {
        ts_step(t);
        back = (os_snmt_sn_state(&ts_rsn[0]) == OS_SN_OP) ? t : 0u;
    }
    OS_CHECK(back != 0u && back - 1500u <= 600u);
}
#endif
