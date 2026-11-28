/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * test_os_snmt_misc.c: second half of the SN tests of os_snmt: reset guarding, ignored frames,
 * INIT, ACK, byte-exact codes, force_preop, lifetime fault injection and the coverage-gap
 * tests (OST-SNMT-17 to 26, 36, 37, 38 to 52).
 */
#include <string.h>

#include "os_test.h"
#include "tb_snmt.h"

OS_SUITE(os_snmt_misc);

#define MS 1000u
#define MAXF 32u

static os_sn_t sn;
static os_frame_t rx, tx;

static void setup(void)
{
    tb_snmt_reset();
    os_snmt_sn_init(&sn, tb_p(0u));
    memset(&rx, 0, sizeof rx);
    memset(&tx, 0, sizeof tx);
}

/** Tick every ms from t0 to t1 (exclusive); store send times (ms) in times. Returns count. */
static uint32_t run_ticks(uint32_t t0, uint32_t t1, uint32_t *times)
{
    uint32_t t;
    uint32_t n = 0u;
    for (t = t0; t < t1; t++) {
        if (os_snmt_sn_tick(&sn, t * MS, &tx) != 0) {
            OS_CHECK(tx.id6 == 0x2Fu && tx.adr == 1u && tx.tadr == 1u && tx.le == 0u);
            OS_CHECK(tx.sdn == 1u && tb_roundtrip(&tx) != 0);
            if (n < MAXF) {
                times[n] = t;
            }
            n++;
        }
    }
    return n;
}

OS_TEST(OST_SNMT_17)
{
    uint32_t times[MAXF];
    setup();
    OS_CHECK_EQ_U32(run_ticks(0u, 3000u, times), 6u);
    OS_CHECK(times[0] == 0u && times[1] == 500u && times[2] == 1000u && times[5] == 2500u);
}

OS_TEST(OST_SNMT_18)
{
    uint32_t times[MAXF];
    setup();
    tb_p(0u)->reset_max_retries = 3u;
    OS_CHECK_EQ_U32(run_ticks(0u, 5000u, times), 3u);
    OS_CHECK(sn.retries == 3u);
}

OS_TEST(OST_SNMT_19)
{
    uint32_t times[MAXF];
    setup();
    OS_CHECK(tb_to_op(&sn, 0u) != 0);
    OS_CHECK(os_snmt_sn_tick(&sn, 1201u * MS, &tx) == 0); /* expiry */
    OS_CHECK(os_snmt_sn_state(&sn) == OS_SN_PREOP);
    OS_CHECK_EQ_U32(run_ticks(1202u, 3202u, times), 4u);
    OS_CHECK(times[0] == 1202u && times[1] == 1702u);
}

OS_TEST(OST_SNMT_20)
{
    static const uint8_t cmds[] = {0x04u, 0x06u, 0x10u, 0x7Eu, 0x01u, 0x03u};
    uint32_t i;
    setup();
    for (i = 0u; i < sizeof cmds; i++) { /* 04 06 10, unknown 7E, responses 01 03 as requests */
        tb_svc(&rx, sn.p, 1u, cmds[i]);
        OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 0u) == 0);
    }
    tb_svc(&rx, sn.p, 2u, 0x08u); /* guard with a wrong LE */
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 0u) == 0);
    tb_svc(&rx, sn.p, 1u, 0x08u);
    rx.id6 = 0x2Eu; /* ID 101110b is not assigned */
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 0u) == 0);
    rx.id6 = 0x2Du; /* a response frame at the SN */
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 0u) == 0);
    rx.id6 = 0x2Fu; /* reset guarding at the SN */
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 0u) == 0);
    OS_CHECK_EQ_U32(sn.rx_ignored, 10u);
    OS_CHECK(os_snmt_sn_state(&sn) == OS_SN_PREOP && sn.flags == 0u);
}

OS_TEST(OST_SNMT_21)
{
    os_sn_t z;
    memset(&z, 0, sizeof z);
    setup();
    z.p = tb_p(0u); /* state 0 = INIT: nothing is handled */
    tb_svc(&rx, z.p, 1u, 0x08u);
    OS_CHECK(os_snmt_sn_rx(&z, &rx, &tx, 0u) == 0);
    OS_CHECK(os_snmt_sn_state(&z) == OS_SN_INIT && z.flags == 0u);
    OS_CHECK(os_snmt_sn_tick(&z, 0u, &tx) == 0);
    os_snmt_sn_force_preop(&z, 1u, 1u); /* ignored in INIT */
    OS_CHECK(os_snmt_sn_state(&z) == OS_SN_INIT && z.fail_group == 0u);
}

OS_TEST(OST_SNMT_22)
{
    setup();
    tb_assign(&rx, sn.p->udid, sn.p->sadr, sn.p->sdn);
    (void)os_snmt_sn_rx(&sn, &rx, &tx, 0u);
    tb_setop(&rx, sn.p, sn.p->param_ts); /* FAIL 4/1: SCM UDID not assigned */
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 0u) == 1 && (sn.flags & 0x04u) != 0u);
    tb_svc(&rx, sn.p, 3u, 0x0Cu);
    rx.db[1] = 4u;
    rx.db[2] = 9u; /* another code: no effect */
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 0u) == 0 && (sn.flags & 0x04u) != 0u);
    rx.db[2] = 1u;
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 0u) == 0 && (sn.flags & 0x04u) == 0u);
}

OS_TEST(OST_SNMT_23)
{
    setup();
    tb_svc(&rx, sn.p, 1u, 0x08u);
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 0u) == 1 && tx.ct == 0u && tx.tr == 0u);
    tb_assign(&rx, sn.p->udid, sn.p->sadr, sn.p->sdn);
    OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 0u) == 1 && tx.ct == 0u && tx.tr == 0u);
    OS_CHECK(os_snmt_sn_tick(&sn, 0u, &tx) == 0); /* SADR assigned: no reset guarding */
    sn.flags = 0u;
    OS_CHECK(os_snmt_sn_tick(&sn, 0u, &tx) == 1 && tx.ct == 0u && tx.tr == 0u);
    OS_CHECK(os_snmt_sn_tick(&sn, 1u, &tx) == 0); /* next at +500 ms */
}

OS_TEST(OST_SNMT_24)
{
    setup();
    tb_svc(&rx, sn.p, 1u, 0x08u); /* status_PRE_OP */
    (void)os_snmt_sn_rx(&sn, &rx, &tx, 0u);
    OS_CHECK(tb_bytes(&tx) != 0 && tx.id6 == 0x2Du && tx.db[0] == 0x01u);
    OS_CHECK(os_snmt_sn_tick(&sn, 0u, &tx) == 1); /* reset guarding 101111b */
    OS_CHECK(tb_bytes(&tx) != 0 && tx.id6 == 0x2Fu);
    tb_assign(&rx, sn.p->udid, sn.p->sadr, sn.p->sdn); /* 101010b -> 101011b */
    (void)os_snmt_sn_rx(&sn, &rx, &tx, 0u);
    OS_CHECK(tb_bytes(&tx) != 0 && tx.id6 == 0x2Bu);
    rx.id6 = 0x28u; /* 101000b -> 101001b */
    rx.le = 0u;
    (void)os_snmt_sn_rx(&sn, &rx, &tx, 0u);
    OS_CHECK(tb_bytes(&tx) != 0 && tx.id6 == 0x29u);
    tb_udid_scm(&rx, sn.p, sn.p->scm_udid); /* 0Eh -> 0Fh */
    (void)os_snmt_sn_rx(&sn, &rx, &tx, 0u);
    OS_CHECK(tb_bytes(&tx) != 0 && tx.db[0] == 0x0Fu);
    tb_svc(&rx, sn.p, 5u, 0x0Au); /* 0Ah -> 05h */
    (void)os_snmt_sn_rx(&sn, &rx, &tx, 0u);
    OS_CHECK(tb_bytes(&tx) != 0 && tx.db[0] == 0x05u);
    tb_setop(&rx, sn.p, sn.p->param_ts); /* 02h -> 03h (OP) */
    (void)os_snmt_sn_rx(&sn, &rx, &tx, 0u);
    OS_CHECK(tb_bytes(&tx) != 0 && tx.db[0] == 0x03u);
    tb_setop(&rx, sn.p, 0u); /* in OP, wrong timestamp -> 07h FAIL */
    (void)os_snmt_sn_rx(&sn, &rx, &tx, 0u);
    OS_CHECK(tb_bytes(&tx) != 0 && tx.db[0] == 0x07u);
}

OS_TEST(OST_SNMT_25)
{
    setup();
    OS_CHECK(tb_to_op(&sn, 0u) != 0);
    os_snmt_sn_force_preop(&sn, 2u, 1u);
    OS_CHECK(os_snmt_sn_state(&sn) == OS_SN_PREOP && tb_n_leave == 1u);
    OS_CHECK(sn.fail_group == 2u && sn.fail_code == 1u && (sn.flags & 0x04u) != 0u);
    os_snmt_sn_force_preop(&sn, 3u, 3u); /* in PRE-OP: only the diagnosis changes */
    OS_CHECK(tb_n_leave == 1u && sn.fail_group == 3u);
}

OS_TEST(OST_SNMT_26)
{
    uint8_t le;
    setup();
    for (le = 6u; le <= 7u; le++) { /* Init CT (10h) is not used: 16 bit CT */
        tb_svc(&rx, sn.p, le, 0x10u);
        OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, 0u) == 0);
    }
    OS_CHECK_EQ_U32(sn.rx_ignored, 2u);
}

OS_TEST(OST_SNMT_36)
{
    static const uint32_t gap_ms[3] = {900u, 1100u, 1300u};
    uint32_t i;
    for (i = 0u; i < 3u; i++) {
        uint32_t t;
        setup();
        OS_CHECK(tb_to_op(&sn, 0u) != 0); /* last guard at t = 0, frames alive but no guard */
        for (t = 10u; t < gap_ms[i]; t += 10u) {
            (void)os_snmt_sn_tick(&sn, t * MS, &tx);
        }
        tb_svc(&rx, sn.p, 1u, 0x08u);
        OS_CHECK(os_snmt_sn_rx(&sn, &rx, &tx, gap_ms[i] * MS) == 1);
        OS_CHECK(tx.db[0] == (i < 2u ? 0x03u : 0x01u)); /* 1.3 s: PRE-OP since 1.2 s */
        OS_CHECK(os_snmt_sn_state(&sn) == (i < 2u ? OS_SN_OP : OS_SN_PREOP));
        OS_CHECK_EQ_U32(tb_n_leave, i < 2u ? 0u : 1u); /* leave_op in the pass that sees it */
    }
}

OS_TEST(OST_SNMT_37)
{
    os_snmt_params_t *p;
    setup();
    p = tb_p(0u);
    p->guard_time_us = OS_SNMT_GUARD_TIME_MS * MS;
    p->life_factor = (uint8_t)OS_SNMT_LIFE_TIME_FACTOR;
    OS_CHECK_EQ_U32(OS_DERIVED_SNMT_LIFETIME_MS, OS_SNMT_GUARD_TIME_MS * OS_SNMT_LIFE_TIME_FACTOR);
    OS_CHECK(OS_DERIVED_SNMT_LIFETIME_MS >= OS_DERIVED_LINK_DOWN_MS + OS_SNMT_GUARD_TIME_MS);
    OS_CHECK(tb_to_op(&sn, 0u) != 0);
    (void)os_snmt_sn_tick(&sn, (OS_DERIVED_LINK_DOWN_MS + 1u) * MS, &tx); /* 1.0 s: still OP */
    OS_CHECK(os_snmt_sn_state(&sn) == OS_SN_OP);
    (void)os_snmt_sn_tick(&sn, OS_DERIVED_SNMT_LIFETIME_MS * MS, &tx); /* the backstop */
    OS_CHECK(os_snmt_sn_state(&sn) == OS_SN_PREOP);
}
