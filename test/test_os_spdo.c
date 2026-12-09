/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * test_os_spdo.c: tests of the SPDO engine frame: CT clock, parameter snapshot check (rules 1
 * to 7), life cycle (enter and leave OP), seven independent instances.
 * Test ids: OST-SPDO-10, 33, 34, 35, 36, 37, 38, 46 (plus init refusal and guards).
 */
#include "os_test.h"
#include "tb_frame.h"
#include "tb_spdo.h"

OS_SUITE(os_spdo);

OS_TEST(OST_SPDO_10)
{
    uint32_t now = 4294967000u; /* 296 us before the u32 microsecond wrap */
    os_ct_t last;
    uint32_t k;
    os_spdo_test_reset_clock();
    os_spdo_clock_tick(now);
    OS_CHECK_EQ_U32(os_spdo_ct(), 0u); /* the first call fixes the origin */
    now += 1296u;                      /* wraps to 1000 */
    OS_CHECK_EQ_U32(now, 1000u);
    os_spdo_clock_tick(now);
    OS_CHECK_EQ_U32(os_spdo_ct(), 12u); /* 12 ticks, 96 us remainder: no step of 23,592 */
    os_spdo_clock_tick(now + 4u);
    OS_CHECK_EQ_U32(os_spdo_ct(), 13u); /* the remainder is kept */
    now += 4u;
    last = os_spdo_ct();
    for (k = 0u; k < 40u; k++) {
        now += OS_PASS_US;
        os_spdo_clock_tick(now);
        OS_CHECK_EQ_U32((uint16_t)(os_spdo_ct() - last), OS_PASS_US / OS_CT_US);
        last = os_spdo_ct();
    }
    os_spdo_test_reset_clock(); /* a start just before the wrap: pass by pass over it */
    os_spdo_clock_tick(4294967000u);
    for (k = 1u; k <= 4u; k++) {
        os_spdo_clock_tick((uint32_t)(4294967000u + k * OS_PASS_US));
    }
    OS_CHECK_EQ_U32(os_spdo_ct(), 20u);
}

OS_TEST(OST_SPDO_33)
{
    tbs_node_t n;
    os_frame_t f;
    os_safe_cause_t why;
    uint8_t live;
    uint32_t before;
    uint8_t t;
    tbs_boot();
    tbs_node(&n, 0u);
    tbs_sync(&n);
    tbs_live(&n);
    os_spdo_leave_op(&n.s);
    OS_CHECK_EQ_U32(os_spdo_rx_state(&n.s, 0u, &why), RXD_OFF);
    OS_CHECK_EQ_U32(why, SAFE_LEAVE_OP);
    OS_CHECK_EQ_U32(os_spdo_rx_get(&n.s, 0u, &live)[0], 0u); /* safe image in the same pass */
    OS_CHECK_EQ_U32(live, 0u);
    OS_CHECK_EQ_U32(os_spdo_rx_sync_ok(&n.s, 0u), 0u);
    tbs_adv(10000u);
    OS_CHECK_EQ_U32(os_spdo_tx_build(&n.s, &f, &t, tbs_now), 0u); /* Tx silent */
    OS_CHECK_EQ_U32(os_spdo_tx_now(&n.s, 0u, &f, tbs_now), 0u);
    tbs_pdata_ideal(&f, &n, 1u);
    before = tb_stat_sum();
    OS_CHECK_EQ_U32(tbs_feed(&n, &f), OS_REJ_NOT_SYNCED); /* dropped, not counted */
    OS_CHECK_EQ_U32(tb_stat_sum(), before);
    os_spdo_tick(&n.s, tbs_now); /* ticks do nothing out of OP */
    os_spdo_leave_op(&n.s);      /* and a second leave is harmless */
}

OS_TEST(OST_SPDO_34)
{
    tbs_node_t n;
    os_frame_t f;
    tbs_boot();
    tbs_node(&n, 0u);
    OS_CHECK_EQ_U32(os_spdo_rx_state(&n.s, 0u, NULL), RXD_OFF);
    os_spdo_enter_op(&n.s, tbs_now);
    OS_CHECK(tbs_build(&n, &f) != 0); /* Tx at once */
    OS_CHECK_EQ_U32(f.id6 & 0x3Eu, 0x30u);
    OS_CHECK_EQ_U32(os_spdo_rx_state(&n.s, 0u, NULL), RXD_SAFE);
    OS_CHECK_EQ_U32(n.s.rx[0].flags & 2u, 0u); /* base_ok 0 */
    tbs_sync(&n);
    OS_CHECK_EQ_U32(os_spdo_rx_state(&n.s, 0u, NULL), RXD_SAFE); /* sync alone is not LIVE */
    tbs_live(&n);
    OS_CHECK_EQ_U32(os_spdo_rx_state(&n.s, 0u, NULL), RXD_LIVE);
}

OS_TEST(OST_SPDO_35)
{
    tbs_node_t n;
    os_frame_t f;
    os_safe_cause_t why;
    tbs_boot();
    tbs_node(&n, 0u);
    tbs_sync(&n);
    tbs_live(&n);
    tbs_run_ct(&n, 9000u); /* link silent 0.9 s */
    OS_CHECK_EQ_U32(os_spdo_rx_state(&n.s, 0u, NULL), RXD_LIVE);
    tbs_run_ct(&n, 2000u); /* 1.1 s: SCT before the cycle failure at 2 s */
    OS_CHECK_EQ_U32(os_spdo_rx_state(&n.s, 0u, &why), RXD_SAFE);
    OS_CHECK_EQ_U32(why, SAFE_SCT);
    OS_CHECK_EQ_U32(os_spdo_rx_sync_ok(&n.s, 0u), 1u); /* the reference is still valid */
    tbs_run_ct(&n, 4000u);                              /* frames resume at 1.5 s */
    tbs_pdata_ideal(&f, &n, 1u);
    OS_CHECK_EQ_U32(tbs_feed(&n, &f), OS_REJ_NONE);
    OS_CHECK_EQ_U32(os_spdo_rx_state(&n.s, 0u, NULL), RXD_SAFE); /* the baseline */
    tbs_adv(TBS_PASS_US);
    tbs_pdata_ideal(&f, &n, 1u);
    OS_CHECK_EQ_U32(tbs_feed(&n, &f), OS_REJ_NONE);
    OS_CHECK_EQ_U32(os_spdo_rx_state(&n.s, 0u, NULL), RXD_LIVE); /* C frames, no new sync */
}

OS_TEST(OST_SPDO_36)
{
    static tbs_node_t nodes[7];
    os_frame_t f;
    os_frame_t g;
    uint8_t k;
    uint32_t p;
    tbs_boot();
    for (k = 0u; k < 7u; k++) {
        tbs_node(&nodes[k], 0u);
        nodes[k].leg = 2u; /* a fast ideal link: all seven sync inside one second */
        tbs_sync(&nodes[k]);
        tbs_live(&nodes[k]);
    }
    for (p = 0u; p < 1800u; p++) { /* 0.9 s: every device but 3 keeps its frames coming */
        for (k = 0u; k < 7u; k++) {
            os_spdo_tick(&nodes[k].s, tbs_now);
            if (k != 3u && p % 100u == 99u) {
                tbs_pdata_ideal(&f, &nodes[k], 1u);
                OS_CHECK_EQ_U32(os_spdo_rx(&nodes[k].s, &f, tbs_now), OS_REJ_NONE);
            }
        }
        tbs_adv(TBS_PASS_US);
    }
    for (k = 0u; k < 7u; k++) {
        os_spdo_tick(&nodes[k].s, tbs_now);
        OS_CHECK_EQ_U32(os_spdo_rx_state(&nodes[k].s, 0u, NULL), (k == 3u) ? RXD_SAFE : RXD_LIVE);
        OS_CHECK(tbs_build_until(&nodes[k], &g, 0x30u, 400u) != 0); /* every Tx still runs */
    }
}

/** Run one broken snapshot: apply, check the verdict, init refuses it. */
static void bad(tbs_node_t *n, os_spdo_cfg_res_t want)
{
    os_frame_t f;
    uint8_t t;
    uint8_t live;
    OS_CHECK_EQ_U32(os_spdo_cfg_check(&n->cfg), want);
    os_spdo_init(&n->s, &n->cfg);
    OS_CHECK_EQ_U32(os_spdo_cfg_ok(&n->s), 0u);
    os_spdo_enter_op(&n->s, tbs_now); /* refused: stays out of OP */
    OS_CHECK_EQ_U32(os_spdo_tx_build(&n->s, &f, &t, tbs_now), 0u);
    OS_CHECK_EQ_U32(os_spdo_rx_state(&n->s, 0u, NULL), RXD_OFF);
    OS_CHECK(os_spdo_rx_get(&n->s, 0u, &live) == NULL);
    os_spdo_tx_put(&n->s, 0u, n->img); /* no crash on a refused instance */
}

OS_TEST(OST_SPDO_37)
{
    tbs_node_t n;
    uint8_t role;
    tbs_boot();
    for (role = 0u; role < 2u; role++) { /* the defaults pass in both roles */
        tbs_defaults(&n, role);
        OS_CHECK_EQ_U32(os_spdo_cfg_check(&n.cfg), OS_SPDO_CFG_OK);
        os_spdo_init(&n.s, &n.cfg);
        OS_CHECK_EQ_U32(os_spdo_cfg_ok(&n.s), 1u);
    }
    OS_CHECK_EQ_U32(os_spdo_cfg_check(NULL), OS_SPDO_CFG_NULL);
    tbs_defaults(&n, 0u);
    n.cfg.safe_image[0] = NULL;
    bad(&n, OS_SPDO_CFG_NULL);
    tbs_defaults(&n, 0u);
    n.cfg.tx[0].refresh_ct = 0u;
    bad(&n, OS_SPDO_CFG_TX);
    tbs_defaults(&n, 0u);
    n.cfg.tx[0].refresh_ct = 32768u;
    bad(&n, OS_SPDO_CFG_TX);
    tbs_defaults(&n, 0u);
    n.cfg.tx[0].n_tres = 0u;
    bad(&n, OS_SPDO_CFG_TX);
    tbs_defaults(&n, 0u);
    n.cfg.tx[0].payload_len = 10u;
    bad(&n, OS_SPDO_CFG_LEN);
    tbs_defaults(&n, 0u);
    n.cfg.rx[0].payload_len = 8u; /* LENGTH rule: mapping is one 9 byte entry set */
    bad(&n, OS_SPDO_CFG_LEN);
    tbs_defaults(&n, 0u);
    n.cfg.tx[0].sadr = 0u; /* an active Rx needs its Tx */
    bad(&n, OS_SPDO_CFG_BIND);
}

/** One broken Rx field: apply by index, check, restore the defaults. */
static void rx_field(uint8_t which, uint32_t v, os_spdo_cfg_res_t want)
{
    tbs_node_t n;
    os_spdo_rx_cfg_t *r;
    tbs_defaults(&n, 0u);
    r = &n.cfg.rx[0];
    switch (which) {
    case 0: r->m = (uint8_t)v; break;
    case 1: r->tx_no = (uint8_t)v; break;
    case 2: r->seq_window = (uint8_t)v; break;
    case 3: r->confirm_frames = (uint8_t)v; break;
    case 4: r->ct_age_max = (uint16_t)v; break;
    case 5: r->min_ts = (uint16_t)v; break;
    case 6: r->min_spdo = (uint16_t)v; break;
    case 7: r->sct_ct = v; break;
    case 8: r->max_ts = (uint16_t)v; break;
    case 9: r->max_spdo = (uint16_t)v; break;
    case 10: r->cycle_ct = v; break;
    case 11: r->td_ct = v; break;
    default: r->ts_ct = v; break;
    }
    OS_CHECK_EQ_U32(os_spdo_cfg_check(&n.cfg), want);
}

OS_TEST(OST_SPDO_37B)
{
    tbs_node_t n;
    tbs_boot();
    rx_field(0u, 0u, OS_SPDO_CFG_RX); /* ranges of the objects and YAML values */
    rx_field(0u, 5u, OS_SPDO_CFG_RX);
    rx_field(1u, 1u, OS_SPDO_CFG_RX);
    rx_field(2u, 0u, OS_SPDO_CFG_RX);
    rx_field(2u, 65u, OS_SPDO_CFG_RX);
    rx_field(3u, 0u, OS_SPDO_CFG_RX);
    rx_field(3u, 9u, OS_SPDO_CFG_RX);
    rx_field(4u, 0u, OS_SPDO_CFG_RX);
    rx_field(4u, 32768u, OS_SPDO_CFG_RX);
    rx_field(5u, 4000u, OS_SPDO_CFG_RX); /* min above max */
    rx_field(6u, 4000u, OS_SPDO_CFG_RX);
    rx_field(7u, 0u, OS_SPDO_CFG_RX);
    rx_field(8u, 32768u, OS_SPDO_CFG_RULE5); /* rule 5 */
    rx_field(9u, 32768u, OS_SPDO_CFG_RULE5);
    rx_field(7u, 21474837u, OS_SPDO_CFG_RULE5);
    rx_field(10u, 21474837u, OS_SPDO_CFG_RULE5);
    rx_field(11u, 21474837u, OS_SPDO_CFG_RULE5);
    rx_field(12u, 21474837u, OS_SPDO_CFG_RULE5);
    rx_field(7u, 10001u, OS_SPDO_CFG_RULE6); /* rule 6: lifetime 1,200 ms < SCT + GuardTime */
    rx_field(7u, 5000u, OS_SPDO_CFG_RULE1);  /* rule 1: SCT < max delay + 2 P */
    rx_field(10u, 100u, OS_SPDO_CFG_RULE2);  /* rule 2: no room for two request sets */
    tbs_defaults(&n, 0u); /* L = 0.3 s with P = 50 ms and the 160 ms peak (max delay 3,225) */
    n.cfg.tx[0].refresh_ct = 500u;
    n.cfg.rx[0].sct_ct = 3000u;
    OS_CHECK_EQ_U32(os_spdo_cfg_check(&n.cfg), OS_SPDO_CFG_RULE1);
    tbs_defaults(&n, 0u);
    n.cfg.rx[0].sct_ct = 5225u; /* exactly max delay + 2 P: passes */
    n.cfg.rx[0].cycle_ct = 20000u;
    OS_CHECK_EQ_U32(os_spdo_cfg_check(&n.cfg), OS_SPDO_CFG_OK);
}

OS_TEST(OST_SPDO_38)
{
    tbs_node_t n;
    uint64_t slack = (uint64_t)OS_DERIVED_SCT_CT - OS_DERIVED_MAX_DELAY_CT;
    tbs_boot();
    /* Eq. 1 bound = slack / (2 x ppm x 1e-6): 6.775e7 CT at 50 ppm, 6.775e6 CT at 500 ppm */
    OS_CHECK_EQ_U32((slack * 1000000u) / (2u * 50u), 67750000u);
    OS_CHECK_EQ_U32((slack * 1000000u) / (2u * 500u), 6775000u);
    /* Eq. 3: SRT = SCT + max ts delay + best case */
    OS_CHECK_EQ_U32(OS_DERIVED_SCT_CT + OS_DERIVED_MAX_DELAY_CT + OS_SPDO_BEST_CASE_CT,
                    OS_DERIVED_SRT_CT);
    OS_CHECK_EQ_U32(OS_DERIVED_SRT_CT, 13225u);
    /* the run-time check applies the bound: at P = 50 ms and a slack of 100 CT it is 1,000,000 */
    tbs_defaults(&n, 0u);
    n.cfg.tx[0].refresh_ct = 50u;
    n.cfg.rx[0].sct_ct = 3325u;
    n.cfg.rx[0].cycle_ct = 1000000u;
    OS_CHECK_EQ_U32(os_spdo_cfg_check(&n.cfg), OS_SPDO_CFG_OK);
    n.cfg.rx[0].cycle_ct = 1000001u;
    OS_CHECK_EQ_U32(os_spdo_cfg_check(&n.cfg), OS_SPDO_CFG_RULE3);
}

/* Rule 7: ts covers the producer's answer, (n_tres - 1) x (P + slot) + slot. */
OS_TEST(OST_SPDO_46)
{
    tbs_node_t n;
    uint32_t p = OS_SPDO_REFRESH_MS * OS_CT_PER_MS;
    uint32_t need = (OS_SPDO_N_TRES - 1u) * (p + OS_DERIVED_SLOT_CT) + OS_DERIVED_SLOT_CT;
    tbs_boot();
    OS_CHECK_EQ_U32(need, 2015u); /* the defaults: 2 x (1,000 + 5) + 5 */
    OS_CHECK(OS_SPDO_TS_CT >= need);
    tbs_defaults(&n, 0u);
    n.cfg.rx[0].ts_ct = need; /* the minimum passes */
    OS_CHECK_EQ_U32(os_spdo_cfg_check(&n.cfg), OS_SPDO_CFG_OK);
    n.cfg.rx[0].ts_ct = need - 1u; /* one CT below is refused, and init keeps it out of OP */
    bad(&n, OS_SPDO_CFG_RULE7);
    tbs_defaults(&n, 0u); /* the peer values come from the bound Tx: n = 5 at P = 50 ms */
    n.cfg.tx[0].refresh_ct = 500u;
    n.cfg.tx[0].n_tres = 5u;
    n.cfg.rx[0].ts_ct = 2025u; /* 4 x (500 + 5) + 5 */
    OS_CHECK_EQ_U32(os_spdo_cfg_check(&n.cfg), OS_SPDO_CFG_OK);
    n.cfg.rx[0].ts_ct = 2024u;
    OS_CHECK_EQ_U32(os_spdo_cfg_check(&n.cfg), OS_SPDO_CFG_RULE7);
    tbs_defaults(&n, 0u); /* n = 1: one copy, the wait needs one slot only */
    n.cfg.tx[0].n_tres = 1u;
    n.cfg.rx[0].ts_ct = OS_DERIVED_SLOT_CT;
    OS_CHECK_EQ_U32(os_spdo_cfg_check(&n.cfg), OS_SPDO_CFG_OK);
}
