/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * test_os_spdo_rx.c: tests of the Rx consumer pipeline: address, length, type, CT order, delay
 * window, ct_hi byte, rolling sequence, confirm frames, peek, replay after a CT wrap, flood.
 * Test ids: OST-SPDO-07 to 09, 11, 12, 17 to 20, 22 to 27, 39, 41.
 */
#include "os_test.h"
#include "tb_spdo.h"

OS_SUITE(os_spdo_rx);

/** Node in OP with a valid reference and LIVE data (role A). */
static void live_node(tbs_node_t *n)
{
    tbs_boot();
    tbs_node(n, 0u);
    tbs_sync(n);
    tbs_live(n);
}

/**
 * Make the next frame with peer CT c have delay d: sets the time reference of the Rx so that
 * (now_ct - ref_c) - (c - ref_p) = d. Args: n, c, d.
 */
static void ref_to(tbs_node_t *n, uint16_t c, uint16_t d)
{
    n->s.rx[0].ref_p = c;
    n->s.rx[0].ref_c = (uint16_t)(os_spdo_ct() - d);
}

/** A peer data frame with the given CT, valid bit 1 and the next sequence number. */
static void pframe(os_frame_t *f, tbs_node_t *n, uint16_t ct)
{
    tbs_pf(f, n, 0x31u, ct, 0u, 0u, n->seq, 0u, 0x40u);
    n->seq++;
}

OS_TEST(OST_SPDO_07)
{
    tbs_node_t n;
    os_frame_t f;
    uint32_t sct;
    live_node(&n);
    sct = n.s.rx[0].sct_deadline_us;
    pframe(&f, &n, 5u);
    f.adr = 0x99u;
    OS_CHECK_EQ_U32(tbs_feed(&n, &f), OS_REJ_ADDR);
    OS_CHECK_EQ_U32(os_stat_get(OS_REJ_ADDR), 1u);
    OS_CHECK_EQ_U32(n.s.rx[0].sct_deadline_us, sct);
    OS_CHECK_EQ_U32(os_spdo_rx_state(&n.s, 0u, NULL), RXD_LIVE);
    tbs_boot();
    tbs_defaults(&n, 0u);
    n.cfg.rx[0].sadr = 0u; /* inactive Rx: even ADR 0 does not match */
    os_spdo_init(&n.s, &n.cfg);
    os_spdo_enter_op(&n.s, tbs_now);
    pframe(&f, &n, 5u);
    f.adr = 0u;
    OS_CHECK_EQ_U32(os_spdo_rx(&n.s, &f, tbs_now), OS_REJ_ADDR);
    OS_CHECK_EQ_U32(os_spdo_rx_state(&n.s, 0u, NULL), RXD_OFF);
    os_spdo_tick(&n.s, tbs_now); /* an inactive Rx has no timers */
    os_spdo_leave_op(&n.s);
    OS_CHECK_EQ_U32(os_spdo_rx_state(&n.s, 0u, NULL), RXD_OFF);
}

OS_TEST(OST_SPDO_08)
{
    tbs_node_t n;
    os_frame_t f;
    uint32_t sct;
    live_node(&n);
    sct = n.s.rx[0].sct_deadline_us;
    pframe(&f, &n, 5u);
    f.le = 8u;
    OS_CHECK_EQ_U32(tbs_feed(&n, &f), OS_REJ_LENGTH);
    f.le = 10u;
    OS_CHECK_EQ_U32(tbs_feed(&n, &f), OS_REJ_LENGTH);
    OS_CHECK_EQ_U32(os_stat_get(OS_REJ_LENGTH), 2u);
    OS_CHECK_EQ_U32(n.s.rx[0].sct_deadline_us, sct);
    OS_CHECK_EQ_U32(os_spdo_rx_state(&n.s, 0u, NULL), RXD_LIVE);
}

OS_TEST(OST_SPDO_09)
{
    tbs_node_t n;
    os_frame_t f;
    const uint8_t *live_data;
    uint8_t live;
    live_node(&n);
    tbs_pf(&f, &n, 0x31u, 5u, 1u, 0u, n.seq, 0u, 0x50u); /* TR bits set: a feature request */
    OS_CHECK_EQ_U32(tbs_feed(&n, &f), OS_REJ_TYPE);
    tbs_pf(&f, &n, 0x31u, 5u, 0u, 3u, n.seq, 0u, 0x50u); /* TADR set */
    OS_CHECK_EQ_U32(tbs_feed(&n, &f), OS_REJ_TYPE);
    tbs_pf(&f, &n, 0x38u, 5u, 0u, 0u, n.seq, 0u, 0x50u); /* an SSDO id on an SPDO SADR */
    OS_CHECK_EQ_U32(tbs_feed(&n, &f), OS_REJ_TYPE);
    live_data = os_spdo_rx_get(&n.s, 0u, &live);
    OS_CHECK_EQ_U32(live, 1u);
    OS_CHECK(live_data[0] != 0x50u); /* payload not used */
}

OS_TEST(OST_SPDO_11)
{
    tbs_node_t n;
    os_frame_t f;
    live_node(&n);
    n.s.rx[0].last_ct = 65533u;
    ref_to(&n, 65534u, 10u);
    pframe(&f, &n, 65534u);
    OS_CHECK_EQ_U32(tbs_feed(&n, &f), OS_REJ_NONE);
    tbs_adv(OS_CT_US);
    pframe(&f, &n, 65535u);
    OS_CHECK_EQ_U32(tbs_feed(&n, &f), OS_REJ_NONE);
    tbs_adv(OS_CT_US);
    pframe(&f, &n, 0u);
    OS_CHECK_EQ_U32(tbs_feed(&n, &f), OS_REJ_NONE);
    pframe(&f, &n, 65535u); /* replay of 65535 after 0 */
    OS_CHECK_EQ_U32(tbs_feed(&n, &f), OS_REJ_OLD_CT);
    tbs_adv(OS_CT_US);
    pframe(&f, &n, 1u);
    OS_CHECK_EQ_U32(tbs_feed(&n, &f), OS_REJ_NONE);
    OS_CHECK_EQ_U32(os_stat_get(OS_REJ_OLD_CT), 1u);
}

OS_TEST(OST_SPDO_12)
{
    tbs_node_t n;
    os_frame_t f;
    live_node(&n);
    n.s.rx[0].last_ct = 1000u;
    ref_to(&n, 1000u, 10u);
    pframe(&f, &n, 1000u); /* equal to the last */
    OS_CHECK_EQ_U32(tbs_feed(&n, &f), OS_REJ_OLD_CT);
    ref_to(&n, (uint16_t)(1000u + 32768u), 10u);
    pframe(&f, &n, (uint16_t)(1000u + 32768u)); /* half range ahead is behind */
    OS_CHECK_EQ_U32(tbs_feed(&n, &f), OS_REJ_OLD_CT);
    ref_to(&n, (uint16_t)(1000u + 32767u), 10u);
    pframe(&f, &n, (uint16_t)(1000u + 32767u));
    OS_CHECK_EQ_U32(tbs_feed(&n, &f), OS_REJ_NONE);
}

OS_TEST(OST_SPDO_17)
{
    tbs_node_t n;
    os_frame_t f;
    const uint8_t *d;
    uint8_t live;
    os_safe_cause_t why;
    uint32_t k;
    live_node(&n);
    for (k = 0u; k < 5u; k++) { /* frames every 100 ms keep it LIVE */
        tbs_run_ct(&n, 1000u);
        tbs_pdata_ideal(&f, &n, 1u);
        OS_CHECK_EQ_U32(tbs_feed(&n, &f), OS_REJ_NONE);
        OS_CHECK_EQ_U32(os_spdo_rx_state(&n.s, 0u, NULL), RXD_LIVE);
    }
    tbs_run_ct(&n, OS_DERIVED_SCT_CT - 10u); /* just before the deadline */
    OS_CHECK_EQ_U32(os_spdo_rx_state(&n.s, 0u, NULL), RXD_LIVE);
    tbs_run_ct(&n, 20u);
    OS_CHECK_EQ_U32(os_spdo_rx_state(&n.s, 0u, &why), RXD_SAFE);
    OS_CHECK_EQ_U32(why, SAFE_SCT);
    d = os_spdo_rx_get(&n.s, 0u, &live);
    OS_CHECK_EQ_U32(live, 0u);
    OS_CHECK_EQ_U32(d[0], 0u); /* enable 0 in the image */
    tbs_run_ct(&n, OS_DERIVED_SCT_CT); /* re-armed in SAFE, cause not repeated */
    OS_CHECK_EQ_U32(os_spdo_rx_state(&n.s, 0u, &why), RXD_SAFE);
    OS_CHECK_EQ_U32(os_spdo_rx_state(&n.s, 3u, &why), RXD_OFF); /* bad index */
    OS_CHECK_EQ_U32(why, SAFE_NONE);
    OS_CHECK_EQ_U32(os_spdo_rx_state(&n.s, 3u, NULL), RXD_OFF);
    OS_CHECK_EQ_U32(os_spdo_rx_sync_ok(&n.s, 3u), 0u);
    OS_CHECK(os_spdo_rx_get(&n.s, 3u, &live) == NULL);
    OS_CHECK(os_spdo_rx_peek(&n.s, 3u) == NULL);
}

OS_TEST(OST_SPDO_18)
{
    tbs_node_t n;
    os_frame_t f;
    uint32_t sct;
    live_node(&n);
    n.s.rx[0].last_ct = 99u;
    ref_to(&n, 100u, OS_DERIVED_MAX_DELAY_CT);
    pframe(&f, &n, 100u);
    OS_CHECK_EQ_U32(tbs_feed(&n, &f), OS_REJ_NONE); /* delay = max */
    tbs_adv(OS_CT_US * 3u);
    sct = n.s.rx[0].sct_deadline_us;
    ref_to(&n, 105u, OS_DERIVED_MAX_DELAY_CT + 1u);
    pframe(&f, &n, 105u);
    OS_CHECK_EQ_U32(tbs_feed(&n, &f), OS_REJ_LATE); /* max + 1 */
    OS_CHECK_EQ_U32(n.s.rx[0].sct_deadline_us, sct); /* LATE does not restart the SCT */
    OS_CHECK_EQ_U32(os_stat_get(OS_REJ_LATE), 1u);
}

OS_TEST(OST_SPDO_19)
{
    tbs_node_t n;
    os_frame_t f;
    os_safe_cause_t why;
    live_node(&n);
    n.s.rx[0].last_ct = 99u;
    ref_to(&n, 100u, OS_SPDO_MIN_DELAY_CT - 1u); /* delay 0: faster than light */
    pframe(&f, &n, 100u);
    OS_CHECK_EQ_U32(tbs_feed(&n, &f), OS_REJ_EARLY);
    OS_CHECK_EQ_U32(os_spdo_rx_state(&n.s, 0u, &why), RXD_SAFE);
    OS_CHECK_EQ_U32(why, SAFE_EARLY);
    OS_CHECK_EQ_U32(os_spdo_rx_sync_ok(&n.s, 0u), 0u);
    OS_CHECK_EQ_U32(n.s.rx[0].flags & 2u, 0u); /* base_ok cleared */
    OS_CHECK_EQ_U32(n.s.rx[0].ts_state, TS_REQ); /* a new sync starts at once */
    OS_CHECK_EQ_U32(n.s.rx[0].m_sent, 0u);
    OS_CHECK_EQ_U32(os_stat_get(OS_REJ_EARLY), 1u);
    n.s.rx[0].flags |= 3u; /* reference and baseline back (poked) */
    n.s.rx[0].last_ct = 199u; /* a negative delay (the frame claims to be from the future) */
    ref_to(&n, 200u, 65531u);
    pframe(&f, &n, 200u);
    OS_CHECK_EQ_U32(tbs_feed(&n, &f), OS_REJ_EARLY);
    OS_CHECK_EQ_U32(os_stat_get(OS_REJ_EARLY), 2u);
}

OS_TEST(OST_SPDO_20)
{
    tbs_node_t n;
    os_frame_t f;
    os_frame_t q;
    uint16_t t0;
    uint8_t live;
    tbs_boot();
    tbs_node(&n, 0u);
    os_spdo_enter_op(&n.s, tbs_now);
    tbs_pdata_ideal(&f, &n, 0u);
    OS_CHECK_EQ_U32(tbs_feed(&n, &f), OS_REJ_NOT_SYNCED);
    OS_CHECK(tbs_build_until(&n, &q, 0x32u, 40u) != 0);
    t0 = q.ct;
    tbs_adv(2u * n.leg * OS_CT_US);
    tbs_pf(&f, &n, 0x34u, (uint16_t)(t0 + n.leg + n.off), q.tr, TBS_SADR_A, n.seq, 0u, 0x40u);
    n.seq++; /* TRes with connection valid 0 */
    OS_CHECK_EQ_U32(tbs_feed(&n, &f), OS_REJ_NOT_SYNCED);
    OS_CHECK_EQ_U32(os_spdo_rx_sync_ok(&n.s, 0u), 1u); /* the TRes was processed */
    (void)os_spdo_rx_get(&n.s, 0u, &live);
    OS_CHECK_EQ_U32(live, 0u);
    tbs_adv(TBS_PASS_US);
    tbs_pdata_ideal(&f, &n, 1u); /* baseline */
    OS_CHECK_EQ_U32(tbs_feed(&n, &f), OS_REJ_NONE);
    OS_CHECK_EQ_U32(os_spdo_rx_state(&n.s, 0u, NULL), RXD_SAFE);
    tbs_adv(TBS_PASS_US);
    tbs_pdata_ideal(&f, &n, 1u);
    OS_CHECK_EQ_U32(tbs_feed(&n, &f), OS_REJ_NONE); /* confirmed: mapped */
    OS_CHECK_EQ_U32(os_spdo_rx_state(&n.s, 0u, NULL), RXD_LIVE);
}

/** Feed a frame with sequence number seq_last + d at an ideal delay. Returns: the result. */
static os_rej_t feed_d(tbs_node_t *n, uint8_t d, uint16_t ct, uint8_t ct_hi_xor)
{
    os_frame_t f;
    ref_to(n, ct, 20u);
    tbs_pf(&f, n, 0x31u, ct, 0u, 0u, (uint8_t)(n->s.rx[0].seq_last + d), ct_hi_xor, 0x40u);
    return tbs_feed(n, &f);
}

OS_TEST(OST_SPDO_22)
{
    tbs_node_t n;
    static const uint8_t ds[7] = {1u, 2u, 16u, 17u, 0u, 128u, 190u};
    static const uint32_t want[7] = {OS_REJ_NONE, OS_REJ_NONE, OS_REJ_NONE, OS_REJ_SEQ,
                                     OS_REJ_SEQ,  OS_REJ_SEQ,  OS_REJ_SEQ};
    uint16_t ct = 50u;
    uint8_t k;
    live_node(&n);
    n.s.rx[0].last_ct = 49u;
    for (k = 0u; k < 7u; k++) {
        OS_CHECK_EQ_U32(feed_d(&n, ds[k], ct, 0u), want[k]);
        ct++;
    }
    OS_CHECK_EQ_U32(os_stat_get(OS_REJ_SEQ), 4u);
    OS_CHECK_EQ_U32(os_spdo_rx_state(&n.s, 0u, NULL), RXD_LIVE); /* live: state kept */
}

OS_TEST(OST_SPDO_23)
{
    tbs_node_t n;
    live_node(&n);
    n.s.rx[0].last_ct = 49u;
    OS_CHECK_EQ_U32(feed_d(&n, 1u, 50u, 1u), OS_REJ_CT_HI); /* CT below 256: hi must be 0 */
    OS_CHECK_EQ_U32(os_stat_get(OS_REJ_CT_HI), 1u);
    OS_CHECK_EQ_U32(feed_d(&n, 1u, 51u, 0u), OS_REJ_NONE);
    OS_CHECK_EQ_U32(feed_d(&n, 1u, 0x1234u, 0x10u), OS_REJ_CT_HI); /* CT above 256: wrong hi */
    OS_CHECK_EQ_U32(os_stat_get(OS_REJ_CT_HI), 2u);
    OS_CHECK_EQ_U32(feed_d(&n, 1u, 0x1234u, 0u), OS_REJ_NONE); /* the right hi */
    OS_CHECK_EQ_U32(n.s.rx[0].last_ct, 0x1234u);
}

OS_TEST(OST_SPDO_24)
{
    tbs_node_t n;
    os_frame_t f;
    const uint8_t *p;
    const uint8_t *d;
    uint8_t live;
    tbs_boot();
    tbs_node(&n, 0u);
    OS_CHECK(os_spdo_rx_peek(&n.s, 0u) == NULL); /* none since reset */
    os_spdo_enter_op(&n.s, tbs_now);
    tbs_pf(&f, &n, 0x30u, 77u, 0u, 0u, 1u, 0u, 0x40u); /* connection valid 0 */
    f.db[6] = 1u;                                      /* the stop bit */
    OS_CHECK_EQ_U32(tbs_feed(&n, &f), OS_REJ_NOT_SYNCED);
    p = os_spdo_rx_peek(&n.s, 0u);
    OS_CHECK(p != NULL);
    OS_CHECK_EQ_U32(p[6], 1u);
    OS_CHECK_EQ_U32(p[0], 0x40u);
    d = os_spdo_rx_get(&n.s, 0u, &live);
    OS_CHECK_EQ_U32(live, 0u);
    OS_CHECK_EQ_U32(d[0], 0u); /* the image, enable 0 */
    OS_CHECK_EQ_U32(d[6], 1u);
}

OS_TEST(OST_SPDO_25)
{
    tbs_node_t n;
    os_frame_t f;
    uint16_t ct = 50u;
    live_node(&n);
    n.s.rx[0].flags = (uint8_t)(n.s.rx[0].flags & ~2u); /* base reset */
    n.s.rx[0].data_state = (uint8_t)RXD_SAFE;
    ref_to(&n, ct, 20u);
    pframe(&f, &n, ct);
    OS_CHECK_EQ_U32(tbs_feed(&n, &f), OS_REJ_NONE); /* baseline */
    OS_CHECK_EQ_U32(os_spdo_rx_state(&n.s, 0u, NULL), RXD_SAFE);
    OS_CHECK_EQ_U32(feed_d(&n, 100u, ++ct, 0u), OS_REJ_SEQ); /* gap beyond W: count restarts */
    OS_CHECK_EQ_U32(n.s.rx[0].flags & 2u, 0u);
    OS_CHECK_EQ_U32(feed_d(&n, 1u, ++ct, 0u), OS_REJ_NONE); /* new baseline */
    OS_CHECK_EQ_U32(os_spdo_rx_state(&n.s, 0u, NULL), RXD_SAFE);
    OS_CHECK_EQ_U32(feed_d(&n, 1u, ++ct, 0u), OS_REJ_NONE); /* second: maps (C = 2) */
    OS_CHECK_EQ_U32(os_spdo_rx_state(&n.s, 0u, NULL), RXD_LIVE);
    tbs_boot(); /* C = 3: the middle frame confirms without mapping */
    tbs_defaults(&n, 0u);
    n.cfg.rx[0].confirm_frames = 3u;
    os_spdo_init(&n.s, &n.cfg);
    tbs_sync(&n);
    OS_CHECK_EQ_U32(n.s.rx[0].confirm_n, 1u);
    tbs_adv(TBS_PASS_US);
    tbs_pdata_ideal(&f, &n, 1u);
    OS_CHECK_EQ_U32(tbs_feed(&n, &f), OS_REJ_NONE);
    OS_CHECK_EQ_U32(os_spdo_rx_state(&n.s, 0u, NULL), RXD_SAFE);
    tbs_adv(TBS_PASS_US);
    tbs_pdata_ideal(&f, &n, 1u);
    OS_CHECK_EQ_U32(tbs_feed(&n, &f), OS_REJ_NONE);
    OS_CHECK_EQ_U32(os_spdo_rx_state(&n.s, 0u, NULL), RXD_LIVE);
}

OS_TEST(OST_SPDO_26)
{
    tbs_node_t n;
    os_frame_t f;
    uint32_t sct;
    tbs_boot();
    tbs_defaults(&n, 0u);
    os_spdo_init(&n.s, &n.cfg);
    n.cfg.rx[0].sct_ct = 50000u;   /* L = 5 s: above the rule 6 limit of the defaults, so poked */
    n.cfg.rx[0].cycle_ct = 100000u; /* and a cycle that outlasts the gap */
    tbs_sync(&n);
    tbs_live(&n);
    tbs_run_ct(&n, 20000u); /* a gap of 2 s, longer than ct_age_max (1.6384 s) */
    OS_CHECK_EQ_U32(os_spdo_rx_state(&n.s, 0u, NULL), RXD_LIVE); /* SCT 5 s: still LIVE */
    sct = n.s.rx[0].sct_deadline_us;
    tbs_pdata_ideal(&f, &n, 1u);
    OS_CHECK_EQ_U32(tbs_feed(&n, &f), OS_REJ_NONE); /* baseline again */
    OS_CHECK_EQ_U32(n.s.rx[0].confirm_n, 1u);
    OS_CHECK_EQ_U32(n.s.rx[0].sct_deadline_us, sct); /* SCT not restarted before it maps */
    tbs_adv(TBS_PASS_US);
    tbs_pdata_ideal(&f, &n, 1u);
    OS_CHECK_EQ_U32(tbs_feed(&n, &f), OS_REJ_NONE);
    OS_CHECK(n.s.rx[0].sct_deadline_us != sct);
    OS_CHECK_EQ_U32(os_spdo_rx_state(&n.s, 0u, NULL), RXD_LIVE);
}

/** Replay test body for one refresh period. Args: p_ct refresh period in CT, frames per wrap. */
static void replay_after_wrap(uint32_t p_ct, uint32_t frames)
{
    tbs_node_t n;
    os_frame_t rec;
    os_frame_t f;
    uint32_t k;
    tbs_boot();
    tbs_defaults(&n, 0u);
    os_spdo_init(&n.s, &n.cfg);
    n.cfg.rx[0].cycle_ct = 20000000u; /* the sync cycle is not the subject here */
    tbs_sync(&n);
    tbs_live(&n);
    tbs_run_ct(&n, p_ct);
    tbs_pdata_ideal(&rec, &n, 1u);
    OS_CHECK_EQ_U32(tbs_feed(&n, &rec), OS_REJ_NONE);
    for (k = 0u; k < frames; k++) { /* the link goes on for one CT wrap, 65 to 131 frames */
        tbs_run_ct(&n, p_ct);
        tbs_pdata_ideal(&f, &n, 1u);
        OS_CHECK_EQ_U32(tbs_feed(&n, &f), OS_REJ_NONE);
    }
    tbs_run_ct(&n, 65536u - frames * p_ct); /* now exactly one wrap after the recording */
    OS_CHECK_EQ_U32(tbs_feed(&n, &rec), OS_REJ_SEQ); /* d is 190 or 125: far above W = 16 */
}

OS_TEST(OST_SPDO_27)
{
    tbs_node_t n;
    os_frame_t r1;
    os_frame_t r2;
    replay_after_wrap(1000u, 65u); /* P = 100 ms: 65 frames in one wrap */
    replay_after_wrap(500u, 131u); /* P = 50 ms: 131 frames */
    tbs_boot();
    tbs_defaults(&n, 0u);
    os_spdo_init(&n.s, &n.cfg);
    n.cfg.rx[0].cycle_ct = 20000000u;
    tbs_sync(&n);
    tbs_live(&n);
    tbs_run_ct(&n, 1000u);
    tbs_pdata_ideal(&r1, &n, 1u);
    tbs_adv(TBS_PASS_US);
    tbs_pdata_ideal(&r2, &n, 1u);
    OS_CHECK_EQ_U32(tbs_feed(&n, &r1), OS_REJ_NONE);
    OS_CHECK_EQ_U32(tbs_feed(&n, &r2), OS_REJ_NONE);
    tbs_run_ct(&n, 65536u - 5u); /* silence for one wrap: SCT and the age rule reset the base */
    tbs_adv(TBS_PASS_US);
    OS_CHECK_EQ_U32(os_spdo_rx_state(&n.s, 0u, NULL), RXD_SAFE);
    OS_CHECK_EQ_U32(tbs_feed(&n, &r1), OS_REJ_NONE); /* a replayed pair after a base reset */
    OS_CHECK_EQ_U32(tbs_feed(&n, &r2), OS_REJ_NONE); /* passes: the residual stated in 2.5 */
    OS_CHECK_EQ_U32(os_spdo_rx_state(&n.s, 0u, NULL), RXD_LIVE);
}

OS_TEST(OST_SPDO_39)
{
    tbs_node_t n;
    os_frame_t f;
    uint32_t k;
    uint32_t max = OS_DERIVED_MAX_DELAY_CT;
    uint16_t ct = 100u;
    live_node(&n);
    n.s.rx[0].last_ct = 99u;
    for (k = 1u; k <= 20u; k++) { /* 1/10 window steps up to twice the maximum */
        uint32_t d = (k * max) / 10u;
        os_rej_t want = (d <= max) ? OS_REJ_NONE : OS_REJ_LATE;
        ref_to(&n, ct, (uint16_t)d);
        pframe(&f, &n, ct);
        OS_CHECK_EQ_U32(tbs_feed(&n, &f), want);
        if (want == OS_REJ_NONE) {
            ct++;
        } else {
            n.seq--; /* a rejected frame does not consume a sequence number */
        }
    }
    ref_to(&n, ct, 1u); /* the lower boundary: min is accepted */
    pframe(&f, &n, ct);
    OS_CHECK_EQ_U32(tbs_feed(&n, &f), OS_REJ_NONE);
    OS_CHECK_EQ_U32(os_stat_get(OS_REJ_EARLY), 0u);
}

OS_TEST(OST_SPDO_41)
{
    tbs_node_t n;
    os_frame_t f;
    uint32_t x = 2463534242u;
    uint32_t k;
    uint32_t sct;
    uint32_t total;
#ifdef OS_BE_TEST
    total = 3000u;
#else
    total = 200000u;
#endif
    tbs_boot();
    tbs_node(&n, 0u);
    os_spdo_enter_op(&n.s, tbs_now);
    sct = n.s.rx[0].sct_deadline_us;
    for (k = 0u; k < total; k++) {
        uint8_t i;
        x ^= x << 13; /* xorshift32 */
        x ^= x >> 17;
        x ^= x << 5;
        tbs_pf(&f, &n, (uint8_t)(x & 0x3Fu), (uint16_t)(x >> 8), (uint8_t)(x >> 3),
               (uint16_t)(x >> 5), (uint8_t)(x >> 11), (uint8_t)(x >> 13), (uint8_t)x);
        f.adr = ((x & 7u) == 0u) ? TBS_SADR_B : (uint16_t)((x >> 10) & 0x3FFu);
        f.le = ((x & 0x300u) == 0u) ? (uint8_t)(x >> 24) : 9u;
        for (i = 0u; i < OS_FRAME_PAYLOAD_MAX; i++) {
            f.db[i] = (uint8_t)(x >> (i % 24u));
        }
        (void)tbs_feed(&n, &f);
    }
    OS_CHECK_EQ_U32(n.s.rx[0].sct_deadline_us, sct); /* no SCT restart by garbage */
    OS_CHECK_EQ_U32(os_spdo_rx_state(&n.s, 0u, NULL), RXD_SAFE);
    OS_CHECK(os_stat_get(OS_REJ_ADDR) + os_stat_get(OS_REJ_TYPE) + os_stat_get(OS_REJ_LENGTH) > 0u);
    OS_CHECK_EQ_U32(os_stat_get(OS_REJ_INTERNAL), 0u);
}
