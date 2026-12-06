/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * test_os_spdo_sync.c: tests of the time synchronisation: ideal link, delay window of the TRes,
 * lost sets and the cycle, ignored TRes in Wait ts and Wait td, two nodes starting together.
 * Test ids: OST-SPDO-13 to 16, 14B, 21 (OST-SPDO-40 waits for the bench: 1.4 peer).
 */
#include "../src/os_spdo_priv.h" /* the Rx flag bits of the engine */
#include "os_test.h"
#include "tb_frame.h"
#include "tb_spdo.h"

OS_SUITE(os_spdo_sync);

OS_TEST(OST_SPDO_13)
{
    tbs_node_t n;
    os_frame_t f;
    tbs_boot();
    tbs_node(&n, 0u);
    tbs_sync(&n);
    OS_CHECK_EQ_U32(n.s.rx[0].ts_state, TS_WAIT_TS);
    OS_CHECK_EQ_U32(os_spdo_rx_sync_ok(&n.s, 0u), 1u);
    OS_CHECK_EQ_U32(n.s.rx[0].ref_c, n.s.rx[0].t0[0] + OS_SPDO_BEST_CASE_CT);
    OS_CHECK_EQ_U32(n.s.rx[0].ref_p, (uint16_t)(n.s.rx[0].t0[0] + n.leg + n.off)); /* TRes CT */
    OS_CHECK(tbs_build_until(&n, &f, 0x30u, 40u) != 0);
    OS_CHECK_EQ_U32(f.id6 & 1u, 1u); /* our Tx now carries valid 1 */
}

/** TReq built, the answer (ct_hi XORed with ct_hi_xor) after delay CT: returns the feed result. */
static os_rej_t answer_xor(tbs_node_t *n, uint32_t delay, uint8_t ct_hi_xor)
{
    os_frame_t f;
    os_frame_t q;
    tbs_boot();
    tbs_node(n, 0u);
    os_spdo_enter_op(&n->s, tbs_now);
    tbs_pdata_ideal(&f, n, 1u);
    (void)tbs_feed(n, &f);
    if (tbs_build_until(n, &q, 0x32u, 40u) == 0) {
        return OS_REJ_INTERNAL;
    }
    tbs_adv(delay * OS_CT_US - (os_spdo_ct() - q.ct) * OS_CT_US); /* exactly delay CT since t0 */
    tbs_pf(&f, n, 0x35u, 1234u, q.tr, TBS_SADR_A, n->seq, ct_hi_xor, 0x40u);
    return tbs_feed(n, &f);
}

/** As answer_xor with the right ct_hi. */
static os_rej_t answer_after(tbs_node_t *n, uint32_t delay)
{
    return answer_xor(n, delay, 0u);
}

OS_TEST(OST_SPDO_14)
{
    tbs_node_t n;
    OS_CHECK_EQ_U32(answer_after(&n, OS_SPDO_MIN_DELAY_CT - 1u), OS_REJ_EARLY); /* min - 1 */
    OS_CHECK_EQ_U32(os_spdo_rx_sync_ok(&n.s, 0u), 0u);
    OS_CHECK_EQ_U32(n.s.rx[0].ts_state, TS_REQ); /* sync failure: a new set at once */
    OS_CHECK_EQ_U32(n.s.rx[0].safe_cause, SAFE_SYNC_FAIL);
    OS_CHECK_EQ_U32(answer_after(&n, OS_SPDO_MIN_DELAY_CT), OS_REJ_NONE); /* min */
    OS_CHECK_EQ_U32(os_spdo_rx_sync_ok(&n.s, 0u), 1u);
    OS_CHECK_EQ_U32(answer_after(&n, OS_DERIVED_MAX_DELAY_CT), OS_REJ_NONE); /* max */
    OS_CHECK_EQ_U32(os_spdo_rx_sync_ok(&n.s, 0u), 1u);
    /* max + 1: ignored for sync (TR counted); no reference yet, so the frame is not usable */
    OS_CHECK_EQ_U32(answer_after(&n, OS_DERIVED_MAX_DELAY_CT + 1u), OS_REJ_NOT_SYNCED);
    OS_CHECK_EQ_U32(os_spdo_rx_sync_ok(&n.s, 0u), 0u);
    OS_CHECK_EQ_U32(n.s.rx[0].ts_state, TS_REQ); /* ignored: state unchanged */
    OS_CHECK_EQ_U32(os_stat_get(OS_REJ_TR), 1u);
}

/* A TRes whose ct_hi is not the high byte of its CT is rejected before the sync step: the time
 * reference and the sync state stay as they were; the same TRes with the right byte syncs. */
OS_TEST(OST_SPDO_14B)
{
    tbs_node_t n;
    OS_CHECK_EQ_U32(answer_xor(&n, OS_SPDO_MIN_DELAY_CT, 1u), OS_REJ_CT_HI);
    OS_CHECK_EQ_U32(os_stat_get(OS_REJ_CT_HI), 1u);
    OS_CHECK_EQ_U32(os_spdo_rx_sync_ok(&n.s, 0u), 0u);
    OS_CHECK_EQ_U32(n.s.rx[0].ts_state, TS_REQ); /* no answer taken: the set is still open */
    OS_CHECK_EQ_U32(n.s.rx[0].flags & OS_SPDO_RXF_REF_VALID, 0u); /* no time reference */
    OS_CHECK_EQ_U32(n.s.rx[0].ref_p, 0u);
    OS_CHECK_EQ_U32(n.s.rx[0].ref_c, 0u);
    OS_CHECK_EQ_U32(os_stat_get(OS_REJ_TR), 0u);
    OS_CHECK_EQ_U32(answer_after(&n, OS_SPDO_MIN_DELAY_CT), OS_REJ_NONE); /* a fresh node */
    OS_CHECK_EQ_U32(os_spdo_rx_sync_ok(&n.s, 0u), 1u);
}

OS_TEST(OST_SPDO_15)
{
    tbs_node_t n;
    os_frame_t f;
    uint8_t want = 0u;
    uint32_t k;
    uint32_t treqs = 0u;
    os_safe_cause_t why;
    tbs_boot();
    tbs_node(&n, 0u);
    os_spdo_enter_op(&n.s, tbs_now);
    tbs_pdata_ideal(&f, &n, 1u);
    (void)tbs_feed(&n, &f); /* starts the cycle: 20,000 CT */
    for (k = 0u; k < 38000u && os_spdo_rx_state(&n.s, 0u, &why) != RXD_OFF; k++) {
        if (tbs_build(&n, &f) != 0 && (f.id6 & 0x3Eu) == 0x32u) {
            OS_CHECK_EQ_U32(f.tr, want); /* sets repeat; tr_base advances by m per set */
            want = (uint8_t)((want + 1u) & 0x3Fu);
            treqs++;
        }
        tbs_passes(&n, 1u);
        if (n.s.rx[0].safe_cause == (uint8_t)SAFE_SYNC_FAIL) {
            break;
        }
    }
    OS_CHECK(treqs >= 8u);
    OS_CHECK_EQ_U32(os_spdo_rx_state(&n.s, 0u, &why), RXD_SAFE);
    OS_CHECK_EQ_U32(why, SAFE_SYNC_FAIL);
    OS_CHECK(os_spdo_ct() >= OS_DERIVED_CYCLE_CT); /* at the deadline, not before */
    OS_CHECK_EQ_U32(n.s.rx[0].ts_state, TS_REQ);
    OS_CHECK(tbs_build_until(&n, &f, 0x32u, 3u) != 0); /* a new set starts at once */
}

OS_TEST(OST_SPDO_16)
{
    tbs_node_t n;
    os_frame_t f;
    uint16_t ref_p;
    tbs_boot();
    tbs_node(&n, 0u);
    tbs_sync(&n); /* Wait ts */
    ref_p = n.s.rx[0].ref_p;
    tbs_adv(TBS_PASS_US);
    tbs_pf(&f, &n, 0x35u, (uint16_t)(os_spdo_ct() + n.off), 0u, TBS_SADR_A, n.seq, 0u, 0x40u);
    n.seq++;
    (void)tbs_feed(&n, &f);
    OS_CHECK_EQ_U32(n.s.rx[0].ts_state, TS_WAIT_TS);
    OS_CHECK_EQ_U32(n.s.rx[0].ref_p, ref_p);
    tbs_boot(); /* Wait td: td = 500 CT, the set gets no answer */
    tbs_defaults(&n, 0u);
    n.cfg.rx[0].td_ct = 500u;
    os_spdo_init(&n.s, &n.cfg);
    os_spdo_enter_op(&n.s, tbs_now);
    tbs_pdata_ideal(&f, &n, 1u);
    (void)tbs_feed(&n, &f);
    while (n.s.rx[0].ts_state != (uint8_t)TS_WAIT_TD) {
        (void)tbs_build(&n, &f);
        tbs_passes(&n, 1u);
    }
    tbs_pf(&f, &n, 0x35u, 4321u, 0u, TBS_SADR_A, n.seq, 0u, 0x40u);
    (void)tbs_feed(&n, &f);
    OS_CHECK_EQ_U32(n.s.rx[0].ts_state, TS_WAIT_TD);
    OS_CHECK_EQ_U32(os_spdo_rx_sync_ok(&n.s, 0u), 0u);
    tbs_run_ct(&n, 600u);
    OS_CHECK_EQ_U32(n.s.rx[0].ts_state, TS_REQ); /* td elapsed: the next set */
    OS_CHECK_EQ_U32(n.s.rx[0].m_sent, 0u);
}

/* ---- two nodes on a simulated link (OST-SPDO-21) ---- */
#define NET_Q 64u
typedef struct {
    uint32_t at_us;
    uint8_t to;
    uint8_t used;
    uint16_t len;
    uint8_t dg[TB_MAX];
} net_item_t;
static net_item_t net[NET_Q];

/** Encode a frame built by node `from` and queue it for the other node. */
static void net_send(uint8_t from, const os_frame_t *f, uint32_t leg_us)
{
    uint8_t k;
    os_frame_t g;
    uint8_t dg[TB_MAX];
    uint16_t len;
    OS_CHECK_EQ_U32(tbs_roundtrip(f, dg, &len, &g), OS_REJ_NONE);
    for (k = 0u; k < NET_Q; k++) {
        if (net[k].used == 0u) {
            uint16_t i;
            net[k].used = 1u;
            net[k].to = (uint8_t)(1u - from);
            net[k].at_us = tbs_now + leg_us;
            net[k].len = len;
            for (i = 0u; i < len; i++) {
                net[k].dg[i] = dg[i];
            }
            return;
        }
    }
    OS_CHECK(0);
}

OS_TEST(OST_SPDO_21)
{
    tbs_node_t n[2];
    uint32_t leg_us = 240u * OS_CT_US;
    uint32_t p;
    uint8_t k;
    uint8_t live_at = 0u;
    tbs_boot();
    tbs_node(&n[0], 0u);
    tbs_node(&n[1], 1u);
    for (k = 0u; k < NET_Q; k++) {
        net[k].used = 0u;
    }
    os_spdo_enter_op(&n[0].s, tbs_now);
    os_spdo_enter_op(&n[1].s, tbs_now); /* the same pass */
    for (p = 0u; p < 800u; p++) { /* 0.4 s */
        for (k = 0u; k < 2u; k++) {
            os_frame_t f;
            uint8_t t;
            uint8_t j;
            os_spdo_tick(&n[k].s, tbs_now);
            while (os_spdo_tx_build(&n[k].s, &f, &t, tbs_now) != 0) {
                net_send(k, &f, leg_us);
            }
            for (j = 0u; j < NET_Q; j++) {
                if (net[j].used != 0u && net[j].to == k && OS_TIME_REACHED(tbs_now, net[j].at_us)) {
                    os_frame_t g;
                    net[j].used = 0u;
                    OS_CHECK_EQ_U32(os_frame_decode(net[j].dg, net[j].len, tb_ctx(), &g),
                                    OS_REJ_NONE);
                    (void)os_spdo_rx(&n[k].s, &g, tbs_now);
                }
            }
        }
        if (live_at == 0u && os_spdo_rx_state(&n[0].s, 0u, NULL) == RXD_LIVE &&
            os_spdo_rx_state(&n[1].s, 0u, NULL) == RXD_LIVE) {
            live_at = 1u;
            break;
        }
        tbs_adv(TBS_PASS_US);
    }
    OS_CHECK_EQ_U32(live_at, 1u); /* no deadlock: both LIVE within 0.4 s */
}

/*
 * OST-SPDO-42X (V1, found by X1): a TRes copy that arrives after the consumer left Wait ts, or
 * whose TR is of no request of the current set, is ignored for sync but its data are used. The
 * node has a valid reference and LIVE data; before the fix the copy was dropped as stale and
 * one periodic data frame per sync cycle was lost.
 */
OS_TEST(OST_SPDO_42X)
{
    tbs_node_t n;
    os_frame_t f;
    const uint8_t *d;
    uint8_t live = 0u;
    uint32_t tr_before;
    tbs_boot();
    tbs_node(&n, 0u);
    tbs_sync(&n);
    tbs_live(&n);
    n.s.rx[0].ts_state = (uint8_t)TS_REQ; /* Wait ts over: a new set, none sent yet */
    n.s.rx[0].m_sent = 0u;
    tr_before = os_stat_get(OS_REJ_TR);
    tbs_adv(TBS_PASS_US);
    tbs_pdata_ideal(&f, &n, 1u);
    f.id6 = 0x35u; /* TRes copy of the earlier answer */
    f.cls = (uint8_t)OS_FT_SPDO_TRES;
    f.tadr = TBS_SADR_A;
    f.tr = 9u;
    f.db[0] = 0x77u;
    OS_CHECK_EQ_U32(tbs_feed(&n, &f), OS_REJ_NONE);
    OS_CHECK_EQ_U32(os_stat_get(OS_REJ_TR), tr_before + 1u); /* counted, not hidden */
    OS_CHECK_EQ_U32(os_spdo_rx_sync_ok(&n.s, 0u), 1u);       /* the reference is untouched */
    d = os_spdo_rx_get(&n.s, 0u, &live);
    OS_CHECK_EQ_U32(live, 1u);
    OS_CHECK_EQ_U32(d[0], 0x77u); /* the data of the copy reached the application */
}
