/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * test_os_spdo_tx.c: tests of the Tx producer: frame types, TR, TRes answers, event frames,
 * connection valid bit, immediate build, same-tick skip.
 * Test ids: OST-SPDO-01 to 06, 28 to 32 (and the guards of the Tx API).
 */
#include "os_test.h"
#include "tb_frame.h"
#include "tb_spdo.h"
#include "../src/os_spdo_priv.h"

OS_SUITE(os_spdo_tx);

/** Roundtrip a built frame through os_frame and check the ID byte on the wire. */
static void wire_id(const os_frame_t *f, uint8_t id_byte)
{
    uint8_t dg[TB_MAX];
    uint16_t len;
    os_frame_t g;
    OS_CHECK_EQ_U32(tbs_roundtrip(f, dg, &len, &g), OS_REJ_NONE);
    OS_CHECK_EQ_U32(dg[1], id_byte);
    OS_CHECK_EQ_U32(g.id6, f->id6);
    OS_CHECK_EQ_U32(g.ct, f->ct);
    OS_CHECK_EQ_U32(g.tr, f->tr);
    OS_CHECK_EQ_U32(g.tadr, f->tadr);
}

/** Start a role A node in OP and let it see one peer frame so its Rx is in REQ. */
static void to_req(tbs_node_t *n)
{
    os_frame_t f;
    tbs_node(n, 0u);
    os_spdo_enter_op(&n->s, tbs_now);
    tbs_pdata_ideal(&f, n, 1u);
    (void)tbs_feed(n, &f);
}

OS_TEST(OST_SPDO_01)
{
    tbs_node_t n;
    os_frame_t f;
    os_frame_t q;
    tbs_boot();
    tbs_node(&n, 0u);
    os_spdo_enter_op(&n.s, tbs_now);
    OS_CHECK(tbs_build(&n, &f) != 0); /* first frame at once: Data_Only, valid bit 0 */
    OS_CHECK_EQ_U32(f.id6, 0x30u);
    wire_id(&f, 0xC0u);
    tbs_adv(TBS_PASS_US);
    tbs_pdata_ideal(&q, &n, 1u);
    (void)tbs_feed(&n, &q); /* the Rx goes to REQ */
    OS_CHECK(tbs_build_until(&n, &f, 0x32u, 10u) != 0); /* TReq, valid bit 0 */
    OS_CHECK_EQ_U32(f.id6, 0x32u);
    wire_id(&f, 0xC8u);
    tbs_pf(&q, &n, 0x32u, 10u, 5u, TBS_SADR_A, n.seq, 0u, 0x40u);
    OS_CHECK_EQ_U32(tbs_feed(&n, &q), OS_REJ_NOT_SYNCED);
    OS_CHECK(tbs_build_until(&n, &f, 0x34u, 10u) != 0); /* TRes */
    OS_CHECK_EQ_U32(f.id6, 0x34u);
    wire_id(&f, 0xD0u);
    tbs_pf(&q, &n, 0x36u, 11u, 0u, 0u, n.seq, 0u, 0x40u); /* reserved 0xD8 on Rx */
    OS_CHECK_EQ_U32(tbs_feed(&n, &q), OS_REJ_TYPE);
    OS_CHECK_EQ_U32(os_stat_get(OS_REJ_TYPE), 1u);
    tbs_boot();
    tbs_node(&n, 0u);
    tbs_sync(&n);
    OS_CHECK(tbs_build_until(&n, &f, 0x30u, 40u) != 0); /* valid bit 1 once synced */
    OS_CHECK_EQ_U32(f.id6, 0x31u);
    wire_id(&f, 0xC4u);
}

OS_TEST(OST_SPDO_02)
{
    tbs_node_t n;
    os_frame_t f;
    tbs_boot();
    tbs_node(&n, 0u);
    os_spdo_enter_op(&n.s, tbs_now);
    tbs_adv(3000u);
    OS_CHECK(tbs_build(&n, &f) != 0);
    OS_CHECK_EQ_U32(f.tr, 0u);
    OS_CHECK_EQ_U32(f.tadr, 0u);
    OS_CHECK_EQ_U32(f.le, 12u);
    OS_CHECK_EQ_U32(f.ct, os_spdo_ct());
    OS_CHECK_EQ_U32(f.adr, TBS_SADR_A);
    OS_CHECK_EQ_U32(f.cls, OS_FT_SPDO_DATA);
    tbs_node(&n, 1u); /* role B sends CMD: 9 byte payload */
    os_spdo_enter_op(&n.s, tbs_now);
    tbs_adv(3000u);
    OS_CHECK(tbs_build(&n, &f) != 0);
    OS_CHECK_EQ_U32(f.le, 9u);
}

OS_TEST(OST_SPDO_03)
{
    tbs_node_t n;
    os_frame_t f;
    os_frame_t g;
    tbs_boot();
    to_req(&n);
    OS_CHECK(tbs_build_until(&n, &f, 0x32u, 10u) != 0);
    OS_CHECK_EQ_U32(f.tadr, TBS_SADR_B); /* producer SADR */
    OS_CHECK_EQ_U32(f.tr, OS_SPDO_M_TREQ); /* enter_op moved tr_base on by m */
    OS_CHECK_EQ_U32(n.s.rx[0].t0[0], f.ct);
    tbs_passes(&n, 1u);
    OS_CHECK(tbs_build_until(&n, &g, 0x32u, 10u) != 0);
    OS_CHECK_EQ_U32(g.tr, OS_SPDO_M_TREQ + 1u); /* m = 2: second TReq of the set */
    OS_CHECK_EQ_U32(n.s.rx[0].t0[1], g.ct);
    OS_CHECK_EQ_U32(n.s.rx[0].ts_state, TS_WAIT_RES);
    OS_CHECK_EQ_U32(n.s.tx[0].treq_tadr, TBS_SADR_B);
}

OS_TEST(OST_SPDO_04)
{
    tbs_node_t n;
    os_frame_t f;
    os_frame_t q;
    uint8_t seen = 0u;
    uint32_t k;
    tbs_boot();
    tbs_defaults(&n, 0u);
    n.cfg.rx[0].ts_ct = 8000u; /* keep our own TReq out of the way */
    os_spdo_init(&n.s, &n.cfg);
    tbs_sync(&n);
    tbs_live(&n);
    tbs_adv(TBS_PASS_US);
    tbs_pf(&q, &n, 0x33u, (uint16_t)(os_spdo_ct() - n.leg + n.off), 5u, TBS_SADR_A, n.seq, 0u,
           0x40u);
    n.seq++;
    OS_CHECK_EQ_U32(tbs_feed(&n, &q), OS_REJ_NONE);
    for (k = 0u; k < 4000u; k++) { /* 2 s of passes: three TRes at P = 100 ms, then Data_Only */
        if (tbs_build(&n, &f) != 0 && f.id6 == 0x35u) {
            OS_CHECK_EQ_U32(f.tadr, TBS_SADR_B);
            OS_CHECK_EQ_U32(f.tr, 5u);
            seen++;
        }
        tbs_passes(&n, 1u);
        if (k % 150u == 0u) { /* keep the link alive: peer frames */
            tbs_pdata_ideal(&q, &n, 1u);
            (void)tbs_feed(&n, &q);
        }
    }
    OS_CHECK_EQ_U32(seen, 3u);
    OS_CHECK(tbs_build_until(&n, &f, 0x30u, 400u) != 0);
}

OS_TEST(OST_SPDO_05)
{
    tbs_node_t n;
    os_frame_t f;
    os_frame_t q;
    uint8_t want = 4u; /* enter_op moved tr_base on by m = 4 */
    uint32_t seen = 0u;
    uint32_t k;
    tbs_boot();
    tbs_defaults(&n, 0u);
    n.cfg.rx[0].m = 4u;
    n.cfg.rx[0].max_ts = 20u; /* short wait: 70 requests in a short run */
    os_spdo_init(&n.s, &n.cfg);
    os_spdo_enter_op(&n.s, tbs_now);
    tbs_pdata_ideal(&q, &n, 1u);
    (void)tbs_feed(&n, &q);
    for (k = 0u; k < 6000u && seen < 70u; k++) {
        if (tbs_build(&n, &f) != 0 && f.id6 == 0x32u) {
            OS_CHECK_EQ_U32(f.tr, want); /* 4..63 then wraps to 0 (6 bit) */
            want = (uint8_t)((want + 1u) & 0x3Fu);
            seen++;
        }
        tbs_passes(&n, 1u);
    }
    OS_CHECK_EQ_U32(seen, 70u);
    OS_CHECK_EQ_U32(want, 10u); /* (4 + 70) mod 64 */
}

OS_TEST(OST_SPDO_06)
{
    tbs_node_t n;
    os_frame_t f;
    tbs_boot();
    tbs_node(&n, 0u);
    os_spdo_enter_op(&n.s, tbs_now);
    OS_CHECK(tbs_build(&n, &f) != 0);
    OS_CHECK_EQ_U32(f.id6 & 1u, 0u); /* bound Rx not synced */
    OS_CHECK_EQ_U32(os_spdo_i_cvalid(&n.s, 0u), 0u);
    tbs_boot();
    tbs_node(&n, 0u);
    tbs_sync(&n);
    OS_CHECK_EQ_U32(os_spdo_i_cvalid(&n.s, 0u), 1u);
    OS_CHECK(tbs_build_until(&n, &f, 0x30u, 40u) != 0);
    OS_CHECK_EQ_U32(f.id6 & 1u, 1u);
    tbs_boot();
    tbs_defaults(&n, 0u);
    n.cfg.rx[0].sadr = 0u; /* no Rx bound: bit 1 */
    os_spdo_init(&n.s, &n.cfg);
    os_spdo_enter_op(&n.s, tbs_now);
    OS_CHECK(tbs_build(&n, &f) != 0);
    OS_CHECK_EQ_U32(f.id6 & 1u, 1u);
    OS_CHECK_EQ_U32(os_spdo_i_treq_rx(&n.s, 0u) == NULL, 1u);
    n.cfg.rx[0].sadr = TBS_SADR_B; /* an Rx bound to another Tx does not count for this one */
    n.cfg.rx[0].tx_no = 1u;
    OS_CHECK_EQ_U32(os_spdo_i_cvalid(&n.s, 0u), 1u);
    OS_CHECK_EQ_U32(os_spdo_i_treq_rx(&n.s, 0u) == NULL, 1u);
    n.cfg.rx[0].tx_no = 0u; /* a full set (poked state): no further TReq, no array overrun */
    n.s.rx[0].ts_state = (uint8_t)TS_REQ;
    OS_CHECK(os_spdo_i_treq_rx(&n.s, 0u) != NULL);
    n.s.rx[0].m_sent = n.cfg.rx[0].m;
    OS_CHECK(os_spdo_i_treq_rx(&n.s, 0u) == NULL);
}

OS_TEST(OST_SPDO_28)
{
    tbs_node_t n;
    os_frame_t f;
    os_frame_t q;
    tbs_boot();
    to_req(&n);
    tbs_pf(&q, &n, 0x33u, 20u, 7u, TBS_SADR_A, n.seq, 0u, 0x40u);
    (void)tbs_feed(&n, &q);
    OS_CHECK_EQ_U32(n.s.tx[0].tres_tr, 7u);
    OS_CHECK_EQ_U32(n.s.tx[0].tres_left, 3u);
    tbs_pf(&q, &n, 0x33u, 21u, 9u, TBS_SADR_A, (uint8_t)(n.seq + 1u), 0u, 0x40u);
    (void)tbs_feed(&n, &q); /* second TReq while answering: ignored */
    OS_CHECK_EQ_U32(n.s.tx[0].tres_tr, 7u);
    OS_CHECK_EQ_U32(n.s.tx[0].tres_left, 3u);
    tbs_pf(&q, &n, 0x33u, 22u, 9u, 0x77u, (uint8_t)(n.seq + 2u), 0u, 0x40u);
    (void)tbs_feed(&n, &q); /* addressed to another SADR: ignored */
    OS_CHECK_EQ_U32(n.s.tx[0].tres_tr, 7u);
    OS_CHECK(tbs_build_until(&n, &f, 0x34u, 4u) != 0);
    OS_CHECK_EQ_U32(n.s.tx[0].tres_left, 2u);
}

OS_TEST(OST_SPDO_29)
{
    tbs_node_t n;
    os_frame_t f;
    os_frame_t q;
    uint8_t order[5];
    uint8_t k = 0u;
    uint32_t p;
    tbs_boot();
    to_req(&n); /* our own TReq is due (Rx in REQ) */
    tbs_pf(&q, &n, 0x33u, 20u, 7u, TBS_SADR_A, n.seq, 0u, 0x40u);
    (void)tbs_feed(&n, &q);
    for (p = 0u; p < 5000u && k < 5u; p++) {
        if (tbs_build(&n, &f) != 0 && (f.id6 & 0x3Eu) != 0x30u) {
            order[k++] = (uint8_t)(f.id6 & 0x3Eu);
        }
        tbs_passes(&n, 1u);
    }
    OS_CHECK_EQ_U32(k, 5u); /* three TRes first, then the deferred TReq set of m = 2 */
    OS_CHECK_EQ_U32(order[0], 0x34u);
    OS_CHECK_EQ_U32(order[1], 0x34u);
    OS_CHECK_EQ_U32(order[2], 0x34u);
    OS_CHECK_EQ_U32(order[3], 0x32u);
    OS_CHECK_EQ_U32(order[4], 0x32u);
}

OS_TEST(OST_SPDO_30)
{
    tbs_node_t n;
    os_frame_t f;
    uint8_t app[OS_SPDO_APP_MAX] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
    tbs_boot();
    tbs_node(&n, 1u); /* CMD: 7 app bytes on the wire */
    os_spdo_enter_op(&n.s, tbs_now);
    OS_CHECK(tbs_build(&n, &f) != 0);
    tbs_passes(&n, 2u);
    OS_CHECK(tbs_build(&n, &f) == 0); /* nothing due */
    os_spdo_tx_put(&n.s, 0u, app);
    OS_CHECK(tbs_build(&n, &f) != 0); /* changed byte: event frame in the next call */
    OS_CHECK_EQ_U32(f.db[0], 1u);
    OS_CHECK_EQ_U32(f.db[6], 7u);
    tbs_passes(&n, 2u);
    os_spdo_tx_put(&n.s, 0u, app);
    OS_CHECK(tbs_build(&n, &f) == 0); /* unchanged bytes: none */
    app[8] = 99u; /* byte outside the 7 of CMD: not a change */
    os_spdo_tx_put(&n.s, 0u, app);
    OS_CHECK(tbs_build(&n, &f) == 0);
    os_spdo_tx_put(&n.s, 5u, app); /* bad index: ignored */
    OS_CHECK(tbs_build(&n, &f) == 0);
    tbs_run_ct(&n, 1000u); /* refresh deadline: a frame without any change */
    OS_CHECK(tbs_build(&n, &f) != 0);
}

OS_TEST(OST_SPDO_31)
{
    tbs_node_t n;
    os_frame_t f;
    os_frame_t g;
    uint8_t app[OS_SPDO_APP_MAX] = {0, 0, 0, 0, 0, 0, 1, 0, 0, 0};
    tbs_boot();
    tbs_node(&n, 1u);
    os_spdo_enter_op(&n.s, tbs_now);
    OS_CHECK(tbs_build(&n, &f) != 0);
    tbs_passes(&n, 3u);
    os_spdo_tx_put(&n.s, 0u, app); /* STOP bit set */
    OS_CHECK(os_spdo_tx_now(&n.s, 0u, &g, tbs_now) != 0);
    OS_CHECK_EQ_U32(g.db[6], 1u);
    OS_CHECK(os_spdo_ct() != f.ct);
    OS_CHECK_EQ_U32(g.ct, os_spdo_ct());
    OS_CHECK_EQ_U32(g.db[7], (uint8_t)(f.db[7] + 1u)); /* sequence + 1 */
    OS_CHECK_EQ_U32(os_spdo_tx_now(&n.s, 0u, &g, tbs_now), 0u); /* same tick: skipped */
    OS_CHECK_EQ_U32(os_spdo_tx_now(&n.s, 7u, &g, tbs_now), 0u); /* bad index */
}

OS_TEST(OST_SPDO_32)
{
    tbs_node_t n;
    os_frame_t f;
    uint8_t t;
    uint32_t internal;
    tbs_boot();
    tbs_node(&n, 1u);
    os_spdo_enter_op(&n.s, tbs_now);
    OS_CHECK(tbs_build(&n, &f) != 0);
    n.s.tx[0].flags |= 1u; /* data_new again */
    OS_CHECK_EQ_U32(os_spdo_tx_build(&n.s, &f, &t, tbs_now), 0u); /* same CT tick: skipped */
    tbs_adv(100u);
    OS_CHECK_EQ_U32(os_spdo_tx_build(&n.s, &f, &t, tbs_now), 1u); /* next tick: retried */
    internal = os_stat_get(OS_REJ_INTERNAL);
    OS_CHECK_EQ_U32(internal, 0u); /* a same-tick skip is not a fault */
    n.s.tx[0].flags |= 1u;
    /* CT behind the last frame: a clock fault */
    n.s.tx[0].last_tx_ct = (uint16_t)(os_spdo_ct() + 5u);
    OS_CHECK_EQ_U32(os_spdo_tx_build(&n.s, &f, &t, tbs_now), 0u);
    OS_CHECK_EQ_U32(os_stat_get(OS_REJ_INTERNAL), 1u);
}

OS_TEST(OST_SPDO_32B)
{
    tbs_node_t n;
    os_frame_t f;
    uint8_t t;
    tbs_boot();
    tbs_node(&n, 1u);
    OS_CHECK_EQ_U32(os_spdo_tx_build(&n.s, &f, &t, tbs_now), 0u); /* not in OP */
    OS_CHECK_EQ_U32(os_spdo_tx_now(&n.s, 0u, &f, tbs_now), 0u);
    n.cfg.tx[0].sadr = 0u; /* inactive Tx (snapshot already taken: poke the live pointer) */
    os_spdo_enter_op(&n.s, tbs_now);
    OS_CHECK_EQ_U32(os_spdo_tx_build(&n.s, &f, &t, tbs_now), 0u);
    OS_CHECK_EQ_U32(os_spdo_tx_now(&n.s, 0u, &f, tbs_now), 0u);
}

/*
 * OST-SPDO-33X (integration finding): the immediate build of a STOP is always a
 * Data_Only frame, also while the producer answers a time request; the answer keeps its turn.
 */
OS_TEST(OST_SPDO_33X)
{
    tbs_node_t n;
    os_frame_t f;
    os_frame_t g;
    uint8_t t;
    uint8_t app[OS_SPDO_APP_MAX] = {0, 0, 0, 0, 0, 0, 1, 0, 0, 0};
    tbs_boot();
    tbs_node(&n, 1u);
    os_spdo_enter_op(&n.s, tbs_now);
    OS_CHECK(tbs_build(&n, &f) != 0);
    tbs_passes(&n, 3u);
    n.s.tx[0].flags |= 2u; /* answering */
    n.s.tx[0].tres_left = 2u;
    n.s.tx[0].tres_tr = 5u;
    n.s.tx[0].tres_tadr = 77u;
    os_spdo_tx_put(&n.s, 0u, app);
    OS_CHECK(os_spdo_tx_now(&n.s, 0u, &g, tbs_now) != 0);
    OS_CHECK_EQ_U32(g.cls, (uint8_t)OS_FT_SPDO_DATA);
    OS_CHECK_EQ_U32(g.tr, 0u);
    OS_CHECK_EQ_U32(g.tadr, 0u);
    OS_CHECK_EQ_U32(g.db[6], 1u);
    OS_CHECK_EQ_U32(n.s.tx[0].tres_left, 2u);
    OS_CHECK((n.s.tx[0].flags & 2u) != 0u);
    tbs_adv(100u);
    n.s.tx[0].flags |= 1u; /* data_new: the next periodic build is the TRes copy */
    OS_CHECK_EQ_U32(os_spdo_tx_build(&n.s, &g, &t, tbs_now), 1u);
    OS_CHECK_EQ_U32(g.cls, (uint8_t)OS_FT_SPDO_TRES);
    OS_CHECK_EQ_U32(g.tr, 5u);
    OS_CHECK_EQ_U32(n.s.tx[0].tres_left, 1u);
}
