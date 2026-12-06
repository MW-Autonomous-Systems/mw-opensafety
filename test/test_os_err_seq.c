/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * test_os_err_seq.c: error classes "unintended repetition" and "incorrect sequence" of the
 * verification layer (OST-ERR-10 to 17, 17B, 17C). Same bench and pass criteria as test_os_err.c.
 * The replay after a CT wrap is measured by OST-ERR-12.
 */
#include <string.h>

#include "errbench.h"
#include "../src/os_spdo_priv.h" /* the Rx flag bits of the engine */
#include "os_test.h"

OS_SUITE(os_err_seq);

#define PERMS 120u
#define PERM_N 5u
#define CT_WRAP 65536u
#define LE_LOW_BYTE 0xFFu
#define RUN_REPLAY_MS 10000u
#define RUN_NO_TRIP_MS 5000u
#define PEAK_EVERY 100u
#define PEAK_MS 35000u
#define STEP_FRAC 10u
#define DRIFT_FAR_PPM 500000
/* Delay of an ideal frame: the reference is taken from a round trip, so it is 2 legs. */
#define BASE_DELAY_CT (2u * TBS_LEG_CT)

/** Accept the next good frame (it must be mapped). Returns: its datagram length. */
static uint16_t accept(uint8_t *dg)
{
    uint16_t len = eb_next(dg);
    eb_snap_t b;

    eb_snap(&b);
    OS_CHECK_EQ_U32(eb_deliver(dg, len).rej, OS_REJ_NONE);
    OS_CHECK_EQ_U32(eb_mapped(&b), 1u);
    return len;
}

/** Replay of a datagram: it must be rejected with `mask` and leave PC-1 to PC-3 true. */
static void replay(const uint8_t *dg, uint16_t len, uint32_t mask)
{
    eb_snap_t b;
    eb_ev_t ev;

    eb_snap(&b);
    ev = eb_deliver(dg, len);
    eb_pc1(&b, ev);
    eb_pc2(&b, mask);
    eb_pc3(&b);
}

OS_TEST(OST_ERR_10)
{
    uint8_t dg[TB_MAX];
    uint16_t len;

    eb_boot(0u);
    len = accept(dg);
    replay(dg, len, EB_CAUSE(OS_REJ_OLD_CT)); /* at once, same CT */
    eb_pc4();
}

OS_TEST(OST_ERR_11)
{
    static const uint8_t ks[] = {1u, 2u, 5u, 10u, 100u};
    uint8_t dg[TB_MAX];
    uint8_t d2[TB_MAX];
    uint8_t i;

    for (i = 0u; i < sizeof ks; i++) {
        uint8_t j;
        uint16_t len;

        eb_boot(0u);
        len = accept(dg);
        for (j = 0u; j < ks[i]; j++) { /* k newer frames first */
            (void)accept(d2);
        }
        replay(dg, len, EB_CAUSE(OS_REJ_OLD_CT));
        eb_pc4();
    }
}

OS_TEST(OST_ERR_12)
{
    static const int32_t offs[] = {0, -1, 1, -3225, 3225, 3226};
    uint8_t dg[TB_MAX];
    uint8_t i;

    for (i = 0u; i < sizeof offs / sizeof offs[0]; i++) {
        eb_snap_t b;
        eb_ev_t ev;
        uint16_t len;
        uint32_t t0;

        eb_boot(0u);
        eb_fi_on();
        len = accept(dg);
        t0 = tbs_now;
        eb.period_ct = 0u; /* silence after the recorded frame */
        eb_run_us((uint32_t)((int32_t)CT_WRAP + offs[i]) * OS_CT_US);
        OS_CHECK_EQ_U32(tbs_now - t0, (uint32_t)((int32_t)CT_WRAP + offs[i]) * OS_CT_US);
        eb_snap(&b);
        ev = eb_deliver(dg, len);
        /* measured: the node is out of sync and SAFE by now; a replay never reaches the app */
        OS_CHECK(ev.rej != OS_REJ_NONE);
        OS_CHECK_EQ_U32(eb_mapped(&b), 0u);
        OS_CHECK_EQ_U32(eb.n.s.rx[0].data_state, (uint8_t)RXD_SAFE);
    }
}

/** Deliver good frames until the next one has CT `target`; returns its fields untouched. */
static void to_ct(uint16_t target, os_frame_t *f)
{
    uint8_t dg[TB_MAX];
    uint32_t guard;

    for (guard = 0u; guard < CT_WRAP + 2u; guard++) {
        eb_next_fields(f);
        if (f->ct == target) {
            return;
        }
        (void)eb_deliver(dg, eb_bytes(f, dg));
    }
    OS_CHECK(0);
}

OS_TEST(OST_ERR_13)
{
    uint8_t dg[TB_MAX];
    uint8_t keep[TB_MAX];
    uint16_t klen = 0u;
    os_frame_t f;
    uint8_t i;
    static const uint16_t cts[] = {65534u, 65535u, 0u, 1u};

    eb_boot(0u);
    to_ct(cts[0], &f);
    for (i = 0u; i < sizeof cts / sizeof cts[0]; i++) {
        eb_snap_t b;
        uint16_t len = eb_bytes(&f, dg);

        eb_snap(&b);
        OS_CHECK_EQ_U32(eb_deliver(dg, len).rej, OS_REJ_NONE); /* newer across the wrap */
        OS_CHECK_EQ_U32(eb_mapped(&b), 1u);
        if (cts[i] == 65535u) {
            (void)memcpy(keep, dg, len);
            klen = len;
        }
        eb_next_fields(&f);
    }
    replay(keep, klen, EB_CAUSE(OS_REJ_OLD_CT)); /* CT 65535 after 0 and 1 */
    eb_pc4();
}

OS_TEST(OST_ERR_14)
{
    uint8_t i;

    eb_boot(0u);
    eb_fi_on();
    eb_record();
    eb_run(RUN_REPLAY_MS);
    OS_CHECK(eb.rec_n >= RUN_REPLAY_MS / 100u - 1u); /* one frame per 100 ms */
    OS_CHECK_EQ_U32(eb.accepted, eb.sent); /* every frame of the clean run was accepted */
    for (i = 0u; i < 2u; i++) { /* the whole record, twice */
        uint16_t k;

        for (k = 0u; k < eb.rec_n; k++) {
            eb_snap_t b;
            eb_ev_t ev;

            eb_snap(&b);
            ev = eb_deliver(eb.rec[k], eb.rec_len[k]);
            OS_CHECK(ev.rej != OS_REJ_NONE);
            OS_CHECK_EQ_U32(eb_mapped(&b), 0u);
        }
    }
}

OS_TEST(OST_ERR_15)
{
    uint8_t a[TB_MAX];
    uint8_t b2[TB_MAX];
    uint16_t la;
    uint16_t lb;
    eb_snap_t b;

    eb_boot(0u);
    la = eb_next(a);
    lb = eb_next(b2);
    eb_snap(&b);
    OS_CHECK_EQ_U32(eb_deliver(b2, lb).rej, OS_REJ_NONE); /* the later one arrives first */
    OS_CHECK_EQ_U32(eb_mapped(&b), 1u);
    replay(a, la, EB_CAUSE(OS_REJ_OLD_CT));
    OS_CHECK_EQ_U32(eb.n.s.rx[0].data_state, (uint8_t)RXD_LIVE); /* no safe state */
    eb_pc4();
}

/** Next lexicographic permutation of p[0..n-1]. Returns: 0 at the last one. */
static uint8_t next_perm(uint8_t *p, uint8_t n)
{
    uint8_t i = (uint8_t)(n - 1u);
    uint8_t j = (uint8_t)(n - 1u);

    while (i > 0u && p[i - 1u] >= p[i]) {
        i--;
    }
    if (i == 0u) {
        return 0u;
    }
    while (p[j] <= p[i - 1u]) {
        j--;
    }
    {
        uint8_t t = p[i - 1u];

        p[i - 1u] = p[j];
        p[j] = t;
    }
    for (j = (uint8_t)(n - 1u); i < j; i++, j--) {
        uint8_t t = p[i];

        p[i] = p[j];
        p[j] = t;
    }
    return 1u;
}

OS_TEST(OST_ERR_16)
{
    uint8_t p[PERM_N] = {0u, 1u, 2u, 3u, 4u};
    uint32_t perms = 0u;

    eb_boot(0u);
    do {
        uint8_t dg[PERM_N][TB_MAX];
        uint16_t len[PERM_N];
        uint8_t i;
        uint16_t newest = 0u;
        uint16_t last;

        for (i = 0u; i < PERM_N; i++) { /* five frames, CT ascending */
            os_frame_t f;

            eb_next_fields(&f);
            newest = f.ct;
            len[i] = eb_bytes(&f, dg[i]);
        }
        last = eb.n.s.rx[0].last_ct;
        for (i = 0u; i < PERM_N; i++) {
            uint16_t now_ct;

            (void)eb_deliver(dg[p[i]], len[p[i]]);
            now_ct = eb.n.s.rx[0].last_ct;
            OS_CHECK((uint16_t)(now_ct - last) < CT_WRAP / 2u); /* CT never goes backward */
            last = now_ct;
        }
        OS_CHECK_EQ_U32(eb.n.s.rx[0].last_ct, newest); /* the newest CT ended up accepted */
        perms++;
    } while (next_perm(p, PERM_N) != 0u);
    OS_CHECK_EQ_U32(perms, PERMS);
}

/** Frame fields of the next frame whose CT low byte is `low` (earlier frames are accepted). */
static void to_low(uint8_t low, os_frame_t *f)
{
    uint8_t dg[TB_MAX];

    do {
        eb_next_fields(f);
        if ((f->ct & 0xFFu) != low) {
            (void)eb_deliver(dg, eb_bytes(f, dg));
        }
    } while ((f->ct & 0xFFu) != low);
}

/** SF1 of frame a and SF2 of frame g in one datagram. Returns: the length. */
static uint16_t splice(const os_frame_t *a, const os_frame_t *g, uint8_t *dg)
{
    uint8_t dg_g[TB_MAX];
    uint16_t len = eb_bytes(a, dg);
    uint16_t sf2 = (uint16_t)(a->le + 5u + 1u);

    (void)eb_bytes(g, dg_g);
    (void)memcpy(&dg[sf2], &dg_g[sf2], (uint16_t)(len - sf2));
    return len;
}

OS_TEST(OST_ERR_17)
{
    uint8_t k;

    for (k = 0u; k < 2u; k++) { /* k = 0: low CT byte 0xFF (the wrap); k = 1: mid-range */
        uint8_t dg[TB_MAX];
        os_frame_t f;
        os_frame_t g;
        eb_snap_t b;
        eb_ev_t ev;

        eb_boot(0u);
        to_low(k == 0u ? LE_LOW_BYTE : 0x40u, &f);
        eb_next_fields(&g); /* the next real frame: CT one later, next sequence byte */
        g.ct = (uint16_t)(f.ct + 1u);
        g.db[f.le - 2u] = (uint8_t)(f.db[f.le - 2u] + 1u);
        eb_snap(&b);
        ev = eb_deliver(dg, splice(&f, &g, dg));
        /* two real frames differ in the sequence byte, so the sub frame compare catches it */
        eb_pc1(&b, ev);
        eb_pc2(&b, EB_CAUSE(OS_REJ_COMPARE));
        eb_pc3(&b);
    }
}

/*
 * The same splice with byte-equal payloads (no conforming sender makes two such frames, the
 * rolling sequence byte differs): closed by ct_hi, the last payload byte, which is the high
 * byte of the frame's own CT. At the low byte wrap the spliced CT is lo(A) | hi(B), 256 ticks
 * ahead of A, and ct_hi (from A, CRC1) is not its high byte: rejected CT_HI. Mid-range the
 * splice is A itself: accepted with A's CT, never a CT no sender produced.
 */
OS_TEST(OST_ERR_17B)
{
    uint8_t k;

    for (k = 0u; k < 2u; k++) {
        uint8_t dg[TB_MAX];
        os_frame_t f;
        os_frame_t g;
        eb_snap_t b;
        eb_ev_t ev;

        eb_boot(0u);
        to_low(k == 0u ? LE_LOW_BYTE : 0x40u, &f);
        g = f;
        g.ct = (uint16_t)(f.ct + 1u); /* ct_hi stays A's: the payloads are byte-equal */
        eb_snap(&b);
        ev = eb_deliver(dg, splice(&f, &g, dg));
        if (k == 0u) {
            OS_CHECK_EQ_U32(ev.rej, OS_REJ_CT_HI);
            eb_pc1(&b, ev);
            eb_pc2(&b, EB_CAUSE(OS_REJ_CT_HI));
            eb_pc3(&b);
        } else {
            OS_CHECK_EQ_U32(ev.rej, OS_REJ_NONE); /* mid-range: it is frame A */
            OS_CHECK_EQ_U32(eb.n.s.rx[0].last_ct, f.ct);
        }
    }
}

/* Frames of the producer kept for OST-ERR-17C: a full CT wrap of pairs plus the seq period. */
#define SEQ_PERIOD 256u
#define SPLICE_FRAMES_MAX 400u
#define SPLICE_ID_VALID 1u
#define SPLICE_BUILD_PASSES 100000u

static os_frame_t splice_f[SPLICE_FRAMES_MAX];

/** A real CT of the producer? Args: ct, n frames made. Returns: 1 if ct is one of them. */
static uint8_t is_real_ct(uint16_t ct, uint16_t n)
{
    uint16_t i;

    for (i = 0u; i < n; i++) {
        if (splice_f[i].ct == ct) {
            return 1u;
        }
    }
    return 0u;
}

/** Make n frames with the stack's own Tx (role 1 node, unchanged app data). Returns: n made. */
static uint16_t make_frames(uint16_t n)
{
    tbs_node_t p;
    uint16_t m = 0u;
    uint32_t pass;

    tbs_node(&p, 1u);
    os_spdo_enter_op(&p.s, tbs_now);
    for (pass = 0u; pass < SPLICE_BUILD_PASSES && m < n; pass++) {
        if (tbs_build(&p, &splice_f[m]) != 0) {
            splice_f[m].id6 |= SPLICE_ID_VALID;
            splice_f[m].sdn = tb_ctx()->sdn_expect;
            m++;
        }
        eb_adv(TBS_PASS_US);
        os_spdo_tick(&p.s, tbs_now);
    }
    return m;
}

/*
 * The sequence byte repeats every 256 frames: SF1 of frame k and SF2 of frame k + 256 of the
 * stack's own Tx (same sequence byte, app data unchanged, so the payloads differ only in
 * ct_hi). Over more than one full CT wrap of pairs each splice is rejected, or accepted with a
 * CT that is a real CT of the producer. A first real frame is accepted: the bench is live.
 */
OS_TEST(OST_ERR_17C)
{
    uint8_t dg[TB_MAX];
    uint16_t refresh;
    uint16_t pairs;
    uint16_t n;
    uint16_t k;
    uint16_t rejected = 0u;

    eb_boot(0u);
    refresh = (uint16_t)eb.n.cfg.tx[0].refresh_ct;
    pairs = (uint16_t)(CT_WRAP / refresh + 2u);
    OS_CHECK(pairs + SEQ_PERIOD <= SPLICE_FRAMES_MAX);
    n = make_frames((uint16_t)(pairs + SEQ_PERIOD));
    OS_CHECK_EQ_U32(n, pairs + SEQ_PERIOD);
    for (k = 0u; k < pairs; k++) {
        uint16_t len;
        eb_ev_t ev;

        OS_CHECK_EQ_U32(splice_f[k].db[splice_f[k].le - 2u],
                        splice_f[k + SEQ_PERIOD].db[splice_f[k].le - 2u]);
        eb.n.s.rx[0].flags &= (uint8_t)~OS_SPDO_RXF_BASE_OK; /* any CT may come next */
        eb.n.s.rx[0].ref_p = splice_f[k].ct; /* the delay of frame k is ideal */
        eb.n.s.rx[0].ref_c = (uint16_t)(os_spdo_ct() - BASE_DELAY_CT);
        if (k == 0u) { /* control: the real frame is accepted */
            ev = eb_deliver(dg, eb_bytes(&splice_f[k], dg));
            OS_CHECK_EQ_U32(ev.rej, OS_REJ_NONE);
            OS_CHECK_EQ_U32(eb.n.s.rx[0].last_ct, splice_f[k].ct);
            eb.n.s.rx[0].flags &= (uint8_t)~OS_SPDO_RXF_BASE_OK;
        }
        len = splice(&splice_f[k], &splice_f[k + SEQ_PERIOD], dg);
        ev = eb_deliver(dg, len);
        if (ev.rej == OS_REJ_NONE) {
            OS_CHECK(is_real_ct(eb.n.s.rx[0].last_ct, n));
        } else {
            rejected++;
        }
    }
    OS_CHECK_EQ_U32(rejected, pairs); /* ct_hi differs between k and k + 256: the compare */
}
