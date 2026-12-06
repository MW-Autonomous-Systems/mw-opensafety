/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * test_os_err_loss.c: error classes "loss" and "unacceptable delay" of the verification layer
 * (OST-ERR-20 to 25, 30 to 34). Same bench and pass criteria as test_os_err.c; the long rows run
 * the bench loop eb_run (the peer sends cyclic frames and answers our time requests through the
 * seam, the injector acts on them).
 */
#include <string.h>

#include "errbench.h"
#include "os_port_hw_fake.h"
#include "os_test.h"

OS_SUITE(os_err_loss);

#define RUN_NO_TRIP_MS 5000u
#define PEAK_EVERY 100u
#define PEAK_MS 35000u
#define PEAK_CT 1600u
#define STEP_FRAC 10u
#define DRIFT_FAR_PPM 500000
/* Delay of an ideal frame: the reference is taken from a round trip, so it is 2 legs. */
#define BASE_DELAY_CT (2u * TBS_LEG_CT)

OS_TEST(OST_ERR_20)
{
    uint32_t n;
    uint32_t k;

    eb_boot(0u);
    n = eb_n_per_sct();
    OS_CHECK(n >= 3u);
    for (k = 1u; k + 1u < n; k++) { /* 1 to N-2 frames lost: tolerated, no safe state */
        uint8_t dg[TB_MAX];
        uint16_t len;
        eb_snap_t b;

        eb_boot(0u);
        eb_fi_on();
        eb_scn_drops(0u, k);
        OS_CHECK_EQ_U32((uint32_t)eb_scn_load(), 0u);
        eb_run((uint32_t)(k + 2u) * eb.period_ct / OS_CT_PER_MS);
        OS_CHECK_EQ_U32(eb.n.s.rx[0].safe_cause, (uint8_t)SAFE_NONE);
        OS_CHECK_EQ_U32(eb.n.s.rx[0].data_state, (uint8_t)RXD_LIVE);
        eb_snap(&b);
        len = eb_next(dg); /* the next good frame restarts the SCT */
        OS_CHECK_EQ_U32(eb_deliver(dg, len).rej, OS_REJ_NONE);
        OS_CHECK_EQ_U32(eb_mapped(&b), 1u);
    }
}

OS_TEST(OST_ERR_21)
{
    os_safe_cause_t why;

    eb_boot(0u);
    eb.period_ct = 0u; /* silence */
    eb.drop_tres = 1u;
    eb_to_deadline();
    OS_CHECK_EQ_U32(eb.n.s.rx[0].data_state, (uint8_t)RXD_LIVE); /* not before the SCT */
    eb_pc5();
    OS_CHECK_EQ_U32(os_spdo_rx_state(&eb.n.s, 0u, &why), RXD_SAFE);
    OS_CHECK_EQ_U32(why, SAFE_SCT);
}

OS_TEST(OST_ERR_22)
{
    uint8_t mask;

    for (mask = 0u; mask < (1u << OS_SPDO_N_TRES); mask++) { /* every copy lost in turn */
        eb_boot(0u);
        eb.drop_copy = (uint8_t)(1u << (mask % OS_SPDO_N_TRES));
        eb.drop_treq = (uint8_t)(mask < OS_SPDO_M_TREQ ? (1u << mask) : 0u); /* and every TReq */
        eb_run(RUN_NO_TRIP_MS);
        OS_CHECK_EQ_U32(eb.n.s.rx[0].safe_cause, (uint8_t)SAFE_NONE); /* no false failure */
        OS_CHECK_EQ_U32(os_spdo_rx_sync_ok(&eb.n.s, 0u), 1u);
        OS_CHECK(eb.sent_tres >= OS_SPDO_N_TRES);
    }
}

OS_TEST(OST_ERR_23)
{
    os_safe_cause_t why;
    uint32_t cyc;

    eb_boot(0u);
    eb.drop_tres = 1u; /* data frames flow, no TRes ever comes */
    cyc = eb.n.s.rx[0].cycle_deadline_us; /* the time request cycle of the last good sync */
    while (tbs_now + TBS_PASS_US < cyc) {
        eb_run_us(TBS_PASS_US);
        OS_CHECK_EQ_U32(eb.n.s.rx[0].data_state, (uint8_t)RXD_LIVE);
    }
    eb_pc5();
    OS_CHECK_EQ_U32(os_spdo_rx_state(&eb.n.s, 0u, &why), RXD_SAFE);
    OS_CHECK_EQ_U32(why, SAFE_SYNC_FAIL);
}

OS_TEST(OST_ERR_24)
{
    uint8_t dg[TB_MAX];
    os_frame_t f;
    eb_snap_t b;
    eb_ev_t ev;

    eb_boot(0u);
    eb_next_fields(&f);
    f.id6 = 0x30u; /* connection valid bit 0 */
    eb_snap(&b);
    ev = eb_deliver(dg, eb_bytes(&f, dg));
    eb_pc1(&b, ev);
    eb_pc2(&b, EB_CAUSE(OS_REJ_NOT_SYNCED));
    eb_pc3(&b);
    OS_CHECK_EQ_U32(eb.n.s.rx[0].data_state, (uint8_t)RXD_LIVE); /* no safe state by itself */
    eb_pc4();
}

OS_TEST(OST_ERR_25)
{
    os_frame_t f;
    uint8_t dg[TB_MAX];
    uint16_t len;
    uint8_t i;
    eb_snap_t b;

    eb_boot(0u);
    fi_install(OS_HW_DIR_TX); /* the return direction only */
    fi_load("every 1 drop\n");
    for (i = 0u; i < 20u; i++) { /* the node's own frames never leave */
        eb_adv(TBS_PASS_US);
        os_spdo_tick(&eb.n.s, tbs_now);
        if (tbs_build(&eb.n, &f) != 0) {
            f.sdn = tb_ctx()->sdn_expect;
            len = os_frame_encode(&f, tb_ctx(), dg, TB_MAX);
            OS_CHECK(len != 0u);
            (void)os_port_send(0u, dg, (uint8_t)len, 0u);
        }
        os_port_poll(tbs_now);
    }
    OS_CHECK_EQ_U32(os_fake_sent_count(), 0u);
    OS_CHECK(fi_count() != 0u);
    fi_uninstall(); /* and the forward direction is unaffected: the Rx still works */
    eb_snap(&b);
    eb_pc4();
    OS_CHECK_EQ_U32(eb_mapped(&b), 1u);
}

/** One frame delayed by d CT through the injector; checks the outcome. */
static void delayed(uint32_t d, uint8_t late_expected)
{
    uint8_t dg[TB_MAX];
    fi_action_t a;
    eb_snap_t b;
    eb_ev_t ev;
    uint16_t len;

    eb_boot(0u);
    eb_fi_on();
    (void)memset(&a, 0, sizeof a);
    a.kind = (uint8_t)FI_DELAY;
    a.arg = (uint16_t)d;
    len = eb_next(dg);
    eb_snap(&b);
    fi_arm(&a);
    OS_CHECK_EQ_U32(eb_deliver(dg, len).seen, 0u); /* held back */
    eb_adv(d * OS_CT_US);
    fi_pump(tbs_now / OS_CT_US);
    ev = eb_poll();
    OS_CHECK_EQ_U32(ev.seen, 1u);
    if (late_expected == 0u) {
        OS_CHECK_EQ_U32(ev.rej, OS_REJ_NONE);
        OS_CHECK_EQ_U32(eb_mapped(&b), 1u);
    } else {
        eb_pc1(&b, ev);
        eb_pc2(&b, EB_CAUSE(OS_REJ_LATE));
        eb_pc3(&b);
        eb_pc4();
    }
}

OS_TEST(OST_ERR_30)
{
    uint32_t max;
    uint32_t leg = BASE_DELAY_CT;
    uint32_t s;
    uint32_t window;

    eb_boot(0u);
    max = eb.n.cfg.rx[0].max_spdo;
    window = max - leg;
    for (s = 0u; s <= 2u * max; s += max / STEP_FRAC) { /* 0 to 2 x max in steps of a tenth */
        delayed(s, (uint8_t)(leg + s > max));
    }
    delayed(window, 0u);      /* the exact boundary: accepted */
    delayed(window + 1u, 1u); /* boundary plus one tick: LATE */
}

OS_TEST(OST_ERR_31)
{
    uint8_t dg[TB_MAX];
    os_frame_t f;
    eb_snap_t b;
    eb_ev_t ev;

    eb_boot(0u);
    eb_next_fields(&f);
    tbs_set_ct(&f, (uint16_t)(f.ct + 2u * TBS_LEG_CT)); /* delay computes below the minimum */
    eb_snap(&b);
    ev = eb_deliver(dg, eb_bytes(&f, dg));
    OS_CHECK_EQ_U32(ev.rej, OS_REJ_EARLY);
    eb_pc2(&b, EB_CAUSE(OS_REJ_EARLY));
    eb_pc5(); /* time sync failure: the data went safe (the frame's data are not used) */
    OS_CHECK_EQ_U32(eb.n.s.rx[0].safe_cause, (uint8_t)SAFE_EARLY);
    OS_CHECK_EQ_U32(os_spdo_rx_sync_ok(&eb.n.s, 0u), 0u);
}

OS_TEST(OST_ERR_32)
{
    uint8_t pass;

    for (pass = 0u; pass < 3u; pass++) { /* constant, jitter below a period, jitter to the max */
        eb_boot(0u);
        eb_fi_on();
        eb_scn_begin();
        eb_scn_put("seed 77\nevery 1 ");
        if (pass == 0u) {
            eb_scn_put("delay 500\n");
        } else {
            eb_scn_put("jitter ");
            eb_scn_num(pass == 1u ? eb.period_ct - 1u
                                  : eb.n.cfg.rx[0].max_spdo - BASE_DELAY_CT - 1u);
            eb_scn_put("\n");
        }
        OS_CHECK_EQ_U32((uint32_t)eb_scn_load(), 0u);
        eb_run(RUN_NO_TRIP_MS);
        eb_run(OS_PORT_RXQ_LEN); /* drain what is still held */
        OS_CHECK_EQ_U32(eb.n.s.rx[0].safe_cause, (uint8_t)SAFE_NONE); /* no false trip */
        if (pass != 2u) {
            OS_CHECK_EQ_U32(eb.accepted + fi_pending(), eb.sent); /* accepted = sent */
        }
    }
}

OS_TEST(OST_ERR_33)
{
    uint8_t pass;

    for (pass = 0u; pass < 2u; pass++) { /* 160 ms peaks every 10 s */
        eb_boot(0u);
        eb_fi_on();
        if (pass == 1u) { /* a window below 160 ms: the peak is LATE and the SCT not restarted */
            eb.n.cfg.rx[0].max_spdo = 1000u;
        }
        eb_scn_begin();
        eb_scn_put("every ");
        eb_scn_num(PEAK_EVERY);
        eb_scn_put(" delay ");
        eb_scn_num(PEAK_CT - TBS_LEG_CT);
        eb_scn_put("\n");
        OS_CHECK_EQ_U32((uint32_t)eb_scn_load(), 0u);
        eb_run(PEAK_MS);
        eb_run(OS_PORT_RXQ_LEN);
        OS_CHECK_EQ_U32(eb.n.s.rx[0].safe_cause, (uint8_t)SAFE_NONE); /* no trip either way */
        OS_CHECK_EQ_U32(os_stat_get(OS_REJ_LATE) != 0u, pass);
    }
}

OS_TEST(OST_ERR_34)
{
    int32_t s;

    for (s = -1; s <= 1; s += 2) { /* consumer clock fast and slow by both quartz tolerances */
        eb_boot(0u);
        eb.drift_ppm = s * 2 * (int32_t)OS_SPDO_XTAL_PPM;
        eb_run(RUN_NO_TRIP_MS);
        OS_CHECK_EQ_U32(eb.n.s.rx[0].safe_cause, (uint8_t)SAFE_NONE);
    }
    eb_boot(0u); /* far outside the tolerance: a clock 50 % off drifts the delay out (LATE) */
    eb.drift_ppm = -DRIFT_FAR_PPM;
    eb.drop_tres = 1u; /* no new reference, so the error accumulates over the cycle */
    eb_run(RUN_NO_TRIP_MS / 5u * 2u);
    OS_CHECK(os_stat_get(OS_REJ_LATE) + os_stat_get(OS_REJ_EARLY) != 0u);
    eb_boot(0u);
    eb.step_ct = (int32_t)BASE_DELAY_CT; /* delay 0, below the minimum of 1 */
    eb_run(RUN_NO_TRIP_MS / 5u);
    OS_CHECK(os_stat_get(OS_REJ_EARLY) != 0u);
    OS_CHECK_EQ_U32(eb.n.s.rx[0].safe_cause, (uint8_t)SAFE_EARLY);
}
