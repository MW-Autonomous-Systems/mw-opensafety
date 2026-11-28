/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * test_os_err_ins.c: error class "insertion" of the verification layer (OST-ERR-40 to 47).
 * Frames from the independent builder tb_build go through the receive chain of errbench.h; rows
 * that concern tfl or os_snmt use their benches.
 */
#include <string.h>

#include "errbench.h"
#include "os_port_hw_fake.h"
#include "os_snmt.h"
#include "os_test.h"
#include "tb_tfl.h"
#include "tb_snmt.h"

OS_SUITE(os_err_ins);

#define RX_SADR_ROLE0 TBS_SADR_B /* producer the DEVICE consumes from */
#define ADR_FOREIGN 0x77u
#define ADR_OTHER_DEVICE 0x21u
#define SN_GUARD_OUT 0x77u
#define TEST_ID_MAX 0x40u

OS_TEST(OST_ERR_40)
{
    os_frame_t f;

    eb_boot(0u);
    eb_next_fields(&f);
    f.adr = ADR_FOREIGN; /* a producer that is not in the table */
    eb_rejected(&f, NULL, EB_CAUSE(OS_REJ_ADDR));
}

OS_TEST(OST_ERR_41)
{
    static const uint16_t sdns[] = {6u, 4u, 1u, 261u, 1023u}; /* the commissioned one is 5 */
    uint8_t i;

    eb_boot(0u);
    for (i = 0u; i < sizeof sdns / sizeof sdns[0]; i++) {
        os_frame_t f;

        eb_next_fields(&f);
        f.sdn = sdns[i];
        eb_rejected(&f, NULL, EB_CAUSE(OS_REJ_DOMAIN) | EB_CAUSE(OS_REJ_CRC2));
    }
}

OS_TEST(OST_ERR_42)
{
    static const uint8_t other[6] = {0xA0u, 0xA1u, 0xA2u, 0xA3u, 0xA4u, 0xA6u}; /* last byte */
    uint8_t zero[6] = {0u};
    os_frame_t f;
    uint8_t i;

    eb_boot(0u);
    eb_next_fields(&f);
    eb_rejected(&f, other, EB_CAUSE(OS_REJ_DOMAIN) | EB_CAUSE(OS_REJ_CRC2));
    for (i = 0u; i < 6u; i++) { /* every byte of the UDID, one bit off */
        uint8_t u[6];

        (void)memcpy(u, tb_ctx()->scm_udid, sizeof u);
        u[i] ^= 0x01u;
        eb_next_fields(&f);
        eb_rejected(&f, u, EB_CAUSE(OS_REJ_DOMAIN) | EB_CAUSE(OS_REJ_CRC2));
    }
    eb_next_fields(&f);
    eb_rejected(&f, zero, EB_CAUSE(OS_REJ_DOMAIN) | EB_CAUSE(OS_REJ_CRC2));
}

/** The stack accepts the frame; tfl rejects the identity (12.5.4): wrong device or install. */
OS_TEST(OST_ERR_43)
{
    uint8_t k;

    for (k = 0u; k < 2u; k++) {
        uint8_t dg[TB_MAX];
        os_frame_t f;
        eb_snap_t b;
        uint16_t len;

        eb_boot(0u);
        eb_next_fields(&f);
        f.db[k == 0u ? 0 : 2] ^= 0x01u; /* device id byte 0, or install code byte 0 */
        eb_snap(&b);
        len = eb_build_udid(&f, NULL, dg);
        OS_CHECK_EQ_U32(eb_deliver(dg, len).rej, OS_REJ_NONE); /* the stack accepts */
        OS_CHECK_EQ_U32(eb_mapped(&b), 1u);
    }
#if !OS_SNMT_WITH_SCM
    for (k = 0u; k < 2u; k++) { /* tfl: refused, counted as silence, link not up */
        const tfl_link_t *l;

        tba_boot(1u);
        tfl_sn_op(0u, 1u, tba_now);
        tba[0].st = RXD_LIVE;
        tba[0].cmd.device_id = (uint16_t)(TBA_DEVICE + (k == 0u ? 1u : 0u));
        tba[0].cmd.install_code = TBA_INSTALL + (k == 1u ? 1u : 0u);
        tba[0].cmd.flags = OS_CMD_ENABLE;
        tba[0].cmd.seq = 1u;
        tba_tick(1u);
        l = tfl_link(0u);
        OS_CHECK_EQ_U32(l->rej, 1u);
        OS_CHECK(tfl_enable(0u) == 0);
        OS_CHECK_EQ_U32(l->acc, 0u);
    }
#else
    tba_boot(1u);
    tba_sts(0u, 1u, 0u, TFL_ST_ARMED);
    tba[0].sts.install_code ^= 1u;
    tba[0].sts.seq = 2u;
    tba_tick(1u);
    OS_CHECK_EQ_U32(tfl_link(0u)->rej, 1u);
#endif
}

OS_TEST(OST_ERR_44)
{
    uint8_t id;

    eb_boot(0u);
    eb.keep_seq = 1u;
    for (id = 0u; id < TEST_ID_MAX; id++) { /* illegal 00000x, reserved 0xxxxx and 100xxx */
        os_frame_t f;
        uint8_t dg[TB_MAX];
        eb_snap_t b;
        eb_ev_t ev;

        if (id >= 0x28u) { /* 101xxx is SNMT: checked below */
            break;
        }
        eb_next_fields(&f);
        f.id6 = id;
        eb_snap(&b);
        ev = eb_deliver(dg, eb_build_udid(&f, NULL, dg));
        eb_pc1(&b, ev);
        eb_pc2(&b, EB_CAUSE(OS_REJ_TYPE));
        eb_pc3(&b);
    }
    {
        static const uint8_t other_types[] = {0x28u, 0x29u, 0x2Cu, 0x2Du, 0x2Fu, 0x38u, 0x39u};
        uint8_t k;

        for (k = 0u; k < sizeof other_types; k++) { /* SNMT and SSDO ids in the SPDO slot */
            os_frame_t f;
            os_frame_t g;
            uint8_t dg[TB_MAX];
            eb_snap_t b;

            eb_next_fields(&f);
            f.id6 = other_types[k];
            eb_snap(&b);
            (void)eb_deliver(dg, eb_build_udid(&f, NULL, dg)); /* goes to SNMT or SSDO */
            OS_CHECK_EQ_U32(eb_mapped(&b), 0u);
            eb_pc3(&b);
            g = f; /* and if one did reach os_spdo it would be refused */
            g.cls = (uint8_t)os_frame_class(g.id6);
            OS_CHECK_EQ_U32(os_spdo_rx(&eb.n.s, &g, tbs_now), OS_REJ_TYPE);
        }
    }
    eb.keep_seq = 0u;
    eb_pc4();
}

OS_TEST(OST_ERR_45)
{
    uint8_t dg[OS_HW_DGRAM_MAX];
    uint32_t i;

    eb_boot(0u);
    fi_seed(45u);
    for (i = 0u; i < EB_RND_N; i++) { /* random datagrams: none accepted, none crash */
        uint16_t n = (uint16_t)(OS_FRAME_LEN_MIN + fi_below(OS_HW_DGRAM_MAX - OS_FRAME_LEN_MIN));
        uint16_t j;
        eb_snap_t b;
        eb_ev_t ev;

        for (j = 0u; j < n; j++) {
            dg[j] = (uint8_t)fi_rand();
        }
        eb_snap(&b);
        ev = eb_deliver(dg, n);
        eb_pc1(&b, ev);
        eb_pc2(&b, EB_ANY_CAUSE);
        eb_pc3(&b);
    }
    eb_pc4();
}

OS_TEST(OST_ERR_46)
{
    os_sn_t sn;
    os_frame_t rx;
    os_frame_t tx;
    uint32_t t = 1000u;

    tb_snmt_reset();
    os_snmt_sn_init(&sn, tb_p(0u));
    OS_CHECK(tb_to_op(&sn, t) != 0);
    tb_svc(&rx, sn.p, 1u, 0x08u); /* SCM_guard_SN from a node that is not the SCM */
    rx.tadr = SN_GUARD_OUT;
    OS_CHECK_EQ_U32((uint32_t)os_snmt_sn_rx(&sn, &rx, &tx, t + 1u), 0u);
    OS_CHECK_EQ_U32(os_snmt_sn_state(&sn), OS_SN_OP);
    OS_CHECK_EQ_U32(sn.rx_ignored, 1u);
    tb_svc(&rx, sn.p, 1u, 0x08u); /* the SCM itself is answered and keeps the node alive */
    OS_CHECK_EQ_U32((uint32_t)os_snmt_sn_rx(&sn, &rx, &tx, t + 2u), 1u);
    OS_CHECK_EQ_U32(os_snmt_sn_state(&sn), OS_SN_OP);
}

OS_TEST(OST_ERR_47)
{
    os_frame_t f;

    eb_boot(0u); /* another device's DEVICE: same domain, valid CRCs, its own SADR */
    eb_next_fields(&f);
    f.adr = ADR_OTHER_DEVICE;
    eb_rejected(&f, NULL, EB_CAUSE(OS_REJ_ADDR));
}

