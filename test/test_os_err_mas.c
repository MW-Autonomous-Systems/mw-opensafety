/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * test_os_err_mas.c: error classes "masquerade" and "addressing" of the verification layer
 * (OST-ERR-50 to 54, 60 to 65). Frames from the independent builder tb_build go through the
 * receive chain of errbench.h; the polynomial rows rebuild the CRCs with tb_crc (App. 1 loop).
 */
#include <string.h>

#include "errbench.h"
#include "os_port_hw_fake.h"
#include "os_snmt.h"
#include "os_test.h"
#include "tb_snmt.h"

OS_SUITE(os_err_mas);

#define RX_SADR_ROLE0 TBS_SADR_B /* producer the DEVICE consumes from */
#define ADR_FOREIGN 0x77u
#define ADDR_MAX_V 1023u
#define POLY_SLIM16 0x15935u
#define POLY_CRC8_APP1 0x1D5u
#define N_CRC8 7u
#define NTP_LEN 48u
#define ARP_LEN 28u
#define LIFE_SDN_SPAN 1023u
#define FOREIGN_IP_LAST 99u

OS_TEST(OST_ERR_50)
{
    uint16_t sdn;

    eb_boot(0u);
    eb.keep_seq = 1u;
    for (sdn = 0u; sdn <= LIFE_SDN_SPAN; sdn++) { /* right polynomial, every other domain */
        os_frame_t f;
        uint8_t dg[TB_MAX];
        eb_snap_t b;
        eb_ev_t ev;

        if (sdn == tb_ctx()->sdn_expect) {
            continue;
        }
        eb_next_fields(&f);
        f.sdn = sdn;
        eb_snap(&b);
        ev = eb_deliver(dg, eb_build_udid(&f, NULL, dg));
        eb_pc1(&b, ev);
        eb_pc2(&b, EB_CAUSE(OS_REJ_DOMAIN) | EB_CAUSE(OS_REJ_CRC2) | EB_CAUSE(OS_REJ_RANGE));
        eb_pc3(&b);
    }
    eb.keep_seq = 0u;
    eb_pc4();
}

/** Rebuild the CRCs of an STS/CMD datagram with other polynomials (SF2 CRC before UDID coding). */
static uint16_t repoly(const os_frame_t *f, uint32_t p1, uint32_t p2, uint8_t *dg)
{
    static const uint8_t zero[6] = {0u};
    uint16_t len = eb_build_udid(f, zero, dg); /* UDID 0: sub frame 2 as the CRC sees it */
    uint16_t sf2 = (uint16_t)(f->le + 5u + 1u);
    uint32_t c1 = tb_crc(dg, (uint16_t)(sf2 - 2u), p1, 16u);
    uint32_t c2 = tb_crc(&dg[sf2], (uint16_t)(f->le + 5u), p2, 16u);
    uint8_t i;

    dg[sf2 - 2u] = (uint8_t)c1;
    dg[sf2 - 1u] = (uint8_t)(c1 >> 8);
    dg[len - 2u] = (uint8_t)c2;
    dg[len - 1u] = (uint8_t)(c2 >> 8);
    for (i = 0u; i < 6u; i++) {
        dg[sf2 + i] ^= tb_ctx()->scm_udid[i];
    }
    return len;
}

OS_TEST(OST_ERR_51)
{
    static const uint32_t good = 0x1755Bu;
    uint8_t k;

    eb_boot(0u);
    for (k = 0u; k < 3u; k++) {
        uint8_t dg[TB_MAX];
        os_frame_t f;
        eb_snap_t b;
        eb_ev_t ev;
        uint32_t m;

        eb_next_fields(&f);
        eb_snap(&b);
        ev = eb_deliver(dg, repoly(&f, k == 1u ? good : POLY_SLIM16,
                                   k == 0u ? good : POLY_SLIM16, dg));
        m = k == 1u ? EB_CAUSE(OS_REJ_CRC2) : EB_CAUSE(OS_REJ_CRC1);
        eb_pc1(&b, ev);
        eb_pc2(&b, m);
        eb_pc3(&b);
    }
    { /* control: the right polynomials rebuild the good frame */
        uint8_t dg[TB_MAX];
        os_frame_t f;

        eb_next_fields(&f);
        OS_CHECK_EQ_U32(eb_deliver(dg, repoly(&f, good, good, dg)).rej, OS_REJ_NONE);
    }
    { /* CRC-8 class (payload 7): the App. 1 polynomial 0x1D5 instead of 0x12F */
        uint8_t dg[TB_MAX];
        tb_t t;
        os_frame_t g;
        uint16_t len;
        uint32_t c;

        os_frame_init();
        tb_default(&t, N_CRC8, tb_payload());
        len = tb_build(&t, dg);
        c = tb_crc(dg, (uint16_t)(N_CRC8 + 4u), POLY_CRC8_APP1, 8u);
        dg[N_CRC8 + 4u] = (uint8_t)c;
        OS_CHECK_EQ_U32(os_frame_decode(dg, len, tb_ctx(), &g), OS_REJ_CRC1);
    }
}

OS_TEST(OST_ERR_52)
{
    static const uint8_t ntp[NTP_LEN] = {0x23u, 0x00u, 0x06u, 0xECu};
    static uint8_t arp[ARP_LEN] = {0x00u, 0x01u, 0x08u, 0x00u, 0x06u, 0x04u, 0x00u, 0x01u};
    static const uint8_t text[] = "GET / HTTP/1.1 plain udp";
    uint8_t other_ip[4] = {10u, 0u, 0u, FOREIGN_IP_LAST};
    eb_snap_t b;
    eb_ev_t ev;

    eb_boot(0u);
    ev = (eb_snap(&b), eb_deliver(ntp, NTP_LEN));
    eb_pc1(&b, ev);
    eb_pc2(&b, EB_ANY_CAUSE);
    eb_pc3(&b);
    ev = (eb_snap(&b), eb_deliver(arp, ARP_LEN));
    eb_pc1(&b, ev);
    eb_pc2(&b, EB_ANY_CAUSE);
    ev = (eb_snap(&b), eb_deliver(text, sizeof text));
    eb_pc1(&b, ev);
    eb_pc2(&b, EB_ANY_CAUSE);
    eb_snap(&b); /* from an unknown source: dropped by os_port before the stack */
    ev = eb_deliver_from(other_ip, EB_PEER_PORT, ntp, NTP_LEN);
    OS_CHECK_EQ_U32(ev.seen, 0u);
    eb_pc3(&b);
    eb_pc4();
}

OS_TEST(OST_ERR_53)
{
    uint8_t dg[TB_MAX];
    os_frame_t f;
    eb_snap_t b;
    uint16_t len;

    eb_boot(0u);
    eb_next_fields(&f);
    f.adr = 0x30u; /* a frame of another connection: other producer */
    eb_rejected(&f, NULL, EB_CAUSE(OS_REJ_ADDR));
    len = eb_next(dg); /* same ADR and domain: only the CT stops the copy */
    OS_CHECK_EQ_U32(eb_deliver(dg, len).rej, OS_REJ_NONE);
    eb_snap(&b);
    OS_CHECK_EQ_U32(eb_deliver(dg, len).rej, OS_REJ_OLD_CT);
    eb_pc3(&b);
}

OS_TEST(OST_ERR_54)
{
    uint8_t dg[TB_MAX];
    uint16_t i;

    eb_boot(0u);
    eb.keep_seq = 1u;
    for (i = 0u; i < 64u; i++) { /* the enable payload behind a plain (non safety) header */
        eb_snap_t b;
        eb_ev_t ev;
        uint16_t len = eb_next(dg);

        dg[0] = (uint8_t)fi_rand();
        dg[1] = (uint8_t)(fi_rand() & 0x03u); /* ID 000000: no safety frame type */
        dg[2] = (uint8_t)fi_rand();
        eb_snap(&b);
        ev = eb_deliver(dg, len);
        eb_pc1(&b, ev);
        eb_pc2(&b, EB_CAUSE(OS_REJ_TYPE) | EB_CAUSE(OS_REJ_CRC1) | EB_CAUSE(OS_REJ_LENGTH));
        eb_pc3(&b);
    }
    eb.keep_seq = 0u;
    eb_pc4();
}

OS_TEST(OST_ERR_60)
{
    uint16_t adr;
    uint32_t accepted = 0u;

    eb_boot(0u);
    for (adr = 0u; adr <= ADDR_MAX_V; adr++) {
        os_frame_t f;
        uint8_t dg[TB_MAX];
        eb_snap_t b;
        eb_ev_t ev;

        eb.keep_seq = (uint8_t)(adr != RX_SADR_ROLE0);
        eb_next_fields(&f);
        f.adr = adr;
        eb_snap(&b);
        ev = eb_deliver(dg, eb_build_udid(&f, NULL, dg));
        if (adr == RX_SADR_ROLE0) {
            OS_CHECK_EQ_U32(ev.rej, OS_REJ_NONE);
            accepted++;
        } else {
            eb_pc1(&b, ev);
            eb_pc2(&b, EB_CAUSE(OS_REJ_ADDR) | EB_CAUSE(OS_REJ_RANGE));
            eb_pc3(&b);
        }
    }
    OS_CHECK_EQ_U32(accepted, 1u);
}

OS_TEST(OST_ERR_61)
{
    os_frame_t f;

    eb_boot(0u);
    eb_next_fields(&f);
    f.adr = eb.n.cfg.tx[0].sadr; /* our own SADR: a reflection of our frame */
    eb_rejected(&f, NULL, EB_CAUSE(OS_REJ_ADDR));
}

OS_TEST(OST_ERR_62)
{
    uint16_t tadr;
    os_frame_t f;
    os_frame_t q;
    os_spdo_t saved;
    uint16_t t0;

    tbs_boot();
    tbs_node(&eb.n, 0u);
    os_spdo_enter_op(&eb.n.s, tbs_now);
    tbs_pdata_ideal(&f, &eb.n, 1u);
    (void)tbs_feed(&eb.n, &f);
    OS_CHECK(tbs_build_until(&eb.n, &q, 0x32u, 40u) != 0); /* our TReq is out */
    t0 = q.ct;
    tbs_adv(2u * eb.n.leg * OS_CT_US);
    saved = eb.n.s;
    for (tadr = 0u; tadr <= ADDR_MAX_V; tadr++) { /* a TRes names whom it answers */
        eb.n.s = saved;
        tbs_pf(&f, &eb.n, 0x35u, (uint16_t)(t0 + eb.n.leg + eb.n.off), q.tr, tadr, eb.n.seq, 0u,
               0x40u);
        (void)tbs_feed(&eb.n, &f);
        OS_CHECK_EQ_U32(os_spdo_rx_sync_ok(&eb.n.s, 0u),
                        (uint32_t)(tadr == eb.n.cfg.tx[0].sadr));
    }
}

OS_TEST(OST_ERR_63)
{
    static const uint16_t reserved[] = {0u, 1023u};
    uint8_t i;

    eb_boot(0u);
    for (i = 0u; i < sizeof reserved / sizeof reserved[0]; i++) {
        os_frame_t f;

        eb_next_fields(&f);
        f.adr = reserved[i];
        eb_rejected(&f, NULL, EB_CAUSE(OS_REJ_ADDR) | EB_CAUSE(OS_REJ_RANGE));
    }
}

OS_TEST(OST_ERR_64)
{
    uint8_t dg[TB_MAX];
    uint8_t other_ip[4] = {10u, 0u, 0u, FOREIGN_IP_LAST};
    uint16_t len;
    eb_snap_t b;
    os_frame_t f;

    eb_boot(0u);
    len = eb_next(dg);
    eb_snap(&b);
    OS_CHECK_EQ_U32(eb_deliver_from(other_ip, EB_PEER_PORT, dg, len).seen, 0u); /* ip */
    OS_CHECK_EQ_U32(eb_deliver_from(other_ip, EB_PEER_PORT + 1u, dg, len).seen, 0u);
    OS_CHECK_EQ_U32(os_port_stat(OS_PORT_CTR_RX_DROP), b.port_drop + 2u);
    eb_pc3(&b);
    eb_next_fields(&f); /* filter passes (right source), the safety layer alone refuses 40 to 42 */
    f.adr = ADR_FOREIGN;
    eb_rejected(&f, NULL, EB_CAUSE(OS_REJ_ADDR));
    eb_next_fields(&f);
    f.sdn = 6u;
    eb_rejected(&f, NULL, EB_CAUSE(OS_REJ_DOMAIN) | EB_CAUSE(OS_REJ_CRC2));
}

OS_TEST(OST_ERR_65)
{
    static const uint8_t zero[6] = {0u};
    os_sn_t sn;
    os_frame_t rx;
    os_frame_t tx;

    tb_snmt_reset();
    os_snmt_sn_init(&sn, tb_p(0u));
    tb_assign(&rx, tb_p(1u)->udid, sn.p->sadr, sn.p->sdn); /* from an unknown UDID: no reply */
    OS_CHECK_EQ_U32((uint32_t)os_snmt_sn_rx(&sn, &rx, &tx, 0u), 0u);
    tb_assign(&rx, sn.p->udid, (uint16_t)(sn.p->sadr + 1u), sn.p->sdn); /* wrong SADR: refused */
    OS_CHECK_EQ_U32((uint32_t)os_snmt_sn_rx(&sn, &rx, &tx, 0u), 1u);
    OS_CHECK_MEM(tx.db, zero, 6u); /* all-zero UDID: the mismatch status of*/
    tb_udid_scm(&rx, sn.p, tb_p(1u)->udid); /* an SCM UDID that is not ours is not taken */
    OS_CHECK_EQ_U32((uint32_t)os_snmt_sn_rx(&sn, &rx, &tx, 0u), 1u);
    OS_CHECK_MEM(&tx.db[1], zero, 6u);
}
