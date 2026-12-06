/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * test_os_err_hdr.c: error class "corruption", part two: faults that keep the CRCs valid
 * (OST-ERR-06 to 09): the two sub frames differ, one header field is changed in one sub frame
 * only, the length is wrong, empty and oversized datagrams. Same bench and pass criteria as
 * test_os_err.c.
 */
#include <string.h>

#include "errbench.h"
#include "os_port_hw_fake.h"
#include "os_test.h"

OS_SUITE(os_err_hdr);

#define LE_BYTE 2u
#define BITS 8u
#define LE_RESERVED_FIRST 241u
#define LE_SHORT_N 7u
#define N_EDGE_9 9u

/** Byte offset of sub frame 2 for payload n. */
static uint16_t sf2_at(uint8_t n) { return (uint16_t)(n + 5u + (n > 8u ? 1u : 0u)); }

/** Datagram of a fresh good frame of the role in force. Returns: length. */
static uint16_t good(uint8_t *dg) { return eb_next(dg); }

/** Frame with payload (db, db2) and CRCs recomputed, through the chain. Args: see tb_t. */
static void edited(uint8_t id6_2, uint16_t sf2_xor, const uint8_t *db2, uint32_t mask)
{
    uint8_t dg[TB_MAX];
    uint8_t db[OS_FRAME_PAYLOAD_MAX];
    os_frame_t f;
    tb_t t;
    eb_snap_t b;
    eb_ev_t ev;

    eb_boot(0u);
    eb_next_fields(&f);
    (void)memcpy(db, f.db, sizeof db);
    tb_default(&t, f.le, db);
    t.adr = f.adr;
    t.sdn = f.sdn;
    t.ct = f.ct;
    t.id6 = f.id6;
    t.id6_2 = id6_2;
    t.sf2_adr_xor = sf2_xor;
    t.db2 = db2;
    eb_snap(&b);
    ev = eb_deliver(dg, tb_build(&t, dg));
    eb_pc1(&b, ev);
    eb_pc2(&b, mask);
    eb_pc3(&b);
    eb_pc4();
}

OS_TEST(OST_ERR_06)
{
    uint8_t other[OS_FRAME_PAYLOAD_MAX];
    uint8_t i;

    (void)memset(other, 0, sizeof other);
    eb_boot(0u);
    for (i = 0u; i < N_EDGE_9; i++) { /* SF2 payload differs in each byte, SF1 untouched */
        eb_snap_t b;
        eb_ev_t ev;
        os_frame_t f;
        tb_t t;
        uint8_t dg[TB_MAX];

        eb_next_fields(&f);
        (void)memcpy(other, f.db, N_EDGE_9);
        other[i] ^= 0x01u;
        tb_default(&t, f.le, f.db);
        t.adr = f.adr;
        t.sdn = f.sdn;
        t.ct = f.ct;
        t.id6 = f.id6;
        t.db2 = other;
        eb_snap(&b);
        ev = eb_deliver(dg, tb_build(&t, dg));
        eb_pc1(&b, ev);
        eb_pc2(&b, EB_CAUSE(OS_REJ_COMPARE));
        eb_pc3(&b);
        eb_pc4();
    }
}

OS_TEST(OST_ERR_06B)
{
    uint8_t dg[TB_MAX];
    uint8_t i;

    eb_boot(0u); /* the other way: SF1 payload changed, CRC1 recomputed, SF2 untouched */
    for (i = 0u; i < N_EDGE_9; i++) {
        eb_snap_t b;
        eb_ev_t ev;
        os_frame_t f;
        uint8_t db1[OS_FRAME_PAYLOAD_MAX];
        tb_t t;

        eb_next_fields(&f);
        (void)memcpy(db1, f.db, N_EDGE_9);
        db1[i] ^= 0x80u;
        tb_default(&t, f.le, db1);
        t.adr = f.adr;
        t.sdn = f.sdn;
        t.ct = f.ct;
        t.id6 = f.id6;
        t.db2 = f.db;
        eb_snap(&b);
        ev = eb_deliver(dg, tb_build(&t, dg));
        eb_pc1(&b, ev);
        eb_pc2(&b, EB_CAUSE(OS_REJ_COMPARE));
        eb_pc3(&b);
        eb_pc4();
    }
}

OS_TEST(OST_ERR_07)
{
    uint8_t dg[TB_MAX];
    os_frame_t f;
    eb_snap_t b;
    eb_ev_t ev;
    uint16_t len;

    /* ADR in sub frame 2 only: the sub frames name different domains (cause DOMAIN) */
    edited(0u, 0x001u, NULL, EB_CAUSE(OS_REJ_DOMAIN));
    edited(0u, 0x100u, NULL, EB_CAUSE(OS_REJ_DOMAIN));
    /* ID in sub frame 2 only: a different frame type in the two copies */
    edited(0x32u, 0u, NULL, EB_CAUSE(OS_REJ_COMPARE) | EB_CAUSE(OS_REJ_TYPE));
    edited(0x38u, 0u, NULL, EB_CAUSE(OS_REJ_COMPARE) | EB_CAUSE(OS_REJ_TYPE));
    /* LE in sub frame 1 only (sub frame 2 has no LE): length no longer fits, CRC1 valid */
    eb_boot(0u);
    len = eb_next(dg);
    dg[LE_BYTE] = (uint8_t)(dg[LE_BYTE] - 1u);
    {
        uint32_t crc = tb_crc(dg, (uint16_t)(sf2_at(9u) - 2u), 0x1755Bu, 16u);

        dg[sf2_at(9u) - 2u] = (uint8_t)crc; /* CRC-16, low byte first, SF1 ends at sf2_at */
        dg[sf2_at(9u) - 1u] = (uint8_t)(crc >> 8);
    }
    eb_snap(&b);
    ev = eb_deliver(dg, len);
    eb_pc1(&b, ev);
    eb_pc2(&b, EB_CAUSE(OS_REJ_LENGTH));
    eb_pc3(&b);
    eb_pc4();
    /* CT: the low byte is in sub frame 1 and the high byte in sub frame 2; with valid CRCs a
     * CT that is not newer than the last one is cause OLD_CT, a CT far ahead with its own ct_hi
     * is EARLY, with a foreign one CT_HI. */
    eb_boot(0u);
    eb_next_fields(&f);
    tbs_set_ct(&f, eb.n.s.rx[0].last_ct); /* equal to the last accepted one: not newer */
    eb_snap(&b);
    ev = eb_deliver(dg, eb_bytes(&f, dg));
    eb_pc1(&b, ev);
    eb_pc2(&b, EB_CAUSE(OS_REJ_OLD_CT));
    eb_pc3(&b);
    eb_pc4();
}

/** Faulty datagram from a copy of a good frame; checks PC-1..4 or the port drop. */
static void bad_len(const uint8_t *dg, uint16_t len, uint32_t mask)
{
    eb_snap_t b;
    eb_ev_t ev;

    eb_snap(&b);
    ev = eb_deliver(dg, len);
    if (ev.seen == 0u) { /* dropped by os_port before the decoder: counted there */
        eb_snap_t a;

        eb_snap(&a);
        OS_CHECK_EQ_U32(a.port_drop, b.port_drop + 1u);
        eb_pc3(&b);
        return;
    }
    eb_pc1(&b, ev);
    eb_pc2(&b, mask);
    eb_pc3(&b);
}

OS_TEST(OST_ERR_08)
{
    uint8_t dg[TB_MAX];
    uint8_t d2[TB_MAX];
    uint16_t len;
    uint16_t cut;
    uint8_t add;

    eb_boot(0u);
    len = good(dg);
    for (cut = 0u; cut < len; cut++) { /* cut at every byte */
        bad_len(dg, cut, EB_CAUSE(OS_REJ_LENGTH));
    }
    for (add = 1u; add <= BITS; add++) { /* 1 to 8 bytes appended */
        (void)memcpy(d2, dg, len);
        (void)memset(&d2[len], 0xA5u, add);
        bad_len(d2, (uint16_t)(len + add), EB_CAUSE(OS_REJ_LENGTH));
    }
    for (add = LE_RESERVED_FIRST; add != 0u; add++) { /* LE 241 to 255, CRC1 recomputed */
        uint32_t crc;

        (void)memcpy(d2, dg, len);
        d2[LE_BYTE] = add;
        crc = tb_crc(d2, (uint16_t)(sf2_at(9u) - 2u), 0x1755Bu, 16u);
        d2[sf2_at(9u) - 2u] = (uint8_t)crc;
        d2[sf2_at(9u) - 1u] = (uint8_t)(crc >> 8);
        bad_len(d2, len, EB_CAUSE(OS_REJ_LENGTH));
    }
    for (add = 0u; add < LE_SHORT_N; add++) { /* LE not equal to the length received */
        (void)memcpy(d2, dg, len);
        d2[LE_BYTE] = (uint8_t)(add + 1u); /* 1..7: a CRC-8 class length for a CRC-16 frame */
        bad_len(d2, len, EB_CAUSE(OS_REJ_LENGTH) | EB_CAUSE(OS_REJ_CRC1));
    }
    eb_pc4();
}

OS_TEST(OST_ERR_08B)
{
    uint8_t d8[TB_MAX];
    uint8_t d9[TB_MAX];
    tb_t t;
    uint16_t l8;
    uint16_t l9;
    os_frame_t f;

    os_frame_init();
    tb_default(&t, 8u, tb_payload());
    l8 = tb_build(&t, d8);
    tb_default(&t, 9u, tb_payload());
    l9 = tb_build(&t, d9);
    d8[LE_BYTE] = 9u; /* n = 9 announced on a CRC-8 frame, and n = 8 on a CRC-16 frame */
    d9[LE_BYTE] = 8u;
    OS_CHECK_EQ_U32(os_frame_decode(d8, l8, tb_ctx(), &f), OS_REJ_LENGTH);
    OS_CHECK_EQ_U32(os_frame_decode(d9, l9, tb_ctx(), &f), OS_REJ_LENGTH);
}

OS_TEST(OST_ERR_09)
{
    uint8_t d[OS_HW_DGRAM_MAX];
    uint16_t n;

    eb_boot(0u);
    (void)memset(d, 0xFFu, sizeof d);
    for (n = 0u; n <= OS_HW_DGRAM_MAX; n++) { /* empty, one byte ... the largest datagram */
        bad_len(d, n, EB_ANY_CAUSE);
    }
    (void)memset(d, 0u, sizeof d);
    for (n = 0u; n <= OS_HW_DGRAM_MAX; n++) {
        bad_len(d, n, EB_ANY_CAUSE);
    }
    eb_pc4();
}
