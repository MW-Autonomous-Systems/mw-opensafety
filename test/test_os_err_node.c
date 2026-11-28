/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * test_os_err_node.c: node-internal faults of the verification layer (OST-ERR-70 to 72): a bit
 * flipped in one of the two stored sub frame copies, a damaged CRC table, a missing or stale
 * frame buffer.
 */
#include <string.h>

#include "errbench.h"
#include "os_port_hw_fake.h"
#include "os_test.h"

OS_SUITE(os_err_node);

#define SLOT_FLIPS 4u

static void flip_a(os_frame_t *a, os_frame_t *b)
{
    (void)b;
    a->ct ^= 0x0100u;
}

static void flip_b(os_frame_t *a, os_frame_t *b)
{
    (void)a;
    b->db[3] ^= 0x04u;
}

static void flip_adr_b(os_frame_t *a, os_frame_t *b)
{
    (void)a;
    b->adr ^= 0x0001u;
}

static void flip_tr(os_frame_t *a, os_frame_t *b)
{
    (void)b;
    a->tr ^= 0x01u;
}

OS_TEST(OST_ERR_70)
{
    static void (*const hooks[SLOT_FLIPS])(os_frame_t *, os_frame_t *) = {flip_a, flip_b,
                                                                       flip_adr_b, flip_tr};
    uint8_t i;

    for (i = 0u; i < SLOT_FLIPS; i++) {
        uint8_t dg[TB_MAX];
        eb_snap_t b;
        eb_ev_t ev;
        uint16_t len;

        eb_boot(0u);
        len = eb_next(dg);
        eb_snap(&b);
        os_frame_test_hook = hooks[i]; /* between reception and delivery, one copy only */
        ev = eb_deliver(dg, len);
        os_frame_test_hook = NULL;
        eb_pc1(&b, ev);
        eb_pc2(&b, EB_CAUSE(OS_REJ_INTERNAL));
        eb_pc3(&b);
        OS_CHECK_EQ_U32(os_frame_healthy(), 0u); /* a node fault latches */
        os_frame_test_reset();
    }
}

OS_TEST(OST_ERR_71)
{
    static uint8_t t8[256];
    uint16_t i;
    uint8_t k;

    for (k = 0u; k < 3u; k++) { /* one bit of one entry of each of the three tables */
        static uint16_t t16[256];
        static uint32_t t32[256];

        os_frame_test_reset();
        (void)memcpy(t8, os_crc8_table, sizeof t8);
        (void)memcpy(t16, os_crc16_table, sizeof t16);
        (void)memcpy(t32, os_crc32_table, sizeof t32);
        t8[37] = (uint8_t)(t8[37] ^ (k == 0u ? 0x10u : 0u));
        t16[37] = (uint16_t)(t16[37] ^ (k == 1u ? 0x0400u : 0u));
        t32[37] = t32[37] ^ (k == 2u ? 0x00010000u : 0u);
        os_crc_test_tab8 = t8;
        os_crc_test_tab16 = t16;
        os_crc_test_tab32 = t32;
        OS_CHECK_EQ_U32(os_crc_check_all(), 0u); /* the boot self-check fails */
        os_frame_init();
        OS_CHECK_EQ_U32(os_frame_healthy(), 0u); /* the node does not start */
        os_frame_test_reset();
        os_crc_test_tab8 = t8; /* and a table that rots after boot is found by the roll check */
        os_crc_test_tab16 = t16;
        os_crc_test_tab32 = t32;
        os_frame_init();
        os_frame_test_reset();
        os_frame_init();
        os_crc_test_tab8 = t8;
        os_crc_test_tab16 = t16;
        os_crc_test_tab32 = t32;
        for (i = 0u; i < 256u; i++) {
            os_frame_tick();
        }
        OS_CHECK_EQ_U32(os_frame_healthy(), 0u);
        OS_CHECK(os_stat_get(OS_REJ_INTERNAL) != 0u);
        os_frame_test_reset();
    }
}

OS_TEST(OST_ERR_72)
{
    os_port_rx_t r;
    eb_snap_t b;
    uint8_t i;

    eb_boot(0u);
    eb_snap(&b); /* the stack call with nothing in the buffer: no old data as new */
    for (i = 0u; i < 4u; i++) {
        os_port_poll(tbs_now);
        OS_CHECK_EQ_U32((uint32_t)os_port_rx_take(&r), 0u);
    }
    eb_pc3(&b);
    OS_CHECK_EQ_U32(eb_mapped(&b), 0u);
    (void)os_fake_inject_skipped(); /* a datagram the seam had to skip: nothing is delivered */
    os_port_poll(tbs_now);
    OS_CHECK_EQ_U32((uint32_t)os_port_rx_take(&r), 0u);
    eb_pc3(&b);
    eb_pc4();
}
