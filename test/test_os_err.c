/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * test_os_err.c: error class "corruption" of the verification layer (OST-ERR-01 to 09).
 * Every row sends faulty datagrams through the real receive chain (fault injector at the seam,
 * os_port, os_frame_decode, os_spdo_rx) and checks the pass criteria PC-1 to PC-4 by name
 * (errbench.h). Good frames come from the independent builder tb_build. CMD is the 31 B frame
 * (248 bit) of the DEVICE's Rx, STS the 37 B frame (296 bit) of the CONTROLLER's Rx.
 * Sweep sizes by build: see errbench.h.
 */
#include <string.h>

#include "errbench.h"
#include "os_test.h"

OS_SUITE(os_err);

#define PC4_EVERY_TRIPLE 997u
#define PC4_EVERY_RANDOM 1009u
#define BURST_MAX_SHORT 8u
#define BURST_MAX_LONG 32u
#define RND_FLIPS_MIN 4u
#define RND_FLIPS_MAX 10u
#define LE_BYTE 2u
#define BITS 8u
#define ROLES 2u
#define LE_RESERVED_FIRST 241u
#define LE_SHORT_N 7u
#define N_EDGE_SHORT 1u
#define N_EDGE_8 8u
#define N_EDGE_9 9u

/** Datagram of a fresh good frame of the role in force. Returns: length. */
static uint16_t good(uint8_t *dg) { return eb_next(dg); }

/** Byte offset of sub frame 2 for payload n. */
static uint16_t sf2_at(uint8_t n) { return (uint16_t)(n + 5u + (n > 8u ? 1u : 0u)); }

/** Cause the decoder gives for a flip set: LE first, then CRC1 (sub frame 1), else CRC2. */
static uint32_t cause_of(const uint16_t *bits, uint8_t k, uint8_t n)
{
    uint8_t i;
    uint32_t mask = EB_CAUSE(OS_REJ_CRC2);

    for (i = 0u; i < k; i++) {
        if (bits[i] / BITS == LE_BYTE) {
            return EB_CAUSE(OS_REJ_LENGTH);
        }
    }
    for (i = 0u; i < k; i++) {
        if (bits[i] / BITS < sf2_at(n)) {
            mask = EB_CAUSE(OS_REJ_CRC1);
        }
    }
    return mask;
}

/** One faulty datagram through the chain with PC-1 to PC-3 (and PC-4 if pc4). */
static void one(const uint8_t *dg, uint16_t len, const uint16_t *bits, uint8_t k, uint8_t pc4)
{
    eb_snap_t b;
    eb_ev_t ev;

    eb_snap(&b);
    fi_arm_flips(bits, k);
    ev = eb_deliver(dg, len);
    OS_CHECK_EQ_U32(ev.seen, 1u);
    eb_pc1(&b, ev);
    eb_pc2(&b, cause_of(bits, k, dg[LE_BYTE]));
    eb_pc3(&b);
    if (pc4 != 0u) {
        eb_pc4();
    }
}

/** Sweep all flips of order 1, 2 or 3 of the frame of one role. Args: role, order. */
static void sweep(uint8_t role, uint8_t order)
{
    uint8_t dg[TB_MAX];
    uint16_t len;
    uint16_t bits[3];
    uint32_t c = 0u;
    uint32_t stride = order == 1u ? 1u : (order == 2u ? EB_PAIR_STRIDE : EB_TRIPLE_STRIDE);
    uint16_t nbit;

    eb_boot(role);
    eb_fi_on();
    len = good(dg);
    nbit = (uint16_t)(len * BITS);
    for (bits[0] = 0u; bits[0] < nbit; bits[0]++) {
        for (bits[1] = (uint16_t)(bits[0] + 1u); bits[1] < (order >= 2u ? nbit : bits[0] + 2u);
             bits[1]++) {
            for (bits[2] = (uint16_t)(bits[1] + 1u);
                 bits[2] < (order >= 3u ? nbit : bits[1] + 2u); bits[2]++) {
                if (c++ % stride == 0u) {
                    one(dg, len, bits, order, (uint8_t)(order < 3u || c % PC4_EVERY_TRIPLE == 0u));
                }
            }
        }
    }
}

OS_TEST(OST_ERR_01)
{
    uint8_t r;

    for (r = 0u; r < ROLES; r++) { /* CMD then STS: every single bit, 100 % rejected */
        sweep(r, 1u);
    }
}

/** The CRC class edge: payload 1 and 8 (CRC-8) and 9 (CRC-16), flips seen by the decoder. */
static void edge_flips(uint8_t n, uint8_t order)
{
    uint8_t dg[TB_MAX];
    uint8_t bad[TB_MAX];
    tb_t t;
    uint16_t len;
    uint16_t a;
    uint16_t b;
    os_frame_t f;

    tb_default(&t, n, tb_payload());
    len = tb_build(&t, dg);
    os_frame_init();
    for (a = 0u; a < len * BITS; a++) {
        for (b = (order == 2u ? (uint16_t)(a + 1u) : a); b < (order == 2u ? len * BITS : a + 1u);
             b++) {
            uint16_t bits[2] = {a, b};

            (void)memcpy(bad, dg, len);
            fi_flip(bad, bits, order);
            OS_CHECK(os_frame_decode(bad, len, tb_ctx(), &f) != OS_REJ_NONE);
        }
    }
    OS_CHECK_EQ_U32(os_frame_decode(dg, len, tb_ctx(), &f), OS_REJ_NONE);
}

OS_TEST(OST_ERR_01E)
{
    edge_flips(N_EDGE_SHORT, 1u);
    edge_flips(N_EDGE_8, 1u);
    edge_flips(N_EDGE_9, 1u);
    edge_flips(N_EDGE_SHORT, 2u);
    edge_flips(N_EDGE_8, 2u);
}

OS_TEST(OST_ERR_02)
{
    uint8_t r;

    for (r = 0u; r < ROLES; r++) { /* 30,628 pairs at CMD, 43,660 at STS */
        sweep(r, 2u);
    }
}

OS_TEST(OST_ERR_03)
{
    uint8_t r;

    for (r = 0u; r < ROLES; r++) { /* 2,511,496 triples at CMD, 4,278,680 at STS */
        sweep(r, 3u);
    }
}

/** A burst of w bits from bit s with the first and last bit set and `mid` in between. */
static uint8_t burst_bits(uint16_t *bits, uint16_t s, uint8_t w, uint32_t mid)
{
    uint8_t k = 0u;
    uint8_t i;

    bits[k++] = s;
    for (i = 1u; i + 1u < w; i++) {
        if ((mid >> (i - 1u)) & 1u) {
            bits[k++] = (uint16_t)(s + i);
        }
    }
    if (w > 1u) {
        bits[k++] = (uint16_t)(s + w - 1u);
    }
    return k;
}

OS_TEST(OST_ERR_04)
{
    uint8_t dg[TB_MAX];
    uint8_t r;
    uint8_t w;

    for (r = 0u; r < ROLES; r++) { /* bursts of 1 to 8 bits: all of them, every start */
        uint16_t len;
        uint16_t s;

        eb_boot(r);
        eb_fi_on();
        len = good(dg);
        for (w = 1u; w <= BURST_MAX_SHORT; w++) {
            for (s = 0u; s + w <= len * BITS; s++) {
                uint32_t mid;
                uint32_t mids = w > 2u ? (1u << (w - 2u)) : 1u;
                uint16_t bits[FI_MAX_BITS];

                for (mid = 0u; mid < mids; mid++) {
                    uint8_t k = burst_bits(bits, s, w, mid);

                    one(dg, len, bits, k, (uint8_t)(mid == 0u));
                }
            }
        }
    }
}

OS_TEST(OST_ERR_04L)
{
    uint8_t dg[TB_MAX];
    uint8_t r;

    for (r = 0u; r < ROLES; r++) { /* bursts of 9 to 32 bits: random, none accepted */
        uint16_t len;
        uint8_t w;
        uint32_t i;

        eb_boot(r);
        eb_fi_on();
        len = good(dg);
        for (w = BURST_MAX_SHORT + 1u; w <= BURST_MAX_LONG; w++) {
            for (i = 0u; i < EB_RND_N / BURST_MAX_LONG; i++) {
                eb_snap_t b;
                eb_ev_t ev;
                uint16_t s = (uint16_t)fi_below((uint32_t)len * BITS - w + 1u);
                uint8_t d2[TB_MAX];
                uint8_t j;

                (void)memcpy(d2, dg, len);
                d2[s / BITS] ^= (uint8_t)(1u << (s % BITS)); /* first and last bit set */
                d2[(s + w - 1u) / BITS] ^= (uint8_t)(1u << ((s + w - 1u) % BITS));
                for (j = 1u; j + 1u < w; j++) {
                    if (fi_rand() & 1u) {
                        d2[(s + j) / BITS] ^= (uint8_t)(1u << ((s + j) % BITS));
                    }
                }
                eb_snap(&b);
                ev = eb_deliver(d2, len);
                eb_pc1(&b, ev);
                eb_pc2(&b, EB_ANY_CAUSE);
                if (i % PC4_EVERY_RANDOM == 0u) {
                    eb_pc4();
                }
            }
        }
    }
}

OS_TEST(OST_ERR_05)
{
    uint8_t dg[TB_MAX];
    uint8_t r;
    uint32_t i;

    for (r = 0u; r < ROLES; r++) { /* 4 to 10 random flips: zero accepted */
        uint16_t len;

        eb_boot(r);
        eb_fi_on();
        fi_seed(0x5EEDu + r);
        len = good(dg);
        for (i = 0u; i < EB_RND_N; i++) {
            uint16_t bits[FI_MAX_BITS];
            uint8_t k = (uint8_t)(RND_FLIPS_MIN + fi_below(RND_FLIPS_MAX - RND_FLIPS_MIN + 1u));
            uint8_t j;
            uint8_t m;
            eb_snap_t b;
            eb_ev_t ev;

            for (j = 0u; j < k;) { /* distinct bit positions */
                uint16_t v = (uint16_t)fi_below((uint32_t)len * BITS);

                for (m = 0u; m < j && bits[m] != v; m++) {
                }
                if (m == j) {
                    bits[j++] = v;
                }
            }
            eb_snap(&b);
            fi_arm_flips(bits, k);
            ev = eb_deliver(dg, len);
            eb_pc1(&b, ev);
            eb_pc2(&b, EB_ANY_CAUSE);
            if (i % PC4_EVERY_RANDOM == 0u) {
                eb_pc4();
            }
        }
    }
}
