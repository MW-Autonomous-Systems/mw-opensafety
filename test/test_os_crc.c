/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * test_os_crc.c: unit tests of the CRC routines, the table protection, the counters and the
 * little endian helpers of os_frame.
 * Test ids: OST-FRM-01 to 04 (CRC), 22 (table fault), 25 (statistics), 26 (DTY helpers), and
 * the CRC-32 vectors of OST-SOD-05 for the routine os_sod will use.
 */
#include <string.h>

#include "os_test.h"
#include "tb_frame.h"

OS_SUITE(os_crc);

#ifdef OS_BE_TEST
#define N_RANDOM 3000u /* the big-endian run is emulated; the host run uses the larger count */
#else
#define N_RANDOM 200000u
#endif
#define BUF_MAX 246u
#define V1_LEN 12u
#define V2_LEN 13u

static const uint8_t v1[V1_LEN] = {0x23, 0xC8, 0x08, 0x34, 0x11, 0x22,
                                   0x33, 0x44, 0x55, 0x66, 0x77, 0x88};
static const uint8_t v2[V2_LEN] = {0x22, 0xC8, 0x12, 0x56, 0x30, 0x11, 0x22,
                                   0x33, 0x44, 0x55, 0x66, 0x77, 0x88};

static uint32_t rng = 0x12345678u;

/** xorshift32 pseudo random numbers (no libc). */
static uint32_t rnd(void)
{
    rng ^= rng << 13;
    rng ^= rng >> 17;
    rng ^= rng << 5;
    return rng;
}

/** Table driven CRC-8 or CRC-16 with a locally built table (for the App. 1 side polynomials). */
static uint32_t local_table_crc(const uint8_t *p, uint16_t n, uint32_t poly, uint8_t width)
{
    uint32_t tab[256];
    uint32_t mask = width == 8u ? 0xFFu : 0xFFFFu;
    uint32_t crc = 0u;
    uint16_t i;
    for (i = 0u; i < 256u; i++) {
        uint8_t b = (uint8_t)i;
        tab[i] = os_crc_ref(poly, width, 0u, &b, 1u);
    }
    for (i = 0u; i < n; i++) {
        crc = (width == 8u) ? tab[(crc ^ p[i]) & 0xFFu]
                            : (((crc << 8) & mask) ^ tab[((crc >> 8) ^ p[i]) & 0xFFu]);
    }
    return crc;
}

OS_TEST(OST_FRM_01)
{
    OS_CHECK_EQ_U32(os_crc_ref(0x12Fu, 8u, 0u, v1, V1_LEN), 0x3Cu);
    OS_CHECK_EQ_U32(os_crc_ref(0x15935u, 16u, 0u, v1, V1_LEN), 0x0374u);
    OS_CHECK_EQ_U32(os_crc_ref(0x1D5u, 8u, 0u, v2, V2_LEN), 0x4Fu);
    OS_CHECK_EQ_U32(os_crc_ref(0x1755Bu, 16u, 0u, v2, V2_LEN), 0x7031u);
    OS_CHECK_EQ_U32(os_crc_ref(0x12Fu, 7u, 0u, v1, V1_LEN), 0u); /* unsupported width */
    OS_CHECK_EQ_U32(tb_crc(v1, V1_LEN, 0x12Fu, 8u), 0x3Cu);       /* independent routine */
}

OS_TEST(OST_FRM_02)
{
    OS_CHECK_EQ_U32(os_crc8(0u, v1, V1_LEN), 0x3Cu);
    OS_CHECK_EQ_U32(os_crc16(0u, v2, V2_LEN), 0x7031u);
    OS_CHECK_EQ_U32(local_table_crc(v1, V1_LEN, 0x15935u, 16u), 0x0374u);
    OS_CHECK_EQ_U32(local_table_crc(v2, V2_LEN, 0x1D5u, 8u), 0x4Fu);
}

OS_TEST(OST_FRM_03)
{
    uint8_t buf[BUF_MAX];
    uint32_t it;
    uint16_t i;
    uint16_t bad = 0u;
    for (i = 0u; i < 256u; i++) { /* every single byte, all three widths */
        uint8_t b = (uint8_t)i;
        bad = (uint16_t)(bad + (os_crc8(0u, &b, 1u) != os_crc_ref(0x12Fu, 8u, 0u, &b, 1u)));
        bad = (uint16_t)(bad + (os_crc16(0u, &b, 1u) != os_crc_ref(0x1755Bu, 16u, 0u, &b, 1u)));
        bad = (uint16_t)(bad + (os_crc32(0u, &b, 1u) != os_crc_ref(0x1EDC6F41u, 32u, 0u, &b, 1u)));
    }
    OS_CHECK_EQ_U32(bad, 0u);
    for (it = 0u; it < N_RANDOM; it++) {
        uint16_t n = (uint16_t)(rnd() % BUF_MAX);
        for (i = 0u; i < n; i++) {
            buf[i] = (uint8_t)rnd();
        }
        bad = (uint16_t)(bad + (os_crc8(0u, buf, n) != os_crc_ref(0x12Fu, 8u, 0u, buf, n)));
        bad = (uint16_t)(bad + (os_crc16(0u, buf, n) != os_crc_ref(0x1755Bu, 16u, 0u, buf, n)));
        if (it % 16u == 0u) {
            uint32_t c32 = os_crc_ref(0x1EDC6F41u, 32u, 0u, buf, n);
            bad = (uint16_t)(bad + (os_crc32(0u, buf, n) != c32));
        }
    }
    OS_CHECK_EQ_U32(bad, 0u);
}

OS_TEST(OST_FRM_04)
{
    uint8_t buf[40];
    uint16_t i;
    uint16_t k;
    uint16_t bad = 0u;
    for (i = 0u; i < sizeof buf; i++) {
        buf[i] = (uint8_t)rnd();
    }
    for (k = 0u; k <= sizeof buf; k++) {
        uint16_t m = (uint16_t)(sizeof buf - k);
        uint8_t w8 = os_crc8(0u, buf, sizeof buf);
        uint16_t w16 = os_crc16(0u, buf, sizeof buf);
        uint32_t w32 = os_crc32(0u, buf, sizeof buf);
        bad = (uint16_t)(bad + (os_crc8(os_crc8(0u, buf, k), &buf[k], m) != w8));
        bad = (uint16_t)(bad + (os_crc16(os_crc16(0u, buf, k), &buf[k], m) != w16));
        bad = (uint16_t)(bad + (os_crc32(os_crc32(0u, buf, k), &buf[k], m) != w32));
    }
    OS_CHECK_EQ_U32(bad, 0u);
}

/** Vectors of OST-SOD-05 for os_crc32: "123456789", four zero bytes, 00..FF twice. */
OS_TEST(OST_FRM_CRC32_VECTORS)
{
    static const uint8_t digits[9] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    uint8_t zeros[4] = {0, 0, 0, 0};
    uint8_t ramp[512];
    uint16_t i;
    for (i = 0u; i < sizeof ramp; i++) {
        ramp[i] = (uint8_t)i;
    }
    OS_CHECK_EQ_U32(os_crc32(0u, digits, sizeof digits), 0xC052A8C8u);
    OS_CHECK_EQ_U32(os_crc32(0u, zeros, sizeof zeros), 0u);
    OS_CHECK_EQ_U32(os_crc32(0u, ramp, sizeof ramp), 0x4D7E2031u);
}

static uint8_t t8[256];
static uint16_t t16[256];
static uint32_t t32[256];

/** Copy the three pristine tables into patchable RAM copies. */
static void copy_tables(void)
{
    memcpy(t8, os_crc8_table, sizeof t8);
    memcpy(t16, os_crc16_table, sizeof t16);
    memcpy(t32, os_crc32_table, sizeof t32);
}

/** Point the CRC routines at the RAM copies. */
static void use_copies(void)
{
    os_crc_test_tab8 = t8;
    os_crc_test_tab16 = t16;
    os_crc_test_tab32 = t32;
}

OS_TEST(OST_FRM_22)
{
    uint16_t pass;
    uint16_t first;
    os_frame_test_reset();
    OS_CHECK_EQ_U32(os_frame_healthy(), 1u);
    OS_CHECK_EQ_U32(os_crc_check_all(), 1u);
    /* one corrupt entry in each table: init finds it */
    copy_tables();
    t8[77] ^= 1u;
    use_copies();
    os_frame_init();
    OS_CHECK_EQ_U32(os_frame_healthy(), 0u);
    copy_tables();
    t16[78] ^= 0x100u;
    use_copies();
    os_frame_init();
    OS_CHECK_EQ_U32(os_frame_healthy(), 0u);
    copy_tables();
    t32[79] ^= 0x80000000u;
    use_copies();
    os_frame_init();
    OS_CHECK_EQ_U32(os_frame_healthy(), 0u);
    /* whole tables zero: the App. 1 vectors fail as well */
    memset(t8, 0, sizeof t8);
    memset(t16, 0, sizeof t16);
    use_copies();
    OS_CHECK_EQ_U32(os_crc_check_all(), 0u);
    /* patched after init: the roll check finds it by pass 256 at the latest */
    os_frame_test_reset();
    copy_tables();
    use_copies();
    OS_CHECK_EQ_U32(os_frame_healthy(), 1u);
    t16[200] ^= 1u;
    first = 0u;
    for (pass = 1u; pass <= 256u; pass++) {
        os_frame_tick();
        if (first == 0u && os_stat_get(OS_REJ_INTERNAL) != 0u) {
            first = pass;
        }
    }
    OS_CHECK_EQ_U32(first, 201u);
    OS_CHECK_EQ_U32(os_frame_healthy(), 0u);
    os_frame_test_reset();
    OS_CHECK_EQ_U32(os_frame_healthy(), 1u);
}

OS_TEST(OST_FRM_25)
{
    uint8_t c;
    os_frame_test_reset();
    for (c = (uint8_t)OS_REJ_CRC1; c < (uint8_t)OS_REJ_COUNT; c++) {
        os_frame_reject((os_rej_t)c);
        os_frame_reject((os_rej_t)c);
        OS_CHECK_EQ_U32(os_stat_get(c), 2u);
    }
    os_frame_reject(OS_REJ_NONE);          /* not a cause */
    os_frame_reject(OS_REJ_COUNT);         /* out of range */
    OS_CHECK_EQ_U32(os_stat_get(OS_REJ_NONE), 0u);
    OS_CHECK_EQ_U32(os_stat_get(OS_STAT_COUNT), 0u);
    OS_CHECK_EQ_U32(os_stat_get(255u), 0u);
    OS_CHECK_EQ_U32(os_stat_get(OS_STAT_RX_OK), 0u);
    os_frame_test_set_stat(OS_REJ_SEQ, 0xFFFFFFFFu);
    os_frame_reject(OS_REJ_SEQ);
    OS_CHECK_EQ_U32(os_stat_get(OS_REJ_SEQ), 0xFFFFFFFFu); /* saturates, no wrap */
    os_frame_test_set_stat(255u, 7u);                      /* out of range: ignored */
    OS_CHECK_EQ_U32(os_stat_get(255u), 0u);
    os_frame_test_reset();
}

OS_TEST(OST_FRM_26)
{
    uint8_t b[4];
    uint16_t v;
    uint16_t bad = 0u;
    os_put_u16(b, 0x010Au);
    OS_CHECK_EQ_U32(b[0], 0x0Au);
    OS_CHECK_EQ_U32(b[1], 0x01u);
    os_put_u16(b, (uint16_t)-266); /* INTEGER16 -266 */
    OS_CHECK_EQ_U32(b[0], 0xF6u);
    OS_CHECK_EQ_U32(b[1], 0xFEu);
    os_put_u16(b, 0x21Cu); /* UNSIGNED10 0x21C: two bytes 1C 02 */
    OS_CHECK_EQ_U32(b[0], 0x1Cu);
    OS_CHECK_EQ_U32(b[1], 0x02u);
    os_put_u32(b, 0x01020304u);
    OS_CHECK_EQ_U32(b[0], 4u);
    OS_CHECK_EQ_U32(b[1], 3u);
    OS_CHECK_EQ_U32(b[2], 2u);
    OS_CHECK_EQ_U32(b[3], 1u);
    OS_CHECK_EQ_U32(os_get_u32(b), 0x01020304u);
    for (v = 0u; v < 0xFFFFu; v++) {
        os_put_u16(b, v);
        bad = (uint16_t)(bad + (os_get_u16(b) != v));
    }
    OS_CHECK_EQ_U32(bad, 0u);
}
