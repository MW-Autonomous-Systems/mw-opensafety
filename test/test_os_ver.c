/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * test_os_ver.c: tests of the verification tooling itself (OST-VER-01, 04, 06): a wrong tool
 * would give false passes. OST-VER-02 and 03 run in tools/rs_check.py (make rs), OST-VER-05 in
 * test_os_ver_gold.c, OST-VER-07 and 08 (mutants) in `make mutants`, OST-VER-09 and 10 are build
 * gates (make ver).
 */
#include <string.h>

#include "errbench.h"
#include "os_port_hw_fake.h"
#include "os_test.h"

OS_SUITE(os_ver);

#define VEC1_LEN 12u
#define VEC2_LEN 13u
#define CRC_MAX_LEN 15u
#define CRC_LONG 240u
#define CRC_BUF 256u
#define SC_FRAMES 24u
#define SC_BYTES 48u
#define SCN_SEED 9u
#define BITS 8u

static const uint8_t v1[VEC1_LEN] = {0x23u, 0xC8u, 0x08u, 0x34u, 0x11u, 0x22u,
                                     0x33u, 0x44u, 0x55u, 0x66u, 0x77u, 0x88u};
static const uint8_t v2[VEC2_LEN] = {0x22u, 0xC8u, 0x12u, 0x56u, 0x30u, 0x11u, 0x22u,
                                     0x33u, 0x44u, 0x55u, 0x66u, 0x77u, 0x88u};

/** The four App. 1 vectors through the table CRC and the bitwise reference. */
OS_TEST(OST_VER_01)
{
    OS_CHECK_EQ_U32(os_crc8(0u, v1, VEC1_LEN), 0x3Cu);          /* poly 0x12F, table */
    OS_CHECK_EQ_U32(os_crc_ref(0x12Fu, 8u, 0u, v1, VEC1_LEN), 0x3Cu);
    OS_CHECK_EQ_U32(os_crc_ref(0x1D5u, 8u, 0u, v2, VEC2_LEN), 0x4Fu);
    OS_CHECK_EQ_U32(os_crc_ref(0x15935u, 16u, 0u, v1, VEC1_LEN), 0x0374u);
    OS_CHECK_EQ_U32(os_crc16(0u, v2, VEC2_LEN), 0x7031u);       /* poly 0x1755B, table */
    OS_CHECK_EQ_U32(os_crc_ref(0x1755Bu, 16u, 0u, v2, VEC2_LEN), 0x7031u);
    OS_CHECK_EQ_U32(tb_crc(v1, VEC1_LEN, 0x12Fu, 8u), 0x3Cu);   /* the independent routine */
    OS_CHECK_EQ_U32(tb_crc(v2, VEC2_LEN, 0x1755Bu, 16u), 0x7031u);
}

/** Table CRC equals the bitwise reference on random buffers of length 0 to 15 and 240. */
OS_TEST(OST_VER_01R)
{
    uint8_t b[CRC_BUF];
    uint16_t len;
    uint32_t i;

    fi_seed(0xC0DEu);
    for (len = 0u; len <= CRC_LONG; len = (uint16_t)(len == CRC_MAX_LEN ? CRC_LONG : len + 1u)) {
        for (i = 0u; i < EB_RND_N / BITS; i++) {
            uint16_t j;

            for (j = 0u; j < len; j++) {
                b[j] = (uint8_t)fi_rand();
            }
            OS_CHECK_EQ_U32(os_crc8(0u, b, len), os_crc_ref(0x12Fu, 8u, 0u, b, len));
            OS_CHECK_EQ_U32(os_crc16(0u, b, len), os_crc_ref(0x1755Bu, 16u, 0u, b, len));
        }
    }
}

/** One run of a scenario with every action kind; returns the log hash and the frame bytes hash. */
static uint32_t scenario_run(uint32_t seed, uint32_t *bytes_hash)
{
    uint8_t dg[TB_MAX];
    uint32_t h = 2166136261u;
    uint32_t k;

    eb_boot(0u);
    eb_fi_on();
    eb_scn_begin();
    eb_scn_put("seed ");
    eb_scn_num(seed);
    eb_scn_put("\n2 flip 5 77 130\n4 trunc 20\n6 extend 4\n8 drop\n10 dup\n"
               "12 replace 0102030405060708090A0B\nevery 5 jitter 7\n");
    OS_CHECK_EQ_U32((uint32_t)eb_scn_load(), 0u);
    for (k = 0u; k < SC_FRAMES; k++) {
        uint16_t len = eb_next(dg);
        eb_ev_t ev = eb_deliver(dg, len);
        uint8_t i;

        h = (h ^ (uint32_t)ev.rej) * 16777619u;
        for (i = 0u; i < len && i < SC_BYTES; i++) {
            h = (h ^ dg[i]) * 16777619u;
        }
        fi_pump(tbs_now / OS_CT_US + 8u);
    }
    *bytes_hash = h;
    return fi_log_hash();
}

/** The injector with a fixed seed twice: identical bytes and event log (OST-VER-04). */
OS_TEST(OST_VER_04)
{
    uint32_t b1;
    uint32_t b2;
    uint32_t b3;
    uint32_t l1 = scenario_run(SCN_SEED, &b1);
    uint32_t l2 = scenario_run(SCN_SEED, &b2);
    uint32_t l3 = scenario_run(SCN_SEED + 1u, &b3);

    OS_CHECK_EQ_U32(l1, l2);
    OS_CHECK_EQ_U32(b1, b2);
    OS_CHECK(l1 != l3 || b1 != b3); /* another seed gives another run: the seed is used */
}

/** The injector action "flip bit k" for every k: exactly one bit differs (OST-VER-06). */
OS_TEST(OST_VER_06)
{
    uint8_t good[TB_MAX];
    uint16_t len;
    uint16_t k;

    eb_boot(0u);
    eb_fi_on();
    len = eb_next(good);
    for (k = 0u; k < len * BITS; k++) {
        uint8_t a[TB_MAX];
        uint8_t via[TB_MAX];
        uint16_t i;
        uint16_t diff = 0u;

        (void)memcpy(a, good, len);
        fi_flip(a, &k, 1u);
        for (i = 0u; i < len; i++) {
            uint8_t x = (uint8_t)(a[i] ^ good[i]);

            diff = (uint16_t)(diff + (uint16_t)((x != 0u) ? 1u : 0u));
            OS_CHECK(x == 0u || (i == k / BITS && x == (uint8_t)(1u << (k % BITS))));
        }
        OS_CHECK_EQ_U32(diff, 1u);
        (void)memcpy(via, good, len); /* the same through the seam hook */
        {
            uint8_t ip[4] = {10u, 0u, 0u, 1u};
            uint8_t out[TB_MAX];
            uint16_t n = 0u;
            uint16_t port = 0u;
            uint8_t src[4];

            fi_arm_flips(&k, 1u);
            OS_CHECK_EQ_U32((uint32_t)os_fake_inject_datagram(ip, EB_PEER_PORT, via, len), 0u);
            OS_CHECK_EQ_U32((uint32_t)os_hw_udp_rx(src, &port, out, TB_MAX, &n), 1u);
            OS_CHECK_MEM(out, a, len);
        }
    }
}

/*
 * The in-process injector and the UDP proxy (tools/ost_proxy.py) read the same scenario text with
 * the same generator and log hash: one fixed scenario over fixed datagrams must give the hash
 * the Python selftest holds (OST-VER-04, same seed same run on both forms).
 */
#define PROXY_HASH 0x4621ab32u
#define PROXY_FRAMES 12u
#define PROXY_LEN 20u

OS_TEST(OST_VER_04B)
{
    static const uint8_t ip[4] = {10u, 0u, 0u, 1u};
    uint32_t i;

    os_fake_reset();
    fi_reset();
    fi_set_source(ip, EB_PEER_PORT);
    fi_install(OS_HW_DIR_RX);
    eb_scn_begin();
    eb_scn_put("seed 5\n1 flip 3 20\n2 trunc 7\n4 extend 5\n5 drop\n6 dup\n"
               "7 replace 0A0B0C0D\nevery 4 jitter 9\n");
    OS_CHECK_EQ_U32((uint32_t)eb_scn_load(), 0u);
    for (i = 0u; i < PROXY_FRAMES; i++) {
        uint8_t dg[PROXY_LEN];
        uint8_t j;

        for (j = 0u; j < PROXY_LEN; j++) {
            dg[j] = (uint8_t)(i * 16u + j);
        }
        OS_CHECK_EQ_U32((uint32_t)os_fake_inject_datagram(ip, EB_PEER_PORT, dg, PROXY_LEN), 0u);
    }
    for (i = 0u; i < PROXY_FRAMES + 1u; i++) { /* the twelve and the copy of the duplicate */
        uint8_t out[TB_MAX];
        uint8_t src[4];
        uint16_t port;
        uint16_t n;

        (void)os_hw_udp_rx(src, &port, out, TB_MAX, &n);
    }
    OS_CHECK_EQ_U32(fi_count(), PROXY_FRAMES);
    OS_CHECK_EQ_U32(fi_log_hash(), PROXY_HASH);
}
