/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * test_os_frame.c: unit tests of the frame codec: golden frames, class table, round trip,
 * length rules, build switches.
 * Test ids: OST-FRM-05 to 12, 27, 28, 31. Golden frames come from the offline calculation
 *; the independent builder tb_frame.c cross-checks every frame.
 */
#include <string.h>

#include "os_test.h"
#include "tb_frame.h"

OS_SUITE(os_frame);

#ifdef OS_BE_TEST
#define N_ROUND 2000u
#else
#define N_ROUND 100000u
#endif

/** One golden frame: fields and the bytes in the default, udid_before_crc and crc16 states. */
typedef struct {
    const char *name;
    uint8_t n, id6;
    uint16_t adr, sdn, tadr, ct;
    const char *hex;   /* default switches */
    const char *hex_u; /* switch udid_before_crc; NULL = no golden (skip) */
    const char *hex_e; /* switch crc16_big_endian; NULL = same as default */
} golden_t;

static const golden_t gold[] = {
    {"G0", 0, 0x30, 0x123, 5, 0, 0xBEEF, "23c100efc286601ca3a4b2", NULL, NULL},
    {"G1", 1, 0x30, 0x123, 5, 0, 0xBEEF, "23c101ef10fb86601ca3a4b5cd", NULL, NULL},
    {"G7", 7, 0x30, 0x123, 5, 0, 0xBEEF, "23c107ef102030405060702786601ca3a4b52030405060705c",
     "23c107ef102030405060702786601ca3a4b520304050607083", NULL},
    {"G8", 8, 0x30, 0x123, 5, 0, 0xBEEF, "23c108ef10203040506070803486601ca3a4b52030405060708040",
     NULL, NULL},
    {"G9", 9, 0x30, 0x123, 5, 0, 0xBEEF,
     "23c109ef102030405060708090c23f86601ca3a4b520304050607080905039",
     "23c109ef102030405060708090c23f86601ca3a4b52030405060708090c249",
     "23c109ef1020304050607080903fc286601ca3a4b520304050607080903950"},
    {"GS", 3, 0x2F, 1, 1, 0x123, 0, "01bc03000102030f00bc002301010203cd",
     "01bc03000102030f00bc002301010203cd", NULL},
};
#define N_GOLD (sizeof gold / sizeof gold[0])

static const uint8_t gs_payload[3] = {1, 2, 3};

/** Payload of a golden row: 10 20 30 ... or 01 02 03 for the SNMT frame. */
static const uint8_t *gold_db(const golden_t *g)
{
    return g->id6 == 0x2Fu ? gs_payload : tb_payload();
}

/** Golden hex for the current switch state; NULL means the row has no golden here. */
static const char *gold_hex(const golden_t *g)
{
    if (os_frame_test_sw_udid_before_crc) {
        return os_frame_test_sw_crc16_be ? NULL : g->hex_u;
    }
    if (os_frame_test_sw_crc16_be && g->hex_e != NULL) {
        return g->hex_e;
    }
    return g->hex;
}

/** Make an os_frame_t from a golden row. */
static void gold_frame(const golden_t *g, os_frame_t *f)
{
    memset(f, 0, sizeof *f);
    f->adr = g->adr;
    f->sdn = g->sdn;
    f->tadr = g->tadr;
    f->ct = g->ct;
    f->id6 = g->id6;
    f->le = g->n;
    memcpy(f->db, gold_db(g), g->n);
}

/** Make the builder description of a golden row. */
static void gold_tb(const golden_t *g, tb_t *t)
{
    tb_default(t, g->n, gold_db(g));
    t->adr = g->adr;
    t->sdn = g->sdn;
    t->tadr = g->tadr;
    t->ct = g->ct;
    t->id6 = g->id6;
}

OS_TEST(OST_FRM_05)
{
    uint8_t out[TB_MAX];
    uint8_t want[TB_MAX];
    uint8_t ind[TB_MAX];
    size_t i;
    os_frame_init();
    for (i = 0u; i < N_GOLD; i++) {
        os_frame_t f;
        tb_t t;
        const char *hex = gold_hex(&gold[i]);
        uint16_t len;
        uint16_t ilen;
        gold_frame(&gold[i], &f);
        gold_tb(&gold[i], &t);
        len = os_frame_encode(&f, tb_ctx(), out, sizeof out);
        ilen = tb_build(&t, ind);
        OS_CHECK_EQ_U32(len, ilen);
        OS_CHECK_EQ_U32(len, OS_FRAME_LEN(gold[i].n));
        OS_CHECK_MEM(out, ind, ilen);
        if (hex != NULL) {
            OS_CHECK_EQ_U32(tb_hex(hex, want), len);
            OS_CHECK_MEM(out, want, len);
        }
    }
}

OS_TEST(OST_FRM_06)
{
    uint8_t dg[TB_MAX];
    size_t i;
    os_frame_init();
    for (i = 0u; i < N_GOLD; i++) {
        os_frame_t want;
        os_frame_t got;
        const char *hex = gold_hex(&gold[i]);
        uint16_t len;
        if (hex == NULL) {
            continue;
        }
        len = tb_hex(hex, dg);
        gold_frame(&gold[i], &want);
        memset(&got, 0xAA, sizeof got);
        OS_CHECK_EQ_U32(os_frame_decode(dg, len, tb_ctx(), &got), OS_REJ_NONE);
        OS_CHECK_EQ_U32(got.adr, want.adr);
        OS_CHECK_EQ_U32(got.sdn, want.sdn);
        OS_CHECK_EQ_U32(got.tadr, want.tadr);
        OS_CHECK_EQ_U32(got.ct, want.ct);
        OS_CHECK_EQ_U32(got.id6, want.id6);
        OS_CHECK_EQ_U32(got.le, want.le);
        OS_CHECK_EQ_U32(got.tr, 0u);
        OS_CHECK_EQ_U32(got.cls, (uint8_t)os_frame_class(want.id6));
        OS_CHECK_MEM(got.db, want.db, want.le);
    }
    OS_CHECK_EQ_U32(os_stat_get(OS_REJ_CRC1) + os_stat_get(OS_REJ_CRC2), 0u);
}

/** Valid id6 codes (Tab. 5): SNMT 6 + reset guarding, SPDO 3 x 2, SSDO 2. */
static const uint8_t valid_id6[] = {0x28, 0x29, 0x2A, 0x2B, 0x2C, 0x2D, 0x2F,
                                    0x30, 0x31, 0x32, 0x33, 0x34, 0x35, 0x38, 0x39};
#define N_VALID (sizeof valid_id6 / sizeof valid_id6[0])

static uint32_t rng = 0xC0FFEE11u;

/** xorshift32 pseudo random numbers (no libc). */
static uint32_t rnd(void)
{
    rng ^= rng << 13;
    rng ^= rng >> 17;
    rng ^= rng << 5;
    return rng;
}

OS_TEST(OST_FRM_07)
{
    uint32_t it;
    uint16_t bad = 0u;
    os_frame_init();
    for (it = 0u; it < N_ROUND; it++) {
        os_frame_t f;
        os_frame_t g;
        tb_t t;
        uint8_t out[TB_MAX];
        uint8_t ind[TB_MAX];
        uint8_t i;
        uint16_t len;
        uint16_t ilen;
        memset(&f, 0, sizeof f);
        f.id6 = valid_id6[rnd() % N_VALID];
        f.le = (uint8_t)(rnd() % (OS_FRAME_PAYLOAD_MAX + 1u));
        f.adr = (uint16_t)(1u + rnd() % 1023u);
        f.tadr = (uint16_t)(rnd() % 1024u);
        f.tr = (uint8_t)(rnd() % 64u);
        f.ct = (uint16_t)rnd();
        f.sdn = tb_coded(f.id6) != 0u ? 5u : (uint16_t)(1u + rnd() % 1023u);
        for (i = 0u; i < f.le; i++) {
            f.db[i] = (uint8_t)rnd();
        }
        tb_default(&t, f.le, f.db);
        t.adr = f.adr; t.tadr = f.tadr; t.tr = f.tr; t.ct = f.ct; t.id6 = f.id6; t.sdn = f.sdn;
        len = os_frame_encode(&f, tb_ctx(), out, sizeof out);
        ilen = tb_build(&t, ind);
        bad = (uint16_t)(bad + (len != ilen || len != OS_FRAME_LEN(f.le)));
        bad = (uint16_t)(bad + (memcmp(out, ind, ilen) != 0));
        bad = (uint16_t)(bad + (os_frame_decode(out, len, tb_ctx(), &g) != OS_REJ_NONE));
        bad = (uint16_t)(bad + (g.adr != f.adr || g.tadr != f.tadr || g.tr != f.tr));
        bad = (uint16_t)(bad + (g.ct != f.ct || g.id6 != f.id6 || g.sdn != f.sdn || g.le != f.le));
        bad = (uint16_t)(bad + (memcmp(g.db, f.db, f.le) != 0));
    }
    OS_CHECK_EQ_U32(bad, 0u);
}

/** Independent class rule for the table test. */
static os_ftype_t expect_class(uint8_t id6)
{
    static const os_ftype_t snmt[] = {OS_FT_SNMT_REQ_UDID, OS_FT_SNMT_RSP_UDID,
                                      OS_FT_SNMT_ASSIGN_SADR, OS_FT_SNMT_SADR_ASSIGNED,
                                      OS_FT_SNMT_SVC_REQ, OS_FT_SNMT_SVC_RSP};
    if (id6 < 2u) {
        return OS_FT_ILLEGAL;
    }
    if (id6 >= 0x28u && id6 <= 0x2Du) {
        return snmt[id6 - 0x28u];
    }
    if (id6 == 0x2Fu) {
        return OS_FT_SNMT_RESET_GUARDING;
    }
    if (id6 >= 0x30u && id6 <= 0x35u) {
        return (os_ftype_t)((uint8_t)OS_FT_SPDO_DATA + ((id6 - 0x30u) / 2u));
    }
    if (id6 == 0x38u || id6 == 0x39u) {
        return id6 == 0x38u ? OS_FT_SSDO_REQ : OS_FT_SSDO_RSP;
    }
    return (id6 == 0x3Au || id6 == 0x3Bu) ? OS_FT_UNSUPPORTED : OS_FT_RESERVED;
}

OS_TEST(OST_FRM_08)
{
    uint8_t i;
    uint16_t bad = 0u;
    for (i = 0u; i < 64u; i++) {
        bad = (uint16_t)(bad + (os_frame_class(i) != expect_class(i)));
    }
    OS_CHECK_EQ_U32(bad, 0u);
    OS_CHECK_EQ_U32(os_frame_class(0u), OS_FT_ILLEGAL);
    OS_CHECK_EQ_U32(os_frame_class(0x3Au), OS_FT_UNSUPPORTED);
    OS_CHECK_EQ_U32(os_frame_class(0x70u), os_frame_class(0x30u)); /* only 6 bits are used */
}

OS_TEST(OST_FRM_09)
{
    uint8_t id6;
    uint16_t accepted = 0u;
    os_frame_init();
    for (id6 = 0u; id6 < 64u; id6++) {
        tb_t t;
        uint8_t dg[TB_MAX];
        os_frame_t f;
        uint16_t len;
        uint32_t before;
        uint8_t ok = (uint8_t)(expect_class(id6) > OS_FT_UNSUPPORTED);
        tb_default(&t, 7u, tb_payload());
        t.id6 = id6;
        len = tb_build(&t, dg);
        before = tb_stat_sum();
        if (ok != 0u) {
            OS_CHECK_EQ_U32(os_frame_decode(dg, len, tb_ctx(), &f), OS_REJ_NONE);
            accepted++;
        } else {
            OS_CHECK_EQ_U32(os_frame_decode(dg, len, tb_ctx(), &f), OS_REJ_TYPE);
        }
        OS_CHECK_EQ_U32(tb_stat_sum(), before + 1u); /* exactly one counter moves */
    }
    OS_CHECK_EQ_U32(accepted, N_VALID);
}

OS_TEST(OST_FRM_10)
{
    uint8_t n;
    os_frame_init();
    for (n = 0u; n <= OS_FRAME_PAYLOAD_MAX; n++) {
        tb_t t;
        uint8_t dg[TB_MAX];
        os_frame_t f;
        uint16_t len;
        uint16_t cut;
        tb_default(&t, n, tb_payload());
        len = tb_build(&t, dg);
        OS_CHECK_EQ_U32(len, OS_FRAME_LEN(n));
        OS_CHECK_EQ_U32(os_frame_decode(dg, len, tb_ctx(), &f), OS_REJ_NONE);
        /* every cut length, and longer by 1 to 8: LENGTH, never a read past len */
        for (cut = 0u; cut < len; cut++) {
            (void)tb_build(&t, dg);
            memset(&dg[cut], 0xEE, (size_t)(TB_MAX - cut)); /* poison after the cut */
            OS_CHECK_EQ_U32(os_frame_decode(dg, cut, tb_ctx(), &f), OS_REJ_LENGTH);
        }
        (void)tb_build(&t, dg);
        memset(&dg[len], 0xEE, (size_t)(TB_MAX - len));
        for (cut = 1u; cut <= 8u; cut++) {
            OS_CHECK_EQ_U32(os_frame_decode(dg, (uint16_t)(len + cut), tb_ctx(), &f),
                            OS_REJ_LENGTH);
        }
    }
}

OS_TEST(OST_FRM_11)
{
    uint8_t dg[TB_MAX];
    os_frame_t f;
    uint8_t le;
    os_frame_init();
    memset(dg, 0, sizeof dg);
    /* LE 241..255 and 17 with a datagram length that passes the first length check */
    for (le = 241u; le != 0u; le++) {
        dg[2] = le;
        OS_CHECK_EQ_U32(os_frame_decode(dg, OS_FRAME_LEN_MAX, tb_ctx(), &f), OS_REJ_LENGTH);
    }
    dg[2] = OS_FRAME_PAYLOAD_MAX + 1u;
    OS_CHECK_EQ_U32(os_frame_decode(dg, OS_FRAME_LEN_MAX, tb_ctx(), &f), OS_REJ_LENGTH);
    OS_CHECK_EQ_U32(os_stat_get(OS_REJ_LENGTH), 16u);
}

OS_TEST(OST_FRM_12)
{
    uint8_t dg[TB_MAX];
    os_frame_t f;
    os_frame_init();
    memset(dg, 0, sizeof dg);
    dg[2] = 9u; /* n = 9 needs CRC-16 and 31 bytes; a CRC-8 frame is 29 */
    OS_CHECK_EQ_U32(os_frame_decode(dg, 29u, tb_ctx(), &f), OS_REJ_LENGTH);
    dg[2] = 8u; /* n = 8 needs CRC-8 and 27 bytes; a CRC-16 frame is 29 */
    OS_CHECK_EQ_U32(os_frame_decode(dg, 29u, tb_ctx(), &f), OS_REJ_LENGTH);
    OS_CHECK_EQ_U32(os_stat_get(OS_REJ_LENGTH), 2u);
}

OS_TEST(OST_FRM_27)
{
    /* Unaligned buffers and an explicit byte order: the bytes must not depend on the core. */
    uint8_t raw[TB_MAX + 3];
    size_t i;
    os_frame_init();
    for (i = 0u; i < N_GOLD; i++) {
        os_frame_t f;
        os_frame_t g;
        const char *hex = gold_hex(&gold[i]);
        uint8_t want[TB_MAX];
        uint16_t len;
        if (hex == NULL) {
            continue;
        }
        gold_frame(&gold[i], &f);
        len = os_frame_encode(&f, tb_ctx(), &raw[1], (uint16_t)(sizeof raw - 1u));
        OS_CHECK_EQ_U32(tb_hex(hex, want), len);
        OS_CHECK_MEM(&raw[1], want, len);
        OS_CHECK_EQ_U32(os_frame_decode(&raw[1], len, tb_ctx(), &g), OS_REJ_NONE);
        OS_CHECK_EQ_U32(g.ct, f.ct);
    }
}

/** Run the golden checks for the three switch states with the App. 1 rows. */
OS_TEST(OST_FRM_28)
{
    uint8_t dg[TB_MAX];
    uint8_t out[TB_MAX];
    os_frame_t f;
    os_frame_t g;
    size_t k;
    os_frame_init();
    for (k = 0u; k < N_GOLD; k++) {
        const golden_t *gd = &gold[k];
        if (gd->n != 7u && gd->n != 9u) {
            continue;
        }
        gold_frame(gd, &f);
        os_frame_test_sw_udid_before_crc = true; /* G7B, G9B */
        OS_CHECK_EQ_U32(tb_hex(gd->hex_u, dg), os_frame_encode(&f, tb_ctx(), out, sizeof out));
        OS_CHECK_MEM(out, dg, OS_FRAME_LEN(gd->n));
        OS_CHECK_EQ_U32(os_frame_decode(dg, OS_FRAME_LEN(gd->n), tb_ctx(), &g), OS_REJ_NONE);
        os_frame_test_sw_udid_before_crc = false;
        /* the default build refuses the udid_before_crc bytes (CRC2) */
        OS_CHECK_EQ_U32(os_frame_decode(dg, OS_FRAME_LEN(gd->n), tb_ctx(), &g), OS_REJ_CRC2);
        if (gd->hex_e != NULL) { /* G9E */
            os_frame_test_sw_crc16_be = true;
            OS_CHECK_EQ_U32(tb_hex(gd->hex_e, dg), os_frame_encode(&f, tb_ctx(), out, sizeof out));
            OS_CHECK_MEM(out, dg, OS_FRAME_LEN(gd->n));
            OS_CHECK_EQ_U32(os_frame_decode(dg, OS_FRAME_LEN(gd->n), tb_ctx(), &g), OS_REJ_NONE);
            os_frame_test_sw_crc16_be = false;
            OS_CHECK_EQ_U32(os_frame_decode(dg, OS_FRAME_LEN(gd->n), tb_ctx(), &g), OS_REJ_CRC1);
        }
    }
}

/** Switch states of OST-FRM-31: both build switches set each way. */
OS_TEST(OST_FRM_31)
{
    uint8_t st;
    for (st = 0u; st < 4u; st++) {
        os_frame_test_sw_udid_before_crc = (st & 1u) != 0u;
        os_frame_test_sw_crc16_be = (st & 2u) != 0u;
        OST_FRM_05();
        OST_FRM_06();
        OST_FRM_07();
        OST_FRM_09();
        OST_FRM_10();
        OST_FRM_13();
        OST_FRM_14();
        OST_FRM_15();
        OST_FRM_18();
        OST_FRM_19();
    }
    os_frame_test_reset();
}
