/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * test_os_frame_err.c: reject and fault tests of the frame codec: bit flips, domain, UDID,
 * compare, the two-path fault seam, argument checks and the transmit self-check.
 * Test ids: OST-FRM-13 to 21, 23, 24.
 */
#include <string.h>

#include "os_test.h"
#include "tb_frame.h"

OS_SUITE(os_frame_err);

static const os_frame_ctx_t other_ctx = {{1, 2, 3, 4, 5, 6}, 9};

/** Build a default frame of n bytes with the given id6. Returns: its length. */
static uint16_t mk(uint8_t *dg, uint8_t n, uint8_t id6)
{
    tb_t t;
    tb_default(&t, n, tb_payload());
    t.id6 = id6;
    return tb_build(&t, dg);
}

/** Decode and check the cause, and that exactly one counter moved. */
static void expect_rej(const uint8_t *dg, uint16_t len, os_rej_t cause)
{
    os_frame_t f;
    uint32_t before = tb_stat_sum();
    uint32_t cause_before = os_stat_get((uint8_t)cause);
    OS_CHECK_EQ_U32(os_frame_decode(dg, len, tb_ctx(), &f), cause);
    OS_CHECK_EQ_U32(tb_stat_sum(), before + 1u);
    OS_CHECK_EQ_U32(os_stat_get((uint8_t)cause), cause_before + 1u);
}

OS_TEST(OST_FRM_13)
{
    static const uint8_t ns[2] = {7u, 9u};
    size_t k;
    os_frame_init();
    for (k = 0u; k < 2u; k++) {
        uint8_t n = ns[k];
        uint8_t dg[TB_MAX];
        uint16_t len = mk(dg, n, 0x30u);
        uint16_t sf2 = (uint16_t)(n + 5u + (n > 8u ? 1u : 0u));
        uint16_t bit;
        for (bit = 0u; bit < (uint16_t)(len * 8u); bit++) {
            uint16_t byte = (uint16_t)(bit / 8u);
            os_frame_t f;
            os_rej_t want = byte >= sf2 ? OS_REJ_CRC2 : OS_REJ_CRC1;
            want = byte == 2u ? OS_REJ_LENGTH : want;
            dg[byte] ^= (uint8_t)(1u << (bit % 8u));
            expect_rej(dg, len, want);
            dg[byte] ^= (uint8_t)(1u << (bit % 8u));
            /* PC-4: the next good frame is accepted */
            OS_CHECK_EQ_U32(os_frame_decode(dg, len, tb_ctx(), &f), OS_REJ_NONE);
        }
    }
}

OS_TEST(OST_FRM_14)
{
    static const uint8_t ids[2] = {0x30u, 0x38u};
    size_t k;
    os_frame_init();
    for (k = 0u; k < 2u; k++) {
        tb_t t;
        uint8_t dg[TB_MAX];
        tb_default(&t, 7u, tb_payload());
        t.id6 = ids[k];
        t.sdn = 6u; /* sender domain 6, receiver expects 5, CRCs valid */
        expect_rej(dg, tb_build(&t, dg), OS_REJ_DOMAIN);
    }
}

/** Expected result of a wrong UDID byte i in the current switch state. */
static os_rej_t udid_expect(uint8_t i, uint8_t n)
{
    if (!os_frame_test_sw_udid_before_crc) {
        return OS_REJ_CRC2; /* default: CRC covers the bytes before UDID coding */
    }
    if (i < 2u) {
        return OS_REJ_DOMAIN; /* SDN bits of ADR and ID byte decode wrongly */
    }
    /* Reason: with udid_before_crc the CRC covers the coded bytes; bytes 2..4 (CT hi, TADR,
     * TR) are not compared, so a wrong UDID there is not seen. Test builds only. */
    return (i == 5u && n >= 1u) ? OS_REJ_COMPARE : OS_REJ_NONE;
}

OS_TEST(OST_FRM_15)
{
    static const uint8_t ns[4] = {0u, 1u, 7u, 9u};
    static const uint8_t ids[2] = {0x30u, 0x38u};
    uint8_t i;
    size_t a;
    size_t b;
    os_frame_init();
    for (i = 0u; i < 6u; i++) {
        for (a = 0u; a < 4u; a++) {
            for (b = 0u; b < 2u; b++) {
                tb_t t;
                uint8_t dg[TB_MAX];
                uint8_t wrong[6];
                os_frame_t f;
                os_rej_t want = udid_expect(i, ns[a]);
                memcpy(wrong, tb_ctx()->scm_udid, 6u);
                wrong[i] ^= 0x5Au;
                tb_default(&t, ns[a], tb_payload());
                t.id6 = ids[b];
                t.udid = wrong;
                if (want == OS_REJ_NONE) {
                    uint16_t len = tb_build(&t, dg);
                    OS_CHECK_EQ_U32(os_frame_decode(dg, len, tb_ctx(), &f), OS_REJ_NONE);
                } else {
                    expect_rej(dg, tb_build(&t, dg), want);
                }
            }
        }
    }
}

OS_TEST(OST_FRM_16)
{
    uint8_t dg[TB_MAX];
    os_frame_t f;
    uint16_t len = tb_hex("01bc03000102030f00bc002301010203cd", dg);
    os_frame_init();
    if (os_frame_test_sw_udid_before_crc || os_frame_test_sw_crc16_be) {
        return; /* the SNMT golden holds in every state; the default run is enough */
    }
    OS_CHECK_EQ_U32(os_frame_decode(dg, len, &other_ctx, &f), OS_REJ_NONE);
    OS_CHECK_EQ_U32(f.sdn, 1u);
    OS_CHECK_EQ_U32(f.tadr, 0x123u);
    OS_CHECK_EQ_U32(f.cls, OS_FT_SNMT_RESET_GUARDING);
}

OS_TEST(OST_FRM_17)
{
    uint8_t dg[TB_MAX];
    tb_t t;
    os_frame_init();
    tb_default(&t, 7u, tb_payload());
    t.adr = 0u;
    expect_rej(dg, tb_build(&t, dg), OS_REJ_RANGE);
    t.id6 = 0x2Fu; /* an SNMT frame with ADR 0 */
    t.sdn = 1u;
    expect_rej(dg, tb_build(&t, dg), OS_REJ_RANGE);
}

OS_TEST(OST_FRM_18)
{
    static const uint8_t ns[2] = {7u, 9u};
    uint8_t changed[16];
    size_t k;
    os_frame_init();
    memcpy(changed, tb_payload(), sizeof changed);
    changed[3] ^= 0x10u;
    for (k = 0u; k < 2u; k++) {
        tb_t t;
        uint8_t dg[TB_MAX];
        tb_default(&t, ns[k], changed); /* SF1 changed, CRC1 recomputed, SF2 as before */
        t.db2 = tb_payload();
        expect_rej(dg, tb_build(&t, dg), OS_REJ_COMPARE);
        tb_default(&t, ns[k], tb_payload()); /* SF2 changed, CRC2 recomputed, UDID kept */
        t.db2 = changed;
        expect_rej(dg, tb_build(&t, dg), OS_REJ_COMPARE);
    }
}

OS_TEST(OST_FRM_19)
{
    tb_t t;
    uint8_t dg[TB_MAX];
    os_frame_t f;
    os_frame_init();
    tb_default(&t, 7u, tb_payload());
    t.id6_2 = 0x31u; /* id6 differs between the sub frames */
    expect_rej(dg, tb_build(&t, dg), OS_REJ_COMPARE);
    tb_default(&t, 7u, tb_payload());
    t.sf2_adr_xor = 0x200u; /* SF2 ADR high bits differ: a different domain */
    expect_rej(dg, tb_build(&t, dg), OS_REJ_DOMAIN);
    tb_default(&t, 3u, tb_payload()); /* SNMT: the new SDN is returned, not enforced */
    t.id6 = 0x2Fu;
    t.sf2_adr_xor = 0x200u;
    OS_CHECK_EQ_U32(os_frame_decode(dg, tb_build(&t, dg), tb_ctx(), &f), OS_REJ_NONE);
    OS_CHECK_EQ_U32(f.sdn, 0x205u);
    tb_default(&t, 3u, tb_payload()); /* SF2 ADR equal to SF1 ADR: SDN 0 */
    t.id6 = 0x2Fu;
    t.sdn = 0u;
    expect_rej(dg, tb_build(&t, dg), OS_REJ_RANGE);
}

static void hook_a_db(os_frame_t *a, os_frame_t *b)
{
    (void)b;
    a->db[0] ^= 1u;
}

static void hook_b_ct(os_frame_t *a, os_frame_t *b)
{
    (void)a;
    b->ct ^= 0x100u;
}

static void hook_b_adr(os_frame_t *a, os_frame_t *b)
{
    (void)a;
    b->adr ^= 1u;
}

OS_TEST(OST_FRM_20)
{
    static void (*const hooks[3])(os_frame_t *, os_frame_t *) = {hook_a_db, hook_b_ct,
                                                                 hook_b_adr};
    size_t k;
    for (k = 0u; k < 3u; k++) {
        uint8_t dg[TB_MAX];
        os_frame_t f;
        uint16_t len;
        os_frame_test_reset();
        len = mk(dg, 7u, 0x30u);
        memset(&f, 0x77, sizeof f);
        os_frame_test_hook = hooks[k];
        OS_CHECK_EQ_U32(os_frame_decode(dg, len, tb_ctx(), &f), OS_REJ_INTERNAL);
        OS_CHECK_EQ_U32(os_frame_healthy(), 0u);
        OS_CHECK_EQ_U32(os_stat_get(OS_REJ_INTERNAL), 1u);
        OS_CHECK_EQ_U32(os_stat_get(OS_STAT_RX_OK), 0u);
        OS_CHECK_EQ_U32(f.adr, 0x7777u); /* *out untouched */
    }
    os_frame_test_reset();
}

OS_TEST(OST_FRM_21)
{
    uint8_t dg[TB_MAX];
    uint8_t pat[sizeof(os_frame_t)];
    os_frame_t f;
    uint16_t len;
    tb_t t;
    os_frame_test_reset();
    memset(pat, 0x5C, sizeof pat);
#define CASE_REJECT(want)                                                  \
    do {                                                                   \
        memset(&f, 0x5C, sizeof f);                                        \
        OS_CHECK_EQ_U32(os_frame_decode(dg, len, tb_ctx(), &f), want);     \
        OS_CHECK_MEM(&f, pat, sizeof f);                                   \
    } while (0)
    len = mk(dg, 7u, 0x30u);
    len = (uint16_t)(len - 1u);
    CASE_REJECT(OS_REJ_LENGTH);
    len = mk(dg, 7u, 0x30u);
    dg[0] ^= 1u;
    CASE_REJECT(OS_REJ_CRC1);
    len = mk(dg, 7u, 0x30u);
    dg[len - 1u] ^= 1u;
    CASE_REJECT(OS_REJ_CRC2);
    len = mk(dg, 7u, 0x01u);
    CASE_REJECT(OS_REJ_TYPE);
    tb_default(&t, 7u, tb_payload());
    t.adr = 0u;
    len = tb_build(&t, dg);
    CASE_REJECT(OS_REJ_RANGE);
    tb_default(&t, 7u, tb_payload());
    t.sdn = 6u;
    len = tb_build(&t, dg);
    CASE_REJECT(OS_REJ_DOMAIN);
    tb_default(&t, 7u, tb_payload());
    t.id6_2 = 0x31u;
    len = tb_build(&t, dg);
    CASE_REJECT(OS_REJ_COMPARE);
#undef CASE_REJECT
    os_frame_test_hook = hook_a_db;
    len = mk(dg, 7u, 0x30u);
    memset(&f, 0x5C, sizeof f);
    OS_CHECK_EQ_U32(os_frame_decode(dg, len, tb_ctx(), &f), OS_REJ_INTERNAL);
    OS_CHECK_MEM(&f, pat, sizeof f);
    os_frame_test_reset();
}

OS_TEST(OST_FRM_23)
{
    uint8_t out[TB_MAX];
    os_frame_t f;
    os_frame_ctx_t zero_udid = {{0, 0, 0, 0, 0, 0}, 5u};
    uint8_t cap;
    memset(&f, 0, sizeof f);
#define BAD_CASE(prep, ctxp, outp, capv)                                        \
    do {                                                                        \
        memset(out, 0xEE, sizeof out);                                          \
        f.adr = 0x123u; f.sdn = 5u; f.id6 = 0x30u; f.le = 7u; f.tr = 0u;       \
        f.tadr = 0u; f.ct = 1u;                                                 \
        prep;                                                                   \
        os_frame_test_reset();                                                  \
        OS_CHECK_EQ_U32(os_frame_encode(&f, ctxp, outp, capv), 0u);             \
        OS_CHECK_EQ_U32(os_stat_get(OS_REJ_INTERNAL), 1u);                      \
        OS_CHECK_EQ_U32(os_frame_healthy(), 0u);                                \
    } while (0)
    cap = (uint8_t)OS_FRAME_LEN(7u);
    BAD_CASE((void)0, tb_ctx(), out, (uint16_t)(cap - 1u)); /* cap one short */
    BAD_CASE(f.adr = 0u, tb_ctx(), out, cap);
    BAD_CASE(f.adr = 1024u, tb_ctx(), out, cap);
    BAD_CASE(f.sdn = 0u, tb_ctx(), out, cap);
    BAD_CASE(f.sdn = 1024u, tb_ctx(), out, cap);
    BAD_CASE(f.tr = 64u, tb_ctx(), out, cap);
    BAD_CASE(f.tadr = 1024u, tb_ctx(), out, cap);
    BAD_CASE(f.le = OS_FRAME_PAYLOAD_MAX + 1u, tb_ctx(), out, cap);
    BAD_CASE(f.id6 = 0u, tb_ctx(), out, cap);  /* ILLEGAL */
    BAD_CASE(f.id6 = 0x3Au, tb_ctx(), out, cap); /* slim SSDO */
    BAD_CASE(f.id6 = 0x04u, tb_ctx(), out, cap); /* reserved */
    BAD_CASE((void)0, &zero_udid, out, cap);     /* all-zero UDID on a coded class */
    BAD_CASE((void)0, NULL, out, cap);
    BAD_CASE((void)0, tb_ctx(), NULL, cap);
#undef BAD_CASE
    os_frame_test_reset();
    OS_CHECK_EQ_U32(os_frame_encode(NULL, tb_ctx(), out, sizeof out), 0u);
    OS_CHECK_EQ_U32(out[(uint8_t)OS_FRAME_LEN(7u)], 0xEEu); /* nothing written past cap */
    /* an SNMT frame needs no UDID, so a zero UDID is fine there */
    f.adr = 1u; f.sdn = 1u; f.id6 = 0x2Fu; f.le = 3u; f.tadr = 0x123u; f.ct = 0u;
    OS_CHECK_EQ_U32(os_frame_encode(&f, &zero_udid, out, sizeof out), OS_FRAME_LEN(3u));
    OS_CHECK_EQ_U32(os_stat_get(OS_STAT_TX_OK), 1u);
}

OS_TEST(OST_FRM_24)
{
    static uint8_t bad8[256];
    static uint16_t bad16[256];
    uint8_t out[TB_MAX];
    os_frame_t f;
    uint16_t i;
    memset(&f, 0, sizeof f);
    f.adr = 0x123u; f.sdn = 5u; f.id6 = 0x30u; f.le = 7u; f.ct = 1u;
    os_frame_test_reset();
    for (i = 0u; i < 256u; i++) { /* tables corrupted after init */
        bad8[i] = (uint8_t)(os_crc8_table[i] ^ 0x5Au);
        bad16[i] = (uint16_t)(os_crc16_table[i] ^ 0x5A5Au);
    }
    os_crc_test_tab8 = bad8;
    os_crc_test_tab16 = bad16;
    OS_CHECK_EQ_U32(os_frame_encode(&f, tb_ctx(), out, sizeof out), 0u);
    OS_CHECK_EQ_U32(os_stat_get(OS_REJ_INTERNAL), 1u);
    OS_CHECK_EQ_U32(os_frame_healthy(), 0u);
    os_frame_test_sw_selfcheck = false; /* the switch: without the check the frame is built */
    OS_CHECK_EQ_U32(os_frame_encode(&f, tb_ctx(), out, sizeof out), OS_FRAME_LEN(7u));
    os_frame_test_reset();
    os_frame_test_hook = hook_a_db; /* a code fault between the paths is caught as well */
    OS_CHECK_EQ_U32(os_frame_encode(&f, tb_ctx(), out, sizeof out), 0u);
    OS_CHECK_EQ_U32(os_stat_get(OS_REJ_INTERNAL), 1u);
    os_frame_test_reset();
}
