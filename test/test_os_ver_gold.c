/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * test_os_ver_gold.c: cross-check of the codec against frames made by other implementations
 * (OST-VER-05): golden frames of the independent Python builder tools/ost_frame.py
 * (golden_py/golden_py_gen.h, made by `make golden-py`) and every distinct frame of the openSAFETY
 * 1.4 peer (golden_py/golden_iop_gen.h, from os/iop/golden). Both tables are C arrays so the
 * test also runs big-endian under qemu-armeb, where there is no file access.
 */
#include <string.h>

#include "golden_py/golden_iop_gen.h"
#include "golden_py/golden_py_gen.h"
#include "os_test.h"
#include "tb_frame.h"

OS_SUITE(os_ver_gold);

#define FRAME_CAP 64u

/** Codec constants of a golden case: its SDN and UDID. */
static void ctx_of(const gpy_case_t *g, os_frame_ctx_t *c)
{
    (void)memcpy(c->scm_udid, g->udid, sizeof c->scm_udid);
    c->sdn_expect = g->sdn;
}

/** The encoder makes the Python bytes, the decoder reads the Python fields. */
OS_TEST(OST_VER_05)
{
    uint32_t i;

    os_frame_init();
    for (i = 0u; i < GPY_COUNT; i++) {
        const gpy_case_t *g = &gpy_cases[i];
        os_frame_ctx_t c;
        os_frame_t f;
        os_frame_t back;
        uint8_t out[FRAME_CAP];
        uint16_t n;

        ctx_of(g, &c);
        (void)memset(&f, 0, sizeof f);
        f.adr = g->adr;
        f.sdn = g->sdn;
        f.tadr = g->tadr;
        f.ct = g->ct;
        f.id6 = g->id6;
        f.le = g->n;
        f.tr = g->tr;
        (void)memcpy(f.db, g->db, g->n);
        n = os_frame_encode(&f, &c, out, FRAME_CAP);
        OS_CHECK_EQ_U32(n, g->len);
        OS_CHECK_MEM(out, g->bytes, g->len);
        OS_CHECK_EQ_U32(os_frame_decode(g->bytes, g->len, &c, &back), OS_REJ_NONE);
        OS_CHECK_EQ_U32(back.adr, g->adr);
        OS_CHECK_EQ_U32(back.sdn, g->sdn);
        OS_CHECK_EQ_U32(back.tadr, g->tadr);
        OS_CHECK_EQ_U32(back.ct, g->ct);
        OS_CHECK_EQ_U32(back.id6, g->id6);
        OS_CHECK_EQ_U32(back.le, g->n);
        OS_CHECK_EQ_U32(back.tr, g->tr);
        OS_CHECK_MEM(back.db, g->db, g->n);
    }
}

/** The same bytes from the C builder (tb_build): three implementations agree. */
OS_TEST(OST_VER_05B)
{
    uint32_t i;

    for (i = 0u; i < GPY_COUNT; i++) {
        const gpy_case_t *g = &gpy_cases[i];
        uint8_t out[FRAME_CAP];
        tb_t t;
        uint16_t n;

        tb_default(&t, g->n, g->db);
        t.adr = g->adr;
        t.sdn = g->sdn;
        t.tadr = g->tadr;
        t.ct = g->ct;
        t.id6 = g->id6;
        t.tr = g->tr;
        t.udid = g->udid;
        n = tb_build(&t, out);
        OS_CHECK_EQ_U32(n, g->len);
        OS_CHECK_MEM(out, g->bytes, g->len);
    }
}

/** Every frame the 1.4 stack sent decodes, and encoding the result gives the same bytes. */
OS_TEST(OST_VER_05I)
{
    static const os_frame_ctx_t c = {{0x02u, 0u, 0u, 0u, 0u, 0x01u}, GIOP_SDN};
    uint32_t i;

    os_frame_init();
    for (i = 0u; i < GIOP_COUNT; i++) {
        const giop_case_t *g = &giop_cases[i];
        os_frame_t f;
        uint8_t out[FRAME_CAP];
        uint16_t n;

        OS_CHECK_EQ_U32(os_frame_decode(g->bytes, g->len, &c, &f), OS_REJ_NONE);
        n = os_frame_encode(&f, &c, out, FRAME_CAP);
        OS_CHECK_EQ_U32(n, g->len);
        OS_CHECK_MEM(out, g->bytes, g->len);
    }
    OS_CHECK_EQ_U32(os_stat_get(OS_REJ_INTERNAL), 0u);
}
