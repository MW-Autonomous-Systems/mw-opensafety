/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * test_os_sod.c: unit tests of the static SOD: objects, image and its checks, snapshots, the
 * typed records and payload mapping, counters, error register.
 * Test ids: OST-SOD-01 to 11, 19 to 27, 29 to 31 and extra branch tests named OST-SOD-X*.
 * The commissioning, restart and background tests are in test_os_sod_com.c.
 */
#include "../src/os_sod_priv.h"
#include "os_port_hw_fake.h"
#include "os_test.h"
#include "tb_sod.h"

OS_SUITE(os_sod);

#define ROLE ((uint8_t)(OS_SNMT_WITH_SCM != 0u ? TB_CONTROLLER : TB_DEVICE))
#define N ((uint8_t)OS_SOD_INST)
#define NOSUB 0x06090011ul
#define NOOBJ 0x06020000ul

/** Read an object; value into *v (little endian, up to 4 bytes), length into *n. Returns: code. */
static uint32_t rd(uint16_t idx, uint8_t sub, uint32_t *v, uint8_t *n)
{
    uint8_t b[16];
    uint8_t len = (uint8_t)sizeof b;
    uint32_t ac = os_sod_read(tb_s, 0u, idx, sub, b, &len);
    if (ac == 0u && v != NULL) {
        *v = len >= 4u ? os_get_u32(b) : (len >= 2u ? os_get_u16(b) : b[0]);
    }
    if (n != NULL) {
        *n = len;
    }
    return ac;
}

static uint32_t val(uint16_t idx, uint8_t sub)
{
    uint32_t v = 0xDEADBEEFu;
    OS_CHECK(rd(idx, sub, &v, NULL) == 0u);
    return v;
}

/** Boot with one damaged image byte (valid CRCs). Returns: init result. */
static os_sod_res_t boot_patched(int off, uint8_t v)
{
    tb_opts_clear();
    tb_opts.img_off = off;
    tb_opts.img_val = v;
    tb_load(0u, 1u);
    return os_sod_init(tb_s, N, (os_sod_role_t)ROLE);
}

OS_TEST(OST_SOD_01)
{
    static const uint16_t have[] = {0x1001u, 0x1004u, 0x100Cu, 0x100Du, 0x100Eu, 0x1018u, 0x1019u,
                                    0x1200u, 0x1400u, 0x1800u, 0x1C00u, 0xC000u, 0x6000u, 0x6100u};
    static const uint16_t none[] = {0x1002u, 0x1003u, 0x1201u, 0x1202u, 0x1401u, 0x1801u,
                                    0x1C01u, 0xC001u, 0x2800u, 0x6001u, 0x6101u, 0x0000u};
    unsigned k;
    OS_CHECK(tb_boot() == OS_SOD_OK);
    for (k = 0u; k < sizeof have / sizeof have[0]; k++) {
        OS_CHECK(rd(have[k], 0u, NULL, NULL) == 0u);
    }
    for (k = 0u; k < sizeof none / sizeof none[0]; k++) {
        OS_CHECK(rd(none[k], 0u, NULL, NULL) == NOOBJ);
        OS_CHECK(os_sod_exists(none[k], 0u) == NOOBJ);
    }
}

OS_TEST(OST_SOD_02)
{
    OS_CHECK(tb_boot() == OS_SOD_OK);
    OS_CHECK_EQ_U32(val(0x100Cu, 0u), 2u);
    OS_CHECK_EQ_U32(val(0x1018u, 0u), 9u);
    OS_CHECK_EQ_U32(val(0x1200u, 0u), 4u);
    OS_CHECK_EQ_U32(val(0x1400u, 0u), 0x0Cu);
    OS_CHECK_EQ_U32(val(0x1C00u, 0u), 3u);
    OS_CHECK_EQ_U32(val(0x1004u, 0u), 0x0Eu);
    OS_CHECK_EQ_U32(val(0x1800u, 0u), ROLE == TB_DEVICE ? 5u : 7u);
    OS_CHECK_EQ_U32(val(0xC000u, 0u), ROLE == TB_DEVICE ? 7u : 5u);
    OS_CHECK_EQ_U32(val(0x6000u, 0u), 5u);
    OS_CHECK_EQ_U32(val(0x6100u, 0u), 7u);
}

OS_TEST(OST_SOD_03)
{
    /* idx, sub, length */
    static const uint16_t t[][3] = {
        {0x1001, 0, 1}, {0x1004, 0, 1}, {0x1004, 1, 4}, {0x1004, 14, 4}, {0x100C, 0, 1},
        {0x100C, 1, 4}, {0x100C, 2, 1}, {0x100D, 0, 4}, {0x100E, 0, 1}, {0x1018, 0, 1},
        {0x1018, 1, 4}, {0x1018, 2, 4}, {0x1018, 3, 4}, {0x1018, 4, 4}, {0x1018, 5, 4},
        {0x1018, 6, 8}, {0x1018, 7, 4}, {0x1018, 8, 4}, {0x1018, 9, 2}, {0x1019, 0, 6},
        {0x1200, 0, 1}, {0x1200, 1, 2}, {0x1200, 2, 2}, {0x1200, 3, 1}, {0x1200, 4, 6},
        {0x1400, 0, 1}, {0x1400, 1, 2}, {0x1400, 2, 4}, {0x1400, 3, 1}, {0x1400, 4, 4},
        {0x1400, 5, 4}, {0x1400, 6, 2}, {0x1400, 7, 2}, {0x1400, 8, 2}, {0x1400, 9, 2},
        {0x1400, 10, 2}, {0x1400, 11, 4}, {0x1400, 12, 2}, {0x1800, 0, 1}, {0x1800, 1, 4},
        {0x1C00, 0, 1}, {0x1C00, 1, 2}, {0x1C00, 2, 2}, {0x1C00, 3, 1}, {0xC000, 0, 1},
        {0xC000, 1, 4}, {0x6000, 0, 1}, {0x6000, 1, 2}, {0x6000, 2, 1}, {0x6000, 3, 4},
        {0x6000, 4, 1}, {0x6000, 5, 1}, {0x6100, 0, 1}, {0x6100, 1, 2}, {0x6100, 2, 4},
        {0x6100, 3, 1}, {0x6100, 4, 2}, {0x6100, 5, 1}, {0x6100, 6, 1}, {0x6100, 7, 1}};
    unsigned k;
    OS_CHECK(tb_boot() == OS_SOD_OK);
    for (k = 0u; k < sizeof t / sizeof t[0]; k++) {
        uint8_t n = 0u;
        OS_CHECK(rd(t[k][0], (uint8_t)t[k][1], NULL, &n) == 0u);
        OS_CHECK_EQ_U32(n, t[k][2]);
        OS_CHECK(os_sod_exists(t[k][0], (uint8_t)t[k][1]) == 0u);
        OS_CHECK(os_sod_exists(t[k][0], 0xFFu) == NOSUB);
    }
    OS_CHECK(rd(0x1004u, 15u, NULL, NULL) == NOSUB);
    OS_CHECK(rd(0x1800u, 30u, NULL, NULL) == NOSUB);
    OS_CHECK(rd(0x6100u, 8u, NULL, NULL) == NOSUB);
}

OS_TEST(OST_SOD_04)
{
    uint8_t b[16];
    uint8_t n = (uint8_t)sizeof b;
    OS_CHECK(tb_boot() == OS_SOD_OK);
    OS_CHECK_EQ_U32(tb_s[0].ok, 1u);
    OS_CHECK_EQ_U32(val(0x100Cu, 1u), tb_v[0].guard);
    OS_CHECK_EQ_U32(val(0x100Cu, 2u), tb_v[0].life);
    OS_CHECK_EQ_U32(val(0x100Du, 0u), tb_v[0].reset_ref);
    OS_CHECK_EQ_U32(val(0x100Eu, 0u), tb_v[0].reset_max);
    OS_CHECK_EQ_U32(val(0x1018u, 4u), tb_v[0].serial);
    OS_CHECK_EQ_U32(val(0x1018u, 7u), tb_v[0].stamp);
    OS_CHECK_EQ_U32(val(0x1200u, 1u), tb_v[0].sdn);
    OS_CHECK_EQ_U32(val(0x1200u, 2u), 1u);
    OS_CHECK_EQ_U32(val(0x1200u, 3u), 2u);
    OS_CHECK_EQ_U32(val(0x1400u, 1u), tb_v[0].rx_sadr);
    OS_CHECK_EQ_U32(val(0x1400u, 2u), tb_v[0].sct);
    OS_CHECK_EQ_U32(val(0x1400u, 3u), tb_v[0].m);
    OS_CHECK_EQ_U32(val(0x1400u, 4u), tb_v[0].td);
    OS_CHECK_EQ_U32(val(0x1400u, 5u), tb_v[0].ts);
    OS_CHECK_EQ_U32(val(0x1400u, 6u), tb_v[0].mints);
    OS_CHECK_EQ_U32(val(0x1400u, 7u), tb_v[0].maxts);
    OS_CHECK_EQ_U32(val(0x1400u, 8u), tb_v[0].minsp);
    OS_CHECK_EQ_U32(val(0x1400u, 9u), tb_v[0].maxsp);
    OS_CHECK_EQ_U32(val(0x1400u, 10u), tb_v[0].best);
    OS_CHECK_EQ_U32(val(0x1400u, 11u), tb_v[0].cycle);
    OS_CHECK_EQ_U32(val(0x1400u, 12u), tb_v[0].txno);
    OS_CHECK_EQ_U32(val(0x1C00u, 1u), tb_v[0].tx_sadr);
    OS_CHECK_EQ_U32(val(0x1C00u, 2u), tb_v[0].refresh);
    OS_CHECK_EQ_U32(val(0x1C00u, 3u), tb_v[0].ntres);
    OS_CHECK(os_sod_read(tb_s, 0u, 0x1019u, 0u, b, &n) == 0u && n == 6u);
    OS_CHECK_MEM(b, tb_v[0].udid, 6u);
    n = (uint8_t)sizeof b;
    OS_CHECK(os_sod_read(tb_s, 0u, 0x1200u, 4u, b, &n) == 0u);
    OS_CHECK_MEM(b, tb_v[0].scm_udid, 6u);
    /* the image sits where the format puts it: guard at slot 16 + 22 + (16 CONTROLLER) + 8 */
    OS_CHECK_EQ_U32(os_get_u32(&os_fake_flash_image()[16u + 22u +
                                                      (ROLE == TB_CONTROLLER ? 16u : 0u) + 8u]),
                    tb_v[0].guard);
}

OS_TEST(OST_SOD_05)
{
    static const uint8_t nine[9] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    uint8_t z[4] = {0u, 0u, 0u, 0u};
    uint8_t all[512];
    uint8_t rnd[300];
    uint32_t x = 0x9E3779B9u;
    uint32_t c;
    unsigned k;
    for (k = 0u; k < 512u; k++) {
        all[k] = (uint8_t)(k & 0xFFu);
    }
    OS_CHECK_EQ_U32(os_crc32(0u, nine, 9u), 0xC052A8C8u);
    OS_CHECK_EQ_U32(os_crc32(0u, z, 4u), 0u);
    OS_CHECK_EQ_U32(os_crc32(0u, all, 512u), 0x4D7E2031u);
    for (k = 0u; k < sizeof rnd; k++) {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        rnd[k] = (uint8_t)x;
        OS_CHECK_EQ_U32(os_crc32(0u, rnd, (uint16_t)k), os_crc_ref(0x1EDC6F41u, 32u, 0u, rnd,
                                                                    (uint16_t)k));
    }
    c = 0u;
    for (k = 0u; k < 256u; k += 64u) {
        c = os_crc32(c, &all[k], 64u);
    }
    OS_CHECK_EQ_U32(c, os_crc32(0u, all, 256u));
}

OS_TEST(OST_SOD_06)
{
    static const uint16_t len[5] = {511u, 512u, 513u, 1024u, 4096u};
    static const uint8_t nb[5] = {1u, 1u, 2u, 2u, 8u};
    static const uint16_t dom[5] = {8u, 8u, 12u, 12u, 36u};
    static uint8_t img[4096];
    uint8_t crcs[32];
    unsigned k;
    uint8_t j;
    for (k = 0u; k < sizeof img; k++) {
        img[k] = (uint8_t)(k * 7u);
    }
    for (k = 0u; k < 5u; k++) {
        OS_CHECK_EQ_U32(os_sod_nblk(len[k]), nb[k]);
        OS_CHECK_EQ_U32(4u + 4u * os_sod_nblk(len[k]), dom[k]);
        os_sod_dom_build(img, len[k], crcs);
        for (j = 0u; j < nb[k]; j++) {
            uint16_t at = (uint16_t)(j * 512u);
            uint16_t rest = (uint16_t)(len[k] - at);
            uint16_t n = rest > 512u ? 512u : rest;
            OS_CHECK_EQ_U32(os_get_u32(&crcs[4u * j]), os_crc32(0u, &img[at], n));
        }
    }
    OS_CHECK_EQ_U32(OS_SOD_DOM_LEN, 8u);
    OS_CHECK_EQ_U32(os_sod_slot_len(OS_SOD_ROLE_DEVICE, 1u), 156u);
    OS_CHECK_EQ_U32(os_sod_slot_len(OS_SOD_ROLE_CONTROLLER, 7u), 1084u);
    OS_CHECK(os_sod_slot_len(OS_SOD_ROLE_CONTROLLER, 7u) <= OS_SOD_SLOT_MAX);
}

OS_TEST(OST_SOD_07)
{
    uint8_t *f = os_fake_flash_image();
    uint32_t img0 = 16u + 22u + (ROLE == TB_CONTROLLER ? 16u : 0u) + 8u;
    uint32_t bit;
    OS_CHECK(tb_boot() == OS_SOD_OK);
    for (bit = 0u; bit < 8u * 104u; bit++) {
        f[img0 + bit / 8u] ^= (uint8_t)(1u << (bit % 8u));
        OS_CHECK(os_sod_verify_slot(0u, (os_sod_role_t)ROLE, 1u) != OS_SOD_OK);
        f[img0 + bit / 8u] ^= (uint8_t)(1u << (bit % 8u));
    }
    OS_CHECK(os_sod_verify_slot(0u, (os_sod_role_t)ROLE, 1u) == OS_SOD_OK);
}

OS_TEST(OST_SOD_08)
{
    tb_opts_clear();
    tb_load(0u, 1u);
    tb_v[0].stamp = 0u;
    tb_flash_slot(0u, tb_buf, tb_slot_build(tb_buf, ROLE, N, 1u, tb_v));
    OS_CHECK(os_sod_init(tb_s, N, (os_sod_role_t)ROLE) == OS_SOD_E_FORMAT);
    OS_CHECK_EQ_U32(tb_s[0].ok, 0u);
    /* the timestamp is outside the block CRC: only the slot CRC sees a flipped bit */
    OS_CHECK(tb_boot() == OS_SOD_OK);
    os_fake_flash_flip_bit(16u + 22u + (ROLE == TB_CONTROLLER ? 16u : 0u), 3u);
    OS_CHECK(os_sod_init(tb_s, N, (os_sod_role_t)ROLE) == OS_SOD_E_CRC);
}

OS_TEST(OST_SOD_09)
{
    /* first entry of the Rx mapping, then a Tx mapping entry, then the count byte */
    OS_CHECK(boot_patched(TB_IMG_MAP_RX + 1, 0x11u) == OS_SOD_E_FIXED);
    OS_CHECK(boot_patched(tb_img_tx(ROLE) + 5 + 1 + 4, 0x99u) == OS_SOD_E_FIXED);
    OS_CHECK(boot_patched(TB_IMG_MAP_RX, 6u) == OS_SOD_E_FIXED);
    OS_CHECK(boot_patched(tb_img_tx(ROLE) + 5, 1u) == OS_SOD_E_FIXED);
    OS_CHECK(boot_patched(TB_IMG_SCM_SADR, 2u) == OS_SOD_E_FIXED);
}


/** Field ids for table driven damage of one value. */
enum {
    F_GUARD, F_LIFE, F_SDN, F_RXSADR, F_SCT, F_M, F_MINTS, F_MAXTS, F_MINSP, F_MAXSP, F_CYCLE,
    F_TXNO, F_TXSADR, F_REFRESH, F_NTRES, F_SEQW, F_CONF, F_INSTALL, F_DEVICE, F_UDID0, F_SCMUDID,
    F_SCMEQ, F_IDRSV
};

/** Set one field of instance 0 of the fixture. Args: field id, value. */
static void apply(uint8_t f, uint32_t v)
{
    tb_inst_t *t = &tb_v[0];
    uint8_t k;
    switch (f) {
    case F_GUARD: t->guard = v; break;
    case F_LIFE: t->life = (uint8_t)v; break;
    case F_SDN: t->sdn = (uint16_t)v; break;
    case F_RXSADR: t->rx_sadr = (uint16_t)v; break;
    case F_SCT: t->sct = v; break;
    case F_M: t->m = (uint8_t)v; break;
    case F_MINTS: t->mints = (uint16_t)v; break;
    case F_MAXTS: t->maxts = (uint16_t)v; break;
    case F_MINSP: t->minsp = (uint16_t)v; break;
    case F_MAXSP: t->maxsp = (uint16_t)v; break;
    case F_CYCLE: t->cycle = v; break;
    case F_TXNO: t->txno = (uint16_t)v; break;
    case F_TXSADR: t->tx_sadr = (uint16_t)v; break;
    case F_REFRESH: t->refresh = (uint16_t)v; break;
    case F_NTRES: t->ntres = (uint8_t)v; break;
    case F_SEQW: t->seq_w = (uint8_t)v; break;
    case F_CONF: t->confirm = (uint8_t)v; break;
    case F_INSTALL: t->install = v; break;
    case F_DEVICE: t->device = (uint16_t)v; break;
    case F_IDRSV: t->id_rsv = (uint8_t)v; break;
    case F_UDID0:
        for (k = 0u; k < 6u; k++) {
            t->udid[k] = 0u;
        }
        break;
    case F_SCMUDID:
        for (k = 0u; k < 6u; k++) {
            t->scm_udid[k] = 0u;
        }
        break;
    default:
        for (k = 0u; k < 6u; k++) {
            t->scm_udid[k] = t->udid[k];
        }
        break;
    }
}

/** Boot with one value of instance 0 changed. Returns: init result. */
static os_sod_res_t boot_with(uint8_t f, uint32_t v)
{
    tb_opts_clear();
    tb_load(0u, 1u);
    apply(f, v);
    tb_flash_slot(0u, tb_buf, tb_slot_build(tb_buf, ROLE, N, 1u, tb_v));
    return os_sod_init(tb_s, N, (os_sod_role_t)ROLE);
}

typedef struct {
    uint8_t f;
    uint32_t v;
    os_sod_res_t want;
} dmg_t;

OS_TEST(OST_SOD_10)
{
    static const dmg_t t[] = {
        {F_GUARD, 0u, OS_SOD_E_RANGE}, {F_GUARD, 3579140u, OS_SOD_E_RANGE},
        {F_GUARD, 3579139u, OS_SOD_OK}, {F_LIFE, 0u, OS_SOD_E_RANGE},
        {F_SDN, 0u, OS_SOD_E_RANGE}, {F_SDN, 1024u, OS_SOD_E_RANGE}, {F_SDN, 1023u, OS_SOD_OK},
        {F_RXSADR, 0u, OS_SOD_E_RANGE}, {F_RXSADR, 1024u, OS_SOD_E_RANGE},
        {F_SCT, 0u, OS_SOD_E_RANGE}, {F_M, 0u, OS_SOD_E_RANGE}, {F_M, 64u, OS_SOD_E_RANGE},
        {F_M, 63u, OS_SOD_OK}, {F_MINTS, 0u, OS_SOD_E_RANGE}, {F_MAXTS, 0u, OS_SOD_E_RANGE},
        {F_MINSP, 0u, OS_SOD_E_RANGE}, {F_MAXSP, 0u, OS_SOD_E_RANGE}, {F_CYCLE, 0u, OS_SOD_E_RANGE},
        {F_TXNO, 0u, OS_SOD_E_RANGE}, {F_TXNO, 1024u, OS_SOD_E_RANGE},
        {F_TXSADR, 0u, OS_SOD_E_RANGE}, {F_TXSADR, 1024u, OS_SOD_E_RANGE},
        {F_REFRESH, 0u, OS_SOD_E_RANGE}, {F_REFRESH, 32768u, OS_SOD_E_RANGE},
        {F_REFRESH, 32767u, OS_SOD_OK}, {F_NTRES, 0u, OS_SOD_E_RANGE},
        {F_NTRES, 255u, OS_SOD_OK}, {F_SEQW, 0u, OS_SOD_E_RANGE}, {F_SEQW, 65u, OS_SOD_E_RANGE},
        {F_CONF, 0u, OS_SOD_E_RANGE}, {F_CONF, 9u, OS_SOD_E_RANGE}};
    unsigned k;
    for (k = 0u; k < sizeof t / sizeof t[0]; k++) {
        os_sod_res_t r = boot_with(t[k].f, t[k].v);
        OS_CHECK_EQ_U32(r, t[k].want);
        OS_CHECK_EQ_U32(tb_s[0].ok, r == OS_SOD_OK ? 1u : 0u);
    }
    /* time base 0, 1, 3 refused (fixed field) */
    OS_CHECK(boot_patched(TB_IMG_BASE, 0u) == OS_SOD_E_FIXED);
    OS_CHECK(boot_patched(TB_IMG_BASE, 1u) == OS_SOD_E_FIXED);
    OS_CHECK(boot_patched(TB_IMG_BASE, 3u) == OS_SOD_E_FIXED);
}

OS_TEST(OST_SOD_11)
{
    OS_CHECK(boot_with(F_RXSADR, 0u) == OS_SOD_E_RANGE); /* SADR 0 is refused */
    tb_opts_clear();
    tb_load(0u, 1u);
    OS_CHECK(boot_with(F_RXSADR, tb_v[0].tx_sadr) == OS_SOD_E_CROSS); /* own = producer */
    OS_CHECK(boot_with(F_RXSADR, 1u) == OS_SOD_E_CROSS);              /* the SCM address */
    OS_CHECK(boot_with(F_TXSADR, 1u) == OS_SOD_E_CROSS);
    OS_CHECK(boot_with(F_TXNO, 2u) == OS_SOD_E_CROSS);                /* Rx n names Tx n */
    OS_CHECK(boot_with(F_UDID0, 0u) == OS_SOD_E_CROSS);
    OS_CHECK(boot_with(F_SCMUDID, 0u) == OS_SOD_E_CROSS);
    OS_CHECK(boot_with(F_SCMEQ, 0u) == OS_SOD_E_CROSS);
    OS_CHECK(boot_with(F_INSTALL, 0u) == OS_SOD_E_CROSS);
    OS_CHECK(boot_with(F_DEVICE, 0u) == OS_SOD_E_CROSS);
    OS_CHECK(boot_with(F_IDRSV, 1u) == OS_SOD_E_FORMAT);
    OS_CHECK(boot_with(F_MINTS, 4000u) == OS_SOD_E_CROSS); /* min above max */
    OS_CHECK(boot_with(F_MINSP, 4000u) == OS_SOD_E_CROSS);
}

/** Verify a CONTROLLER-role slot of n instances with a change; works in both variants. */
static os_sod_res_t controller_slot(uint8_t n, uint8_t k, uint8_t what)
{
    uint8_t i;
    tb_opts_clear();
    os_fake_reset();
    for (i = 0u; i < n; i++) {
        tb_inst_default(&tb_v[i], i, TB_CONTROLLER);
    }
    if (what == 1u) {
        tb_v[k].tx_sadr = tb_v[0].tx_sadr; /* two instances, one SADR */
    } else if (what == 2u) {
        tb_v[k].rx_sadr = tb_v[0].tx_sadr;
        tb_v[k].r_sadr = tb_v[0].tx_sadr;
    } else if (what == 3u) {
        for (i = 0u; i < 6u; i++) {
            tb_v[k].udid[i] = tb_v[0].udid[i]; /* two instances, one UDID */
        }
    } else if (what == 4u) {
        tb_v[k].r_sadr = 77u; /* remote record names another producer */
    } else if (what == 5u) {
        tb_v[k].r_tx2 = 1u;
    } else if (what == 6u) {
        tb_v[k].r_tx2no = 1u;
    } else if (what == 7u) {
        for (i = 0u; i < 6u; i++) {
            tb_v[k].r_udid[i] = 0u;
        }
    } else if (what == 8u) {
        for (i = 0u; i < 6u; i++) {
            tb_v[k].r_udid[i] = tb_v[k].udid[i];
        }
    }
    tb_flash_slot(0u, tb_buf, tb_slot_build(tb_buf, TB_CONTROLLER, n, 1u, tb_v));
    return os_sod_verify_slot(0u, OS_SOD_ROLE_CONTROLLER, n);
}

OS_TEST(OST_SOD_11B)
{
    uint8_t w;
    OS_CHECK(controller_slot(7u, 0u, 0u) == OS_SOD_OK);
    OS_CHECK(controller_slot(1u, 0u, 0u) == OS_SOD_OK);
    for (w = 1u; w <= 3u; w++) {
        OS_CHECK(controller_slot(3u, 2u, w) == OS_SOD_E_CROSS);
    }
    for (w = 4u; w <= 8u; w++) {
        OS_CHECK(controller_slot(2u, 0u, w) == OS_SOD_E_CROSS);
    }
    OS_CHECK(os_sod_verify_slot(0u, OS_SOD_ROLE_CONTROLLER, 8u) == OS_SOD_E_FORMAT);
}

