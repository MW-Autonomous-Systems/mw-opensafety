/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_sod_img.c: slot layout, flash access, slot scan and the validity checks of the commissioned
 * parameter image.
 *
 * The image is never copied to a staging buffer in RAM for good: an instance is read into a
 * stack view for one check or one object read and dropped (about 160 B "read in place").
 */
#include "os_sod_priv.h"

/** One range row of the variable image fields. */
typedef struct {
    uint16_t off;  /* offset in the image, relative to the group base */
    uint8_t w;     /* width in bytes: 1, 2 or 4 */
    uint8_t grp;   /* 0 absolute, 1 relative to the Tx communication record (role dependent) */
    uint32_t lo, hi;
} os_sod_rng_t;

#define GRP_ABS 0u
#define GRP_TX 1u
#define RANGE_ROWS 17u

/* Spec ranges of 5.6.4.12, 5.6.4.15 and 5.6.4.17, tightened here (SADR 0 refused). */
static const os_sod_rng_t rng[RANGE_ROWS] = {
    {OS_IMG_GUARD, 4u, GRP_ABS, 1u, OS_SOD_U32_MAX},
    {OS_IMG_LIFE, 1u, GRP_ABS, 1u, 255u},
    {OS_IMG_SDN, 2u, GRP_ABS, 1u, OS_SOD_SADR_MAX},
    {OS_IMG_RX + OS_RX_SADR, 2u, GRP_ABS, 1u, OS_SOD_SADR_MAX},
    {OS_IMG_RX + OS_RX_SCT, 4u, GRP_ABS, 1u, OS_SOD_U32_MAX},
    {OS_IMG_RX + OS_RX_M, 1u, GRP_ABS, 1u, OS_SOD_M_MAX},
    {OS_IMG_RX + OS_RX_MINTS, 2u, GRP_ABS, 1u, OS_SOD_U16_MAX},
    {OS_IMG_RX + OS_RX_MAXTS, 2u, GRP_ABS, 1u, OS_SOD_U16_MAX},
    {OS_IMG_RX + OS_RX_MINSP, 2u, GRP_ABS, 1u, OS_SOD_U16_MAX},
    {OS_IMG_RX + OS_RX_MAXSP, 2u, GRP_ABS, 1u, OS_SOD_U16_MAX},
    {OS_IMG_RX + OS_RX_CYCLE, 4u, GRP_ABS, 1u, OS_SOD_U32_MAX},
    {OS_IMG_RX + OS_RX_TXNO, 2u, GRP_ABS, 1u, OS_SOD_SADR_MAX},
    {OS_TX_SADR, 2u, GRP_TX, 1u, OS_SOD_SADR_MAX},
    {OS_TX_REFRESH, 2u, GRP_TX, 1u, OS_SOD_REFRESH_MAX},
    {OS_TX_NTRES, 1u, GRP_TX, 1u, OS_SOD_NTRES_MAX},
    {OS_IMG_SEQ_W, 1u, GRP_ABS, 1u, OS_SOD_SEQ_W_MAX},
    {OS_IMG_CONFIRM, 1u, GRP_ABS, 1u, OS_SOD_CONFIRM_MAX},
};
/* TimeDelayTReq, TimeDelaySync and BestCaseTResDelay take any value of their type (5.6.4.15). */

/* Reference mapping entries (entry = index << 16 | sub << 8 | length in bits). */
static const uint32_t ref_cmd[OS_MAP_CMD_N] = {0x60000110ul, 0x60000208ul, 0x60000320ul,
                                             0x60000408ul, 0x60000508ul};
static const uint32_t ref_sts[OS_MAP_STS_N] = {0x61000110ul, 0x61000220ul, 0x61000308ul,
                                             0x61000410ul, 0x61000508ul, 0x61000608ul,
                                             0x61000708ul};

uint32_t os_sod_slot_off(uint8_t slot) { return (uint32_t)slot * OS_SOD_SLOT_STRIDE; }

uint16_t os_sod_inst_stride(os_sod_role_t role)
{
    uint16_t len = (uint16_t)(OS_SOD_ID_LEN + OS_SOD_DOM_LEN + OS_SOD_IMG_LEN);
    if (role == OS_SOD_ROLE_CONTROLLER) {
        len = (uint16_t)(len + OS_SOD_REM_LEN);
    }
    return (uint16_t)((len + OS_SOD_WORD - 1u) & ~(OS_SOD_WORD - 1u));
}

uint16_t os_sod_slot_len(os_sod_role_t role, uint8_t n)
{
    return (uint16_t)(OS_SOD_HDR_LEN + (uint16_t)n * os_sod_inst_stride(role) + OS_SOD_WORD);
}

/**
 * Mapping entries of the Rx mapping 1800h for a role: DEVICE receives CMD, CONTROLLER receives STS.
 */
static uint16_t rx_entries(os_sod_role_t role)
{
    return role == OS_SOD_ROLE_DEVICE ? OS_MAP_CMD_N : OS_MAP_STS_N;
}

uint16_t os_sod_img_tx(os_sod_role_t role)
{
    return (uint16_t)(OS_IMG_MAP_RX + 1u + OS_MAP_ENT * rx_entries(role));
}

uint16_t os_sod_img_txmap(os_sod_role_t role)
{
    return (uint16_t)(os_sod_img_tx(role) + OS_TX_LEN);
}

OS_STATIC_ASSERT(OS_IMG_MAP_RX + 2u + OS_MAP_ENT * (OS_MAP_CMD_N + OS_MAP_STS_N) + OS_TX_LEN +
                         2u ==
                     OS_SOD_IMG_LEN,
                 "image length equals the sum of its parts");
OS_STATIC_ASSERT(OS_SOD_SLOT_MAX <= OS_SOD_SLOT_STRIDE, "a slot fits its flash stride");

os_sod_res_t os_sod_flash_rd(uint32_t off, uint8_t *p, uint16_t n)
{
    return os_hw_flash_read(off, p, n) == OS_FLASH_OK ? OS_SOD_OK : OS_SOD_E_FLASH;
}

os_sod_res_t os_sod_flash_crc(uint32_t off, uint16_t n, uint32_t *crc)
{
    uint8_t buf[OS_SOD_RD_CHUNK];
    uint16_t done = 0u;
    while (done < n) {
        uint16_t k = (uint16_t)(n - done);
        os_sod_res_t r;
        if (k > OS_SOD_RD_CHUNK) {
            k = OS_SOD_RD_CHUNK;
        }
        r = os_sod_flash_rd(off + done, buf, k);
        if (r != OS_SOD_OK) {
            return r;
        }
        *crc = os_crc32(*crc, buf, k);
        done = (uint16_t)(done + k);
    }
    return OS_SOD_OK;
}

os_sod_res_t os_sod_slot_crc(uint8_t slot, uint16_t total, uint32_t *crc)
{
    *crc = 0u;
    return os_sod_flash_crc(os_sod_slot_off(slot), (uint16_t)(total - OS_SOD_WORD), crc);
}

/** Returns 1 if all n bytes at p are erased flash (0xFF). Args: p, n. */
static uint8_t is_blank(const uint8_t *p, uint8_t n)
{
    uint8_t k;
    for (k = 0u; k < n; k++) {
        if (p[k] != 0xFFu) {
            return 0u;
        }
    }
    return 1u;
}

/** Header and commit word of one slot. Args: k slot, sc. Returns: OK or E_FLASH. */
static os_sod_res_t scan_one(uint8_t k, os_sod_scan_t *sc)
{
    uint8_t h[OS_SOD_HDR_LEN];
    uint8_t w[OS_SOD_WORD];
    uint16_t total;
    uint32_t crc;
    os_sod_res_t r = os_sod_flash_rd(os_sod_slot_off(k), h, OS_SOD_HDR_LEN);
    sc->committed[k] = 0u;
    sc->valid[k] = 0u;
    sc->damaged[k] = 0u;
    if (r != OS_SOD_OK) {
        return r;
    }
    /* Reason (a refused or interrupted write leaves the old block in force):
     * a slot whose header is not blank but that does not end valid is a damaged or interrupted
     * write; start-up ignores it, counts it (os_sod_slot_event) and the next commissioning
     * write reuses it. The result of the final check below clears the flag for a valid slot. */
    sc->damaged[k] = (uint8_t)(is_blank(h, OS_SOD_HDR_LEN) == 0u);
    total = os_get_u16(&h[OS_SOD_H_TOTAL]);
    sc->total[k] = total;
    sc->gen[k] = os_get_u32(&h[OS_SOD_H_GEN]);
    /* Reason: a slot with a wrong header or an odd length is never trusted, whatever its tail. */
    if (os_get_u32(&h[OS_SOD_H_MAGIC]) != OS_SOD_MAGIC || h[OS_SOD_H_FORMAT] != OS_SOD_FORMAT ||
        total > OS_SOD_SLOT_MAX || (total & (OS_SOD_WORD - 1u)) != 0u ||
        total < os_sod_slot_len(OS_SOD_ROLE_DEVICE, 1u)) {
        return OS_SOD_OK;
    }
    r = os_sod_flash_rd(os_sod_slot_off(k) + total - OS_SOD_WORD, w, OS_SOD_WORD);
    if (r != OS_SOD_OK) {
        return r;
    }
    if (os_get_u32(w) == OS_SOD_ERASED_WORD) {
        return OS_SOD_OK; /* never committed: an interrupted write leaves no commit word */
    }
    sc->committed[k] = 1u;
    r = os_sod_slot_crc(k, total, &crc);
    sc->valid[k] = (uint8_t)(r == OS_SOD_OK && crc == os_get_u32(w));
    sc->damaged[k] = (uint8_t)(sc->valid[k] == 0u);
    return r;
}

os_sod_res_t os_sod_scan(os_sod_scan_t *sc)
{
    uint8_t k;
    for (k = 0u; k < 2u; k++) {
        os_sod_res_t r = scan_one(k, sc);
        if (r != OS_SOD_OK) {
            return r;
        }
    }
    return OS_SOD_OK;
}

uint8_t os_sod_newest(const os_sod_scan_t *sc, uint8_t *slot)
{
    if (sc->committed[0] == 0u && sc->committed[1] == 0u) {
        return 0u;
    }
    *slot = (sc->committed[1] != 0u && (sc->committed[0] == 0u || sc->gen[1] > sc->gen[0])) ? 1u
                                                                                           : 0u;
    return 1u;
}

uint8_t os_sod_newest_valid(os_sod_scan_t *sc, uint8_t *slot)
{
    sc->committed[0] = sc->valid[0];
    sc->committed[1] = sc->valid[1];
    return os_sod_newest(sc, slot);
}

os_sod_res_t os_sod_view_load(uint8_t slot, os_sod_role_t role, uint8_t i, os_sod_view_t *v)
{
    uint32_t off = os_sod_slot_off(slot) + OS_SOD_HDR_LEN + (uint32_t)i * os_sod_inst_stride(role);
    os_sod_res_t r = os_sod_flash_rd(off, v->id, OS_SOD_ID_LEN);
    off += OS_SOD_ID_LEN;
    if (r == OS_SOD_OK && role == OS_SOD_ROLE_CONTROLLER) {
        r = os_sod_flash_rd(off, v->rem, OS_SOD_REM_LEN);
        off += OS_SOD_REM_LEN;
    }
    if (r == OS_SOD_OK) {
        r = os_sod_flash_rd(off, v->dom, OS_SOD_DOM_LEN);
        off += OS_SOD_DOM_LEN;
    }
    if (r == OS_SOD_OK) {
        r = os_sod_flash_rd(off, v->img, OS_SOD_IMG_LEN);
    }
    return r;
}

/** Little endian value of width w at p. */
static uint32_t getw(const uint8_t *p, uint8_t w)
{
    if (w == 1u) {
        return p[0];
    }
    return w == 2u ? os_get_u16(p) : os_get_u32(p);
}

/** Returns 1 if n bytes at p are all zero. */
static uint8_t is_zero(const uint8_t *p, uint8_t n)
{
    uint8_t k;
    for (k = 0u; k < n; k++) {
        if (p[k] != 0u) {
            return 0u;
        }
    }
    return 1u;
}

/** Returns 1 if n bytes at a and b are equal. */
static uint8_t same(const uint8_t *a, const uint8_t *b, uint8_t n)
{
    uint8_t k;
    for (k = 0u; k < n; k++) {
        if (a[k] != b[k]) {
            return 0u;
        }
    }
    return 1u;
}

uint8_t os_sod_nblk(uint16_t len)
{
    return (uint8_t)((len + OS_SOD_BLOCK_BYTES - 1u) / OS_SOD_BLOCK_BYTES);
}

void os_sod_dom_build(const uint8_t *img, uint16_t len, uint8_t *crcs)
{
    uint8_t k;
    uint8_t nb = os_sod_nblk(len);
    for (k = 0u; k < nb; k++) {
        uint16_t at = (uint16_t)(k * OS_SOD_BLOCK_BYTES);
        uint16_t n = (uint16_t)(len - at);
        if (n > OS_SOD_BLOCK_BYTES) {
            n = OS_SOD_BLOCK_BYTES;
        }
        os_put_u32(&crcs[k * OS_SOD_WORD], os_crc32(0u, &img[at], n));
    }
}

/** Check 1: timestamp, then each block CRC-32 against the domain. */
static os_sod_res_t check_crc(const os_sod_view_t *v)
{
    uint8_t calc[OS_SOD_WORD * OS_SOD_NBLK];
    uint8_t k;
    if (os_get_u32(v->dom) == 0u) {
        return OS_SOD_E_FORMAT;
    }
    os_sod_dom_build(v->img, OS_SOD_IMG_LEN, calc);
    for (k = 0u; k < OS_SOD_WORD * OS_SOD_NBLK; k++) {
        if (calc[k] != v->dom[OS_SOD_WORD + k]) {
            return OS_SOD_E_CRC;
        }
    }
    return OS_SOD_OK;
}

/** Mapping array at p (count byte, then entries) equal to the reference. */
static uint8_t map_ok(const uint8_t *p, const uint32_t *ref, uint8_t n)
{
    uint8_t k;
    if (p[0] != n) {
        return 0u;
    }
    for (k = 0u; k < n; k++) {
        if (os_get_u32(&p[1u + (uint16_t)k * OS_MAP_ENT]) != ref[k]) {
            return 0u;
        }
    }
    return 1u;
}

/** Check 2: the fixed regions equal the reference. */
static os_sod_res_t check_fixed(const os_sod_view_t *v, os_sod_role_t role)
{
    uint8_t a = (role == OS_SOD_ROLE_DEVICE);
    const uint8_t *rxm = &v->img[OS_IMG_MAP_RX];
    const uint8_t *txm = &v->img[os_sod_img_txmap(role)];
    if (os_get_u16(&v->img[OS_IMG_SCM_SADR]) != OS_SNMT_SCM_SADR ||
        v->img[OS_IMG_BASE] != OS_SOD_CT_BASE) {
        return OS_SOD_E_FIXED;
    }
    if (!map_ok(rxm, a ? ref_cmd : ref_sts, a ? OS_MAP_CMD_N : OS_MAP_STS_N) ||
        !map_ok(txm, a ? ref_sts : ref_cmd, a ? OS_MAP_STS_N : OS_MAP_CMD_N)) {
        return OS_SOD_E_FIXED;
    }
    return OS_SOD_OK;
}

/** Check 3: every variable field in range, and the guard time product below 2^31 us. */
static os_sod_res_t check_range(const os_sod_view_t *v, os_sod_role_t role)
{
    uint8_t k;
    uint64_t life_us;
    for (k = 0u; k < RANGE_ROWS; k++) {
        uint16_t at = rng[k].off;
        uint32_t x;
        if (rng[k].grp == GRP_TX) {
            at = (uint16_t)(at + os_sod_img_tx(role));
        }
        x = getw(&v->img[at], rng[k].w);
        if (x < rng[k].lo || x > rng[k].hi) {
            return OS_SOD_E_RANGE;
        }
    }
    /* Reason: os_snmt keeps GuardTime x LifeTimeFactor in 32 bit microseconds (os_snmt 2.5). */
    life_us = (uint64_t)os_get_u32(&v->img[OS_IMG_GUARD]) * v->img[OS_IMG_LIFE] *
              OS_SOD_CT_US_FACTOR;
    return life_us > OS_SOD_GUARD_US_MAX ? OS_SOD_E_RANGE : OS_SOD_OK;
}

/** Check 4: cross checks inside one instance. */
static os_sod_res_t check_cross(const os_sod_view_t *v, os_sod_role_t role)
{
    const uint8_t *rx = &v->img[OS_IMG_RX];
    uint16_t tx = os_get_u16(&v->img[os_sod_img_tx(role) + OS_TX_SADR]);
    uint16_t prod = os_get_u16(&rx[OS_RX_SADR]);
    if (tx == prod || tx == OS_SNMT_SCM_SADR || prod == OS_SNMT_SCM_SADR ||
        os_get_u16(&rx[OS_RX_TXNO]) != OS_SOD_TXNO ||
        os_get_u16(&rx[OS_RX_MINTS]) > os_get_u16(&rx[OS_RX_MAXTS]) ||
        os_get_u16(&rx[OS_RX_MINSP]) > os_get_u16(&rx[OS_RX_MAXSP])) {
        return OS_SOD_E_CROSS;
    }
    if (is_zero(&v->id[OS_SOD_ID_UDID], OS_FRAME_UDID_LEN) ||
        is_zero(&v->img[OS_IMG_SCM_UDID], OS_FRAME_UDID_LEN) ||
        same(&v->id[OS_SOD_ID_UDID], &v->img[OS_IMG_SCM_UDID], OS_FRAME_UDID_LEN) ||
        os_get_u32(&v->id[OS_SOD_ID_INSTALL]) == 0u || os_get_u16(&v->id[OS_SOD_ID_DEVICE]) == 0u) {
        return OS_SOD_E_CROSS;
    }
    if (role == OS_SOD_ROLE_CONTROLLER &&
        (os_get_u16(&v->rem[OS_SOD_REM_SADR]) != prod ||
         os_get_u16(&v->rem[OS_SOD_REM_TX2]) != 0u ||
         os_get_u16(&v->rem[OS_SOD_REM_TX2NO]) != 0u ||
         is_zero(&v->rem[OS_SOD_REM_UDID], OS_FRAME_UDID_LEN) ||
         same(&v->rem[OS_SOD_REM_UDID], &v->id[OS_SOD_ID_UDID], OS_FRAME_UDID_LEN))) {
        return OS_SOD_E_CROSS;
    }
    return OS_SOD_OK;
}

os_sod_res_t os_sod_verify_view(const os_sod_view_t *v, os_sod_role_t role)
{
    os_sod_res_t r;
    if (v->id[OS_SOD_ID_RSV] != 0u) {
        return OS_SOD_E_FORMAT;
    }
    r = check_crc(v);
    if (r == OS_SOD_OK) {
        r = check_fixed(v, role);
    }
    if (r == OS_SOD_OK) {
        r = check_range(v, role);
    }
    if (r == OS_SOD_OK) {
        r = check_cross(v, role);
    }
    return r;
}

/** Cross check of instance i against the earlier ones (CONTROLLER: SADR and UDID all differ). */
static os_sod_res_t check_pairs(const os_sod_view_t *v, os_sod_role_t role, uint16_t sadr[][2],
                                uint8_t udid[][OS_FRAME_UDID_LEN], uint8_t i)
{
    uint8_t j;
    sadr[i][0] = os_get_u16(&v->img[os_sod_img_tx(role) + OS_TX_SADR]);
    sadr[i][1] = os_get_u16(&v->img[OS_IMG_RX + OS_RX_SADR]);
    for (j = 0u; j < OS_FRAME_UDID_LEN; j++) {
        udid[i][j] = v->id[OS_SOD_ID_UDID + j];
    }
    for (j = 0u; j < i; j++) {
        if (sadr[j][0] == sadr[i][0] || sadr[j][0] == sadr[i][1] || sadr[j][1] == sadr[i][0] ||
            sadr[j][1] == sadr[i][1] || same(udid[j], udid[i], OS_FRAME_UDID_LEN)) {
            return OS_SOD_E_CROSS;
        }
    }
    return OS_SOD_OK;
}

os_sod_res_t os_sod_verify_slot(uint8_t slot, os_sod_role_t role, uint8_t n)
{
    os_sod_view_t v;
    uint16_t sadr[OS_SCM_REMOTE_MAX][2];
    uint8_t udid[OS_SCM_REMOTE_MAX][OS_FRAME_UDID_LEN];
    uint8_t i;
    if (n > OS_SCM_REMOTE_MAX) {
        return OS_SOD_E_FORMAT;
    }
    for (i = 0u; i < n; i++) {
        os_sod_res_t r = os_sod_view_load(slot, role, i, &v);
        if (r == OS_SOD_OK) {
            r = os_sod_verify_view(&v, role);
        }
        if (r == OS_SOD_OK) {
            r = check_pairs(&v, role, sadr, udid, i);
        }
        if (r != OS_SOD_OK) {
            return r;
        }
    }
    return OS_SOD_OK;
}

os_sod_res_t os_sod_hdr_check(uint8_t slot, os_sod_role_t role, uint8_t *n, uint32_t *gen,
                              uint16_t *total)
{
    uint8_t h[OS_SOD_HDR_LEN];
    os_sod_res_t r = os_sod_flash_rd(os_sod_slot_off(slot), h, OS_SOD_HDR_LEN);
    if (r != OS_SOD_OK) {
        return r;
    }
    if (os_get_u32(&h[OS_SOD_H_MAGIC]) != OS_SOD_MAGIC || h[OS_SOD_H_FORMAT] != OS_SOD_FORMAT ||
        h[OS_SOD_H_RSV] != 0u || os_get_u16(&h[OS_SOD_H_RSV2]) != 0u) {
        return OS_SOD_E_FORMAT;
    }
    if (h[OS_SOD_H_ROLE] != (uint8_t)role) {
        return OS_SOD_E_VARIANT;
    }
    *n = h[OS_SOD_H_N];
    *gen = os_get_u32(&h[OS_SOD_H_GEN]);
    *total = os_get_u16(&h[OS_SOD_H_TOTAL]);
    if (*n == 0u || *n > OS_SCM_REMOTE_MAX || *total != os_sod_slot_len(role, *n)) {
        return OS_SOD_E_FORMAT;
    }
    return OS_SOD_OK;
}

void os_sod_zero(void *p, uint16_t n)
{
    uint8_t *b = p;
    uint16_t k;
    for (k = 0u; k < n; k++) {
        b[k] = 0u;
    }
}
