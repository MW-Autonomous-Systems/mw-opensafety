/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * tb_sod.c: see tb_sod.h. Slot layout written here with literal numbers on purpose.
 * Header 16 B; per instance: identity 22 B, remote 16 B (CONTROLLER), domain 8 B, image 104 B,
 * padded to 4 B; then the slot CRC-32 (init 0, poly 0x11EDC6F41, MSB first).
 */
#include "tb_sod.h"

#include "os_port_hw_fake.h"

#define CRC32_POLY 0x1EDC6F41u /* 0x11EDC6F41 without the top bit */

os_sod_t tb_s[OS_SOD_INST];
tb_inst_t tb_v[OS_SCM_REMOTE_MAX];
uint8_t tb_buf[TB_SLOT_MAX];
tb_opts_t tb_opts;

/* Weak double: the real one lives in os_snmt.c. Records the call in the struct. */
__attribute__((weak)) void os_snmt_sn_force_preop(os_sn_t *sn, uint8_t group, uint8_t code)
{
    sn->state = (uint8_t)OS_SN_PREOP;
    sn->fail_group = group;
    sn->fail_code = code;
}

void tb_opts_clear(void)
{
    uint8_t *b = (uint8_t *)&tb_opts;
    unsigned k;
    for (k = 0u; k < sizeof tb_opts; k++) {
        b[k] = 0u;
    }
    tb_opts.img_off = -1;
    tb_opts.post_img_off = -1;
    tb_opts.n_set = -1;
}

static uint32_t crc32(const uint8_t *p, uint16_t n)
{
    return os_crc_ref(CRC32_POLY, 32u, 0u, p, n);
}

static void p16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)(v >> 8);
}

static void p32(uint8_t *p, uint32_t v)
{
    p16(p, (uint16_t)(v & 0xFFFFu));
    p16(p + 2, (uint16_t)(v >> 16));
}

void tb_inst_default(tb_inst_t *v, uint8_t k, uint8_t role)
{
    uint8_t j;
    for (j = 0u; j < 6u; j++) {
        v->udid[j] = (uint8_t)(0xA0u + role * 8u + j);
        v->scm_udid[j] = (uint8_t)(0x5Cu + j);
        v->r_udid[j] = (uint8_t)(0xC0u + j);
    }
    v->udid[5] = k;
    v->r_udid[5] = k;
    v->serial = 0x01020304u + k;
    v->install = 0xA1B2C3D4u;
    v->device = (uint16_t)(0x0102u + k);
    v->reset_ref = 5000u;
    v->reset_max = 255u;
    v->guard = 2000u;
    v->life = 6u;
    v->sdn = 7u;
    v->sct = 10000u;
    v->m = 2u;
    v->td = 0u;
    v->ts = 2100u; /* spdo.ts_ct default: rule 7 needs 2,015 */
    v->mints = 1u;
    v->maxts = 3225u;
    v->minsp = 1u;
    v->maxsp = 3225u;
    v->best = 0u;
    v->cycle = 20000u;
    v->txno = 1u;
    v->refresh = 1000u;
    v->ntres = 3u;
    v->seq_w = 16u;
    v->confirm = 2u;
    v->stamp = 0x5F000000u;
    v->tx_sadr = (uint16_t)((role == TB_DEVICE ? 200u : 100u) + k);
    v->rx_sadr = (uint16_t)((role == TB_DEVICE ? 100u : 200u) + k);
    v->r_sadr = (uint16_t)(200u + k);
    v->r_tx2 = 0u;
    v->r_tx2no = 0u;
    v->r_ts = 0x5F000001u;
    v->id_rsv = 0u;
}

uint16_t tb_img_tx(uint8_t role) { return role == TB_DEVICE ? 68u : 76u; }

static void put_map(uint8_t *p, const uint32_t *e, uint8_t n)
{
    uint8_t k;
    p[0] = n;
    for (k = 0u; k < n; k++) {
        p32(p + 1 + 4 * k, e[k]);
    }
}

static void build_image(uint8_t *img, uint8_t role, const tb_inst_t *v)
{
    static const uint32_t cmd[5] = {0x60000110u, 0x60000208u, 0x60000320u, 0x60000408u,
                                    0x60000508u};
    static const uint32_t sts[7] = {0x61000110u, 0x61000220u, 0x61000308u, 0x61000410u,
                                   0x61000508u, 0x61000608u, 0x61000708u};
    uint8_t *r = img + 16;
    uint8_t *t = img + tb_img_tx(role);
    uint8_t k;
    p32(img + 0, v->guard);
    img[4] = v->life;
    p16(img + 5, v->sdn);
    p16(img + 7, 1u);
    img[9] = 2u;
    for (k = 0u; k < 6u; k++) {
        img[10 + k] = v->scm_udid[k];
    }
    p16(r + 0, v->rx_sadr);
    p32(r + 2, v->sct);
    r[6] = v->m;
    p32(r + 7, v->td);
    p32(r + 11, v->ts);
    p16(r + 15, v->mints);
    p16(r + 17, v->maxts);
    p16(r + 19, v->minsp);
    p16(r + 21, v->maxsp);
    p16(r + 23, v->best);
    p32(r + 25, v->cycle);
    p16(r + 29, v->txno);
    if (role == TB_DEVICE) {
        put_map(img + 47, cmd, 5u);
        put_map(img + 73, sts, 7u);
    } else {
        put_map(img + 47, sts, 7u);
        put_map(img + 81, cmd, 5u);
    }
    p16(t + 0, v->tx_sadr);
    p16(t + 2, v->refresh);
    t[4] = v->ntres;
    img[102] = v->seq_w;
    img[103] = v->confirm;
}

static uint16_t build_inst(uint8_t *o, uint8_t role, const tb_inst_t *v)
{
    uint8_t *p = o;
    uint8_t k;
    for (k = 0u; k < 6u; k++) {
        p[k] = v->udid[k];
    }
    p32(p + 6, v->serial);
    p32(p + 10, v->install);
    p16(p + 14, v->device);
    p32(p + 16, v->reset_ref);
    p[20] = v->reset_max;
    p[21] = v->id_rsv;
    p += 22;
    if (role == TB_CONTROLLER) {
        for (k = 0u; k < 6u; k++) {
            p[k] = v->r_udid[k];
        }
        p16(p + 6, v->r_sadr);
        p16(p + 8, v->r_tx2);
        p16(p + 10, v->r_tx2no);
        p32(p + 12, v->r_ts);
        p += 16;
    }
    {
        uint8_t *dom = p;
        uint8_t *img = p + 8;
        build_image(img, role, v);
        if (tb_opts.img_off >= 0) {
            img[tb_opts.img_off] = tb_opts.img_val;
        }
        p32(dom, v->stamp);
        p32(dom + 4, crc32(img, 104u));
        if (tb_opts.post_img_off >= 0) {
            img[tb_opts.post_img_off] = tb_opts.post_img_val;
        }
        p = img + 104;
    }
    while (((unsigned)(p - o) & 3u) != 0u) {
        *p++ = 0u;
    }
    return (uint16_t)(p - o);
}

uint16_t tb_slot_build(uint8_t *out, uint8_t role, uint8_t n, uint32_t gen, const tb_inst_t *v)
{
    uint16_t at = 16u;
    uint8_t k;
    uint32_t crc;
    for (k = 0u; k < n; k++) {
        at = (uint16_t)(at + build_inst(out + at, role, &v[k]));
    }
    p32(out + 0, 0x4D575344u ^ (tb_opts.bad_magic ? 1u : 0u));
    out[4] = (uint8_t)(1u + tb_opts.bad_format);
    out[5] = (uint8_t)(role + tb_opts.bad_role);
    out[6] = tb_opts.n_set >= 0 ? (uint8_t)tb_opts.n_set : (uint8_t)(n + tb_opts.bad_n);
    out[7] = tb_opts.bad_rsv;
    p32(out + 8, gen);
    p16(out + 12, (uint16_t)(at + 4u + tb_opts.len_add));
    p16(out + 14, tb_opts.bad_rsv2);
    crc = crc32(out, at) ^ tb_opts.bad_slot_crc;
    p32(out + at, crc);
    return (uint16_t)(at + 4u);
}

void tb_flash_slot(uint8_t slot, const uint8_t *b, uint16_t len)
{
    uint8_t *f = os_fake_flash_image();
    uint16_t k;
    for (k = 0u; k < len; k++) {
        f[(uint32_t)slot * OS_FAKE_FLASH_SLOT_BYTES + k] = b[k];
    }
}

void tb_load(uint8_t slot, uint32_t gen)
{
    uint8_t k;
    uint8_t role = (uint8_t)(OS_SNMT_WITH_SCM != 0u ? TB_CONTROLLER : TB_DEVICE);
    uint16_t len;
    os_fake_reset();
    for (k = 0u; k < OS_SOD_INST; k++) {
        tb_inst_default(&tb_v[k], k, role);
    }
    len = tb_slot_build(tb_buf, role, (uint8_t)OS_SOD_INST, gen, tb_v);
    tb_flash_slot(slot, tb_buf, len);
}

os_sod_res_t tb_boot(void)
{
    tb_opts_clear();
    tb_load(0u, 1u);
    return os_sod_init(tb_s, (uint8_t)OS_SOD_INST,
                       OS_SNMT_WITH_SCM != 0u ? OS_SOD_ROLE_CONTROLLER : OS_SOD_ROLE_DEVICE);
}
