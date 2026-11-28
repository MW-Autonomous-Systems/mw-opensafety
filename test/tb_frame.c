/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * tb_frame.c: independent frame builder for the codec tests. See tb_frame.h.
 * Written from the spec figure (Fig. 10 and 11, Tab. 5) and App. 1, not from os_frame.c.
 */
#include "tb_frame.h"

#include <string.h>

#define POLY8 0x12Fu
#define POLY16 0x1755Bu
#define GOLD_SDN 5u

static const os_frame_ctx_t ctx = {{0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5}, GOLD_SDN};
static const uint8_t payload[16] = {0x10, 0x20, 0x30, 0x40, 0x50, 0x60, 0x70, 0x80,
                                    0x90, 0xA0, 0xB0, 0xC0, 0xD0, 0xE0, 0xF0, 0x01};

const os_frame_ctx_t *tb_ctx(void) { return &ctx; }
const uint8_t *tb_payload(void) { return payload; }

uint32_t tb_crc(const uint8_t *p, uint16_t n, uint32_t poly, uint8_t width)
{
    uint32_t mask = (width == 8u) ? 0xFFu : 0xFFFFu;
    uint32_t top = (width == 8u) ? 0x80u : 0x8000u;
    uint32_t crc = 0u;
    uint16_t i;
    int bit;
    for (i = 0u; i < n; i++) {
        crc ^= (uint32_t)p[i] << (width - 8u);
        for (bit = 0; bit < 8; bit++) {
            crc = (crc & top) != 0u ? ((crc << 1) ^ poly) & mask : (crc << 1) & mask;
        }
    }
    return crc;
}

uint8_t tb_coded(uint8_t id6)
{
    return (uint8_t)((id6 >= 0x30u && id6 <= 0x35u) || id6 == 0x38u || id6 == 0x39u);
}

/** Append the CRC of p[0..len-1] at p[len]; width by n (CRC-8 up to 8 bytes). Returns: bytes. */
static uint16_t put_crc(uint8_t *p, uint16_t len, uint8_t n)
{
    if (n <= 8u) {
        p[len] = (uint8_t)tb_crc(p, len, POLY8, 8u);
        return 1u;
    }
    {
        uint32_t c = tb_crc(p, len, POLY16, 16u);
        if (os_frame_test_sw_crc16_be) {
            p[len] = (uint8_t)(c >> 8);
            p[len + 1u] = (uint8_t)c;
        } else {
            p[len] = (uint8_t)c;
            p[len + 1u] = (uint8_t)(c >> 8);
        }
    }
    return 2u;
}

uint16_t tb_build(const tb_t *t, uint8_t *out)
{
    uint8_t n = t->n;
    const uint8_t *db2 = t->db2 != NULL ? t->db2 : t->db;
    uint8_t id2 = t->id6_2 != 0u ? t->id6_2 : t->id6;
    uint16_t c1;
    uint16_t s2;
    uint16_t ax = (uint16_t)(((t->adr ^ t->sdn) ^ t->sf2_adr_xor) & 0x3FFu);
    uint8_t *p;
    uint8_t k;
    out[0] = (uint8_t)t->adr;
    out[1] = (uint8_t)((t->id6 << 2) | ((t->adr >> 8) & 3u));
    out[2] = n;
    out[3] = (uint8_t)t->ct;
    if (n > 0u) {
        memcpy(&out[4], t->db, n);
    }
    c1 = put_crc(out, (uint16_t)(4u + n), n);
    s2 = (uint16_t)(4u + n + c1);
    p = &out[s2];
    p[0] = (uint8_t)ax;
    p[1] = (uint8_t)((id2 << 2) | ((ax >> 8) & 3u));
    p[2] = (uint8_t)(t->ct >> 8);
    p[3] = (uint8_t)t->tadr;
    p[4] = (uint8_t)((t->tr << 2) | ((t->tadr >> 8) & 3u));
    if (n > 0u) {
        memcpy(&p[5], db2, n);
    }
    /* Reason: bytes coded: 6 by default (the sixth is DB0 or, for n = 0, the CRC byte); with
     * udid_before_crc the CRC covers the coded bytes and only min(6, 5 + n) are coded. */
    k = (uint8_t)(os_frame_test_sw_udid_before_crc ? (5u + n < 6u ? 5u + n : 6u) : 6u);
    if (tb_coded(t->id6) != 0u && os_frame_test_sw_udid_before_crc) {
        uint8_t i;
        for (i = 0u; i < k; i++) {
            p[i] ^= t->udid[i];
        }
    }
    {
        uint16_t c2 = put_crc(p, (uint16_t)(5u + n), n);
        if (tb_coded(t->id6) != 0u && !os_frame_test_sw_udid_before_crc) {
            uint8_t i;
            for (i = 0u; i < k; i++) {
                p[i] ^= t->udid[i];
            }
        }
        return (uint16_t)(s2 + 5u + n + c2);
    }
}

uint16_t tb_hex(const char *hex, uint8_t *out)
{
    uint16_t n = 0u;
    while (hex[0] != '\0' && hex[1] != '\0') {
        uint8_t v = 0u;
        int k;
        for (k = 0; k < 2; k++) {
            char ch = hex[k];
            uint8_t d = (ch >= 'a') ? (uint8_t)(ch - 'a' + 10) : (uint8_t)(ch - '0');
            v = (uint8_t)((v << 4) | d);
        }
        out[n++] = v;
        hex += 2;
    }
    return n;
}

void tb_default(tb_t *t, uint8_t n, const uint8_t *db)
{
    memset(t, 0, sizeof *t);
    t->adr = 0x123u;
    t->sdn = GOLD_SDN;
    t->id6 = 0x30u;
    t->ct = 0xBEEFu;
    t->n = n;
    t->db = db;
    t->udid = ctx.scm_udid;
}

uint32_t tb_stat_sum(void)
{
    uint32_t sum = 0u;
    uint8_t i;
    for (i = 0u; i < OS_STAT_COUNT; i++) {
        sum += os_stat_get(i);
    }
    return sum;
}
