/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_frame_dec.c: decode of a safety datagram into a frame
 * with the two separate code paths and the fault seam.
 * Test ids: OST-FRM-06 to 21.
 * Order of checks: length, CRC1, type, address range, CRC2, domain, sub frame compare, then the
 * two-path compare (a difference there is a node fault, never a wire fault).
 */
#include "os_frame_priv.h"

/** Step 3: CRC of SF1. Returns: OS_REJ_NONE or OS_REJ_CRC1. */
static os_rej_t check_sf1_crc(const uint8_t *dg, uint8_t n)
{
    uint8_t o = osf_crc_o(n);
    uint16_t want = osf_crc_of(dg, (uint16_t)(SF1_HDR + n), dg, 0u, o);
    return osf_crc_read(&dg[SF1_HDR + n], o) == want ? OS_REJ_NONE : OS_REJ_CRC1;
}

/**
 * Step 7: CRC of SF2 over the head h (UDID removed) and the rest. Default order: the CRC covers
 * the bytes as sent before UDID coding; with udid_before_crc it covers the coded bytes.
 * Returns: OS_REJ_NONE or OS_REJ_CRC2.
 */
static os_rej_t check_sf2_crc(const uint8_t *dg, uint8_t n, const uint8_t *h)
{
    uint8_t o = osf_crc_o(n);
    const uint8_t *sf2 = &dg[osf_sf2_at(n)];
    uint16_t dl = (uint16_t)(SF2_HDR + n); /* data bytes before the CRC */
    uint16_t hn = dl < HEAD_LEN ? dl : (uint16_t)HEAD_LEN;
    uint16_t want;
    uint16_t got;
    if (SW_UDID_BEFORE_CRC) {
        want = osf_crc_of(sf2, dl, sf2, 0u, o);
        got = osf_crc_read(&sf2[dl], o);
    } else {
        want = osf_crc_of(h, hn, &sf2[hn], (uint16_t)(dl - hn), o);
        /* Reason: for n = 0 the CRC byte is the sixth coded byte, so read it from h. */
        got = (n == 0u) ? h[HEAD_LEN - 1u] : osf_crc_read(&sf2[dl], o);
    }
    return got == want ? OS_REJ_NONE : OS_REJ_CRC2;
}

/** Step 9: id6 and payload of SF2 equal those of SF1, byte for byte. Returns: NONE or COMPARE. */
static os_rej_t compare_sf(const uint8_t *dg, uint8_t n, const uint8_t *h)
{
    const uint8_t *sf2 = &dg[osf_sf2_at(n)];
    uint8_t diff = (uint8_t)((h[1] >> ID_SHIFT) ^ (dg[1] >> ID_SHIFT));
    uint8_t i;
    for (i = 0u; i < n; i++) {
        uint8_t b2 = (i == 0u) ? h[HEAD_LEN - 1u] : sf2[HEAD_LEN - 1u + i];
        diff |= (uint8_t)(b2 ^ dg[SF1_HDR + i]);
    }
    return diff == 0u ? OS_REJ_NONE : OS_REJ_COMPARE;
}

/**
 * Path A: forward traversal; n comes from the LE byte of SF1. Fills a whole frame.
 * It keeps its own head copy (no buffer shared with path B). Args: dg, c, cls, a out.
 */
static void path_a(const uint8_t *dg, const os_frame_ctx_t *c, uint8_t cls, os_frame_t *a)
{
    uint8_t n = dg[2];
    uint8_t h[HEAD_LEN];
    uint8_t i;
    osf_sf2_head(&dg[osf_sf2_at(n)], n, osf_udid_coded(cls), c, h);
    a->adr = osf_addr10(dg[0], dg[1]);
    a->sdn = (uint16_t)((a->adr ^ osf_addr10(h[0], h[1])) & ADDR_MASK);
    a->tadr = osf_addr10(h[3], h[4]);
    a->ct = (uint16_t)((uint16_t)dg[3] | (uint16_t)((uint16_t)h[2] << BYTE_BITS));
    a->id6 = (uint8_t)(dg[1] >> ID_SHIFT);
    a->le = n;
    a->tr = (uint8_t)(h[4] >> TR_SHIFT);
    a->cls = cls;
    for (i = 0u; i < OS_FRAME_PAYLOAD_MAX; i++) {
        a->db[i] = (i < n) ? dg[SF1_HDR + i] : 0u;
    }
}

/**
 * Path B: reverse traversal; n comes from the datagram length, SF2 payload is read
 * from the end. Fills a whole frame with its own head copy. Args: dg, len, c, cls, b out.
 */
static void path_b(const uint8_t *dg, uint16_t len, const os_frame_ctx_t *c, uint8_t cls,
                   os_frame_t *b)
{
    uint16_t fixed = len <= CRC16_LE_MAX ? OS_FRAME_LEN_MIN : FRAME_FIXED_CRC16;
    uint8_t n = (uint8_t)((len - fixed) / 2u);
    const uint8_t *sf2 = &dg[osf_sf2_at(n)];
    uint8_t h[HEAD_LEN];
    uint8_t i;
    osf_sf2_head(sf2, n, osf_udid_coded(cls), c, h);
    for (i = OS_FRAME_PAYLOAD_MAX; i > 0u; i--) {
        uint8_t k = (uint8_t)(i - 1u);
        b->db[k] = (k >= n) ? 0u : ((k == 0u) ? h[HEAD_LEN - 1u] : sf2[HEAD_LEN - 1u + k]);
    }
    b->cls = cls;
    b->le = n;
    b->tr = (uint8_t)(h[4] >> TR_SHIFT);
    b->id6 = (uint8_t)(h[1] >> ID_SHIFT);
    b->ct = (uint16_t)((uint16_t)dg[3] | (uint16_t)((uint16_t)h[2] << BYTE_BITS));
    b->tadr = osf_addr10(h[3], h[4]);
    b->adr = osf_addr10(dg[0], dg[1]);
    b->sdn = (uint16_t)((osf_addr10(h[0], h[1]) ^ b->adr) & ADDR_MASK);
}

/** Copy a frame field by field (no libc). Args: dst, src. */
void osf_frame_copy(os_frame_t *dst, const os_frame_t *src)
{
    uint8_t i;
    dst->adr = src->adr;
    dst->tadr = src->tadr;
    dst->sdn = src->sdn;
    dst->ct = src->ct;
    dst->id6 = src->id6;
    dst->le = src->le;
    dst->tr = src->tr;
    dst->cls = src->cls;
    for (i = 0u; i < OS_FRAME_PAYLOAD_MAX; i++) {
        dst->db[i] = src->db[i];
    }
}

/**
 * Steps 8 to 10: SDN, wire compare of the two sub frames, then the node-fault compare of the
 * two code paths. Args: dg, c, a and b the two path results.
 * Returns: NONE, RANGE, DOMAIN, COMPARE, or INTERNAL (a difference that cannot come from the
 * wire; the caller counts it and latches the fault).
 */
static os_rej_t verify_frame(const uint8_t *dg, const os_frame_ctx_t *c, os_frame_t *a,
                             os_frame_t *b)
{
    uint8_t h[HEAD_LEN];
    osf_sf2_head(&dg[osf_sf2_at(a->le)], a->le, osf_udid_coded(a->cls), c, h);
    if (a->sdn == 0u) {
        return OS_REJ_RANGE;
    }
    if (osf_udid_coded(a->cls) != 0u && a->sdn != c->sdn_expect) {
        return OS_REJ_DOMAIN;
    }
    if (compare_sf(dg, a->le, h) != OS_REJ_NONE) {
        return OS_REJ_COMPARE;
    }
#ifdef OS_HOST_TEST
    if (os_frame_test_hook != NULL) {
        os_frame_test_hook(a, b);
    }
#endif
    return (osf_frame_diff(a, b) != 0u) ? OS_REJ_INTERNAL : OS_REJ_NONE;
}

/**
 * Steps 1 to 10 without counting (shared with the encode self-check, os_frame_enc.c).
 * Args: dg, len, c, a path A frame (also the result), b path B scratch frame.
 * Returns: OS_REJ_NONE with *a filled, or the first failing cause.
 */
os_rej_t osf_decode_core(const uint8_t *dg, uint16_t len, const os_frame_ctx_t *c,
                            os_frame_t *a, os_frame_t *b)
{
    uint8_t n;
    uint8_t cls;
    uint8_t h[HEAD_LEN];
    os_rej_t rej;
    if (len < OS_FRAME_LEN_MIN || len > OS_FRAME_LEN_MAX) {
        return OS_REJ_LENGTH;
    }
    n = dg[2];
    if (len != osf_frame_len_of(n)) {
        return OS_REJ_LENGTH;
    }
    rej = check_sf1_crc(dg, n);
    cls = (uint8_t)os_frame_class((uint8_t)(dg[1] >> ID_SHIFT));
    if (rej == OS_REJ_NONE) {
        rej = (cls <= (uint8_t)OS_FT_UNSUPPORTED) ? OS_REJ_TYPE : OS_REJ_NONE;
    }
    if (rej == OS_REJ_NONE) {
        rej = osf_addr10(dg[0], dg[1]) == 0u ? OS_REJ_RANGE : OS_REJ_NONE;
    }
    if (rej != OS_REJ_NONE) {
        return rej;
    }
    osf_sf2_head(&dg[osf_sf2_at(n)], n, osf_udid_coded(cls), c, h);
    rej = check_sf2_crc(dg, n, h);
    if (rej != OS_REJ_NONE) {
        return rej;
    }
    path_a(dg, c, cls, a);
    path_b(dg, len, c, cls, b);
    return verify_frame(dg, c, a, b);
}

os_rej_t os_frame_decode(const uint8_t *dg, uint16_t len, const os_frame_ctx_t *c,
                         os_frame_t *out)
{
    os_frame_t a;
    os_frame_t b;
    os_rej_t rej = osf_decode_core(dg, len, c, &a, &b);
    if (rej == OS_REJ_NONE) {
        osf_frame_copy(out, &a);
        osf_count((uint8_t)OS_STAT_RX_OK);
    } else if (rej == OS_REJ_INTERNAL) {
        osf_internal_fault();
    } else {
        osf_count((uint8_t)rej);
    }
    return rej;
}
