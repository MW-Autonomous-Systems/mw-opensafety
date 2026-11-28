/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_frame_enc.c: encode of a frame into a safety datagram: the only builder of safety frame
 * bytes, with argument checks and the transmit self-check.
 * Test ids: OST-FRM-05, 07, 23, 24.
 * The self-check decodes the output through steps 1 to 10 and compares it with the input, so a
 * table or code fault is caught on the sender too (key frame.tx_selfcheck).
 */
#include "os_frame_priv.h"

/** Returns 1 if the 6 byte UDID is all zero (the error value,. */
static uint8_t udid_is_zero(const uint8_t *u)
{
    uint8_t acc = 0u;
    uint8_t i;
    for (i = 0u; i < OS_FRAME_UDID_LEN; i++) {
        acc |= u[i];
    }
    return (uint8_t)(acc == 0u);
}

/**
 * Argument rules of (send column). Args: f, c, out, cap.
 * Returns: the frame length if all rules hold, else 0.
 */
static uint16_t args_check(const os_frame_t *f, const os_frame_ctx_t *c, const uint8_t *out,
                           uint16_t cap)
{
    uint16_t len;
    if (f == NULL || c == NULL || out == NULL) {
        return 0u;
    }
    len = osf_frame_len_of(f->le);
    if (len == 0u || cap < len) {
        return 0u;
    }
    if (f->adr == 0u || f->adr > OS_ADDR_MAX || f->sdn == 0u || f->sdn > OS_ADDR_MAX) {
        return 0u;
    }
    if (f->tadr > OS_ADDR_MAX || f->tr > OS_TR_MAX) {
        return 0u;
    }
    if (os_frame_class(f->id6) <= OS_FT_UNSUPPORTED) {
        return 0u;
    }
    if (osf_udid_coded((uint8_t)os_frame_class(f->id6)) != 0u &&
        udid_is_zero(c->scm_udid) != 0u) {
        return 0u;
    }
    return len;
}

/** ID byte: id6 in bits 7..2, address bits 9..8 in bits 1..0. Args: id6, a10 a 10 bit address. */
static uint8_t id_byte(uint8_t id6, uint16_t a10)
{
    return (uint8_t)((uint8_t)(id6 << ID_SHIFT) | (uint8_t)((a10 >> ADDR_LO_BITS) & ADDR_HI_MASK));
}

/** Write SF1: ADR, ID, LE, CT lo, payload, CRC. Args: f, out start of the datagram. */
static void write_sf1(const os_frame_t *f, uint8_t *out)
{
    uint8_t n = f->le;
    uint8_t o = osf_crc_o(n);
    uint8_t i;
    out[0] = (uint8_t)(f->adr & 0xFFu);
    out[1] = id_byte(f->id6, f->adr);
    out[2] = n;
    out[3] = (uint8_t)(f->ct & 0xFFu);
    for (i = 0u; i < n; i++) {
        out[SF1_HDR + i] = f->db[i];
    }
    osf_crc_write(&out[SF1_HDR + n], osf_crc_of(out, (uint16_t)(SF1_HDR + n), out, 0u, o), o);
}

/** XOR the SCM UDID onto the first len bytes of SF2. Args: p, c, len. */
static void xor_udid(uint8_t *p, const os_frame_ctx_t *c, uint8_t len)
{
    uint8_t i;
    for (i = 0u; i < len; i++) {
        p[i] ^= c->scm_udid[i];
    }
}

/**
 * Write SF2: SDN-coded ADR and ID, CT hi, TADR, TR, payload, CRC, then UDID coding for SPDO and
 * SSDO (default: after the CRC; switch udid_before_crc: before). Args: f, c, out datagram start.
 */
static void write_sf2(const os_frame_t *f, const os_frame_ctx_t *c, uint8_t *out)
{
    uint8_t n = f->le;
    uint8_t *p = &out[osf_sf2_at(n)];
    uint16_t adr_x = (uint16_t)((f->adr ^ f->sdn) & ADDR_MASK);
    uint8_t coded = osf_udid_coded((uint8_t)os_frame_class(f->id6));
    uint8_t o = osf_crc_o(n);
    uint8_t i;
    p[0] = (uint8_t)(adr_x & 0xFFu);
    p[1] = id_byte(f->id6, adr_x);
    p[2] = (uint8_t)(f->ct >> ADDR_LO_BITS);
    p[3] = (uint8_t)(f->tadr & 0xFFu);
    p[4] = (uint8_t)((uint8_t)(f->tr << TR_SHIFT) | id_byte(0u, f->tadr));
    for (i = 0u; i < n; i++) {
        p[SF2_HDR + i] = f->db[i];
    }
    if (coded != 0u && SW_UDID_BEFORE_CRC) {
        xor_udid(p, c, osf_coded_len(n));
    }
    osf_crc_write(&p[SF2_HDR + n], osf_crc_of(p, (uint16_t)(SF2_HDR + n), p, 0u, o), o);
    if (coded != 0u && !SW_UDID_BEFORE_CRC) {
        xor_udid(p, c, osf_coded_len(n));
    }
}

/**
 * Transmit self-check: decode the output (steps 1 to 10) and compare with the input frame.
 * Args: f the frame given to encode, c, out the datagram, len its length.
 * Returns: 1 if the output decodes to the input, else 0.
 */
static uint8_t selfcheck_ok(const os_frame_t *f, const os_frame_ctx_t *c, const uint8_t *out,
                            uint16_t len)
{
    os_frame_t a;
    os_frame_t b;
    os_frame_t want;
    uint8_t i;
    os_rej_t rej;
    osf_set_ref_mode(1u); /* Reason: check the CRCs by the bitwise reference, not the tables */
    rej = osf_decode_core(out, len, c, &a, &b);
    osf_set_ref_mode(0u);
    if (rej != OS_REJ_NONE) {
        return 0u;
    }
    osf_frame_copy(&want, f);
    /* Reason: decode zero-pads db beyond LE; the caller's bytes there are not the frame. */
    for (i = f->le; i < OS_FRAME_PAYLOAD_MAX; i++) {
        want.db[i] = 0u;
    }
    return (uint8_t)(osf_frame_diff(&a, &want) == 0u);
}

uint16_t os_frame_encode(const os_frame_t *f, const os_frame_ctx_t *c, uint8_t *out, uint16_t cap)
{
    uint16_t len = args_check(f, c, out, cap);
    if (len == 0u) {
        osf_internal_fault();
        return 0u;
    }
    write_sf1(f, out);
    write_sf2(f, c, out);
    if (SW_SELFCHECK && selfcheck_ok(f, c, out, len) == 0u) {
        osf_internal_fault();
        return 0u;
    }
    osf_count((uint8_t)OS_STAT_TX_OK);
    return len;
}
