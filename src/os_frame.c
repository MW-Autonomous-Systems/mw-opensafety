/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_frame.c: the frame codec of the own openSAFETY stack: decode, encode, class table, reject
 * counters, little endian helpers and the health state.
 * Test ids: OST-FRM-05 to 31. The CRC and its tables are in os_crc.c.
 *
 * Wire layout: SF1 = ADR, ID, LE, CT lo, payload, CRC; SF2 = ADR xor SDN, ID,
 * CT hi, TADR lo, TR/TADR hi, payload, CRC; one UDP datagram. Decisions where the spec is
 * ambiguous: UDID coding after the CRC (switch udid_before_crc), CRC-16 low byte first
 * (switch crc16_big_endian), n = 0 codes the CRC byte as the sixth byte (default order); with
 * udid_before_crc and n = 0 only the five header bytes are coded.
 */
#include "os_frame_priv.h"

#ifdef OS_HOST_TEST
void (*os_frame_test_hook)(os_frame_t *a, os_frame_t *b);
bool os_frame_test_sw_udid_before_crc = OS_INTEROP_UDID_BEFORE_CRC != 0u;
bool os_frame_test_sw_crc16_be = OS_INTEROP_CRC16_BIG_ENDIAN != 0u;
bool os_frame_test_sw_selfcheck = OS_FRAME_TX_SELFCHECK != 0u;
#endif

#define R OS_FT_RESERVED
/* Class table by id6 = ID byte bits 7..2. */
static const uint8_t class_tab[CLASS_COUNT] = {
    OS_FT_ILLEGAL, OS_FT_ILLEGAL, R, R, R, R, R, R,                       /* 00h..07h */
    R, R, R, R, R, R, R, R,                                               /* 08h..0Fh */
    R, R, R, R, R, R, R, R,                                               /* 10h..17h */
    R, R, R, R, R, R, R, R,                                               /* 18h..1Fh */
    R, R, R, R, R, R, R, R,                                               /* 20h..27h */
    OS_FT_SNMT_REQ_UDID, OS_FT_SNMT_RSP_UDID, OS_FT_SNMT_ASSIGN_SADR,     /* 28h..2Ah */
    OS_FT_SNMT_SADR_ASSIGNED, OS_FT_SNMT_SVC_REQ, OS_FT_SNMT_SVC_RSP,     /* 2Bh..2Dh */
    R, OS_FT_SNMT_RESET_GUARDING,                                         /* 2Eh, 2Fh */
    OS_FT_SPDO_DATA, OS_FT_SPDO_DATA, OS_FT_SPDO_TREQ, OS_FT_SPDO_TREQ,   /* 30h..33h */
    OS_FT_SPDO_TRES, OS_FT_SPDO_TRES, R, R,                               /* 34h..37h */
    OS_FT_SSDO_REQ, OS_FT_SSDO_RSP, OS_FT_UNSUPPORTED, OS_FT_UNSUPPORTED, /* 38h..3Bh */
    R, R, R, R                                                            /* 3Ch..3Fh */
};
#undef R

static uint32_t stat[OS_STAT_COUNT];
static uint8_t roll;
static uint8_t healthy;
static uint8_t ref_mode; /* 1 while the transmit self-check runs: CRC by the bitwise reference */

/** Count one event, saturating at 2^32-1 (no wrap). Args: id a valid os_stat_id_t. */
void osf_count(uint8_t id)
{
    if (stat[id] != SAT_MAX) {
        stat[id]++;
    }
}

/** Mark the node faulty (sticky until reset) and count OS_REJ_INTERNAL. */
void osf_internal_fault(void)
{
    healthy = 0u;
    osf_count((uint8_t)OS_REJ_INTERNAL);
}

void os_put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)(v >> BYTE_BITS);
}

uint16_t os_get_u16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | (uint16_t)((uint16_t)p[1] << BYTE_BITS));
}

void os_put_u32(uint8_t *p, uint32_t v)
{
    os_put_u16(p, (uint16_t)(v & 0xFFFFu));
    os_put_u16(&p[2], (uint16_t)(v >> (2u * BYTE_BITS)));
}

uint32_t os_get_u32(const uint8_t *p)
{
    return (uint32_t)os_get_u16(p) | ((uint32_t)os_get_u16(&p[2]) << (2u * BYTE_BITS));
}

os_ftype_t os_frame_class(uint8_t id6)
{
    return (os_ftype_t)class_tab[id6 & (CLASS_COUNT - 1u)];
}

void os_frame_reject(os_rej_t cause)
{
    if (cause != OS_REJ_NONE && cause < OS_REJ_COUNT) {
        osf_count((uint8_t)cause);
    }
}

uint32_t os_stat_get(uint8_t id)
{
    return id < OS_STAT_COUNT ? stat[id] : 0u;
}

void os_frame_init(void)
{
    uint8_t i;
    for (i = 0u; i < OS_STAT_COUNT; i++) {
        stat[i] = 0u;
    }
    roll = 0u;
    healthy = os_crc_check_all();
}

uint8_t os_frame_healthy(void)
{
    return healthy;
}

void os_frame_tick(void)
{
    if (os_crc_check_entry(roll) == 0u) {
        osf_internal_fault();
    }
    roll++; /* Reason: uint8_t wraps at 256, one full scan of the tables every 256 passes */
}

#ifdef OS_HOST_TEST
void os_frame_test_set_stat(uint8_t id, uint32_t v)
{
    if (id < OS_STAT_COUNT) {
        stat[id] = v;
    }
}

void os_frame_test_reset(void)
{
    os_frame_test_hook = NULL;
    os_frame_test_sw_udid_before_crc = OS_INTEROP_UDID_BEFORE_CRC != 0u;
    os_frame_test_sw_crc16_be = OS_INTEROP_CRC16_BIG_ENDIAN != 0u;
    os_frame_test_sw_selfcheck = OS_FRAME_TX_SELFCHECK != 0u;
    os_crc_test_tab8 = os_crc8_table;
    os_crc_test_tab16 = os_crc16_table;
    os_crc_test_tab32 = os_crc32_table;
    os_frame_init();
}
#endif

/* ---- helpers shared by decode and encode (CRC placement, UDID coding, field packing) ---- */

/** Returns 1 if frames of this class carry the SCM UDID coding on SF2 (SPDO and SSDO). */
uint8_t osf_udid_coded(uint8_t cls)
{
    return (uint8_t)(cls >= (uint8_t)OS_FT_SPDO_DATA);
}

/** CRC width flag o for payload n: 1 for CRC-16 (n > 8), else 0. */
uint8_t osf_crc_o(uint8_t n)
{
    return (uint8_t)(n > OS_FRAME_CRC8_MAX_LE);
}

/** Number of SF2 head bytes that the UDID coding touches. */
uint8_t osf_coded_len(uint8_t n)
{
    uint8_t data = (uint8_t)(SF2_HDR + n);
    if (!SW_UDID_BEFORE_CRC) {
        return (uint8_t)HEAD_LEN; /* default: the sixth byte is DB0, or the CRC for n = 0 */
    }
    return data < HEAD_LEN ? data : (uint8_t)HEAD_LEN;
}

/**
 * CRC of two byte runs chained. Args: a, na first run, b, nb second run, o 0 CRC-8 / 1 CRC-16.
 * Returns: the CRC in the low 8 or 16 bits.
 */
uint16_t osf_crc_of(const uint8_t *a, uint16_t na, const uint8_t *b, uint16_t nb, uint8_t o)
{
    if (ref_mode != 0u) {
        /* Reason: the self-check must not depend on the tables the encoder just used. */
        return o != 0u ? os_crc16_ref(os_crc16_ref(0u, a, na), b, nb)
                       : os_crc8_ref(os_crc8_ref(0u, a, na), b, nb);
    }
    if (o != 0u) {
        return os_crc16(os_crc16(0u, a, na), b, nb);
    }
    return os_crc8(os_crc8(0u, a, na), b, nb);
}

/** Read a stored CRC from the wire. Args: p position, o width flag. Returns: the CRC. */
void osf_set_ref_mode(uint8_t on)
{
    ref_mode = on;
}

uint16_t osf_crc_read(const uint8_t *p, uint8_t o)
{
    if (o == 0u) {
        return p[0];
    }
    if (SW_CRC16_BE) {
        return (uint16_t)((uint16_t)((uint16_t)p[0] << BYTE_BITS) | p[1]);
    }
    return os_get_u16(p);
}

/** Write a CRC to the wire. Args: p position, crc, o width flag. */
void osf_crc_write(uint8_t *p, uint16_t crc, uint8_t o)
{
    if (o == 0u) {
        p[0] = (uint8_t)crc;
    } else if (SW_CRC16_BE) {
        p[0] = (uint8_t)(crc >> BYTE_BITS);
        p[1] = (uint8_t)crc;
    } else {
        os_put_u16(p, crc);
    }
}

/**
 * Copy the first 6 bytes of SF2 into h, removing the UDID coding when the class is coded.
 * Args: sf2 start of SF2, n payload, coded flag, c codec constants, h out (6 bytes).
 */
void osf_sf2_head(const uint8_t *sf2, uint8_t n, uint8_t coded, const os_frame_ctx_t *c,
                     uint8_t *h)
{
    uint8_t i;
    uint8_t cl = coded != 0u ? osf_coded_len(n) : 0u;
    for (i = 0u; i < HEAD_LEN; i++) {
        h[i] = (i < cl) ? (uint8_t)(sf2[i] ^ c->scm_udid[i]) : sf2[i];
    }
}

/** 10 bit address from a low byte and the ID byte (bits 1..0). */
uint16_t osf_addr10(uint8_t lo, uint8_t id_byte)
{
    uint16_t hi = (uint16_t)(id_byte & ADDR_HI_MASK);
    return (uint16_t)((uint16_t)lo | (uint16_t)(hi << ADDR_LO_BITS));
}

/** Frame length for payload n, or 0 if n is out of range for this build. */
uint16_t osf_frame_len_of(uint8_t n)
{
    if (n > OS_FRAME_LE_MAX || n > OS_FRAME_PAYLOAD_MAX) {
        return 0u;
    }
    return (uint16_t)OS_FRAME_LEN(n);
}

/** Position of SF2 in the datagram for payload n: n + 5 + o. */
uint16_t osf_sf2_at(uint8_t n)
{
    return (uint16_t)(n + SF1_HDR + 1u + osf_crc_o(n));
}

/**
 * Field by field difference of two frames as a running OR of XORs, never an early exit, so
 * the time does not depend on the data. b is read first, a second.
 * Returns: 0 if all fields are equal.
 */
uint32_t osf_frame_diff(const os_frame_t *a, const os_frame_t *b)
{
    uint32_t d;
    uint8_t i;
    d = (uint32_t)(b->adr ^ a->adr) | (uint32_t)(b->tadr ^ a->tadr) | (uint32_t)(b->sdn ^ a->sdn);
    d |= (uint32_t)(b->ct ^ a->ct) | (uint32_t)(b->id6 ^ a->id6) | (uint32_t)(b->le ^ a->le);
    d |= (uint32_t)(b->tr ^ a->tr);
    for (i = 0u; i < OS_FRAME_PAYLOAD_MAX; i++) {
        d |= (uint32_t)(b->db[i] ^ a->db[i]);
    }
    return d;
}
