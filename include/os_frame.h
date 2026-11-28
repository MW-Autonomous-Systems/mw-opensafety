/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_frame.h: public interface of the frame codec, CRC, type dispatch and reject counters.
 *
 * Only this module builds or parses safety frame bytes. Wire format is little
 * endian and is written and read by explicit byte helpers, never by cast or bitfield.
 */
#ifndef OS_FRAME_H
#define OS_FRAME_H

#include "os_types.h"

/** Largest payload the stack handles; key frame.payload_max_bytes (build time). */
#define OS_FRAME_PAYLOAD_MAX OS_FRAME_PAYLOAD_MAX_BYTES
/** Spec limit of the LE field,(not a tunable). */
#define OS_FRAME_LE_MAX 240u
/** Largest payload that still uses CRC-8. */
#define OS_FRAME_CRC8_MAX_LE 8u
/** Smallest frame: n = 0, 11 bytes. */
#define OS_FRAME_LEN_MIN 11u
/** Frame length for payload n: 2n + 11, plus 2 when the CRC is 16 bit (n > 8). */
#define OS_FRAME_LEN(n) \
    ((uint16_t)(2u * (n) + 11u + (((n) > OS_FRAME_CRC8_MAX_LE) ? 2u : 0u)))
/** Largest frame this build handles. */
#define OS_FRAME_LEN_MAX OS_FRAME_LEN(OS_FRAME_PAYLOAD_MAX)
/** Bytes of sub frame 2 coded with the SCM UDID. */
#define OS_FRAME_UDID_LEN 6u
/** ADR, SDN and TADR are 10 bit; the maximum value is 1023. */
#define OS_ADDR_MAX 1023u
/** TR is a 6 bit value. */
#define OS_TR_MAX 63u

/** Frame class by ID code; the first three are never delivered. */
typedef enum {
    OS_FT_ILLEGAL = 0,  /* id6 000000, 000001 */
    OS_FT_RESERVED,     /* every other unassigned code */
    OS_FT_UNSUPPORTED,  /* SSDO slim IDs 111010, 111011 */
    OS_FT_SNMT_REQ_UDID,
    OS_FT_SNMT_RSP_UDID,
    OS_FT_SNMT_ASSIGN_SADR,
    OS_FT_SNMT_SADR_ASSIGNED,
    OS_FT_SNMT_SVC_REQ,
    OS_FT_SNMT_SVC_RSP,
    OS_FT_SNMT_RESET_GUARDING,
    OS_FT_SPDO_DATA,
    OS_FT_SPDO_TREQ,
    OS_FT_SPDO_TRES,
    OS_FT_SSDO_REQ,
    OS_FT_SSDO_RSP
} os_ftype_t; /* stored as uint8_t in os_frame_t */

/** Decoded or to-be-encoded frame, host order. 12 bytes plus payload. */
typedef struct {
    uint16_t adr;  /* 1..1023, SF1 value */
    uint16_t tadr; /* 0..1023 */
    uint16_t sdn;  /* 1..1023; recovered on receive, set on send */
    uint16_t ct;   /* 16 bit; low byte SF1, high byte SF2 */
    uint8_t id6;   /* ID bits 7..2 (bit 0 here is ID bit 2: valid / response) */
    uint8_t le;    /* payload bytes n */
    uint8_t tr;    /* 6 bit value 0..63, not the shifted byte */
    uint8_t cls;   /* os_ftype_t, set by decode, ignored by encode */
    uint8_t db[OS_FRAME_PAYLOAD_MAX];
} os_frame_t;

/** Per-node constants of the codec, from os_sod objects 1200h/4 and 1200h/1 (neither is 0). */
typedef struct {
    uint8_t scm_udid[OS_FRAME_UDID_LEN]; /* UDID of the SCM, object 1200h sub 4 */
    uint16_t sdn_expect;                 /* safety domain number, object 1200h sub 1 */
} os_frame_ctx_t;

/** Boot: zero the statistics, recompute all CRC table entries and run the App. 1 vectors. */
void os_frame_init(void);

/** Returns 0 after any table or self-check fault, sticky until reset; feeds the fault latch. */
uint8_t os_frame_healthy(void);

/** Once per 0.5 ms pass: roll check of one entry of each CRC table (OS_REJ_INTERNAL on fault). */
void os_frame_tick(void);

/**
 * Decode one datagram into a frame. Never reads past len.
 * Args: dg datagram, len its length, c codec constants, out result (written only on success).
 * Returns: OS_REJ_NONE on success, else the first failing cause (counted once).
 */
os_rej_t os_frame_decode(const uint8_t *dg, uint16_t len, const os_frame_ctx_t *c,
                         os_frame_t *out);

/**
 * Encode a frame into a datagram buffer (the only builder of safety frame bytes).
 * Args: f frame, c codec constants, out buffer, cap its size in bytes.
 * Returns: frame length, or 0 (counted OS_REJ_INTERNAL) on a bad argument or failed self-check.
 */
uint16_t os_frame_encode(const os_frame_t *f, const os_frame_ctx_t *c, uint8_t *out,
                         uint16_t cap);

/** Class of an ID code (the 64 entry table). Args: id6 6 bit code. Returns: os_ftype_t. */
os_ftype_t os_frame_class(uint8_t id6);

/** Count a cause owned by another module (os_spdo, os_snmt, tfl). Args: cause. */
void os_frame_reject(os_rej_t cause);

/** Read a counter. Args: id an os_rej_t or os_stat_id_t. Returns: count, 0 if out of range. */
uint32_t os_stat_get(uint8_t id);

/** Store a 16 bit value little endian. Args: p destination (2 bytes), v value. */
void os_put_u16(uint8_t *p, uint16_t v);
/** Read a 16 bit little endian value. Args: p source (2 bytes). Returns: value. */
uint16_t os_get_u16(const uint8_t *p);
/** Store a 32 bit value little endian. Args: p destination (4 bytes), v value. */
void os_put_u32(uint8_t *p, uint32_t v);
/** Read a 32 bit little endian value. Args: p source (4 bytes). Returns: value. */
uint32_t os_get_u32(const uint8_t *p);

/** CRC-8, polynomial 0x12F, init by caller (0), chainable. Args: crc, p, n. Returns: crc. */
uint8_t os_crc8(uint8_t crc, const uint8_t *p, uint16_t n);
/** CRC-16, polynomial 0x1755B, chainable. Args: crc, p, n. Returns: crc. */
uint16_t os_crc16(uint16_t crc, const uint8_t *p, uint16_t n);
/** CRC-32, polynomial 0x11EDC6F41, init by caller, no reflection or final XOR, chainable. */
uint32_t os_crc32(uint32_t crc, const uint8_t *p, uint16_t n);
/**
 * Bitwise reference of App. 1 (MSB first, no reflection, no final XOR); used by the table
 * check and the tests only. Args: poly full polynomial including the top bit (0x12F), width
 * 8, 16 or 32, crc start value, p, n. Returns: the crc after the n bytes; 0 for another width.
 */
uint32_t os_crc_ref(uint32_t poly, uint8_t width, uint32_t crc, const uint8_t *p, uint16_t n);

/** CRC-8 by the bitwise reference (no table): used by the transmit self-check. */
uint8_t os_crc8_ref(uint8_t crc, const uint8_t *p, uint16_t n);
/** CRC-16 by the bitwise reference (no table): used by the transmit self-check. */
uint16_t os_crc16_ref(uint16_t crc, const uint8_t *p, uint16_t n);
/**
 * Check every entry of the three CRC tables against the bitwise reference and run vectors 1
 * and 4 of App. 1 through the table path. Returns: 1 if all pass, 0 otherwise.
 */
uint8_t os_crc_check_all(void);
/** Check entry idx (0..255) of each of the three tables. Args: idx. Returns: 1 if all pass. */
uint8_t os_crc_check_entry(uint8_t idx);

#ifdef OS_HOST_TEST
/* Host build only, compiled out of the target. */
/** Fault seam between decode steps 9 and 10: may flip bits in either struct. */
extern void (*os_frame_test_hook)(os_frame_t *a, os_frame_t *b);
/** Runtime copies of the build switches so one host binary tests every state. */
extern bool os_frame_test_sw_udid_before_crc;
extern bool os_frame_test_sw_crc16_be;
extern bool os_frame_test_sw_selfcheck;
/** Tables the CRC routines read; a test may point them at a patched copy (OST-FRM-22). */
extern const uint8_t *os_crc_test_tab8;
extern const uint16_t *os_crc_test_tab16;
extern const uint32_t *os_crc_test_tab32;
/** The pristine const tables (so a test can copy and patch them). */
extern const uint8_t os_crc8_table[256];
extern const uint16_t os_crc16_table[256];
extern const uint32_t os_crc32_table[256];
/** Set a counter directly (saturation test). Args: id, v. */
void os_frame_test_set_stat(uint8_t id, uint32_t v);
/** Restore tables, switches, hook, counters and health to the boot state. */
void os_frame_test_reset(void);
#endif

#endif /* OS_FRAME_H */
