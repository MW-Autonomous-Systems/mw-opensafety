/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_frame_priv.h: constants, build-switch macros and internal helpers shared by the three
 * files of the frame codec (os_frame.c, os_frame_dec.c, os_frame_enc.c). Not a public header.
 * Wire rules live in os_frame.c.
 */
#ifndef OS_FRAME_PRIV_H
#define OS_FRAME_PRIV_H

#include "os_frame.h"

#define HEAD_LEN 6u         /* bytes of SF2 coded with the UDID */
#define SF1_HDR 4u          /* ADR, ID, LE, CT lo before the payload */
#define SF2_HDR 5u          /* ADR, ID, CT hi, TADR lo, TR/TADR hi before the payload */
#define ADDR_MASK 0x3FFu    /* 10 bit ADR, SDN, TADR */
#define ADDR_LO_BITS 8u
#define ID_SHIFT 2u         /* id6 sits in bits 7..2 of the ID byte */
#define ADDR_HI_MASK 0x03u  /* ADR bits 9..8 in bits 1..0 of the ID byte */
#define TR_SHIFT 2u
#define CRC16_LE_MAX 27u    /* longest datagram that still carries CRC-8: 2 x 8 + 11 */
#define FRAME_FIXED_CRC16 13u /* 11 + 2: length of an n = 0 frame with a 16 bit CRC */
#define SAT_MAX 0xFFFFFFFFul
#define CLASS_COUNT 64u
#define BYTE_BITS 8u

#ifdef OS_HOST_TEST
#define SW_UDID_BEFORE_CRC (os_frame_test_sw_udid_before_crc)
#define SW_CRC16_BE (os_frame_test_sw_crc16_be)
#define SW_SELFCHECK (os_frame_test_sw_selfcheck)
#else
#define SW_UDID_BEFORE_CRC (OS_INTEROP_UDID_BEFORE_CRC != 0u)
#define SW_CRC16_BE (OS_INTEROP_CRC16_BIG_ENDIAN != 0u)
#define SW_SELFCHECK (OS_FRAME_TX_SELFCHECK != 0u)
#endif

/* Internal helpers shared by os_frame.c, os_frame_dec.c and os_frame_enc.c (not public). */
/** Count one event, saturating at 2^32-1. Args: id a valid os_stat_id_t. */
void osf_count(uint8_t id);
/** Mark the node faulty (sticky until reset) and count OS_REJ_INTERNAL. */
void osf_internal_fault(void);
/** Returns 1 if frames of this class carry the SCM UDID coding on SF2 (SPDO and SSDO). */
uint8_t osf_udid_coded(uint8_t cls);
/** CRC width flag for payload n: 1 for CRC-16 (n > 8), else 0. */
uint8_t osf_crc_o(uint8_t n);
/** Number of SF2 head bytes that the UDID coding touches. */
uint8_t osf_coded_len(uint8_t n);
/** CRC of two byte runs chained (o 0 = CRC-8, 1 = CRC-16). */
uint16_t osf_crc_of(const uint8_t *a, uint16_t na, const uint8_t *b, uint16_t nb, uint8_t o);
/** Select the bitwise reference CRC (1) or the tables (0) for osf_crc_of. */
void osf_set_ref_mode(uint8_t on);
/** Read a stored CRC from the wire (1 or 2 bytes, per the byte order switch). */
uint16_t osf_crc_read(const uint8_t *p, uint8_t o);
/** Write a CRC to the wire. */
void osf_crc_write(uint8_t *p, uint16_t crc, uint8_t o);
/** Copy the first 6 bytes of SF2 into h, removing the UDID coding when the class is coded. */
void osf_sf2_head(const uint8_t *sf2, uint8_t n, uint8_t coded, const os_frame_ctx_t *c,
                  uint8_t *h);
/** 10 bit address from a low byte and the ID byte (bits 1..0). */
uint16_t osf_addr10(uint8_t lo, uint8_t id_byte);
/** Frame length for payload n, or 0 if n is out of range for this build. */
uint16_t osf_frame_len_of(uint8_t n);
/** Position of SF2 in the datagram for payload n: n + 5 + o. */
uint16_t osf_sf2_at(uint8_t n);
/** Field by field difference of two frames, no early exit; 0 if all fields are equal. */
uint32_t osf_frame_diff(const os_frame_t *a, const os_frame_t *b);
/** Copy a frame field by field (no libc). Args: dst, src. */
void osf_frame_copy(os_frame_t *dst, const os_frame_t *src);
/**
 * Decode steps 1 to 10 without counting. Args: dg, len, c, a result frame, b path B scratch.
 * Returns: OS_REJ_NONE with *a filled, or the first failing cause (INTERNAL is not latched).
 */
os_rej_t osf_decode_core(const uint8_t *dg, uint16_t len, const os_frame_ctx_t *c,
                         os_frame_t *a, os_frame_t *b);

#endif /* OS_FRAME_PRIV_H */
