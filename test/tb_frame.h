/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * tb_frame.h: independent frame builder for the tests of the frame codec (design: verification
 * 2.1, "frames are built by ost_frame (independent implementation) and by golden bytes").
 * Purpose: build a datagram byte by byte from the spec figure, with its own bitwise CRC and
 * its own class rule, so a test does not use the code under test to make its input. It can
 * also build faulty frames (SF2 differing from SF1) with valid CRCs. It honours the runtime
 * build switches of os_frame (udid_before_crc, crc16_big_endian).
 */
#ifndef TB_FRAME_H
#define TB_FRAME_H

#include <stdint.h>

#include "os_frame.h"

/** Largest datagram a test builds. */
#define TB_MAX 64u

/** Description of one frame to build. Zero fields mean "same as SF1" where noted. */
typedef struct {
    uint16_t adr, sdn, tadr, ct;
    uint8_t id6, tr, n;
    uint8_t id6_2;           /* SF2 id6 if non-zero, else id6 */
    uint16_t sf2_adr_xor;    /* XORed into the SF2 ADR after SDN coding (0 = none) */
    const uint8_t *db;       /* SF1 payload, n bytes */
    const uint8_t *db2;      /* SF2 payload if non-NULL, else db */
    const uint8_t *udid;     /* UDID used for coding (the SCM UDID of the sender) */
} tb_t;

/** Build a datagram. Args: t description, out TB_MAX bytes. Returns: its length. */
uint16_t tb_build(const tb_t *t, uint8_t *out);
/** Parse hex digits into bytes. Args: hex string, out. Returns: byte count. */
uint16_t tb_hex(const char *hex, uint8_t *out);
/** Independent bitwise CRC (App. 1 loop), width 8 or 16. Args: data, n, poly full. */
uint32_t tb_crc(const uint8_t *p, uint16_t n, uint32_t poly, uint8_t width);
/** Independent class rule: 1 if the id6 is coded with the UDID (SPDO, SSDO). */
uint8_t tb_coded(uint8_t id6);
/** The codec constants used by the tests: UDID A0..A5, SDN 5. */
const os_frame_ctx_t *tb_ctx(void);
/** Fill t with the defaults of the golden frames. */
void tb_default(tb_t *t, uint8_t n, const uint8_t *db);
/** Payload 10 20 30 ... (steps of 0x10) of the golden frames. */
const uint8_t *tb_payload(void);
/** Returns the sum of all reject and success counters (to see that a stat moves once). */
uint32_t tb_stat_sum(void);

/* Test functions of other files, called by the switch-state runner OST_FRM_31. */
void OST_FRM_05(void);
void OST_FRM_06(void);
void OST_FRM_07(void);
void OST_FRM_09(void);
void OST_FRM_10(void);
void OST_FRM_13(void);
void OST_FRM_14(void);
void OST_FRM_15(void);
void OST_FRM_18(void);
void OST_FRM_19(void);

#endif /* TB_FRAME_H */
