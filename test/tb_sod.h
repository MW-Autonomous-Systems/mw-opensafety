/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * tb_sod.h: independent builder of commissioning slot files for the os_sod and os_ssdo tests
 *. It writes the layout with its
 * own literal offsets and its own bitwise CRC-32, so a test never makes its input with the code
 * under test. Options let a test damage one field with valid CRCs, or damage the CRCs.
 * Also holds the shared fixture (array of instances, boot helper) and a weak double of the
 * os_snmt function os_sod calls, so the suite runs alone.
 */
#ifndef TB_SOD_H
#define TB_SOD_H

#include <stdint.h>

#include "os_sod.h"

/** Role numbers used by the builder (equal to os_sod_role_t). */
#define TB_DEVICE 1u
#define TB_CONTROLLER 2u
/** Largest slot file the builder makes. */
#define TB_SLOT_MAX 2048u

/** Values of one instance in host order. */
typedef struct {
    uint8_t udid[6], scm_udid[6], r_udid[6];
    uint32_t serial, install, reset_ref, guard, sct, td, ts, cycle, stamp, r_ts;
    uint16_t device, sdn, rx_sadr, tx_sadr, mints, maxts, minsp, maxsp, best, txno, refresh;
    uint16_t r_sadr, r_tx2, r_tx2no;
    uint8_t reset_max, life, m, ntres, seq_w, confirm, id_rsv;
} tb_inst_t;

/** Damage options; reset by tb_opts_clear. Offsets are image offsets (-1 = none). */
typedef struct {
    int img_off;           /* patch byte in the image before the block CRC is made */
    uint8_t img_val;
    int post_img_off;      /* patch byte in the image after the block CRC (breaks the CRC) */
    uint8_t post_img_val;
    uint8_t bad_slot_crc;  /* xor into the slot CRC */
    uint8_t bad_magic, bad_format, bad_role, bad_n;
    uint16_t len_add;      /* added to the total length field */
    int n_set;             /* header instance count if >= 0 (replaces n) */
    uint8_t bad_rsv;       /* header reserved byte */
    uint16_t bad_rsv2;     /* header reserved word */
} tb_opts_t;
extern tb_opts_t tb_opts;
/** Clear the damage options. */
void tb_opts_clear(void);

/** Fixture: instances and the array handed to os_sod. */
extern os_sod_t tb_s[OS_SOD_INST];
extern tb_inst_t tb_v[OS_SCM_REMOTE_MAX];
extern uint8_t tb_buf[TB_SLOT_MAX];

/** Default values of instance k for a role (see the .c for the numbers). */
void tb_inst_default(tb_inst_t *v, uint8_t k, uint8_t role);
/** Offset of the Tx communication record in the image for a role (independent of firmware). */
uint16_t tb_img_tx(uint8_t role);
/** Build a whole slot file into out. Args: out, role, n, gen, v array. Returns: its length. */
uint16_t tb_slot_build(uint8_t *out, uint8_t role, uint8_t n, uint32_t gen, const tb_inst_t *v);
/** Write a slot file into the fake flash. Args: slot, bytes, len. */
void tb_flash_slot(uint8_t slot, const uint8_t *b, uint16_t len);
/** Reset the fake, build n default instances of the build role into slot, set tb_v. */
void tb_load(uint8_t slot, uint32_t gen);
/** tb_load(0, 1) then os_sod_init of the build. Returns: the init result. */
os_sod_res_t tb_boot(void);
/** Image offset of a field in the 1400h record or others; independent literals. */
#define TB_IMG_GUARD 0
#define TB_IMG_LIFE 4
#define TB_IMG_SDN 5
#define TB_IMG_SCM_SADR 7
#define TB_IMG_BASE 9
#define TB_IMG_RX 16
#define TB_IMG_MAP_RX 47
#define TB_IMG_SEQW 102
#define TB_IMG_CONFIRM 103

#endif /* TB_SOD_H */
