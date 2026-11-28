/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_sod_priv.h: slot and image layout, flash helpers and checks shared by the files of os_sod
 * (os_sod.c, os_sod_obj.c, os_sod_img.c, os_sod_bg.c, os_sod_com.c). Not a public header.
 *
 * Slot file (flash, little endian): header 16 B, then per instance the identity record, for the
 * CONTROLLER the remote record, the domain (timestamp and CRC-32 per 512 B block) and the image,
 * each
 * instance padded to 4 B, then the slot CRC-32 as the last word (the commit word, written last).
 */
#ifndef OS_SOD_PRIV_H
#define OS_SOD_PRIV_H

#include "os_port_hw.h"
#include "os_sod.h"

/* ---- slot header (16 B) ---- */
#define OS_SOD_MAGIC 0x4D575344u /* "MWSD": a label for this format */
#define OS_SOD_FORMAT 1u
#define OS_SOD_HDR_LEN 16u
#define OS_SOD_H_MAGIC 0u
#define OS_SOD_H_FORMAT 4u
#define OS_SOD_H_ROLE 5u
#define OS_SOD_H_N 6u
#define OS_SOD_H_RSV 7u
#define OS_SOD_H_GEN 8u
#define OS_SOD_H_TOTAL 12u
#define OS_SOD_H_RSV2 14u
#define OS_SOD_WORD 4u
#define OS_SOD_ERASED_WORD 0xFFFFFFFFu

/* ---- identity record (22 B) ---- */
#define OS_SOD_ID_LEN 22u
#define OS_SOD_ID_UDID 0u
#define OS_SOD_ID_SERIAL 6u
#define OS_SOD_ID_INSTALL 10u
#define OS_SOD_ID_DEVICE 14u
#define OS_SOD_ID_RESET_REF 16u
#define OS_SOD_ID_RESET_MAX 20u
#define OS_SOD_ID_RSV 21u

/* ---- remote record (16 B, CONTROLLER only) ---- */
#define OS_SOD_REM_LEN 16u
#define OS_SOD_REM_UDID 0u
#define OS_SOD_REM_SADR 6u
#define OS_SOD_REM_TX2 8u
#define OS_SOD_REM_TX2NO 10u
#define OS_SOD_REM_TS 12u

/* ---- domain 1018h/06: timestamp, then one CRC-32 per block of the image ---- */
#define OS_SOD_BLOCK_BYTES 512u /* 4096 bit */
#define OS_SOD_IMG_LEN 104u
#define OS_SOD_NBLK ((OS_SOD_IMG_LEN + OS_SOD_BLOCK_BYTES - 1u) / OS_SOD_BLOCK_BYTES)
#define OS_SOD_DOM_LEN (OS_SOD_WORD + OS_SOD_WORD * OS_SOD_NBLK)

/* ---- image offsets ---- */
#define OS_IMG_GUARD 0u      /* 100Ch/1 u32 */
#define OS_IMG_LIFE 4u       /* 100Ch/2 u8 */
#define OS_IMG_SDN 5u        /* 1200h/1 u16 */
#define OS_IMG_SCM_SADR 7u   /* 1200h/2 u16 */
#define OS_IMG_BASE 9u       /* 1200h/3 i8 */
#define OS_IMG_SCM_UDID 10u  /* 1200h/4 6 B */
#define OS_IMG_RX 16u        /* 1400h/1..0Ch, 31 B */
#define OS_RX_SADR 0u
#define OS_RX_SCT 2u
#define OS_RX_M 6u
#define OS_RX_TDTREQ 7u
#define OS_RX_TDSYNC 11u
#define OS_RX_MINTS 15u
#define OS_RX_MAXTS 17u
#define OS_RX_MINSP 19u
#define OS_RX_MAXSP 21u
#define OS_RX_BEST 23u
#define OS_RX_CYCLE 25u
#define OS_RX_TXNO 29u
#define OS_RX_LEN 31u
#define OS_IMG_MAP_RX (OS_IMG_RX + OS_RX_LEN) /* 1800h: count u8, then entries u32 */
#define OS_TX_SADR 0u        /* 1C00h/1 u16, relative to OS_IMG_TX */
#define OS_TX_REFRESH 2u
#define OS_TX_NTRES 4u
#define OS_TX_LEN 5u
#define OS_IMG_SEQ_W 102u    /* firmware value: seq_window u8 */
#define OS_IMG_CONFIRM 103u  /* firmware value: confirm_frames u8 */
#define OS_MAP_CMD_N 5u       /* mapping entries of CMD (object 6000h) */
#define OS_MAP_STS_N 7u       /* mapping entries of STS (object 6100h) */
#define OS_MAP_ENT 4u        /* bytes per mapping entry */

/* ---- fixed values and spec ranges ---- */
#define OS_SOD_CT_BASE 2u            /* ConsecutiveTimeBase: 100 us */
#define OS_SOD_TXNO 1u               /* Rx n answers through Tx n (single pair) */
#define OS_SOD_SADR_MAX OS_ADDR_MAX  /* 1..1023 */
#define OS_SOD_REFRESH_MAX 32767u    /* 1C00h/2 range */
#define OS_SOD_NTRES_MAX 255u
#define OS_SOD_M_MAX 63u             /* 1400h/3 range */
#define OS_SOD_SEQ_W_MAX 64u         /* safety.spdo.seq_window range */
#define OS_SOD_CONFIRM_MAX 8u        /* safety.spdo.confirm_frames range */
#define OS_SOD_U16_MAX 0xFFFFu
#define OS_SOD_U32_MAX 0xFFFFFFFFul
#define OS_SOD_GUARD_US_MAX 0x7FFFFFFFul /* guard x life x 100 us stays below 2^31 us */
#define OS_SOD_RD_CHUNK 32u          /* bytes per flash read while streaming a CRC */
#define OS_SOD_CT_US_FACTOR OS_CT_US /* one time-base unit in us */

/** Role of this build: the CONTROLLER build holds the SCM role. */
#define OS_SOD_BUILD_ROLE ((OS_SNMT_WITH_SCM != 0u) ? OS_SOD_ROLE_CONTROLLER : OS_SOD_ROLE_DEVICE)

/** One instance of a slot read into RAM (stack): identity, remote, domain and image. */
typedef struct {
    uint8_t id[OS_SOD_ID_LEN];
    uint8_t rem[OS_SOD_REM_LEN];
    uint8_t dom[OS_SOD_DOM_LEN];
    uint8_t img[OS_SOD_IMG_LEN];
} os_sod_view_t;

/** Result of looking at both slots. */
typedef struct {
    uint8_t committed[2]; /* the commit word is programmed and the header is sane */
    uint8_t valid[2];     /* committed and the slot CRC-32 is right */
    uint8_t damaged[2];   /* header not blank and not valid: an interrupted or damaged write */
    uint32_t gen[2];      /* generation from the header (meaningful when committed) */
    uint16_t total[2];    /* slot length from the header */
} os_sod_scan_t;

/** Flash offset of slot k. Args: slot. Returns: byte offset. */
uint32_t os_sod_slot_off(uint8_t slot);
/** Bytes of one instance in the slot. Args: role. Returns: stride (padded to 4). */
uint16_t os_sod_inst_stride(os_sod_role_t role);
/** Length of a slot file. Args: role, n instances. Returns: bytes incl. commit word. */
uint16_t os_sod_slot_len(os_sod_role_t role, uint8_t n);
/** Image offset of the Tx communication record 1C00h for a role. Args: role. */
uint16_t os_sod_img_tx(os_sod_role_t role);
/** Image offset of the Tx mapping C000h for a role. Args: role. */
uint16_t os_sod_img_txmap(os_sod_role_t role);
/** Flash read mapped to a result. Args: off, p, n. Returns: OS_SOD_OK or OS_SOD_E_FLASH. */
os_sod_res_t os_sod_flash_rd(uint32_t off, uint8_t *p, uint16_t n);
/** CRC-32 over a flash range, streamed. Args: off, n, crc in/out. Returns: result. */
os_sod_res_t os_sod_flash_crc(uint32_t off, uint16_t n, uint32_t *crc);
/** Read the slot headers and commit words. Args: sc out. Returns: OK or E_FLASH. */
os_sod_res_t os_sod_scan(os_sod_scan_t *sc);
/** Pick the newest committed slot. Args: sc, slot out. Returns: 1 if one exists. */
uint8_t os_sod_newest(const os_sod_scan_t *sc, uint8_t *slot);
/** Newest slot with a right CRC (damaged ones ignored); sets committed = valid in sc. */
uint8_t os_sod_newest_valid(os_sod_scan_t *sc, uint8_t *slot);
/** Read one instance of a slot. Args: slot, role, i, v out. Returns: result. */
os_sod_res_t os_sod_view_load(uint8_t slot, os_sod_role_t role, uint8_t i, os_sod_view_t *v);
/** Checks 1 to 4 of on a loaded instance. Args: v, role. Returns: result. */
os_sod_res_t os_sod_verify_view(const os_sod_view_t *v, os_sod_role_t role);
/**
 * Verify every instance of a slot and, for the CONTROLLER, across instances. Args: slot, role, n.
 */
os_sod_res_t os_sod_verify_slot(uint8_t slot, os_sod_role_t role, uint8_t n);
/** Fill the SN snapshot from a loaded instance. Args: v, role, ok, p out. */
void os_sod_view_snmt(const os_sod_view_t *v, uint8_t ok, os_snmt_params_t *p);
/** Bytes of the wire image of a snapshot. */
#define OS_SOD_SNAP_LEN 37u
/** Wire image of a snapshot (OS_SOD_SNAP_LEN B) and its CRC-32. Args: p. Returns: crc. */
uint32_t os_sod_snap_crc(const os_snmt_params_t *p);
/** Compare two snapshots field by field. Returns: 1 if equal. */
uint8_t os_sod_snap_equal(const os_snmt_params_t *a, const os_snmt_params_t *b);
/** App bytes of the Rx safe image of this build (CMD on the DEVICE, STS on the CONTROLLER). */
const uint8_t *os_sod_safe_app(void);
/** Pack an CMD or STS record into a payload (12 B at most). Args: r, pl. */
void os_sod_cmd_pack(const os_cmd_t *r, uint8_t *pl);
void os_sod_sts_pack(const os_sts_t *r, uint8_t *pl);
/** Load the object defaults into both records of instance i. Args: s, i. */
void os_sod_defaults(os_sod_t *s, uint8_t i);
/** Number of 512 B blocks of an image of len bytes. Args: len. Returns: blocks. */
uint8_t os_sod_nblk(uint16_t len);
/** CRC-32 of each block of an image, little endian, into crcs. Args: img, len, crcs. */
void os_sod_dom_build(const uint8_t *img, uint16_t len, uint8_t *crcs);
/** Slot CRC of the committed slot. Args: slot, total, crc out. Returns: result. */
os_sod_res_t os_sod_slot_crc(uint8_t slot, uint16_t total, uint32_t *crc);
/**
 * Mark instance i failed: ok 0, last result r, error bit 7; with force also drop its bound SN
 * to PRE-OP (the background walk does; the set_to_OP gate only reports). Args: s, i, r, force.
 */
void os_sod_fault(os_sod_t *s, uint8_t i, os_sod_res_t r, uint8_t force);
/**
 * Check the header of a slot: magic, format, role and instance count against the role given.
 * Args: slot, role, n out, gen out, total out. Returns: OK, E_FORMAT, E_VARIANT or E_FLASH.
 */
os_sod_res_t os_sod_hdr_check(uint8_t slot, os_sod_role_t role, uint8_t *n, uint32_t *gen,
                              uint16_t *total);
/** Zero n bytes (no libc). Args: p, n. */
void os_sod_zero(void *p, uint16_t n);

#endif /* OS_SOD_PRIV_H */
