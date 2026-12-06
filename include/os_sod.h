/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_sod.h: public interface of the static safety object dictionary (SOD), the commissioned
 * parameter block (two flash slots), the typed CMD and STS records and the CRC-32 checks.
 *
 * The bus never writes: there is no os_sod_write. Values are changed only by the commissioning
 * writer os_sod_commit_*, which streams into the idle flash slot and activates it last.
 * All functions take the instance index i (0 on the DEVICE, 0..6 on the CONTROLLER).
 */
#ifndef OS_SOD_H
#define OS_SOD_H

#include "os_frame.h"
#include "os_snmt.h"
#include "os_spdo.h"
#include "os_types.h"

/** SOD instances = SN instances. */
#define OS_SOD_INST OS_SNMT_SN_INST
/** Largest commissioning slot in bytes (CONTROLLER with 7 instances rounded up). */
#define OS_SOD_SLOT_MAX 1700u
/** Slot index meaning "no valid slot". */
#define OS_SOD_SLOT_NONE 0xFFu
/** Flash distance of the two commissioning slots in bytes (slot k at k x stride); the seam
 * must give each slot at least OS_SOD_SLOT_MAX bytes at this stride. */
#define OS_SOD_SLOT_STRIDE 2048u
/** Records of each type per instance: one CMD and one STS. */
#define OS_SOD_REC_N 1u
/** 1018h/02 ProductCode, own labels. */
#define OS_SOD_PRODUCT_DEVICE 1u
#define OS_SOD_PRODUCT_CONTROLLER 2u
/** 1018h/03 RevisionNumber from the build: major in bits 31..16, minor in bits 15..0. */
#ifndef OS_SOD_REV_MAJOR
#define OS_SOD_REV_MAJOR 1u
#endif
#ifndef OS_SOD_REV_MINOR
#define OS_SOD_REV_MINOR 0u
#endif
/** 1018h/08 CRC-32 of the os_* sources: the build script sets it with -D; 0 = not set. */
#ifndef OS_SOD_STACK_CHKSUM
#define OS_SOD_STACK_CHKSUM 0u
#endif
/** 1018h/09 openSAFETY stack version, spec V1.5: major 1, minor 5 (5.6.4.8.3). */
#define OS_SOD_STACK_VERSION 0x0105u
/** Counters of object 1004h. */
#define OS_SOD_CTR_COUNT 14u

/** Role of the board; also stored in the slot header. */
typedef enum { OS_SOD_ROLE_DEVICE = 1, OS_SOD_ROLE_CONTROLLER = 2 } os_sod_role_t;

/** Identity record of one instance, flash, little endian. */
typedef struct {
    uint8_t udid[6];        /* 1019h */
    uint32_t serial;        /* 1018h/04 */
    uint32_t install_code;  /* application; never 0 */
    uint16_t device_id;      /* app; never 0 */
    uint32_t reset_refresh; /* 100Dh, time-base units */
    uint8_t reset_max;      /* 100Eh */
    uint8_t reserved;       /* 0 */
} os_sod_ident_t;

/** CMD record 6000h in host order (controller to device). */
typedef struct {
    uint16_t device_id;
    uint8_t flags;          /* b0 enable held, b1 stop this device, b2 stop all, b3 E-STOP */
    uint32_t install_code;
    uint8_t seq;
    uint8_t ct_hi;
} os_cmd_t;

/** STS record 6100h in host order (device to controller). */
typedef struct {
    uint16_t device_id;
    uint32_t install_code;
    uint8_t state;          /* device state code, FFh none */
    uint16_t fault_code;    /* FFFFh none */
    uint8_t echo_seq;
    uint8_t seq;
    uint8_t ct_hi;
} os_sts_t;

/** The 14 diagnosis counters of object 1004h, in sub-index order. */
typedef enum {
    OS_CTR_SFS_LENGTH = 0, OS_CTR_SFS_TOO_LONG, OS_CTR_SFS_FRAME_ID, OS_CTR_SFS_SADR_INVALID,
    OS_CTR_SFS_SDN_INVALID, OS_CTR_SFS_TADR_INVALID, OS_CTR_SFS_CRC1_INVALID,
    OS_CTR_SFS_CRC2_INVALID, OS_CTR_SFS_DATA, OS_CTR_CYC_REJECT, OS_CTR_CYC_ERROR,
    OS_CTR_ACYC_REJECT, OS_CTR_ACYC_RETRY, OS_CTR_COMMON
} os_ctr_t;

/** RAM state of one instance. */
typedef struct {
    os_cmd_t cmd[OS_SPDO_N_RX + OS_SPDO_N_TX]; /* records 6000h.. as native structs */
    os_sts_t sts[OS_SPDO_N_RX + OS_SPDO_N_TX];
    uint32_t ctr[OS_SOD_CTR_COUNT];          /* 1004h */
    uint32_t snap_crc;   /* CRC-32 of the os_snmt_params_t copy */
    uint32_t rx_seen;    /* bit k: Rx k loaded since the last os_sod_rx_safe (tests) */
    uint8_t err;         /* 1001h */
    uint8_t ok;          /* param_ok: last os_sod_verify result */
    uint8_t slot;        /* 0 or 1, the active slot; OS_SOD_SLOT_NONE = none */
    uint8_t pad;
    /* Additional fields: one os_sod_t per instance, an array of n handed to every call. */
    os_sn_t *sn;         /* bound SN instance (its p is the snapshot); NULL = none */
    uint32_t gen;        /* generation of the active slot */
    /* Walk cursor of os_sod_bg; used in element 0 only. */
    uint32_t next_us;    /* next walk start */
    uint32_t w_crc;      /* running slot CRC */
    uint16_t w_off;      /* bytes of the slot already walked */
    uint16_t total;      /* length of the active slot */
    uint8_t n;           /* instance count, copied to every element */
    uint8_t w_stage, w_inst, armed;
    uint8_t res;         /* os_sod_res_t of the last init or check of this instance */
    uint8_t skipped;     /* flash slots ignored by os_sod_init as damaged (see below) */
} os_sod_t;

/** Result of init, check and commissioning calls, returned to the tool. */
typedef enum {
    OS_SOD_OK = 0, OS_SOD_E_STATE, OS_SOD_E_SEQ, OS_SOD_E_LEN, OS_SOD_E_FORMAT,
    OS_SOD_E_VARIANT, OS_SOD_E_GEN, OS_SOD_E_CRC, OS_SOD_E_FIXED, OS_SOD_E_RANGE,
    OS_SOD_E_CROSS, OS_SOD_E_FLASH
} os_sod_res_t;

/** Commissioning write state, 12 bytes: next offset, running CRC, idle slot, total. */
typedef struct {
    uint32_t crc;
    uint16_t next_off, total;
    uint8_t slot, role, state, pad;
    uint8_t last[4];        /* the tool's last word (slot CRC), held back until the commit */
} os_sod_commit_t;

/** Start-up: pick the slot, verify, snapshot. Args: s, n instances, role. Returns: result. */
os_sod_res_t os_sod_init(os_sod_t *s, uint8_t n, os_sod_role_t role);
/**
 * Slots os_sod_init ignored because they failed their check (an interrupted or damaged write
 * newer or older than the active block): 0, 1 or 2. The application logs it and
 * the next commissioning write reuses the slot. Args: s (array base). Returns: count.
 */
uint8_t os_sod_slot_event(const os_sod_t *s);
/** Fill the os_snmt snapshot of instance i, once. Args: s, i, p. */
void os_sod_snmt_params(const os_sod_t *s, uint8_t i, os_snmt_params_t *p);
/** CONTROLLER: fill the SCM configuration from the remote records. Args: s, c. */
void os_sod_scm_cfg(const os_sod_t *s, os_scm_cfg_t *c);
/** Fill the os_spdo parameters of instance i. Args: s, i, p. */
void os_sod_spdo_params(const os_sod_t *s, uint8_t i, os_spdo_params_t *p);
/** Codec constants of instance i (objects 1200h/4 and /1). Args: s, i, c. */
void os_sod_frame_ctx(const os_sod_t *s, uint8_t i, os_frame_ctx_t *c);
/** Identity record of instance i (device ID, install code). Args: s, i, out. */
void os_sod_ident_get(const os_sod_t *s, uint8_t i, os_sod_ident_t *out);
/** Full verify at set_to_OP (one call). Returns: OS_SOD_OK or the first failure. */
os_sod_res_t os_sod_check_now(os_sod_t *s, uint8_t i);
/** Background re-check, one slice per pass. Args: s, now_us. */
void os_sod_bg(os_sod_t *s, uint32_t now_us);
/**
 * Unpack an Rx payload into the typed record (one place for byte order).
 * Args: s, i, rx index, pl payload, len its length. Returns: 1 on success, 0 on error.
 */
int os_sod_unpack(os_sod_t *s, uint8_t i, uint8_t rx, const uint8_t *pl, uint8_t len);
/** Pack a Tx record into a payload. Args: s, i, tx, pl. Returns: payload length, 0 on error. */
int os_sod_pack(const os_sod_t *s, uint8_t i, uint8_t tx, uint8_t *pl);
/** Load the object defaults (the safe state) into Rx record rx. Args: s, i, rx. */
void os_sod_rx_safe(os_sod_t *s, uint8_t i, uint8_t rx);
/** Typed CMD access. Args: s, i, k record, out. */
void os_sod_cmd_get(const os_sod_t *s, uint8_t i, uint8_t k, os_cmd_t *out);
/** Typed STS write. Args: s, i, k record, in. */
void os_sod_sts_set(os_sod_t *s, uint8_t i, uint8_t k, const os_sts_t *in);
/** Typed CMD write (CONTROLLER). Args: s, i, k record, in. */
void os_sod_cmd_set(os_sod_t *s, uint8_t i, uint8_t k, const os_cmd_t *in);
/** Typed STS read (CONTROLLER). Args: s, i, k record, out. */
void os_sod_sts_get(const os_sod_t *s, uint8_t i, uint8_t k, os_sts_t *out);
/** Count into a 1004h counter, saturating. Args: s, i, c. */
void os_sod_count(os_sod_t *s, uint8_t i, os_ctr_t c);
/** Set or clear bits of the error register 1001h. Args: s, i, mask, on. */
void os_sod_err_set(os_sod_t *s, uint8_t i, uint8_t mask, uint8_t on);
/**
 * Bus read for os_ssdo; never writes. Args: s, i, idx, sub, buf, len (in: capacity, out: size).
 * Returns: an SSDO abort code, 0 = ok.
 */
uint32_t os_sod_read(const os_sod_t *s, uint8_t i, uint16_t idx, uint8_t sub, uint8_t *buf,
                     uint8_t *len);
/** Begin a commissioning write. Args: c, role, total_len of the slot file. */
os_sod_res_t os_sod_commit_begin(os_sod_commit_t *c, os_sod_role_t role, uint16_t total_len);
/** Stream one chunk into the idle slot. Args: c, offset, p, n. */
os_sod_res_t os_sod_commit_chunk(os_sod_commit_t *c, uint16_t offset, const uint8_t *p,
                                 uint16_t n);
/** Read back, verify and write the commit word. Args: c. */
os_sod_res_t os_sod_commit_end(os_sod_commit_t *c);
/** Abort and erase the idle slot. Args: c. */
void os_sod_commit_abort(os_sod_commit_t *c);
/**
 * Tell the writer whether any SN instance is OPERATIONAL (1) or none is (0): while 1,
 * os_sod_commit_begin refuses with OS_SOD_E_STATE. Called by tfl.
 */
void os_sod_commit_lock(uint8_t any_op);
/**
 * Bind SN instance i (after os_snmt_sn_init): os_sod_bg and os_sod_check_now compare its
 * snapshot sn->p with flash and with a CRC taken now, and drop it to PRE-OP on a fault.
 * Args: s, i, sn.
 */
void os_sod_bind_sn(os_sod_t *s, uint8_t i, os_sn_t *sn);
/**
 * Does object idx/sub exist (any role)? Args: idx, sub. Returns: 0, or the SSDO abort code
 * 0x06020000 (no object) or 0x06090011 (no sub-index).
 */
uint32_t os_sod_exists(uint16_t idx, uint8_t sub);

#endif /* OS_SOD_H */
