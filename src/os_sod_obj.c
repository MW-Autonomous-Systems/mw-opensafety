/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_sod_obj.c: the static object dictionary: the descriptor table, the existence test and the
 * bus read os_sod_read (there is no write,. Values come from the commissioned image,
 * the identity record, constants of the build, or run-time state.
 *
 * With one SPDO pair per node the second set 1401h, 1801h, 1C01h,
 * C001h, 6001h and 6101h does not exist: it answers "no object".
 */
#include "os_ssdo.h"
#include "os_sod_priv.h"

/* Index of the object families with their own sub-index rules. */
#define IDX_CTR 0x1004u
#define IDX_RXMAP 0x1800u
#define IDX_TXMAP 0xC000u
#define IDX_CMD 0x6000u
#define IDX_STS 0x6100u
#define CTR_SUB_FIRST 1u
#define REC_SUB_MAX 7u
#define REC_PAYLOAD_MAX 12u
#define BASE_MAJOR_SHIFT 16u

/** Where the value of a row comes from. */
typedef enum { S_K = 0, S_IMG, S_IMGTX, S_ID, S_DOM, S_RT, S_CTR, S_REC } src_t;
/** Run-time values, argument of S_RT. */
enum { RT_ERR = 0, RT_VENDOR, RT_PRODUCT, RT_REV, RT_FWCRC, RT_STACK };

typedef struct {
    uint16_t idx;
    uint8_t sub, len, src;
    uint16_t arg;
} row_t;

/** A located value: where it is and how long. */
typedef struct {
    uint8_t len, src;
    uint16_t arg;
} loc_t;

/** Offset and length of the fields of CMD and STS in the payload, indexed by sub-index - 1. */
typedef struct {
    uint8_t off, len;
} fld_t;
static const fld_t fld_cmd[OS_MAP_CMD_N] = {{0u, 2u}, {2u, 1u}, {3u, 4u}, {7u, 1u}, {8u, 1u}};
static const fld_t fld_sts[OS_MAP_STS_N] = {{0u, 2u}, {2u, 4u}, {6u, 1u}, {7u, 2u},
                                          {9u, 1u}, {10u, 1u}, {11u, 1u}};

#define RX(sub, l, off) {0x1400u, (sub), (l), S_IMG, (uint16_t)(OS_IMG_RX + (off))}
#define TX(sub, l, off) {0x1C00u, (sub), (l), S_IMGTX, (off)}
static const row_t rows[] = {
    {0x1001u, 0u, 1u, S_RT, RT_ERR},
    {IDX_CTR, 0u, 1u, S_K, OS_SOD_CTR_COUNT},
    {0x100Cu, 0u, 1u, S_K, 2u},
    {0x100Cu, 1u, 4u, S_IMG, OS_IMG_GUARD},
    {0x100Cu, 2u, 1u, S_IMG, OS_IMG_LIFE},
    {0x100Du, 0u, 4u, S_ID, OS_SOD_ID_RESET_REF},
    {0x100Eu, 0u, 1u, S_ID, OS_SOD_ID_RESET_MAX},
    {0x1018u, 0u, 1u, S_K, 9u},
    {0x1018u, 1u, 4u, S_RT, RT_VENDOR},
    {0x1018u, 2u, 4u, S_RT, RT_PRODUCT},
    {0x1018u, 3u, 4u, S_RT, RT_REV},
    {0x1018u, 4u, 4u, S_ID, OS_SOD_ID_SERIAL},
    {0x1018u, 5u, 4u, S_RT, RT_FWCRC},
    {0x1018u, 6u, OS_SOD_DOM_LEN, S_DOM, 0u},
    {0x1018u, 7u, 4u, S_DOM, 0u},
    {0x1018u, 8u, 4u, S_RT, RT_STACK},
    {0x1018u, 9u, 2u, S_K, OS_SOD_STACK_VERSION},
    {0x1019u, 0u, OS_FRAME_UDID_LEN, S_ID, OS_SOD_ID_UDID},
    {0x1200u, 0u, 1u, S_K, 4u},
    {0x1200u, 1u, 2u, S_IMG, OS_IMG_SDN},
    {0x1200u, 2u, 2u, S_IMG, OS_IMG_SCM_SADR},
    {0x1200u, 3u, 1u, S_IMG, OS_IMG_BASE},
    {0x1200u, 4u, OS_FRAME_UDID_LEN, S_IMG, OS_IMG_SCM_UDID},
    {0x1400u, 0u, 1u, S_K, 12u},
    RX(1u, 2u, OS_RX_SADR), RX(2u, 4u, OS_RX_SCT), RX(3u, 1u, OS_RX_M),
    RX(4u, 4u, OS_RX_TDTREQ), RX(5u, 4u, OS_RX_TDSYNC), RX(6u, 2u, OS_RX_MINTS),
    RX(7u, 2u, OS_RX_MAXTS), RX(8u, 2u, OS_RX_MINSP), RX(9u, 2u, OS_RX_MAXSP),
    RX(10u, 2u, OS_RX_BEST), RX(11u, 4u, OS_RX_CYCLE), RX(12u, 2u, OS_RX_TXNO),
    {0x1C00u, 0u, 1u, S_K, 3u},
    TX(1u, 2u, OS_TX_SADR), TX(2u, 2u, OS_TX_REFRESH), TX(3u, 1u, OS_TX_NTRES),
};
#define ROW_N (sizeof rows / sizeof rows[0])

/** Mapping object: sub 0 is the count, sub k the k-th entry. */
static uint32_t locate_map(uint16_t idx, uint8_t sub, loc_t *l)
{
    uint8_t rx = (idx == IDX_RXMAP);
    uint8_t device = (OS_SOD_BUILD_ROLE == OS_SOD_ROLE_DEVICE);
    /* Rx of DEVICE and Tx of CONTROLLER: CMD */
    uint8_t cnt = (rx == device) ? OS_MAP_CMD_N : OS_MAP_STS_N;
    uint16_t base = rx ? OS_IMG_MAP_RX : os_sod_img_txmap(OS_SOD_BUILD_ROLE);
    if (sub > cnt) {
        return OS_SSDO_ABORT_NO_SUBINDEX;
    }
    l->src = S_IMG;
    l->len = sub == 0u ? 1u : OS_MAP_ENT;
    l->arg = sub == 0u ? base : (uint16_t)(base + 1u + OS_MAP_ENT * (uint16_t)(sub - 1u));
    return 0u;
}

/** Application record 6000h (CMD) or 6100h (STS). */
static uint32_t locate_rec(uint16_t idx, uint8_t sub, loc_t *l)
{
    uint8_t cmd = (idx == IDX_CMD);
    uint8_t cnt = cmd ? OS_MAP_CMD_N : OS_MAP_STS_N;
    if (sub > cnt) {
        return OS_SSDO_ABORT_NO_SUBINDEX;
    }
    if (sub == 0u) {
        l->src = S_K;
        l->len = 1u;
        l->arg = cnt;
        return 0u;
    }
    l->src = S_REC;
    l->len = cmd ? fld_cmd[sub - 1u].len : fld_sts[sub - 1u].len;
    /* arg: bit 8 tells CMD (1) or STS (0), low byte is the payload offset */
    l->arg = (uint16_t)((cmd ? 0x100u : 0u) |
                        (cmd ? fld_cmd[sub - 1u].off : fld_sts[sub - 1u].off));
    return 0u;
}

/** Plain table lookup. */
static uint32_t locate_row(uint16_t idx, uint8_t sub, loc_t *l)
{
    uint8_t k;
    uint8_t idx_seen = 0u;
    for (k = 0u; k < ROW_N; k++) {
        if (rows[k].idx == idx) {
            idx_seen = 1u;
            if (rows[k].sub == sub) {
                l->len = rows[k].len;
                l->src = rows[k].src;
                l->arg = rows[k].arg;
                if (l->src == S_IMGTX) {
                    l->src = S_IMG;
                    l->arg = (uint16_t)(l->arg + os_sod_img_tx(OS_SOD_BUILD_ROLE));
                }
                return 0u;
            }
        }
    }
    return idx_seen != 0u ? OS_SSDO_ABORT_NO_SUBINDEX : OS_SSDO_ABORT_NO_OBJECT;
}

/** Find an object. Returns: 0 or the abort code. */
static uint32_t locate(uint16_t idx, uint8_t sub, loc_t *l)
{
    if (idx == IDX_CTR && sub >= CTR_SUB_FIRST && sub <= OS_SOD_CTR_COUNT) {
        l->src = S_CTR;
        l->len = 4u;
        l->arg = (uint16_t)(sub - CTR_SUB_FIRST);
        return 0u;
    }
    if (idx == IDX_RXMAP || idx == IDX_TXMAP) {
        return locate_map(idx, sub, l);
    }
    if (idx == IDX_CMD || idx == IDX_STS) {
        return locate_rec(idx, sub, l);
    }
    return locate_row(idx, sub, l);
}

uint32_t os_sod_exists(uint16_t idx, uint8_t sub)
{
    loc_t l;
    return locate(idx, sub, &l);
}

/** Run-time value to little endian bytes. */
static void put_rt(const os_sod_t *s, uint8_t i, uint16_t what, uint8_t *buf)
{
    uint32_t v;
    switch (what) {
    case RT_ERR: v = s[i].err; break;
    case RT_VENDOR: v = OS_SOD_VENDOR_ID; break;
    case RT_PRODUCT:
        v = OS_SOD_BUILD_ROLE == OS_SOD_ROLE_DEVICE ? OS_SOD_PRODUCT_DEVICE
                                                    : OS_SOD_PRODUCT_CONTROLLER;
        break;
    case RT_REV: v = ((uint32_t)OS_SOD_REV_MAJOR << BASE_MAJOR_SHIFT) | OS_SOD_REV_MINOR; break;
    case RT_FWCRC: v = os_hw_fw_crc(); break;
    default: v = OS_SOD_STACK_CHKSUM; break;
    }
    os_put_u32(buf, v);
}

/** Copy the located value into buf (little endian). Returns: 0 or an abort code. */
static uint32_t fetch(const os_sod_t *s, uint8_t i, const loc_t *l, uint8_t *buf)
{
    os_sod_view_t v;
    uint8_t tmp[REC_PAYLOAD_MAX];
    uint8_t k;
    const uint8_t *src = tmp;
    if (l->src == S_K) {
        os_put_u16(tmp, l->arg);
    } else if (l->src == S_RT) {
        put_rt(s, i, l->arg, tmp);
    } else if (l->src == S_CTR) {
        os_put_u32(tmp, s[i].ctr[l->arg]);
    } else if (l->src == S_REC) {
        if ((l->arg & 0x100u) != 0u) {
            os_sod_cmd_pack(&s[i].cmd[0], tmp);
        } else {
            os_sod_sts_pack(&s[i].sts[0], tmp);
        }
        src = &tmp[l->arg & 0xFFu];
    } else {
        /* S_IMG, S_ID, S_DOM: they depend on the block; refuse unless it verified */
        if (s[i].ok == 0u ||
            os_sod_view_load(s[i].slot, OS_SOD_BUILD_ROLE, i, &v) != OS_SOD_OK) {
            return OS_SSDO_ABORT_DEVICE_STATE;
        }
        src = l->src == S_IMG ? &v.img[l->arg] : (l->src == S_ID ? &v.id[l->arg] : &v.dom[l->arg]);
        for (k = 0u; k < l->len; k++) {
            buf[k] = src[k];
        }
        return 0u;
    }
    for (k = 0u; k < l->len; k++) {
        buf[k] = src[k];
    }
    return 0u;
}

uint32_t os_sod_read(const os_sod_t *s, uint8_t i, uint16_t idx, uint8_t sub, uint8_t *buf,
                     uint8_t *len)
{
    loc_t l;
    uint32_t ac;
    if (i >= OS_SOD_INST) {
        return OS_SSDO_ABORT_NO_OBJECT;
    }
    ac = locate(idx, sub, &l);
    if (ac != 0u) {
        return ac;
    }
    if (*len < l.len) {
        return OS_SSDO_ABORT_UNSUPPORTED; /* value larger than the caller's frame can carry */
    }
    ac = fetch(s, i, &l, buf);
    if (ac == 0u) {
        *len = l.len;
    }
    return ac;
}
