/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_ssdo.c: the minimal SSDO server: Upload Initiate (expedited read) and aborts; every
 * download is refused (the bus never writes the SOD). No segments, no client, no slim upload.
 *
 * One call serves one request: the only state is the last request number and client, kept to
 * count a repeated request and answer it again (a read has no side effect, so nothing is cached).
 * The rate limit (OS_SSDO_MAX_PER_FRAME requests per frame period) belongs to os_port, which
 * drops the rest of the receive buffer; this module answers every request it is given.
 */
#include "os_ssdo.h"

#define CMD_ABORT 0x04u        /* SACmd: abort from the client */
#define CMD_UPLOAD 0x20u       /* Upload Initiate */
#define CMD_UPLOAD_PRE 0x22u   /* Upload Initiate with preload bit (ignored,*/
#define CMD_DOWNLOAD 0x21u     /* Download Initiate */
#define CMD_DOWNLOAD_PRE 0x23u
#define CMD_DOWNLOAD_EXP 0x29u /* expedited download variants */
#define CMD_DOWNLOAD_EXP_PRE 0x2Bu
#define REQ_LEN_UPLOAD 4u      /* command, index (2), sub-index */
#define ABORT_LEN 8u           /* command, index, sub-index, abort code (4) */
#define DB_CMD 0u
#define DB_IDX 1u
#define DB_SUB 3u
#define DB_VAL 4u
#define SANO_NONE 0u

#ifdef OS_HOST_TEST
uint8_t os_ssdo_test_enabled = OS_SSDO_ENABLED;
#define SSDO_ON (os_ssdo_test_enabled != 0u)
#else
#define SSDO_ON (OS_SSDO_ENABLED != 0u)
#endif

OS_STATIC_ASSERT(OS_SSDO_VALUE_MAX <= 236u, "value limit is the spec expedited limit");

/** Echo of the request's index and sub-index, or zeros if the request is shorter than 4 bytes. */
typedef struct {
    uint16_t idx;
    uint8_t sub;
} addr_t;

/** Start a reply frame for request rx. Args: rx, own_sadr, slim, tx out. */
static void reply_head(const os_frame_t *rx, uint16_t own_sadr, uint8_t slim, os_frame_t *tx)
{
    uint8_t k;
    tx->adr = rx->tadr;
    tx->tadr = own_sadr;
    tx->sdn = rx->sdn;
    tx->ct = rx->ct;
    tx->id6 = slim != 0u ? OS_SSDO_ID_RSP_SLIM : OS_SSDO_ID_RSP;
    tx->tr = 0u;
    tx->cls = (uint8_t)OS_FT_SSDO_RSP;
    for (k = 0u; k < OS_FRAME_PAYLOAD_MAX; k++) {
        tx->db[k] = 0u;
    }
}

/** Abort frame: LE 8, command 04h, index, sub-index, abort code (little endian). */
static void make_abort(const os_frame_t *rx, uint16_t own_sadr, uint8_t slim, const addr_t *a,
                       uint32_t code, os_frame_t *tx)
{
    reply_head(rx, own_sadr, slim, tx);
    tx->le = ABORT_LEN;
    tx->db[DB_CMD] = CMD_ABORT;
    os_put_u16(&tx->db[DB_IDX], a->idx);
    tx->db[DB_SUB] = a->sub;
    os_put_u32(&tx->db[DB_VAL], code);
}

/** Upload Initiate response: LE = 4 + value length, command 20h, index echo, value. */
static void make_upload(const os_frame_t *rx, uint16_t own_sadr, const addr_t *a,
                        const uint8_t *val, uint8_t n, os_frame_t *tx)
{
    uint8_t k;
    reply_head(rx, own_sadr, 0u, tx);
    tx->le = (uint8_t)(REQ_LEN_UPLOAD + n);
    tx->db[DB_CMD] = CMD_UPLOAD;
    os_put_u16(&tx->db[DB_IDX], a->idx);
    tx->db[DB_SUB] = a->sub;
    for (k = 0u; k < n; k++) {
        tx->db[DB_VAL + k] = val[k];
    }
}

/** Upload of the addressed object. Returns: 1 (a reply is always due). */
static int do_upload(const os_sod_t *sod, uint8_t i, uint16_t own_sadr, const os_frame_t *rx,
                     const addr_t *a, uint8_t slim, os_frame_t *tx)
{
    uint8_t val[OS_SSDO_VALUE_MAX];
    uint8_t n = OS_SSDO_VALUE_MAX;
    if (slim != 0u) {
        make_abort(rx, own_sadr, slim, a, OS_SSDO_ABORT_UNSUPPORTED, tx); /* no slim upload */
    } else if (rx->le != REQ_LEN_UPLOAD) {
        make_abort(rx, own_sadr, slim, a, OS_SSDO_ABORT_LEN_MISMATCH, tx);
    } else {
        uint32_t ac = os_sod_read(sod, i, a->idx, a->sub, val, &n);
        if (ac != 0u) {
            make_abort(rx, own_sadr, slim, a, ac, tx);
        } else {
            make_upload(rx, own_sadr, a, val, n, tx);
        }
    }
    return 1;
}

/** Download: every object is read-only on the bus. */
static int do_download(uint16_t own_sadr, const os_frame_t *rx, const addr_t *a, uint8_t slim,
                       os_frame_t *tx)
{
    uint32_t ac = os_sod_exists(a->idx, a->sub);
    make_abort(rx, own_sadr, slim, a, ac != 0u ? ac : OS_SSDO_ABORT_READ_ONLY, tx);
    return 1;
}

int os_ssdo_rx(os_ssdo_t *z, os_sod_t *sod, uint8_t i, uint16_t own_sadr, const os_frame_t *rx,
               os_frame_t *tx, os_sn_state_t st)
{
    uint8_t slim = (uint8_t)(rx->id6 == OS_SSDO_ID_REQ_SLIM);
    uint8_t cmd = rx->le >= 1u ? rx->db[DB_CMD] : 0xFFu;
    addr_t a = {0u, 0u};
    if (st == OS_SN_INIT || !SSDO_ON || rx->adr != own_sadr || cmd == CMD_ABORT) {
        os_sod_count(sod, i, OS_CTR_ACYC_REJECT); /* ignored: INIT, switched off, other node */
        return 0;
    }
    if (rx->le >= REQ_LEN_UPLOAD) {
        a.idx = os_get_u16(&rx->db[DB_IDX]);
        a.sub = rx->db[DB_SUB];
    }
    if (z->have != 0u && z->last_sano == rx->ct && z->last_client == rx->tadr) {
        os_sod_count(sod, i, OS_CTR_ACYC_RETRY); /* a repeat gets the same answer again */
    }
    z->last_sano = rx->ct;
    z->last_client = rx->tadr;
    z->have = 1u;
    if (rx->ct == SANO_NONE) {
        make_abort(rx, own_sadr, slim, &a, OS_SSDO_ABORT_SEQ_INVALID, tx);
        return 1;
    }
    if (cmd == CMD_UPLOAD || cmd == CMD_UPLOAD_PRE) {
        return do_upload(sod, i, own_sadr, rx, &a, slim, tx);
    }
    if (cmd == CMD_DOWNLOAD || cmd == CMD_DOWNLOAD_PRE || cmd == CMD_DOWNLOAD_EXP ||
        cmd == CMD_DOWNLOAD_EXP_PRE) {
        return do_download(own_sadr, rx, &a, slim, tx);
    }
    make_abort(rx, own_sadr, slim, &a, OS_SSDO_ABORT_CMD_UNKNOWN, tx);
    return 1;
}
