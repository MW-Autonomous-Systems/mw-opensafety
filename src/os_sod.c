/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_sod.c: start-up of the static object dictionary and the typed snapshots the other modules
 * take once: os_snmt parameters, SCM records, os_spdo parameters, codec constants, identity.
 *
 * One os_sod_t per instance: every call takes the array base `s` and the instance index i.
 * The values are read from the active flash slot on demand (never kept in RAM); the snapshots
 * are plain copies made once after os_sod_init.
 */
#include "os_sod_priv.h"

#define N_MIN 1u
#define SAT_US 0x7FFFFFFFul /* largest interval os_snmt accepts: OS_TIME_REACHED needs < 2^31 */
#define MS_TO_US OS_US_PER_MS

/** Fetch instance i of the active slot into v. Returns: 1 if it was read. */
static uint8_t load(const os_sod_t *s, uint8_t i, os_sod_view_t *v)
{
    return (uint8_t)(i < OS_SOD_INST && s[i].slot != OS_SOD_SLOT_NONE &&
                     os_sod_view_load(s[i].slot, OS_SOD_BUILD_ROLE, i, v) == OS_SOD_OK);
}

/** Time-base units to microseconds, saturated at 2^31 - 1. */
static uint32_t sat_us(uint32_t units)
{
    uint64_t us = (uint64_t)units * OS_SOD_CT_US_FACTOR;
    return us > SAT_US ? (uint32_t)SAT_US : (uint32_t)us;
}

/** Copy n bytes. */
static void cpy(uint8_t *d, const uint8_t *src, uint8_t n)
{
    uint8_t k;
    for (k = 0u; k < n; k++) {
        d[k] = src[k];
    }
}

/**
 * Header, count and full verify of one slot. Args: slot, role, n, gen/total out, readable out
 * (1 if header and count are right, so the slot can be read for diagnosis even if the verify
 * fails).
 */
static os_sod_res_t try_slot(uint8_t slot, os_sod_role_t role, uint8_t n, uint32_t *gen,
                             uint16_t *total, uint8_t *readable)
{
    uint8_t hn = 0u;
    os_sod_res_t r = os_sod_hdr_check(slot, role, &hn, gen, total);
    if (r == OS_SOD_OK && hn != n) {
        r = OS_SOD_E_FORMAT;
    }
    *readable = (uint8_t)(r == OS_SOD_OK);
    return r == OS_SOD_OK ? os_sod_verify_slot(slot, role, n) : r;
}

/**
 * Pick the active slot: the newest one whose slot CRC and full check pass (a refused
 * or interrupted write leaves the old block in force). A newer slot that fails is
 * ignored and counted. Args: role, n, slot/gen/total out, skipped out. Returns: result of the
 * first candidate if none passes; *sel is 1 if a slot was readable for diagnosis.
 */
static os_sod_res_t pick(os_sod_role_t role, uint8_t n, uint8_t *slot, uint32_t *gen,
                         uint16_t *total, uint8_t *skipped, uint8_t *sel)
{
    os_sod_scan_t sc;
    uint8_t second = 0u;
    uint8_t any;
    os_sod_res_t r = os_sod_scan(&sc);
    if (r != OS_SOD_OK) {
        return r;
    }
    *skipped = (uint8_t)(sc.damaged[0] + sc.damaged[1]);
    any = os_sod_newest(&sc, slot);
    if (os_sod_newest_valid(&sc, slot) == 0u) {
        return any != 0u ? OS_SOD_E_CRC : OS_SOD_E_FORMAT; /* damaged, or never commissioned */
    }
    r = try_slot(*slot, role, n, gen, total, sel);
    if (r != OS_SOD_OK && r != OS_SOD_E_FLASH) {
        sc.valid[*slot] = 0u; /* the older valid slot, if any, becomes the candidate */
        if (os_sod_newest_valid(&sc, &second) != 0u) {
            uint32_t g2 = 0u;
            uint16_t t2 = 0u;
            uint8_t sel2 = 0u;
            if (try_slot(second, role, n, &g2, &t2, &sel2) == OS_SOD_OK) {
                *slot = second;
                *gen = g2;
                *total = t2;
                *sel = 1u;
                *skipped = (uint8_t)(*skipped + 1u);
                r = OS_SOD_OK;
            }
        }
    }
    return r;
}

os_sod_res_t os_sod_init(os_sod_t *s, uint8_t n, os_sod_role_t role)
{
    uint8_t slot = 0u;
    uint8_t sel = 0u;
    uint8_t skipped = 0u;
    uint16_t total = 0u;
    uint32_t gen = 0u;
    os_sod_res_t r;
    uint8_t i;
    if (n < N_MIN || n > OS_SOD_INST || role != OS_SOD_BUILD_ROLE) {
        return OS_SOD_E_VARIANT;
    }
    for (i = 0u; i < n; i++) {
        os_sod_zero(&s[i], (uint16_t)sizeof s[i]);
        s[i].slot = OS_SOD_SLOT_NONE;
        s[i].n = n;
        os_sod_defaults(s, i);
    }
    r = pick(role, n, &slot, &gen, &total, &skipped, &sel);
    for (i = 0u; i < n; i++) {
        s[i].res = (uint8_t)r;
        s[i].ok = (uint8_t)(r == OS_SOD_OK);
        s[i].slot = sel != 0u ? slot : OS_SOD_SLOT_NONE;
        s[i].gen = gen;
        s[i].total = total;
        s[i].skipped = skipped;
    }
    return r;
}

void os_sod_view_snmt(const os_sod_view_t *v, uint8_t ok, os_snmt_params_t *p)
{
    uint16_t tx = os_sod_img_tx(OS_SOD_BUILD_ROLE);
    os_sod_zero(p, (uint16_t)sizeof *p);
    cpy(p->udid, &v->id[OS_SOD_ID_UDID], OS_FRAME_UDID_LEN);
    cpy(p->scm_udid, &v->img[OS_IMG_SCM_UDID], OS_FRAME_UDID_LEN);
    p->sadr = os_get_u16(&v->img[tx + OS_TX_SADR]);
    p->scm_sadr = os_get_u16(&v->img[OS_IMG_SCM_SADR]);
    p->sdn = os_get_u16(&v->img[OS_IMG_SDN]);
    /* tx2_sadr and tx2_spdo_no stay 0: one Tx SPDO per node */
    p->guard_time_us = sat_us(os_get_u32(&v->img[OS_IMG_GUARD]));
    p->reset_refresh_us = sat_us(os_get_u32(&v->id[OS_SOD_ID_RESET_REF]));
    p->param_ts = os_get_u32(v->dom);
    p->life_factor = v->img[OS_IMG_LIFE];
    p->reset_max_retries = v->id[OS_SOD_ID_RESET_MAX];
    p->param_ok = ok;
}

void os_sod_snmt_params(const os_sod_t *s, uint8_t i, os_snmt_params_t *p)
{
    os_sod_view_t v;
    if (load(s, i, &v) != 0u) {
        os_sod_view_snmt(&v, s[i].ok, p);
    } else {
        os_sod_zero(p, (uint16_t)sizeof *p); /* param_ok 0: the node stays in PRE-OP */
    }
}

void os_sod_scm_cfg(const os_sod_t *s, os_scm_cfg_t *c)
{
    os_sod_zero(c, (uint16_t)sizeof *c);
    c->resp_timeout_us = OS_SNMT_RESPONSE_TIMEOUT_MS * MS_TO_US;
    c->busy_retry_us = OS_SNMT_BUSY_RETRY_MS * MS_TO_US;
    c->request_retries = OS_SNMT_REQUEST_RETRIES;
    c->guard_miss_max = OS_SNMT_GUARD_MISS_MAX;
    c->busy_max = OS_SNMT_BUSY_MAX;
#if OS_SNMT_WITH_SCM
    {
        os_sod_view_t v;
        uint8_t k;
        for (k = 0u; k < OS_SCM_REMOTE_MAX && load(s, k, &v) != 0u; k++) {
            os_scm_remote_t *d = &c->remote[k];
            cpy(d->udid, &v.rem[OS_SOD_REM_UDID], OS_FRAME_UDID_LEN);
            d->sadr = os_get_u16(&v.rem[OS_SOD_REM_SADR]);
            d->tx2_sadr = os_get_u16(&v.rem[OS_SOD_REM_TX2]);
            d->tx2_spdo_no = os_get_u16(&v.rem[OS_SOD_REM_TX2NO]);
            d->param_ts = os_get_u32(&v.rem[OS_SOD_REM_TS]);
            if (k == 0u) { /* the common values are those of instance 0 */
                c->guard_time_us = sat_us(os_get_u32(&v.img[OS_IMG_GUARD]));
                c->life_factor = v.img[OS_IMG_LIFE];
                c->sdn = os_get_u16(&v.img[OS_IMG_SDN]);
                cpy(c->scm_udid, &v.img[OS_IMG_SCM_UDID], OS_FRAME_UDID_LEN);
            }
            c->n_remote = (uint8_t)(k + 1u);
        }
    }
#else
    (void)s; /* the DEVICE has no SCM role: an empty record list */
#endif
}

void os_sod_spdo_params(const os_sod_t *s, uint8_t i, os_spdo_params_t *p)
{
    os_sod_view_t v;
    const uint8_t *r = &v.img[OS_IMG_RX];
    const uint8_t *t;
    os_sod_zero(p, (uint16_t)sizeof *p);
    if (load(s, i, &v) == 0u) {
        return; /* all zero: SADR 0 keeps both SPDO inactive */
    }
    t = &v.img[os_sod_img_tx(OS_SOD_BUILD_ROLE)];
    p->tx[0].sadr = os_get_u16(&t[OS_TX_SADR]);
    p->tx[0].refresh_ct = os_get_u16(&t[OS_TX_REFRESH]);
    p->tx[0].n_tres = t[OS_TX_NTRES];
    p->rx[0].sct_ct = os_get_u32(&r[OS_RX_SCT]);
    p->rx[0].td_ct = os_get_u32(&r[OS_RX_TDTREQ]);
    p->rx[0].ts_ct = os_get_u32(&r[OS_RX_TDSYNC]);
    p->rx[0].cycle_ct = os_get_u32(&r[OS_RX_CYCLE]);
    p->rx[0].sadr = os_get_u16(&r[OS_RX_SADR]);
    p->rx[0].min_ts = os_get_u16(&r[OS_RX_MINTS]);
    p->rx[0].max_ts = os_get_u16(&r[OS_RX_MAXTS]);
    p->rx[0].min_spdo = os_get_u16(&r[OS_RX_MINSP]);
    p->rx[0].max_spdo = os_get_u16(&r[OS_RX_MAXSP]);
    p->rx[0].best_case = os_get_u16(&r[OS_RX_BEST]);
    p->rx[0].ct_age_max = (uint16_t)OS_SPDO_CT_AGE_MAX_CT;
    p->rx[0].m = r[OS_RX_M];
    p->rx[0].tx_no = (uint8_t)(os_get_u16(&r[OS_RX_TXNO]) - OS_SOD_TXNO); /* 0 based index */
    p->rx[0].seq_window = v.img[OS_IMG_SEQ_W];
    p->rx[0].confirm_frames = v.img[OS_IMG_CONFIRM];
    p->safe_image[0] = os_sod_safe_app();
    if (OS_SOD_BUILD_ROLE == OS_SOD_ROLE_DEVICE) {
        p->tx[0].payload_len = OS_SPDO_PAYLOAD_STS;
        p->rx[0].payload_len = OS_SPDO_PAYLOAD_CMD;
    } else {
        p->tx[0].payload_len = OS_SPDO_PAYLOAD_CMD;
        p->rx[0].payload_len = OS_SPDO_PAYLOAD_STS;
    }
}

void os_sod_frame_ctx(const os_sod_t *s, uint8_t i, os_frame_ctx_t *c)
{
    os_sod_view_t v;
    os_sod_zero(c, (uint16_t)sizeof *c);
    if (load(s, i, &v) != 0u) {
        cpy(c->scm_udid, &v.img[OS_IMG_SCM_UDID], OS_FRAME_UDID_LEN);
        c->sdn_expect = os_get_u16(&v.img[OS_IMG_SDN]);
    }
}

void os_sod_ident_get(const os_sod_t *s, uint8_t i, os_sod_ident_t *out)
{
    os_sod_view_t v;
    os_sod_zero(out, (uint16_t)sizeof *out);
    if (load(s, i, &v) != 0u) {
        cpy(out->udid, &v.id[OS_SOD_ID_UDID], OS_FRAME_UDID_LEN);
        out->serial = os_get_u32(&v.id[OS_SOD_ID_SERIAL]);
        out->install_code = os_get_u32(&v.id[OS_SOD_ID_INSTALL]);
        out->device_id = os_get_u16(&v.id[OS_SOD_ID_DEVICE]);
        out->reset_refresh = os_get_u32(&v.id[OS_SOD_ID_RESET_REF]);
        out->reset_max = v.id[OS_SOD_ID_RESET_MAX];
    }
}

uint8_t os_sod_slot_event(const os_sod_t *s) { return s[0].skipped; }
