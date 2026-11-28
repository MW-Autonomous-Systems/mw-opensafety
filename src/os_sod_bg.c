/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_sod_bg.c: the checks after start-up: the full check at set_to_OP (os_sod_check_now) and the
 * background walk (os_sod_bg) that re-reads the active slot in slices and compares the snapshot
 * of each bound SN instance with flash and with the CRC taken when it was bound.
 *
 * Walk: one slice of at most OS_SOD_RECHECK_BYTES_PER_PASS bytes of the slot CRC per call, then
 * one call per instance for the snapshot, then idle for OS_SOD_RECHECK_PERIOD_MS. It never
 * waits and never allocates. Reading the whole slot (not only the image) covers the header, the
 * identity records and the domains too, a wider net than an image-only walk.
 * The cursor lives in element 0 of the array.
 */
#include "os_sod_priv.h"

#define STAGE_IDLE 0u
#define STAGE_SLOT 1u
#define STAGE_INST 2u
#define FAIL_GROUP 2u    /* SN_FAIL group of a parameter fault (os_snmt 2.6) */
#define FAIL_CODE 1u     /* SN_FAIL code: parameter block check failed in operation */
#define ERR_MFR 0x80u    /* 1001h bit 7 manufacturer specific: parameter fault */
#define PERIOD_US (OS_SOD_RECHECK_PERIOD_MS * OS_US_PER_MS)

/** Write a u16 at *b and advance. */
static void w16(uint8_t **b, uint16_t v)
{
    os_put_u16(*b, v);
    *b += sizeof(uint16_t);
}

/** Write a u32 at *b and advance. */
static void w32(uint8_t **b, uint32_t v)
{
    os_put_u32(*b, v);
    *b += sizeof(uint32_t);
}

/** Wire image of a snapshot, byte order fixed (no padding, no struct bytes). */
static void snap_wire(const os_snmt_params_t *p, uint8_t *out)
{
    uint8_t *b = out;
    uint8_t k;
    for (k = 0u; k < OS_FRAME_UDID_LEN; k++) {
        *b++ = p->udid[k];
    }
    for (k = 0u; k < OS_FRAME_UDID_LEN; k++) {
        *b++ = p->scm_udid[k];
    }
    w16(&b, p->sadr);
    w16(&b, p->scm_sadr);
    w16(&b, p->sdn);
    w16(&b, p->tx2_sadr);
    w16(&b, p->tx2_spdo_no);
    w32(&b, p->guard_time_us);
    w32(&b, p->reset_refresh_us);
    w32(&b, p->param_ts);
    *b++ = p->life_factor;
    *b++ = p->reset_max_retries;
    *b = p->param_ok;
}

uint32_t os_sod_snap_crc(const os_snmt_params_t *p)
{
    uint8_t b[OS_SOD_SNAP_LEN];
    snap_wire(p, b);
    return os_crc32(0u, b, OS_SOD_SNAP_LEN);
}

uint8_t os_sod_snap_equal(const os_snmt_params_t *a, const os_snmt_params_t *b)
{
    uint8_t x[OS_SOD_SNAP_LEN];
    uint8_t y[OS_SOD_SNAP_LEN];
    uint8_t k;
    snap_wire(a, x);
    snap_wire(b, y);
    for (k = 0u; k < OS_SOD_SNAP_LEN; k++) {
        if (x[k] != y[k]) {
            return 0u;
        }
    }
    return 1u;
}

void os_sod_fault(os_sod_t *s, uint8_t i, os_sod_res_t r, uint8_t force)
{
    s[i].ok = 0u;
    s[i].res = (uint8_t)r;
    os_sod_err_set(s, i, ERR_MFR, 1u);
    if (force != 0u && s[i].sn != NULL) {
        os_snmt_sn_force_preop(s[i].sn, FAIL_GROUP, FAIL_CODE);
    }
}

void os_sod_bind_sn(os_sod_t *s, uint8_t i, os_sn_t *sn)
{
    if (i >= OS_SOD_INST) {
        return;
    }
    s[i].sn = sn;
    s[i].snap_crc = (sn != NULL && sn->p != NULL) ? os_sod_snap_crc(sn->p) : 0u;
}

/** The bound snapshot of instance i against the CRC taken at binding and against flash. */
static os_sod_res_t snap_check(const os_sod_t *s, uint8_t i, const os_sod_view_t *v)
{
    os_snmt_params_t q;
    const os_snmt_params_t *p = s[i].sn != NULL ? s[i].sn->p : NULL;
    if (p == NULL) {
        return OS_SOD_OK;
    }
    if (os_sod_snap_crc(p) != s[i].snap_crc) {
        return OS_SOD_E_CRC; /* the RAM copy changed */
    }
    os_sod_view_snmt(v, 1u, &q);
    return os_sod_snap_equal(p, &q) != 0u ? OS_SOD_OK : OS_SOD_E_CRC; /* flash changed */
}

os_sod_res_t os_sod_check_now(os_sod_t *s, uint8_t i)
{
    os_sod_view_t v;
    os_sod_res_t r;
    if (i >= OS_SOD_INST) {
        return OS_SOD_E_VARIANT;
    }
    if (s[i].ok == 0u) {
        return s[i].res != (uint8_t)OS_SOD_OK ? (os_sod_res_t)s[i].res : OS_SOD_E_STATE;
    }
    r = os_sod_view_load(s[i].slot, OS_SOD_BUILD_ROLE, i, &v);
    if (r == OS_SOD_OK) {
        r = os_sod_verify_view(&v, OS_SOD_BUILD_ROLE);
    }
    if (r == OS_SOD_OK) {
        r = snap_check(s, i, &v);
    }
    if (r != OS_SOD_OK) {
        os_sod_fault(s, i, r, 0u);
    }
    return r;
}

/** Number of instances still good. */
static uint8_t good(const os_sod_t *s)
{
    uint8_t i;
    uint8_t n = 0u;
    for (i = 0u; i < s[0].n; i++) {
        n = (uint8_t)(n + s[i].ok);
    }
    return n;
}

/** End of a walk, good or bad: wait for the next period. */
static void finish(os_sod_t *s, uint32_t now_us)
{
    s[0].w_stage = STAGE_IDLE;
    s[0].next_us = now_us + PERIOD_US;
}

/** One slice of the slot CRC; at the end compare with the commit word. */
static void walk_slot(os_sod_t *s, uint32_t now_us)
{
    os_sod_t *w = &s[0];
    uint16_t end = (uint16_t)(w->total - OS_SOD_WORD);
    uint16_t k = (uint16_t)(end - w->w_off);
    os_sod_res_t r;
    if (k > OS_SOD_RECHECK_BYTES_PER_PASS) {
        k = OS_SOD_RECHECK_BYTES_PER_PASS;
    }
    r = os_sod_flash_crc(os_sod_slot_off(w->slot) + w->w_off, k, &w->w_crc);
    w->w_off = (uint16_t)(w->w_off + k);
    if (r == OS_SOD_OK && w->w_off == end) {
        uint8_t cw[OS_SOD_WORD];
        r = os_sod_flash_rd(os_sod_slot_off(w->slot) + end, cw, OS_SOD_WORD);
        if (r == OS_SOD_OK && os_get_u32(cw) != w->w_crc) {
            r = OS_SOD_E_CRC;
        }
        w->w_stage = STAGE_INST;
        w->w_inst = 0u;
    }
    if (r != OS_SOD_OK) {
        uint8_t i;
        for (i = 0u; i < w->n; i++) {
            if (s[i].ok != 0u) {
                os_sod_fault(s, i, r, 1u);
            }
        }
        finish(s, now_us);
    }
}

/** Snapshot check of one instance per call. */
static void walk_inst(os_sod_t *s, uint32_t now_us)
{
    uint8_t i = s[0].w_inst;
    os_sod_view_t v;
    if (s[i].ok != 0u) {
        os_sod_res_t r = os_sod_view_load(s[i].slot, OS_SOD_BUILD_ROLE, i, &v);
        if (r == OS_SOD_OK) {
            r = snap_check(s, i, &v);
        }
        if (r != OS_SOD_OK) {
            os_sod_fault(s, i, r, 1u);
        }
    }
    s[0].w_inst = (uint8_t)(i + 1u);
    if (s[0].w_inst >= s[0].n) {
        finish(s, now_us);
    }
}

void os_sod_bg(os_sod_t *s, uint32_t now_us)
{
    if (s[0].n == 0u) {
        return; /* os_sod_init has not run */
    }
    if (s[0].armed == 0u) {
        s[0].armed = 1u;
        s[0].next_us = now_us + PERIOD_US;
        return;
    }
    if (s[0].w_stage == STAGE_IDLE) {
        if (!OS_TIME_REACHED(now_us, s[0].next_us)) {
            return;
        }
        if (good(s) == 0u) {
            finish(s, now_us); /* nothing left to guard: the fault was already raised */
            return;
        }
        s[0].w_stage = STAGE_SLOT;
        s[0].w_off = 0u;
        s[0].w_crc = 0u;
    }
    if (s[0].w_stage == STAGE_SLOT) {
        walk_slot(s, now_us);
    } else {
        walk_inst(s, now_us);
    }
}
