/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_sod_com.c: the commissioning write path inside the stack: two flash slots, stream into the
 * idle slot, read back, verify in full, write the commit word last.
 *
 * The bus never reaches this code (there is no SSDO download); the commissioning service of
 * `param` calls it over the wired port, in IDLE, with a 24 V input held. On every refusal the
 * idle slot is erased again and the active slot is untouched. The black-box event of a refused
 * write is the caller's: it gets the result code in the reply.
 *
 * Power cut: before the commit word is programmed the new slot has no commit word, so start-up
 * still takes the old slot (OST-SOD-14). A cut inside the 4 byte programming of the commit
 * word itself leaves a word that is neither erased nor right: start-up then reports E_CRC and
 * the node stays in PRE-OP until it is commissioned again (fail safe, no fall back).
 */
#include "os_sod_priv.h"

static uint8_t locked; /* 1 while any SN instance is OPERATIONAL (os_sod_commit_lock) */

void os_sod_commit_lock(uint8_t any_op) { locked = (uint8_t)(any_op != 0u); }

#define ST_CLOSED 0u
#define ST_OPEN 1u

/** Erase the idle slot and close the writer; used by every refusal. Returns: code r. */
static os_sod_res_t refuse(os_sod_commit_t *c, os_sod_res_t r)
{
    os_sod_commit_abort(c);
    return r;
}

void os_sod_commit_abort(os_sod_commit_t *c)
{
    if (c->state == ST_OPEN) {
        (void)os_hw_flash_erase(c->slot); /* a failed erase is seen again at the next begin */
    }
    c->state = ST_CLOSED;
}

/** Returns 1 if total_len is the exact length of a slot of this role with 1..max instances. */
static uint8_t len_ok(os_sod_role_t role, uint16_t total)
{
    uint8_t n;
    for (n = 1u; n <= OS_SOD_INST; n++) {
        if (os_sod_slot_len(role, n) == total) {
            return 1u;
        }
    }
    return 0u;
}

os_sod_res_t os_sod_commit_begin(os_sod_commit_t *c, os_sod_role_t role, uint16_t total_len)
{
    os_sod_scan_t sc;
    uint8_t newest = 0u;
    os_sod_res_t r;
    os_sod_zero(c, (uint16_t)sizeof *c);
    if (locked != 0u) {
        return OS_SOD_E_STATE;
    }
    if (role != OS_SOD_BUILD_ROLE) {
        return OS_SOD_E_VARIANT;
    }
    if (total_len > OS_SOD_SLOT_MAX || len_ok(role, total_len) == 0u) {
        return OS_SOD_E_LEN;
    }
    r = os_sod_scan(&sc);
    if (r != OS_SOD_OK) {
        return r;
    }
    /* Reason: the idle slot is the one without the newest valid commit word; a damaged newer
     * slot is overwritten and the older valid one is kept. */
    c->slot = os_sod_newest_valid(&sc, &newest) != 0u ? (uint8_t)(1u - newest) : 0u;
    if (os_hw_flash_erase(c->slot) != OS_FLASH_OK) {
        return OS_SOD_E_FLASH;
    }
    c->role = (uint8_t)role;
    c->total = total_len;
    c->state = ST_OPEN;
    return OS_SOD_OK;
}

os_sod_res_t os_sod_commit_chunk(os_sod_commit_t *c, uint16_t offset, const uint8_t *p,
                                 uint16_t n)
{
    uint16_t body_end = (uint16_t)(c->total - OS_SOD_WORD); /* the commit word is held back */
    uint16_t body = 0u;
    uint16_t k;
    if (c->state != ST_OPEN) {
        return OS_SOD_E_STATE;
    }
    if (offset != c->next_off) {
        return refuse(c, OS_SOD_E_SEQ);
    }
    if ((uint32_t)offset + n > c->total) {
        return refuse(c, OS_SOD_E_LEN);
    }
    if (offset < body_end) {
        body = (uint16_t)(body_end - offset);
        body = body < n ? body : n;
        if (os_hw_flash_program(os_sod_slot_off(c->slot) + offset, p, body) != OS_FLASH_OK) {
            return refuse(c, OS_SOD_E_FLASH);
        }
        c->crc = os_crc32(c->crc, p, body);
    }
    for (k = body; k < n; k++) {
        c->last[offset + k - body_end] = p[k];
    }
    c->next_off = (uint16_t)(c->next_off + n);
    return OS_SOD_OK;
}

/** Generation of the active (newest valid) slot; the idle slot has no commit word yet. */
static os_sod_res_t active_gen(uint32_t *gen)
{
    os_sod_scan_t sc;
    uint8_t slot = 0u;
    os_sod_res_t r = os_sod_scan(&sc);
    *gen = 0u;
    if (r == OS_SOD_OK && os_sod_newest_valid(&sc, &slot) != 0u) {
        *gen = sc.gen[slot];
    }
    return r;
}

/** Read the idle slot back: the bytes in flash must be the bytes that were sent. */
static os_sod_res_t read_back(const os_sod_commit_t *c)
{
    uint32_t crc;
    os_sod_res_t r = os_sod_slot_crc(c->slot, c->total, &crc);
    if (r == OS_SOD_OK && crc != c->crc) {
        r = OS_SOD_E_FLASH; /* a write fault */
    }
    if (r == OS_SOD_OK && os_get_u32(c->last) != c->crc) {
        r = OS_SOD_E_CRC; /* the tool's slot CRC is wrong */
    }
    return r;
}

/** Header, generation and full verify of the written slot. Returns: result. */
static os_sod_res_t check_written(const os_sod_commit_t *c)
{
    uint8_t n = 0u;
    uint16_t total = 0u;
    uint32_t gen = 0u;
    uint32_t cur = 0u;
    os_sod_res_t r = os_sod_hdr_check(c->slot, (os_sod_role_t)c->role, &n, &gen, &total);
    if (r == OS_SOD_OK && total != c->total) {
        r = OS_SOD_E_FORMAT;
    }
    if (r == OS_SOD_OK) {
        r = active_gen(&cur);
    }
    if (r == OS_SOD_OK && gen <= cur) {
        r = OS_SOD_E_GEN;
    }
    if (r == OS_SOD_OK) {
        r = os_sod_verify_slot(c->slot, (os_sod_role_t)c->role, n);
    }
    return r;
}

os_sod_res_t os_sod_commit_end(os_sod_commit_t *c)
{
    uint32_t at = os_sod_slot_off(c->slot) + c->total - OS_SOD_WORD;
    os_sod_res_t r;
    if (c->state != ST_OPEN) {
        return OS_SOD_E_STATE;
    }
    if (c->next_off != c->total) {
        return refuse(c, OS_SOD_E_LEN);
    }
    r = read_back(c);
    if (r == OS_SOD_OK) {
        r = check_written(c);
    }
    if (r != OS_SOD_OK) {
        return refuse(c, r);
    }
    /* Reason: the commit word goes last and alone, so any earlier cut leaves the old slot. */
    if (os_hw_flash_program(at, c->last, OS_SOD_WORD) != OS_FLASH_OK ||
        os_hw_flash_verify(at, c->last, OS_SOD_WORD) != OS_FLASH_OK) {
        return refuse(c, OS_SOD_E_FLASH);
    }
    c->state = ST_CLOSED;
    return OS_SOD_OK;
}
