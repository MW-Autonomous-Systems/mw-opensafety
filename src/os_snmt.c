/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_snmt.c: safety-node (SN) state machine INIT / PRE-OP / OPERATIONAL, the SNMT services of
 * the SN side, guard lifetime and reset guarding. The minimal SCM of the CONTROLLER is os_scm.c.
 *
 * No heap, no libc, no waiting: every function returns at once. A response frame is built in
 * host order into *tx; os_frame_encode (the only frame builder) makes the bytes. Time is the
 * 32 bit microsecond counter; deadlines use OS_TIME_REACHED (valid below 2^31 us).
 */
#include "os_snmt.h"

#include "os_snmt_priv.h"

#ifdef OS_HOST_TEST
/* Test seam: when a member is non-NULL the stack calls it instead of the integrator callback,
 * so a host test can count calls and steer the gate without owning the real glue. */
os_snmt_test_cb_t os_snmt_test_cb;
#endif

void os_snmt_x_new(os_frame_t *f, uint8_t id6, uint8_t le, uint16_t adr, uint16_t tadr,
                   uint16_t sdn)
{
    uint8_t i;
    f->adr = adr;
    f->tadr = tadr;
    f->sdn = sdn;
    f->ct = 0u; /*CT and TR are 0 in every SNMT frame */
    f->tr = 0u;
    f->id6 = id6;
    f->le = le;
    f->cls = (uint8_t)os_frame_class(id6);
    for (i = 0u; i < OS_FRAME_PAYLOAD_MAX; i++) {
        f->db[i] = 0u;
    }
}

void os_snmt_x_cpy(uint8_t *dst, const uint8_t *src)
{
    uint8_t i;
    for (i = 0u; i < SNMT_UDID_LEN; i++) {
        dst[i] = src[i];
    }
}

uint8_t os_snmt_x_eq(const uint8_t *a, const uint8_t *b)
{
    uint8_t diff = 0u;
    uint8_t i;
    for (i = 0u; i < SNMT_UDID_LEN; i++) {
        diff |= (uint8_t)(a[i] ^ b[i]);
    }
    return (uint8_t)(diff == 0u);
}

uint8_t os_snmt_x_zero(const uint8_t *a)
{
    uint8_t acc = 0u;
    uint8_t i;
    for (i = 0u; i < SNMT_UDID_LEN; i++) {
        acc |= a[i];
    }
    return (uint8_t)(acc == 0u);
}

/* ---- callbacks (through the test seam on the host) ---------------------------------------- */

/** Tell os_spdo and tfl the SN entered OPERATIONAL. Args: sn. */
static void cb_enter(os_sn_t *sn)
{
#ifdef OS_HOST_TEST
    if (os_snmt_test_cb.enter != NULL) {
        os_snmt_test_cb.enter(sn);
        return;
    }
#endif
    os_snmt_cb_enter_op(sn);
}

/** Tell os_spdo and tfl the SN left OPERATIONAL (Rx data to defaults). Args: sn. */
static void cb_leave(os_sn_t *sn)
{
#ifdef OS_HOST_TEST
    if (os_snmt_test_cb.leave != NULL) {
        os_snmt_test_cb.leave(sn);
        return;
    }
#endif
    os_snmt_cb_leave_op(sn);
}

/** Ask the application whether the SN may go OPERATIONAL. Args: sn, group, code outputs. */
static os_gate_t cb_gate(os_sn_t *sn, uint8_t *group, uint8_t *code)
{
#ifdef OS_HOST_TEST
    if (os_snmt_test_cb.gate != NULL) {
        return os_snmt_test_cb.gate(sn, group, code);
    }
#endif
    return os_snmt_cb_op_gate(sn, group, code);
}

/* ---- helpers ------------------------------------------------------------------------------ */

/**
 * LifeTime = GuardTime x LifeTimeFactor, saturated at 2^31-1 us so the wrap-safe deadline
 * test stays valid. Args: p. Returns: microseconds (0 if either factor is 0).
 */
static uint32_t lifetime_us(const os_snmt_params_t *p)
{
    uint64_t t = (uint64_t)p->guard_time_us * (uint64_t)p->life_factor;
    return t > SNMT_INTERVAL_MAX ? (uint32_t)SNMT_INTERVAL_MAX : (uint32_t)t;
}

/** Start a response frame: ADR = the requester (rx TADR), TADR = own SADR. */
static void reply_new(const os_sn_t *sn, const os_frame_t *rx, os_frame_t *tx, uint8_t id6,
                      uint8_t le)
{
    os_snmt_x_new(tx, id6, le, rx->tadr, sn->p->sadr, sn->p->sdn);
}

/** Build a one byte service response (status_PRE_OP, status_OP, busy). Args: code DB0. */
static void reply_cmd(const os_sn_t *sn, const os_frame_t *rx, os_frame_t *tx, uint8_t code)
{
    reply_new(sn, rx, tx, SNMT_ID_SVC_RSP, SNMT_LE_CMD1);
    tx->db[0] = code;
}

/** Build SN_FAIL (DB0 07h, group, code) and latch it for diagnosis. Args: group, code. */
static void reply_fail(os_sn_t *sn, const os_frame_t *rx, os_frame_t *tx, uint8_t g, uint8_t c)
{
    reply_new(sn, rx, tx, SNMT_ID_SVC_RSP, SNMT_LE_FAIL);
    tx->db[0] = SNMT_CMD_FAIL;
    tx->db[SNMT_DB_GROUP] = g;
    tx->db[SNMT_DB_CODE] = c;
    sn->fail_group = g;
    sn->fail_code = c;
    sn->flags |= SNF_FAIL;
}

/**
 * Leave OPERATIONAL (or stay in PRE-OP) after lifetime expiry, set_to_PRE_OP, a FAIL in OP or
 * force_preop: callback, assignment flags cleared so reset guarding restarts.
 * Reason: the interface of force_preop has no clock, so "send reset guarding now" is the
 * pend_kind = 1 marker that the next tick consumes (within one 0.5 ms pass), not a deadline.
 * Args: sn.
 */
static void enter_preop(os_sn_t *sn)
{
    if (sn->state == (uint8_t)OS_SN_OP) {
        cb_leave(sn);
    }
    sn->state = (uint8_t)OS_SN_PREOP;
    sn->flags &= (uint8_t)~(SNF_SADR | SNF_SCM_UDID);
    sn->retries = 0u;
    sn->pend_kind = PEND_RESET;
}

/* ---- public SN API ------------------------------------------------------------------------ */

void os_snmt_sn_init(os_sn_t *sn, const os_snmt_params_t *p)
{
    sn->p = p;
    sn->lifetime_deadline_us = 0u;
    sn->next_reset_us = 0u;
    sn->flags = 0u;
    sn->retries = 0u;
    sn->fail_group = 0u;
    sn->fail_code = 0u;
    sn->pend_kind = 0u;
    sn->rx_ignored = 0u;
    /* Reason: INIT lasts exactly this call; the params are a const snapshot, so nothing can
     * fail here and the SN goes to PRE-OP at once (Tab. 104). */
    sn->state = (uint8_t)OS_SN_PREOP;
    sn->pend_kind = PEND_RESET; /* first reset-guarding frame on the first tick */
}

os_sn_state_t os_snmt_sn_state(const os_sn_t *sn)
{
    return (os_sn_state_t)sn->state;
}

void os_snmt_sn_force_preop(os_sn_t *sn, uint8_t group, uint8_t code)
{
    if (sn->state == (uint8_t)OS_SN_INIT) {
        return;
    }
    sn->fail_group = group;
    sn->fail_code = code;
    sn->flags |= SNF_FAIL;
    enter_preop(sn);
}

int os_snmt_sn_tick(os_sn_t *sn, uint32_t now_us, os_frame_t *tx)
{
    const os_snmt_params_t *p = sn->p;
    if (sn->state == (uint8_t)OS_SN_OP) {
        if (OS_TIME_REACHED(now_us, sn->lifetime_deadline_us)) {
            /* Guard lost: local diagnosis only, group 4 code 3 is never sent. */
            sn->fail_group = SNMT_FG_STACK;
            sn->fail_code = SNMT_FC_GUARD;
            sn->flags |= SNF_FAIL;
            enter_preop(sn);
        }
        return 0;
    }
    if (sn->state != (uint8_t)OS_SN_PREOP || (sn->flags & SNF_SADR) != 0u) {
        return 0; /* INIT, or the SCM chain has begun (Assign_SADR done) */
    }
    if (p->reset_max_retries != SNMT_RETRIES_ENDLESS && sn->retries >= p->reset_max_retries) {
        return 0; /*limit reached, silence */
    }
    if (sn->pend_kind != PEND_RESET && !OS_TIME_REACHED(now_us, sn->next_reset_us)) {
        return 0;
    }
    os_snmt_x_new(tx, SNMT_ID_RESET_GUARD, 0u, OS_SNMT_SCM_SADR, OS_SNMT_SCM_SADR,
                  SNMT_RESET_SDN);
    if (sn->retries < SNMT_RETRIES_ENDLESS) {
        sn->retries++; /* saturates: "endless" never wraps to 0 */
    }
    sn->pend_kind = 0u;
    sn->next_reset_us = now_us + p->reset_refresh_us;
    return 1;
}

/** Count a frame the SN ignores (no reply, no state change). Returns: 0. */
static int ignore(os_sn_t *sn)
{
    if (sn->rx_ignored < 0xFFFFu) {
        sn->rx_ignored++;
    }
    return 0;
}

/** Request_UDID: answer for any ADR. Returns: 1. */
static int h_req_udid(const os_sn_t *sn, const os_frame_t *rx, os_frame_t *tx)
{
    /* Reason: the reply TADR is the ADR of the request, not the own SADR, because the SN may
     * have no valid SADR yet. */
    os_snmt_x_new(tx, SNMT_ID_RSP_UDID, SNMT_LE_UDID, rx->tadr, rx->adr, sn->p->sdn);
    os_snmt_x_cpy(tx->db, sn->p->udid);
    return 1;
}

/** Assign_SADR: accept only the commissioned SADR and SDN. Returns: 0 or 1. */
static int h_assign_sadr(os_sn_t *sn, const os_frame_t *rx, os_frame_t *tx)
{
    const os_snmt_params_t *p = sn->p;
    if (rx->le != SNMT_LE_UDID || os_snmt_x_eq(rx->db, p->udid) == 0u) {
        return ignore(sn); /* another node's UDID: no reply */
    }
    os_snmt_x_new(tx, SNMT_ID_SADR_ASSIGNED, SNMT_LE_UDID, rx->tadr, p->sadr, p->sdn);
    if (rx->adr == p->sadr && rx->sdn == p->sdn) {
        os_snmt_x_cpy(tx->db, p->udid);
        sn->flags |= SNF_SADR;
    } /* else all-zero UDID = error, TADR = the current SADR */
    return 1;
}

/** assign_UDID_SCM: confirm the commissioned SCM UDID. Returns: 1. */
static int h_udid_scm(os_sn_t *sn, const os_frame_t *rx, os_frame_t *tx)
{
    reply_new(sn, rx, tx, SNMT_ID_SVC_RSP, SNMT_LE_UDID_SCM);
    tx->db[0] = SNMT_CMD_UDID_SCM_RSP;
    if (os_snmt_x_eq(&rx->db[SNMT_DB_UDID_SCM], sn->p->scm_udid) != 0u) {
        os_snmt_x_cpy(&tx->db[SNMT_DB_UDID_SCM], sn->p->scm_udid);
        sn->flags |= SNF_SCM_UDID;
    } /* else all-zero UDID = error, flag unchanged */
    return 1;
}

/** assign_additional_SADR: accept-if-equal, else send the current values. */
static int h_add_sadr(const os_sn_t *sn, const os_frame_t *rx, os_frame_t *tx)
{
    const os_snmt_params_t *p = sn->p;
    uint16_t sadr = os_get_u16(&rx->db[SNMT_DB_ADD_SADR]);
    uint16_t no = os_get_u16(&rx->db[SNMT_DB_ADD_NO]);
    reply_new(sn, rx, tx, SNMT_ID_SVC_RSP, SNMT_LE_ADD_SADR);
    tx->db[0] = SNMT_CMD_ADD_SADR_RSP;
    if (sadr != p->tx2_sadr || no != p->tx2_spdo_no) {
        sadr = p->tx2_sadr; /* DB1-2 = 0 when the node has one Tx SPDO */
        no = p->tx2_spdo_no;
    }
    os_put_u16(&tx->db[SNMT_DB_ADD_SADR], sadr);
    os_put_u16(&tx->db[SNMT_DB_ADD_NO], no);
    return 1;
}

/**
 * set_to_OP: preconditions, parameter check, gate.
 * In OP a failing check drops back to PRE-OP. Returns: 1 (a response is always due).
 */
static int h_set_op(os_sn_t *sn, const os_frame_t *rx, os_frame_t *tx, uint32_t now)
{
    const os_snmt_params_t *p = sn->p;
    uint8_t g = SNMT_FG_PARAM;
    uint8_t c = SNMT_FC_PARAM;
    os_gate_t gate;
    uint8_t in_op = (uint8_t)(sn->state == (uint8_t)OS_SN_OP);
    uint8_t need = (uint8_t)(SNF_SADR | SNF_SCM_UDID);
    if (in_op == 0u && (sn->flags & need) != need) {
        g = SNMT_FG_STACK;
        c = SNMT_FC_NO_ADDR;
        gate = OS_GATE_FAIL;
    } else if (p->param_ok == 0u || os_get_u32(&rx->db[SNMT_DB_TS]) != p->param_ts ||
               lifetime_us(p) == 0u) {
        gate = OS_GATE_FAIL; /*group 2, code 0 */
    } else {
        gate = cb_gate(sn, &g, &c);
    }
    if (gate == OS_GATE_BUSY) {
        reply_cmd(sn, rx, tx, SNMT_CMD_BUSY);
        return 1;
    }
    if (gate == OS_GATE_FAIL) {
        reply_fail(sn, rx, tx, g, c);
        if (in_op != 0u) {
            enter_preop(sn);
        }
        return 1;
    }
    reply_cmd(sn, rx, tx, SNMT_CMD_STATUS_OP);
    sn->lifetime_deadline_us = now + lifetime_us(p);
    if (in_op == 0u) {
        sn->state = (uint8_t)OS_SN_OP;
        cb_enter(sn);
    }
    return 1;
}

/** SN_ACK: clears the diagnosis flag when group and code match; no reply. */
static int h_ack(os_sn_t *sn, const os_frame_t *rx)
{
    if (rx->db[SNMT_DB_GROUP] == sn->fail_group && rx->db[SNMT_DB_CODE] == sn->fail_code) {
        sn->flags &= (uint8_t)~SNF_FAIL;
    }
    return 0;
}

/** Guard: OP reloads the lifetime; PRE-OP answers and ignores. */
static int h_guard(os_sn_t *sn, const os_frame_t *rx, os_frame_t *tx, uint32_t now)
{
    if (sn->state != (uint8_t)OS_SN_OP) {
        reply_cmd(sn, rx, tx, SNMT_CMD_STATUS_PREOP); /*: "ignored" = no state effect */
        return 1;
    }
    if (rx->tadr != sn->p->scm_sadr) {
        return ignore(sn); /* only the SCM may guard */
    }
    sn->lifetime_deadline_us = now + lifetime_us(sn->p);
    reply_cmd(sn, rx, tx, SNMT_CMD_STATUS_OP);
    return 1;
}

/** Service request dispatch on DB0. Returns: 1 if tx is filled. */
static int h_service(os_sn_t *sn, const os_frame_t *rx, os_frame_t *tx, uint32_t now)
{
    uint8_t cmd = rx->db[0];
    if (rx->le == 0u || rx->adr != sn->p->sadr) {
        return ignore(sn); /* a service request is addressed to this SN (Fig. 34 ADR = DSADR) */
    }
    if (cmd == SNMT_CMD_SET_PREOP && rx->le == SNMT_LE_CMD1) {
        if (sn->state == (uint8_t)OS_SN_OP) {
            enter_preop(sn); /* in PRE-OP only the reply: the SCM chain is not disturbed */
        }
        reply_cmd(sn, rx, tx, SNMT_CMD_STATUS_PREOP);
        return 1;
    }
    if (cmd == SNMT_CMD_SET_OP && rx->le == SNMT_LE_SET_OP) {
        return h_set_op(sn, rx, tx, now);
    }
    if (cmd == SNMT_CMD_GUARD && rx->le == SNMT_LE_CMD1) {
        return h_guard(sn, rx, tx, now);
    }
    if (cmd == SNMT_CMD_ADD_SADR && rx->le == SNMT_LE_ADD_SADR) {
        return h_add_sadr(sn, rx, tx);
    }
    if (cmd == SNMT_CMD_UDID_SCM && rx->le == SNMT_LE_UDID_SCM) {
        return h_udid_scm(sn, rx, tx);
    }
    if (cmd == SNMT_CMD_ACK && rx->le == SNMT_LE_FAIL) {
        return h_ack(sn, rx);
    }
    return ignore(sn); /* 04h, 06h, 10h, unknown DB0 or wrong LE */
}

int os_snmt_sn_rx(os_sn_t *sn, const os_frame_t *rx, os_frame_t *tx, uint32_t now_us)
{
    os_ftype_t t = os_frame_class(rx->id6);
    if (sn->state == (uint8_t)OS_SN_INIT) {
        return ignore(sn); /*no frame is handled in INIT */
    }
    if (t == OS_FT_SNMT_REQ_UDID && rx->le == 0u) {
        return h_req_udid(sn, rx, tx);
    }
    if (t == OS_FT_SNMT_ASSIGN_SADR) {
        return h_assign_sadr(sn, rx, tx);
    }
    if (t == OS_FT_SNMT_SVC_REQ) {
        return h_service(sn, rx, tx, now_us);
    }
    return ignore(sn); /* a response, reset guarding, reserved ID 101110b, wrong LE */
}
