/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_stack_pass.c: the 0.5 ms pass of the own openSAFETY stack: CT clock, os_port_poll, the jobs
 * (urgent send, receive, due send) and the timers, in a fixed order.
 *
 * One job is one frame; nothing waits.
 */
#include "os_stack_priv.h"

/*
 * The last two payload bytes of an SPDO are the rolling sequence and ct_hi, the high byte of the
 * frame's CT (os_spdo).
 */
#define SPDO_TAIL_BYTES 2u
/* Shift that gives the CT high byte. */
#define SPDO_CT_HI_SHIFT 8u

void os_stack_i_send(uint8_t inst, os_frame_t *f, uint8_t urgent)
{
    uint8_t dg[OS_PORT_FRAME_MAX];
    uint16_t n;

    if (inst >= OS_NLINKS) {
        return;
    }
    /* Reason: os_spdo builds frames with SDN 0; the domain is
     * object 1200h/1 of the instance, so the integrator sets it before the one encoder. */
    if (f->sdn == 0u) {
        f->sdn = os_stack_i.ctx[inst].sdn_expect;
    }
    n = os_frame_encode(f, &os_stack_i.ctx[inst], dg, (uint16_t)sizeof dg);
    if (n == 0u) {
        return; /* counted OS_REJ_INTERNAL by os_frame: loud, not silent */
    }
    (void)os_port_send(inst, dg, (uint8_t)n, urgent); /* a refused frame is counted by os_port */
}

/** Move the mapped app bytes of instance i into the typed os_sod record. Args: i. */
static void map_rx(uint8_t i)
{
    const os_spdo_rx_cfg_t *c = &os_stack_i.sp_cfg[i].rx[0];
    uint8_t pl[OS_SPDO_PAYLOAD_STS];
    uint8_t live = 0u;
    const uint8_t *app = os_spdo_rx_get(&os_stack_i.spdo[i], 0u, &live);
    uint8_t napp = (uint8_t)(c->payload_len - SPDO_TAIL_BYTES);
    uint8_t k;

    if (live == 0u) {
        return;
    }
    for (k = 0u; k < napp; k++) {
        pl[k] = app[k];
    }
    /* Reason: os_spdo keeps the app bytes only; the sequence byte of the frame it just mapped
     * is its seq_last and ct_hi is the high byte of its CT, last_ct (checked by os_spdo). */
    pl[napp] = os_stack_i.spdo[i].rx[0].seq_last;
    pl[napp + 1u] = (uint8_t)(os_stack_i.spdo[i].rx[0].last_ct >> SPDO_CT_HI_SHIFT);
    (void)os_sod_unpack(os_stack_i.sod, i, 0u, pl, c->payload_len);
}

/** Handle one SNMT frame of connection conn. Args: conn, f, now. */
static void rx_snmt(uint8_t conn, const os_frame_t *f, uint32_t now)
{
    os_frame_t tx;

#if OS_SNMT_WITH_SCM
    /* CONTROLLER: the SCM digests the responses and reset guarding of the remote DEVICE on conn. */
    (void)os_scm_rx_conn(f, conn, &tx, now);
#else
    if (os_snmt_sn_rx(&os_stack_i.sn[conn], f, &tx, now) != 0) {
        os_stack_i_send(conn, &tx, 0u);
    }
#endif
}

/** Serve an SSDO request of connection conn. Args: conn, f. */
static void rx_ssdo(uint8_t conn, const os_frame_t *f)
{
    os_frame_t tx;

    if (os_ssdo_rx(&os_stack_i.ssdo[conn], os_stack_i.sod, conn, os_stack_i.sn_par[conn].sadr, f,
                   &tx, os_snmt_sn_state(&os_stack_i.sn[conn])) != 0) {
        os_stack_i_send(conn, &tx, 0u);
    }
}

/** Decode and dispatch one received datagram. Args: r, now. */
static void rx_one(const os_port_rx_t *r, uint32_t now)
{
    os_frame_t f;

    if (os_frame_decode(r->b, r->len, &os_stack_i.ctx[r->conn], &f) != OS_REJ_NONE) {
        return; /* counted by os_frame */
    }
    switch ((os_ftype_t)f.cls) {
    case OS_FT_SPDO_DATA:
    case OS_FT_SPDO_TREQ:
    case OS_FT_SPDO_TRES:
        if (os_spdo_rx(&os_stack_i.spdo[r->conn], &f, now) == OS_REJ_NONE) {
            map_rx(r->conn);
        }
        break;
    case OS_FT_SNMT_REQ_UDID:
    case OS_FT_SNMT_RSP_UDID:
    case OS_FT_SNMT_ASSIGN_SADR:
    case OS_FT_SNMT_SADR_ASSIGNED:
    case OS_FT_SNMT_SVC_REQ:
    case OS_FT_SNMT_SVC_RSP:
    case OS_FT_SNMT_RESET_GUARDING:
        rx_snmt(r->conn, &f, now);
        break;
    case OS_FT_SSDO_REQ:
        rx_ssdo(r->conn, &f);
        break;
    case OS_FT_ILLEGAL: /* the four codes below are listed so -Wswitch-enum (OST-VER) stays quiet */
    case OS_FT_RESERVED:
    case OS_FT_UNSUPPORTED:
    case OS_FT_SSDO_RSP:
    default: /* SSDO responses: this node is no client; illegal classes never get here */
        break;
    }
}

/** Receive job: one datagram. Returns: 1 if one was handled. */
static uint8_t job_rx(uint32_t now)
{
    os_port_rx_t r;

    /* Reason: os_port_init refuses n_peers above OS_NLINKS, so r.conn indexes our arrays. */
    if (os_port_rx_take(&r) == 0) {
        return 0u;
    }
    rx_one(&r, now);
    return 1u;
}

/** Controller: note the links that have an urgent frame to build (stop, end of enable). */
static void urgent_collect(void)
{
#if OS_SNMT_WITH_SCM
    uint8_t i;

    for (i = 0u; i < OS_NLINKS; i++) {
        if (os_stack_app_p->urgent_take(i) != 0u) {
            os_stack_i.urgent_mask |= (uint8_t)(1u << i);
        }
    }
#endif
}

/** Urgent send job (CONTROLLER: stop, E-STOP, end of enable). Returns: 1 if a frame was sent. */
static uint8_t job_urgent(uint32_t now)
{
    os_frame_t f;
    uint8_t i;

    urgent_collect();
    for (i = 0u; i < OS_NLINKS; i++) {
        if ((os_stack_i.urgent_mask & (1u << i)) == 0u) {
            continue;
        }
        if (os_stack_i.spdo[i].in_op == 0u) { /* nothing can be sent: the SN is not OPERATIONAL */
            os_stack_i.urgent_mask &= (uint8_t)~(1u << i);
        } else if (os_spdo_tx_now(&os_stack_i.spdo[i], 0u, &f, now) != 0) {
            os_stack_i.urgent_mask &= (uint8_t)~(1u << i);
            os_stack_i_send(i, &f, 1u);
            return 1u;
        }
    }
    return 0u;
}

/** Due send job: SPDO of one instance (round robin), then the SCM request. Returns: 1 if sent. */
static uint8_t job_due(uint32_t now)
{
    os_frame_t f;
    uint8_t k;
    uint8_t tx_idx = 0u;
#if OS_SNMT_WITH_SCM
    uint8_t conn = 0u;
#endif

    for (k = 0u; k < OS_NLINKS; k++) {
        uint8_t i = (uint8_t)(os_stack_i.rr + k);

        i = (i >= OS_NLINKS) ? (uint8_t)(i - OS_NLINKS) : i;
        if ((os_stack_i.hold_mask & (1u << i)) != 0u) {
            if (OS_TIME_REACHED(now, os_stack_i.hold_us[i]) == 0) {
                continue; /* the stagger of the first periodic frame (CONTROLLER) */
            }
            os_stack_i.hold_mask &= (uint8_t)~(1u << i);
        }
        if (os_spdo_tx_build(&os_stack_i.spdo[i], &f, &tx_idx, now) != 0) {
            os_stack_i.rr = (uint8_t)(i + 1u);
            os_stack_i_send(i, &f, 0u);
            return 1u;
        }
    }
#if OS_SNMT_WITH_SCM
    if (os_scm_tx_poll(&f, &conn, now) != 0) { /* conn < OS_NLINKS: os_scm record index */
        os_stack_i_send(conn, &f, 0u);
        return 1u;
    }
#endif
    return 0u;
}

/** Timers of the SN instances: lifetime, reset guarding (DEVICE sends it). Args: now. */
static void tick_sn(uint32_t now)
{
    uint8_t i;
    os_frame_t f;

    for (i = 0u; i < OS_NLINKS; i++) {
        if (os_snmt_sn_tick(&os_stack_i.sn[i], now, &f) != 0) {
#if OS_SNMT_WITH_SCM
            /* Reason: a CONTROLLER instance is guarded in process by its local SCM record; its own
             * reset-guarding frame has no peer on the wire, so it is dropped here. */
            continue;
#else
            os_stack_i_send(i, &f, 0u);
#endif
        }
    }
}

void os_stack_pass(uint32_t now_us)
{
    uint8_t j;
    uint8_t i;

    if (os_stack_i.booted == 0u) {
        return; /* Reason: before os_stack_init no module has an instance to run */
    }
    os_stack_i.now_us = now_us;
    os_spdo_clock_tick(now_us);
    os_port_poll(now_us);
    for (j = 0u; j < os_port_jobs_per_pass(); j++) {
        if (job_urgent(now_us) == 0u && job_rx(now_us) == 0u && job_due(now_us) == 0u) {
            break;
        }
    }
    os_frame_tick();
    tick_sn(now_us);
#if OS_SNMT_WITH_SCM
    os_scm_tick(now_us);
#endif
    for (i = 0u; i < OS_NLINKS; i++) {
        os_spdo_tick(&os_stack_i.spdo[i], now_us);
    }
    os_stack_app_p->tick(now_us);
    os_sod_bg(os_stack_i.sod, now_us);
}
