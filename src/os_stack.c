/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_stack.c: the integrator of the own openSAFETY stack: boot order, the parameter snapshots
 * every module takes once from os_sod, the strong os_snmt callbacks (enter and leave OPERATIONAL,
 * the set_to_OP gate), the commissioning lock and the status readers.
 *
 * The pass and its jobs are in os_stack_pass.c. No heap, no recursion, no unbounded loop.
 */
#include "os_stack_priv.h"

os_stack_t os_stack_i;

/* The application hooks outlive os_stack_init (it zeroes the state), so they sit outside it. */
static int noapp_init(os_sod_t *sod, os_spdo_t *spdo, uint32_t now_us)
{
    (void)sod; (void)spdo; (void)now_us;
    return 0;
}
static void noapp_tick(uint32_t now_us) { (void)now_us; }
static void noapp_link_op(uint8_t link, uint8_t op, uint32_t now_us)
{
    (void)link; (void)op; (void)now_us;
}
static uint8_t noapp_urgent(uint8_t link) { (void)link; return 0u; }
static uint32_t noapp_offset(uint8_t link, uint8_t n_links)
{
    (void)link; (void)n_links;
    return 0u;
}
static const os_stack_app_t no_app = {noapp_init, noapp_tick, noapp_link_op, noapp_urgent,
                                      noapp_offset};
const os_stack_app_t *os_stack_app_p = &no_app;

const os_stack_app_t *os_stack_no_app(void) { return &no_app; }

void os_stack_set_app(const os_stack_app_t *app) { os_stack_app_p = app != NULL ? app : &no_app; }

/* Byte helper: no libc on the target; the pragma keeps GCC from turning the loop into memset. */
#pragma GCC push_options
#pragma GCC optimize("no-tree-loop-distribute-patterns")

/** Zero n bytes. Args: p, n. */
static void zero_bytes(void *p, size_t n)
{
    uint8_t *b = (uint8_t *)p;
    size_t i;

    for (i = 0u; i < n; i++) {
        b[i] = 0u;
    }
}
#pragma GCC pop_options

int os_stack_i_index(const os_sn_t *sn)
{
    uint8_t i;

    for (i = 0u; i < OS_NLINKS; i++) {
        if (sn == &os_stack_i.sn[i]) {
            return (int)i;
        }
    }
    return -1; /* Reason: a callback for an SN that is not ours (a unit test double) is ignored */
}

/** Commissioning lock follows "any SN OPERATIONAL". */
static void lock_update(void)
{
    os_sod_commit_lock((uint8_t)(os_stack_i.op_mask != 0u));
}

/* cppcheck-suppress constParameterPointer ; the signature is fixed by os_snmt.h */
void os_snmt_cb_enter_op(os_sn_t *sn)
{
    int i = os_stack_i_index(sn);

    if (i < 0) {
        return;
    }
    os_stack_i.op_mask |= (uint8_t)(1u << i);
    os_spdo_enter_op(&os_stack_i.spdo[i], os_stack_i.now_us);
#if OS_SNMT_WITH_SCM
    /* Reason: the periodic CMD of the seven devices are spread by
     * refresh / N so they do not pile up; device i waits i x refresh / N before its first frame
     * (an urgent frame never waits). */
    if (i != 0) {
        os_stack_i.hold_us[i] = os_stack_i.now_us +
                                os_stack_app_p->first_frame_offset_us((uint8_t)i, OS_NLINKS);
        os_stack_i.hold_mask |= (uint8_t)(1u << i);
    }
#endif
    os_stack_app_p->link_op((uint8_t)i, 1u, os_stack_i.now_us);
    lock_update();
}

/* cppcheck-suppress constParameterPointer ; the signature is fixed by os_snmt.h */
void os_snmt_cb_leave_op(os_sn_t *sn)
{
    int i = os_stack_i_index(sn);

    if (i < 0) {
        return;
    }
    os_stack_i.op_mask &= (uint8_t)~(1u << i);
    os_stack_i.hold_mask &= (uint8_t)~(1u << i);
    os_spdo_leave_op(&os_stack_i.spdo[i]);
    /* Reason: os_spdo moved its own Rx bytes to the safe image; the typed record in os_sod
     * follows, so nothing stale can be read after the node left OPERATIONAL. */
    os_sod_rx_safe(os_stack_i.sod, (uint8_t)i, 0u);
    os_stack_app_p->link_op((uint8_t)i, 0u, os_stack_i.now_us);
    lock_update();
}

/* cppcheck-suppress constParameterPointer ; the signature is fixed by os_snmt.h */
os_gate_t os_snmt_cb_op_gate(os_sn_t *sn, uint8_t *group, uint8_t *code)
{
    int i = os_stack_i_index(sn);

    if (i < 0) {
        return OS_GATE_OK; /* not one of ours: nothing to check */
    }
    /* Reason: a snapshot that failed os_spdo_cfg_check keeps the node out of OP (os_spdo 2.11),
     * and the whole SOD is checked once more now. */
    if (os_spdo_cfg_ok(&os_stack_i.spdo[i]) == 0u ||
        os_sod_check_now(os_stack_i.sod, (uint8_t)i) != OS_SOD_OK) {
        *group = OS_STACK_FAIL_GROUP_PARAM;
        *code = OS_STACK_FAIL_CODE_PARAM;
        return OS_GATE_FAIL;
    }
    return OS_GATE_OK;
}

/** Take the snapshots of instance i from os_sod and start its modules. Args: i. */
static void instance_init(uint8_t i)
{
    os_stack_t *st = &os_stack_i;

    os_sod_snmt_params(st->sod, i, &st->sn_par[i]);
    os_snmt_sn_init(&st->sn[i], &st->sn_par[i]);
    os_sod_bind_sn(st->sod, i, &st->sn[i]);
    os_sod_spdo_params(st->sod, i, &st->sp_cfg[i]);
    os_spdo_init(&st->spdo[i], &st->sp_cfg[i]);
    os_sod_frame_ctx(st->sod, i, &st->ctx[i]);
}

/** Codec and port stages. Args: port. Returns: OS_STACK_OK or the first failure. */
static int boot_port(const os_port_cfg_t *port)
{
    int r;

    os_frame_init();
    r = os_port_init(port);
    if (r != OS_PORT_OK) {
        return OS_STACK_E_PORT;
    }
    return os_port_selftest() != 0 ? OS_STACK_E_TIME : OS_STACK_OK;
}

/** CONTROLLER: the SCM over the remote records and the local SN instances; DEVICE: nothing. */
static void boot_scm(void)
{
#if OS_SNMT_WITH_SCM
    os_stack_t *st = &os_stack_i;
    uint8_t i;

    os_sod_scm_cfg(st->sod, &st->scm_cfg);
    for (i = 0u; i < OS_SNMT_SN_INST; i++) {
        st->scm_cfg.local[i] = &st->sn[i];
    }
    os_scm_init(st->rec, OS_SCM_REC_MAX, &st->scm_cfg);
#endif
}

/** Keep the first failure. Args: cur, stage result. Returns: the one to keep. */
static int first_fail(int cur, int stage)
{
    return cur != OS_STACK_OK ? cur : stage;
}

int os_stack_init(const os_port_cfg_t *port, uint32_t now_us)
{
    os_stack_t *st = &os_stack_i;
    int res;
    uint8_t i;

    zero_bytes(st, sizeof *st);
    st->now_us = now_us;
    os_sod_commit_lock(0u);
    res = boot_port(port);
    if (os_sod_init(st->sod, OS_NLINKS,
                    OS_SNMT_WITH_SCM != 0u ? OS_SOD_ROLE_CONTROLLER : OS_SOD_ROLE_DEVICE) !=
        OS_SOD_OK) {
        res = first_fail(res, OS_STACK_E_SOD);
    }
    os_spdo_clock_tick(now_us);
    for (i = 0u; i < OS_NLINKS; i++) {
        instance_init(i);
        if (os_spdo_cfg_ok(&st->spdo[i]) == 0u) {
            res = first_fail(res, OS_STACK_E_SPDO);
        }
    }
    boot_scm();
    if (os_stack_app_p->init(st->sod, st->spdo, now_us) != 0) {
        res = first_fail(res, OS_STACK_E_APP);
    }
    st->booted = 1u;
    st->init_res = res;
    return res;
}

int os_stack_init_result(void) { return os_stack_i.init_res; }

uint8_t os_stack_healthy(void)
{
    return (uint8_t)(os_stack_i.booted != 0u && os_stack_i.init_res == OS_STACK_OK &&
                     os_frame_healthy() != 0u);
}

os_sn_state_t os_stack_sn_state(uint8_t i)
{
    return i < OS_NLINKS ? os_snmt_sn_state(&os_stack_i.sn[i]) : OS_SN_INIT;
}

uint8_t os_stack_any_op(void) { return (uint8_t)(os_stack_i.op_mask != 0u); }

uint8_t os_stack_slot_event(void) { return os_sod_slot_event(os_stack_i.sod); }

os_sod_t *os_stack_sod(void) { return os_stack_i.sod; }

const os_sn_t *os_stack_sn(uint8_t i) { return i < OS_NLINKS ? &os_stack_i.sn[i] : NULL; }

const os_spdo_t *os_stack_spdo(uint8_t i) { return i < OS_NLINKS ? &os_stack_i.spdo[i] : NULL; }

#ifdef OS_HOST_TEST
void os_stack_test_reset(void)
{
    zero_bytes(&os_stack_i, sizeof os_stack_i);
    os_sod_commit_lock(0u);
}
#endif
