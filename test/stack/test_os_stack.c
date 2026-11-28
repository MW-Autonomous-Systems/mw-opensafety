/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * test_os_stack.c: integration tests of the whole stack, one CONTROLLER and seven DEVICE nodes in
 * one
 * process (the nodes are separate symbol-prefixed copies of the real modules, see the Makefile
 * target stack-test and test/stack/node.h) joined through the fake hardware seams: a datagram
 * a node sends is handed to the node it is addressed to. Every node runs the real os_stack on
 * the real os_sod, os_snmt, os_spdo, os_ssdo, tfl and os_port; nothing is a double except
 * the W5500 and the clock.
 * Test ids OST-STK-01..12.
 */
#include <stddef.h>

#include "node.h"
#include "tfl.h"
#include "os_stack.h"
#include "os_test.h"

OS_SUITE(os_stack);

const node_api_t *d_node_api(void);
const node_api_t *a0_node_api(void);
const node_api_t *a1_node_api(void);
const node_api_t *a2_node_api(void);
const node_api_t *a3_node_api(void);
const node_api_t *a4_node_api(void);
const node_api_t *a5_node_api(void);
const node_api_t *a6_node_api(void);

#define PASS_US 500u               /* one 0.5 ms pass */
#define MS_US 1000u
#define BOOT_TIMEOUT_MS 10000u     /* chain, sync and first frames of every node */
#define RETURN_LOSS_MS 1000u       /* key safety.controller.return_loss_ms */
#define LINK_DOWN_MS 1000u         /* link down time, key safety.link_down_s */
#define SN_LIFETIME_MS 1200u       /* guard time 200 ms x life factor 6 (derived) */
#define STOP_BOUND_PASSES 5u       /* 2.5 ms datagram to safe state at 0.5 ms a pass */
#define PHASES 24u                 /* E-STOP tries of OST-STK-07 */
#define PHASE_BASE_MS 300u         /* settle time before and after one try */
#define PHASE_STEP_MS 37u          /* offset step: odd, so it walks through all phases */
#define NEW_INSTALL 0x0BADF00Du    /* install code of the new block of the commissioning test */
#define SLOT_STRIDE 2048u          /* OS_SOD_SLOT_STRIDE */
#define SOD_E_STATE 1              /* OS_SOD_E_STATE */
#define SOD_OK 0
#define F2_ARMED 1u                /* TFL_ST_ARMED */
#define FAULT_TEST 0x0301u         /* an STS fault code */

typedef const node_api_t *(*api_fn)(void);
static const api_fn device_fn[NODE_LINKS] = {a0_node_api, a1_node_api, a2_node_api, a3_node_api,
                                            a4_node_api, a5_node_api, a6_node_api};

static const node_api_t *D;
static const node_api_t *A[NODE_LINKS];
static uint32_t t_us;
static uint8_t powered[NODE_LINKS]; /* DEVICE k has power */
static uint8_t cut[NODE_LINKS];     /* the cable of DEVICE k is cut (both directions) */
static uint8_t want[NODE_LINKS];    /* CMD flags the CONTROLLER application wants per device */
static uint32_t n_pass_controller; /* passes of the CONTROLLER (diagnosis in a failing run) */

/** Hand every datagram a node sent to the node it is addressed to. Args: from, source ip. */
static void ferry(const node_api_t *from, uint8_t src_ip3)
{
    uint8_t ip[4];
    uint16_t port;
    uint16_t len;
    uint8_t buf[64];
    static const uint8_t src_base[4] = {10u, 0u, 0u, 0u};

    while (from->pop(ip, &port, buf, sizeof buf, &len) != 0) {
        uint8_t src[4] = {src_base[0], src_base[1], src_base[2], src_ip3};
        uint8_t k = (uint8_t)(ip[3] - NODE_IP_BASE);

        if (ip[3] == NODE_IP_CONTROLLER) { /* an DEVICE to the CONTROLLER */
            if (cut[src_ip3 - NODE_IP_BASE] == 0u) {
                (void)D->push(src, NODE_PORT, buf, len);
            }
        } else if (k < NODE_LINKS && powered[k] != 0u && cut[k] == 0u) { /* to DEVICE k */
            (void)A[k]->push(src, NODE_PORT, buf, len);
        }
    }
}

/** One 0.5 ms step of the whole world: the CONTROLLER first, then each powered DEVICE. */
static void step(void)
{
    uint8_t k;

    t_us += PASS_US;
    for (k = 0u; k < NODE_LINKS; k++) {
        /* the application of the CONTROLLER writes its wanted flags */
        D->controller_cmd(k, want[k]);
    }
    D->pass(t_us);
    n_pass_controller++;
    ferry(D, NODE_IP_CONTROLLER);
    for (k = 0u; k < NODE_LINKS; k++) {
        if (powered[k] != 0u) {
            A[k]->pass(t_us);
            ferry(A[k], (uint8_t)(NODE_IP_BASE + k));
        }
    }
}

/** Run for ms milliseconds. Args: ms. */
static void run_ms(uint32_t ms)
{
    uint32_t n = ms * MS_US / PASS_US;
    uint32_t i;

    for (i = 0u; i < n; i++) {
        step();
    }
}

/** DEVICE k is OPERATIONAL, its link is up and so is the CONTROLLER side of the same device. */
static uint8_t device_up(uint8_t k)
{
    return (uint8_t)(A[k]->sn_state(0u) == 2u && D->sn_state(k) == 2u && A[k]->link_up(0u) != 0u &&
                     D->link_up(k) != 0u && D->ret_ok(k) != 0u);
}

/** Run until every device of mask is up. Args: mask, limit ms. Returns: ms used, 0 if not up. */
static uint32_t run_until_up(uint8_t mask, uint32_t limit_ms)
{
    uint32_t t0 = t_us;
    uint32_t ms;
    uint8_t k;

    for (ms = 0u; ms < limit_ms; ms++) {
        uint8_t all = 1u;

        run_ms(1u);
        for (k = 0u; k < NODE_LINKS; k++) {
            if ((mask & (1u << k)) != 0u && device_up(k) == 0u) {
                all = 0u;
            }
        }
        if (all != 0u) {
            return (t_us - t0) / MS_US;
        }
    }
    return 0u;
}

/**
 * Fresh world: CONTROLLER on, the DEVICE of mask on; no cable cut, no flags wanted. Returns: init
 * OK.
 */
static uint8_t world(uint8_t mask)
{
    uint8_t k;
    uint8_t ok = 1u;

    D = d_node_api();
    t_us = 0u;
    n_pass_controller = 0u;
    ok = (uint8_t)(D->power_on(0u, t_us) == OS_STACK_OK);
    for (k = 0u; k < NODE_LINKS; k++) {
        A[k] = device_fn[k]();
        powered[k] = (uint8_t)((mask & (1u << k)) != 0u);
        cut[k] = 0u;
        want[k] = 0u;
        if (powered[k] != 0u) {
            ok = (uint8_t)(ok != 0u && A[k]->power_on(k, t_us) == OS_STACK_OK);
        }
    }
    return ok;
}

OS_TEST(OST_STK_01)
{
    uint8_t k;

    /* every node boots from its own commissioned block: init ok, healthy, PRE-OP after INIT */
    OS_CHECK(world(0x7Fu) != 0u);
    OS_CHECK_EQ_U32(D->role, 2u);
    OS_CHECK(D->healthy() != 0u);
    for (k = 0u; k < NODE_LINKS; k++) {
        OS_CHECK_EQ_U32(A[k]->role, 1u);
        OS_CHECK(A[k]->healthy() != 0u);
        OS_CHECK_EQ_U32(A[k]->sn_state(0u), 1u);
        OS_CHECK_EQ_U32(D->device(k), 0x0102u + k);
        OS_CHECK_EQ_U32(A[k]->device(0u), 0x0102u + k);
        OS_CHECK_EQ_U32(A[k]->slot_event(), 0u);
    }
    OS_CHECK_EQ_U32(D->any_op(), 0u);
}

OS_TEST(OST_STK_02)
{
    uint32_t ms;

    /* the CONTROLLER SCM brings up ONE DEVICE (the other six devices are not there) */
    OS_CHECK(world(0x01u) != 0u);
    ms = run_until_up(0x01u, BOOT_TIMEOUT_MS);
    OS_CHECK(ms != 0u);
    OS_CHECK_EQ_U32(A[0]->sn_state(0u), 2u);
    OS_CHECK_EQ_U32(D->sn_state(0u), 2u);
    OS_CHECK(A[0]->any_op() != 0u);
    OS_CHECK_EQ_U32(D->link_up(1u), 0u); /* an absent device is not up, and no one else is */
    OS_CHECK_EQ_U32(D->ret_ok(1u), 0u);
    OS_CHECK_EQ_U32(D->sn_state(NODE_LINKS), 0u); /* out of range reads INIT */
}

OS_TEST(OST_STK_03)
{
    uint8_t k;
    uint32_t ms;

    /* then all seven: the first one stays up while the others join */
    OS_CHECK(world(0x01u) != 0u);
    OS_CHECK(run_until_up(0x01u, BOOT_TIMEOUT_MS) != 0u);
    for (k = 1u; k < NODE_LINKS; k++) {
        OS_CHECK(A[k]->power_on(k, t_us) == OS_STACK_OK);
        powered[k] = 1u;
    }
    ms = run_until_up(0x7Fu, BOOT_TIMEOUT_MS);
    OS_CHECK(ms != 0u);
    for (k = 0u; k < NODE_LINKS; k++) {
        OS_CHECK(device_up(k) != 0u);
    }
    OS_CHECK_EQ_U32(A[0]->link_up(0u), 1u);
}

OS_TEST(OST_STK_04)
{
    uint8_t why = 0u;

    /* CMD enable and the stop flags reach the application of the DEVICE */
    OS_CHECK(world(0x03u) != 0u);
    OS_CHECK(run_until_up(0x03u, BOOT_TIMEOUT_MS) != 0u);
    OS_CHECK_EQ_U32(A[0]->enable(0u), 0u); /* up, but no enable asked */
    want[0] = OS_CMD_ENABLE;
    run_ms(500u);
    OS_CHECK_EQ_U32(A[0]->enable(0u), 1u);
    OS_CHECK_EQ_U32(A[0]->arm_ok(0u), 1u);
    OS_CHECK_EQ_U32(A[1]->enable(0u), 0u); /* the other device did not ask */
    want[0] = OS_CMD_ENABLE | OS_CMD_STOP_THIS;
    run_ms(300u);
    OS_CHECK_EQ_U32(A[0]->stop(0u, &why), 1u);
    OS_CHECK_EQ_U32(why, TFL_C_STOP_THIS);
    OS_CHECK_EQ_U32(A[0]->enable(0u), 0u);
    OS_CHECK_EQ_U32(A[1]->stop(0u, &why), 0u);
    want[0] = OS_CMD_STOP_ALL;
    run_ms(300u);
    OS_CHECK_EQ_U32(A[0]->stop(0u, &why), 1u);
    OS_CHECK_EQ_U32(why, TFL_C_STOP_ALL);
    want[0] = 0u;
    run_ms(500u);
    OS_CHECK_EQ_U32(A[0]->stop(0u, &why), 0u);
}

OS_TEST(OST_STK_05)
{
    /* STS: state and fault code of the DEVICE return to the CONTROLLER, with the echo of the CMD */
    OS_CHECK(world(0x01u) != 0u);
    OS_CHECK(run_until_up(0x01u, BOOT_TIMEOUT_MS) != 0u);
    A[0]->set_status(F2_ARMED, FAULT_TEST);
    run_ms(400u);
    OS_CHECK_EQ_U32(D->ret_ok(0u), 1u);
    OS_CHECK_EQ_U32(D->ret_state(0u), F2_ARMED);
    OS_CHECK_EQ_U32(D->ret_fault(0u), FAULT_TEST);
    want[0] = OS_CMD_ENABLE; /* a new CMD is echoed in the next STS and the loop stays closed */
    run_ms(500u);
    OS_CHECK_EQ_U32(D->ret_ok(0u), 1u);
    OS_CHECK_EQ_U32(D->link_up(0u), 1u);
}

/** Pass count of the DEVICE k link up, SN OP, until the first falls. Returns: elapsed ms. */
static uint32_t ms_until(uint8_t (*fn)(uint8_t), uint8_t arg, uint32_t limit_ms)
{
    uint32_t t0 = t_us;

    while (fn(arg) != 0u && t_us - t0 < limit_ms * MS_US) {
        step();
    }
    return (t_us - t0) / MS_US;
}

static uint8_t a0_link(uint8_t unused) { (void)unused; return A[0]->link_up(0u); }
static uint8_t a0_op(uint8_t unused) { (void)unused; return (uint8_t)(A[0]->sn_state(0u) == 2u); }

OS_TEST(OST_STK_06)
{
    uint32_t t_link;
    uint32_t t_sn;
    uint8_t why = 0u;

    /* silence: the link goes down at the link-down time, before the SN lifetime ends */
    OS_CHECK(world(0x01u) != 0u);
    OS_CHECK(run_until_up(0x01u, BOOT_TIMEOUT_MS) != 0u);
    want[0] = OS_CMD_ENABLE;
    run_ms(500u);
    OS_CHECK_EQ_U32(A[0]->enable(0u), 1u);
    cut[0] = 1u;
    t_link = ms_until(a0_link, 0u, SN_LIFETIME_MS + LINK_DOWN_MS);
    OS_CHECK_EQ_U32(A[0]->sn_state(0u), 2u); /* the SN is still OPERATIONAL when the link falls */
    OS_CHECK(t_link <= LINK_DOWN_MS + 1u);
    OS_CHECK(t_link + 150u >= LINK_DOWN_MS); /* not earlier than one refresh before it */
    OS_CHECK_EQ_U32(A[0]->enable(0u), 0u);
    OS_CHECK_EQ_U32(A[0]->stop(0u, &why), 0u); /* no stop frame: the link is simply down */
    t_sn = t_link + ms_until(a0_op, 0u, SN_LIFETIME_MS);
    OS_CHECK(t_sn >= t_link);
    OS_CHECK(t_sn <= SN_LIFETIME_MS + 1u);
    OS_CHECK_EQ_U32(A[0]->sn_state(0u), 1u); /* guard lost: back to PRE-OP */
    OS_CHECK_EQ_U32(A[0]->any_op(), 0u);
    cut[0] = 0u; /* the cable is back: the chain restarts and the device comes up again */
    OS_CHECK(run_until_up(0x01u, BOOT_TIMEOUT_MS) != 0u);
}

OS_TEST(OST_STK_07)
{
    uint32_t n;
    uint32_t phase;
    uint8_t why = 0u;

    /* an E-STOP bit set at the CONTROLLER is a stop at the DEVICE within the 2.5 ms bound, whatever
     * the phase of the refresh, the TRes copies and the time request cycle it falls into */
    OS_CHECK(world(0x03u) != 0u);
    OS_CHECK(run_until_up(0x03u, BOOT_TIMEOUT_MS) != 0u);
    for (phase = 0u; phase < PHASES; phase++) {
        want[0] = OS_CMD_ENABLE;
        run_ms(PHASE_BASE_MS + PHASE_STEP_MS * phase);
        OS_CHECK_EQ_U32(A[0]->enable(0u), 1u);
        want[0] = OS_CMD_ENABLE | OS_CMD_ESTOP;
        for (n = 0u; A[0]->stop(0u, &why) == 0u && n < 4u * STOP_BOUND_PASSES; n++) {
            step();
        }
        OS_CHECK_EQ_U32(A[0]->stop(0u, &why), 1u);
        OS_CHECK_EQ_U32(why, TFL_C_ESTOP);
        OS_CHECK(n <= STOP_BOUND_PASSES);
        OS_CHECK_EQ_U32(A[0]->arm_ok(0u), 0u);
        want[0] = 0u; /* the CONTROLLER releases the E-STOP: the device is not stopped for ever */
        run_ms(PHASE_BASE_MS);
        OS_CHECK_EQ_U32(A[0]->stop(0u, &why), 0u);
    }
}

static uint8_t sn_of(uint8_t k) { return (uint8_t)(A[k]->sn_state(0u) == 2u); }

OS_TEST(OST_STK_08)
{
    uint8_t k;
    uint32_t ms;
    uint8_t why = 0u;

    /* one device drops out of OPERATIONAL: the others are not disturbed, and it comes back */
    OS_CHECK(world(0x7Fu) != 0u);
    OS_CHECK(run_until_up(0x7Fu, BOOT_TIMEOUT_MS) != 0u);
    for (k = 0u; k < NODE_LINKS; k++) {
        want[k] = OS_CMD_ENABLE;
    }
    run_ms(600u);
    A[3]->force_preop(0u);
    OS_CHECK_EQ_U32(A[3]->sn_state(0u), 1u);
    OS_CHECK_EQ_U32(A[3]->link_up(0u), 0u);
    for (ms = 0u; ms < RETURN_LOSS_MS && D->ret_ok(3u) != 0u; ms++) {
        run_ms(1u); /* the CONTROLLER learns of it from the guard answer or the missing STS */
        for (k = 0u; k < NODE_LINKS; k++) {
            if (k != 3u) { /* nobody else is disturbed, at any time */
                OS_CHECK(device_up(k) != 0u);
                OS_CHECK_EQ_U32(A[k]->enable(0u), 1u);
                OS_CHECK_EQ_U32(A[k]->stop(0u, &why), 0u);
            }
        }
    }
    OS_CHECK_EQ_U32(D->ret_ok(3u), 0u);
    OS_CHECK_EQ_U32(A[3]->enable(0u), 0u);
    OS_CHECK(run_until_up(0x08u, BOOT_TIMEOUT_MS) != 0u);
    OS_CHECK(sn_of(3u) != 0u);
    run_ms(500u);
    OS_CHECK_EQ_U32(A[3]->enable(0u), 1u);
}

OS_TEST(OST_STK_09)
{
    /* commissioning is refused while an SN is OPERATIONAL (the lock follows OP) */
    OS_CHECK(world(0x01u) != 0u);
    OS_CHECK(run_until_up(0x01u, BOOT_TIMEOUT_MS) != 0u);
    OS_CHECK_EQ_U32(A[0]->commit_new(NEW_INSTALL, 2u), SOD_E_STATE);
    OS_CHECK_EQ_U32(A[0]->install(0u), D->install(0u));
}

OS_TEST(OST_STK_10)
{
    uint32_t old;

    /* a parameter block committed while idle is active after the power cycle (round trip) */
    OS_CHECK(world(0x01u) != 0u);
    old = A[0]->install(0u);
    OS_CHECK(old != NEW_INSTALL);
    OS_CHECK_EQ_U32(A[0]->commit_new(NEW_INSTALL, 2u), SOD_OK);
    OS_CHECK_EQ_U32(A[0]->install(0u), old); /* the old block stays in force until the restart */
    OS_CHECK_EQ_U32(A[0]->reboot(t_us), OS_STACK_OK);
    OS_CHECK_EQ_U32(A[0]->install(0u), NEW_INSTALL);
    OS_CHECK_EQ_U32(A[0]->slot_event(), 0u);
    /*
     * the new install code does not match the CONTROLLER record: CMD is refused, the device stays
     * out
     */
    want[0] = OS_CMD_ENABLE;
    run_ms(3000u);
    OS_CHECK_EQ_U32(A[0]->enable(0u), 0u);
    OS_CHECK_EQ_U32(A[0]->link_up(0u), 0u);
}

OS_TEST(OST_STK_11)
{
    uint32_t old;

    /* a damaged newer slot is ignored at the restart and counted; the next write reuses it */
    OS_CHECK(world(0x01u) != 0u);
    old = A[0]->install(0u);
    OS_CHECK_EQ_U32(A[0]->commit_new(NEW_INSTALL, 2u), SOD_OK); /* goes to slot 1 */
    A[0]->flash_flip(SLOT_STRIDE + 20u, 1u);
    OS_CHECK_EQ_U32(A[0]->reboot(t_us), OS_STACK_OK);
    OS_CHECK_EQ_U32(A[0]->install(0u), old);
    OS_CHECK_EQ_U32(A[0]->slot_event(), 1u);
    OS_CHECK_EQ_U32(A[0]->commit_new(NEW_INSTALL, 3u), SOD_OK); /* again into slot 1 */
    OS_CHECK_EQ_U32(A[0]->reboot(t_us), OS_STACK_OK);
    OS_CHECK_EQ_U32(A[0]->install(0u), NEW_INSTALL);
    OS_CHECK_EQ_U32(A[0]->slot_event(), 0u);
}

OS_TEST(OST_STK_12)
{
    uint32_t ms;

    /* a power cycle of a running device: the chain restarts and the device is up again */
    OS_CHECK(world(0x03u) != 0u);
    OS_CHECK(run_until_up(0x03u, BOOT_TIMEOUT_MS) != 0u);
    OS_CHECK_EQ_U32(A[1]->reboot(t_us), OS_STACK_OK);
    OS_CHECK_EQ_U32(A[1]->sn_state(0u), 1u);
    run_ms(50u);
    OS_CHECK(device_up(0u) != 0u); /* the neighbour never noticed */
    ms = run_until_up(0x03u, BOOT_TIMEOUT_MS);
    OS_CHECK(ms != 0u);
}
