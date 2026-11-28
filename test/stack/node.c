/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * node.c: one stack node of the integration test: block builder, power on and reboot, the
 * pass and the readers, over the real os_stack and the fake hardware seam. Built per variant;
 * see node.h.
 * The role of the board application is played here: the STS state and fault of an DEVICE.
 */
#include "node.h"

#include "os_port_hw_fake.h"
#include "os_stack.h"
#include "tb_sod.h"
#include "tfl.h"

#define ROLE ((uint8_t)(OS_SNMT_WITH_SCM != 0u ? TB_CONTROLLER : TB_DEVICE))
#define BOOT_SPIN_STEP 1u /* fake ticks added per os_hw_ticks call during the time selftest */
#define TICKS_PER_US_DIV OS_CT_US
#define TX_CHUNK 64u      /* bytes per commissioning chunk */
#define FIRST_GEN 1u

static uint8_t f2_state;
static uint16_t f2_fault;
static uint8_t this_idx;
static uint8_t file[TB_SLOT_MAX];
static uint16_t file_len;

/** Values of DEVICE k as the CONTROLLER record and the DEVICE block both need them. */
static void device_values(tb_inst_t *v, uint8_t k)
{
    tb_inst_default(v, k, TB_DEVICE);
}

/** Build the slot file of this node into file[]; install replaces the install code if != 0. */
static void build_file(uint8_t idx, uint32_t gen, uint32_t install)
{
    uint8_t k;

    tb_opts_clear();
    if (ROLE == TB_DEVICE) {
        device_values(&tb_v[0], idx);
        tb_v[0].install = install != 0u ? install : tb_v[0].install;
        file_len = tb_slot_build(file, TB_DEVICE, 1u, gen, tb_v);
        return;
    }
    for (k = 0u; k < OS_SOD_INST; k++) {
        tb_inst_t a;

        tb_inst_default(&tb_v[k], k, TB_CONTROLLER);
        device_values(&a, k);
        tb_v[k].install = install != 0u ? install : tb_v[k].install;
        /* the remote record names the DEVICE k exactly as its own block does */
        tb_v[k].r_sadr = a.tx_sadr;
        tb_v[k].r_ts = a.stamp;
        {
            uint8_t j;
            for (j = 0u; j < 6u; j++) {
                tb_v[k].r_udid[j] = a.udid[j];
            }
        }
    }
    file_len = tb_slot_build(file, TB_CONTROLLER, (uint8_t)OS_SOD_INST, gen, tb_v);
}

/**
 * The port configuration of this node: peers are the CONTROLLER (DEVICE) or the devices
 * (CONTROLLER).
 */
static void port_cfg(os_port_cfg_t *c)
{
    uint8_t k;

    for (k = 0u; k < OS_NLINKS; k++) {
        c->peer[k].ip[0] = 10u;
        c->peer[k].ip[1] = 0u;
        c->peer[k].ip[2] = 0u;
        c->peer[k].ip[3] = (uint8_t)(ROLE == TB_DEVICE ? NODE_IP_CONTROLLER : NODE_IP_BASE + k);
        c->peer[k].port = NODE_PORT;
        c->peer[k].rx_ok = 0u;
        c->peer[k].tx_ok = 0u;
        c->peer[k].drop = 0u;
    }
    c->n_peers = (uint8_t)OS_NLINKS;
    c->local_port = NODE_PORT;
    c->rti_clk_hz = OS_PORT_RTI_CLK_HZ;
    c->tx_stale_ms = OS_PORT_TX_STALE_MS;
    c->jobs_per_pass = (uint8_t)(ROLE == TB_DEVICE ? OS_PORT_JOBS_PER_PASS : OS_PORT_JOBS_MAX);
}

/** os_stack_init with the time self-check running on a stepping fake clock. */
static int boot_stack(uint32_t now_us)
{
    os_port_cfg_t c;
    int r;

    port_cfg(&c);
    os_stack_set_app(tfl_stack_app());
    os_fake_set_auto_step(BOOT_SPIN_STEP);
    r = os_stack_init(&c, now_us);
    os_fake_set_auto_step(0u);
    os_fake_set_ticks(now_us / TICKS_PER_US_DIV);
    return r;
}

static int n_power_on(uint8_t idx, uint32_t now_us)
{
    this_idx = idx;
    f2_state = TFL_ST_IDLE;
    f2_fault = 0xFFFFu;
    os_fake_reset();
#ifdef OS_HOST_TEST
    os_spdo_test_reset_clock();
#endif
    build_file(idx, FIRST_GEN, 0u);
    tb_flash_slot(0u, file, file_len);
    return boot_stack(now_us);
}

static int n_reboot(uint32_t now_us)
{
#ifdef OS_HOST_TEST
    os_spdo_test_reset_clock();
#endif
    return boot_stack(now_us);
}

static void n_pass(uint32_t now_us)
{
    os_fake_set_ticks(now_us / TICKS_PER_US_DIV);
    os_stack_pass(now_us);
#if !OS_SNMT_WITH_SCM
    tfl_sc_status(f2_state, f2_fault);
#endif
}

static int n_pop(uint8_t ip[4], uint16_t *port, uint8_t *buf, uint16_t cap, uint16_t *len)
{
    return os_fake_pop_sent(ip, port, buf, cap, len);
}

static int n_push(const uint8_t ip[4], uint16_t port, const uint8_t *buf, uint16_t len)
{
    return os_fake_inject_datagram(ip, port, buf, len);
}

static uint8_t n_sn_state(uint8_t i) { return (uint8_t)os_stack_sn_state(i); }
static uint8_t n_any_op(void) { return os_stack_any_op(); }
static uint8_t n_healthy(void) { return os_stack_healthy(); }
static uint8_t n_slot_event(void) { return os_stack_slot_event(); }
static uint32_t n_stat(uint8_t id) { return os_stat_get(id); }
static uint8_t n_link_up(uint8_t i) { return tfl_link_up(i); }
static uint8_t n_enable(uint8_t i) { return tfl_enable(i); }
static uint8_t n_arm_ok(uint8_t i) { return tfl_arm_ok(i); }

static uint8_t n_stop(uint8_t i, uint8_t *why)
{
    tfl_cause_t c = TFL_C_NONE;
    uint8_t r = tfl_stop(i, &c);

    if (why != NULL) {
        *why = (uint8_t)c;
    }
    return r;
}

#if OS_SNMT_WITH_SCM
static uint8_t n_ret_ok(uint8_t i) { return tfl_controller_ret(i)->ret_ok; }
static uint8_t n_ret_state(uint8_t i) { return tfl_controller_ret(i)->ret_state; }
static uint16_t n_ret_fault(uint8_t i) { return tfl_controller_ret(i)->ret_fault; }
static void n_controller_cmd(uint8_t i, uint8_t flags) { tfl_controller_cmd(i, flags); }
#else
static uint8_t n_ret_ok(uint8_t i) { (void)i; return 0u; }
static uint8_t n_ret_state(uint8_t i) { (void)i; return 0u; }
static uint16_t n_ret_fault(uint8_t i) { (void)i; return 0u; }
static void n_controller_cmd(uint8_t i, uint8_t flags) { (void)i; (void)flags; }
#endif

static void n_set_status(uint8_t state, uint16_t fault)
{
    f2_state = state;
    f2_fault = fault;
}

static void n_force_preop(uint8_t i)
{
    const os_sn_t *sn = os_stack_sn(i);

    if (sn != NULL) {
        os_snmt_sn_force_preop((os_sn_t *)(uintptr_t)sn, 2u, 1u);
    }
}

static uint32_t n_install(uint8_t i)
{
    os_sod_ident_t id;

    os_sod_ident_get(os_stack_sod(), i, &id);
    return id.install_code;
}

static uint16_t n_device(uint8_t i)
{
    os_sod_ident_t id;

    os_sod_ident_get(os_stack_sod(), i, &id);
    return id.device_id;
}

static int n_commit_new(uint32_t install, uint32_t gen)
{
    os_sod_commit_t c;
    uint16_t off;
    os_sod_res_t r;

    build_file(this_idx, gen, install);
    r = os_sod_commit_begin(&c, (os_sod_role_t)ROLE, file_len);
    for (off = 0u; r == OS_SOD_OK && off < file_len; off = (uint16_t)(off + TX_CHUNK)) {
        uint16_t n = (uint16_t)(file_len - off);

        n = n < TX_CHUNK ? n : TX_CHUNK;
        r = os_sod_commit_chunk(&c, off, &file[off], n);
    }
    return r == OS_SOD_OK ? (int)os_sod_commit_end(&c) : (int)r;
}

static void n_flash_flip(uint32_t off, uint8_t bit) { os_fake_flash_flip_bit(off, bit); }

static const node_api_t api = {
    ROLE, n_power_on, n_reboot, n_pass, n_pop, n_push, n_sn_state, n_any_op, n_healthy,
    n_slot_event, n_stat, n_link_up, n_enable, n_stop, n_arm_ok, n_ret_ok, n_ret_state,
    n_ret_fault, n_controller_cmd, n_set_status, n_force_preop, n_install, n_device, n_commit_new,
    n_flash_flip};

const node_api_t *node_api(void) { return &api; }
