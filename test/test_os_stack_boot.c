/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * test_os_stack_boot.c: unit tests of os_stack in one build variant: the boot stages and their
 * result codes, the os_snmt callbacks and the set_to_OP gate, the receive job (undecodable
 * datagram, SSDO request through the real server), the send guard and the CONTROLLER urgent job.
 * The system behaviour of whole nodes is tested in test/stack/test_os_stack.c (OST-STK-01..12).
 * Test ids: OST-STK-20 to 29.
 */
#include "../src/os_stack_priv.h"
#include "os_port_hw_fake.h"
#include "os_test.h"
#include "tb_sod.h"
#include "tfl.h"

OS_SUITE(os_stack_boot);

#define PORT 9000u
#define CLIENT 0x0123u
#define SSDO_UPLOAD 0x20u
#define OBJ_IDENT 0x1018u
#define SUB_VENDOR 1u
#define SPIN_STEP 1u
#define BAD_SCT_CT 3300u /* below max delay + two refresh periods: os_spdo rule 1 fails */
#define NOW_US 1000000u
#define PASSES 3u

static void cfg(os_port_cfg_t *c)
{
    uint8_t k;

    for (k = 0u; k < OS_NLINKS; k++) {
        c->peer[k].ip[0] = 10u;
        c->peer[k].ip[1] = 0u;
        c->peer[k].ip[2] = 0u;
        c->peer[k].ip[3] = (uint8_t)(1u + k);
        c->peer[k].port = PORT;
        c->peer[k].rx_ok = 0u;
        c->peer[k].tx_ok = 0u;
        c->peer[k].drop = 0u;
    }
    c->n_peers = (uint8_t)OS_NLINKS;
    c->local_port = PORT;
    c->rti_clk_hz = OS_PORT_RTI_CLK_HZ;
    c->tx_stale_ms = OS_PORT_TX_STALE_MS;
    c->jobs_per_pass = OS_PORT_JOBS_PER_PASS;
}

/** Boot with the default block; spin = 1 lets the time self-check see the clock run. */
static int boot(uint8_t spin)
{
    os_port_cfg_t c;
    int r;

    cfg(&c);
    os_stack_set_app(tfl_stack_app());
    os_fake_set_auto_step(spin != 0u ? SPIN_STEP : 0u);
    r = os_stack_init(&c, NOW_US);
    os_fake_set_auto_step(0u);
    return r;
}

OS_TEST(OST_STK_20)
{
    os_port_cfg_t c;

    tb_opts_clear();
    tb_load(0u, 1u);
    OS_CHECK_EQ_U32(boot(1u), OS_STACK_OK);
    OS_CHECK_EQ_U32(os_stack_init_result(), OS_STACK_OK);
    OS_CHECK(os_stack_healthy() != 0u);
    OS_CHECK_EQ_U32(os_stack_slot_event(), 0u);
    OS_CHECK_EQ_U32(os_stack_any_op(), 0u);
    OS_CHECK_EQ_U32(os_stack_sn_state(0u), OS_SN_PREOP);
    OS_CHECK(os_stack_sod() == os_stack_i.sod);
    /* the time base does not run: the self-check fails (class L in the application) */
    OS_CHECK_EQ_U32(boot(0u), OS_STACK_E_TIME);
    OS_CHECK(os_stack_healthy() == 0u);
    /* a port configuration os_port refuses: no peers */
    cfg(&c);
    c.n_peers = 0u;
    os_stack_set_app(tfl_stack_app());
    OS_CHECK_EQ_U32(os_stack_init(&c, NOW_US), OS_STACK_E_PORT);
    OS_CHECK(os_stack_healthy() == 0u);
    /* no commissioned block: the SOD stage fails first, the app stage fails too (identity 0) */
    os_fake_reset();
    OS_CHECK_EQ_U32(boot(1u), OS_STACK_E_SOD);
    OS_CHECK_EQ_U32(os_stack_sn_state(0u), OS_SN_PREOP);
    OS_CHECK(os_stack_healthy() == 0u);
}

OS_TEST(OST_STK_21)
{
    os_sn_t other;
    uint8_t g = 0u;
    uint8_t cd = 0u;

    /* a block whose timing breaks os_spdo rule 1: the node boots but is kept out of OP */
    tb_opts_clear();
    tb_load(0u, 1u);
    tb_v[0].sct = BAD_SCT_CT;
    tb_flash_slot(0u, tb_buf, tb_slot_build(tb_buf, (uint8_t)(OS_SNMT_WITH_SCM != 0u ? TB_CONTROLLER
                                                                                     : TB_DEVICE),
                                            (uint8_t)OS_SOD_INST, 1u, tb_v));
    OS_CHECK_EQ_U32(boot(1u), OS_STACK_E_SPDO);
    OS_CHECK_EQ_U32(os_spdo_cfg_ok(os_stack_spdo(0u)), 0u);
    OS_CHECK_EQ_U32(os_snmt_cb_op_gate((os_sn_t *)(uintptr_t)os_stack_sn(0u), &g, &cd),
                    OS_GATE_FAIL);
    OS_CHECK_EQ_U32(g, OS_STACK_FAIL_GROUP_PARAM);
    OS_CHECK_EQ_U32(cd, OS_STACK_FAIL_CODE_PARAM);
    /* a good block: the gate opens, enter and leave move the any-OP flag and the lock */
    tb_load(0u, 1u);
    OS_CHECK_EQ_U32(boot(1u), OS_STACK_OK);
    OS_CHECK_EQ_U32(os_snmt_cb_op_gate((os_sn_t *)(uintptr_t)os_stack_sn(0u), &g, &cd),
                    OS_GATE_OK);
    /* the whole SOD is checked again at set_to_OP: a bit flipped in flash fails the gate */
    os_fake_flash_flip_bit(20u, 1u);
    OS_CHECK_EQ_U32(os_snmt_cb_op_gate((os_sn_t *)(uintptr_t)os_stack_sn(0u), &g, &cd),
                    OS_GATE_FAIL);
    tb_load(0u, 1u);
    OS_CHECK_EQ_U32(boot(1u), OS_STACK_OK);
    os_snmt_cb_enter_op((os_sn_t *)(uintptr_t)os_stack_sn(0u));
    OS_CHECK_EQ_U32(os_stack_any_op(), 1u);
    {
        os_sod_commit_t c;
        OS_CHECK(os_sod_commit_begin(&c, (os_sod_role_t)(OS_SNMT_WITH_SCM != 0u ? TB_CONTROLLER
                                                                                : TB_DEVICE),
                                     tb_slot_build(tb_buf, (uint8_t)(OS_SNMT_WITH_SCM != 0u
                                         ? TB_CONTROLLER : TB_DEVICE), (uint8_t)OS_SOD_INST, 2u,
                                         tb_v)) == OS_SOD_E_STATE);
    }
    os_snmt_cb_leave_op((os_sn_t *)(uintptr_t)os_stack_sn(0u));
    OS_CHECK_EQ_U32(os_stack_any_op(), 0u);
    /* an SN that is not one of ours (a unit test double) is ignored by all three */
    os_snmt_cb_enter_op(&other);
    os_snmt_cb_leave_op(&other);
    OS_CHECK_EQ_U32(os_snmt_cb_op_gate(&other, &g, &cd), OS_GATE_OK);
    OS_CHECK_EQ_U32(os_stack_any_op(), 0u);
}

OS_TEST(OST_STK_22)
{
    /* before os_stack_init nothing runs and the readers answer safely */
    os_stack_test_reset();
    os_stack_pass(NOW_US);
    OS_CHECK(os_stack_healthy() == 0u);
    OS_CHECK_EQ_U32(os_stack_init_result(), OS_STACK_OK);
    OS_CHECK_EQ_U32(os_stack_sn_state(OS_NLINKS), OS_SN_INIT);
    OS_CHECK(os_stack_sn(OS_NLINKS) == NULL);
    OS_CHECK(os_stack_spdo(OS_NLINKS) == NULL);
    OS_CHECK(os_stack_sn(0u) != NULL && os_stack_spdo(0u) != NULL);
}

/** Pass a few times so a datagram is received, handled and started. */
static void passes(void)
{
    uint8_t k;

    for (k = 0u; k < PASSES; k++) {
        os_fake_advance_ticks(OS_PASS_US / OS_CT_US);
        os_stack_pass(os_port_time_us());
    }
}

/** Boot the default block and put the fake clock at the boot time. */
static void clean_boot(void)
{
    tb_opts_clear();
    tb_load(0u, 1u);
    OS_CHECK_EQ_U32(boot(1u), OS_STACK_OK);
    os_fake_set_ticks(NOW_US / OS_CT_US);
}

/**
 * Drop everything the node has sent (the DEVICE's first reset-guarding frame, CONTROLLER requests).
 */
static void drain(void)
{
    uint8_t sip[4];
    uint8_t out[OS_PORT_FRAME_MAX];
    uint16_t sport;
    uint16_t len;

    while (os_fake_pop_sent(sip, &sport, out, sizeof out, &len) != 0) {
    }
}

/** Sum of the reject counters an undecodable datagram can raise. */
static uint32_t rejects(void)
{
    return os_stat_get(OS_REJ_CRC1) + os_stat_get(OS_REJ_CRC2) + os_stat_get(OS_REJ_COMPARE) +
           os_stat_get(OS_REJ_TYPE) + os_stat_get(OS_REJ_RANGE);
}

OS_TEST(OST_STK_23)
{
    static const uint8_t ip[4] = {10u, 0u, 0u, 1u};
    uint8_t junk[OS_FRAME_LEN_MIN] = {0u};
    uint32_t bad;

    /* an undecodable datagram is counted by os_frame and handled as nothing */
    clean_boot();
    bad = rejects();
    OS_CHECK(os_fake_inject_datagram(ip, PORT, junk, sizeof junk) == 0);
    passes();
    OS_CHECK(rejects() > bad);
}

OS_TEST(OST_STK_26)
{
    static const uint8_t ip[4] = {10u, 0u, 0u, 1u};
    uint8_t dg[OS_PORT_FRAME_MAX];
    uint8_t out[OS_PORT_FRAME_MAX];
    uint8_t sip[4];
    uint16_t sport;
    uint16_t len;
    os_frame_t f = {0};
    os_frame_t rsp = {0};

    /* an SSDO read of 1018h/01 is answered through the real server on the same connection */
    clean_boot();
    passes();
    drain();
    f.adr = os_stack_i.sn_par[0].sadr;
    f.tadr = CLIENT;
    f.sdn = os_stack_i.ctx[0].sdn_expect;
    f.ct = 1u;
    f.id6 = OS_SSDO_ID_REQ;
    f.le = 4u;
    f.cls = (uint8_t)OS_FT_SSDO_REQ;
    f.db[0] = SSDO_UPLOAD;
    os_put_u16(&f.db[1], OBJ_IDENT);
    f.db[3] = SUB_VENDOR;
    len = os_frame_encode(&f, &os_stack_i.ctx[0], dg, sizeof dg);
    OS_CHECK(len != 0u);
    OS_CHECK(os_fake_inject_datagram(ip, PORT, dg, len) == 0);
    passes();
    /* the SCM or the reset guarding may also have sent a frame: find the SSDO response */
    while (os_fake_pop_sent(sip, &sport, out, sizeof out, &len) != 0) {
        os_frame_t g;

        OS_CHECK_EQ_U32(sport, PORT);
        if (os_frame_decode(out, len, &os_stack_i.ctx[0], &g) == OS_REJ_NONE &&
            g.cls == (uint8_t)OS_FT_SSDO_RSP) {
            rsp = g;
        }
    }
    OS_CHECK_EQ_U32(rsp.cls, (uint8_t)OS_FT_SSDO_RSP);
    OS_CHECK_EQ_U32(rsp.adr, CLIENT);
}

OS_TEST(OST_STK_24)
{
    os_frame_t f = {0};
    uint32_t internal;

    /* the send guard: an instance out of range sends nothing; a frame the encoder refuses
     * is counted INTERNAL by os_frame and never reaches os_port */
    tb_opts_clear();
    tb_load(0u, 1u);
    OS_CHECK_EQ_U32(boot(1u), OS_STACK_OK);
    f.adr = 1u;
    f.id6 = OS_SSDO_ID_RSP;
    os_stack_i_send((uint8_t)OS_NLINKS, &f, 0u);
    OS_CHECK_EQ_U32(os_port_stat(OS_PORT_CTR_TX_REFUSED), 0u);
    internal = os_stat_get(OS_REJ_INTERNAL);
    f.adr = 0u;
    os_stack_i_send(0u, &f, 0u);
    OS_CHECK(os_stat_get(OS_REJ_INTERNAL) > internal);
    OS_CHECK_EQ_U32(os_port_stat(OS_PORT_CTR_TX_REFUSED), 0u);
    OS_CHECK(os_stack_healthy() == 0u); /* an internal fault of the codec is sticky until boot */
}

/** Encode f and hand it to the node as a datagram from the peer of connection 0. */
static void inject(os_frame_t *f)
{
    static const uint8_t ip[4] = {10u, 0u, 0u, 1u};
    uint8_t dg[OS_PORT_FRAME_MAX];
    uint16_t len = os_frame_encode(f, &os_stack_i.ctx[0], dg, sizeof dg);

    OS_CHECK(len != 0u);
    OS_CHECK(os_fake_inject_datagram(ip, PORT, dg, len) == 0);
}

OS_TEST(OST_STK_27)
{
    os_frame_t f = {0};
    uint32_t internal;

    /* frames with no work for this node: an SNMT response (the DEVICE's SN gives no answer, the
     * CONTROLLER's SCM digests it), an SSDO request for another node and an SSDO response */
    clean_boot();
    passes();
    drain();
    f.adr = 1u;
    f.tadr = os_stack_i.sn_par[0].sadr;
    f.sdn = os_stack_i.ctx[0].sdn_expect;
    f.id6 = 0x2Du; /* SNMT service response */
    f.le = 1u;
    f.db[0] = 0x03u; /* status OP */
    inject(&f);
    f.id6 = OS_SSDO_ID_REQ;
    f.adr = (uint16_t)(os_stack_i.sn_par[0].sadr + 1u);
    f.tadr = CLIENT;
    f.le = 4u;
    f.ct = 1u;
    f.db[0] = SSDO_UPLOAD;
    inject(&f);
    f.id6 = OS_SSDO_ID_RSP;
    f.le = 8u;
    f.db[0] = 0x04u;
    inject(&f);
    internal = os_stat_get(OS_REJ_INTERNAL);
    passes();
    passes();
    OS_CHECK_EQ_U32(os_stat_get(OS_REJ_INTERNAL), internal);
    OS_CHECK(os_stack_healthy() != 0u);
}

#if OS_SNMT_WITH_SCM
OS_TEST_CONTROLLER(OST_STK_25)
{
    /* an urgent CMD for a device whose SN is not OPERATIONAL cannot be sent: it is dropped */
    tb_opts_clear();
    tb_load(0u, 1u);
    OS_CHECK_EQ_U32(boot(1u), OS_STACK_OK);
    tfl_controller_cmd(0u, OS_CMD_ESTOP);
    os_fake_set_ticks(NOW_US / OS_CT_US);
    os_stack_pass(NOW_US);
    OS_CHECK_EQ_U32(os_stack_i.urgent_mask, 0u);
    OS_CHECK_EQ_U32(os_fake_sent_count(), 0u);
}

OS_TEST_CONTROLLER(OST_STK_28)
{
    uint32_t sent;

    /* an urgent CMD of an OPERATIONAL device leaves at once; a second one in the same clock tick
     * cannot be built (CT must advance) and stays pending for the next pass */
    tb_opts_clear();
    tb_load(0u, 1u);
    OS_CHECK_EQ_U32(boot(1u), OS_STACK_OK);
    os_fake_set_ticks(NOW_US / OS_CT_US);
    os_snmt_cb_enter_op((os_sn_t *)(uintptr_t)os_stack_sn(0u));
    sent = os_stat_get(OS_STAT_TX_OK);
    tfl_controller_cmd(0u, OS_CMD_ESTOP);
    os_stack_pass(NOW_US);
    OS_CHECK_EQ_U32(os_stack_i.urgent_mask, 0u);
    OS_CHECK(os_stat_get(OS_STAT_TX_OK) > sent); /* encoded and queued in the same pass */
    tfl_controller_cmd(0u, (uint8_t)(OS_CMD_ESTOP | OS_CMD_STOP_ALL));
    os_stack_pass(NOW_US);
    OS_CHECK_EQ_U32(os_stack_i.urgent_mask, 1u);
    os_fake_advance_ticks(OS_PASS_US / OS_CT_US);
    os_stack_pass(NOW_US + OS_PASS_US);
    OS_CHECK_EQ_U32(os_stack_i.urgent_mask, 0u);
}
#endif

#if OS_SNMT_WITH_SCM
OS_TEST_CONTROLLER(OST_STK_29)
{
    uint8_t seq;
    uint8_t k;

    /* the first periodic CMD of device 6 waits 6 x refresh / 7; device 0 does not wait */
    tb_opts_clear();
    tb_load(0u, 1u);
    OS_CHECK_EQ_U32(boot(1u), OS_STACK_OK);
    os_fake_set_ticks(NOW_US / OS_CT_US);
    os_stack_pass(NOW_US); /* the CT clock starts */
    os_snmt_cb_enter_op((os_sn_t *)(uintptr_t)os_stack_sn(6u));
    OS_CHECK_EQ_U32(os_stack_i.hold_mask, 1u << 6);
    seq = os_stack_spdo(6u)->tx[0].seq;
    for (k = 0u; k < PASSES; k++) {
        os_fake_advance_ticks(OS_PASS_US / OS_CT_US);
        os_stack_pass(os_port_time_us());
    }
    OS_CHECK_EQ_U32(os_stack_spdo(6u)->tx[0].seq, seq); /* held: nothing built yet */
    os_fake_advance_ticks(tfl_stagger_us(6u, TFL_LINKS) / OS_CT_US);
    os_stack_pass(os_port_time_us());
    os_stack_pass(os_port_time_us() + OS_PASS_US);
    OS_CHECK_EQ_U32(os_stack_i.hold_mask, 0u);
    OS_CHECK(os_stack_spdo(6u)->tx[0].seq != seq);
    os_snmt_cb_enter_op((os_sn_t *)(uintptr_t)os_stack_sn(0u)); /* no stagger for device 0 */
    OS_CHECK_EQ_U32(os_stack_i.hold_mask, 0u);
    os_snmt_cb_enter_op((os_sn_t *)(uintptr_t)os_stack_sn(5u));
    os_snmt_cb_leave_op((os_sn_t *)(uintptr_t)os_stack_sn(5u)); /* leaving clears the hold */
    OS_CHECK_EQ_U32(os_stack_i.hold_mask, 0u);
}
#endif

/* OST-STK-30: the default hooks (no application) do nothing and refuse nothing; a NULL table
 * installs them again. */
OS_TEST(OST_STK_30)
{
    const os_stack_app_t *n = os_stack_no_app();

    os_stack_set_app(NULL);
    OS_CHECK(os_stack_app_p == n);
    OS_CHECK_EQ_U32(n->init(NULL, NULL, 0u), 0u);
    n->tick(0u);
    n->link_op(0u, 1u, 0u);
    OS_CHECK_EQ_U32(n->urgent_take(0u), 0u);
    OS_CHECK_EQ_U32(n->first_frame_offset_us(0u, 1u), 0u);
    os_stack_set_app(tfl_stack_app());
    OS_CHECK(os_stack_app_p == tfl_stack_app());
}
