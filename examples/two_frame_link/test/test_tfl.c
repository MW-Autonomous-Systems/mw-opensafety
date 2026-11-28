/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * test_tfl.c: unit tests of tfl, part common to both variants (tests OST-APP-01, 11, 21
 * and OST-APP-24, the default table). DEVICE tests are in
 * test_tfl_device.c, CONTROLLER tests in test_tfl_controller.c; OST-APP-22 is run by the interop
 * harness (iop/).
 * Uses the fake table of tb_tfl.c.
 */
#include <string.h>

#include "os_test.h"
#include "tb_tfl.h"

OS_SUITE(tfl);

#define SEQ0 1u

OS_TEST(OST_APP_01)
{
    /* Records through the os_sod packing: CMD 9 byte payload, STS 12 byte payload. */
    os_sod_t sod;
    uint8_t pl[OS_SPDO_PAYLOAD_STS];
    const uint8_t f5b[OS_SPDO_PAYLOAD_CMD] = {0x34, 0x12, 0x01, 0xD4, 0xC3, 0xB2, 0xA1, 0, 0};
    const uint8_t f7b[OS_SPDO_PAYLOAD_STS] = {0x34, 0x12, 0xD4, 0xC3, 0xB2, 0xA1,
                                             0x02, 0x23, 0x01, 0x45, 0, 0};
    os_cmd_t a = {0x1234u, 0x01u, 0xA1B2C3D4u, 0u, 0u};
    os_sts_t b = {0x1234u, 0xA1B2C3D4u, 2u, 0x0123u, 0x45u, 0u, 0u};
    os_cmd_t a2;
    os_sts_t b2;

    (void)memset(&sod, 0, sizeof sod);
#if !OS_SNMT_WITH_SCM
    os_sod_sts_set(&sod, 0u, 0u, &b);
    OS_CHECK_EQ_U32(os_sod_pack(&sod, 0u, 0u, pl), OS_SPDO_PAYLOAD_STS);
    OS_CHECK_MEM(pl, f7b, sizeof f7b);
    OS_CHECK(os_sod_unpack(&sod, 0u, 0u, f5b, OS_SPDO_PAYLOAD_CMD) == 1);
    os_sod_cmd_get(&sod, 0u, 0u, &a2);
    OS_CHECK(a2.device_id == a.device_id && a2.flags == a.flags &&
             a2.install_code == a.install_code);
    (void)b2;
#else
    os_sod_cmd_set(&sod, 0u, 0u, &a);
    OS_CHECK_EQ_U32(os_sod_pack(&sod, 0u, 0u, pl), OS_SPDO_PAYLOAD_CMD);
    OS_CHECK_MEM(pl, f5b, sizeof f5b);
    OS_CHECK(os_sod_unpack(&sod, 0u, 0u, f7b, OS_SPDO_PAYLOAD_STS) == 1);
    os_sod_sts_get(&sod, 0u, 0u, &b2);
    OS_CHECK(b2.device_id == b.device_id && b2.state == b.state && b2.fault_code == b.fault_code);
    OS_CHECK(b2.echo_seq == b.echo_seq && b2.install_code == b.install_code);
    (void)a2;
#endif
}

OS_TEST(OST_APP_11)
{
    uint8_t s;
    tba_boot(1u);
    tfl_sn_op(0u, 1u, tba_now);
    for (s = 0u; s <= TFL_ST_MAX; s++) {
        tfl_cause_t c = tfl_class_s(0u, s);
        OS_CHECK(c != TFL_C_SN_NOT_OP);
    }
    tfl_sn_op(0u, 0u, tba_now);
    for (s = 0u; s <= TFL_ST_MAX; s++) {
        tfl_cause_t c = tfl_class_s(0u, s);
        uint8_t armed = (uint8_t)(s == TFL_ST_ARMED || s == TFL_ST_TAKEOVER ||
                                  s == TFL_ST_CONTROL || s == TFL_ST_DEGRADED);
        OS_CHECK(c == (armed != 0u ? TFL_C_SN_NOT_OP : TFL_C_NONE));
    }
    OS_CHECK(tfl_class_s(TFL_LINKS, TFL_ST_ARMED) == TFL_C_NONE); /* no such link */
    tfl_sn_op(TFL_LINKS, 1u, tba_now);                             /* ignored */
}

OS_TEST(OST_APP_21)
{
    os_sod_ident_t keep;
    tfl_cause_t why = TFL_C_NONE;
    tba_reset();
    OS_CHECK(tfl_init(0u, tba_now) == TFL_E_ARG);
    OS_CHECK(tfl_init((uint8_t)(TFL_LINKS + 1u), tba_now) == TFL_E_ARG);
    keep = tba[0].id;
    tba[0].id.install_code = 0u;
    OS_CHECK(tfl_init(1u, tba_now) == TFL_E_IDENT);
    OS_CHECK(tfl_link(0u) == NULL); /* nothing is served after a failed init */
    tba[0].id = keep;
    tba[0].id.device_id = 0u;
    OS_CHECK(tfl_init(1u, tba_now) == TFL_E_IDENT);
    tba[0].id = keep;
    tfl_bind(NULL);
    OS_CHECK(tfl_init(1u, tba_now) == TFL_E_BIND);
    tba_reset();
    OS_CHECK(tfl_init(1u, tba_now) == TFL_OK);
    tfl_tick(tba_now); /* a tick before init does nothing; here it just runs */
    OS_CHECK(tfl_stop(TFL_LINKS, NULL) == 1); /* an unknown link counts as a stop */
    OS_CHECK(tfl_stop(TFL_LINKS, &why) == 1 && why == TFL_C_LINK_DOWN);
    OS_CHECK(tfl_link_up(TFL_LINKS) == 0 && tfl_enable(TFL_LINKS) == 0);
}


OS_TEST(OST_APP_24)
{
    /* The default table forwards to os_sod and os_spdo; both are plain structs here. */
    static os_sod_t sod;
    static os_spdo_t spdo[TFL_LINKS];
    tfl_io_t io;
    os_safe_cause_t why = SAFE_NONE;
    os_cmd_t cmd = {0x1234u, 0x02u, 0xA1B2C3D4u, 5u, 0u};
    os_cmd_t g5;
    os_sts_t sts = {0x1234u, 0xA1B2C3D4u, 3u, 0x0102u, 7u, 8u, 0u};
    os_sts_t g7;
    os_sod_ident_t id;
    static os_spdo_tx_cfg_t txcfg;
    uint8_t peek[OS_SPDO_PEEK_MAX] = {1, 2, 3, 4, 5, 6, 7};

    (void)memset(&sod, 0, sizeof sod);
    (void)memset(spdo, 0, sizeof spdo);
    txcfg.payload_len = OS_SNMT_WITH_SCM != 0u ? OS_SPDO_PAYLOAD_CMD : OS_SPDO_PAYLOAD_STS;
    spdo[0].tx[0].cfg = &txcfg; /* os_spdo_tx_put needs the snapshot of its Tx */
    tfl_io_default(&io, &sod, spdo);
    OS_CHECK(io.rx_state(io.ctx, 0u, &why) == RXD_OFF);
    OS_CHECK(io.rx_peek(io.ctx, 0u) == NULL);
    spdo[0].rx[0].data_state = RXD_LIVE;
    spdo[0].rx[0].safe_cause = SAFE_SCT;
    OS_CHECK(io.rx_state(io.ctx, 0u, &why) == RXD_LIVE && why == SAFE_SCT);
    (void)memcpy(spdo[0].rx[0].peek, peek, sizeof peek);
    spdo[0].rx[0].flags = 0x08u; /* b3 peek_valid */
    OS_CHECK(io.rx_peek(io.ctx, 0u) != NULL && io.rx_peek(io.ctx, 0u)[6] == 7u);
    io.cmd_set(io.ctx, 0u, &cmd);
    io.cmd_get(io.ctx, 0u, &g5);
    OS_CHECK(g5.device_id == cmd.device_id && g5.flags == cmd.flags && g5.seq == cmd.seq);
    io.sts_set(io.ctx, 0u, &sts);
    io.sts_get(io.ctx, 0u, &g7);
    OS_CHECK(g7.device_id == sts.device_id && g7.state == sts.state && g7.echo_seq == sts.echo_seq);
    spdo[0].tx[0].seq = 42u;
    OS_CHECK_EQ_U32(io.tx_seq(io.ctx, 0u), 42u);
    io.tx_put(io.ctx, 0u);
    OS_CHECK_EQ_U32(io.scm_op(io.ctx, 0u), 0u);
    io.ident(io.ctx, 0u, &id);
}
