/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * test_tfl_controller.c: unit tests of tfl, CONTROLLER part (tests OST-APP-16 to 20).
 * Built for the controller configuration only.
 */
#include "os_types.h"

#if OS_SNMT_WITH_SCM
#include <string.h>

#include "os_test.h"
#include "tb_tfl.h"

OS_SUITE(tfl_controller);

#define ALL_STOP OS_CMD_STOP_ALL

OS_TEST_CONTROLLER(OST_APP_16)
{
    uint8_t i;
    tba_boot((uint8_t)TFL_LINKS);
    for (i = 0u; i < TFL_LINKS; i++) { /* stop all devices in one pass */
        tfl_controller_cmd(i, ALL_STOP);
        OS_CHECK_EQ_U32(tfl_tx_take(i), TFL_TX_URGENT);
        OS_CHECK_EQ_U32(tba[i].puts, 1u);
        OS_CHECK_EQ_U32(tba[i].last_cmd.flags, ALL_STOP);
        OS_CHECK_EQ_U32(tba[i].last_cmd.device_id, TBA_DEVICE + i);
        OS_CHECK_EQ_U32(tba[i].last_cmd.install_code, TBA_INSTALL);
        OS_CHECK_EQ_U32(tfl_tx_take(i), TFL_TX_NONE); /* taken */
    }
    tfl_controller_cmd(0u, OS_CMD_ENABLE); /* b0 set, the stop gone: periodic class */
    OS_CHECK_EQ_U32(tfl_tx_take(0u), TFL_TX_NORMAL);
    tfl_controller_cmd(0u, OS_CMD_ENABLE); /* no change, no event */
    OS_CHECK_EQ_U32(tba[0].puts, 2u);
    OS_CHECK_EQ_U32(tfl_tx_take(0u), TFL_TX_NONE);
    tfl_controller_cmd(0u, 0u); /* b0 cleared: urgent */
    OS_CHECK_EQ_U32(tfl_tx_take(0u), TFL_TX_URGENT);
    tfl_controller_cmd(1u, 0u);
    /* an urgent event stays urgent when a later one is normal */
    tfl_controller_cmd(1u, OS_CMD_ESTOP);
    tfl_controller_cmd(1u, OS_CMD_ESTOP | OS_CMD_ENABLE);
    OS_CHECK_EQ_U32(tfl_tx_take(1u), TFL_TX_URGENT);
    tfl_controller_cmd(3u, OS_CMD_ENABLE); /* stop added while b0 stays set: still urgent */
    tfl_controller_cmd(3u, OS_CMD_ENABLE | OS_CMD_STOP_THIS);
    OS_CHECK_EQ_U32(tfl_tx_take(3u), TFL_TX_URGENT);
    tfl_controller_cmd(2u, 0xF1u); /* reserved bits are cleared */
    OS_CHECK_EQ_U32(tba[2].last_cmd.flags, OS_CMD_ENABLE);
    tfl_controller_cmd(TFL_LINKS, 1u); /* no such link: ignored */
    OS_CHECK_EQ_U32(tfl_tx_take(TFL_LINKS), TFL_TX_NONE);
}

OS_TEST_CONTROLLER(OST_APP_17)
{
    static const uint8_t echo[4] = {100u, 84u, 83u, 101u}; /* age 0, 16, 17, ahead */
    uint8_t k;
    tba_boot(1u);
    tba[0].txseq = 100u;
    for (k = 0u; k < 4u; k++) {
        tba_sts(0u, (uint8_t)(k + 1u), echo[k], TFL_ST_ARMED);
        OS_CHECK_EQ_U32(tfl_link(0u)->acc, (k < 2u) ? (uint32_t)k + 1u : 2u);
        OS_CHECK_EQ_U32(tfl_link(0u)->rej, (k < 2u) ? 0u : (uint32_t)k - 1u);
    }
    OS_CHECK_EQ_U32(tfl_link(0u)->rej_cause, TFL_REJ_ECHO);
    OS_CHECK_EQ_U32(tfl_controller_ret(0u)->ret_age, 16u); /* from the last accepted frame */
}

OS_TEST_CONTROLLER(OST_APP_18)
{
    uint8_t k;
    for (k = 0u; k < 3u; k++) {
        const tfl_link_t *l;
        tba_boot(1u);
        tba_sts(0u, 1u, 0u, TFL_ST_ARMED);
        tba[0].sts.seq = 2u;
        if (k == 0u) {
            tba[0].sts.device_id ^= 1u;
        } else if (k == 1u) {
            tba[0].sts.install_code ^= 0x100u;
        } else {
            tba[0].sts.state = TFL_ST_MAX + 1u;
        }
        tba_tick(1u);
        l = tfl_link(0u);
        OS_CHECK_EQ_U32(l->rej, 1u);
        OS_CHECK_EQ_U32(l->rej_cause, k == 0u ? TFL_REJ_DEVICE
                                      : (k == 1u ? TFL_REJ_INSTALL : TFL_REJ_STATE));
        tba_tick(1u); /* the same refused frame again is not counted twice */
        OS_CHECK_EQ_U32(l->rej, 1u);
        OS_CHECK_EQ_U32(l->acc, 1u);
    }
}

OS_TEST_CONTROLLER(OST_APP_19)
{
    static const uint8_t bad[3] = {TFL_ST_STOPPED, TFL_ST_LOCKOUT, TFL_ST_BOOT};
    uint8_t k;
    tba_boot(1u);
    tba_sts(0u, 1u, 0u, TFL_ST_ARMED);
    OS_CHECK_EQ_U32(tfl_controller_ret(0u)->ret_ok, 1u);
    OS_CHECK(tfl_link_up(0u) == 1);
    tba_tick(OS_EXAMPLE_RETURN_LOSS_MS); /* no STS for return_loss_ms */
    OS_CHECK_EQ_U32(tfl_controller_ret(0u)->ret_ok, 0u);
    tba_sts(0u, 2u, 0u, TFL_ST_ARMED);
    OS_CHECK_EQ_U32(tfl_controller_ret(0u)->ret_ok, 1u);
    tba[0].scm_op = 0u; /* the SCM record left OPERATIONAL */
    tba_tick(1u);
    OS_CHECK_EQ_U32(tfl_controller_ret(0u)->ret_ok, 0u);
    tba[0].scm_op = 1u;
    tba_tick(1u);
    OS_CHECK_EQ_U32(tfl_controller_ret(0u)->ret_ok, 1u);
    for (k = 0u; k < 3u; k++) {
        tba_sts(0u, (uint8_t)(3u + k), 0u, bad[k]);
        OS_CHECK_EQ_U32(tfl_controller_ret(0u)->ret_ok, 0u);
        OS_CHECK_EQ_U32(tfl_controller_ret(0u)->ret_state, bad[k]);
    }
    tba_sts(0u, 9u, 0u, TFL_ST_CONTROL);
    tba_sts(0u, 9u, 0u, TFL_ST_CONTROL);
    OS_CHECK_EQ_U32(tfl_controller_ret(0u)->ret_ok, 1u);
    tba[0].st = RXD_SAFE; /* the Rx data lost */
    tba[0].why = SAFE_SCT;
    tba_tick(1u);
    OS_CHECK_EQ_U32(tfl_controller_ret(0u)->ret_ok, 0u);
    OS_CHECK(tfl_link_up(0u) == 0);
    OS_CHECK(tfl_controller_ret(TFL_LINKS) == NULL);
}

OS_TEST_CONTROLLER(OST_APP_20)
{
    uint8_t i;
    uint32_t prev = 0u;
    for (i = 1u; i < TFL_LINKS; i++) {
        uint32_t t = tfl_stagger_us(i, (uint8_t)TFL_LINKS);
        OS_CHECK(t - prev >= 14285u && t - prev <= 14286u); /* 100 ms / 7 */
        prev = t;
    }
    OS_CHECK_EQ_U32(tfl_stagger_us(0u, (uint8_t)TFL_LINKS), 0u);
    OS_CHECK_EQ_U32(tfl_stagger_us(3u, 0u), 0u);
    OS_CHECK_EQ_U32(tfl_stagger_us(3u, 8u), 0u); /* more links than the table covers */
    OS_CHECK_EQ_U32(tfl_stagger_us(1u, 1u), OS_EXAMPLE_COMMAND_PERIOD_MS * OS_US_PER_MS);
}
OS_TEST_CONTROLLER(OST_APP_25)
{
    const tfl_link_t *l;
    uint32_t i;
    tba_boot(1u);
    tba[0].txseq = 10u;
    tba_sts(0u, 1u, 10u, TFL_ST_ARMED);
    OS_CHECK_EQ_U32(tfl_link(0u)->acc, 1u);
    tba[0].sts.echo_seq = 9u; /* same seq, only the echo changed: a new frame */
    tba_tick(1u);
    OS_CHECK_EQ_U32(tfl_link(0u)->acc, 2u);
    tba_tick(1u); /* unchanged: not new */
    OS_CHECK_EQ_U32(tfl_link(0u)->acc, 2u);
    for (i = 0u; i < 300u; i++) { /* refused frames saturate the run counter */
        tba[0].sts.device_id = 0u;
        tba[0].sts.seq = (uint8_t)(i + 2u);
        tba_tick(1u);
    }
    l = tfl_link(0u);
    OS_CHECK_EQ_U32(l->rej_run, 255u);
    OS_CHECK(tfl_class_s(0u, TFL_ST_CONTROL) != TFL_C_NONE);
    /* a timestamp older than the stale limit never looks recent after the 2^32 us wrap */
    tba_boot(1u);
    tba_sts(0u, 1u, 0u, TFL_ST_ARMED);
    OS_CHECK_EQ_U32(tfl_controller_ret(0u)->ret_ok, 1u);
    tba_tick(70000u);
    tba_now = 5000u;
    tfl_tick(tba_now);
    OS_CHECK_EQ_U32(tfl_controller_ret(0u)->ret_ok, 0u);
    OS_CHECK(tfl_link_up(0u) == 0);
}
#endif /* OS_VARIANT_CONTROLLER */
