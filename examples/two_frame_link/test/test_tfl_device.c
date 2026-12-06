/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * test_tfl_device.c: unit tests of tfl, DEVICE part (tests OST-APP-02 to 10, 12 to 15 and
 * the aging case OST-APP-23).
 * The whole file is built for the device configuration only.
 */
#include "os_types.h"

#if !OS_SNMT_WITH_SCM
#include <string.h>

#include "os_test.h"
#include "tb_tfl.h"

OS_SUITE(tfl_device);

#define SEQ0 1u

/** Boot one DEVICE link and put its SN in OPERATIONAL. */
static void boot_op(void)
{
    tba_boot(1u);
    tfl_sn_op(0u, 1u, tba_now);
}

OS_TEST_DEVICE(OST_APP_02)
{
    const tfl_link_t *l;
    boot_op();
    tba_cmd(0u, SEQ0, OS_CMD_ENABLE);
    l = tfl_link(0u);
    OS_CHECK(tfl_enable(0u) == 1);
    OS_CHECK(tfl_link_up(0u) == 1);
    OS_CHECK(tfl_arm_ok(0u) == 1);
    OS_CHECK_EQ_U32(l->echo_seq, SEQ0);
    OS_CHECK_EQ_U32(l->last_ok_us, tba_now);
    OS_CHECK_EQ_U32(l->flags, OS_CMD_ENABLE);
}

OS_TEST_DEVICE(OST_APP_03)
{
    const tfl_link_t *l;
    uint32_t t;
    boot_op();
    tba_cmd(0u, SEQ0, OS_CMD_ENABLE);
    l = tfl_link(0u);
    t = l->last_enable_us;
    tba_tick(5u); /* the same record again: same seq, nothing new */
    OS_CHECK_EQ_U32(l->acc, 1u);
    OS_CHECK_EQ_U32(l->last_enable_us, t);
    tba_cmd(0u, SEQ0 + 1u, OS_CMD_ENABLE);
    OS_CHECK_EQ_U32(l->acc, 2u);
    OS_CHECK(l->last_enable_us != t);
}

OS_TEST_DEVICE(OST_APP_04)
{
    uint8_t k;
    for (k = 0u; k < 6u; k++) { /* 4 install bytes, then 2 device bytes */
        const tfl_link_t *l;
        boot_op();
        tba[0].st = RXD_LIVE;
        tba[0].cmd.device_id = TBA_DEVICE;
        tba[0].cmd.install_code = TBA_INSTALL;
        tba[0].cmd.flags = OS_CMD_ENABLE;
        tba[0].cmd.seq = SEQ0;
        if (k < 4u) {
            tba[0].cmd.install_code ^= 1u << (8u * k);
        } else {
            tba[0].cmd.device_id ^= (uint16_t)(1u << (8u * (k - 4u)));
        }
        tba_tick(1u);
        l = tfl_link(0u);
        OS_CHECK_EQ_U32(l->rej, 1u);
        OS_CHECK_EQ_U32(l->rej_cause, k < 4u ? TFL_REJ_INSTALL : TFL_REJ_DEVICE);
        OS_CHECK(tfl_enable(0u) == 0);
        OS_CHECK_EQ_U32(l->valid & TFL_V_OK, 0u);
        OS_CHECK_EQ_U32(l->acc, 0u);
    }
}

OS_TEST_DEVICE(OST_APP_05)
{
    uint8_t k;
    for (k = 4u; k < 8u; k++) {
        boot_op();
        tba_cmd(0u, SEQ0, (uint8_t)(OS_CMD_ENABLE | (1u << k)));
        OS_CHECK_EQ_U32(tfl_link(0u)->rej_cause, TFL_REJ_FLAGS);
        OS_CHECK(tfl_stop(0u, NULL) == 0);
        OS_CHECK(tfl_enable(0u) == 0);
    }
}

OS_TEST_DEVICE(OST_APP_06)
{
    static const uint8_t armed[4] = {TFL_ST_ARMED, TFL_ST_CONTROL, TFL_ST_DEGRADED,
                                     TFL_ST_TAKEOVER};
    static const uint8_t flag[3] = {OS_CMD_STOP_THIS, OS_CMD_STOP_ALL, OS_CMD_ESTOP};
    static const tfl_cause_t cause[3] = {TFL_C_STOP_THIS, TFL_C_STOP_ALL, TFL_C_ESTOP};
    uint8_t f, s;
    tfl_cause_t why = TFL_C_NONE;
    for (f = 0u; f < 3u; f++) {
        boot_op();
        tba_cmd(0u, SEQ0, (uint8_t)(OS_CMD_ENABLE | flag[f]));
        OS_CHECK(tfl_stop(0u, &why) == 1);
        OS_CHECK(why == cause[f]);
        OS_CHECK(tfl_enable(0u) == 0 && tfl_arm_ok(0u) == 0);
        for (s = 0u; s < 4u; s++) {
            OS_CHECK(tfl_class_s(0u, armed[s]) == cause[f]);
        }
        OS_CHECK(tfl_class_s(0u, TFL_ST_IDLE) == TFL_C_NONE);
        OS_CHECK(tfl_class_s(0u, TFL_ST_STOPPED) == TFL_C_NONE);
        OS_CHECK(tfl_class_s(0u, TFL_ST_BOOT) == TFL_C_NONE);
        OS_CHECK(tfl_class_s(0u, TFL_ST_LOCKOUT) == TFL_C_NONE);
    }
    boot_op();
    tba_cmd(0u, SEQ0, OS_CMD_STOP_THIS | OS_CMD_STOP_ALL); /* the strongest cause wins */
    (void)tfl_stop(0u, &why);
    OS_CHECK(why == TFL_C_STOP_ALL);
    tba_cmd(0u, SEQ0 + 1u, OS_CMD_STOP_THIS | OS_CMD_ESTOP);
    (void)tfl_stop(0u, &why);
    OS_CHECK(why == TFL_C_ESTOP);
    tba_cmd(0u, SEQ0 + 2u, OS_CMD_ENABLE); /* the newest frame has no stop: it clears */
    OS_CHECK(tfl_stop(0u, &why) == 0 && why == TFL_C_NONE);
    OS_CHECK(tfl_enable(0u) == 1);
}

OS_TEST_DEVICE(OST_APP_07)
{
    boot_op();
    tba_cmd(0u, SEQ0, OS_CMD_ENABLE);
    OS_CHECK(tfl_enable(0u) == 1);
    tba_cmd(0u, SEQ0 + 1u, 0u); /* b0 cleared in a good frame: enable ends in the same pass */
    OS_CHECK(tfl_enable(0u) == 0);
    OS_CHECK(tfl_link_up(0u) == 1 && tfl_stop(0u, NULL) == 0);
    OS_CHECK(tfl_class_s(0u, TFL_ST_CONTROL) == TFL_C_NONE); /* hand-back, not class S */
}

OS_TEST_DEVICE(OST_APP_08)
{
    tfl_cause_t why = TFL_C_NONE;
    boot_op();
    tba[0].st = RXD_SAFE;
    tba[0].why = SAFE_SYNC_FAIL;
    tba[0].peek_on = 1u;
    os_put_u16(tba[0].peek, TBA_DEVICE);
    tba[0].peek[2] = OS_CMD_ENABLE | OS_CMD_ESTOP;
    os_put_u32(&tba[0].peek[3], TBA_INSTALL);
    tba_tick(1u);
    OS_CHECK(tfl_stop(0u, &why) == 1 && why == TFL_C_ESTOP);
    OS_CHECK(tfl_enable(0u) == 0 && tfl_link_up(0u) == 0);
    tba[0].peek[2] = OS_CMD_ENABLE; /* an enable flag in a peeked frame is never taken */
    tba_tick(1u);
    OS_CHECK(tfl_stop(0u, NULL) == 0 && tfl_enable(0u) == 0);
}

OS_TEST_DEVICE(OST_APP_09)
{
    uint8_t k;
    for (k = 0u; k < 4u; k++) {
        boot_op();
        tba[0].st = RXD_SAFE;
        tba[0].peek_on = 1u;
        os_put_u16(tba[0].peek, TBA_DEVICE);
        tba[0].peek[2] = OS_CMD_STOP_THIS;
        os_put_u32(&tba[0].peek[3], TBA_INSTALL);
        if (k == 0u) {
            tba[0].peek[3] ^= 1u; /* install code */
        } else if (k == 1u) {
            tba[0].peek[0] ^= 1u; /* device ID */
        } else if (k == 2u) {
            tba[0].peek[2] |= 0x10u; /* reserved flag */
        } else {
            tba[0].peek_on = 0u; /* no peek at all */
        }
        tba_tick(1u);
        OS_CHECK(tfl_stop(0u, NULL) == 0);
    }
}

OS_TEST_DEVICE(OST_APP_10)
{
    static const os_safe_cause_t why[5] = {SAFE_SCT, SAFE_SYNC_FAIL, SAFE_EARLY, SAFE_LEAVE_OP,
                                           SAFE_NONE};
    static const tfl_cause_t want[5] = {TFL_C_SCT, TFL_C_TIMESYNC, TFL_C_TIMESYNC, TFL_C_SN_NOT_OP,
                                       TFL_C_LINK_DOWN};
    uint8_t k;
    tfl_cause_t c = TFL_C_NONE;
    for (k = 0u; k < 5u; k++) {
        const tfl_link_t *l;
        boot_op();
        tba_cmd(0u, SEQ0, OS_CMD_ENABLE);
        OS_CHECK(tfl_enable(0u) == 1);
        tba[0].st = RXD_SAFE;
        tba[0].why = why[k];
        tba_tick(1u);
        l = tfl_link(0u);
        OS_CHECK_EQ_U32(l->flags, OS_CMD_SAFE);
        OS_CHECK(tfl_enable(0u) == 0 && tfl_link_up(0u) == 0);
        OS_CHECK_EQ_U32(l->echo_seq, 0u);
        OS_CHECK(tfl_class_s(0u, TFL_ST_CONTROL) == want[k]);
        (void)tfl_stop(0u, &c);
        OS_CHECK(c == want[k]);
        /* the link comes back with the same seq as before the loss: it is accepted again */
        tba_cmd(0u, SEQ0, OS_CMD_ENABLE);
        OS_CHECK(tfl_enable(0u) == 1);
    }
    boot_op();
    tba_cmd(0u, SEQ0, OS_CMD_ENABLE);
    tfl_sn_op(0u, 0u, tba_now); /* os_snmt leaves OPERATIONAL */
    OS_CHECK(tfl_enable(0u) == 0 && tfl_link(0u)->flags == OS_CMD_SAFE);
    OS_CHECK(tfl_class_s(0u, TFL_ST_ARMED) == TFL_C_SN_NOT_OP);
}

OS_TEST_DEVICE(OST_APP_12)
{
    /* up and enable follow from the frame; the 16 input combinations reduce to the
     * states a frame stream can reach: lost x op, and live x b0 x stop x op. */
    uint8_t live, b0, stop, op;
    for (live = 0u; live < 2u; live++) {
        for (b0 = 0u; b0 < 2u; b0++) {
            for (stop = 0u; stop < 2u; stop++) {
                for (op = 0u; op < 2u; op++) {
                    uint8_t want = (uint8_t)(live && b0 && !stop && op);
                    tba_boot(1u);
                    if (op != 0u) {
                        tfl_sn_op(0u, 1u, tba_now);
                    }
                    if (live != 0u) {
                        tba_cmd(0u, SEQ0, (uint8_t)((b0 != 0u ? OS_CMD_ENABLE : 0u) |
                                                   (stop != 0u ? OS_CMD_STOP_THIS : 0u)));
                    } else {
                        tba_tick(1u);
                    }
                    OS_CHECK_EQ_U32(tfl_arm_ok(0u), want);
                }
            }
        }
    }
    OS_CHECK(tfl_arm_ok(TFL_LINKS) == 0);
}

OS_TEST_DEVICE(OST_APP_13)
{
    uint8_t i;
    boot_op();
    OS_CHECK_EQ_U32(tfl_enable_age_ms(0u), TFL_AGE_SAT_MS); /* no enable yet */
    tba_cmd(0u, SEQ0, OS_CMD_ENABLE);
    OS_CHECK_EQ_U32(tfl_enable_age_ms(0u), 0u);
    tba_tick(1500u);
    OS_CHECK_EQ_U32(tfl_enable_age_ms(0u), 1500u);
    tba_cmd(0u, SEQ0 + 1u, 0u); /* a frame with b0 = 0 does not reset it */
    OS_CHECK_EQ_U32(tfl_enable_age_ms(0u), 1501u);
    for (i = 0u; i < 70u; i++) { /* 70 s without frames */
        tba_tick(1000u);
    }
    OS_CHECK_EQ_U32(tfl_enable_age_ms(0u), TFL_AGE_SAT_MS);
    tba_cmd(0u, SEQ0 + 2u, OS_CMD_ENABLE);
    OS_CHECK_EQ_U32(tfl_enable_age_ms(0u), 0u);
    OS_CHECK_EQ_U32(tfl_enable_age_ms(TFL_LINKS), TFL_AGE_SAT_MS);
}

OS_TEST_DEVICE(OST_APP_14)
{
    tba_reset();
    tba[0].id.device_id = 0u;
    OS_CHECK(tfl_init(1u, tba_now) == TFL_E_IDENT);
    tfl_sc_status(TFL_ST_IDLE, 0u); /* not initialised: nothing is written */
    OS_CHECK_EQ_U32(tba[0].puts, 0u);
    boot_op();
    tfl_sc_status(TFL_ST_IDLE, 0u);
    OS_CHECK_EQ_U32(tba[0].puts, 1u);
    OS_CHECK_EQ_U32(tba[0].last_sts.device_id, TBA_DEVICE);
    OS_CHECK_EQ_U32(tba[0].last_sts.install_code, TBA_INSTALL);
    OS_CHECK_EQ_U32(tba[0].last_sts.state, TFL_ST_IDLE);
    tfl_sc_status(TFL_ST_IDLE, 0u); /* no change: no event */
    OS_CHECK_EQ_U32(tba[0].puts, 1u);
    tfl_sc_status(TFL_ST_ARMED, 0u); /* state */
    OS_CHECK_EQ_U32(tba[0].puts, 2u);
    OS_CHECK_EQ_U32(tba[0].last_sts.state, TFL_ST_ARMED);
    tfl_sc_status(TFL_ST_ARMED, 0x0301u); /* fault */
    OS_CHECK_EQ_U32(tba[0].puts, 3u);
    OS_CHECK_EQ_U32(tba[0].last_sts.fault_code, 0x0301u);
    tba_cmd(0u, 9u, OS_CMD_ENABLE); /* a new CMD changes the echo */
    tfl_sc_status(TFL_ST_ARMED, 0x0301u);
    OS_CHECK_EQ_U32(tba[0].puts, 4u);
    OS_CHECK_EQ_U32(tba[0].last_sts.echo_seq, 9u);
    OS_CHECK_EQ_U32(tba[0].sts_sets, 4u);
    OS_CHECK_EQ_U32(tba[0].last_sts.seq | tba[0].last_sts.ct_hi, 0u); /* os_spdo stamps these */
}

OS_TEST_DEVICE(OST_APP_15)
{
    boot_op();
    tba[0].st = RXD_LIVE; /* a faulty os_spdo maps the all-zero safe image as LIVE */
    (void)memset(&tba[0].cmd, 0, sizeof tba[0].cmd);
    tba_tick(1u);
    OS_CHECK(tfl_enable(0u) == 0 && tfl_link_up(0u) == 0);
    OS_CHECK_EQ_U32(tfl_link(0u)->rej, 1u);
    tba[0].cmd.device_id = TBA_DEVICE; /* right device, install code 0 */
    tba[0].cmd.seq = SEQ0;
    tba[0].cmd.flags = OS_CMD_ENABLE;
    tba_tick(1u);
    OS_CHECK_EQ_U32(tfl_link(0u)->rej_cause, TFL_REJ_INSTALL);
    OS_CHECK(tfl_enable(0u) == 0);
}

OS_TEST_DEVICE(OST_APP_23)
{
    uint32_t i;
    const tfl_link_t *l;
    tfl_cause_t why = TFL_C_NONE;
    /* aging, saturation and the 2^32 us wrap: an old timestamp never looks recent */
    boot_op();
    tba_cmd(0u, SEQ0, OS_CMD_ENABLE);
    tba_tick(1000u); /* live, but the last good frame is a second old */
    OS_CHECK(tfl_link_up(0u) == 0 && tfl_enable(0u) == 0);
    OS_CHECK(tfl_class_s(0u, TFL_ST_CONTROL) == TFL_C_LINK_DOWN);
    tba_tick(70000u);
    tba_now = 5000u; /* the microsecond counter wrapped: the age would look like 4 ms */
    tfl_tick(tba_now);
    OS_CHECK(tfl_link_up(0u) == 0 && tfl_enable_age_ms(0u) == TFL_AGE_SAT_MS);
    boot_op();
    for (i = 0u; i < 300u; i++) { /* rejects since the last good frame: BAD_RUN, saturating */
        tba[0].st = RXD_LIVE;
        tba[0].cmd.device_id = 0u;
        tba[0].cmd.seq = (uint8_t)i;
        tba_tick(1u);
    }
    l = tfl_link(0u);
    OS_CHECK_EQ_U32(l->rej, 300u);
    OS_CHECK_EQ_U32(l->rej_run, 255u);
    OS_CHECK(tfl_class_s(0u, TFL_ST_ARMED) == TFL_C_BAD_RUN);
    (void)tfl_stop(0u, &why);
    OS_CHECK(why == TFL_C_LINK_DOWN);
    boot_op();
    tba_cmd(0u, SEQ0, 0u);
    for (i = 0u; i < 65540u; i++) { /* the 16 bit counters saturate */
        tba_cmd(0u, (uint8_t)(i + 2u), 0u);
    }
    OS_CHECK_EQ_U32(tfl_link(0u)->acc, 0xFFFFu);
}
#endif /* OS_VARIANT_DEVICE */
