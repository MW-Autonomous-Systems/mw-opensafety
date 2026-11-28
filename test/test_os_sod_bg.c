/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * test_os_sod_bg.c: unit tests of the background walk of os_sod.
 * Test ids: OST-SOD-16, 17, 18 and OST-SOD-X5 (edge cases of the walk).
 */
#include "../src/os_sod_priv.h"
#include "os_port_hw_fake.h"
#include "os_test.h"
#include "tb_sod.h"

OS_SUITE(os_sod_bg);

#define N ((uint8_t)OS_SOD_INST)
#define PERIOD_US (OS_SOD_RECHECK_PERIOD_MS * 1000u)
#define PASS_US OS_PASS_US
#define SLICE OS_SOD_RECHECK_BYTES_PER_PASS

static os_sn_t sn[OS_SOD_INST];
static os_snmt_params_t sp[OS_SOD_INST];

/** Boot, take the snapshots and bind one fake SN (in OPERATIONAL) to every instance. */
static void setup(void)
{
    uint8_t k;
    OS_CHECK(tb_boot() == OS_SOD_OK);
    for (k = 0u; k < N; k++) {
        os_sod_snmt_params(tb_s, k, &sp[k]);
        sn[k].p = &sp[k];
        sn[k].state = (uint8_t)OS_SN_OP;
        sn[k].fail_group = 0u;
        sn[k].fail_code = 0u;
        os_sod_bind_sn(tb_s, k, &sn[k]);
    }
}

/** Corrupt one bit of the active slot (in the image of instance 0). */
static void corrupt(void)
{
    os_fake_flash_flip_bit(os_sod_slot_off(0u) + OS_SOD_HDR_LEN + OS_SOD_ID_LEN + 2u, 4u);
}

/** Call os_sod_bg `steps` times from `from`, one pass apart. Returns: time of the first call
 * after which SN 0 had left OPERATIONAL, or 0xFFFFFFFF. */
static uint32_t run(uint32_t from, uint32_t steps)
{
    uint32_t t = from;
    uint32_t k;
    for (k = 0u; k < steps; k++) {
        os_sod_bg(tb_s, t);
        if (sn[0].state != (uint8_t)OS_SN_OP) {
            return t;
        }
        t += PASS_US;
    }
    return 0xFFFFFFFFu;
}

#define STEPS_PERIOD (PERIOD_US / PASS_US)

OS_TEST(OST_SOD_16)
{
    uint32_t t;
    uint8_t k;
    setup();
    os_sod_bg(tb_s, 0u); /* arms the first walk at one period */
    corrupt();
    t = run(PASS_US, STEPS_PERIOD + 100u);
    OS_CHECK(t != 0xFFFFFFFFu);
    OS_CHECK(t >= PERIOD_US && t <= PERIOD_US + 40u * PASS_US); /* period plus one walk */
    for (k = 0u; k < N; k++) {
        OS_CHECK_EQ_U32(sn[k].state, OS_SN_PREOP);
        OS_CHECK_EQ_U32(sn[k].fail_group, 2u);
        OS_CHECK_EQ_U32(sn[k].fail_code, 1u);
        OS_CHECK_EQ_U32(tb_s[k].ok, 0u);
        OS_CHECK_EQ_U32(tb_s[k].err, 0x81u);
        OS_CHECK_EQ_U32(tb_s[k].res, OS_SOD_E_CRC);
    }
    /* once: no second force while the instances stay failed */
    sn[0].state = (uint8_t)OS_SN_OP;
    OS_CHECK(run(t + PASS_US, 3u * STEPS_PERIOD) == 0xFFFFFFFFu);
}

OS_TEST(OST_SOD_17)
{
    uint32_t t;
    uint32_t reads;
    uint32_t calls = 0u;
    uint32_t want;
    setup();
    os_sod_bg(tb_s, 0u);
    reads = os_fake_flash_calls(OS_FAKE_OP_READ);
    os_sod_bg(tb_s, PERIOD_US - 1u); /* before the period: nothing */
    OS_CHECK_EQ_U32(os_fake_flash_calls(OS_FAKE_OP_READ), reads);
    want = (uint32_t)((tb_s[0].total - OS_SOD_WORD + SLICE - 1u) / SLICE) + N;
    t = PERIOD_US;
    do {
        reads = os_fake_flash_calls(OS_FAKE_OP_READ);
        os_sod_bg(tb_s, t);
        OS_CHECK(os_fake_flash_calls(OS_FAKE_OP_READ) - reads <= 4u); /* one slice per call */
        calls++;
        t += PASS_US;
    } while (tb_s[0].w_stage != 0u && calls < 100u);
    OS_CHECK_EQ_U32(calls, want);
    reads = os_fake_flash_calls(OS_FAKE_OP_READ);
    os_sod_bg(tb_s, t + 100u * PASS_US); /* the idle gap: no flash access */
    OS_CHECK_EQ_U32(os_fake_flash_calls(OS_FAKE_OP_READ), reads);
    OS_CHECK_EQ_U32(sn[0].state, OS_SN_OP);
    OS_CHECK_EQ_U32(tb_s[0].ok, 1u);
}

OS_TEST(OST_SOD_18)
{
    setup();
    os_sod_bg(tb_s, 0u);
    sp[0].life_factor ^= 1u; /* the RAM copy of the snapshot changes */
    OS_CHECK(run(PASS_US, STEPS_PERIOD + 100u) != 0xFFFFFFFFu);
    OS_CHECK_EQ_U32(tb_s[0].ok, 0u);
    OS_CHECK_EQ_U32(tb_s[0].err, 0x81u);
    OS_CHECK_EQ_U32(sn[0].fail_group, 2u);
#if OS_SNMT_WITH_SCM
    OS_CHECK_EQ_U32(tb_s[1].ok, 1u); /* the others are untouched */
    OS_CHECK_EQ_U32(sn[1].state, OS_SN_OP);
#endif
}

OS_TEST(OST_SOD_X5)
{
    uint32_t reads;
    uint32_t t;
    os_sod_t zero[OS_SOD_INST];
    os_sod_zero(zero, (uint16_t)sizeof zero);
    os_fake_reset();
    os_sod_bg(zero, 123u); /* not initialised: nothing happens */
    OS_CHECK_EQ_U32(os_fake_flash_calls(OS_FAKE_OP_READ), 0u);
    /* a walk with no SN bound still raises the fault */
    OS_CHECK(tb_boot() == OS_SOD_OK);
    os_sod_bg(tb_s, 0u);
    corrupt();
    for (t = PERIOD_US; t < PERIOD_US + 60u * PASS_US; t += PASS_US) {
        os_sod_bg(tb_s, t);
    }
    OS_CHECK_EQ_U32(tb_s[0].ok, 0u);
    /* all instances failed: the next period reads nothing */
    reads = os_fake_flash_calls(OS_FAKE_OP_READ);
    os_sod_bg(tb_s, 4u * PERIOD_US);
    os_sod_bg(tb_s, 4u * PERIOD_US + PASS_US);
    OS_CHECK_EQ_U32(os_fake_flash_calls(OS_FAKE_OP_READ), reads);
    /* an instance that failed during the walk is skipped in its snapshot call */
    setup();
    os_sod_bg(tb_s, 0u);
    for (t = PERIOD_US; tb_s[0].w_stage != 2u; t += PASS_US) {
        os_sod_bg(tb_s, t);
    }
    tb_s[0].ok = 0u;
    for (; tb_s[0].w_stage != 0u; t += PASS_US) {
        os_sod_bg(tb_s, t);
    }
    OS_CHECK_EQ_U32(sn[0].state, OS_SN_OP);
}

OS_TEST(OST_SOD_X5B)
{
    uint32_t reads;
    uint32_t total;
    uint32_t k;
    uint32_t t;
    /* a flash error at any read of a walk fails the instance it belongs to */
    setup();
    os_sod_bg(tb_s, 0u);
    reads = os_fake_flash_calls(OS_FAKE_OP_READ);
    t = PERIOD_US;
    do {
        os_sod_bg(tb_s, t);
        t += PASS_US;
    } while (tb_s[0].w_stage != 0u);
    total = os_fake_flash_calls(OS_FAKE_OP_READ) - reads;
    for (k = 1u; k <= total; k++) {
        uint8_t i;
        uint8_t bad = 0u;
        setup();
        os_sod_bg(tb_s, 0u);
        os_fake_flash_fault(OS_FAKE_OP_READ, k, OS_FLASH_ECC);
        for (t = PERIOD_US; t < PERIOD_US + 60u * PASS_US; t += PASS_US) {
            os_sod_bg(tb_s, t);
        }
        for (i = 0u; i < N; i++) {
            bad = (uint8_t)(bad + (tb_s[i].ok == 0u));
        }
        OS_CHECK(bad >= 1u);
    }
    /* the time compare survives the wrap of the microsecond counter */
    setup();
    os_sod_bg(tb_s, 0xFFFFFC00u);
    corrupt();
    OS_CHECK(run(0xFFFFFC00u + PASS_US, STEPS_PERIOD + 100u) != 0xFFFFFFFFu);
}
