/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * test_os_ssdo.c: unit tests of the minimal SSDO server.
 * Test ids: OST-SSDO-01 to 15 and 17. OST-SSDO-16 (the 1.4 peer client) waits for the bench.
 */
#include "os_port_hw_fake.h"
#include "os_ssdo.h"
#include "os_test.h"
#include "tb_sod.h"

OS_SUITE(os_ssdo);

#define CLIENT 0x0123u
#define ID_REQ 0x38u
#define ID_RSP 0x39u
#define ID_REQ_SLIM 0x3Au
#define ID_RSP_SLIM 0x3Bu
#define ABORT_RO 0x06010002ul
#define ABORT_NOOBJ 0x06020000ul
#define ABORT_NOSUB 0x06090011ul

static os_ssdo_t z;
static os_frame_t rx;
static os_frame_t tx;

static uint16_t own(void) { return tb_v[0].tx_sadr; }

/** Start-up and a clean server state. */
static void up(void)
{
    OS_CHECK(tb_boot() == OS_SOD_OK);
    z.have = 0u;
    os_ssdo_test_enabled = 1u;
}

/** Build a request of command cmd for idx/sub with request number sano and LE le. */
static void req(uint8_t id6, uint8_t cmd, uint16_t idx, uint8_t sub, uint16_t sano, uint8_t le)
{
    uint8_t k;
    rx.adr = own();
    rx.tadr = CLIENT;
    rx.sdn = 7u;
    rx.ct = sano;
    rx.id6 = id6;
    rx.le = le;
    rx.tr = 0u;
    rx.cls = (uint8_t)OS_FT_SSDO_REQ;
    for (k = 0u; k < OS_FRAME_PAYLOAD_MAX; k++) {
        rx.db[k] = 0u;
    }
    rx.db[0] = cmd;
    os_put_u16(&rx.db[1], idx);
    rx.db[3] = sub;
}

/** Serve rx in a state. Returns: the return value of os_ssdo_rx. */
static int serve(os_sn_state_t st)
{
    return os_ssdo_rx(&z, tb_s, 0u, own(), &rx, &tx, st);
}

/** Check that tx is an abort of code ac for idx/sub with the given response id. */
static void is_abort(uint32_t ac, uint16_t idx, uint8_t sub, uint8_t id6)
{
    OS_CHECK_EQ_U32(tx.le, 8u);
    OS_CHECK_EQ_U32(tx.id6, id6);
    OS_CHECK_EQ_U32(tx.db[0], 0x04u);
    OS_CHECK_EQ_U32(os_get_u16(&tx.db[1]), idx);
    OS_CHECK_EQ_U32(tx.db[3], sub);
    OS_CHECK_EQ_U32(os_get_u32(&tx.db[4]), ac);
    OS_CHECK_EQ_U32(tx.tr, 0u);
    OS_CHECK_EQ_U32(tx.adr, CLIENT);
    OS_CHECK_EQ_U32(tx.tadr, own());
}

OS_TEST(OST_SSDO_01)
{
    up();
    req(ID_REQ, 0x20u, 0x1018u, 7u, 5u, 4u);
    OS_CHECK(serve(OS_SN_PREOP) == 1);
    OS_CHECK_EQ_U32(tx.id6, ID_RSP);
    OS_CHECK_EQ_U32((uint32_t)(tx.id6 << 2), 0xE4u); /* ID byte E4h */
    OS_CHECK_EQ_U32(tx.le, 8u);
    OS_CHECK_EQ_U32(tx.ct, 5u);
    OS_CHECK_EQ_U32(tx.db[0], 0x20u);
    OS_CHECK_EQ_U32(os_get_u16(&tx.db[1]), 0x1018u);
    OS_CHECK_EQ_U32(tx.db[3], 7u);
    OS_CHECK_EQ_U32(os_get_u32(&tx.db[4]), tb_v[0].stamp);
    OS_CHECK_EQ_U32(tx.tr, 0u);
    OS_CHECK_EQ_U32(tx.adr, CLIENT);
    OS_CHECK_EQ_U32(tx.tadr, own());
    OS_CHECK_EQ_U32(tx.sdn, 7u);
    OS_CHECK_EQ_U32(tx.cls, OS_FT_SSDO_RSP);
}

OS_TEST(OST_SSDO_02)
{
    static const uint16_t t[][2] = {{0x1001, 0}, {0x1004, 0}, {0x1004, 5}, {0x100C, 1},
                                    {0x100C, 2}, {0x100D, 0}, {0x1018, 0}, {0x1018, 3},
                                    {0x1018, 4}, {0x1018, 6}, {0x1018, 9}, {0x1019, 0},
                                    {0x1200, 4}, {0x1400, 2}, {0x1400, 12}, {0x1800, 1},
                                    {0x1C00, 3}, {0xC000, 1}, {0x6000, 3}, {0x6100, 4}};
    unsigned k;
    up();
    for (k = 0u; k < sizeof t / sizeof t[0]; k++) {
        uint8_t v[16];
        uint8_t n = 16u;
        OS_CHECK(os_sod_read(tb_s, 0u, t[k][0], (uint8_t)t[k][1], v, &n) == 0u);
        req(ID_REQ, 0x20u, t[k][0], (uint8_t)t[k][1], (uint16_t)(k + 1u), 4u);
        OS_CHECK(serve(OS_SN_OP) == 1);
        OS_CHECK_EQ_U32(tx.le, 4u + n); /* LE = 4 + value length; the domain gives 12 */
        OS_CHECK_EQ_U32(tx.db[0], 0x20u);
        OS_CHECK_MEM(&tx.db[4], v, n);
    }
    req(ID_REQ, 0x20u, 0x1018u, 6u, 9u, 4u);
    OS_CHECK(serve(OS_SN_OP) == 1);
    OS_CHECK_EQ_U32(tx.le, 12u);
}

OS_TEST(OST_SSDO_03)
{
    uint8_t v[16];
    uint8_t n = 7u; /* the value (8 B) does not fit the frame: the limit rule of*/
    OS_CHECK_EQ_U32(sizeof(char[OS_SSDO_VALUE_MAX <= 236u ? 1 : -1]), 1u);
    up();
    OS_CHECK(os_sod_read(tb_s, 0u, 0x1018u, 6u, v, &n) == OS_SSDO_ABORT_UNSUPPORTED);
    OS_CHECK(OS_SSDO_VALUE_MAX >= 8u); /* every object of the table fits in one reply */
}

OS_TEST(OST_SSDO_04)
{
    up();
    req(ID_REQ, 0x20u, 0x1234u, 0u, 1u, 4u);
    OS_CHECK(serve(OS_SN_OP) == 1);
    is_abort(ABORT_NOOBJ, 0x1234u, 0u, ID_RSP);
    req(ID_REQ, 0x20u, 0x1018u, 0x40u, 2u, 4u);
    OS_CHECK(serve(OS_SN_OP) == 1);
    is_abort(ABORT_NOSUB, 0x1018u, 0x40u, ID_RSP);
    tb_s[0].ok = 0u; /* the block did not verify */
    req(ID_REQ, 0x20u, 0x1200u, 1u, 3u, 4u);
    OS_CHECK(serve(OS_SN_OP) == 1);
    is_abort(0x08000022ul, 0x1200u, 1u, ID_RSP);
    req(ID_REQ, 0x20u, 0x1018u, 1u, 4u, 4u);
    OS_CHECK(serve(OS_SN_OP) == 1);
    OS_CHECK_EQ_U32(tx.db[0], 0x20u); /* the vendor ID does not depend on the block */
}

OS_TEST(OST_SSDO_05)
{
    static const uint8_t cmds[4] = {0x21u, 0x29u, 0x23u, 0x2Bu};
    uint8_t k;
    uint8_t slim;
    uint8_t before[4];
    uint8_t after[4];
    uint8_t n = 4u;
    up();
    OS_CHECK(os_sod_read(tb_s, 0u, 0x100Cu, 1u, before, &n) == 0u);
    for (slim = 0u; slim < 2u; slim++) {
        for (k = 0u; k < 4u; k++) {
            req(slim != 0u ? ID_REQ_SLIM : ID_REQ, cmds[k], 0x100Cu, 1u, 7u, 8u);
            OS_CHECK(serve(OS_SN_OP) == 1);
            is_abort(ABORT_RO, 0x100Cu, 1u, slim != 0u ? ID_RSP_SLIM : ID_RSP);
        }
    }
    req(ID_REQ, 0x21u, 0x1234u, 1u, 8u, 8u);
    OS_CHECK(serve(OS_SN_OP) == 1);
    is_abort(ABORT_NOOBJ, 0x1234u, 1u, ID_RSP);
    req(ID_REQ, 0x21u, 0x100Cu, 9u, 9u, 8u);
    OS_CHECK(serve(OS_SN_OP) == 1);
    is_abort(ABORT_NOSUB, 0x100Cu, 9u, ID_RSP);
    req(ID_REQ, 0x21u, 0x100Cu, 1u, 10u, 3u); /* too short to hold an index: object 0 */
    OS_CHECK(serve(OS_SN_OP) == 1);
    is_abort(ABORT_NOOBJ, 0u, 0u, ID_RSP);
    n = 4u;
    OS_CHECK(os_sod_read(tb_s, 0u, 0x100Cu, 1u, after, &n) == 0u);
    OS_CHECK_MEM(before, after, 4u); /* the value is unchanged */
}

OS_TEST(OST_SSDO_06)
{
    up();
    req(ID_REQ, 0x22u, 0x1018u, 7u, 1u, 4u);
    OS_CHECK(serve(OS_SN_OP) == 1);
    OS_CHECK_EQ_U32(tx.db[0], 0x20u); /* the preload bit is not echoed */
    OS_CHECK_EQ_U32(os_get_u32(&tx.db[4]), tb_v[0].stamp);
}

OS_TEST(OST_SSDO_07)
{
    static const uint8_t cmds[7] = {0x08u, 0x18u, 0x09u, 0x49u, 0x7Fu, 0x80u, 0x00u};
    uint8_t k;
    up();
    for (k = 0u; k < 7u; k++) {
        req(ID_REQ, cmds[k], 0x1018u, 7u, 1u, 8u);
        OS_CHECK(serve(OS_SN_OP) == 1);
        is_abort(0x05040001ul, 0x1018u, 7u, ID_RSP); /* index echoed */
    }
    req(ID_REQ, 0x08u, 0x1018u, 7u, 1u, 2u); /* too short: zeros */
    OS_CHECK(serve(OS_SN_OP) == 1);
    is_abort(0x05040001ul, 0u, 0u, ID_RSP);
    req(ID_REQ, 0x08u, 0x1018u, 7u, 1u, 0u); /* no command byte at all */
    OS_CHECK(serve(OS_SN_OP) == 1);
    is_abort(0x05040001ul, 0u, 0u, ID_RSP);
}

OS_TEST(OST_SSDO_08)
{
    uint32_t c;
    up();
    c = tb_s[0].ctr[OS_CTR_ACYC_REJECT];
    req(ID_REQ, 0x04u, 0x1018u, 7u, 1u, 8u);
    OS_CHECK(serve(OS_SN_OP) == 0);
    OS_CHECK_EQ_U32(tb_s[0].ctr[OS_CTR_ACYC_REJECT], c + 1u);
}

OS_TEST(OST_SSDO_09)
{
    up();
    req(ID_REQ, 0x20u, 0x1018u, 7u, 0u, 4u);
    OS_CHECK(serve(OS_SN_OP) == 1);
    is_abort(OS_SSDO_ABORT_SEQ_INVALID, 0x1018u, 7u, ID_RSP);
    req(ID_REQ, 0x20u, 0x1018u, 7u, 65535u, 4u);
    OS_CHECK(serve(OS_SN_OP) == 1);
    OS_CHECK_EQ_U32(tx.db[0], 0x20u);
    OS_CHECK_EQ_U32(tx.ct, 65535u);
    req(ID_REQ, 0x20u, 0x1018u, 7u, 1u, 4u);
    OS_CHECK(serve(OS_SN_OP) == 1);
    OS_CHECK_EQ_U32(tx.db[0], 0x20u);
}

OS_TEST(OST_SSDO_10)
{
    up();
    req(ID_REQ, 0x20u, 0x1018u, 7u, 1u, 5u);
    OS_CHECK(serve(OS_SN_OP) == 1);
    is_abort(OS_SSDO_ABORT_LEN_MISMATCH, 0x1018u, 7u, ID_RSP);
    req(ID_REQ, 0x20u, 0x1018u, 7u, 2u, 3u);
    OS_CHECK(serve(OS_SN_OP) == 1);
    is_abort(OS_SSDO_ABORT_LEN_MISMATCH, 0u, 0u, ID_RSP);
}

OS_TEST(OST_SSDO_11)
{
    uint32_t c;
    up();
    c = tb_s[0].ctr[OS_CTR_ACYC_REJECT];
    req(ID_REQ, 0x20u, 0x1018u, 7u, 1u, 4u);
    OS_CHECK(serve(OS_SN_INIT) == 0);
    os_ssdo_test_enabled = 0u;
    OS_CHECK(serve(OS_SN_OP) == 0);
    os_ssdo_test_enabled = 1u;
    rx.adr = (uint16_t)(own() + 1u);
    OS_CHECK(serve(OS_SN_OP) == 0);
    OS_CHECK_EQ_U32(tb_s[0].ctr[OS_CTR_ACYC_REJECT], c + 3u);
}

OS_TEST(OST_SSDO_12)
{
    os_frame_t first;
    up();
    req(ID_REQ, 0x20u, 0x1018u, 7u, 4u, 4u);
    OS_CHECK(serve(OS_SN_OP) == 1);
    first = tx;
    OS_CHECK_EQ_U32(tb_s[0].ctr[OS_CTR_ACYC_RETRY], 0u);
    OS_CHECK(serve(OS_SN_OP) == 1);
    OS_CHECK_EQ_U32(tb_s[0].ctr[OS_CTR_ACYC_RETRY], 1u);
    OS_CHECK_EQ_U32(tx.le, first.le);
    OS_CHECK_MEM(tx.db, first.db, 8u);
    req(ID_REQ, 0x20u, 0x1018u, 7u, 5u, 4u); /* another number: not a repeat */
    OS_CHECK(serve(OS_SN_OP) == 1);
    OS_CHECK_EQ_U32(tb_s[0].ctr[OS_CTR_ACYC_RETRY], 1u);
}

OS_TEST(OST_SSDO_13)
{
    uint8_t k;
    up();
    /* the rate limit is os_port's; every request handed to this module is answered */
    OS_CHECK(OS_SSDO_MAX_PER_FRAME >= 1u);
    for (k = 0u; k < 3u; k++) {
        req(ID_REQ, 0x20u, 0x1018u, 7u, (uint16_t)(10u + k), 4u);
        OS_CHECK(serve(OS_SN_OP) == 1);
    }
}

OS_TEST(OST_SSDO_14)
{
    up();
    req(ID_REQ, 0x20u, 0x1018u, 7u, 1u, 4u);
    OS_CHECK(serve(OS_SN_PREOP) == 1);
    OS_CHECK_EQ_U32(tx.db[0], 0x20u);
    OS_CHECK(serve(OS_SN_OP) == 1);
    OS_CHECK_EQ_U32(tx.db[0], 0x20u);
}

OS_TEST(OST_SSDO_15)
{
    up();
    req(ID_REQ, 0x20u, 0x1234u, 0u, 1u, 4u);
    OS_CHECK(serve(OS_SN_OP) == 1);
    is_abort(ABORT_NOOBJ, 0x1234u, 0u, ID_RSP);
    OS_CHECK_EQ_U32(tx.db[4], 0x00u);
    OS_CHECK_EQ_U32(tx.db[5], 0x00u);
    OS_CHECK_EQ_U32(tx.db[6], 0x02u);
    OS_CHECK_EQ_U32(tx.db[7], 0x06u);
    req(ID_REQ_SLIM, 0x20u, 0x1018u, 7u, 2u, 4u); /* there is no slim upload */
    OS_CHECK(serve(OS_SN_OP) == 1);
    is_abort(OS_SSDO_ABORT_UNSUPPORTED, 0x1018u, 7u, ID_RSP_SLIM);
    OS_CHECK_EQ_U32((uint32_t)(tx.id6 << 2), 0xECu);
}

OS_TEST(OST_SSDO_17)
{
    up();
    /* no SSDO client and no SNMT or SSDO communication objects in the SOD */
    OS_CHECK(os_sod_exists(0x1201u, 0u) == ABORT_NOOBJ);
    OS_CHECK(os_sod_exists(0x1202u, 0u) == ABORT_NOOBJ);
    req(ID_REQ, 0x08u, 0x1018u, 7u, 1u, 8u); /* segment: refused, no segment handler */
    OS_CHECK(serve(OS_SN_OP) == 1);
    OS_CHECK_EQ_U32(os_get_u32(&tx.db[4]), 0x05040001u);
}

OS_TEST(OST_SSDO_12B)
{
    up();
    req(ID_REQ, 0x20u, 0x1018u, 7u, 4u, 4u);
    OS_CHECK(serve(OS_SN_OP) == 1);
    rx.tadr = CLIENT + 1u; /* the same number from another client is not a repeat */
    OS_CHECK(serve(OS_SN_OP) == 1);
    OS_CHECK_EQ_U32(tb_s[0].ctr[OS_CTR_ACYC_RETRY], 0u);
    OS_CHECK_EQ_U32(tx.adr, CLIENT + 1u);
}
