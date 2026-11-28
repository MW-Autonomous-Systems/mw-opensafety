/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * test_os_sod_rec.c: unit tests of the typed CMD and STS records, the payload mapping, the safe
 * defaults, the 1004h counters, the 1001h error register and the 1018h identity objects
 *. Test ids: OST-SOD-19 to 25.
 */
#include "../src/os_sod_priv.h"
#include "os_port_hw_fake.h"
#include "os_test.h"
#include "tb_sod.h"

OS_SUITE(os_sod_rec);

#define ROLE ((uint8_t)(OS_SNMT_WITH_SCM != 0u ? TB_CONTROLLER : TB_DEVICE))
#define N ((uint8_t)OS_SOD_INST)

/** Read an object into *v (little endian, up to 4 bytes). Returns: abort code. */
static uint32_t rd(uint16_t idx, uint8_t sub, uint32_t *v)
{
    uint8_t b[16];
    uint8_t len = (uint8_t)sizeof b;
    uint32_t ac = os_sod_read(tb_s, 0u, idx, sub, b, &len);
    if (ac == 0u) {
        *v = len >= 4u ? os_get_u32(b) : (len >= 2u ? os_get_u16(b) : b[0]);
    }
    return ac;
}

static uint32_t val(uint16_t idx, uint8_t sub)
{
    uint32_t v = 0xDEADBEEFu;
    OS_CHECK(rd(idx, sub, &v) == 0u);
    return v;
}

OS_TEST(OST_SOD_19)
{
    uint8_t b[12];
    os_cmd_t r = {0x0102u, 0x01u, 0xA1B2C3D4u, 0x07u, 0u};
    static const uint8_t want[9] = {0x02, 0x01, 0x01, 0xD4, 0xC3, 0xB2, 0xA1, 0x07, 0x00};
    os_sod_cmd_pack(&r, b);
    OS_CHECK_MEM(b, want, 9u);
}

OS_TEST(OST_SOD_22)
{
    uint8_t b[12];
    os_sts_t r = {0x0102u, 0xA1B2C3D4u, 0x03u, 0x1234u, 0x07u, 0x09u, 0u};
    static const uint8_t want[12] = {0x02, 0x01, 0xD4, 0xC3, 0xB2, 0xA1,
                                     0x03, 0x34, 0x12, 0x07, 0x09, 0x00};
    os_sod_sts_pack(&r, b);
    OS_CHECK_MEM(b, want, 12u);
}

OS_TEST(OST_SOD_20)
{
    uint8_t pl[16];
    uint8_t k;
    os_cmd_t cmd = {0x0102u, 0x01u, 0xA1B2C3D4u, 0x07u, 0u};
    os_sts_t sts = {0x0102u, 0xA1B2C3D4u, 0x03u, 0x1234u, 0x07u, 0x09u, 0u};
    os_cmd_t g5;
    os_sts_t g7;
    uint8_t good = (uint8_t)(ROLE == TB_DEVICE ? 9u : 12u);
    OS_CHECK(tb_boot() == OS_SOD_OK);
    if (ROLE == TB_DEVICE) {
        os_sod_cmd_pack(&cmd, pl);
    } else {
        os_sod_sts_pack(&sts, pl);
    }
    for (k = 0u; k < 16u; k++) { /* every length: only the right one is taken */
        OS_CHECK(os_sod_unpack(tb_s, 0u, 0u, pl, k) == (k == good ? 1 : 0));
    }
    OS_CHECK_EQ_U32(tb_s[0].ctr[OS_CTR_SFS_LENGTH], 15u);
    os_sod_cmd_get(tb_s, 0u, 0u, &g5);
    os_sod_sts_get(tb_s, 0u, 0u, &g7);
    if (ROLE == TB_DEVICE) {
        OS_CHECK_EQ_U32(g5.install_code, 0xA1B2C3D4u);
        OS_CHECK_EQ_U32(g5.device_id, 0x0102u);
        OS_CHECK_EQ_U32(g5.seq, 7u);
    } else {
        OS_CHECK_EQ_U32(g7.fault_code, 0x1234u);
        OS_CHECK_EQ_U32(g7.echo_seq, 7u);
    }
    OS_CHECK_EQ_U32(tb_s[0].rx_seen, 1u);
    OS_CHECK(os_sod_unpack(tb_s, 0u, 1u, pl, good) == 0); /* no such Rx */
    OS_CHECK(os_sod_unpack(tb_s, N, 0u, pl, good) == 0);  /* no such instance */
}

OS_TEST(OST_SOD_21)
{
    os_cmd_t cmd;
    os_sts_t sts;
    uint8_t pl[12];
    OS_CHECK(tb_boot() == OS_SOD_OK);
    os_sod_rx_safe(tb_s, 0u, 0u);
    os_sod_cmd_get(tb_s, 0u, 0u, &cmd);
    os_sod_sts_get(tb_s, 0u, 0u, &sts);
    OS_CHECK_EQ_U32(cmd.flags, 0x02u);
    OS_CHECK_EQ_U32(cmd.install_code, 0u);
    OS_CHECK_EQ_U32(sts.state, 0xFFu);
    OS_CHECK_EQ_U32(sts.fault_code, 0xFFFFu);
    if (ROLE == TB_DEVICE) {
        os_sod_cmd_pack(&cmd, pl);
        OS_CHECK_MEM(os_sod_safe_app(), pl, OS_SPDO_APP_CMD);
    } else {
        os_sod_sts_pack(&sts, pl);
        OS_CHECK_MEM(os_sod_safe_app(), pl, OS_SPDO_APP_STS);
    }
    tb_s[0].rx_seen = 1u;
    os_sod_rx_safe(tb_s, 0u, 0u);
    OS_CHECK_EQ_U32(tb_s[0].rx_seen, 0u);
    os_sod_rx_safe(tb_s, 0u, 5u); /* ignored */
    os_sod_rx_safe(tb_s, N, 0u);  /* ignored */
}

OS_TEST(OST_SOD_23)
{
    OS_CHECK(tb_boot() == OS_SOD_OK);
    OS_CHECK_EQ_U32(val(0x1001u, 0u), 0u);
    os_sod_err_set(tb_s, 0u, 0x10u, 1u);
    OS_CHECK_EQ_U32(val(0x1001u, 0u), 0x11u);
    os_sod_err_set(tb_s, 0u, 0x10u, 0u);
    OS_CHECK_EQ_U32(val(0x1001u, 0u), 0u);
    os_sod_err_set(tb_s, 0u, 0x01u, 1u); /* bit 0 alone cannot be set */
    OS_CHECK_EQ_U32(val(0x1001u, 0u), 0u);
    os_sod_err_set(tb_s, N, 0x10u, 1u);  /* no such instance */
}

OS_TEST(OST_SOD_24)
{
    uint8_t c;
    uint8_t k;
    OS_CHECK(tb_boot() == OS_SOD_OK);
    for (c = 0u; c < OS_SOD_CTR_COUNT; c++) {
        for (k = 0u; k <= c; k++) {
            os_sod_count(tb_s, 0u, (os_ctr_t)c);
        }
    }
    for (c = 0u; c < OS_SOD_CTR_COUNT; c++) {
        OS_CHECK_EQ_U32(val(0x1004u, (uint8_t)(c + 1u)), c + 1u);
    }
    tb_s[0].ctr[OS_CTR_COMMON] = 0xFFFFFFFFu;
    os_sod_count(tb_s, 0u, OS_CTR_COMMON);
    OS_CHECK_EQ_U32(val(0x1004u, 14u), 0xFFFFFFFFu);
    os_sod_count(tb_s, N, OS_CTR_COMMON);
    os_sod_count(tb_s, 0u, (os_ctr_t)OS_SOD_CTR_COUNT);
}

OS_TEST(OST_SOD_25)
{
    uint8_t b[8];
    uint8_t n = 8u;
    const uint8_t *img =
        &os_fake_flash_image()[16u + 22u + (ROLE == TB_CONTROLLER ? 16u : 0u) + 8u];
    OS_CHECK(tb_boot() == OS_SOD_OK);
    os_fake_set_fw_crc(0xCAFEF00Du);
    OS_CHECK_EQ_U32(val(0x1018u, 0u), 9u);
    OS_CHECK_EQ_U32(val(0x1018u, 1u), OS_SOD_VENDOR_ID);
    OS_CHECK_EQ_U32(val(0x1018u, 2u),
                    ROLE == TB_DEVICE ? OS_SOD_PRODUCT_DEVICE : OS_SOD_PRODUCT_CONTROLLER);
    OS_CHECK_EQ_U32(val(0x1018u, 3u) >> 16, OS_SOD_REV_MAJOR);
    OS_CHECK_EQ_U32(val(0x1018u, 3u) & 0xFFFFu, OS_SOD_REV_MINOR);
    OS_CHECK_EQ_U32(val(0x1018u, 4u), tb_v[0].serial);
    OS_CHECK_EQ_U32(val(0x1018u, 5u), 0xCAFEF00Du);
    OS_CHECK_EQ_U32(val(0x1018u, 8u), OS_SOD_STACK_CHKSUM);
    OS_CHECK_EQ_U32(val(0x1018u, 9u), 0x0105u);
    OS_CHECK(os_sod_read(tb_s, 0u, 0x1018u, 6u, b, &n) == 0u && n == 8u);
    OS_CHECK_EQ_U32(os_get_u32(b), tb_v[0].stamp);
    OS_CHECK_EQ_U32(os_get_u32(&b[4]),
                    os_crc_ref(0x1EDC6F41u, 32u, 0u, img, 104u));
}
