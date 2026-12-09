/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * test_os_sod_snap.c: unit tests of the snapshots os_sod hands to other modules (os_snmt, SCM,
 * os_spdo, codec, identity), the mapping tables, the set_to_OP check and read refusals
 * Test ids: OST-SOD-26, 27, 29, 30, 31 and OST-SOD-X1 to X4.
 */
#include "../src/os_sod_priv.h"
#include "os_port_hw_fake.h"
#include "os_ssdo.h"
#include "os_test.h"
#include "tb_sod.h"

OS_SUITE(os_sod_snap);

#define ROLE ((uint8_t)(OS_SNMT_WITH_SCM != 0u ? TB_CONTROLLER : TB_DEVICE))
#define N ((uint8_t)OS_SOD_INST)
#define SAT 0x7FFFFFFFu

/** Read an object into b. Returns: abort code; *n = length. */
static uint32_t rdb(uint16_t idx, uint8_t sub, uint8_t *b, uint8_t *n)
{
    *n = 16u;
    return os_sod_read(tb_s, 0u, idx, sub, b, n);
}

OS_TEST(OST_SOD_26)
{
    os_snmt_params_t p;
    OS_CHECK(tb_boot() == OS_SOD_OK);
    os_sod_snmt_params(tb_s, 0u, &p);
    OS_CHECK_EQ_U32(p.guard_time_us, 200000u);
    OS_CHECK_EQ_U32(p.reset_refresh_us, 500000u);
    OS_CHECK_EQ_U32(p.life_factor, 6u);
    OS_CHECK_EQ_U32(p.reset_max_retries, 255u);
    OS_CHECK_EQ_U32(p.sadr, tb_v[0].tx_sadr);
    OS_CHECK_EQ_U32(p.scm_sadr, 1u);
    OS_CHECK_EQ_U32(p.sdn, 7u);
    OS_CHECK_EQ_U32(p.tx2_sadr, 0u);
    OS_CHECK_EQ_U32(p.tx2_spdo_no, 0u);
    OS_CHECK_EQ_U32(p.param_ts, tb_v[0].stamp);
    OS_CHECK_EQ_U32(p.param_ok, 1u);
    OS_CHECK_MEM(p.udid, tb_v[0].udid, 6u);
    OS_CHECK_MEM(p.scm_udid, tb_v[0].scm_udid, 6u);
    /* a guard time that does not verify is still saturated when read for diagnosis */
    tb_opts_clear();
    tb_load(0u, 1u);
    tb_v[0].guard = 0xFFFFFFFFu;
    tb_v[0].reset_ref = 0xFFFFFFFFu;
    tb_flash_slot(0u, tb_buf, tb_slot_build(tb_buf, ROLE, N, 1u, tb_v));
    OS_CHECK(os_sod_init(tb_s, N, (os_sod_role_t)ROLE) == OS_SOD_E_RANGE);
    os_sod_snmt_params(tb_s, 0u, &p);
    OS_CHECK_EQ_U32(p.guard_time_us, SAT);
    OS_CHECK_EQ_U32(p.reset_refresh_us, SAT);
    OS_CHECK_EQ_U32(p.param_ok, 0u);
}

OS_TEST(OST_SOD_27)
{
    uint8_t b[16];
    uint8_t n;
    uint16_t m;
    uint8_t cnt;
    OS_CHECK(tb_boot() == OS_SOD_OK);
    for (m = 0u; m < 2u; m++) {
        uint16_t idx = m == 0u ? 0x1800u : 0xC000u;
        uint32_t bits = 0u;
        uint8_t k;
        OS_CHECK(rdb(idx, 0u, b, &n) == 0u);
        cnt = b[0];
        for (k = 1u; k <= cnt; k++) {
            uint32_t e;
            uint8_t len;
            OS_CHECK(rdb(idx, k, b, &n) == 0u && n == 4u);
            e = os_get_u32(b);
            bits += e & 0xFFu;
            OS_CHECK(rdb((uint16_t)(e >> 16), (uint8_t)(e >> 8), b, &len) == 0u);
            OS_CHECK_EQ_U32(len * 8u, e & 0xFFu); /* names an existing object, same length */
            OS_CHECK(((e >> 16) == 0x6000u) || ((e >> 16) == 0x6100u)); /* no dummy entry */
        }
        OS_CHECK_EQ_U32(bits, (m == 0u) == (ROLE == TB_DEVICE) ? 72u : 96u);
    }
}

OS_TEST(OST_SOD_29)
{
    os_scm_cfg_t c;
    uint8_t i;
    os_snmt_params_t p;
    uint8_t j;
    OS_CHECK(tb_boot() == OS_SOD_OK);
    os_sod_scm_cfg(tb_s, &c);
    OS_CHECK_EQ_U32(c.resp_timeout_us, OS_SNMT_RESPONSE_TIMEOUT_MS * 1000u);
    OS_CHECK_EQ_U32(c.busy_retry_us, OS_SNMT_BUSY_RETRY_MS * 1000u);
    OS_CHECK_EQ_U32(c.request_retries, OS_SNMT_REQUEST_RETRIES);
    OS_CHECK_EQ_U32(c.guard_miss_max, OS_SNMT_GUARD_MISS_MAX);
    OS_CHECK_EQ_U32(c.busy_max, OS_SNMT_BUSY_MAX);
#if OS_SNMT_WITH_SCM
    OS_CHECK_EQ_U32(c.n_remote, 7u);
    OS_CHECK_EQ_U32(c.guard_time_us, 200000u);
    OS_CHECK_EQ_U32(c.life_factor, 6u);
    OS_CHECK_EQ_U32(c.sdn, 7u);
    OS_CHECK_MEM(c.scm_udid, tb_v[0].scm_udid, 6u);
    for (i = 0u; i < 7u; i++) {
        OS_CHECK_EQ_U32(c.remote[i].sadr, tb_v[i].r_sadr);
        OS_CHECK_EQ_U32(c.remote[i].param_ts, tb_v[i].r_ts);
        OS_CHECK_EQ_U32(c.remote[i].tx2_sadr, 0u);
        OS_CHECK_EQ_U32(c.remote[i].tx2_spdo_no, 0u);
        OS_CHECK_MEM(c.remote[i].udid, tb_v[i].r_udid, 6u);
        os_sod_snmt_params(tb_s, i, &p);
        OS_CHECK_EQ_U32(p.sadr, tb_v[i].tx_sadr);
        OS_CHECK_MEM(p.udid, tb_v[i].udid, 6u);
        for (j = 0u; j < i; j++) {
            OS_CHECK(c.remote[j].sadr != c.remote[i].sadr);
        }
    }
#else
    OS_CHECK_EQ_U32(c.n_remote, 0u);
    (void)i;
    (void)p;
    (void)j;
#endif
}

OS_TEST(OST_SOD_30)
{
    uint8_t *f = os_fake_flash_image();
    uint32_t img0 = 16u + 22u + (ROLE == TB_CONTROLLER ? 16u : 0u) + 8u;
    OS_CHECK(tb_boot() == OS_SOD_OK);
    OS_CHECK(os_sod_check_now(tb_s, 0u) == OS_SOD_OK);
    f[img0 + 20u] ^= 0x01u; /* instance 0, a byte of the Rx record */
    OS_CHECK(os_sod_check_now(tb_s, 0u) == OS_SOD_E_CRC);
    OS_CHECK_EQ_U32(tb_s[0].ok, 0u);
    OS_CHECK_EQ_U32(tb_s[0].err, 0x81u);
    OS_CHECK(os_sod_check_now(tb_s, 0u) == OS_SOD_E_CRC); /* the failure stays */
#if OS_SNMT_WITH_SCM
    OS_CHECK(os_sod_check_now(tb_s, 1u) == OS_SOD_OK); /* the other instance is unaffected */
    OS_CHECK_EQ_U32(tb_s[1].ok, 1u);
#endif
    OS_CHECK(os_sod_check_now(tb_s, N) == OS_SOD_E_VARIANT);
    tb_s[0].res = (uint8_t)OS_SOD_OK; /* never initialised: no result to give back */
    OS_CHECK(os_sod_check_now(tb_s, 0u) == OS_SOD_E_STATE);
}

OS_TEST(OST_SOD_30B)
{
    os_sn_t sn;
    os_snmt_params_t p;
    OS_CHECK(tb_boot() == OS_SOD_OK);
    os_sod_snmt_params(tb_s, 0u, &p);
    sn.p = &p;
    sn.state = (uint8_t)OS_SN_OP;
    os_sod_bind_sn(tb_s, 0u, &sn);
    OS_CHECK(os_sod_check_now(tb_s, 0u) == OS_SOD_OK);
    p.sdn ^= 1u; /* the RAM copy changes after binding */
    OS_CHECK(os_sod_check_now(tb_s, 0u) == OS_SOD_E_CRC);
    OS_CHECK_EQ_U32(sn.state, OS_SN_OP); /* the gate only reports: no forced PRE-OP here */
    OS_CHECK(tb_boot() == OS_SOD_OK);
    os_sod_snmt_params(tb_s, 0u, &p);
    p.sdn ^= 1u; /* the copy was already wrong when bound: flash disagrees */
    os_sod_bind_sn(tb_s, 0u, &sn);
    OS_CHECK(os_sod_check_now(tb_s, 0u) == OS_SOD_E_CRC);
    os_sod_bind_sn(tb_s, N, &sn); /* ignored */
    sn.p = NULL;
    os_sod_bind_sn(tb_s, 0u, &sn);
    OS_CHECK_EQ_U32(tb_s[0].snap_crc, 0u);
    os_sod_bind_sn(tb_s, 0u, NULL);
    OS_CHECK(tb_s[0].sn == NULL);
}

/** Decode a mapping entry: index, sub-index, bits (the helper of the tool). */
static void dec(uint32_t e, uint16_t *idx, uint8_t *sub, uint8_t *bits)
{
    *idx = (uint16_t)(e >> 16);
    *sub = (uint8_t)(e >> 8);
    *bits = (uint8_t)e;
}

OS_TEST(OST_SOD_31)
{
    uint16_t idx;
    uint8_t sub;
    uint8_t bits;
    dec(0x60000108u, &idx, &sub, &bits);
    OS_CHECK(idx == 0x6000u && sub == 1u && bits == 8u);
    dec(0x00060010u, &idx, &sub, &bits);
    OS_CHECK(idx == 0x0006u && sub == 0u && bits == 16u); /* a dummy entry, not used here */
    dec(0x62000108u, &idx, &sub, &bits);
    OS_CHECK(idx == 0x6200u && sub == 1u && bits == 8u);
}

OS_TEST(OST_SOD_X1)
{
    os_spdo_params_t sp;
    OS_CHECK(tb_boot() == OS_SOD_OK);
    os_sod_spdo_params(tb_s, 0u, &sp);
    OS_CHECK_EQ_U32(sp.tx[0].sadr, tb_v[0].tx_sadr);
    OS_CHECK_EQ_U32(sp.tx[0].refresh_ct, 1000u);
    OS_CHECK_EQ_U32(sp.tx[0].n_tres, 3u);
    OS_CHECK_EQ_U32(sp.tx[0].payload_len, ROLE == TB_DEVICE ? 12u : 9u);
    OS_CHECK_EQ_U32(sp.rx[0].payload_len, ROLE == TB_DEVICE ? 9u : 12u);
    OS_CHECK_EQ_U32(sp.rx[0].sadr, tb_v[0].rx_sadr);
    OS_CHECK_EQ_U32(sp.rx[0].sct_ct, 10000u);
    OS_CHECK_EQ_U32(sp.rx[0].td_ct, 0u);
    OS_CHECK_EQ_U32(sp.rx[0].ts_ct, 2100u);
    OS_CHECK_EQ_U32(sp.rx[0].cycle_ct, 20000u);
    OS_CHECK_EQ_U32(sp.rx[0].min_ts, 1u);
    OS_CHECK_EQ_U32(sp.rx[0].max_ts, 3225u);
    OS_CHECK_EQ_U32(sp.rx[0].min_spdo, 1u);
    OS_CHECK_EQ_U32(sp.rx[0].max_spdo, 3225u);
    OS_CHECK_EQ_U32(sp.rx[0].best_case, 0u);
    OS_CHECK_EQ_U32(sp.rx[0].ct_age_max, OS_SPDO_CT_AGE_MAX_CT);
    OS_CHECK_EQ_U32(sp.rx[0].m, 2u);
    OS_CHECK_EQ_U32(sp.rx[0].tx_no, 0u);
    OS_CHECK_EQ_U32(sp.rx[0].seq_window, 16u);
    OS_CHECK_EQ_U32(sp.rx[0].confirm_frames, 2u);
    OS_CHECK(sp.safe_image[0] == os_sod_safe_app());
    OS_CHECK_EQ_U32(os_spdo_cfg_check(&sp), OS_SPDO_CFG_OK); /* os_spdo accepts the defaults */
    os_sod_spdo_params(tb_s, N, &sp); /* no such instance: all zero, both SPDO inactive */
    OS_CHECK_EQ_U32(sp.tx[0].sadr, 0u);
    OS_CHECK_EQ_U32(sp.rx[0].sadr, 0u);
    OS_CHECK(sp.safe_image[0] == NULL);
}

OS_TEST(OST_SOD_X2)
{
    os_frame_ctx_t c;
    os_sod_ident_t id;
    OS_CHECK(tb_boot() == OS_SOD_OK);
    os_sod_frame_ctx(tb_s, 0u, &c);
    OS_CHECK_EQ_U32(c.sdn_expect, 7u);
    OS_CHECK_MEM(c.scm_udid, tb_v[0].scm_udid, 6u);
    os_sod_ident_get(tb_s, 0u, &id);
    OS_CHECK_MEM(id.udid, tb_v[0].udid, 6u);
    OS_CHECK_EQ_U32(id.serial, tb_v[0].serial);
    OS_CHECK_EQ_U32(id.install_code, 0xA1B2C3D4u);
    OS_CHECK_EQ_U32(id.device_id, 0x0102u);
    OS_CHECK_EQ_U32(id.reset_refresh, 5000u);
    OS_CHECK_EQ_U32(id.reset_max, 255u);
    os_sod_frame_ctx(tb_s, N, &c); /* no such instance: zeros */
    OS_CHECK_EQ_U32(c.sdn_expect, 0u);
    os_sod_ident_get(tb_s, N, &id);
    OS_CHECK_EQ_U32(id.device_id, 0u);
}

OS_TEST(OST_SOD_X3)
{
    uint8_t b[16];
    uint8_t n;
    OS_CHECK(tb_boot() == OS_SOD_OK);
    n = 3u; /* the caller's buffer is too small for the 4 byte value */
    OS_CHECK(os_sod_read(tb_s, 0u, 0x100Cu, 1u, b, &n) == OS_SSDO_ABORT_UNSUPPORTED);
    n = 16u;
    OS_CHECK(os_sod_read(tb_s, N, 0x100Cu, 1u, b, &n) == OS_SSDO_ABORT_NO_OBJECT);
    os_fake_flash_fault(OS_FAKE_OP_READ, 1u, OS_FLASH_ECC); /* the view cannot be read */
    OS_CHECK(rdb(0x100Cu, 1u, b, &n) == OS_SSDO_ABORT_DEVICE_STATE);
    /* without a verified block only the objects that do not depend on it are served */
    tb_opts_clear();
    tb_load(0u, 1u);
    tb_v[0].install = 0u;
    tb_flash_slot(0u, tb_buf, tb_slot_build(tb_buf, ROLE, N, 1u, tb_v));
    OS_CHECK(os_sod_init(tb_s, N, (os_sod_role_t)ROLE) == OS_SOD_E_CROSS);
    OS_CHECK(rdb(0x1200u, 1u, b, &n) == OS_SSDO_ABORT_DEVICE_STATE);
    OS_CHECK(rdb(0x1019u, 0u, b, &n) == OS_SSDO_ABORT_DEVICE_STATE);
    OS_CHECK(rdb(0x1018u, 1u, b, &n) == 0u);
    OS_CHECK(rdb(0x1018u, 9u, b, &n) == 0u);
    OS_CHECK(rdb(0x1001u, 0u, b, &n) == 0u);
    OS_CHECK(rdb(0x6000u, 3u, b, &n) == 0u);
    OS_CHECK(rdb(0x1004u, 1u, b, &n) == 0u);
}
