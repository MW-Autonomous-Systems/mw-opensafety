/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * test_os_sod_cov.c: unit tests of the remaining paths of os_sod: damaged headers, flash errors
 * in checks, both roles in the slot checks, the commissioning on an empty or damaged device,
 * the public pack and record access, and the walk with an instance that fails during it.
 * Test ids: OST-SOD-X6 to X12 (extra branch tests beyond the main list).
 */
#include "../src/os_sod_priv.h"
#include "os_port_hw_fake.h"
#include "os_test.h"
#include "tb_sod.h"

OS_SUITE(os_sod_cov);

#define ROLE ((uint8_t)(OS_SNMT_WITH_SCM != 0u ? TB_CONTROLLER : TB_DEVICE))
#define N ((uint8_t)OS_SOD_INST)
#define PASS_US OS_PASS_US
#define PERIOD_US (OS_SOD_RECHECK_PERIOD_MS * 1000u)

/** Boot a slot with the header option set; Returns: init result. */
static os_sod_res_t boot_hdr(void)
{
    tb_load(0u, 1u); /* tb_opts already set by the caller: the header carries them */
    tb_flash_slot(0u, tb_buf, tb_slot_build(tb_buf, ROLE, N, 1u, tb_v));
    return os_sod_init(tb_s, N, (os_sod_role_t)ROLE);
}

OS_TEST(OST_SOD_X6)
{
    tb_opts_clear();
    tb_opts.bad_format = 1u;
    OS_CHECK(boot_hdr() == OS_SOD_E_FORMAT); /* not a slot at all: nothing committed */
    tb_opts_clear();
    tb_opts.len_add = 0xF000u; /* longer than the largest slot */
    OS_CHECK(boot_hdr() == OS_SOD_E_FORMAT);
    tb_opts_clear();
    tb_opts.len_add = 1u; /* not a multiple of 4 */
    OS_CHECK(boot_hdr() == OS_SOD_E_FORMAT);
    tb_opts_clear();
    tb_opts.len_add = (uint16_t)(100u - os_sod_slot_len((os_sod_role_t)ROLE, N)); /* total 100 */
    OS_CHECK(boot_hdr() == OS_SOD_E_FORMAT);
    tb_opts_clear();
    tb_opts.bad_rsv = 1u; /* scan accepts it; the header check does not */
    OS_CHECK(boot_hdr() == OS_SOD_E_FORMAT);
    OS_CHECK_EQ_U32(tb_s[0].slot, OS_SOD_SLOT_NONE);
    tb_opts_clear();
    tb_opts.bad_rsv2 = 1u;
    OS_CHECK(boot_hdr() == OS_SOD_E_FORMAT);
    tb_opts_clear();
    tb_opts.n_set = 0;
    OS_CHECK(boot_hdr() == OS_SOD_E_FORMAT);
    tb_opts_clear();
    tb_opts.bad_role = 1u;
    OS_CHECK(boot_hdr() == OS_SOD_E_VARIANT);
    tb_opts_clear();
    OS_CHECK(boot_hdr() == OS_SOD_OK);
}

OS_TEST(OST_SOD_X7)
{
    uint8_t n = 0u;
    uint32_t gen = 0u;
    uint16_t total = 0u;
    os_snmt_params_t p;
    OS_CHECK(tb_boot() == OS_SOD_OK);
    os_fake_flash_fault(OS_FAKE_OP_READ, 1u, OS_FLASH_ECC);
    OS_CHECK(os_sod_hdr_check(0u, (os_sod_role_t)ROLE, &n, &gen, &total) == OS_SOD_E_FLASH);
    OS_CHECK(os_sod_hdr_check(0u, (os_sod_role_t)ROLE, &n, &gen, &total) == OS_SOD_OK);
    OS_CHECK(n == N && gen == 1u && total == os_sod_slot_len((os_sod_role_t)ROLE, N));
    os_fake_flash_fault(OS_FAKE_OP_READ, 1u, OS_FLASH_ECC);
    OS_CHECK(os_sod_verify_slot(0u, (os_sod_role_t)ROLE, N) == OS_SOD_E_FLASH);
    os_fake_flash_fault(OS_FAKE_OP_READ, 1u, OS_FLASH_ECC);
    OS_CHECK(os_sod_check_now(tb_s, 0u) == OS_SOD_E_FLASH);
    OS_CHECK_EQ_U32(tb_s[0].ok, 0u);
    /* every reader gives zeros when the instance cannot be read */
    OS_CHECK(tb_boot() == OS_SOD_OK);
    os_fake_flash_fault(OS_FAKE_OP_READ, 1u, OS_FLASH_ECC);
    os_sod_snmt_params(tb_s, 0u, &p);
    OS_CHECK_EQ_U32(p.param_ok, 0u);
    OS_CHECK_EQ_U32(p.sadr, 0u);
    OS_CHECK(os_sod_init(tb_s, N, (os_sod_role_t)ROLE) == OS_SOD_OK);
    os_fake_flash_fault(OS_FAKE_OP_READ, 1u, OS_FLASH_ECC);
    {
        os_scm_cfg_t c;
        os_sod_scm_cfg(tb_s, &c);
        OS_CHECK_EQ_U32(c.n_remote, 0u);
    }
}

typedef void (*mut_t)(tb_inst_t *v, uint8_t k);
static void m_none(tb_inst_t *v, uint8_t k) { (void)v; (void)k; }
static void m_tx_tx(tb_inst_t *v, uint8_t k) { v[k].tx_sadr = v[0].tx_sadr; }
static void m_tx_rx(tb_inst_t *v, uint8_t k) { v[k].tx_sadr = v[0].rx_sadr; }
static void m_rx_tx(tb_inst_t *v, uint8_t k)
{
    v[k].rx_sadr = v[0].tx_sadr;
    v[k].r_sadr = v[0].tx_sadr;
}
static void m_rx_rx(tb_inst_t *v, uint8_t k)
{
    v[k].rx_sadr = v[0].rx_sadr;
    v[k].r_sadr = v[0].rx_sadr;
}

/** Build a slot of the given role and n instances, apply a change to instance k, verify it. */
static os_sod_res_t slot_check(uint8_t role, uint8_t n, uint8_t k, mut_t m)
{
    uint8_t i;
    os_fake_reset();
    for (i = 0u; i < n; i++) {
        tb_inst_default(&tb_v[i], i, role);
    }
    m(tb_v, k);
    tb_flash_slot(0u, tb_buf, tb_slot_build(tb_buf, role, n, 1u, tb_v));
    return os_sod_verify_slot(0u, (os_sod_role_t)role, n);
}

OS_TEST(OST_SOD_X8)
{
    uint8_t r;
    for (r = TB_DEVICE; r <= TB_CONTROLLER; r++) {
        tb_opts_clear();
        OS_CHECK(slot_check(r, 1u, 0u, m_none) == OS_SOD_OK);
        OS_CHECK(slot_check(r, 3u, 2u, m_none) == OS_SOD_OK);
        OS_CHECK(slot_check(r, 3u, 2u, m_tx_tx) == OS_SOD_E_CROSS);
        OS_CHECK(slot_check(r, 3u, 2u, m_tx_rx) == OS_SOD_E_CROSS);
        OS_CHECK(slot_check(r, 3u, 2u, m_rx_tx) == OS_SOD_E_CROSS);
        OS_CHECK(slot_check(r, 3u, 2u, m_rx_rx) == OS_SOD_E_CROSS);
        /* the mapping of either direction changed: fixed field, in both roles */
        tb_opts.img_off = TB_IMG_MAP_RX + 1;
        tb_opts.img_val = 0x55u;
        OS_CHECK(slot_check(r, 1u, 0u, m_none) == OS_SOD_E_FIXED);
        tb_opts.img_off = tb_img_tx(r) + 5 + 1;
        OS_CHECK(slot_check(r, 1u, 0u, m_none) == OS_SOD_E_FIXED);
    }
    tb_opts_clear();
}

/** Commit file of generation gen with the serial given. Returns: its length. */
static uint16_t file_of(uint8_t *out, uint32_t gen, uint32_t serial)
{
    tb_v[0].serial = serial;
    return tb_slot_build(out, ROLE, N, gen, tb_v);
}

OS_TEST(OST_SOD_X9)
{
    static uint8_t f[TB_SLOT_MAX];
    os_sod_commit_t c;
    uint16_t len;
    uint8_t b[4];
    uint8_t n = 4u;
    /* an empty device: the first commissioning goes to slot 0 */
    OS_CHECK(tb_boot() == OS_SOD_OK);
    OS_CHECK(os_hw_flash_erase(0u) == OS_FLASH_OK);
    len = file_of(f, 1u, 0x01010101u);
    OS_CHECK(os_sod_commit_begin(&c, (os_sod_role_t)ROLE, len) == OS_SOD_OK);
    OS_CHECK_EQ_U32(c.slot, 0u);
    OS_CHECK(os_sod_commit_chunk(&c, 0u, f, (uint16_t)(len - 4u)) == OS_SOD_OK);
    OS_CHECK(os_sod_commit_chunk(&c, (uint16_t)(len - 4u), &f[len - 4u], 4u) == OS_SOD_OK);
    OS_CHECK(os_sod_commit_chunk(&c, len, f, 0u) == OS_SOD_OK); /* an empty chunk at the end */
    OS_CHECK(os_sod_commit_end(&c) == OS_SOD_OK);
    OS_CHECK(os_sod_init(tb_s, N, (os_sod_role_t)ROLE) == OS_SOD_OK);
    OS_CHECK_EQ_U32(tb_s[0].slot, 0u);
    /* a damaged newer slot is the one that gets overwritten; the older valid one stays.
     * start-up ignores the damaged slot (counted) and keeps slot 0. */
    len = file_of(f, 2u, 0x02020202u);
    tb_flash_slot(1u, f, len);
    os_fake_flash_flip_bit(os_sod_slot_off(1u) + 20u, 1u);
    OS_CHECK(os_sod_init(tb_s, N, (os_sod_role_t)ROLE) == OS_SOD_OK);
    OS_CHECK_EQ_U32(tb_s[0].slot, 0u);
    OS_CHECK_EQ_U32(os_sod_slot_event(tb_s), 1u);
    len = file_of(f, 3u, 0x03030303u);
    OS_CHECK(os_sod_commit_begin(&c, (os_sod_role_t)ROLE, len) == OS_SOD_OK);
    OS_CHECK_EQ_U32(c.slot, 1u);
    OS_CHECK(os_sod_commit_chunk(&c, 0u, f, len) == OS_SOD_OK);
    OS_CHECK(os_sod_commit_end(&c) == OS_SOD_OK);
    OS_CHECK(os_sod_init(tb_s, N, (os_sod_role_t)ROLE) == OS_SOD_OK);
    OS_CHECK_EQ_U32(tb_s[0].gen, 3u);
    OS_CHECK(os_sod_read(tb_s, 0u, 0x1018u, 4u, b, &n) == 0u);
    OS_CHECK_EQ_U32(os_get_u32(b), 0x03030303u);
}

OS_TEST(OST_SOD_X10)
{
    uint8_t pl[12];
    os_cmd_t cmd = {0x0102u, 0x01u, 0xA1B2C3D4u, 0x07u, 0u};
    os_sts_t sts = {0x0102u, 0xA1B2C3D4u, 0x03u, 0x1234u, 0x07u, 0x09u, 0u};
    os_cmd_t g5;
    os_sts_t g7;
    OS_CHECK(tb_boot() == OS_SOD_OK);
    os_sod_cmd_set(tb_s, 0u, 0u, &cmd);
    os_sod_sts_set(tb_s, 0u, 0u, &sts);
    os_sod_cmd_get(tb_s, 0u, 0u, &g5);
    os_sod_sts_get(tb_s, 0u, 0u, &g7);
    OS_CHECK(g5.install_code == cmd.install_code && g5.seq == 7u);
    OS_CHECK(g7.fault_code == 0x1234u && g7.seq == 9u);
#if OS_SNMT_WITH_SCM
    OS_CHECK_EQ_U32((uint32_t)os_sod_pack(tb_s, 0u, 0u, pl), 9u); /* the CONTROLLER sends CMD */
    OS_CHECK_EQ_U32(pl[2], 0x01u);
    OS_CHECK_EQ_U32(os_get_u32(&pl[3]), 0xA1B2C3D4u);
#else
    OS_CHECK_EQ_U32((uint32_t)os_sod_pack(tb_s, 0u, 0u, pl), 12u); /* the DEVICE sends STS */
    OS_CHECK_EQ_U32(pl[6], 0x03u);
    OS_CHECK_EQ_U32(os_get_u16(&pl[7]), 0x1234u);
#endif
    OS_CHECK(os_sod_pack(tb_s, 0u, 1u, pl) == 0); /* no such Tx */
    OS_CHECK(os_sod_pack(tb_s, N, 0u, pl) == 0);  /* no such instance */
    /* a bad index never writes and reads back the defaults */
    cmd.install_code = 5u;
    sts.install_code = 5u;
    os_sod_cmd_set(tb_s, N, 0u, &cmd);
    os_sod_cmd_set(tb_s, 0u, 1u, &cmd);
    os_sod_sts_set(tb_s, N, 0u, &sts);
    os_sod_sts_set(tb_s, 0u, 1u, &sts);
    os_sod_cmd_get(tb_s, 0u, 0u, &g5);
    OS_CHECK(g5.install_code == 0xA1B2C3D4u);
    os_sod_cmd_get(tb_s, 0u, 1u, &g5);
    OS_CHECK(g5.flags == 0x02u && g5.install_code == 0u);
    os_sod_cmd_get(tb_s, N, 0u, &g5);
    OS_CHECK(g5.flags == 0x02u && g5.install_code == 0u);
    os_sod_sts_get(tb_s, N, 0u, &g7);
    OS_CHECK(g7.state == 0xFFu && g7.fault_code == 0xFFFFu);
    os_sod_sts_get(tb_s, 0u, 1u, &g7);
    OS_CHECK(g7.state == 0xFFu && g7.fault_code == 0xFFFFu);
}

static os_sn_t sn[OS_SOD_INST];
static os_snmt_params_t sp[OS_SOD_INST];

OS_TEST(OST_SOD_X11)
{
    uint8_t k;
    uint32_t t;
    OS_CHECK(tb_boot() == OS_SOD_OK);
    for (k = 0u; k < N; k++) {
        os_sod_snmt_params(tb_s, k, &sp[k]);
        sn[k].p = &sp[k];
        sn[k].state = (uint8_t)OS_SN_OP;
        os_sod_bind_sn(tb_s, k, &sn[k]);
    }
    os_sod_bg(tb_s, 0u);
    os_sod_bg(tb_s, PERIOD_US); /* the first slice of the walk */
    tb_s[0].ok = 0u;            /* instance 0 fails while the walk is running */
    os_fake_flash_flip_bit(os_sod_slot_off(0u) + 100u, 1u); /* after the first slice */
    for (t = PERIOD_US + PASS_US; t < PERIOD_US + 60u * PASS_US; t += PASS_US) {
        os_sod_bg(tb_s, t);
    }
    OS_CHECK_EQ_U32(sn[0].state, OS_SN_OP); /* it was not forced a second time */
    for (k = 1u; k < N; k++) {
        OS_CHECK_EQ_U32(sn[k].state, OS_SN_PREOP);
    }
}

static uint32_t end_reads; /* flash reads made by the last commit_end */

/** A good write of generation 2 with a fault on the k-th flash read of commit_end. */
static os_sod_res_t end_with_read_fault(uint32_t k)
{
    os_sod_res_t r;
    uint32_t before;
    static uint8_t f[TB_SLOT_MAX];
    os_sod_commit_t c;
    uint16_t len;
    OS_CHECK(tb_boot() == OS_SOD_OK);
    len = file_of(f, 2u, 0x0A0A0A0Au);
    OS_CHECK(os_sod_commit_begin(&c, (os_sod_role_t)ROLE, len) == OS_SOD_OK);
    OS_CHECK(os_sod_commit_chunk(&c, 0u, f, len) == OS_SOD_OK);
    if (k != 0u) {
        os_fake_flash_fault(OS_FAKE_OP_READ, k, OS_FLASH_ECC);
    }
    before = os_fake_flash_calls(OS_FAKE_OP_READ);
    r = os_sod_commit_end(&c);
    end_reads = os_fake_flash_calls(OS_FAKE_OP_READ) - before;
    return r;
}

OS_TEST(OST_SOD_X12)
{
    static uint8_t f[TB_SLOT_MAX];
    os_sod_commit_t c;
    uint32_t reads;
    uint32_t k;
    uint8_t other = (uint8_t)(OS_SOD_INST == 1u ? 2u : 3u);
    uint16_t len;
    /* a read error at any read of commit_end refuses the write */
    OS_CHECK(end_with_read_fault(0u) == OS_SOD_OK);
    reads = end_reads;
    for (k = 1u; k <= reads; k++) {
        OS_CHECK(end_with_read_fault(k) == OS_SOD_E_FLASH);
    }
    /* a header that claims another instance count than the tool announced */
    OS_CHECK(tb_boot() == OS_SOD_OK);
    tb_opts_clear();
    tb_opts.n_set = other;
    tb_opts.len_add = (uint16_t)(os_sod_slot_len((os_sod_role_t)ROLE, other) -
                                 os_sod_slot_len((os_sod_role_t)ROLE, N));
    len = file_of(f, 2u, 1u);
    tb_opts_clear();
    OS_CHECK(os_sod_commit_begin(&c, (os_sod_role_t)ROLE, len) == OS_SOD_OK);
    OS_CHECK(os_sod_commit_chunk(&c, 0u, f, len) == OS_SOD_OK);
    OS_CHECK(os_sod_commit_end(&c) == OS_SOD_E_FORMAT);
    /* a slot with a wrong format byte is refused in the same check */
    tb_opts.bad_format = 1u;
    len = file_of(f, 2u, 1u);
    tb_opts_clear();
    OS_CHECK(os_sod_commit_begin(&c, (os_sod_role_t)ROLE, len) == OS_SOD_OK);
    OS_CHECK(os_sod_commit_chunk(&c, 0u, f, len) == OS_SOD_OK);
    OS_CHECK(os_sod_commit_end(&c) == OS_SOD_E_FORMAT);
}

/** Write a slot with one patched image byte (slot CRC and block CRC are right). */
static void patched_slot(uint8_t slot, uint32_t gen, uint8_t bad)
{
    tb_opts_clear();
    if (bad != 0u) {
        tb_opts.img_off = TB_IMG_MAP_RX + 1; /* a fixed mapping entry: fails the full check */
        tb_opts.img_val = 0x11u;
    }
    tb_flash_slot(slot, tb_buf, tb_slot_build(tb_buf, ROLE, N, gen, tb_v));
    tb_opts_clear();
}

/*
 * OST-SOD-X13 : the active block is the newest slot whose FULL check
 * passes. A newer slot with a right slot CRC that fails the full check is ignored and counted;
 * with both slots failing, the result is the newest slot's; a flash read error is no reason to
 * fall back.
 */
OS_TEST(OST_SOD_X13)
{
    uint32_t nth;
    uint32_t flash_errs = 0u;
    tb_opts_clear();
    tb_load(0u, 1u);
    patched_slot(0u, 1u, 0u);
    patched_slot(1u, 2u, 1u);
    OS_CHECK(os_sod_init(tb_s, N, (os_sod_role_t)ROLE) == OS_SOD_OK);
    OS_CHECK_EQ_U32(tb_s[0].slot, 0u);
    OS_CHECK_EQ_U32(tb_s[0].gen, 1u);
    OS_CHECK_EQ_U32(os_sod_slot_event(tb_s), 1u);
    patched_slot(0u, 1u, 1u); /* the older one is bad as well: the newest slot's result */
    OS_CHECK(os_sod_init(tb_s, N, (os_sod_role_t)ROLE) == OS_SOD_E_FIXED);
    OS_CHECK_EQ_U32(tb_s[0].ok, 0u);
    OS_CHECK_EQ_U32(os_sod_slot_event(tb_s), 0u); /* both slots are valid by CRC: none damaged */
    patched_slot(0u, 1u, 0u);
    patched_slot(1u, 2u, 0u);
    for (nth = 1u; nth < 120u; nth++) { /* a read error anywhere: never a quiet fall back */
        os_fake_flash_fault(OS_FAKE_OP_READ, nth, OS_FLASH_ECC);
        if (os_sod_init(tb_s, N, (os_sod_role_t)ROLE) == OS_SOD_E_FLASH) {
            flash_errs++;
            OS_CHECK_EQ_U32(tb_s[0].ok, 0u);
        }
        os_fake_flash_fault(OS_FAKE_OP_READ, 0u, OS_FLASH_OK);
    }
    OS_CHECK(flash_errs > 0u);
    OS_CHECK(os_sod_init(tb_s, N, (os_sod_role_t)ROLE) == OS_SOD_OK);
    OS_CHECK_EQ_U32(tb_s[0].gen, 2u);
    OS_CHECK_EQ_U32(os_sod_slot_event(tb_s), 0u);
}
