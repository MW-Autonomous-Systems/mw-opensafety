/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * test_os_sod_com.c: unit tests of the commissioning write path and of the slot choice at
 * start-up. Test ids: OST-SOD-12 to 15 and OST-SOD-X4.
 */
#include "../src/os_sod_priv.h"
#include "os_port_hw_fake.h"
#include "os_test.h"
#include "tb_sod.h"

OS_SUITE(os_sod_com);

#define ROLE ((uint8_t)(OS_SNMT_WITH_SCM != 0u ? TB_CONTROLLER : TB_DEVICE))
#define N ((uint8_t)OS_SOD_INST)
#define CHUNK 64u

static uint8_t file[TB_SLOT_MAX];

/** Build the file of generation gen with serial s into `file`. Returns: length. */
static uint16_t make_file(uint32_t gen, uint32_t serial)
{
    tb_v[0].serial = serial;
    return tb_slot_build(file, ROLE, N, gen, tb_v);
}

/** Send a file in chunks up to byte `upto`. Returns: first non-OK result or OK. */
static os_sod_res_t send(os_sod_commit_t *c, uint16_t len, uint16_t upto)
{
    uint16_t off;
    for (off = 0u; off < upto; off = (uint16_t)(off + CHUNK)) {
        uint16_t rest = (uint16_t)(upto - off);
        uint16_t n = rest > CHUNK ? CHUNK : rest;
        os_sod_res_t r = os_sod_commit_chunk(c, off, &file[off], n);
        if (r != OS_SOD_OK) {
            return r;
        }
    }
    (void)len;
    return OS_SOD_OK;
}

/** Whole write: begin, chunks, end. Returns: first non-OK result or OK. */
static os_sod_res_t commit(uint16_t len)
{
    os_sod_commit_t c;
    os_sod_res_t r = os_sod_commit_begin(&c, (os_sod_role_t)ROLE, len);
    if (r == OS_SOD_OK) {
        r = send(&c, len, len);
    }
    return r == OS_SOD_OK ? os_sod_commit_end(&c) : r;
}

static uint32_t serial(void)
{
    uint8_t b[4];
    uint8_t n = 4u;
    OS_CHECK(os_sod_read(tb_s, 0u, 0x1018u, 4u, b, &n) == 0u);
    return os_get_u32(b);
}

OS_TEST(OST_SOD_12)
{
    uint16_t len;
    OS_CHECK(tb_boot() == OS_SOD_OK);
    OS_CHECK_EQ_U32(tb_s[0].slot, 0u);
    len = make_file(2u, 0x11112222u);
    OS_CHECK(commit(len) == OS_SOD_OK);
    OS_CHECK(os_sod_init(tb_s, N, (os_sod_role_t)ROLE) == OS_SOD_OK); /* the reset */
    OS_CHECK_EQ_U32(tb_s[0].slot, 1u);
    OS_CHECK_EQ_U32(tb_s[0].gen, 2u);
    OS_CHECK_EQ_U32(serial(), 0x11112222u);
    /* and again: the new idle slot is slot 0 */
    len = make_file(3u, 0x33334444u);
    OS_CHECK(commit(len) == OS_SOD_OK);
    OS_CHECK(os_sod_init(tb_s, N, (os_sod_role_t)ROLE) == OS_SOD_OK);
    OS_CHECK_EQ_U32(tb_s[0].slot, 0u);
    OS_CHECK_EQ_U32(serial(), 0x33334444u);
}

/** Run one refused write; the active slot and the served values must stay. */
static os_sod_res_t refused(uint16_t len)
{
    uint8_t before[TB_SLOT_MAX];
    uint16_t k;
    uint32_t s0 = serial();
    os_sod_res_t r;
    for (k = 0u; k < OS_SOD_SLOT_MAX; k++) {
        before[k] = os_fake_flash_image()[k];
    }
    r = commit(len);
    for (k = 0u; k < OS_SOD_SLOT_MAX; k++) {
        OS_CHECK(before[k] == os_fake_flash_image()[k]);
    }
    OS_CHECK_EQ_U32(serial(), s0); /* the old values stay in force */
    return r;
}

OS_TEST(OST_SOD_13)
{
    uint16_t len;
    os_sod_commit_t c;
    OS_CHECK(tb_boot() == OS_SOD_OK);
    len = make_file(2u, 0xAAAA0001u);
    /* refusals in begin */
    os_sod_commit_lock(1u);
    OS_CHECK(os_sod_commit_begin(&c, (os_sod_role_t)ROLE, len) == OS_SOD_E_STATE);
    os_sod_commit_lock(0u);
    OS_CHECK(os_sod_commit_begin(&c, (os_sod_role_t)(ROLE == TB_DEVICE ? TB_CONTROLLER : TB_DEVICE),
                                 len) == OS_SOD_E_VARIANT);
    OS_CHECK(os_sod_commit_begin(&c, (os_sod_role_t)ROLE, (uint16_t)(len + 1u)) == OS_SOD_E_LEN);
    OS_CHECK(os_sod_commit_begin(&c, (os_sod_role_t)ROLE, 1701u) == OS_SOD_E_LEN);
    /* out of sequence, too long, no begin */
    OS_CHECK(os_sod_commit_begin(&c, (os_sod_role_t)ROLE, len) == OS_SOD_OK);
    OS_CHECK(os_sod_commit_chunk(&c, 10u, file, 4u) == OS_SOD_E_SEQ);
    OS_CHECK(os_sod_commit_chunk(&c, 0u, file, 4u) == OS_SOD_E_STATE); /* closed by the refusal */
    OS_CHECK(os_sod_commit_end(&c) == OS_SOD_E_STATE);
    OS_CHECK(os_sod_commit_begin(&c, (os_sod_role_t)ROLE, len) == OS_SOD_OK);
    OS_CHECK(os_sod_commit_chunk(&c, 0u, file, (uint16_t)(len + 1u)) == OS_SOD_E_LEN);
    OS_CHECK(os_sod_commit_begin(&c, (os_sod_role_t)ROLE, len) == OS_SOD_OK);
    OS_CHECK(os_sod_commit_end(&c) == OS_SOD_E_LEN); /* not all bytes sent */
}

OS_TEST(OST_SOD_13C)
{
    OS_CHECK(tb_boot() == OS_SOD_OK);
    /* the whole-file refusals */
    tb_opts_clear();
    tb_opts.bad_magic = 1u;
    OS_CHECK(refused(make_file(2u, 1u)) == OS_SOD_E_FORMAT);
    tb_opts_clear();
    tb_opts.bad_role = 1u;
    OS_CHECK(refused(make_file(2u, 1u)) == OS_SOD_E_VARIANT);
    tb_opts_clear();
    tb_opts.bad_n = 8u;
    OS_CHECK(refused(make_file(2u, 1u)) == OS_SOD_E_FORMAT);
    tb_opts_clear();
    tb_opts.len_add = 4u;
    OS_CHECK(refused(make_file(2u, 1u)) == OS_SOD_E_FORMAT);
    tb_opts_clear();
    OS_CHECK(refused(make_file(1u, 1u)) == OS_SOD_E_GEN); /* not newer than the active slot */
    tb_opts.bad_slot_crc = 0x40u;
    OS_CHECK(refused(make_file(2u, 1u)) == OS_SOD_E_CRC);
    tb_opts_clear();
    tb_opts.post_img_off = 21;
    tb_opts.post_img_val = 0x55u;
    OS_CHECK(refused(make_file(2u, 1u)) == OS_SOD_E_CRC); /* block CRC wrong, slot CRC right */
    tb_opts_clear();
    tb_opts.img_off = TB_IMG_MAP_RX + 2;
    tb_opts.img_val = 0x66u;
    OS_CHECK(refused(make_file(2u, 1u)) == OS_SOD_E_FIXED);
    tb_opts_clear();
    tb_opts.img_off = TB_IMG_RX + 6; /* m = 0x66 = 102 */
    tb_opts.img_val = 0x66u;
    OS_CHECK(refused(make_file(2u, 1u)) == OS_SOD_E_RANGE);
    tb_opts_clear();
    tb_opts.img_off = TB_IMG_RX + 29; /* TxSPDONo = 0x66 */
    tb_opts.img_val = 0x66u;
    OS_CHECK(refused(make_file(2u, 1u)) == OS_SOD_E_CROSS);
    tb_opts_clear();
}

OS_TEST(OST_SOD_13B)
{
    uint16_t len;
    os_sod_commit_t c;
    uint32_t sent;
    OS_CHECK(tb_boot() == OS_SOD_OK);
    len = make_file(2u, 0xBBBB0001u);
    os_fake_flash_fault(OS_FAKE_OP_PROGRAM, 2u, OS_FLASH_TIMEOUT); /* a write error in chunk 2 */
    OS_CHECK(commit(len) == OS_SOD_E_FLASH);
    OS_CHECK(os_sod_init(tb_s, N, (os_sod_role_t)ROLE) == OS_SOD_OK);
    OS_CHECK_EQ_U32(tb_s[0].gen, 1u);
    os_fake_flash_fault(OS_FAKE_OP_ERASE, 1u, OS_FLASH_TIMEOUT);
    OS_CHECK(os_sod_commit_begin(&c, (os_sod_role_t)ROLE, len) == OS_SOD_E_FLASH);
    os_fake_flash_fault(OS_FAKE_OP_READ, 1u, OS_FLASH_ECC);
    OS_CHECK(os_sod_commit_begin(&c, (os_sod_role_t)ROLE, len) == OS_SOD_E_FLASH);
    /* faults in end: read back, commit word, verify of the commit word */
    OS_CHECK(os_sod_commit_begin(&c, (os_sod_role_t)ROLE, len) == OS_SOD_OK);
    OS_CHECK(send(&c, len, (uint16_t)(len)) == OS_SOD_OK);
    os_fake_flash_fault(OS_FAKE_OP_READ, 1u, OS_FLASH_ECC);
    OS_CHECK(os_sod_commit_end(&c) == OS_SOD_E_FLASH);
    OS_CHECK(os_sod_commit_begin(&c, (os_sod_role_t)ROLE, len) == OS_SOD_OK);
    OS_CHECK(send(&c, len, len) == OS_SOD_OK);
    sent = os_fake_flash_calls(OS_FAKE_OP_PROGRAM);
    os_fake_flash_fault(OS_FAKE_OP_PROGRAM, 1u, OS_FLASH_TIMEOUT); /* the commit word itself */
    OS_CHECK(os_sod_commit_end(&c) == OS_SOD_E_FLASH);
    OS_CHECK(os_fake_flash_calls(OS_FAKE_OP_PROGRAM) > sent);
    OS_CHECK(os_sod_commit_begin(&c, (os_sod_role_t)ROLE, len) == OS_SOD_OK);
    OS_CHECK(send(&c, len, len) == OS_SOD_OK);
    os_fake_flash_fault(OS_FAKE_OP_VERIFY, 1u, OS_FLASH_ECC);
    OS_CHECK(os_sod_commit_end(&c) == OS_SOD_E_FLASH);
    /* a bit that flipped while writing is found by the read back */
    OS_CHECK(os_sod_commit_begin(&c, (os_sod_role_t)ROLE, len) == OS_SOD_OK);
    OS_CHECK(send(&c, len, len) == OS_SOD_OK);
    os_fake_flash_flip_bit(os_sod_slot_off(c.slot) + 30u, 2u);
    OS_CHECK(os_sod_commit_end(&c) == OS_SOD_E_FLASH);
    /* abort without a begin must not erase: slot 0 is the active one */
    os_sod_zero(&c, (uint16_t)sizeof c);
    sent = os_fake_flash_calls(OS_FAKE_OP_ERASE);
    os_sod_commit_abort(&c);
    OS_CHECK_EQ_U32(os_fake_flash_calls(OS_FAKE_OP_ERASE), sent);
    OS_CHECK(os_sod_commit_begin(&c, (os_sod_role_t)ROLE, len) == OS_SOD_OK);
    os_sod_commit_abort(&c);
    OS_CHECK_EQ_U32(os_fake_flash_calls(OS_FAKE_OP_ERASE), sent + 2u); /* begin and abort erase */
}

OS_TEST(OST_SOD_14)
{
    os_sod_commit_t c;
    uint16_t len;
    uint16_t upto;
    uint8_t *f;
    uint8_t first = 0u;
    OS_CHECK(tb_boot() == OS_SOD_OK);
    len = make_file(2u, 0xCCCC0002u);
    while (file[len - 4u + first] == 0xFFu) { /* program one byte that is not erased */
        first++;
    }
    /* a power cut after each chunk, before the commit word: the old slot stays active */
    for (upto = 0u; upto < len; upto = (uint16_t)(upto + CHUNK)) {
        OS_CHECK(os_sod_commit_begin(&c, (os_sod_role_t)ROLE, len) == OS_SOD_OK);
        OS_CHECK(send(&c, len, upto) == OS_SOD_OK);
        OS_CHECK(os_sod_init(tb_s, N, (os_sod_role_t)ROLE) == OS_SOD_OK); /* power returns */
        OS_CHECK_EQ_U32(tb_s[0].slot, 0u);
        OS_CHECK_EQ_U32(tb_s[0].gen, 1u);
    }
    /* all but the commit word in flash: still the old slot */
    OS_CHECK(os_sod_commit_begin(&c, (os_sod_role_t)ROLE, len) == OS_SOD_OK);
    OS_CHECK(send(&c, len, (uint16_t)(len - 4u)) == OS_SOD_OK);
    OS_CHECK(os_sod_init(tb_s, N, (os_sod_role_t)ROLE) == OS_SOD_OK);
    OS_CHECK_EQ_U32(tb_s[0].gen, 1u);
    /* a cut inside the commit word: neither erased nor right. the damaged newer slot is
     * ignored as an interrupted write, counted, and the old block stays in force. */
    f = os_fake_flash_image();
    f[os_sod_slot_off(1u) + len - 4u + first] = file[len - 4u + first];
    OS_CHECK(os_sod_init(tb_s, N, (os_sod_role_t)ROLE) == OS_SOD_OK);
    OS_CHECK_EQ_U32(tb_s[0].ok, 1u);
    OS_CHECK_EQ_U32(tb_s[0].slot, 0u);
    OS_CHECK_EQ_U32(tb_s[0].gen, 1u);
    OS_CHECK_EQ_U32(os_sod_slot_event(tb_s), 1u);
    /* after the commit word: the new slot */
    for (upto = 0u; upto < 4u; upto++) {
        f[os_sod_slot_off(1u) + len - 4u + upto] = file[len - 4u + upto];
    }
    OS_CHECK(os_sod_init(tb_s, N, (os_sod_role_t)ROLE) == OS_SOD_OK);
    OS_CHECK_EQ_U32(tb_s[0].slot, 1u);
    OS_CHECK_EQ_U32(tb_s[0].gen, 2u);
}

OS_TEST(OST_SOD_15)
{
    uint8_t b[4];
    uint8_t n = 4u;
    os_snmt_params_t p;
    uint16_t len;
    os_fake_reset();
    OS_CHECK(os_sod_init(tb_s, N, (os_sod_role_t)ROLE) == OS_SOD_E_FORMAT); /* both slots empty */
    OS_CHECK_EQ_U32(tb_s[0].ok, 0u);
    OS_CHECK_EQ_U32(tb_s[0].slot, OS_SOD_SLOT_NONE);
    os_sod_snmt_params(tb_s, 0u, &p);
    OS_CHECK_EQ_U32(p.param_ok, 0u);
    OS_CHECK(os_sod_read(tb_s, 0u, 0x1200u, 1u, b, &n) == 0x08000022ul);
    /* the newest slot damaged. it is ignored and counted, the older valid slot is active, and
     * the next commissioning write goes to the damaged slot. With no valid slot at all the
     * node still fails safe (the empty-device case above and OST_SOD_08). */
    OS_CHECK(tb_boot() == OS_SOD_OK);
    len = make_file(2u, 0xDDDD0002u);
    tb_flash_slot(1u, file, len);
    OS_CHECK(os_sod_init(tb_s, N, (os_sod_role_t)ROLE) == OS_SOD_OK);
    OS_CHECK_EQ_U32(tb_s[0].slot, 1u);
    os_fake_flash_flip_bit(os_sod_slot_off(1u) + 20u, 1u);
    OS_CHECK(os_sod_init(tb_s, N, (os_sod_role_t)ROLE) == OS_SOD_OK);
    OS_CHECK_EQ_U32(tb_s[0].ok, 1u);
    OS_CHECK_EQ_U32(tb_s[0].slot, 0u);
    OS_CHECK_EQ_U32(os_sod_slot_event(tb_s), 1u);
    OS_CHECK(os_sod_read(tb_s, 0u, 0x1200u, 1u, b, &n) == 0u);
    os_fake_flash_flip_bit(os_sod_slot_off(0u) + 20u, 1u); /* the older slot damaged as well */
    OS_CHECK(os_sod_init(tb_s, N, (os_sod_role_t)ROLE) == OS_SOD_E_CRC);
    OS_CHECK_EQ_U32(tb_s[0].ok, 0u);
    OS_CHECK_EQ_U32(tb_s[0].slot, OS_SOD_SLOT_NONE);
    OS_CHECK(os_sod_read(tb_s, 0u, 0x1200u, 1u, b, &n) == 0x08000022ul);
}

OS_TEST(OST_SOD_X4)
{
    uint16_t len;
    uint8_t other = (uint8_t)(OS_SOD_INST == 1u ? 2u : 3u); /* a slot of another count */
    OS_CHECK(tb_boot() == OS_SOD_OK);
    OS_CHECK(os_sod_init(tb_s, 0u, (os_sod_role_t)ROLE) == OS_SOD_E_VARIANT);
    OS_CHECK(os_sod_init(tb_s, (uint8_t)(OS_SOD_INST + 1u), (os_sod_role_t)ROLE) ==
             OS_SOD_E_VARIANT);
    OS_CHECK(os_sod_init(tb_s, N, (os_sod_role_t)(ROLE == TB_DEVICE ? TB_CONTROLLER : TB_DEVICE)) ==
             OS_SOD_E_VARIANT);
    os_fake_flash_fault(OS_FAKE_OP_READ, 1u, OS_FLASH_ECC);
    OS_CHECK(os_sod_init(tb_s, N, (os_sod_role_t)ROLE) == OS_SOD_E_FLASH);
    /* slot of another instance count than the board has */
    len = tb_slot_build(tb_buf, ROLE, other, 1u, tb_v);
    tb_flash_slot(0u, tb_buf, len);
    OS_CHECK(os_sod_init(tb_s, N, (os_sod_role_t)ROLE) == OS_SOD_E_FORMAT);
}

OS_TEST(OST_SOD_X4B)
{
    os_sod_scan_t sc;
    uint8_t slot = 9u;
    uint32_t reads;
    uint32_t k;
    /* generation choice: the higher one wins, equal goes to slot 0 */
    OS_CHECK(tb_boot() == OS_SOD_OK);
    sc.committed[0] = 1u;
    sc.committed[1] = 1u;
    sc.gen[0] = 5u;
    sc.gen[1] = 6u;
    OS_CHECK(os_sod_newest(&sc, &slot) == 1u && slot == 1u);
    sc.gen[0] = 7u;
    OS_CHECK(os_sod_newest(&sc, &slot) == 1u && slot == 0u);
    sc.gen[0] = 6u;
    OS_CHECK(os_sod_newest(&sc, &slot) == 1u && slot == 0u);
    sc.committed[0] = 0u;
    OS_CHECK(os_sod_newest(&sc, &slot) == 1u && slot == 1u);
    sc.committed[1] = 0u;
    OS_CHECK(os_sod_newest(&sc, &slot) == 0u);
    /* a header that is not sane or a commit word still erased is not a committed slot */
    OS_CHECK(os_sod_scan(&sc) == OS_SOD_OK);
    OS_CHECK(sc.committed[0] == 1u && sc.valid[0] == 1u && sc.committed[1] == 0u);
    os_fake_flash_flip_bit(os_sod_slot_off(0u) + 13u, 0u); /* length +256: commit word erased */
    OS_CHECK(os_sod_scan(&sc) == OS_SOD_OK && sc.committed[0] == 0u);
    /* a read error at any point of the scan is an error, never a silent choice */
    OS_CHECK(tb_boot() == OS_SOD_OK);
    reads = os_fake_flash_calls(OS_FAKE_OP_READ);
    OS_CHECK(os_sod_scan(&sc) == OS_SOD_OK);
    reads = os_fake_flash_calls(OS_FAKE_OP_READ) - reads;
    for (k = 1u; k <= reads; k++) {
        OS_CHECK(tb_boot() == OS_SOD_OK);
        os_fake_flash_fault(OS_FAKE_OP_READ, k, OS_FLASH_ECC);
        OS_CHECK(os_sod_scan(&sc) == OS_SOD_E_FLASH);
    }
}
