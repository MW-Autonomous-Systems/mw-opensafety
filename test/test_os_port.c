/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * test_os_port.c: unit tests of os_port (tests OST-PORT-01 to 17;
 * OST-PORT-18 needs the board, see README "Waits for the bench").
 */
#include <string.h>

#include "os_port.h"
#include "os_port_hw_fake.h"
#include "os_test.h"

OS_SUITE(os_port);

#define FR_LEN 31u
#define PORT_BASE 9000u
#define PEER_PORT 7000u

/** Build a valid configuration with n peers 198.51.100.(2 + i):(7000 + i). Args: c, n. */
static void make_cfg(os_port_cfg_t *c, uint8_t n)
{
    uint8_t i;
    (void)memset(c, 0, sizeof *c);
    /* Reason (found by UBSan): n may exceed OS_NLINKS to test the refusal; the table of a
     * config has only OS_NLINKS rows: only those are filled, n_peers carries the bad value. */
    for (i = 0u; i < n && i < OS_NLINKS; i++) {
        c->peer[i].ip[0] = 198u;
        c->peer[i].ip[1] = 51u;
        c->peer[i].ip[2] = 100u;
        c->peer[i].ip[3] = (uint8_t)(2u + i);
        c->peer[i].port = (uint16_t)(PEER_PORT + i);
    }
    c->n_peers = n;
    c->local_port = PORT_BASE;
    c->rti_clk_hz = OS_PORT_RTI_CLK_HZ;
    c->tx_stale_ms = OS_PORT_TX_STALE_MS;
    c->jobs_per_pass = OS_PORT_JOBS_PER_PASS;
}

/** Fresh fake and an initialised port with n peers. Args: n. */
static void setup(uint8_t n)
{
    os_port_cfg_t c;
    os_fake_reset();
    make_cfg(&c, n);
    OS_CHECK(os_port_init(&c) == OS_PORT_OK);
}

/** A frame-like buffer filled with tag. Args: b out, tag. */
static void fill(uint8_t *b, uint8_t tag)
{
    (void)memset(b, tag, FR_LEN);
}

/** Inject a datagram from peer i. Args: i, b, len. */
static void inject_from(uint8_t i, const uint8_t *b, uint16_t len)
{
    uint8_t ip[4] = {198u, 51u, 100u, 0u};
    ip[3] = (uint8_t)(2u + i);
    OS_CHECK(os_fake_inject_datagram(ip, (uint16_t)(PEER_PORT + i), b, len) == 0);
}

OS_TEST(OST_PORT_01)
{
    setup(1u);
    os_fake_set_ticks(0xFFFFFFF0u);
    uint32_t a = os_port_time_us();
    os_fake_advance_ticks(32u);
    uint32_t b = os_port_time_us();
    OS_CHECK_EQ_U32(b - a, 3200u);
    os_fake_set_ticks(0xFFFFu);
    OS_CHECK_EQ_U32(os_port_ct(), 0xFFFFu);
    os_fake_advance_ticks(1u);
    OS_CHECK_EQ_U32(os_port_ct(), 0u);
    os_fake_set_ticks(0xFFFFFFFFu);
    OS_CHECK_EQ_U32(os_port_ct(), 0xFFFFu);
    os_fake_advance_ticks(1u);
    OS_CHECK_EQ_U32(os_port_ct(), 0u);
    OS_CHECK_EQ_U32(os_port_time_ticks(), 0u);
}

OS_TEST(OST_PORT_02)
{
    os_port_cfg_t c;
    OS_CHECK_EQ_U32(os_port_rti_prescale(48000000u), 4799u);
    OS_CHECK_EQ_U32(os_port_rti_prescale(80000000u), 7999u);
    OS_CHECK_EQ_U32(os_port_rti_prescale(180000000u), 17999u);
    OS_CHECK_EQ_U32(os_port_rti_prescale(45000001u), OS_PORT_PRESCALE_BAD);
    OS_CHECK_EQ_U32(os_port_rti_prescale(0u), OS_PORT_PRESCALE_BAD);
    setup(1u);
    OS_CHECK_EQ_U32(os_fake_last_rti_clk_hz(), OS_PORT_RTI_CLK_HZ);
    OS_CHECK_EQ_U32(os_fake_last_open_port(), PORT_BASE);
    make_cfg(&c, 1u);
    c.rti_clk_hz = 45000001u;
    OS_CHECK(os_port_init(&c) == OS_PORT_E_CFG);
}

OS_TEST(OST_PORT_03)
{
    uint32_t deadline = 0xFFFFFFFFu - 4u;
    OS_CHECK(!OS_TIME_REACHED(deadline - 1u, deadline));
    OS_CHECK(OS_TIME_REACHED(deadline, deadline));
    OS_CHECK(OS_TIME_REACHED(deadline + 1u, deadline));
    OS_CHECK(OS_TIME_REACHED(deadline + 10u, deadline)); /* across the 2^32 wrap */
    OS_CHECK(!OS_TIME_REACHED(deadline + 0x7FFFFFFFu, deadline + 0x80000000u));
    OS_CHECK(OS_TIME_REACHED(deadline + 0x7FFFFFFFu, deadline));
}

OS_TEST(OST_PORT_04)
{
    uint8_t f[FR_LEN];
    os_port_rx_t r;
    setup(1u);
    fill(f, 0x5Au);
    f[0] = 0x11u;
    OS_CHECK(os_port_rx_take(&r) == 0);
    inject_from(0u, f, FR_LEN);
    os_port_poll(0u);
    OS_CHECK(os_port_rx_take(&r) == 1);
    OS_CHECK_EQ_U32(r.conn, 0u);
    OS_CHECK_EQ_U32(r.len, FR_LEN);
    OS_CHECK_MEM(r.b, f, FR_LEN);
    OS_CHECK(os_port_rx_take(&r) == 0);
    OS_CHECK(os_port_rx_take(NULL) == 0);
    OS_CHECK_EQ_U32(os_port_peer(0u)->rx_ok, 1u);
}

OS_TEST(OST_PORT_05)
{
    uint8_t f[FR_LEN], bad[4] = {10u, 0u, 0u, 9u};
    os_port_rx_t r;
    uint8_t i;
    setup((uint8_t)OS_NLINKS);
    for (i = 0u; i < OS_NLINKS; i++) {
        fill(f, i);
        inject_from(i, f, FR_LEN);
        os_port_poll(0u);
        OS_CHECK(os_port_rx_take(&r) == 1);
        OS_CHECK_EQ_U32(r.conn, i);
        OS_CHECK_EQ_U32(r.b[0], i);
    }
    OS_CHECK(os_fake_inject_datagram(bad, PEER_PORT, f, FR_LEN) == 0);
    bad[0] = 198u;
    bad[1] = 51u;
    bad[2] = 100u;
    bad[3] = 2u; /* right IP, wrong port */
    OS_CHECK(os_fake_inject_datagram(bad, PEER_PORT + 100u, f, FR_LEN) == 0);
    os_port_poll(0u);
    OS_CHECK(os_port_rx_take(&r) == 0);
    OS_CHECK_EQ_U32(os_port_stat(OS_PORT_CTR_RX_DROP), 2u);
    OS_CHECK(os_port_peer((uint8_t)OS_NLINKS) == NULL);
}

OS_TEST(OST_PORT_06)
{
    uint8_t f[OS_PORT_FRAME_MAX];
    os_port_rx_t r;
    setup(1u);
    (void)memset(f, 0x33, sizeof f);
    inject_from(0u, f, OS_PORT_FRAME_MIN - 1u); /* 10: too short */
    os_port_poll(0u);
    OS_CHECK(os_port_rx_take(&r) == 0);
    inject_from(0u, f, OS_PORT_FRAME_MIN);
    os_port_poll(0u);
    OS_CHECK(os_port_rx_take(&r) == 1 && r.len == OS_PORT_FRAME_MIN);
    inject_from(0u, f, OS_PORT_FRAME_MAX);
    os_port_poll(0u);
    OS_CHECK(os_port_rx_take(&r) == 1 && r.len == OS_PORT_FRAME_MAX);
    OS_CHECK(os_fake_inject_skipped() == 0); /* 49: the seam skips and counts it */
    os_port_poll(0u);
    OS_CHECK(os_port_rx_take(&r) == 0);
    OS_CHECK_EQ_U32(os_port_stat(OS_PORT_CTR_RX_DROP), 2u);
    OS_CHECK_EQ_U32(os_port_peer(0u)->drop, 1u);
}

OS_TEST(OST_PORT_07)
{
    uint8_t f[FR_LEN];
    os_port_rx_t r;
    setup(1u);
    fill(f, 1u);
    inject_from(0u, f, 0u); /* zero-length datagram */
    os_port_poll(0u);
    OS_CHECK(os_port_rx_take(&r) == 0);
    OS_CHECK_EQ_U32(os_port_stat(OS_PORT_CTR_RX_DROP), 1u);
    os_port_poll(0u); /* nothing left: returns at once */
    OS_CHECK_EQ_U32(os_port_stat(OS_PORT_CTR_RX_DROP), 1u);
}

OS_TEST(OST_PORT_08)
{
    uint8_t f[FR_LEN];
    os_port_rx_t r;
    uint8_t i;
    setup(1u);
    fill(f, 1u);
    inject_from(0u, f, FR_LEN);
    fill(f, 2u);
    inject_from(0u, f, FR_LEN);
    os_port_poll(0u);
    OS_CHECK(os_port_rx_take(&r) == 1 && r.b[0] == 1u);
    OS_CHECK(os_port_rx_take(&r) == 1 && r.b[0] == 2u);
    /* more datagrams than the queue holds: none lost, the rest stays in the seam */
    for (i = 0u; i < OS_PORT_RXQ_LEN + 2u; i++) {
        fill(f, (uint8_t)(10u + i));
        inject_from(0u, f, FR_LEN);
    }
    os_port_poll(0u);
    os_port_poll(0u); /* queue full: reads nothing */
    for (i = 0u; i < OS_PORT_RXQ_LEN + 2u; i++) {
        if (os_port_rx_take(&r) == 0) {
            os_port_poll(0u);
            OS_CHECK(os_port_rx_take(&r) == 1);
        }
        OS_CHECK_EQ_U32(r.b[0], 10u + i);
    }
    OS_CHECK(os_port_rx_take(&r) == 0);
    OS_CHECK_EQ_U32(os_port_stat(OS_PORT_CTR_RX_DROP), 0u);
}

OS_TEST(OST_PORT_09)
{
    uint8_t f[FR_LEN];
    os_port_rx_t r;
    setup(1u);
    OS_CHECK_EQ_U32(os_port_stat(OS_PORT_CTR_RX_RESYNC), 0u);
    os_fake_set_rx_resync(3u);
    OS_CHECK_EQ_U32(os_port_stat(OS_PORT_CTR_RX_RESYNC), 3u);
    fill(f, 7u);
    inject_from(0u, f, FR_LEN);
    os_port_poll(0u);
    OS_CHECK(os_port_rx_take(&r) == 1);
    OS_CHECK_EQ_U32(os_port_stat(OS_PORT_CTR_COUNT), 0u); /* out of range reads 0 */
}

/** Pop one sent datagram and return its first byte, or -1. */
static int pop_tag(uint8_t ip[4], uint16_t *port)
{
    uint8_t b[OS_PORT_FRAME_MAX];
    uint16_t len;
    if (os_fake_pop_sent(ip, port, b, sizeof b, &len) == 0) {
        return -1;
    }
    return (int)b[0];
}

OS_TEST(OST_PORT_10)
{
    uint8_t f[FR_LEN], ip[4];
    uint16_t port, i;
    setup(1u);
    for (i = 0u; i < OS_PORT_TXQ_LEN; i++) {
        fill(f, (uint8_t)i);
        OS_CHECK(os_port_send(0u, f, FR_LEN, 0u) == 0);
    }
    fill(f, 0xEEu);
    OS_CHECK(os_port_send(0u, f, FR_LEN, 0u) == 1);
    OS_CHECK_EQ_U32(os_port_stat(OS_PORT_CTR_TX_REFUSED), 1u);
    fill(f, 0xA0u);
    OS_CHECK(os_port_send(0u, f, FR_LEN, 1u) == 0); /* evicts the oldest normal frame */
    OS_CHECK_EQ_U32(os_port_stat(OS_PORT_CTR_TX_REFUSED), 2u);
    os_port_poll(os_port_time_us());
    OS_CHECK(pop_tag(ip, &port) == 0xA0); /* urgent leaves first */
    for (i = 1u; i < OS_PORT_TXQ_LEN; i++) { /* then the normal ones in order; tag 0 was evicted */
        os_port_poll(os_port_time_us());
        OS_CHECK(pop_tag(ip, &port) == (int)i);
    }
    os_port_poll(os_port_time_us());
    OS_CHECK(pop_tag(ip, &port) == -1);
    for (i = 0u; i < OS_PORT_TXQ_LEN; i++) { /* a queue of urgent frames refuses another one */
        OS_CHECK(os_port_send(0u, f, FR_LEN, 1u) == 0);
    }
    OS_CHECK(os_port_send(0u, f, FR_LEN, 1u) == 1);
    OS_CHECK_EQ_U32(os_port_stat(OS_PORT_CTR_TX_REFUSED), 3u);
}

OS_TEST(OST_PORT_11)
{
    uint8_t f[FR_LEN], ip[4];
    uint16_t port;
    setup(1u);
    fill(f, 1u);
    OS_CHECK(os_port_send(0u, f, FR_LEN, 0u) == 0);
    os_fake_advance_ticks(OS_PORT_TX_STALE_MS * OS_CT_PER_MS);
    os_port_poll(os_port_time_us());
    OS_CHECK(pop_tag(ip, &port) == -1);
    OS_CHECK_EQ_U32(os_port_stat(OS_PORT_CTR_TX_STALE), 1u);
    OS_CHECK(os_port_send(0u, f, FR_LEN, 0u) == 0);
    os_fake_advance_ticks(OS_PORT_TX_STALE_MS * OS_CT_PER_MS - 1u);
    os_port_poll(os_port_time_us());
    OS_CHECK(pop_tag(ip, &port) == 1);
    /* a seam that refuses keeps the frame until it goes stale */
    OS_CHECK(os_port_send(0u, f, FR_LEN, 0u) == 0);
    os_fake_refuse_tx(1);
    os_port_poll(os_port_time_us());
    OS_CHECK_EQ_U32(os_fake_sent_count(), 0u);
    os_fake_refuse_tx(0);
    os_port_poll(os_port_time_us());
    OS_CHECK_EQ_U32(os_fake_sent_count(), 1u);
    OS_CHECK_EQ_U32(os_port_peer(0u)->tx_ok, 2u);
}

OS_TEST(OST_PORT_12)
{
    uint8_t f[FR_LEN];
    /* Nothing leaves without os_port_send; the static caller check is `make check`. */
    setup(1u);
    os_port_poll(0u);
    OS_CHECK_EQ_U32(os_fake_sent_count(), 0u);
    fill(f, 9u);
    OS_CHECK(os_port_send(0u, f, FR_LEN, 0u) == 0);
    OS_CHECK_EQ_U32(os_fake_sent_count(), 0u); /* queued only, sent by poll */
    os_port_poll(os_port_time_us());
    OS_CHECK_EQ_U32(os_fake_sent_count(), 1u);
}

OS_TEST(OST_PORT_13)
{
    uint8_t f[FR_LEN], ip[4];
    uint16_t port;
    uint8_t i;
    setup((uint8_t)OS_NLINKS);
    for (i = 0u; i < OS_NLINKS; i++) {
        fill(f, i);
        OS_CHECK(os_port_send(i, f, FR_LEN, 0u) == 0);
    }
    for (i = 0u; i < OS_NLINKS; i++) {
        os_port_poll(os_port_time_us());
        OS_CHECK(pop_tag(ip, &port) == (int)i);
        OS_CHECK_EQ_U32(ip[3], 2u + i);
        OS_CHECK_EQ_U32(port, PEER_PORT + i);
    }
    OS_CHECK(os_port_send((uint8_t)OS_NLINKS, f, FR_LEN, 0u) == 1); /* no such link */
    OS_CHECK(os_port_send(0u, NULL, FR_LEN, 0u) == 1);
    OS_CHECK(os_port_send(0u, f, OS_PORT_FRAME_MIN - 1u, 0u) == 1);
    OS_CHECK(os_port_send(0u, f, OS_PORT_FRAME_MAX + 1u, 0u) == 1);
    OS_CHECK_EQ_U32(os_port_stat(OS_PORT_CTR_TX_REFUSED), 4u);
}

static uint32_t wdg_calls;
static void wdg_count(void) { wdg_calls++; }

OS_TEST(OST_PORT_14)
{
    uint8_t w[240], r[240];
    uint16_t i;
    setup(1u);
    wdg_calls = 0u;
    os_port_set_wdg_hook(wdg_count);
    for (i = 0u; i < sizeof w; i++) {
        w[i] = (uint8_t)(i * 7u);
    }
    OS_CHECK(os_port_flash_erase_slot(0u) == OS_FLASH_OK);
    OS_CHECK(os_port_flash_write(0u, w, sizeof w) == OS_FLASH_OK);
    OS_CHECK(os_port_flash_read(0u, r, sizeof r) == OS_FLASH_OK);
    OS_CHECK_MEM(r, w, sizeof w);
    OS_CHECK_EQ_U32(wdg_calls, 4u); /* before and after erase and write; read needs none */
    os_fake_flash_fault(OS_FAKE_OP_READ, 1u, OS_FLASH_ECC);
    OS_CHECK(os_port_flash_read(0u, r, sizeof r) == OS_FLASH_ECC);
    os_fake_flash_fault(OS_FAKE_OP_ERASE, 1u, OS_FLASH_TIMEOUT);
    OS_CHECK(os_port_flash_erase_slot(0u) == OS_FLASH_TIMEOUT);
    OS_CHECK(os_port_flash_erase_slot(2u) == OS_FLASH_NOT_ALLOWED); /* the seam refuses */
    OS_CHECK(os_port_flash_read(0u, NULL, 1u) == OS_FLASH_NOT_ALLOWED);
    OS_CHECK(os_port_flash_write(0u, NULL, 1u) == OS_FLASH_NOT_ALLOWED);
    os_port_flash_allow(0u); /* CONTROL: erase and write are not allowed, read is */
    OS_CHECK(os_port_flash_erase_slot(0u) == OS_FLASH_NOT_ALLOWED);
    OS_CHECK(os_port_flash_write(0u, w, sizeof w) == OS_FLASH_NOT_ALLOWED);
    OS_CHECK(os_port_flash_read(0u, r, sizeof r) == OS_FLASH_OK);
    os_port_flash_allow(1u);
    os_port_set_wdg_hook(NULL); /* no hook installed: no call, no crash */
    OS_CHECK(os_port_flash_erase_slot(1u) == OS_FLASH_OK);
}

OS_TEST(OST_PORT_15)
{
    setup(1u);
    os_fake_set_fw_crc(0x12345678u);
    OS_CHECK_EQ_U32(os_port_fw_crc(), 0x12345678u);
    os_fake_set_fw_crc(0xCAFEF00Du);
    OS_CHECK_EQ_U32(os_port_fw_crc(), 0xCAFEF00Du);
}

OS_TEST(OST_PORT_16)
{
    setup(1u);
    OS_CHECK(os_port_selftest() == 1); /* frozen time base */
    os_fake_set_auto_step(1u);
    OS_CHECK(os_port_selftest() == 0);
    os_fake_set_auto_step(OS_PORT_SELFTEST_TICKS + OS_PORT_SELFTEST_SLACK);
    OS_CHECK(os_port_selftest() == 0); /* edge of the accepted overshoot */
    os_fake_set_auto_step(OS_PORT_SELFTEST_TICKS + OS_PORT_SELFTEST_SLACK + 1u);
    OS_CHECK(os_port_selftest() == 1); /* runs too fast */
    os_fake_set_auto_step(1u);
    os_fake_set_crc_selfcheck(1);
    OS_CHECK(os_port_selftest() == 1); /* CRC engine failed */
}

OS_TEST(OST_PORT_17)
{
    const uint8_t in[2] = {0x1Fu, 0x90u};
    uint8_t out[2];
    OS_CHECK_EQ_U32(os_get_be16(in), 0x1F90u);
    os_put_be16(out, 0x8080u);
    OS_CHECK(out[0] == 0x80u && out[1] == 0x80u);
    os_put_be16(out, 0x1F90u);
    OS_CHECK_MEM(out, in, 2u);
}

OS_TEST(OST_PORT_19)
{
    os_port_cfg_t c;
    uint32_t i;
    uint8_t f[FR_LEN];
    os_port_rx_t rx;
    /* configuration refusals, seam refusals, use before init, counter saturation */
    os_fake_reset();
    OS_CHECK(os_port_init(NULL) == OS_PORT_E_CFG);
    make_cfg(&c, 0u);
    OS_CHECK(os_port_init(&c) == OS_PORT_E_CFG);
    make_cfg(&c, (uint8_t)(OS_NLINKS + 1u));
    OS_CHECK(os_port_init(&c) == OS_PORT_E_CFG);
    make_cfg(&c, 1u);
    c.local_port = 0u;
    OS_CHECK(os_port_init(&c) == OS_PORT_E_CFG);
    make_cfg(&c, 1u);
    c.tx_stale_ms = 0u;
    OS_CHECK(os_port_init(&c) == OS_PORT_E_CFG);
    make_cfg(&c, 1u);
    c.jobs_per_pass = 0u;
    OS_CHECK(os_port_init(&c) == OS_PORT_E_CFG);
    c.jobs_per_pass = OS_PORT_JOBS_MAX + 1u;
    OS_CHECK(os_port_init(&c) == OS_PORT_E_CFG);
    fill(f, 1u);
    OS_CHECK(os_port_send(0u, f, FR_LEN, 0u) == 1); /* not initialised */
    os_port_poll(0u);
    make_cfg(&c, 1u);
    os_fake_refuse_time_init(1);
    OS_CHECK(os_port_init(&c) == OS_PORT_E_TIME);
    os_fake_refuse_time_init(0);
    os_fake_refuse_open(1);
    OS_CHECK(os_port_init(&c) == OS_PORT_E_OPEN);
    os_fake_refuse_open(0);
    OS_CHECK(os_port_init(&c) == OS_PORT_OK);
    OS_CHECK_EQ_U32(os_port_jobs_per_pass(), OS_PORT_JOBS_PER_PASS);
    for (i = 0u; i < 65540u; i++) { /* the 16 bit peer counter saturates */
        inject_from(0u, f, FR_LEN);
        os_port_poll(0u);
        OS_CHECK(os_port_rx_take(&rx) == 1);
    }
    OS_CHECK_EQ_U32(os_port_peer(0u)->rx_ok, 0xFFFFu);
}

OS_TEST(OST_PORT_20)
{
    uint8_t f[FR_LEN], ip[4];
    uint16_t port, i;
    setup(1u);
    /* slot reuse: an older frame can sit in a higher slot than a newer one */
    fill(f, 1u);
    OS_CHECK(os_port_send(0u, f, FR_LEN, 0u) == 0);
    fill(f, 2u);
    OS_CHECK(os_port_send(0u, f, FR_LEN, 0u) == 0);
    os_port_poll(os_port_time_us());
    OS_CHECK(pop_tag(ip, &port) == 1);
    fill(f, 3u);
    OS_CHECK(os_port_send(0u, f, FR_LEN, 0u) == 0); /* takes slot 0, newer than tag 2 */
    os_port_poll(os_port_time_us());
    OS_CHECK(pop_tag(ip, &port) == 2);
    os_port_poll(os_port_time_us());
    OS_CHECK(pop_tag(ip, &port) == 3);
    /* an urgent frame in a higher slot than a normal one still goes first */
    fill(f, 4u);
    OS_CHECK(os_port_send(0u, f, FR_LEN, 0u) == 0);
    fill(f, 5u);
    OS_CHECK(os_port_send(0u, f, FR_LEN, 1u) == 0);
    os_port_poll(os_port_time_us());
    OS_CHECK(pop_tag(ip, &port) == 5);
    os_port_poll(os_port_time_us());
    OS_CHECK(pop_tag(ip, &port) == 4);
    /* full queue with the oldest normal frame in a higher slot: the urgent one evicts it */
    for (i = 0u; i < OS_PORT_TXQ_LEN; i++) {
        fill(f, (uint8_t)(0x10u + i));
        OS_CHECK(os_port_send(0u, f, FR_LEN, 0u) == 0);
    }
    os_port_poll(os_port_time_us()); /* sends 0x10, frees slot 0 */
    OS_CHECK(pop_tag(ip, &port) == 0x10);
    fill(f, 0x20u);
    OS_CHECK(os_port_send(0u, f, FR_LEN, 0u) == 0); /* slot 0, newest */
    fill(f, 0x30u);
    OS_CHECK(os_port_send(0u, f, FR_LEN, 1u) == 0); /* evicts 0x11 in slot 1 */
    os_port_poll(os_port_time_us());
    OS_CHECK(pop_tag(ip, &port) == 0x30);
    os_port_poll(os_port_time_us());
    OS_CHECK(pop_tag(ip, &port) == 0x12);
}
