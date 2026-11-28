/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_port_hw_fake.c: the fake hardware seam for host tests and the big-endian test run.
 * Implements os_port_hw.h with a controllable clock, datagram queues, a RAM flash image with
 * fault switches and the fault injector hook `os_hw_fi_filter`. Controls: os_port_hw_fake.h.
 * The test layer extends it with injection patterns.
 */
#include "os_port_hw_fake.h"
#include "os_sod.h"

#include <string.h>

#define RTI_UNITS_PER_TICK 1000u /* fake RTI runs at 10 MHz: 1000 units per 100 us tick */
#define IP_LEN 4u

/* The slot stride of os_sod and the fake's slot size must agree (flash slot stride). */
OS_STATIC_ASSERT(OS_FAKE_FLASH_SLOT_BYTES == OS_SOD_SLOT_STRIDE, "fake slot size is the stride");
OS_STATIC_ASSERT(OS_SOD_SLOT_MAX <= OS_FAKE_FLASH_SLOT_BYTES, "a slot must fit the fake slot");

typedef struct {
    uint8_t ip[IP_LEN];
    uint16_t port;
    uint16_t len;
    uint8_t skipped;
    uint8_t b[OS_HW_DGRAM_MAX];
} dgram_t;

typedef struct {
    dgram_t q[OS_FAKE_QUEUE_LEN];
    uint16_t head, count;
} fifo_t;

typedef struct {
    uint32_t countdown; /* 0 = no fault armed */
    int code;
} flash_fault_t;

static uint8_t refuse_open;
static uint32_t ticks, auto_step, rti_raw_val, last_clk, fw_crc, rx_resync;
static uint16_t last_port, cut_after;
static uint8_t rti_follow, refuse_init, refuse_tx, cut_active;
static int crc_self;
static fifo_t rxq, txq;
static uint8_t flash[OS_FAKE_FLASH_BYTES];
static flash_fault_t faults[OS_FAKE_OP_COUNT];
static uint32_t calls[OS_FAKE_OP_COUNT];

int (*os_hw_fi_filter)(int dir, uint8_t *buf, uint16_t *len);

void os_fake_reset(void)
{
    ticks = 0u;
    auto_step = 0u;
    rti_raw_val = 0u;
    rti_follow = 1u;
    last_clk = 0u;
    last_port = 0u;
    fw_crc = 0u;
    rx_resync = 0u;
    refuse_open = 0u;
    crc_self = 0;
    refuse_init = 0u;
    refuse_tx = 0u;
    cut_active = 0u;
    cut_after = 0u;
    (void)memset(&rxq, 0, sizeof rxq);
    (void)memset(&txq, 0, sizeof txq);
    (void)memset(flash, (int)OS_FAKE_FLASH_ERASED, sizeof flash);
    (void)memset(faults, 0, sizeof faults);
    (void)memset(calls, 0, sizeof calls);
    os_hw_fi_filter = NULL;
}

void os_fake_set_ticks(uint32_t t) { ticks = t; }
void os_fake_advance_ticks(uint32_t t) { ticks += t; }
void os_fake_set_auto_step(uint32_t s) { auto_step = s; }
void os_fake_set_rti_raw(uint32_t raw)
{
    rti_raw_val = raw;
    rti_follow = 0u;
}
void os_fake_refuse_time_init(int refuse) { refuse_init = (uint8_t)(refuse != 0); }
uint32_t os_fake_last_rti_clk_hz(void) { return last_clk; }
uint16_t os_fake_last_open_port(void) { return last_port; }

uint32_t os_hw_ticks(void)
{
    uint32_t t = ticks;
    ticks += auto_step;
    return t;
}

uint32_t os_hw_rti_raw(void)
{
    return rti_follow != 0u ? ticks * RTI_UNITS_PER_TICK : rti_raw_val;
}

int os_hw_time_init(uint32_t rti_clk_hz)
{
    last_clk = rti_clk_hz;
    return refuse_init != 0u ? 1 : 0;
}

void os_fake_refuse_open(int refuse) { refuse_open = (uint8_t)(refuse != 0); }

int os_hw_udp_open(uint16_t port)
{
    last_port = port;
    return refuse_open != 0u ? 1 : 0;
}

/** Push one entry into a FIFO. Returns: pointer to the slot, NULL if full. */
static dgram_t *fifo_push(fifo_t *f)
{
    dgram_t *d;
    if (f->count >= OS_FAKE_QUEUE_LEN) {
        return NULL;
    }
    d = &f->q[(f->head + f->count) % OS_FAKE_QUEUE_LEN];
    f->count++;
    (void)memset(d, 0, sizeof *d);
    return d;
}

/** Pop the oldest entry of a FIFO. Returns: pointer valid until the next push, NULL if empty. */
static dgram_t *fifo_pop(fifo_t *f)
{
    dgram_t *d;
    if (f->count == 0u) {
        return NULL;
    }
    d = &f->q[f->head];
    f->head = (uint16_t)((f->head + 1u) % OS_FAKE_QUEUE_LEN);
    f->count--;
    return d;
}

int os_fake_inject_datagram(const uint8_t ip[4], uint16_t port, const uint8_t *buf, uint16_t len)
{
    dgram_t *d;
    if (len > OS_HW_DGRAM_MAX) {
        return 1;
    }
    d = fifo_push(&rxq);
    if (d == NULL) {
        return 1;
    }
    (void)memcpy(d->ip, ip, IP_LEN);
    d->port = port;
    d->len = len;
    (void)memcpy(d->b, buf, len);
    return 0;
}

int os_fake_inject_skipped(void)
{
    dgram_t *d = fifo_push(&rxq);
    if (d == NULL) {
        return 1;
    }
    d->skipped = 1u;
    return 0;
}

int os_hw_udp_rx(uint8_t src_ip[4], uint16_t *src_port, uint8_t *buf, uint16_t cap, uint16_t *len)
{
    const dgram_t *d = fifo_pop(&rxq);
    uint8_t tmp[OS_HW_DGRAM_MAX];
    uint16_t n;
    if (d == NULL) {
        return 0;
    }
    if (d->skipped != 0u || d->len > cap) {
        return -1;
    }
    n = d->len;
    (void)memcpy(tmp, d->b, n);
    if (os_hw_fi_filter != NULL && os_hw_fi_filter(OS_HW_DIR_RX, tmp, &n) == 0) {
        return 0;
    }
    (void)memcpy(src_ip, d->ip, IP_LEN);
    *src_port = d->port;
    (void)memcpy(buf, tmp, n);
    *len = n;
    return 1;
}

int os_hw_udp_tx(const uint8_t dst_ip[4], uint16_t dst_port, const uint8_t *buf, uint16_t len)
{
    uint8_t tmp[OS_HW_DGRAM_MAX];
    uint16_t n = len;
    dgram_t *d;
    if (refuse_tx != 0u || len > OS_HW_DGRAM_MAX) {
        return 1;
    }
    (void)memcpy(tmp, buf, len);
    if (os_hw_fi_filter != NULL && os_hw_fi_filter(OS_HW_DIR_TX, tmp, &n) == 0) {
        return 0; /* dropped on the wire: the sender still sees "queued" */
    }
    d = fifo_push(&txq);
    if (d == NULL) {
        return 1;
    }
    (void)memcpy(d->ip, dst_ip, IP_LEN);
    d->port = dst_port;
    d->len = n;
    (void)memcpy(d->b, tmp, n);
    return 0;
}

int os_fake_pop_sent(uint8_t ip[4], uint16_t *port, uint8_t *buf, uint16_t cap, uint16_t *len)
{
    const dgram_t *d = fifo_pop(&txq);
    if (d == NULL || d->len > cap) {
        return 0;
    }
    (void)memcpy(ip, d->ip, IP_LEN);
    *port = d->port;
    (void)memcpy(buf, d->b, d->len);
    *len = d->len;
    return 1;
}

uint16_t os_fake_sent_count(void) { return txq.count; }
void os_fake_refuse_tx(int refuse) { refuse_tx = (uint8_t)(refuse != 0); }

uint8_t *os_fake_flash_image(void) { return flash; }

void os_fake_flash_fault(os_fake_flash_op_t op, uint32_t nth, int code)
{
    if (op < OS_FAKE_OP_COUNT) {
        faults[op].countdown = nth;
        faults[op].code = code;
    }
}

void os_fake_flash_cut_after(uint16_t n)
{
    cut_after = n;
    cut_active = (uint8_t)(n != 0u);
}

void os_fake_flash_flip_bit(uint32_t off, uint8_t bit)
{
    if (off < OS_FAKE_FLASH_BYTES) {
        flash[off] ^= (uint8_t)(1u << (bit & 7u));
    }
}

uint32_t os_fake_flash_calls(os_fake_flash_op_t op)
{
    return op < OS_FAKE_OP_COUNT ? calls[op] : 0u;
}

/** Count a flash call and test the armed fault. Returns: the fault code, or 0 for none. */
static int flash_enter(os_fake_flash_op_t op)
{
    calls[op]++;
    if (faults[op].countdown != 0u) {
        faults[op].countdown--;
        if (faults[op].countdown == 0u) {
            return faults[op].code;
        }
    }
    return OS_FLASH_OK;
}

int os_hw_flash_read(uint32_t off, uint8_t *p, uint16_t n)
{
    int f = flash_enter(OS_FAKE_OP_READ);
    if (f != OS_FLASH_OK) {
        return f;
    }
    if (off > OS_FAKE_FLASH_BYTES || n > OS_FAKE_FLASH_BYTES - off) {
        return OS_FLASH_NOT_ALLOWED;
    }
    (void)memcpy(p, &flash[off], n);
    return OS_FLASH_OK;
}

int os_hw_flash_erase(uint8_t slot)
{
    int f = flash_enter(OS_FAKE_OP_ERASE);
    if (f != OS_FLASH_OK) {
        return f;
    }
    if (slot > 1u) {
        return OS_FLASH_NOT_ALLOWED;
    }
    (void)memset(&flash[(uint32_t)slot * OS_FAKE_FLASH_SLOT_BYTES], (int)OS_FAKE_FLASH_ERASED,
                 OS_FAKE_FLASH_SLOT_BYTES);
    return OS_FLASH_OK;
}

int os_hw_flash_program(uint32_t off, const uint8_t *p, uint16_t n)
{
    int f = flash_enter(OS_FAKE_OP_PROGRAM);
    uint16_t i;
    if (f != OS_FLASH_OK) {
        return f;
    }
    if (off > OS_FAKE_FLASH_BYTES || n > OS_FAKE_FLASH_BYTES - off) {
        return OS_FLASH_NOT_ALLOWED;
    }
    for (i = 0u; i < n; i++) {
        if (cut_active != 0u && i >= cut_after) {
            return OS_FLASH_TIMEOUT; /* power cut: the rest stays erased */
        }
        /* Reason: real flash programs 1 to 0 only; setting a 0 bit back needs an erase. */
        if ((flash[off + i] & p[i]) != p[i]) {
            return OS_FLASH_NOT_ALLOWED;
        }
        flash[off + i] = p[i];
    }
    return OS_FLASH_OK;
}

int os_hw_flash_verify(uint32_t off, const uint8_t *p, uint16_t n)
{
    int f = flash_enter(OS_FAKE_OP_VERIFY);
    if (f != OS_FLASH_OK) {
        return f;
    }
    if (off > OS_FAKE_FLASH_BYTES || n > OS_FAKE_FLASH_BYTES - off) {
        return OS_FLASH_NOT_ALLOWED;
    }
    return memcmp(&flash[off], p, n) == 0 ? OS_FLASH_OK : OS_FLASH_ECC;
}

uint32_t os_hw_rx_resync(void) { return rx_resync; }
void os_fake_set_rx_resync(uint32_t n) { rx_resync = n; }

uint32_t os_hw_fw_crc(void) { return fw_crc; }
void os_fake_set_fw_crc(uint32_t crc) { fw_crc = crc; }
int os_hw_crc_selfcheck(void) { return crc_self; }
void os_fake_set_crc_selfcheck(int result) { crc_self = result; }
