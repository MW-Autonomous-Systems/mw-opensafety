/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_port.c: the platform port of the own openSAFETY stack: peer table filter, receive queue,
 * send queue with urgent priority and stale drop, 100 us time base, flash service gate and
 * the big-endian helpers. The datagram, clock and flash work is done by the hardware seam
 * (os_port_hw.h): the same file runs on the host (fake seam) and on the TMS570.
 *
 * No heap, no recursion, every loop bounded by a named constant.
 */
#include "os_port.h"

#define IP_LEN 4u
#define PORT_CTRS 3u /* counters kept here: rx_drop, tx_refused, tx_stale; resync is the seam's */
#define BE_SHIFT 8u
#define BYTE_MASK 0xFFu
#define U16_MAX 0xFFFFu
#define U32_MAX 0xFFFFFFFFu
/* Reason: division is a libgcc call in ARM state (no hardware divide), and no library is
 * linked. x / 10,000 = (x x TICK_RECIP) >> TICK_SHIFT, with TICK_RECIP = ceil(2^40 / 10,000);
 * it is exact for every multiple of 10,000 up to 2^32 (error below 1e-3 of a count), and the
 * caller rejects any other value by multiplying back. */
#define TICK_RECIP 109951163ull
#define TICK_SHIFT 40u

OS_STATIC_ASSERT((OS_PORT_RXQ_LEN & (OS_PORT_RXQ_LEN - 1u)) == 0u, "rx queue length: power of 2");

/** One send queue slot. */
typedef struct {
    uint32_t enq_us; /* time of the os_port_send call (stale test) */
    uint32_t order;  /* enqueue counter: oldest first inside a priority */
    uint8_t used, urgent, conn, len;
    uint8_t b[OS_PORT_FRAME_MAX];
} txslot_t;

static os_port_cfg_t cfg;
static uint8_t inited, flash_ok;
static txslot_t txq[OS_PORT_TXQ_LEN];
static uint32_t tx_order;
static os_port_rx_t rxq[OS_PORT_RXQ_LEN];
static uint8_t rx_head, rx_count;
static uint32_t ctr[PORT_CTRS];
static void (*wdg_hook)(void);

/* Byte helpers: no libc on the target; the pragma keeps GCC from turning the loops into calls
 * of memset or memcpy. */
#pragma GCC push_options
#pragma GCC optimize("no-tree-loop-distribute-patterns")

/** Zero n bytes. Args: p, n. */
static void zero_bytes(void *p, size_t n)
{
    uint8_t *b = (uint8_t *)p;
    size_t i;

    for (i = 0u; i < n; i++) {
        b[i] = 0u;
    }
}

/** Copy n bytes. Args: dst, src, n. */
static void copy_bytes(void *dst, const void *src, size_t n)
{
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    size_t i;

    for (i = 0u; i < n; i++) {
        d[i] = s[i];
    }
}

/** Compare n bytes. Args: a, b, n. Returns: 1 if equal. */
static uint8_t same_bytes(const uint8_t *a, const uint8_t *b, size_t n)
{
    size_t i;

    for (i = 0u; i < n; i++) {
        if (a[i] != b[i]) {
            return 0u;
        }
    }
    return 1u;
}
#pragma GCC pop_options

/** Saturating increment. Args: v counter value, max its largest value. Returns: v + 1 or v. */
static uint32_t sat_inc(uint32_t v, uint32_t max)
{
    return v < max ? v + 1u : v;
}

/** Count one event in a 32 bit port counter. Args: id. */
static void count(os_port_ctr_t id)
{
    ctr[id] = sat_inc(ctr[id], U32_MAX);
}

void os_put_be16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v >> BE_SHIFT);
    p[1] = (uint8_t)(v & BYTE_MASK);
}

uint16_t os_get_be16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << BE_SHIFT) | p[1]);
}

uint32_t os_port_rti_prescale(uint32_t rti_clk_hz)
{
    uint32_t q = (uint32_t)(((uint64_t)rti_clk_hz * TICK_RECIP) >> TICK_SHIFT);

    /* Reason: a clock that is not a multiple of 10 kHz would make the tick drift. */
    if (q == 0u || q * OS_PORT_TICK_HZ != rti_clk_hz) {
        return OS_PORT_PRESCALE_BAD;
    }
    return q - 1u;
}

/** Check a configuration. Args: c. Returns: 1 if usable. */
static uint8_t cfg_valid(const os_port_cfg_t *c)
{
    return (uint8_t)(c != NULL && c->n_peers >= 1u && c->n_peers <= OS_NLINKS &&
                     c->local_port != 0u && c->tx_stale_ms != 0u && c->jobs_per_pass >= 1u &&
                     c->jobs_per_pass <= OS_PORT_JOBS_MAX &&
                     os_port_rti_prescale(c->rti_clk_hz) != OS_PORT_PRESCALE_BAD);
}

int os_port_init(const os_port_cfg_t *c)
{
    inited = 0u;
    if (cfg_valid(c) == 0u) {
        return OS_PORT_E_CFG;
    }
    copy_bytes(&cfg, c, sizeof cfg);
    zero_bytes(txq, sizeof txq);
    zero_bytes(rxq, sizeof rxq);
    zero_bytes(ctr, sizeof ctr);
    rx_head = 0u;
    rx_count = 0u;
    tx_order = 0u;
    flash_ok = 1u; /* BOOT: allowed until the integrator forbids it */
    if (os_hw_time_init(cfg.rti_clk_hz) != 0) {
        return OS_PORT_E_TIME;
    }
    if (os_hw_udp_open(cfg.local_port) != 0) {
        return OS_PORT_E_OPEN;
    }
    inited = 1u;
    return OS_PORT_OK;
}

int os_port_selftest(void)
{
    uint32_t t0 = os_hw_ticks();
    uint32_t dt = 0u;
    uint32_t spin;

    for (spin = 0u; spin < OS_PORT_SELFTEST_SPINS && dt < OS_PORT_SELFTEST_TICKS; spin++) {
        dt = os_hw_ticks() - t0;
    }
    /* Reason: too fast (a wrong prescale) is as wrong as not advancing. */
    if (dt < OS_PORT_SELFTEST_TICKS || dt > OS_PORT_SELFTEST_TICKS + OS_PORT_SELFTEST_SLACK) {
        return 1;
    }
    return os_hw_crc_selfcheck() != 0 ? 1 : 0;
}

/** Find the peer row of a source. Args: ip, port. Returns: row index, or -1 if unknown. */
static int peer_find(const uint8_t ip[IP_LEN], uint16_t port)
{
    uint8_t i;

    for (i = 0u; i < cfg.n_peers; i++) {
        if (cfg.peer[i].port == port && same_bytes(cfg.peer[i].ip, ip, IP_LEN) != 0) {
            return (int)i;
        }
    }
    return -1;
}

/** Read datagrams from the seam into the receive queue. Returns: nothing. */
static void rx_poll(void)
{
    uint8_t n;

    for (n = 0u; n < OS_PORT_RXQ_LEN && rx_count < OS_PORT_RXQ_LEN; n++) {
        os_port_rx_t *slot = &rxq[(uint8_t)((rx_head + rx_count) & (OS_PORT_RXQ_LEN - 1u))];
        uint8_t ip[IP_LEN];
        uint16_t port = 0u, len = 0u;
        int r = os_hw_udp_rx(ip, &port, slot->b, OS_PORT_FRAME_MAX, &len);
        int peer;

        if (r == 0) {
            break;
        }
        peer = (r > 0) ? peer_find(ip, port) : -1;
        if (peer < 0) { /* skipped by the seam, or an unknown source */
            count(OS_PORT_CTR_RX_DROP);
        } else if (len < OS_PORT_FRAME_MIN) { /* the seam caps the upper end at the buffer size */
            cfg.peer[peer].drop = (uint16_t)sat_inc(cfg.peer[peer].drop, U16_MAX);
            count(OS_PORT_CTR_RX_DROP);
        } else {
            slot->conn = (uint8_t)peer;
            slot->len = (uint8_t)len;
            cfg.peer[peer].rx_ok = (uint16_t)sat_inc(cfg.peer[peer].rx_ok, U16_MAX);
            rx_count++;
        }
    }
}

/** Drop slots older than tx_stale_ms. Args: now_us. */
static void tx_sweep(uint32_t now_us)
{
    uint8_t i;
    uint32_t limit = (uint32_t)cfg.tx_stale_ms * OS_US_PER_MS;

    for (i = 0u; i < OS_PORT_TXQ_LEN; i++) {
        if (txq[i].used != 0u && (uint32_t)(now_us - txq[i].enq_us) >= limit) {
            txq[i].used = 0u;
            count(OS_PORT_CTR_TX_STALE);
        }
    }
}

/** Pick the next slot to send: urgent first, then oldest. Returns: index or -1 if empty. */
static int tx_pick(void)
{
    int best = -1;
    uint8_t i;

    for (i = 0u; i < OS_PORT_TXQ_LEN; i++) {
        if (txq[i].used == 0u) {
            continue;
        }
        if (best < 0 || txq[i].urgent > txq[best].urgent ||
            (txq[i].urgent == txq[best].urgent &&
             (int32_t)(txq[i].order - txq[best].order) < 0)) {
            best = (int)i;
        }
    }
    return best;
}

/** Start one datagram from the send queue. */
static void tx_poll(void)
{
    int i = tx_pick();
    const os_port_peer_t *p;

    if (i < 0) {
        return;
    }
    p = &cfg.peer[txq[i].conn];
    /* Reason: a refused datagram stays queued; the stale sweep bounds how long. */
    if (os_hw_udp_tx(p->ip, p->port, txq[i].b, txq[i].len) == 0) {
        cfg.peer[txq[i].conn].tx_ok =
            (uint16_t)sat_inc(cfg.peer[txq[i].conn].tx_ok, U16_MAX);
        txq[i].used = 0u;
    }
}

void os_port_poll(uint32_t now_us)
{
    if (inited == 0u) {
        return;
    }
    rx_poll();
    tx_sweep(now_us);
    tx_poll();
}

int os_port_rx_take(os_port_rx_t *o)
{
    if (o == NULL || rx_count == 0u) {
        return 0;
    }
    copy_bytes(o, &rxq[rx_head], sizeof *o);
    rx_head = (uint8_t)((rx_head + 1u) & (OS_PORT_RXQ_LEN - 1u));
    rx_count--;
    return 1;
}

/** Find a free send slot; an urgent frame may evict the oldest normal one. Returns: index/-1. */
static int tx_slot(uint8_t urgent)
{
    int old = -1;
    uint8_t i;

    for (i = 0u; i < OS_PORT_TXQ_LEN; i++) {
        if (txq[i].used == 0u) {
            return (int)i;
        }
        if (txq[i].urgent == 0u && (old < 0 || (int32_t)(txq[i].order - txq[old].order) < 0)) {
            old = (int)i;
        }
    }
    /* Reason: a STOP must not wait behind or be refused for a periodic frame. */
    if (urgent != 0u && old >= 0) {
        count(OS_PORT_CTR_TX_REFUSED);
    }
    return urgent != 0u ? old : -1;
}

int os_port_send(uint8_t conn, const uint8_t *b, uint8_t len, uint8_t urgent)
{
    int s;

    if (inited == 0u || b == NULL || conn >= cfg.n_peers || len < OS_PORT_FRAME_MIN ||
        len > OS_PORT_FRAME_MAX) {
        count(OS_PORT_CTR_TX_REFUSED);
        return 1;
    }
    s = tx_slot(urgent);
    if (s < 0) {
        count(OS_PORT_CTR_TX_REFUSED);
        return 1;
    }
    copy_bytes(txq[s].b, b, len);
    txq[s].len = len;
    txq[s].conn = conn;
    txq[s].urgent = (uint8_t)(urgent != 0u);
    txq[s].used = 1u;
    txq[s].enq_us = os_port_time_us();
    txq[s].order = tx_order++;
    return 0;
}

uint32_t os_port_time_ticks(void) { return os_hw_ticks(); }

uint32_t os_port_time_us(void) { return os_hw_ticks() * OS_CT_US; }

uint16_t os_port_ct(void) { return (uint16_t)(os_hw_ticks() & U16_MAX); }

uint32_t os_port_fw_crc(void) { return os_hw_fw_crc(); }

uint8_t os_port_jobs_per_pass(void) { return cfg.jobs_per_pass; }

const os_port_peer_t *os_port_peer(uint8_t i)
{
    return i < cfg.n_peers ? &cfg.peer[i] : NULL;
}

uint32_t os_port_stat(uint8_t c)
{
    if (c < PORT_CTRS) {
        return ctr[c];
    }
    return c == OS_PORT_CTR_RX_RESYNC ? os_hw_rx_resync() : 0u;
}

void os_port_flash_allow(uint8_t on) { flash_ok = (uint8_t)(on != 0u); }

void os_port_set_wdg_hook(void (*fn)(void)) { wdg_hook = fn; }

void os_port_wdg_service(void)
{
    if (wdg_hook != NULL) {
        wdg_hook();
    }
}

int os_port_flash_erase_slot(uint8_t slot)
{
    int r;

    if (flash_ok == 0u) {
        return OS_FLASH_NOT_ALLOWED;
    }
    os_port_wdg_service();
    r = os_hw_flash_erase(slot);
    os_port_wdg_service();
    return r;
}

int os_port_flash_write(uint32_t off, const uint8_t *p, uint16_t n)
{
    int r;

    if (flash_ok == 0u || p == NULL) {
        return OS_FLASH_NOT_ALLOWED;
    }
    os_port_wdg_service();
    r = os_hw_flash_program(off, p, n);
    os_port_wdg_service();
    return r;
}

int os_port_flash_read(uint32_t off, uint8_t *p, uint16_t n)
{
    /* Reason: reads never change flash, so os_sod_bg may re-check the slot in any state. */
    if (p == NULL) {
        return OS_FLASH_NOT_ALLOWED;
    }
    return os_hw_flash_read(off, p, n);
}
