/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * udp_seam.c: the UDP part of the hardware seam for the interop harness (os_port_hw.h over real
 * datagram sockets on localhost). Clock, flash and CRC self-check come from the fake seam
 * (port/host/os_port_hw_fake.c, built with its three UDP functions renamed), so the harness
 * runs the same flash and time code as the unit tests and only the wire is real.
 *
 * Implements the transport for OST-IOP-00 to OST-IOP-53 (test tool, host only).
 *
 * Every datagram is logged to the trace file as "<us> TX|RX port=<peer port> <hex>", with the
 * same time base the stack sees (the scripted clock), so a run can be compared byte for byte.
 * The fault injector (ostn_fi.c) may drop, change, duplicate, swap or delay a datagram; the
 * last three need a small hold queue, kept here.
 */
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#include "os_port_hw.h"
#include "os_port_hw_fake.h"
#include "ostn_fi.h"
#include "udp_seam.h"

#define TICK_US 100u       /* one clock tick in microseconds (OS_CT_US) */
#define RTI_PER_TICK 1000u /* fake RTI units per tick (os_port_hw_fake.c) */
#define HOLD_LEN 96u       /* held datagrams per direction (65 frames in flight at 6450 ticks) */
#define SWAP_WAIT 0xFFFFFFFFu /* release marker: wait for the next datagram */
#define LOOPBACK_A 127u
#define LOOPBACK_D 1u

typedef struct {
    uint8_t used;
    uint16_t port, len;
    uint32_t due; /* tick at which it leaves, or SWAP_WAIT */
    uint32_t seq; /* order of parking: datagrams due together leave in this order (FIFO) */
    uint8_t b[OS_HW_DGRAM_MAX];
} held_t;

static int sock = -1;
static FILE *trace;
static uint32_t rx_count, tx_count, rx_skipped;
static held_t hold[2][HOLD_LEN]; /* [OS_HW_DIR_RX], [OS_HW_DIR_TX] */
static uint32_t park_seq;
#define MITM_LEN 16u             /* datagrams a hold rule may park for the script */
static held_t mitm[MITM_LEN];    /* FIFO of parked datagrams, oldest first */
static uint8_t mitm_n;
static uint16_t mitm_port;       /* port of the last parked datagram (where `put` sends) */

void udp_seam_set_trace(FILE *f) { trace = f; }
uint32_t udp_seam_rx_count(void) { return rx_count; }
uint32_t udp_seam_tx_count(void) { return tx_count; }
uint32_t udp_seam_rx_skipped(void) { return rx_skipped; }

/*
 * Reason: the RTI counter is 32 bit and wraps after 2^32 / 10 MHz = 429.5 s; the quotient by
 * RTI_PER_TICK does not wrap on a tick boundary, so a datagram parked just before the wrap
 * stayed "not due" for another 429 s and the link dropped once per run. The raw counter
 * is therefore extended to 64 bit here; every caller must run at least once per wrap.
 */
static uint64_t rti_ext;
static uint32_t rti_prev;

uint32_t udp_seam_now_ticks(void)
{
    uint32_t raw = os_hw_rti_raw();

    rti_ext += (uint32_t)(raw - rti_prev);
    rti_prev = raw;
    return (uint32_t)(rti_ext / RTI_PER_TICK);
}

static uint32_t now_ticks(void) { return udp_seam_now_ticks(); }

/** Write one trace line. Args: dir "TX" or "RX", port of the peer, bytes, length. */
static void log_frame(const char *dir, uint16_t port, const uint8_t *b, uint16_t n)
{
    uint16_t i;

    if (trace == NULL) {
        return;
    }
    (void)fprintf(trace, "%llu %s port=%u ", (unsigned long long)now_ticks() * TICK_US, dir,
                  (unsigned)port);
    for (i = 0u; i < n; i++) {
        (void)fprintf(trace, "%02X", (unsigned)b[i]);
    }
    (void)fprintf(trace, "\n");
    (void)fflush(trace);
}

/** Park a datagram in the hold queue of a direction. Returns: 0 ok, 1 queue full (dropped). */
static int park(uint8_t dir, uint16_t port, const uint8_t *b, uint16_t n, uint32_t due)
{
    uint8_t i;

    for (i = 0u; i < HOLD_LEN; i++) {
        if (hold[dir][i].used == 0u) {
            hold[dir][i].used = 1u;
            hold[dir][i].port = port;
            hold[dir][i].len = n;
            hold[dir][i].due = due;
            hold[dir][i].seq = ++park_seq;
            (void)memcpy(hold[dir][i].b, b, n);
            return 0;
        }
    }
    return 1;
}

/** Take the oldest held datagram that is due. Returns: pointer (valid until the next park). */
static held_t *take_due(uint8_t dir)
{
    uint8_t i;
    held_t *best = NULL;

    /* Reason: the oldest by parking order, not by slot, so a reused slot never overtakes. */
    for (i = 0u; i < HOLD_LEN; i++) {
        held_t *h = &hold[dir][i];

        if (h->used != 0u && h->due != SWAP_WAIT && (int32_t)(now_ticks() - h->due) >= 0 &&
            (best == NULL || (int32_t)(h->seq - best->seq) < 0)) {
            best = h;
        }
    }
    if (best != NULL) {
        best->used = 0u;
    }
    return best;
}

/** A datagram of a direction passed: release the ones that waited for it (swap). */
static void release_swapped(uint8_t dir)
{
    uint8_t i;

    for (i = 0u; i < HOLD_LEN; i++) {
        if (hold[dir][i].used != 0u && hold[dir][i].due == SWAP_WAIT) {
            hold[dir][i].due = now_ticks();
        }
    }
}

int os_hw_udp_open(uint16_t port)
{
    struct sockaddr_in a;
    int fl;

    if (sock >= 0) {
        (void)close(sock);
    }
    sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) {
        return 1;
    }
    (void)memset(&a, 0, sizeof a);
    a.sin_family = AF_INET;
    a.sin_port = htons(port);
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (bind(sock, (struct sockaddr *)&a, sizeof a) != 0) {
        return 1;
    }
    /* Reason: non-blocking receive is the seam contract (os_port_hw.h: every call bounded). */
    fl = fcntl(sock, F_GETFL, 0);
    return (fl < 0 || fcntl(sock, F_SETFL, fl | O_NONBLOCK) < 0) ? 1 : 0;
}

/** Hand a datagram to the stack. Returns: 1 (always delivered). */
static int deliver(uint8_t src_ip[4], uint16_t *src_port, uint8_t *buf, uint16_t *len,
                   uint16_t port, const uint8_t *b, uint16_t n)
{
    src_ip[0] = LOOPBACK_A;
    src_ip[1] = 0u;
    src_ip[2] = 0u;
    src_ip[3] = LOOPBACK_D;
    *src_port = port;
    (void)memcpy(buf, b, n);
    *len = n;
    rx_count++;
    return 1;
}

int os_hw_udp_rx(uint8_t src_ip[4], uint16_t *src_port, uint8_t *buf, uint16_t cap, uint16_t *len)
{
    struct sockaddr_in a;
    socklen_t al = sizeof a;
    uint8_t tmp[OS_HW_DGRAM_MAX + 1u];
    held_t *h = take_due(OS_HW_DIR_RX);
    ssize_t n;
    uint16_t m, port;
    fi_act_t act;

    if (h != NULL) {
        return deliver(src_ip, src_port, buf, len, h->port, h->b, h->len);
    }
    if (sock < 0) {
        return 0;
    }
    n = recvfrom(sock, tmp, sizeof tmp, 0, (struct sockaddr *)&a, &al);
    if (n < 0) {
        return 0;
    }
    m = (uint16_t)n;
    port = ntohs(a.sin_port);
    log_frame("RX", port, tmp, m > OS_HW_DGRAM_MAX ? OS_HW_DGRAM_MAX : m);
    if (m > OS_HW_DGRAM_MAX || m > cap) {
        rx_skipped++;
        return -1;
    }
    if (os_hw_fi_filter != NULL && os_hw_fi_filter(OS_HW_DIR_RX, tmp, &m) == 0) {
        log_frame("DROPRX", port, tmp, m); /* the injector ate it; the trace keeps the record */
        return 0;
    }
    act = ostn_fi_take_action();
    if (act.swap != 0u || act.delay_ticks != 0u) {
        (void)park(OS_HW_DIR_RX, port, tmp, m,
                   act.swap != 0u ? SWAP_WAIT : now_ticks() + act.delay_ticks);
        return 0;
    }
    if (act.dup != 0u) {
        (void)park(OS_HW_DIR_RX, port, tmp, m, now_ticks());
    }
    release_swapped(OS_HW_DIR_RX);
    return deliver(src_ip, src_port, buf, len, port, tmp, m);
}

/** Send one datagram on the socket and log it. */
static void wire_send(uint16_t dst_port, const uint8_t *b, uint16_t n)
{
    struct sockaddr_in a;

    (void)memset(&a, 0, sizeof a);
    a.sin_family = AF_INET;
    a.sin_port = htons(dst_port);
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    log_frame("TX", dst_port, b, n);
    if (sendto(sock, b, n, 0, (struct sockaddr *)&a, sizeof a) >= 0) {
        tx_count++;
    }
}

void udp_seam_flush(void)
{
    held_t *h;

    while ((h = take_due(OS_HW_DIR_TX)) != NULL) {
        wire_send(h->port, h->b, h->len);
    }
}

int os_hw_udp_tx(const uint8_t dst_ip[4], uint16_t dst_port, const uint8_t *buf, uint16_t len)
{
    uint8_t tmp[OS_HW_DGRAM_MAX];
    uint16_t n = len;
    fi_act_t act;

    (void)dst_ip; /* Reason: every peer is on the loopback address; only the port differs */
    if (sock < 0 || len > OS_HW_DGRAM_MAX) {
        return 1;
    }
    (void)memcpy(tmp, buf, len);
    if (os_hw_fi_filter != NULL && os_hw_fi_filter(OS_HW_DIR_TX, tmp, &n) == 0) {
        log_frame("DROPTX", dst_port, tmp, n);
        return 0; /* dropped on the wire: the sender still sees "queued" */
    }
    act = ostn_fi_take_action();
    if (act.hold != 0u) {
        if (mitm_n < MITM_LEN) {
            mitm[mitm_n].port = dst_port;
            mitm[mitm_n].len = n;
            (void)memcpy(mitm[mitm_n].b, tmp, n);
            mitm_n++;
        }
        mitm_port = dst_port;
        return 0;
    }
    if (act.swap != 0u || act.delay_ticks != 0u) {
        (void)park(OS_HW_DIR_TX, dst_port, tmp, n,
                   act.swap != 0u ? SWAP_WAIT : now_ticks() + act.delay_ticks);
        return 0;
    }
    wire_send(dst_port, tmp, n);
    if (act.dup != 0u) {
        wire_send(dst_port, tmp, n);
    }
    release_swapped(OS_HW_DIR_TX);
    udp_seam_flush();
    return 0;
}

uint16_t udp_seam_take(uint8_t *out, uint16_t cap)
{
    uint16_t n = mitm[0].len;
    uint8_t i;

    if (mitm_n == 0u || n > cap) {
        return 0u;
    }
    (void)memcpy(out, mitm[0].b, n);
    for (i = 1u; i < mitm_n; i++) {
        mitm[i - 1u] = mitm[i];
    }
    mitm_n--;
    return n;
}

int udp_seam_put(const uint8_t *b, uint16_t n)
{
    if (sock < 0 || n == 0u || mitm_port == 0u) {
        return 1;
    }
    wire_send(mitm_port, b, n);
    return 0;
}
