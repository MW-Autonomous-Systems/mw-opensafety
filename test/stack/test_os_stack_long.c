/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * test_os_stack_long.c: soak test of the whole stack under loss and jitter. One CONTROLLER and one
 * DEVICE, and one CONTROLLER with seven DEVICE, run 10 simulated minutes joined by a lossy, jittery
 * network (seeded): 1 % independent loss per datagram, a small jitter on every datagram and
 * rare spikes up to the 160 ms peak (delay window 3,225 CT). The link
 * must not flap at all: no SN leaves OPERATIONAL, no SPDO Rx data leaves LIVE, the CONTROLLER keeps
 * its STS valid (OST-STK-13, -14). A time sync round that loses its TReq or TRes is retried
 * while the last sync is still in force. The network never reorders (a switch queue is FIFO);
 * a datagram is never delivered before the pass that follows its sending (causal).
 * Test ids OST-STK-13 and OST-STK-14.
 * Companion of test_os_stack.c (same node copies, see test/stack/node.h); it does not share
 * its file-scope helpers so that file stays under the size limit.
 */
#include <stddef.h>

#include "node.h"
#include "os_stack.h"
#include "os_test.h"

OS_SUITE(os_stack_long);

const node_api_t *d_node_api(void);
const node_api_t *a0_node_api(void);
const node_api_t *a1_node_api(void);
const node_api_t *a2_node_api(void);
const node_api_t *a3_node_api(void);
const node_api_t *a4_node_api(void);
const node_api_t *a5_node_api(void);
const node_api_t *a6_node_api(void);

#define PASS_US 500u            /* one 0.5 ms pass */
#define MS_US 1000u
#define BOOT_TIMEOUT_MS 10000u  /* chain, sync and first frames of every node */
#define SETTLE_MS 3000u         /* after the chain: first sync rounds done, then the clock runs */
#define SOAK_MS 600000u         /* 10 simulated minutes */
#define LOSS_PERMILLE 10u       /* 1 % independent loss per datagram */
#define JITTER_US 2000u         /* every datagram: 0 .. 2 ms of queueing delay */
#define SPIKE_PERMILLE 20u      /* 2 % of the datagrams meet a long queue ... */
#define SPIKE_US 160000u        /* ... up to the 160 ms peak of the design */
#define PERMILLE 1000u
#define SEED_ONE 0x5EED0001u
#define SEED_SEVEN 0x5EED0007u
#define HELD_MAX 256u           /* datagrams in flight (7 devices, 160 ms peak) */
#define BUF_MAX 64u
#define XS_A 13u                /* xorshift32 shifts (Marsaglia) */
#define XS_B 17u
#define XS_C 5u
#define MASK_ONE 0x01u
#define MASK_SEVEN 0x7Fu
#define SN_OP 2u                /* os_snmt state OPERATIONAL */
#define SANITY_MIN 100u         /* a soak that lost fewer datagrams did not run the injector */

typedef const node_api_t *(*api_fn)(void);
static const api_fn device_fn[NODE_LINKS] = {a0_node_api, a1_node_api, a2_node_api, a3_node_api,
                                            a4_node_api, a5_node_api, a6_node_api};

/**
 * A datagram in flight: where it goes (NODE_LINKS = the CONTROLLER), when it arrives, its bytes.
 */
typedef struct {
    uint8_t to;
    uint8_t src_ip3;
    uint16_t len;
    uint32_t due_us;
    uint8_t buf[BUF_MAX];
} held_t;

static const node_api_t *D;
static const node_api_t *A[NODE_LINKS];
static uint32_t t_us;
static uint32_t rng;
static uint8_t mask_on;
static held_t held[HELD_MAX]; /* sorted by due time, equal times in sending order */
static uint16_t held_n;
static uint32_t last_due[NODE_LINKS + 1u]; /* per destination: FIFO, never overtaken */
static uint32_t lost, spikes, late_max_us;

/** Seeded xorshift32. Returns: next value (never 0 once seeded non-zero). */
static uint32_t rnd(void)
{
    rng ^= rng << XS_A;
    rng ^= rng >> XS_B;
    rng ^= rng << XS_C;
    return rng;
}

/** Queue one datagram for node `to`, or lose it. Args: to, src_ip3, buf, len. */
static void send_to(uint8_t to, uint8_t src_ip3, const uint8_t *buf, uint16_t len)
{
    held_t h;
    uint16_t i;
    uint32_t delay;

    if (to < NODE_LINKS && (mask_on & (1u << to)) == 0u) {
        return; /* nobody is there: the cable ends in a socket without a node */
    }
    if (rnd() % PERMILLE < LOSS_PERMILLE) {
        lost++;
        return;
    }
    delay = rnd() % JITTER_US;
    if (rnd() % PERMILLE < SPIKE_PERMILLE) {
        delay = rnd() % SPIKE_US;
        spikes++;
    }
    h.to = to;
    h.src_ip3 = src_ip3;
    h.len = len;
    h.due_us = t_us + delay;
    /* Reason: a switch queue is FIFO, so a datagram never overtakes an earlier one to the same
     * destination (reordering is a separate fault of the error tests). */
    if ((int32_t)(last_due[to] - h.due_us) > 0) {
        h.due_us = last_due[to];
    }
    last_due[to] = h.due_us;
    if (delay > late_max_us) {
        late_max_us = delay;
    }
    for (i = 0u; i < len; i++) {
        h.buf[i] = buf[i];
    }
    if (held_n >= HELD_MAX) {
        lost++; /* the queue of the switch is full: tail drop (never reached in a normal run) */
        return;
    }
    for (i = held_n; i > 0u && (int32_t)(held[i - 1u].due_us - h.due_us) > 0; i--) {
        held[i] = held[i - 1u];
    }
    held[i] = h;
    held_n++;
}

/** Hand every datagram a node sent to the network. Args: from, source ip last byte. */
static void ferry(const node_api_t *from, uint8_t src_ip3)
{
    uint8_t ip[4];
    uint16_t port;
    uint16_t len;
    uint8_t buf[BUF_MAX];

    while (from->pop(ip, &port, buf, sizeof buf, &len) != 0) {
        if (ip[3] == NODE_IP_CONTROLLER) {
            send_to(NODE_LINKS, src_ip3, buf, len);
        } else if ((uint8_t)(ip[3] - NODE_IP_BASE) < NODE_LINKS) {
            send_to((uint8_t)(ip[3] - NODE_IP_BASE), src_ip3, buf, len);
        }
    }
}

/** Deliver what is due at t_us. */
static void deliver(void)
{
    static const uint8_t src_base[3] = {10u, 0u, 0u};
    uint16_t i;

    while (held_n != 0u && (int32_t)(t_us - held[0].due_us) >= 0) {
        uint8_t src[4] = {src_base[0], src_base[1], src_base[2], held[0].src_ip3};
        const node_api_t *to = held[0].to == NODE_LINKS ? D : A[held[0].to];

        /* Reason: the fake receive queue holds 16 datagrams, a W5500 socket buffer hundreds; a
         * full queue stops the delivery to that node until the next pass (the datagram waits in
         * the switch, it is not lost). */
        if (to->push(src, NODE_PORT, held[0].buf, held[0].len) != 0) {
            return;
        }
        for (i = 1u; i < held_n; i++) {
            held[i - 1u] = held[i];
        }
        held_n--;
    }
}

/** One 0.5 ms step of the world: deliver, then the CONTROLLER, then each DEVICE. */
static void step(void)
{
    uint8_t k;

    t_us += PASS_US;
    deliver();
    D->pass(t_us);
    ferry(D, NODE_IP_CONTROLLER);
    for (k = 0u; k < NODE_LINKS; k++) {
        if ((mask_on & (1u << k)) != 0u) {
            A[k]->pass(t_us);
            ferry(A[k], (uint8_t)(NODE_IP_BASE + k));
        }
    }
}

/**
 * DEVICE k and its CONTROLLER instance: OPERATIONAL, links up, STS valid. Returns: 1 if all hold.
 */
static uint8_t device_up(uint8_t k)
{
    return (uint8_t)(A[k]->sn_state(0u) == SN_OP && D->sn_state(k) == SN_OP &&
                     A[k]->link_up(0u) != 0u && D->link_up(k) != 0u && D->ret_ok(k) != 0u);
}

/** Every device of mask_on is up. Returns: 1 if so. */
static uint8_t all_up(void)
{
    uint8_t k;

    for (k = 0u; k < NODE_LINKS; k++) {
        if ((mask_on & (1u << k)) != 0u && device_up(k) == 0u) {
            return 0u;
        }
    }
    return 1u;
}

/** Fresh world with the DEVICE of mask powered. Args: mask, seed. Returns: all inits ok. */
static uint8_t world(uint8_t mask, uint32_t seed)
{
    uint8_t k;
    uint8_t ok;

    D = d_node_api();
    t_us = 0u;
    rng = seed;
    mask_on = mask;
    held_n = 0u;
    lost = 0u;
    spikes = 0u;
    late_max_us = 0u;
    for (k = 0u; k <= NODE_LINKS; k++) {
        last_due[k] = 0u;
    }
    ok = (uint8_t)(D->power_on(0u, t_us) == OS_STACK_OK);
    for (k = 0u; k < NODE_LINKS; k++) {
        A[k] = device_fn[k]();
        if ((mask & (1u << k)) != 0u) {
            ok = (uint8_t)(ok != 0u && A[k]->power_on(k, t_us) == OS_STACK_OK);
        }
    }
    return ok;
}

/**
 * Boot, settle, then run SOAK_MS under loss and jitter and count every pass in which a device
 * is not fully up. Args: mask, seed. Returns: the number of such passes (0 = no flap), or
 * 0xFFFFFFFF if the chain did not come up.
 */
static uint32_t soak(uint8_t mask, uint32_t seed)
{
    uint32_t i;
    uint32_t down = 0u;
    uint32_t n;

    if (world(mask, seed) == 0u) {
        return 0xFFFFFFFFu;
    }
    for (i = 0u; i < BOOT_TIMEOUT_MS * MS_US / PASS_US && all_up() == 0u; i++) {
        step();
    }
    if (all_up() == 0u) {
        return 0xFFFFFFFFu;
    }
    for (i = 0u; i < SETTLE_MS * MS_US / PASS_US; i++) {
        step();
    }
    n = SOAK_MS * MS_US / PASS_US;
    for (i = 0u; i < n; i++) {
        step();
        down += (uint32_t)(all_up() == 0u);
    }
    return down;
}

OS_TEST(OST_STK_13)
{
    /*
     * one CONTROLLER and one DEVICE: 10 minutes, 1 % loss, jitter and 160 ms spikes: no flap at all
     */
    OS_CHECK_EQ_U32(soak(MASK_ONE, SEED_ONE), 0u);
    OS_CHECK(lost > SANITY_MIN);
    OS_CHECK(spikes > SANITY_MIN);
    OS_CHECK(late_max_us > SPIKE_US / 2u);
}

OS_TEST(OST_STK_14)
{
    /* one CONTROLLER and seven DEVICE: the same, every device stays up on its own link */
    OS_CHECK_EQ_U32(soak(MASK_SEVEN, SEED_SEVEN), 0u);
    OS_CHECK(lost > SANITY_MIN);
    OS_CHECK(spikes > SANITY_MIN);
}
