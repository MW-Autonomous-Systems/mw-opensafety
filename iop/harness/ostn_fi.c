/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * ostn_fi.c: fault injector rules of the harness node `ostn` (hook os_hw_fi_filter of the seam).
 * A rule changes or drops the next `count` datagrams of one direction (optionally only one
 * frame ID): drop, xor a byte, cut bytes off the end, append bytes, duplicate, swap with the
 * next one, delay (these three are carried out by the seam), or random loss with a seeded
 * generator (so a run is repeatable). Used by OST-IOP-09 to -11, -51 and -52 (hold: the man in
 * the middle of -52).
 */
#include <stdlib.h>
#include <string.h>

#include "os_port_hw.h"
#include "ostn_fi.h"
#include "udp_seam.h"

#define FI_RULES 4u
#define FI_FOREVER 0xFFFFFFFFu
#define PERMILLE 1000u
#define LCG_MUL 1103515245u /* classic 31 bit LCG, enough for a repeatable loss pattern */
#define LCG_ADD 12345u
#define LCG_SHIFT 16u
#define FI_DIRS 2u            /* OS_HW_DIR_RX, OS_HW_DIR_TX */

typedef struct {
    uint8_t used, dir, op, id, mask;
    uint16_t a, b;
    uint32_t count;
} rule_t;

static rule_t rules[FI_RULES];
static uint32_t seed, loss_permille;
static uint8_t loss_dir;
/* Jitter (FI_JITTER): every datagram of the direction waits 0..jit_max ticks, a spike_permille
 * share waits up to spike_max ticks; the queue is FIFO (jit_last = latest release tick). */
static uint8_t jit_dir;
static uint32_t jit_max, spike_permille, spike_max, jit_last[FI_DIRS];
static fi_act_t act;

#define ID_SHIFT 2u /* frame ID is the upper 6 bits of byte 1 */
#define ID_BYTE 1u

static uint32_t rnd(void)
{
    seed = seed * LCG_MUL + LCG_ADD;
    return (seed >> LCG_SHIFT) & 0x7FFFu;
}

/** Returns 1 if the frame ID of the datagram is the one the rule wants (or it wants any). */
static int id_matches(const rule_t *r, const uint8_t *buf, uint16_t len)
{
    if (r->id == FI_ANY_ID) {
        return 1;
    }
    return len > ID_BYTE && ((buf[ID_BYTE] >> ID_SHIFT) & r->mask) == r->id;
}

/**
 * Jitter delay of one datagram. Reason: a switch queue never reorders and never delivers a
 * datagram before the one sent earlier, so the release tick is the later of the random delay
 * and the release tick of the datagram ahead (a causal, FIFO model of network jitter; the
 * hand-over skew of the lockstep rig is not jitter and must stay below one pass).
 * Args: dir. Returns: ticks to hold the datagram (0 = deliver now).
 */
static uint32_t jitter_delay(int dir)
{
    uint32_t now = udp_seam_now_ticks();
    uint32_t d = rnd() % (jit_max + 1u);

    if (spike_permille != 0u && rnd() % PERMILLE < spike_permille) {
        d = rnd() % (spike_max + 1u);
    }
    if ((int32_t)(jit_last[dir] - (now + d)) > 0) {
        d = jit_last[dir] - now;
    }
    jit_last[dir] = now + d;
    return d;
}

/** Apply the rules to one datagram. Returns: 1 deliver, 0 drop. */
static int filter(int dir, uint8_t *buf, uint16_t *len)
{
    uint8_t i;

    if (loss_permille != 0u && (loss_dir == (uint8_t)dir || loss_dir == FI_BOTH) &&
        rnd() % PERMILLE < loss_permille) {
        return 0;
    }
    if (jit_max != 0u && (jit_dir == (uint8_t)dir || jit_dir == FI_BOTH)) {
        act.delay_ticks = jitter_delay(dir);
    }
    for (i = 0u; i < FI_RULES; i++) {
        rule_t *r = &rules[i];

        if (r->used == 0u || (r->dir != (uint8_t)dir && r->dir != FI_BOTH) || r->count == 0u ||
            !id_matches(r, buf, *len)) {
            continue;
        }
        if (r->count != FI_FOREVER) {
            r->count--;
        }
        if (r->op == FI_DROP) {
            return 0;
        } else if (r->op == FI_XOR && r->a < *len) {
            buf[r->a] ^= (uint8_t)r->b;
        } else if (r->op == FI_TRUNC && r->a < *len) {
            *len = (uint16_t)(*len - r->a);
        } else if (r->op == FI_PAD && *len + r->a <= OS_HW_DGRAM_MAX) {
            (void)memset(&buf[*len], (int)r->b, r->a);
            *len = (uint16_t)(*len + r->a);
        } else if (r->op == FI_DUP) {
            act.dup = 1u;
        } else if (r->op == FI_SWAP) {
            act.swap = 1u;
        } else if (r->op == FI_DELAY) {
            act.delay_ticks = r->a;
        } else if (r->op == FI_HOLD) {
            act.hold = 1u;
        }
    }
    return 1;
}

void ostn_fi_clear(void)
{
    (void)memset(rules, 0, sizeof rules);
    loss_permille = 0u;
    jit_max = 0u;
    (void)memset(jit_last, 0, sizeof jit_last);
    (void)memset(&act, 0, sizeof act);
    os_hw_fi_filter = NULL;
}

fi_act_t ostn_fi_take_action(void)
{
    fi_act_t r = act;

    (void)memset(&act, 0, sizeof act);
    return r;
}

int ostn_fi_rule(uint8_t dir, uint8_t op, uint16_t a, uint16_t b, uint32_t count, uint8_t id,
                 uint8_t mask)
{
    uint8_t i;

    for (i = 0u; i < FI_RULES; i++) {
        if (rules[i].used == 0u || rules[i].count == 0u) { /* a spent rule frees its slot */
            rules[i] = (rule_t){1u, dir, op, id, mask, a, b, count == 0u ? FI_FOREVER : count};
            os_hw_fi_filter = filter;
            return 0;
        }
    }
    return 1;
}

void ostn_fi_loss(uint8_t dir, uint32_t permille, uint32_t s)
{
    loss_dir = dir;
    loss_permille = permille;
    seed = s;
    os_hw_fi_filter = filter;
}

void ostn_fi_jitter(uint8_t dir, uint32_t max_ticks, uint32_t spike_pm, uint32_t spike_ticks,
                    uint32_t s)
{
    jit_dir = dir;
    jit_max = max_ticks;
    spike_permille = spike_pm;
    spike_max = spike_ticks;
    seed = s;
    (void)memset(jit_last, 0, sizeof jit_last);
    os_hw_fi_filter = filter;
}
