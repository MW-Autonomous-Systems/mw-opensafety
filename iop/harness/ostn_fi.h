/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * ostn_fi.h: fault injector of the harness node (ostn_fi.c). Directions and operations are
 * the codes of the `fi` command of ostn_cmd.c.
 */
#ifndef OSTN_FI_H
#define OSTN_FI_H

#include <stdint.h>

#define FI_RX 0u /* equals OS_HW_DIR_RX */
#define FI_TX 1u /* equals OS_HW_DIR_TX */
#define FI_BOTH 2u
#define FI_DROP 0u
#define FI_XOR 1u   /* a = byte offset, b = mask */
#define FI_TRUNC 2u /* a = bytes cut off the end */
#define FI_PAD 3u   /* a = bytes appended, b = their value */
#define FI_DUP 4u   /* deliver the datagram twice, at once */
#define FI_SWAP 5u  /* hold the datagram until the next one has been delivered */
#define FI_DELAY 6u /* hold the datagram a ticks (100 us) */
#define FI_HOLD 7u  /* park the datagram for the test script (command take / put) */
#define FI_ANY_ID 0xFFu /* rule matches every frame ID */
#define FI_FULL_MASK 0x3Fu /* all six bits of the frame ID */

/** What the seam still has to do with a datagram the filter let through (dup, swap, delay). */
typedef struct {
    uint8_t dup, swap, hold;
    uint32_t delay_ticks;
} fi_act_t;
/** Read and clear the action of the last filter call. */
fi_act_t ostn_fi_take_action(void);
/** Remove every rule and the loss. */
void ostn_fi_clear(void);
/**
 * Add a rule. Args: dir, op, a, b, count (0 = forever), id (6 bit frame ID the rule matches or
 * FI_ANY_ID), mask applied to the frame ID before the compare. Returns: 0 ok, 1 no free rule.
 */
int ostn_fi_rule(uint8_t dir, uint8_t op, uint16_t a, uint16_t b, uint32_t count, uint8_t id,
                 uint8_t mask);
/** Random loss. Args: dir, permille 0..1000, seed. */
void ostn_fi_loss(uint8_t dir, uint32_t permille, uint32_t seed);

/**
 * FIFO jitter (never reorders, never early). Args: dir, max_ticks (every datagram waits
 * 0..max_ticks of 100 us), spike_permille share of datagrams that wait up to spike_ticks
 * instead, seed. max_ticks 0 turns it off.
 */
void ostn_fi_jitter(uint8_t dir, uint32_t max_ticks, uint32_t spike_permille,
                    uint32_t spike_ticks, uint32_t seed);

#endif /* OSTN_FI_H */
