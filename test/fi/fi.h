/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * fi.h: in-process fault injector of the verification layer.
 * Purpose: a filter installed at the seam hook os_hw_fi_filter that changes, drops, duplicates
 * or delays the datagrams between a sender and the receive path, from one scenario text and
 * one seed (the same text and seed drive the out-of-process proxy tools/ost_proxy.py, so a
 * run is repeatable). Actions: pass, drop, dup, delay K ticks, flip bit list, trunc N,
 * extend N, replace HEX. Host build only. Test ids: OST-VER-04, OST-VER-06, OST-ERR-*.
 *
 * Scenario text, one rule per line ('#' starts a comment); the datagram counter starts at 0
 * for the first datagram of the chosen direction:
 *   seed S                  PRNG seed (decimal, default 1)
 *   N drop | pass | dup | delay K | jitter K | trunc L | extend L | flip B [B ...] | replace HEX
 *   every M drop ...        the same for every datagram whose counter is a multiple of M
 * Bit B counts from bit 0 of byte 0 (B = 8 * byte + bit).
 */
#ifndef FI_H
#define FI_H

#include <stdint.h>

#include "os_port_hw.h"

/** Rules a scenario may hold and bits a flip rule may name. */
#define FI_MAX_RULES 64u
#define FI_MAX_BITS 10u
#define FI_MAX_DELAYED 8u
#define FI_REPLACE_MAX OS_HW_DGRAM_MAX

/** Action kinds. */
typedef enum { FI_PASS = 0, FI_DROP, FI_DUP, FI_DELAY, FI_TRUNC, FI_EXTEND, FI_FLIP, FI_REPLACE,
               FI_JITTER }
    fi_kind_t;

/** One action (JITTER: delay by a seeded random 0..arg ticks). */
typedef struct {
    uint8_t kind;                  /* fi_kind_t */
    uint8_t nbits;                 /* FI_FLIP: number of bits */
    uint16_t arg;                  /* DELAY ticks, TRUNC and EXTEND length, REPLACE length */
    uint16_t bits[FI_MAX_BITS];    /* FI_FLIP */
    uint8_t data[FI_REPLACE_MAX];  /* FI_REPLACE */
} fi_action_t;

/** Reset the injector: no rules, no armed action, seed 1, empty log, filter uninstalled. */
void fi_reset(void);
/** Install the filter on one direction (OS_HW_DIR_RX or OS_HW_DIR_TX). Args: dir. */
void fi_install(int dir);
/** Remove the filter from the seam. */
void fi_uninstall(void);
/** Arm one action for the next datagram only (overrides the rules once). Args: a. */
void fi_arm(const fi_action_t *a);
/** Arm a flip of up to FI_MAX_BITS bits. Args: bits array, n count. */
void fi_arm_flips(const uint16_t *bits, uint8_t n);
/** Load a scenario. Args: text NUL-terminated. Returns: 0 ok, else the 1-based bad line. */
int fi_load(const char *text);
/** Seed the PRNG. Args: seed. */
void fi_seed(uint32_t seed);
/** Next 32 random bits (xorshift32, never 0 once seeded). Returns: value. */
uint32_t fi_rand(void);
/** Random value below n. Args: n (> 0). Returns: 0..n-1. */
uint32_t fi_below(uint32_t n);
/** Release delayed datagrams that are due at fake tick t into the receive queue. Args: t. */
void fi_pump(uint32_t t_ticks);
/** Number of datagrams seen so far on the filtered direction. Returns: count. */
uint32_t fi_count(void);
/** Hash of the event log (action, length and bytes of every datagram). Returns: FNV-1a. */
uint32_t fi_log_hash(void);
/** Datagrams still held back by delay actions. Returns: count. */
uint8_t fi_pending(void);
/** Where a duplicated or delayed datagram is delivered from: source address and port. */
void fi_set_source(const uint8_t ip[4], uint16_t port);
/** Apply flips to a buffer without the seam (used by the exhaustive tests). Args: b, bits, n. */
void fi_flip(uint8_t *b, const uint16_t *bits, uint8_t n);

#endif /* FI_H */
