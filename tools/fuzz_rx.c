/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * fuzz_rx.c: deterministic fuzz driver of the receive entry.
 * Purpose: feed N seeded random patterns to the whole receive path and let the ASan and UBSan
 * build (make fuzz) find any read past a buffer, any undefined arithmetic and any crash.
 * Two targets, half of the patterns each: (A) the receive chain of the SPDO consumer (seam,
 * os_port, os_frame_decode, os_spdo_rx), and (B) one whole stack node of the variant built
 * (os_stack with the block builder: SNMT, SSDO, SPDO, tfl) pushed datagram by datagram.
 * Patterns: pure random bytes; corpus frames (the Python golden frames and every frame of the
 * openSAFETY 1.4 peer) with 1 to 3 flipped bits (HD 4: always rejected); truncated and extended
 * corpus frames; sub frame splices of two corpus frames; random header fields with valid CRCs.
 * Checks: no pattern of the first four kinds is accepted by os_spdo, the stack stays healthy,
 * its output stays within the queue. Usage: fuzz_rx [SEED [COUNT]]  (defaults 1 and 1,000,000).
 * Prints one status line; exit 1 on a violated check.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "errbench.h"
#include "golden_py/golden_iop_gen.h"
#include "golden_py/golden_py_gen.h"
#include "node.h"
#include "os_test.h"

#define DEFAULT_COUNT 1000000u
#define MODES 5u
#define FLIPS_MAX 3u
#define CORPUS_N (GPY_COUNT + GIOP_COUNT)
#define PASS_EVERY 8u
#define OUT_MAX 64u
#define SPLICE_AT 15u
#define NODE_T0 1000u

static const uint8_t *corpus_at(uint32_t k, uint16_t *len)
{
    if (k < GPY_COUNT) {
        *len = gpy_cases[k].len;
        return gpy_cases[k].bytes;
    }
    *len = giop_cases[k - GPY_COUNT].len;
    return giop_cases[k - GPY_COUNT].bytes;
}

/** 1 if a pattern is byte-equal to a corpus frame (a valid frame, not a mutation). */
static uint8_t in_corpus(const uint8_t *dg, uint16_t len)
{
    uint32_t k;

    for (k = 0u; k < CORPUS_N; k++) {
        uint16_t l = 0u;
        const uint8_t *c = corpus_at(k, &l);

        if (l == len && memcmp(c, dg, len) == 0) {
            return 1u;
        }
    }
    return 0u;
}

/** Mode 1: 1 to 3 distinct flipped bits (HD 4: always rejected). Args: dg, len. */
static void flip_few(uint8_t *dg, uint16_t len)
{
    uint16_t bits[FLIPS_MAX];
    uint8_t n = (uint8_t)(1u + fi_below(FLIPS_MAX));
    uint8_t a;
    uint8_t b;

    for (a = 0u; a < n;) { /* distinct bits: a repeated flip would undo itself */
        uint16_t v = (uint16_t)fi_below((uint32_t)len * 8u);

        for (b = 0u; b < a && bits[b] != v; b++) {
        }
        if (b == a) {
            bits[a++] = v;
        }
    }
    fi_flip(dg, bits, n);
}

/** Mode 2: truncated at a random byte, or 1 to 8 random bytes appended. Returns: new length. */
static uint16_t cut_or_extend(uint8_t *dg, uint16_t len)
{
    if ((fi_rand() & 1u) != 0u) {
        return (uint16_t)fi_below(len);
    }
    {
        uint16_t add = (uint16_t)(1u + fi_below(8u));

        while (add-- != 0u && len < OS_HW_DGRAM_MAX) {
            dg[len++] = (uint8_t)fi_rand();
        }
    }
    return len;
}

/** Mode 3: the tail of another corpus frame from byte SPLICE_AT on. Args: dg, len. */
static void splice(uint8_t *dg, uint16_t len)
{
    uint16_t l2 = 0u;
    const uint8_t *d2 = corpus_at(fi_below(CORPUS_N), &l2);
    uint16_t m = l2 < len ? l2 : len;

    if (m > SPLICE_AT) {
        (void)memcpy(&dg[SPLICE_AT], &d2[SPLICE_AT], (size_t)(m - SPLICE_AT));
    }
}

/** Build one pattern of the given mode. Returns: its length; *plain set for modes 0 to 3. */
static uint16_t pattern(uint32_t mode, uint8_t *dg, uint8_t *plain)
{
    uint16_t len = 0u;
    const uint8_t *c = corpus_at(fi_below(CORPUS_N), &len);
    uint16_t j;

    *plain = 1u;
    if (mode == 0u) {
        len = (uint16_t)(OS_FRAME_LEN_MIN + fi_below(OS_HW_DGRAM_MAX - OS_FRAME_LEN_MIN));
        for (j = 0u; j < len; j++) {
            dg[j] = (uint8_t)fi_rand();
        }
        return len;
    }
    (void)memcpy(dg, c, len);
    if (mode == 1u) {
        flip_few(dg, len);
    } else if (mode == 2u) {
        len = cut_or_extend(dg, len);
    } else {
        splice(dg, len);
    }
    while (len != 0u && in_corpus(dg, len) != 0u) {
        dg[0] ^= 1u; /* a copy of a corpus frame is valid, not a mutation: change it */
    }
    return len;
}

/** Valid-CRC frame with random header fields (mode 4): any outcome is fine, none may crash. */
static uint16_t structured(uint8_t *dg)
{
    os_frame_t f;
    uint8_t i;

    (void)memset(&f, 0, sizeof f);
    f.adr = (uint16_t)(fi_rand() & 0x3FFu);
    f.sdn = (fi_rand() & 7u) == 0u ? (uint16_t)(fi_rand() & 0x3FFu) : tb_ctx()->sdn_expect;
    f.tadr = (uint16_t)(fi_rand() & 0x3FFu);
    f.ct = (uint16_t)fi_rand();
    f.id6 = (uint8_t)(fi_rand() & 0x3Fu);
    f.tr = (uint8_t)(fi_rand() & 0x3Fu);
    f.le = (uint8_t)fi_below(OS_FRAME_PAYLOAD_MAX + 1u);
    for (i = 0u; i < f.le; i++) {
        f.db[i] = (uint8_t)fi_rand();
    }
    return eb_build_udid(&f, NULL, dg);
}

/** Target A: the SPDO consumer chain. Returns: patterns of the plain kinds that were accepted. */
static uint32_t run_chain(uint32_t n)
{
    uint32_t bad = 0u;
    uint32_t i;

    eb_boot(0u);
    for (i = 0u; i < n; i++) {
        uint8_t dg[TB_MAX];
        uint8_t plain = 0u;
        uint32_t mode = i % MODES;
        uint16_t len = mode == 4u ? structured(dg) : pattern(mode, dg, &plain);
        eb_snap_t b;
        eb_ev_t ev;

        eb_snap(&b);
        ev = eb_deliver(dg, len);
        if (plain != 0u && ev.rej == OS_REJ_NONE && ev.seen != 0u) {
            bad++;
        }
        if (i % PASS_EVERY == 0u) {
            eb_pc4(); /* a good frame is still accepted: nothing latched up */
        }
    }
    return bad;
}

/** Target B: one stack node of this variant. Returns: failed checks. */
static uint32_t run_node(uint32_t n)
{
    const node_api_t *a = node_api();
    uint8_t ip[4] = {10u, 0u, 0u, a->role == 1u ? NODE_IP_CONTROLLER : NODE_IP_BASE};
    uint32_t now = NODE_T0 / OS_CT_US * OS_CT_US;
    uint32_t bad = 0u;
    uint32_t i;

    (void)a->power_on(0u, now);
    for (i = 0u; i < n; i++) {
        uint8_t dg[TB_MAX];
        uint8_t plain;
        uint32_t mode = i % MODES;
        uint16_t len = mode == 4u ? structured(dg) : pattern(mode, dg, &plain);
        uint8_t out[OUT_MAX];
        uint8_t oip[4];
        uint16_t oport;
        uint16_t olen;

        (void)a->push(ip, NODE_PORT, dg, len);
        now += OS_PASS_US;
        a->pass(now);
        while (a->pop(oip, &oport, out, OUT_MAX, &olen) != 0) {
        }
        if (a->healthy() == 0u) {
            bad++;
            (void)a->reboot(now);
        }
    }
    return bad;
}

int main(int argc, char **argv)
{
    uint32_t seed = argc > 1 ? (uint32_t)strtoul(argv[1], NULL, 0) : 1u;
    uint32_t count = argc > 2 ? (uint32_t)strtoul(argv[2], NULL, 0) : DEFAULT_COUNT;
    uint32_t bad_a;
    uint32_t bad_b;

    fi_seed(seed);
    bad_a = run_chain(count / 2u);
    bad_b = run_node(count - count / 2u);
    (void)printf("fuzz_rx: seed %lu, %lu patterns, chain accepted %lu plain, node unhealthy %lu\n",
                 (unsigned long)seed, (unsigned long)count, (unsigned long)bad_a,
                 (unsigned long)bad_b);
    return (bad_a != 0u || bad_b != 0u || os_stat_get(OS_REJ_INTERNAL) != 0u) ? 1 : 0;
}
