/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * fi.c: in-process fault injector, see fi.h. Rules come from a scenario text; an armed action
 * overrides them once. Duplicated and delayed datagrams are re-queued into the fake seam with
 * the injector bypassed, so an action never acts twice on one copy.
 */
#include "fi.h"

#include <stddef.h>
#include <string.h>  /* memcpy and memset only (also in the big-endian runtime) */

#include "os_port_hw_fake.h"

#define FNV_OFFSET 2166136261u
#define FNV_PRIME 16777619u
#define SEED_DEFAULT 1u
#define HEX_BASE 16u
#define DEC_BASE 10u
#define IP_LEN 4u

typedef struct {
    uint8_t every;     /* 1: rule applies to every multiple of `at` */
    uint32_t at;
    fi_action_t a;
} rule_t;

typedef struct {
    uint32_t due;
    uint16_t len;
    uint8_t used;
    uint8_t b[OS_HW_DGRAM_MAX];
} held_t;

static rule_t rules[FI_MAX_RULES];
static uint8_t n_rules;
static fi_action_t armed;
static uint8_t armed_set;
static held_t held[FI_MAX_DELAYED];
static uint32_t rng = SEED_DEFAULT;
static uint32_t count;
static uint32_t log_hash = FNV_OFFSET;
static int filter_dir;
static uint8_t src_ip[IP_LEN];
static uint16_t src_port;
static uint32_t byp[FI_MAX_DELAYED]; /* hashes of requeued copies that skip the filter once */
static uint8_t byp_n;
static uint32_t now_ticks;

void fi_seed(uint32_t seed) { rng = seed != 0u ? seed : SEED_DEFAULT; }

uint32_t fi_rand(void)
{
    /* Reason: xorshift32 (13, 17, 5) has period 2^32 - 1 and needs no libc. */
    rng ^= rng << 13;
    rng ^= rng >> 17;
    rng ^= rng << 5;
    return rng;
}

uint32_t fi_below(uint32_t n) { return n == 0u ? 0u : fi_rand() % n; }

void fi_flip(uint8_t *b, const uint16_t *bits, uint8_t n)
{
    uint8_t i;

    for (i = 0u; i < n; i++) {
        b[bits[i] / 8u] ^= (uint8_t)(1u << (bits[i] % 8u));
    }
}

static void log_add(const uint8_t *b, uint16_t len, uint8_t kind)
{
    uint16_t i;

    log_hash = (log_hash ^ kind) * FNV_PRIME;
    log_hash = (log_hash ^ (uint32_t)len) * FNV_PRIME;
    for (i = 0u; i < len; i++) {
        log_hash = (log_hash ^ b[i]) * FNV_PRIME;
    }
}

static void hold(const uint8_t *b, uint16_t len, uint32_t due)
{
    uint8_t i;

    for (i = 0u; i < FI_MAX_DELAYED; i++) {
        if (held[i].used == 0u) {
            held[i].used = 1u;
            held[i].due = due;
            held[i].len = len;
            (void)memcpy(held[i].b, b, len);
            return;
        }
    }
}

/** FNV-1a of a datagram (the key by which a requeued copy is recognised). */
static uint32_t hash_of(const uint8_t *b, uint16_t len)
{
    uint32_t h = FNV_OFFSET;
    uint16_t i;

    for (i = 0u; i < len; i++) {
        h = (h ^ b[i]) * FNV_PRIME;
    }
    return h;
}

/** Take the bypass mark of a datagram. Returns: 1 if it was a requeued copy. */
static uint8_t bypass_take(const uint8_t *b, uint16_t len)
{
    uint32_t h = hash_of(b, len);
    uint8_t i;

    for (i = 0u; i < byp_n; i++) {
        if (byp[i] == h) {
            byp[i] = byp[--byp_n];
            return 1u;
        }
    }
    return 0u;
}

/* Reason: the seam queue carries no flag, so a requeued copy is told apart by its content;
 * an identical genuine datagram may take the mark first, which only skips one action. */
static void requeue(const uint8_t *b, uint16_t len)
{
    if (byp_n < FI_MAX_DELAYED) {
        byp[byp_n++] = hash_of(b, len);
    }
    (void)os_fake_inject_datagram(src_ip, src_port, b, len);
}

/** Apply one action to the buffer. Returns: 1 deliver, 0 drop. */
static int apply(const fi_action_t *a, uint8_t *buf, uint16_t *len)
{
    uint16_t i;

    switch ((fi_kind_t)a->kind) {
    case FI_DROP:
        return 0;
    case FI_DUP:
        requeue(buf, *len);
        return 1;
    case FI_DELAY:
        hold(buf, *len, now_ticks + a->arg);
        return 0;
    case FI_JITTER:
        hold(buf, *len, now_ticks + fi_below((uint32_t)a->arg + 1u));
        return 0;
    case FI_TRUNC:
        *len = a->arg < *len ? a->arg : *len;
        return 1;
    case FI_EXTEND:
        for (i = 0u; i < a->arg && *len < OS_HW_DGRAM_MAX; i++) {
            buf[(*len)++] = (uint8_t)fi_rand();
        }
        return 1;
    case FI_FLIP:
        fi_flip(buf, a->bits, a->nbits);
        return 1;
    case FI_REPLACE:
        (void)memcpy(buf, a->data, a->arg);
        *len = a->arg;
        return 1;
    case FI_PASS:
    default:
        return 1;
    }
}

static const fi_action_t *pick(uint32_t n)
{
    uint8_t i;

    if (armed_set != 0u) {
        armed_set = 0u;
        return &armed;
    }
    for (i = 0u; i < n_rules; i++) {
        if (rules[i].every != 0u ? (rules[i].at != 0u && n % rules[i].at == 0u)
                                 : rules[i].at == n) {
            return &rules[i].a;
        }
    }
    return NULL;
}

static int filter(int dir, uint8_t *buf, uint16_t *len)
{
    const fi_action_t *a;
    int deliver;
    uint32_t n;

    if (dir != filter_dir) {
        return 1;
    }
    if (bypass_take(buf, *len) != 0u) {
        return 1;
    }
    n = count++;
    a = pick(n);
    deliver = a == NULL ? 1 : apply(a, buf, len);
    log_add(buf, *len, (uint8_t)((a == NULL ? FI_PASS : a->kind) + (deliver != 0 ? 0x80u : 0u)));
    return deliver;
}

void fi_reset(void)
{
    (void)memset(rules, 0, sizeof rules);
    (void)memset(held, 0, sizeof held);
    (void)memset(&armed, 0, sizeof armed);
    n_rules = 0u;
    armed_set = 0u;
    rng = SEED_DEFAULT;
    count = 0u;
    log_hash = FNV_OFFSET;
    byp_n = 0u;
    now_ticks = 0u;
    os_hw_fi_filter = NULL;
}

void fi_install(int dir)
{
    filter_dir = dir;
    os_hw_fi_filter = filter;
}

void fi_uninstall(void) { os_hw_fi_filter = NULL; }

void fi_arm(const fi_action_t *a)
{
    armed = *a;
    armed_set = 1u;
}

void fi_arm_flips(const uint16_t *bits, uint8_t n)
{
    fi_action_t a;
    uint8_t i;

    (void)memset(&a, 0, sizeof a);
    a.kind = (uint8_t)FI_FLIP;
    a.nbits = n < FI_MAX_BITS ? n : (uint8_t)FI_MAX_BITS;
    for (i = 0u; i < a.nbits; i++) {
        a.bits[i] = bits[i];
    }
    fi_arm(&a);
}

void fi_set_source(const uint8_t ip[4], uint16_t port)
{
    (void)memcpy(src_ip, ip, IP_LEN);
    src_port = port;
}

void fi_pump(uint32_t t_ticks)
{
    uint8_t i;

    now_ticks = t_ticks;
    for (i = 0u; i < FI_MAX_DELAYED; i++) {
        if (held[i].used != 0u && OS_TIME_REACHED(t_ticks, held[i].due)) {
            held[i].used = 0u;
            requeue(held[i].b, held[i].len);
        }
    }
}

uint32_t fi_count(void) { return count; }
uint32_t fi_log_hash(void) { return log_hash; }

uint8_t fi_pending(void)
{
    uint8_t i;
    uint8_t n = 0u;

    for (i = 0u; i < FI_MAX_DELAYED; i++) {
        n = (uint8_t)(n + held[i].used);
    }
    return n;
}

/* ---- scenario parser ------------------------------------------------------------------- */

static const char *skip_sp(const char *p)
{
    while (*p == ' ' || *p == '\t') {
        p++;
    }
    return p;
}

static const char *num(const char *p, uint32_t *v)
{
    *v = 0u;
    p = skip_sp(p);
    while (*p >= '0' && *p <= '9') {
        *v = *v * DEC_BASE + (uint32_t)(*p - '0');
        p++;
    }
    return p;
}

static int hexval(char c)
{
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'a' && c <= 'f') {
        return c - 'a' + 10;
    }
    return (c >= 'A' && c <= 'F') ? c - 'A' + 10 : -1;
}

static int match(const char **p, const char *word)
{
    const char *q = *p;

    while (*word != '\0') {
        if (*q++ != *word++) {
            return 0;
        }
    }
    *p = q;
    return 1;
}

/** Numeric argument that follows a keyword. Args: p after the keyword. Returns: value. */
static uint16_t arg_of(const char *p)
{
    uint32_t v;

    (void)num(p, &v);
    return (uint16_t)v;
}

/** Parse the bit list of a flip rule. Args: p, a. Returns: 1 if at least one bit. */
static int parse_flip(const char *p, fi_action_t *a)
{
    uint32_t v;

    for (p = skip_sp(p); *p >= '0' && *p <= '9' && a->nbits < FI_MAX_BITS; p = skip_sp(p)) {
        p = num(p, &v);
        a->bits[a->nbits++] = (uint16_t)v;
    }
    return a->nbits != 0u;
}

/** Parse the hex bytes of a replace rule. Args: p, a. Returns: 1 if at least one byte. */
static int parse_replace(const char *p, fi_action_t *a)
{
    for (p = skip_sp(p); hexval(p[0]) >= 0 && hexval(p[1]) >= 0 && a->arg < FI_REPLACE_MAX;
         p = skip_sp(p + 2)) {
        a->data[a->arg++] = (uint8_t)(hexval(p[0]) * (int)HEX_BASE + hexval(p[1]));
    }
    return a->arg != 0u;
}

/** Parse the action words of one rule. Returns: 1 ok. */
static int parse_action(const char *p, fi_action_t *a)
{
    (void)memset(a, 0, sizeof *a);
    p = skip_sp(p);
    if (match(&p, "pass")) {
        a->kind = (uint8_t)FI_PASS;
    } else if (match(&p, "drop")) {
        a->kind = (uint8_t)FI_DROP;
    } else if (match(&p, "dup")) {
        a->kind = (uint8_t)FI_DUP;
    } else if (match(&p, "delay")) {
        a->kind = (uint8_t)FI_DELAY;
        a->arg = arg_of(p);
    } else if (match(&p, "jitter")) {
        a->kind = (uint8_t)FI_JITTER;
        a->arg = arg_of(p);
    } else if (match(&p, "trunc")) {
        a->kind = (uint8_t)FI_TRUNC;
        a->arg = arg_of(p);
    } else if (match(&p, "extend")) {
        a->kind = (uint8_t)FI_EXTEND;
        a->arg = arg_of(p);
    } else if (match(&p, "flip")) {
        a->kind = (uint8_t)FI_FLIP;
        return parse_flip(p, a);
    } else if (match(&p, "replace")) {
        a->kind = (uint8_t)FI_REPLACE;
        return parse_replace(p, a);
    } else {
        return 0;
    }
    return 1;
}

/** Parse one line (no newline). Returns: 1 ok. */
static int parse_line(const char *p)
{
    uint32_t v;
    rule_t *r;

    p = skip_sp(p);
    if (*p == '\0' || *p == '#') {
        return 1;
    }
    if (match(&p, "seed")) {
        (void)num(p, &v);
        fi_seed(v);
        return 1;
    }
    if (n_rules >= FI_MAX_RULES) {
        return 0;
    }
    r = &rules[n_rules];
    r->every = (uint8_t)(match(&p, "every") != 0);
    p = num(p, &v);
    r->at = v;
    if (!parse_action(p, &r->a)) {
        return 0;
    }
    n_rules++;
    return 1;
}

int fi_load(const char *text)
{
    char line[FI_REPLACE_MAX * 3u + 32u];
    int ln = 1;
    size_t k;

    while (*text != '\0') {
        for (k = 0u; *text != '\0' && *text != '\n' && k + 1u < sizeof line; k++, text++) {
            line[k] = *text;
        }
        line[k] = '\0';
        while (*text != '\0' && *text != '\n') {
            text++;
        }
        text += (*text == '\n') ? 1 : 0;
        if (!parse_line(line)) {
            return ln;
        }
        ln++;
    }
    return 0;
}
