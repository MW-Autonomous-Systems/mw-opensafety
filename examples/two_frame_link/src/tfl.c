/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * tfl.c: the two-frame safety link example: CMD and STS meaning, link state, enable and stop logic.
 * DEVICE: receives CMD (enable, stop flags), sends STS (state, fault, echo). CONTROLLER: sends CMD
 * per
 * device, receives STS. It pulls records through the tfl_io_t table, reports and never acts:
 * the application's state machine decides. A flag only adds a stop; a stale or zero record never
 * enables.
 * All calls run in the cooperative executive; nothing waits or allocates.
 */
#include "tfl_priv.h"

tfl_link_t tfl_i_lk[TFL_LINKS];
tfl_io_t tfl_i_io;
uint8_t tfl_i_nl;
uint32_t tfl_i_tick_us;
uint16_t tfl_i_device[TFL_LINKS];
uint32_t tfl_i_install[TFL_LINKS];
#if OS_SNMT_WITH_SCM
tfl_ret_t tfl_i_ret[TFL_LINKS];
#endif
static uint8_t bound;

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
#pragma GCC pop_options

OS_STATIC_ASSERT(TFL_LINKS <= STAGGER_MAX, "stagger table covers every link count");
OS_STATIC_ASSERT(OS_US_PER_MS == 1000u, "MS_RECIP is for 1000");

/* ---- default table: the real calls ------------------------------------------------------- */
typedef struct {
    os_sod_t *sod;
    os_spdo_t *spdo;
} glue_t;
static glue_t glue;

static void g_ident(void *c, uint8_t i, os_sod_ident_t *o)
{
    os_sod_ident_get(((glue_t *)c)->sod, i, o);
}

static os_rx_data_t g_state(void *c, uint8_t i, os_safe_cause_t *why)
{
    return os_spdo_rx_state(&((glue_t *)c)->spdo[i], 0u, why);
}

static const uint8_t *g_peek(void *c, uint8_t i)
{
    return os_spdo_rx_peek(&((glue_t *)c)->spdo[i], 0u);
}

static void g_cmd_get(void *c, uint8_t i, os_cmd_t *o)
{
    os_sod_cmd_get(((glue_t *)c)->sod, i, 0u, o);
}

static void g_cmd_set(void *c, uint8_t i, const os_cmd_t *v)
{
    os_sod_cmd_set(((glue_t *)c)->sod, i, 0u, v);
}

static void g_sts_get(void *c, uint8_t i, os_sts_t *o)
{
    os_sod_sts_get(((glue_t *)c)->sod, i, 0u, o);
}

static void g_sts_set(void *c, uint8_t i, const os_sts_t *v)
{
    os_sod_sts_set(((glue_t *)c)->sod, i, 0u, v);
}

static void g_tx_put(void *c, uint8_t i)
{
    glue_t *g = (glue_t *)c;
    uint8_t pl[OS_SPDO_PAYLOAD_STS];

    /* Reason: os_spdo takes the app bytes only; the packed sequence and reserved bytes that
     * follow them in the payload are written by os_spdo itself. */
    zero_bytes(pl, sizeof pl);
    (void)os_sod_pack(g->sod, i, 0u, pl);
    os_spdo_tx_put(&g->spdo[i], 0u, pl);
}

static uint8_t g_tx_seq(void *c, uint8_t i) { return ((glue_t *)c)->spdo[i].tx[0].seq; }

static uint8_t g_scm_op(void *c, uint8_t i)
{
    (void)c;
#if OS_SNMT_WITH_SCM
    return (uint8_t)(os_scm_status(i) == SCM_ST_OP);
#else
    (void)i;
    return 0u;
#endif
}

void tfl_io_default(tfl_io_t *t, os_sod_t *sod, os_spdo_t *spdo)
{
    glue.sod = sod;
    glue.spdo = spdo;
    t->ctx = &glue;
    t->ident = g_ident;
    t->rx_state = g_state;
    t->rx_peek = g_peek;
    t->cmd_get = g_cmd_get;
    t->cmd_set = g_cmd_set;
    t->sts_get = g_sts_get;
    t->sts_set = g_sts_set;
    t->tx_put = g_tx_put;
    t->tx_seq = g_tx_seq;
    t->scm_op = g_scm_op;
}

void tfl_bind(const tfl_io_t *t)
{
    if (t == NULL) { /* unbind: tfl_init refuses until a table is installed again */
        bound = 0u;
        return;
    }
    copy_bytes(&tfl_i_io, t, sizeof tfl_i_io);
    bound = 1u;
}

/* ---- helpers ------------------------------------------------------------------------------ */

/** Cause of the strongest stop bit. Args: stop bits. Returns: TFL_C_ESTOP, _STOP_ALL, _STOP_THIS
 *  or TFL_C_NONE. */
tfl_cause_t tfl_i_stop_cause(uint8_t stop)
{
    if ((stop & OS_CMD_ESTOP) != 0u) {
        return TFL_C_ESTOP;
    }
    if ((stop & OS_CMD_STOP_ALL) != 0u) {
        return TFL_C_STOP_ALL;
    }
    return (stop & OS_CMD_STOP_THIS) != 0u ? TFL_C_STOP_THIS : TFL_C_NONE;
}

/** Saturating 16 bit counter step. Args: v. Returns: v + 1 or v. */
uint16_t tfl_i_sat16(uint16_t v)
{
    return v < U16_MAX ? (uint16_t)(v + 1u) : v;
}

/** Age in us of a timestamp. Args: then. Returns: tick time less then (mod 2^32). */
uint32_t tfl_i_age_us(uint32_t then)
{
    return (uint32_t)(tfl_i_tick_us - then);
}

/** Cause of the loss of the Rx data. Args: why os_spdo reason. Returns: tfl_cause_t. */
tfl_cause_t tfl_i_loss_cause(os_safe_cause_t why)
{
    switch (why) {
    case SAFE_SCT:
        return TFL_C_SCT;
    case SAFE_SYNC_FAIL:
    case SAFE_EARLY:
        return TFL_C_TIMESYNC;
    case SAFE_LEAVE_OP:
        return TFL_C_SN_NOT_OP;
    case SAFE_NONE:
    default:
        return TFL_C_LINK_DOWN;
    }
}

/** The Rx data is not LIVE: effective flags are stop this device. Args: l, c. */
void tfl_i_link_lost(tfl_link_t *l, tfl_cause_t c)
{
    l->live = 0u;
    l->flags = OS_CMD_SAFE;
    l->echo_seq = 0u;
    l->valid = (uint8_t)(l->valid & ~TFL_V_SEEN);
    l->cause = (uint8_t)c;
}

/** Link i is valid and initialised. Args: i. Returns: 1 if so. */
uint8_t tfl_i_link_ok(uint8_t i)
{
    return (uint8_t)(i < tfl_i_nl);
}

int tfl_init(uint8_t nlinks, uint32_t now_us)
{
    uint8_t i;

    if (nlinks == 0u || nlinks > TFL_LINKS) {
        return TFL_E_ARG;
    }
    if (bound == 0u) {
        return TFL_E_BIND;
    }
    tfl_i_nl = 0u; /* nothing is served until every identity is read */
    zero_bytes(tfl_i_lk, sizeof tfl_i_lk);
    for (i = 0u; i < nlinks; i++) {
        os_sod_ident_t id;
        tfl_i_io.ident(tfl_i_io.ctx, i, &id);
        if (id.device_id == 0u || id.install_code == 0u) {
            return TFL_E_IDENT;
        }
        tfl_i_device[i] = id.device_id;
        tfl_i_install[i] = id.install_code;
        tfl_i_lk[i].flags = OS_CMD_SAFE;
        tfl_i_lk[i].cause = (uint8_t)TFL_C_LINK_DOWN;
    }
#if OS_SNMT_WITH_SCM
    zero_bytes(tfl_i_ret, sizeof tfl_i_ret);
#endif
    tfl_i_tick_us = now_us;
    tfl_i_nl = nlinks;
    return TFL_OK;
}

void tfl_sn_op(uint8_t link, uint8_t op, uint32_t now_us)
{
    (void)now_us;
    if (tfl_i_link_ok(link) == 0u) {
        return;
    }
    if (op != 0u) {
        tfl_i_lk[link].valid |= TFL_V_OP;
    } else {
        tfl_i_lk[link].valid = (uint8_t)(tfl_i_lk[link].valid & ~TFL_V_OP);
        tfl_i_link_lost(&tfl_i_lk[link], TFL_C_SN_NOT_OP);
    }
}

const tfl_link_t *tfl_link(uint8_t link)
{
    return tfl_i_link_ok(link) != 0u ? &tfl_i_lk[link] : NULL;
}

uint32_t tfl_stagger_us(uint8_t link, uint8_t n_links)
{
    /* Reason: a table of compile-time quotients instead of a run-time division (no libgcc). */
    static const uint32_t slice[STAGGER_MAX + 1u] = {
        0u,
        FRAME_PERIOD_US / 1u, FRAME_PERIOD_US / 2u, FRAME_PERIOD_US / 3u, FRAME_PERIOD_US / 4u,
        FRAME_PERIOD_US / 5u, FRAME_PERIOD_US / 6u, FRAME_PERIOD_US / 7u};

    return n_links <= STAGGER_MAX ? slice[n_links] * link : 0u;
}

/* ---- reads by the application ----------------------------------------------------- */

uint8_t tfl_link_up(uint8_t link)
{
    const tfl_link_t *l;

    if (tfl_i_link_ok(link) == 0u) {
        return 0u;
    }
    l = &tfl_i_lk[link];
    return (uint8_t)(l->live != 0u && (l->valid & TFL_V_OK) != 0u &&
                     tfl_i_age_us(l->last_ok_us) < LINK_DOWN_US);
}

uint8_t tfl_enable(uint8_t link)
{
    const tfl_link_t *l;

    if (tfl_i_link_ok(link) == 0u) {
        return 0u;
    }
    l = &tfl_i_lk[link];
    /* Reason: the newest good frame sets last_ok and, with b0, last_enable together, so b0 held
     * on an up link already means a recent enable frame. */
    return (uint8_t)(tfl_link_up(link) != 0u && (l->flags & OS_CMD_ENABLE) != 0u &&
                     l->stop == 0u);
}

uint8_t tfl_stop(uint8_t link, tfl_cause_t *why)
{
    if (tfl_i_link_ok(link) == 0u) { /* Reason: an unknown link is treated as a stop */
        if (why != NULL) {
            *why = TFL_C_LINK_DOWN;
        }
        return 1u;
    }
    if (why != NULL) {
        *why = tfl_i_lk[link].stop != 0u ? tfl_i_stop_cause(tfl_i_lk[link].stop)
                                            : (tfl_cause_t)tfl_i_lk[link].cause;
    }
    return (uint8_t)(tfl_i_lk[link].stop != 0u);
}

uint8_t tfl_arm_ok(uint8_t link)
{
    return (uint8_t)(tfl_i_link_ok(link) != 0u && tfl_enable(link) != 0u &&
                     (tfl_i_lk[link].valid & TFL_V_OP) != 0u);
}

uint16_t tfl_enable_age_ms(uint8_t link)
{
    uint32_t ms;

    if (tfl_i_link_ok(link) == 0u || (tfl_i_lk[link].valid & TFL_V_EN) == 0u) {
        return (uint16_t)TFL_AGE_SAT_MS;
    }
    /* Reason: age / 1000 as a multiply and shift (no libgcc division in ARM state): exact for
     * ages below 2^26 us, and the age is below STALE_US here. */
    ms = (uint32_t)(((uint64_t)tfl_i_age_us(tfl_i_lk[link].last_enable_us) * MS_RECIP) >>
                    MS_SHIFT);
    /* Reason: tfl_tick clears V_EN at STALE_US = 65,535 ms, so ms is at most 65,534 here. */
    return (uint16_t)ms;
}

/** Device state is ARMED, TAKEOVER, CONTROL or DEGRADED. Args: s. Returns: 1 if so. */
static uint8_t armed_plus(uint8_t s)
{
    return (uint8_t)(s == TFL_ST_ARMED || s == TFL_ST_TAKEOVER ||
                     s == TFL_ST_CONTROL || s == TFL_ST_DEGRADED);
}

tfl_cause_t tfl_class_s(uint8_t link, uint8_t fsm_state)
{
    const tfl_link_t *l;

    if (tfl_i_link_ok(link) == 0u || armed_plus(fsm_state) == 0u) {
        return TFL_C_NONE;
    }
    l = &tfl_i_lk[link];
    if (l->stop != 0u) {
        return tfl_i_stop_cause(l->stop);
    }
    if ((l->valid & TFL_V_OP) == 0u) {
        return TFL_C_SN_NOT_OP;
    }
    if (tfl_link_up(link) != 0u) {
        return TFL_C_NONE;
    }
    if (l->cause == (uint8_t)TFL_C_SCT || l->cause == (uint8_t)TFL_C_TIMESYNC ||
        l->cause == (uint8_t)TFL_C_SN_NOT_OP) {
        return (tfl_cause_t)l->cause; /* os_spdo named the reason: it beats the generic ones */
    }
    return l->rej_run != 0u ? TFL_C_BAD_RUN : TFL_C_LINK_DOWN;
}

/** Drop timestamps that are too old to compare safely. Args: l. */
static void age_out(tfl_link_t *l)
{
    if ((l->valid & TFL_V_OK) != 0u && tfl_i_age_us(l->last_ok_us) >= STALE_US) {
        l->valid = (uint8_t)(l->valid & ~TFL_V_OK);
    }
    if ((l->valid & TFL_V_EN) != 0u && tfl_i_age_us(l->last_enable_us) >= STALE_US) {
        l->valid = (uint8_t)(l->valid & ~TFL_V_EN);
    }
}

void tfl_tick(uint32_t now_us)
{
    uint8_t i;

    tfl_i_tick_us = now_us;
    for (i = 0u; i < tfl_i_nl; i++) {
#if !OS_SNMT_WITH_SCM
        tfl_i_rx_cmd(i, now_us);
#else
        tfl_i_rx_sts(i, now_us);
#endif
        age_out(&tfl_i_lk[i]);
#if OS_SNMT_WITH_SCM
        tfl_i_ret_update(i);
#endif
    }
}
