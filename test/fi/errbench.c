/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * errbench.c: receive-path bench of the OST-ERR tests, see errbench.h.
 * The chain is the one of
 * os_stack_pass: os_port_poll, os_port_rx_take, os_frame_decode, os_spdo_rx.
 */
#include "errbench.h"

#include <string.h>

#include "os_port_hw_fake.h"
#include "os_test.h"

#define PEER_IP_A 10u
#define PEER_IP_D 1u
#define RX_ROLE_CMD 0u
#define PC5_PASSES 1u
#define OS_PASS_US_PER_S_PPM 1000000u /* ppm divisor */
#define DRIFT_DIV 16u /* keeps elapsed x ppm inside 32 bit up to 5 s at 50 % error */

eb_t eb;

static const uint8_t peer_ip[4] = {PEER_IP_A, 0u, 0u, PEER_IP_D};

static void port_up(void)
{
    os_port_cfg_t c;

    (void)memset(&c, 0, sizeof c);
    c.peer[0].ip[0] = PEER_IP_A;
    c.peer[0].ip[3] = PEER_IP_D;
    c.peer[0].port = EB_PEER_PORT;
    c.n_peers = 1u;
    c.local_port = EB_LOCAL_PORT;
    c.rti_clk_hz = OS_PORT_RTI_CLK_HZ;
    c.tx_stale_ms = OS_PORT_TX_STALE_MS;
    c.jobs_per_pass = OS_PORT_JOBS_PER_PASS;
    OS_CHECK(os_port_init(&c) == OS_PORT_OK);
}

void eb_adv(uint32_t us)
{
    tbs_adv(us);
    os_fake_set_ticks(tbs_now / OS_CT_US);
}

uint32_t eb_n_per_sct(void)
{
    return eb.n.cfg.rx[0].sct_ct / eb.period_ct;
}

void eb_fi_on(void)
{
    fi_set_source(peer_ip, EB_PEER_PORT);
    fi_install(OS_HW_DIR_RX);
}

void eb_boot(uint8_t role)
{
    os_fake_reset();
    fi_reset();
    tbs_boot();
    port_up();
    (void)memset(&eb, 0, sizeof eb);
    eb.role = role;
    eb.app0 = 0x40u;
    tbs_node(&eb.n, role);
    tbs_sync(&eb.n);
    tbs_live(&eb.n);
    os_fake_set_ticks(tbs_now / OS_CT_US);
    fi_set_source(peer_ip, EB_PEER_PORT);
    eb.t0_us = tbs_now;
    eb.period_ct = eb.n.cfg.tx[0].refresh_ct; /* the peer sends at our refresh period */
    eb.next_data_us = tbs_now + eb.period_ct * OS_CT_US;
}

uint16_t eb_bytes(const os_frame_t *f, uint8_t *dg)
{
    tb_t t;

    tb_default(&t, f->le, f->db);
    t.adr = f->adr;
    t.sdn = f->sdn;
    t.tadr = f->tadr;
    t.ct = f->ct;
    t.id6 = f->id6;
    t.tr = f->tr;
    return tb_build(&t, dg);
}

void eb_next_fields(os_frame_t *f)
{
    eb_adv(OS_CT_US); /* one CT tick: the sweeps send millions of frames */
    tbs_pdata_ideal(f, &eb.n, 1u);
    f->sdn = tb_ctx()->sdn_expect;
    /* Reason: a sweep of thousands of rejected frames must not make the peer's next good frame
     * jump past the sequence window (a real sender is slower than the sweep). */
    eb.n.seq = (uint8_t)(eb.n.seq - eb.keep_seq);
}

uint16_t eb_next(uint8_t *dg)
{
    os_frame_t f;

    eb_next_fields(&f);
    return eb_bytes(&f, dg);
}

eb_ev_t eb_poll(void)
{
    eb_ev_t ev = {0u, EB_NO_EVENT};
    os_port_rx_t r;
    os_frame_t f;

    os_port_poll(tbs_now);
    if (os_port_rx_take(&r) == 0) {
        return ev;
    }
    ev.seen = 1u;
    ev.rej = os_frame_decode(r.b, r.len, tb_ctx(), &f);
    if (ev.rej == OS_REJ_NONE && (f.cls == (uint8_t)OS_FT_SPDO_DATA ||
                                  f.cls == (uint8_t)OS_FT_SPDO_TREQ ||
                                  f.cls == (uint8_t)OS_FT_SPDO_TRES)) {
        ev.rej = os_spdo_rx(&eb.n.s, &f, tbs_now);
    }
    return ev;
}

eb_ev_t eb_deliver_from(const uint8_t ip[4], uint16_t port, const uint8_t *dg, uint16_t len)
{
    (void)os_fake_inject_datagram(ip, port, dg, len);
    return eb_poll();
}

eb_ev_t eb_deliver(const uint8_t *dg, uint16_t len)
{
    return eb_deliver_from(peer_ip, EB_PEER_PORT, dg, len);
}

void eb_snap(eb_snap_t *s)
{
    const os_spdo_rx_t *r = &eb.n.s.rx[0];
    const uint8_t *d;
    uint8_t i;

    for (i = 0u; i < OS_STAT_COUNT; i++) {
        s->stat[i] = os_stat_get(i);
    }
    s->port_drop = os_port_stat(OS_PORT_CTR_RX_DROP);
    s->sct_deadline_us = r->sct_deadline_us;
    s->last_ct = r->last_ct;
    d = os_spdo_rx_get(&eb.n.s, 0u, &s->live);
    for (i = 0u; i < OS_SPDO_APP_MAX; i++) {
        s->data[i] = d[i];
    }
    s->data_state = r->data_state;
    s->ts_state = r->ts_state;
    s->seq_last = r->seq_last;
}

uint32_t eb_rej_sum(void)
{
    uint32_t sum = 0u;
    uint8_t i;

    for (i = 0u; i < OS_REJ_COUNT; i++) {
        sum += os_stat_get(i);
    }
    return sum;
}

void eb_pc1(const eb_snap_t *b, eb_ev_t ev)
{
    eb_snap_t a;

    eb_snap(&a);
    OS_CHECK(ev.rej != OS_REJ_NONE);
    OS_CHECK_MEM(a.data, b->data, OS_SPDO_APP_MAX);
}

void eb_pc2(const eb_snap_t *b, uint32_t mask)
{
    uint32_t moved = 0u;
    uint32_t rose = 0u;
    uint8_t i;

    for (i = 0u; i < OS_REJ_COUNT; i++) {
        uint32_t d = os_stat_get(i) - b->stat[i];

        moved += d;
        if (d != 0u) {
            rose |= EB_CAUSE(i);
        }
    }
    OS_CHECK_EQ_U32(moved, 1u);
    OS_CHECK((rose & mask) != 0u && (rose & ~mask) == 0u);
}

void eb_pc3(const eb_snap_t *b)
{
    eb_snap_t a;

    eb_snap(&a);
    OS_CHECK_EQ_U32(a.sct_deadline_us, b->sct_deadline_us);
    OS_CHECK_EQ_U32(a.data_state, b->data_state);
    OS_CHECK_EQ_U32(a.ts_state, b->ts_state);
    OS_CHECK_EQ_U32(a.last_ct, b->last_ct);
    OS_CHECK_EQ_U32(a.seq_last, b->seq_last);
    OS_CHECK_MEM(a.data, b->data, OS_SPDO_APP_MAX);
}

void eb_pc4(void)
{
    uint8_t dg[TB_MAX];
    uint16_t len = eb_next(dg);
    eb_ev_t ev = eb_deliver(dg, len);

    OS_CHECK_EQ_U32(ev.rej, OS_REJ_NONE);
}

uint8_t eb_mapped(const eb_snap_t *b)
{
    return (uint8_t)(eb.n.s.rx[0].sct_deadline_us != b->sct_deadline_us);
}

void eb_to_deadline(void)
{
    while (tbs_now + TBS_PASS_US < eb.n.s.rx[0].sct_deadline_us) {
        eb_adv(TBS_PASS_US);
        os_spdo_tick(&eb.n.s, tbs_now);
    }
}

/** Peer: our TReq starts a pending answer; at its time the TRes copies replace data frames. */
static void peer_pass(void)
{
    os_frame_t q;
    uint8_t t = 0u;

    while (os_spdo_tx_build(&eb.n.s, &q, &t, tbs_now) != 0) {
        if ((q.id6 & 0x3Eu) != 0x32u) {
            continue;
        }
        eb.treq_seen++;
        if (eb.pend == 0u && eb.tres_left == 0u && eb.drop_tres == 0u &&
            (((uint32_t)eb.drop_treq >> ((eb.treq_seen - 1u) % (uint32_t)eb.n.cfg.rx[0].m)) & 1u) ==
             0u) {
            eb.pend = 1u;
            eb.pend_tr = q.tr;
            eb.pend_due_us = tbs_now + 2u * eb.n.leg * OS_CT_US;
        }
    }
    if (eb.pend != 0u && OS_TIME_REACHED(tbs_now, eb.pend_due_us)) {
        eb.pend = 0u;
        eb.tres_left = eb.n.cfg.tx[0].n_tres;
        eb.copy_idx = 0u;
    }
}

/**
 * Clock error of the peer since the end of boot in CT: elapsed CT x ppm / 10^6, in 32 bit (no
 * 64 bit division in the big-endian run): ppm / 16 first, then / 62,500 (= 10^6 / 16).
 */
static int32_t drift_ct(void)
{
    uint32_t elapsed = (tbs_now - eb.t0_us) / OS_CT_US;
    uint32_t ppm = (uint32_t)(eb.drift_ppm < 0 ? -eb.drift_ppm : eb.drift_ppm);
    int32_t mag = (int32_t)((elapsed * (ppm / DRIFT_DIV)) / (OS_PASS_US_PER_S_PPM / DRIFT_DIV));

    return eb.drift_ppm < 0 ? -mag : mag;
}

/** The peer's next cyclic frame (Data_Only, or a TRes copy while it answers). */
static void peer_frame(void)
{
    os_frame_t f;
    uint8_t dg[TB_MAX];
    uint16_t len;
    eb_ev_t ev;
    uint32_t q;

    eb_next_fields(&f);
    tbs_set_ct(&f, (uint16_t)((int32_t)f.ct + eb.step_ct + drift_ct()));
    if (eb.tres_left != 0u) {
        f.id6 = 0x35u;
        f.cls = (uint8_t)OS_FT_SPDO_TRES;
        f.tr = eb.pend_tr;
        f.tadr = eb.n.cfg.tx[0].sadr;
        eb.tres_left--;
        eb.sent_tres++;
        q = eb.copy_idx++;
        if ((((uint32_t)eb.drop_copy >> q) & 1u) != 0u) { /* this copy is lost on the way */
            return;
        }
    }
    f.db[0] = eb.app0++;
    len = eb_bytes(&f, dg);
    if (eb.rec_on != 0u && eb.rec_n < EB_REC_MAX) {
        (void)memcpy(eb.rec[eb.rec_n], dg, len);
        eb.rec_len[eb.rec_n++] = len;
    }
    ev = eb_deliver(dg, len);
    eb.sent++;
    eb.accepted += (uint32_t)(ev.rej == OS_REJ_NONE);
    eb.no_event += (uint32_t)(ev.seen == 0u);
}

void eb_record(void)
{
    eb.rec_on = 1u;
    eb.rec_n = 0u;
}

void eb_run(uint32_t ms) { eb_run_us(ms * OS_US_PER_MS); }

void eb_run_us(uint32_t us)
{
    uint32_t end = tbs_now + us;
    uint8_t k;

    while (tbs_now + TBS_PASS_US <= end) {
        eb_adv(TBS_PASS_US);
        os_spdo_tick(&eb.n.s, tbs_now);
        fi_pump(tbs_now / OS_CT_US);
        for (k = 0u; k < OS_PORT_RXQ_LEN; k++) { /* datagrams the injector released now */
            eb_ev_t ev = eb_poll();

            if (ev.seen == 0u) {
                break;
            }
            eb.accepted += (uint32_t)(ev.rej == OS_REJ_NONE);
        }
        if (eb.period_ct != 0u && OS_TIME_REACHED(tbs_now, eb.next_data_us)) {
            eb.next_data_us += eb.period_ct * OS_CT_US;
            peer_frame();
        }
        peer_pass();
    }
    if (tbs_now < end) { /* the rest of the time, less than one pass, so the end is exact */
        eb_adv(end - tbs_now);
    }
}

void eb_run_until(uint32_t t_us)
{
    while (tbs_now < t_us) {
        eb_adv(TBS_PASS_US);
        os_spdo_tick(&eb.n.s, tbs_now);
    }
}

void eb_pc5(void)
{
    eb_snap_t a;
    uint32_t pass;

    /* Reason: the deadline is read after the node has had at most PC5_PASSES passes. */
    for (pass = 0u; pass < PC5_PASSES; pass++) {
        eb_adv(TBS_PASS_US);
        os_spdo_tick(&eb.n.s, tbs_now);
    }
    eb_snap(&a);
    OS_CHECK_EQ_U32(a.live, 0u);
    OS_CHECK_EQ_U32(a.data_state, (uint8_t)RXD_SAFE);
    OS_CHECK_MEM(a.data, eb.n.cfg.safe_image[0], eb.n.cfg.rx[0].payload_len - 2u);
}

static char scn[EB_SCN_MAX];
static uint16_t scn_n;

void eb_scn_begin(void)
{
    scn_n = 0u;
    scn[0] = '\0';
}

void eb_scn_put(const char *s)
{
    while (*s != '\0' && scn_n + 1u < EB_SCN_MAX) {
        scn[scn_n++] = *s++;
    }
    scn[scn_n] = '\0';
}

void eb_scn_num(uint32_t v)
{
    char d[12];
    uint8_t n = 0u;

    do {
        d[n++] = (char)('0' + v % EB_DEC);
        v /= EB_DEC;
    } while (v != 0u);
    while (n != 0u && scn_n + 1u < EB_SCN_MAX) {
        scn[scn_n++] = d[--n];
    }
    scn[scn_n] = '\0';
}

void eb_scn_drops(uint32_t first, uint32_t k)
{
    uint32_t i;

    eb_scn_begin();
    for (i = 0u; i < k; i++) {
        eb_scn_num(first + i);
        eb_scn_put(" drop\n");
    }
}

int eb_scn_load(void) { return fi_load(scn); }

uint16_t eb_build_udid(const os_frame_t *f, const uint8_t *udid, uint8_t *dg)
{
    tb_t t;

    tb_default(&t, f->le, f->db);
    t.adr = f->adr;
    t.sdn = f->sdn;
    t.tadr = f->tadr;
    t.ct = f->ct;
    t.id6 = f->id6;
    t.tr = f->tr;
    if (udid != NULL) {
        t.udid = udid;
    }
    return tb_build(&t, dg);
}

void eb_rejected(const os_frame_t *f, const uint8_t *udid, uint32_t mask)
{
    uint8_t dg[TB_MAX];
    eb_snap_t b;
    eb_ev_t ev;
    uint16_t len = eb_build_udid(f, udid, dg);

    eb_snap(&b);
    ev = eb_deliver(dg, len);
    eb_pc1(&b, ev);
    eb_pc2(&b, mask);
    eb_pc3(&b);
    eb_pc4();
}
