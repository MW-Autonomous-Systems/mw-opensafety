/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * tb_spdo.c: test bench of the SPDO engine tests. See tb_spdo.h.
 */
#include "tb_spdo.h"

#include "os_test.h"
#include "tb_frame.h"

uint32_t tbs_now;

static const uint8_t img_cmd[OS_SPDO_APP_MAX] = {0, 0, 0, 0, 0, 0, 1, 0, 0, 0};
static const uint8_t img_sts[OS_SPDO_APP_MAX] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
                                                0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

void tbs_boot(void)
{
    os_frame_init();
    os_spdo_test_reset_clock();
    tbs_now = 0u;
    os_spdo_clock_tick(0u);
}

void tbs_defaults(tbs_node_t *n, uint8_t role)
{
    os_spdo_tx_cfg_t *t = &n->cfg.tx[0];
    os_spdo_rx_cfg_t *r = &n->cfg.rx[0];
    uint8_t i;
    for (i = 0u; i < OS_SPDO_APP_MAX; i++) {
        n->img[i] = (role == 0u) ? img_cmd[i] : img_sts[i];
    }
    t->sadr = (role == 0u) ? TBS_SADR_A : TBS_SADR_B;
    t->refresh_ct = OS_SPDO_REFRESH_MS * OS_CT_PER_MS;
    t->n_tres = OS_SPDO_N_TRES;
    t->payload_len = (role == 0u) ? OS_SPDO_PAYLOAD_STS : OS_SPDO_PAYLOAD_CMD;
    t->pad[0] = 0u;
    t->pad[1] = 0u;
    r->sadr = (role == 0u) ? TBS_SADR_B : TBS_SADR_A;
    r->sct_ct = OS_DERIVED_SCT_CT;
    r->td_ct = OS_SPDO_TD_CT;
    r->ts_ct = OS_SPDO_TS_CT;
    r->cycle_ct = OS_DERIVED_CYCLE_CT;
    r->min_ts = OS_SPDO_MIN_DELAY_CT;
    r->max_ts = OS_DERIVED_MAX_DELAY_CT;
    r->min_spdo = OS_SPDO_MIN_DELAY_CT;
    r->max_spdo = OS_DERIVED_MAX_DELAY_CT;
    r->best_case = OS_SPDO_BEST_CASE_CT;
    r->ct_age_max = OS_SPDO_CT_AGE_MAX_CT;
    r->m = OS_SPDO_M_TREQ;
    r->tx_no = 0u;
    r->payload_len = (role == 0u) ? OS_SPDO_PAYLOAD_CMD : OS_SPDO_PAYLOAD_STS;
    r->seq_window = OS_SPDO_SEQ_WINDOW;
    r->confirm_frames = OS_SPDO_CONFIRM_FRAMES;
    r->pad = 0u;
    n->cfg.safe_image[0] = n->img;
    n->off = 30000u; /* peer clock far from ours: only differences may matter */
    n->seq = 100u;
    n->leg = TBS_LEG_CT;
}

void tbs_node(tbs_node_t *n, uint8_t role)
{
    tbs_defaults(n, role);
    os_spdo_init(&n->s, &n->cfg);
}

void tbs_adv(uint32_t us)
{
    tbs_now += us;
    os_spdo_clock_tick(tbs_now);
}

void tbs_passes(tbs_node_t *n, uint32_t passes)
{
    uint32_t i;
    for (i = 0u; i < passes; i++) {
        tbs_adv(TBS_PASS_US);
        os_spdo_tick(&n->s, tbs_now);
    }
}

void tbs_run_ct(tbs_node_t *n, uint32_t ct)
{
    tbs_passes(n, (ct * OS_CT_US) / TBS_PASS_US);
}

void tbs_pf(os_frame_t *f, const tbs_node_t *n, uint8_t id6, uint16_t ct, uint8_t tr,
            uint16_t tadr, uint8_t seq, uint8_t ct_hi_xor, uint8_t app0)
{
    uint8_t len = n->cfg.rx[0].payload_len;
    uint8_t i;
    f->adr = n->cfg.rx[0].sadr;
    f->tadr = tadr;
    f->sdn = 5u;
    f->ct = ct;
    f->id6 = id6;
    f->le = len;
    f->tr = tr;
    f->cls = (uint8_t)os_frame_class(id6);
    for (i = 0u; i < OS_FRAME_PAYLOAD_MAX; i++) {
        f->db[i] = (i < len - 2u) ? (uint8_t)(app0 + i) : 0u;
    }
    f->db[len - 2u] = seq;
    f->db[len - 1u] = (uint8_t)((ct >> 8) ^ ct_hi_xor); /* 0: the right ct_hi */
}

void tbs_set_ct(os_frame_t *f, uint16_t ct)
{
    f->ct = ct;
    f->db[f->le - 1u] = (uint8_t)(ct >> 8);
}

void tbs_pdata(os_frame_t *f, tbs_node_t *n, uint8_t v)
{
    tbs_pf(f, n, (uint8_t)(0x30u | v), (uint16_t)(os_spdo_ct() + n->off), 0u, 0u, n->seq, 0u,
           0x40u);
    n->seq++;
}

void tbs_pdata_ideal(os_frame_t *f, tbs_node_t *n, uint8_t v)
{
    tbs_pdata(f, n, v);
    tbs_set_ct(f, (uint16_t)(os_spdo_ct() - n->leg + n->off));
}

os_rej_t tbs_feed(tbs_node_t *n, const os_frame_t *f)
{
    return os_spdo_rx(&n->s, f, tbs_now);
}

int tbs_build(tbs_node_t *n, os_frame_t *out)
{
    uint8_t t = 0xFFu;
    int r = os_spdo_tx_build(&n->s, out, &t, tbs_now);
    OS_CHECK(r == 0 || t == 0u);
    return r;
}

int tbs_build_until(tbs_node_t *n, os_frame_t *out, uint8_t type, uint32_t max_passes)
{
    uint32_t i;
    for (i = 0u; i < max_passes; i++) {
        if (tbs_build(n, out) != 0 && (uint8_t)(out->id6 & 0x3Eu) == type) {
            return 1;
        }
        tbs_passes(n, 1u);
    }
    return 0;
}

void tbs_sync(tbs_node_t *n)
{
    os_frame_t f;
    os_frame_t q;
    uint16_t t0;
    os_spdo_enter_op(&n->s, tbs_now);
    tbs_pdata_ideal(&f, n, 1u);
    OS_CHECK_EQ_U32(tbs_feed(n, &f), OS_REJ_NOT_SYNCED); /* no reference yet, state -> REQ */
    OS_CHECK(tbs_build_until(n, &q, 0x32u, 40u) != 0);   /* our first TReq */
    t0 = q.ct;
    tbs_adv(2u * n->leg * OS_CT_US);
    tbs_pf(&f, n, 0x35u, (uint16_t)(t0 + n->leg + n->off), q.tr, n->cfg.tx[0].sadr, n->seq, 0u,
           0x40u);
    n->seq++;
    OS_CHECK_EQ_U32(tbs_feed(n, &f), OS_REJ_NONE); /* sync ok, baseline taken */
}

void tbs_live(tbs_node_t *n)
{
    os_frame_t f;
    uint8_t k;
    for (k = 0u; k < 4u && os_spdo_rx_state(&n->s, 0u, NULL) != RXD_LIVE; k++) {
        tbs_adv(TBS_PASS_US);
        tbs_pdata_ideal(&f, n, 1u);
        OS_CHECK_EQ_U32(tbs_feed(n, &f), OS_REJ_NONE);
    }
    OS_CHECK(os_spdo_rx_state(&n->s, 0u, NULL) == RXD_LIVE);
}

os_rej_t tbs_roundtrip(const os_frame_t *f, uint8_t *dg, uint16_t *len, os_frame_t *g)
{
    os_frame_t h = *f;
    h.sdn = 5u;
    *len = os_frame_encode(&h, tb_ctx(), dg, TB_MAX);
    return (*len == 0u) ? OS_REJ_INTERNAL : os_frame_decode(dg, *len, tb_ctx(), g);
}
