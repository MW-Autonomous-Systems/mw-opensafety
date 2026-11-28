/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * tb_scm.c: harness of the os_scm tests, see tb_scm.h. Remote SN instances answer in process;
 * the SCM's requests are checked through an encode and decode round trip, so every SCM frame is
 * also a valid wire frame.
 */
#include "tb_scm.h"

#include "os_test.h"

#include <string.h>

#if OS_SNMT_WITH_SCM

os_scm_cfg_t ts_cfg;
os_scm_rec_t ts_rec[OS_SCM_REC_MAX];
os_sn_t ts_rsn[OS_SCM_REMOTE_MAX], ts_lsn[OS_SNMT_SN_INST];
uint32_t ts_lat_us, ts_drop, ts_nlog;
uint8_t ts_mute;
uint8_t ts_check_wire;
ts_req_t ts_log[TS_LOGN];
void (*ts_mutate)(os_frame_t *resp);

#define POLL_MAX 64u /* bound of one poll loop: 2 frames per record is plenty */
#define LOCAL_SET 8u /* first tb_p set of the local SN instances */

typedef struct {
    uint32_t due_us;
    uint8_t conn, used;
    os_frame_t f;
} pend_t;
static pend_t pq[TS_PQ];
static uint8_t n_rem, n_loc;

void ts_setup(uint8_t nr, uint8_t nl)
{
    uint8_t i;
    tb_snmt_reset();
    memset(&ts_cfg, 0, sizeof ts_cfg);
    memset(ts_rec, 0, sizeof ts_rec);
    memset(pq, 0, sizeof pq);
    ts_lat_us = 0u;
    ts_drop = 0u;
    ts_nlog = 0u;
    ts_mute = 0u;
    ts_check_wire = 1u;
    ts_mutate = NULL;
    n_rem = nr;
    n_loc = nl;
    for (i = 0u; i < nr; i++) {
        const os_snmt_params_t *p = tb_p(i);
        memcpy(ts_cfg.remote[i].udid, p->udid, 6u);
        ts_cfg.remote[i].sadr = p->sadr;
        ts_cfg.remote[i].tx2_sadr = p->tx2_sadr;
        ts_cfg.remote[i].tx2_spdo_no = p->tx2_spdo_no;
        ts_cfg.remote[i].param_ts = p->param_ts;
        os_snmt_sn_init(&ts_rsn[i], p);
    }
    for (i = 0u; i < nl; i++) {
        os_snmt_sn_init(&ts_lsn[i], tb_p((uint8_t)(LOCAL_SET + i)));
        ts_cfg.local[i] = &ts_lsn[i];
    }
    ts_cfg.n_remote = nr;
    ts_cfg.guard_time_us = TB_GT_US;
    ts_cfg.resp_timeout_us = 250u * TS_MS;
    ts_cfg.busy_retry_us = 100u * TS_MS;
    ts_cfg.life_factor = TB_LTF;
    ts_cfg.request_retries = 2u;
    ts_cfg.guard_miss_max = 2u;
    ts_cfg.busy_max = 20u;
    ts_cfg.sdn = tb_ctx()->sdn_expect;
    memcpy(ts_cfg.scm_udid, tb_ctx()->scm_udid, 6u);
    os_scm_init(ts_rec, (uint8_t)(nr + nl), &ts_cfg);
}

/** Deliver one response to the SCM now. Args: f, conn, now. */
static void deliver(const os_frame_t *f, uint8_t conn, uint32_t now)
{
    os_frame_t dummy;
    (void)os_scm_rx_conn(f, conn, &dummy, now);
}

/** Queue or deliver the response of a remote SN. Args: f, conn, now. */
static void respond(os_frame_t *f, uint8_t conn, uint32_t now)
{
    uint8_t i;
    if (ts_drop > 0u) {
        ts_drop--;
        return;
    }
    if (ts_mutate != NULL) {
        ts_mutate(f);
    }
    if (ts_lat_us == 0u) {
        deliver(f, conn, now);
        return;
    }
    for (i = 0u; i < TS_PQ; i++) {
        if (pq[i].used == 0u) {
            pq[i].used = 1u;
            pq[i].due_us = now + ts_lat_us;
            pq[i].conn = conn;
            pq[i].f = *f;
            return;
        }
    }
}

/** Log one request. Args: f, conn, now. */
static void log_req(const os_frame_t *f, uint8_t conn, uint32_t now)
{
    if (ts_nlog < TS_LOGN) {
        ts_log[ts_nlog].t_us = now;
        ts_log[ts_nlog].conn = conn;
        ts_log[ts_nlog].id6 = f->id6;
        ts_log[ts_nlog].db0 = (f->id6 == 0x2Au) ? 0x2Au : f->db[0];
    }
    ts_nlog++;
}

void ts_step(uint32_t t_ms)
{
    uint32_t now = t_ms * TS_MS;
    os_frame_t f;
    os_frame_t resp;
    uint8_t conn;
    uint8_t i;
    for (i = 0u; i < TS_PQ; i++) {
        if (pq[i].used != 0u && OS_TIME_REACHED(now, pq[i].due_us)) {
            pq[i].used = 0u;
            deliver(&pq[i].f, pq[i].conn, now);
        }
    }
    for (i = 0u; i < n_rem; i++) {
        if (os_snmt_sn_tick(&ts_rsn[i], now, &f) != 0 && (ts_mute & (1u << i)) == 0u) {
            deliver(&f, i, now); /* reset guarding of a restarted SN */
        }
    }
    for (i = 0u; i < n_loc; i++) {
        (void)os_snmt_sn_tick(&ts_lsn[i], now, &f);
    }
    os_scm_tick(now);
    for (i = 0u; i < POLL_MAX && os_scm_tx_poll(&f, &conn, now) != 0; i++) {
        log_req(&f, conn, now);
        OS_CHECK(ts_check_wire == 0u || tb_roundtrip(&f) != 0);
        if ((ts_mute & (1u << conn)) == 0u && os_snmt_sn_rx(&ts_rsn[conn], &f, &resp, now) != 0) {
            respond(&resp, conn, now);
        }
    }
}

void ts_run(uint32_t t0, uint32_t t1)
{
    uint32_t t;
    for (t = t0; t < t1; t++) {
        ts_step(t);
    }
}

uint32_t ts_count(uint8_t conn, uint8_t db0)
{
    uint32_t i;
    uint32_t n = 0u;
    for (i = 0u; i < ts_nlog && i < TS_LOGN; i++) {
        n += (ts_log[i].conn == conn && ts_log[i].db0 == db0) ? 1u : 0u;
    }
    return n;
}

uint32_t ts_time(uint8_t conn, uint8_t db0, uint32_t nth)
{
    uint32_t i;
    for (i = 0u; i < ts_nlog && i < TS_LOGN; i++) {
        if (ts_log[i].conn == conn && ts_log[i].db0 == db0) {
            if (nth == 0u) {
                return ts_log[i].t_us;
            }
            nth--;
        }
    }
    return 0xFFFFFFFFu;
}
#else
typedef int tb_scm_absent_in_device_t;
#endif
