/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * tb_scm.h: harness of the os_scm tests (CONTROLLER build only): a model network of remote SN
 * instances behind os_scm_tx_poll and os_scm_rx_conn, with response latency, loss, muting and
 * a request log. Test code only.
 */
#ifndef TB_SCM_H
#define TB_SCM_H

#include "tb_snmt.h"

#if OS_SNMT_WITH_SCM
#define TS_MS 1000u
#define TS_LOGN 400u
#define TS_PQ 8u

/** One request the SCM put on the wire (or into a local SN). */
typedef struct {
    uint32_t t_us;
    uint8_t conn, id6, db0;
} ts_req_t;

extern os_scm_cfg_t ts_cfg;
extern os_scm_rec_t ts_rec[OS_SCM_REC_MAX];
extern os_sn_t ts_rsn[OS_SCM_REMOTE_MAX], ts_lsn[OS_SNMT_SN_INST];
extern uint32_t ts_lat_us, ts_drop, ts_nlog;
extern uint8_t ts_mute;
/** 1 (default after ts_setup): every SCM request must survive an encode and decode round trip. */
extern uint8_t ts_check_wire;
extern ts_req_t ts_log[TS_LOGN];
/** Hook that may rewrite a response before delivery (NULL = none). */
extern void (*ts_mutate)(os_frame_t *resp);

/** Build nr remote and nl local records (tb_p sets 0.. and 8..), os_scm_init, clear the log. */
void ts_setup(uint8_t nr, uint8_t nl);
/** Advance one millisecond step at time t_ms: deliveries, SN ticks, SCM tick, request polling. */
void ts_step(uint32_t t_ms);
/** Run ts_step for t0 <= t < t1 (ms). */
void ts_run(uint32_t t0, uint32_t t1);
/** Count logged requests of connection conn with DB0 db0 (id6 0x2A counts as db0 0x2A). */
uint32_t ts_count(uint8_t conn, uint8_t db0);
/** Time (us) of the nth (0 based) logged request of that kind, 0xFFFFFFFF if none. */
uint32_t ts_time(uint8_t conn, uint8_t db0, uint32_t nth);
#endif
#endif
