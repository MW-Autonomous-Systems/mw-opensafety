/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * peer_frames.c - golden frame emitter of the openSAFETY 1.4 reference peer.
 *
 * Purpose: runs an in-process 1.4 SCM, a CONTROLLER-profile SN and an DEVICE-profile SN on a virtual
 * clock in five scenarios (start-up, parameter mismatch, timestamp refusal, guard loss, UDID
 * request), records every frame the 1.4 stack puts on the wire and writes them as golden frames
 * for the os_frame unit tests. Selection of the golden files is in
 * peer_goldsel.c. Test peer only.
 */
#include <stdio.h>
#include <string.h>

#include "peer_frames.h"
#include "peer_goldsel.h"
#include "peer_net.h"

#define SCM_SADR 1U
#define DEVICE_SADR 2U
#define CONTROLLER_SADR 3U
#define INST_CONTROLLER 1U
#define INST_DEVICE 2U
#define ROW_DEVICE 0U          /* SCM list row of the DEVICE SN */
#define TS_WRONG_ADD 1U       /* timestamp offset for the refusal scenario */
#define CRC_WRONG_ADD 1U      /* CRC word offset for the mismatch scenario */

static const UINT8 UDID_SCM[OSP_UDID_LEN] = { 0x02, 0x00, 0x00, 0x00, 0x00, 0x01 };
static const UINT8 UDID_DEVICE[OSP_UDID_LEN] = { 0x02, 0x00, 0x00, 0x00, 0x00, 0x02 };
static const UINT8 UDID_CONTROLLER[OSP_UDID_LEN] = { 0x02, 0x00, 0x00, 0x00, 0x00, 0x03 };

cap_t gold_cap[GOLD_CAP_MAX];
UINT32 gold_cap_n;
static UINT8 cur_scen;

static void node(UINT8 i, osp_kind_t k, UINT16 sadr, const UINT8 *udid, UINT16 peer, UINT8 sp)
{
  osp_node_t *n = &osp_node[i];
  memset(n, 0, sizeof(*n));
  n->kind = k; n->used = TRUE; n->sadr = sadr; n->peer_sadr = peer; n->scm_sadr = SCM_SADR;
  memcpy(n->udid, udid, OSP_UDID_LEN);
  memcpy(n->scm_udid, UDID_SCM, OSP_UDID_LEN);
  n->serial = sadr; n->spdo_peer = sp; n->link = -1;
}

/** Transmit hook: record the frame, then route it as usual. */
static void cap_tx(UINT8 inst, const UINT8 *f, UINT16 len)
{
  if (gold_cap_n < GOLD_CAP_MAX && len <= OSP_MAX_FRAME) {
    cap_t *c = &gold_cap[gold_cap_n++];
    c->t_us = osp_now_us; c->inst = inst; c->scen = cur_scen; c->len = len;
    memcpy(c->f, f, len);
  }
  osp_net_tx(inst, f, len);
}

typedef void (*prep_fn)(void);
typedef struct {
  const char *name; UINT32 passes; prep_fn prep; UINT32 pause_pass; UINT32 snmt_timeout;
  BOOLEAN scm;
} scen_t;

static void prep_none(void) { }
static void prep_crc_mismatch(void)
{
  osp_scm_row_set(ROW_DEVICE, osp_p.param_timestamp, osp_p.param_crc + CRC_WRONG_ADD);
}
static void prep_ts_wrong(void)
{
  osp_scm_row_ts(ROW_DEVICE, osp_p.param_timestamp + TS_WRONG_ADD);
}
static void prep_udid_zero(void) { osp_scm_udid_clear(DEVICE_SADR); }

#define NO_PAUSE 0U
#define UDID_SNMT_TIMEOUT 300U   /* CT ticks (30 ms): the SCM gives up on Assign_SADR quickly */
static const scen_t SCEN[] = {
  { "startup", 4000U, prep_none, NO_PAUSE, 0U, TRUE },
  { "param-mismatch", 2000U, prep_crc_mismatch, NO_PAUSE, 0U, TRUE },
  { "timestamp-refused", 2000U, prep_ts_wrong, NO_PAUSE, 0U, TRUE },
  { "guard-loss", 5000U, prep_none, 2400U, 0U, TRUE },
  { "udid-request", 3000U, prep_udid_zero, NO_PAUSE, UDID_SNMT_TIMEOUT, TRUE },
  { "no-scm", 2500U, prep_none, NO_PAUSE, 0U, FALSE },
};
const char *const GOLD_SCEN_NAME[] = { "startup", "param-mismatch", "timestamp-refused",
                                       "guard-loss", "udid-request", "no-scm" };
const UINT32 GOLD_SCEN_N = sizeof(SCEN) / sizeof(SCEN[0]);

static BOOLEAN run_scenario(UINT8 idx)
{
  const scen_t *s = &SCEN[idx];
  cur_scen = idx;
  osp_now_us = 0U;
  osp_params_default();
  node(OSP_INST_SCM, OSP_KIND_SCM, SCM_SADR, UDID_SCM, 0U, OSP_NO_INST);
  node(INST_CONTROLLER, OSP_KIND_CONTROLLER, CONTROLLER_SADR, UDID_CONTROLLER, DEVICE_SADR, INST_DEVICE);
  node(INST_DEVICE, OSP_KIND_DEVICE, DEVICE_SADR, UDID_DEVICE, CONTROLLER_SADR, INST_CONTROLLER);
  osp_scm_local = TRUE;
  osp_scm_list_add(0U, DEVICE_SADR, UDID_DEVICE);
  osp_scm_list_add(1U, CONTROLLER_SADR, UDID_CONTROLLER);
  osp_hnf_init(cap_tx);
  if (s->snmt_timeout != 0U) { osp_p.snmt_timeout = s->snmt_timeout; osp_p.snmt_retries = 1U; }
  osp_sod_build();
  osp_app_init();
  s->prep();
  if (s->scm && !osp_app_scm_start()) { return FALSE; }
  for (UINT32 p = 0U; p < s->passes; p++) {
    if (s->pause_pass != NO_PAUSE && p == s->pause_pass) { osp_app_scm_pause(TRUE); }
    osp_app_step(osp_ct());
    osp_now_us += osp_p.cycle_us;
  }
  return TRUE;
}

static void log_line(const char *line) { fprintf(stderr, "  log %u: %s\n", osp_now_us, line); }

int osp_frames_run(const char *outdir)
{
  UINT32 errs = 0U;
  osp_log_hook = log_line;
  memcpy(gold_scm_udid, UDID_SCM, OSP_UDID_LEN);
  gold_scm_udid_known = TRUE;
  for (UINT8 i = 0U; i < GOLD_SCEN_N; i++) {
    UINT32 before = gold_cap_n;
    UINT32 e0 = osp_err_count;
    if (!run_scenario(i)) { fprintf(stderr, "scenario %s failed\n", SCEN[i].name); return 1; }
    fprintf(stderr, "scenario %s: %u frames, %u stack errors\n", SCEN[i].name,
            gold_cap_n - before, osp_err_count - e0);
    errs += osp_err_count - e0;
  }
  if (!gold_write_all(outdir)) { fprintf(stderr, "writing golden files failed\n"); return 1; }
  printf("frames: %u captured, %u stack errors\n", gold_cap_n, errs);
  return 0;
}
