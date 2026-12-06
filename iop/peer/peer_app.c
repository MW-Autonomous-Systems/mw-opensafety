/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * peer_app.c - application loop of the openSAFETY 1.4 reference peer.
 *
 * Purpose: feeds frames to the 1.4 stack, runs its cyclic functions (SNMTS_TimerCheck,
 * SPDO_BuildTxSpdo, SPDO_CheckRxTimeout, SCM_Trigger), keeps the CMD/STS payload records, and
 * routes frames between instances in this process and the UDP links. The peer pass is driven by
 * osp_app_step() with a consecutive time ct in CT ticks (100 us), so a test controls the clock.
 * Test peer only.
 */
#include <string.h>

#include "peer.h"
#include "SNMTMapi.h"
#include "SSDOCapi.h"

#define ID_SPDO_MASK 0x38U       /* 6 bit ID: 110xxx is an SPDO (SPDOint.h 0x30/0x32/0x34) */
#define ID_SPDO 0x30U
#define ID_DIR_MASK 0x39U        /* SSCprocess.c SSC_k_MAJ_MSK_DIR */
#define ID_SNMT_RESP 0x29U
#define ID_SSDO_RESP 0x39U
#define RXQ_LEN 32U              /* queued received frames */
#define SSC_BUSY_LIMIT 64U       /* max SSC continue calls per pass before a fault is logged */
#define FREE_FRMS 2U             /* management frames the stack may send per pass */
#define SEQ_START 0U

osp_remote_t osp_remote[OSP_MAX_LINKS];
UINT32 osp_remote_n;
BOOLEAN osp_scm_local;
osp_node_t osp_node[EPLS_cfg_MAX_INSTANCES];
UINT32 osp_now_us;
osp_rx_hook osp_rx_trace;

typedef struct { UINT8 inst; UINT16 len; UINT8 data[OSP_MAX_FRAME]; } rxq_t;
static rxq_t rxq[RXQ_LEN];
static UINT32 rxq_head, rxq_tail;
static BOOLEAN ssc_busy;
static UINT8 ssc_inst;
static BOOLEAN scm_on;
static UINT32 last_build_us[EPLS_cfg_MAX_INSTANCES];
static BOOLEAN built_once[EPLS_cfg_MAX_INSTANCES];

static BOOLEAN is_spdo(UINT8 id) { return (BOOLEAN)((id & ID_SPDO_MASK) == ID_SPDO); }
static BOOLEAN is_resp(UINT8 id)
{
  return (BOOLEAN)((id & ID_DIR_MASK) == ID_SNMT_RESP || (id & ID_DIR_MASK) == ID_SSDO_RESP);
}
static BOOLEAN is_sn(UINT8 i)
{
  return (BOOLEAN)(osp_node[i].used &&
                   (osp_node[i].kind == OSP_KIND_DEVICE || osp_node[i].kind == OSP_KIND_CONTROLLER));
}

UINT32 osp_ct(void) { return osp_now_us / OSP_CT_TICK_US; }

osp_dest_t osp_app_dest(UINT8 src, const UINT8 *f)
{
  osp_dest_t d = { FALSE, OSP_NO_INST, -1, FALSE };
  UINT8 id = osp_frame_id(f);
  UINT16 adr = osp_frame_adr(f);
  if (is_spdo(id)) {
    if (osp_node[src].spdo_peer != OSP_NO_INST) {
      d.local = TRUE; d.inst = osp_node[src].spdo_peer; d.valid = TRUE;
    } else {
      d.link = osp_node[src].link; d.valid = (BOOLEAN)(d.link >= 0);
    }
  } else if (is_resp(id)) {
    if (osp_scm_local) {
      d.local = TRUE; d.inst = OSP_INST_SCM; d.valid = TRUE;
    } else {
      d.link = osp_node[src].link; d.valid = (BOOLEAN)(d.link >= 0);
    }
  } else {   /* request from the SCM: ADR is the SADR of the addressed SN */
    for (UINT8 i = 1U; i < EPLS_cfg_MAX_INSTANCES && !d.valid; i++) {
      /* Reason: the local SN of a device link has a UDP link too (its SPDO partner is the
       * remote DEVICE), so "link < 0" alone left it unreachable for SNMT and SSDO requests. */
      if (is_sn(i) && osp_node[i].sadr == adr &&
          (osp_node[i].link < 0 || osp_node[i].kind == OSP_KIND_CONTROLLER)) {
        d.local = TRUE; d.inst = i; d.valid = TRUE;
      }
    }
    for (UINT32 r = 0U; r < osp_remote_n && !d.valid; r++) {
      if (osp_remote[r].sadr == adr) { d.link = osp_remote[r].link; d.valid = TRUE; }
    }
  }
  return d;
}

UINT8 osp_app_rx_inst(int link, const UINT8 *f)
{
  UINT8 id = osp_frame_id(f);
  UINT16 adr = osp_frame_adr(f);
  if (is_resp(id)) {
    return osp_scm_local ? OSP_INST_SCM : OSP_NO_INST;
  }
  for (UINT8 i = 1U; i < EPLS_cfg_MAX_INSTANCES; i++) {
    if (!is_sn(i)) { continue; }
    if (is_spdo(id) ? (osp_node[i].link == link) : (osp_node[i].sadr == adr)) { return i; }
  }
  return OSP_NO_INST;
}

/** Queues a frame for the stack; dropped with a log line when the queue is full. */
void osp_app_queue_rx(UINT8 inst, const UINT8 *f, UINT16 len)
{
  UINT32 next = (rxq_head + 1U) % RXQ_LEN;
  if (next == rxq_tail || len > OSP_MAX_FRAME) {
    osp_log("rx queue full or frame too long (%u), dropped", len);
    return;
  }
  rxq[rxq_head].inst = inst;
  rxq[rxq_head].len = len;
  memcpy(rxq[rxq_head].data, f, len);
  rxq_head = next;
}

/** Initialises the stack and puts every SN instance to PRE-OPERATIONAL. */
void osp_app_init(void)
{
  rxq_head = rxq_tail = 0U;
  memset(built_once, 0, sizeof(built_once));
  ssc_busy = FALSE;
  scm_on = FALSE;
  if (!SSC_InitAll()) {
    osp_log("SSC_InitAll failed");
    return;
  }
  osp_scm_list_apply();
  for (UINT8 i = 0U; i < EPLS_cfg_MAX_INSTANCES; i++) {
    if (osp_node[i].used && !SNMTS_PerformTransPreOp(i, osp_ct())) {
      osp_log("SNMTS_PerformTransPreOp failed inst=%u", i);
    }
  }
}

/** Starts the SCM configuration of all listed SNs (instance 0). Returns FALSE on failure. */
BOOLEAN osp_app_scm_start(void)
{
  scm_on = SCM_Activate();
  if (!scm_on) { osp_log("SCM_Activate failed"); }
  return scm_on;
}

/** Pauses (TRUE) or resumes (FALSE) the SCM trigger; frames to the SCM are still processed. */
void osp_app_scm_pause(BOOLEAN pause) { scm_on = (BOOLEAN)!pause; }

static BOOLEAN sn_operational(UINT8 inst)
{
  SNMTS_t_SN_STATE_MAIN st = SNMTS_k_ST_INITIALIZATION;
  return (BOOLEAN)(SNMTS_GetSnState(inst, &st) && st == SNMTS_k_ST_OPERATIONAL);
}

/** One received frame to the stack: SPDO to the SPDO unit, SNMT/SSDO to the SSC. */
static void deliver(UINT32 ct, rxq_t *q)
{
  SNMTS_t_SN_STATE_MAIN st = SNMTS_k_ST_INITIALIZATION;
  if (osp_rx_trace != NULL) { osp_rx_trace(q->inst, q->data, q->len); }
  (void)SNMTS_GetSnState(q->inst, &st);
  if (is_spdo(osp_frame_id(q->data))) {
    if (st == SNMTS_k_ST_OPERATIONAL) { SPDO_ProcessRxSpdo(q->inst, ct, q->data, q->len); }
  } else if (st != SNMTS_k_ST_INITIALIZATION) {
    ssc_inst = q->inst;
    ssc_busy = (BOOLEAN)(SSC_ProcessSNMTSSDOFrame(q->inst, ct, q->data, q->len) == SSC_k_BUSY);
  }
}

static void drain_rx(UINT32 ct)
{
  UINT32 guard = 0U;
  while (ssc_busy && guard < SSC_BUSY_LIMIT) {
    ssc_busy = (BOOLEAN)(SSC_ProcessSNMTSSDOFrame(ssc_inst, ct, NULL, 0U) == SSC_k_BUSY);
    guard++;
  }
  while (!ssc_busy && rxq_tail != rxq_head) {
    rxq_t *q = &rxq[rxq_tail];
    deliver(ct, q);
    rxq_tail = (rxq_tail + 1U) % RXQ_LEN;
  }
}

/** Fills the Tx record of an SN and lets the stack build its SPDO; seq counts built frames. */
static void produce(UINT8 inst, UINT32 ct)
{
  osp_rec_t *r = &osp_rec[inst];
  UINT8 left = 1U;
  UINT8 *seq = (osp_node[inst].kind == OSP_KIND_DEVICE) ? &r->sts.seq : &r->cmd.seq;
  UINT8 before = *seq;
  if (built_once[inst] && (osp_now_us - last_build_us[inst]) < osp_p.spdo_period_us) {
    return;   /* Reason: the refresh prescale counts calls, so the call rate is the SPDO rate */
  }
  built_once[inst] = TRUE;
  last_build_us[inst] = osp_now_us;
  if (osp_node[inst].kind == OSP_KIND_DEVICE) {
    r->sts.device_id = osp_p.device_id; r->sts.install = osp_p.install_code;
    r->sts.state = osp_p.sts_state; r->sts.fault = osp_p.sts_fault; r->sts.echo = r->cmd.seq;
  } else {
    r->cmd.device_id = osp_p.device_id; r->cmd.install = osp_p.install_code;
    r->cmd.flags = osp_p.cmd_flags;
  }
  *seq = (UINT8)(before + 1U);
  /* Reason: ct_hi, the last payload byte, is the high byte of the frame CT (sub frame splice). */
  r->sts.ct_hi = (UINT8)(ct >> 8);
  r->cmd.ct_hi = (UINT8)(ct >> 8);
  SPDO_BuildTxSpdo(inst, ct, &left);
  if (left != 0U) { *seq = before; }   /* no frame left the stack: do not burn a number */
}

static UINT8 last_rx_seq[EPLS_cfg_MAX_INSTANCES];
static BOOLEAN rx_seen[EPLS_cfg_MAX_INSTANCES];

/**
 * Logs a line each time the Rx SPDO record of an SN changed its sequence byte: the log
 * is how the interoperation tests see which frames the 1.4 stack accepted and what payload it
 * took ("rx-spdo inst seq device install a b"; a, b = flags/0 for CMD, state/fault for STS).
 */
static void log_rx_record(UINT8 i)
{
  const osp_rec_t *r = &osp_rec[i];
  BOOLEAN device = (BOOLEAN)(osp_node[i].kind == OSP_KIND_DEVICE);   /* Rx CMD, else Rx STS */
  UINT8 seq = device ? r->cmd.seq : r->sts.seq;
  if (rx_seen[i] && seq == last_rx_seq[i]) { return; }
  rx_seen[i] = TRUE;
  last_rx_seq[i] = seq;
  if (device) {
    osp_log("rx-spdo inst=%u seq=%u device=%04X install=%08X a=%02X b=0", i, seq,
            r->cmd.device_id, r->cmd.install, r->cmd.flags);
  } else {
    osp_log("rx-spdo inst=%u seq=%u device=%04X install=%08X a=%02X b=%04X", i, seq,
            r->sts.device_id, r->sts.install, r->sts.state, r->sts.fault);
  }
}

/** One peer pass at consecutive time ct (CT ticks). */
void osp_app_step(UINT32 ct)
{
  UINT8 free_frms = FREE_FRMS;
  drain_rx(ct);
  osp_sapl_poll();
  for (UINT8 i = 1U; i < EPLS_cfg_MAX_INSTANCES; i++) {
    if (!is_sn(i)) { continue; }
    free_frms = FREE_FRMS;
    SNMTS_TimerCheck(i, ct, &free_frms);
    if (sn_operational(i)) {
      produce(i, ct);
      SPDO_CheckRxTimeout(i, ct);
      log_rx_record(i);
    }
  }
  if (scm_on) {
    /* Reason: the SNMT master and SSDO client run their response timeouts and retries only
     * when the application calls their build functions (SNMTMapi.h, SSDOCapi.h). */
    free_frms = FREE_FRMS;
    SNMTM_BuildRequest(ct, &free_frms);
    free_frms = FREE_FRMS;
    SSDOC_BuildRequest(ct, &free_frms);
    free_frms = FREE_FRMS;
    SCM_Trigger(ct, &free_frms);
  }
}
