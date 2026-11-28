/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * peer_sapl.c - safety application callbacks of the openSAFETY 1.4 reference peer.
 *
 * Purpose: the SAPL_* functions the 1.4 stack calls: error signalling, the SN parameter checksum
 * check and switch-to-OPERATIONAL hooks, and the SCM callbacks (UDID mismatch, SN fail, status).
 * The peer commissions the parameter checksum domain (1018h sub 6) as a stand-in and does not
 * recompute the SOD CRC32; it accepts it (README, "What the peer does not do").
 * Test peer only.
 */
#include <stdarg.h>
#include <stdio.h>

#include "peer.h"

osp_log_fn osp_log_hook;
UINT32 osp_err_count;

/** Printf-style log through the hook (stderr in the binary, a buffer in tests). */
void osp_log(const char *fmt, ...)
{
  char line[256];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(line, sizeof(line), fmt, ap);
  va_end(ap);
  if (osp_log_hook != NULL) {
    osp_log_hook(line);
  }
}

void SAPL_SERR_SignalErrorClbk(BYTE_B_INSTNUM_ UINT16 w_errorCode, UINT32 dw_addInfo)
{
  osp_err_count++;
  osp_log("serr inst=%u code=0x%04X info=0x%08X", (unsigned)B_INSTNUM_ w_errorCode, dw_addInfo);
}

static BOOLEAN pend_chk[EPLS_cfg_MAX_INSTANCES], pend_op[EPLS_cfg_MAX_INSTANCES];

void SAPL_SNMTS_CalcParamChkSumClbk(BYTE_B_INSTNUM)
{
  pend_chk[B_INSTNUMidx] = TRUE;   /* answered from osp_sapl_poll(), not inside the callback */
}

void SAPL_SNMTS_SwitchToOpReqClbk(BYTE_B_INSTNUM)
{
  pend_op[B_INSTNUMidx] = TRUE;
}

/**
 * Answers the stack's pending requests: the parameter checksum check and the switch to
 * OPERATIONAL. Reason: the stack expects the answer after the callback has returned.
 * The checksum domain is commissioned; the SOD CRC32 is not recomputed here (README).
 */
void osp_sapl_poll(void)
{
  for (UINT8 i = 0U; i < EPLS_cfg_MAX_INSTANCES; i++) {
    if (pend_chk[i]) {
      pend_chk[i] = FALSE;
      (void)SNMTS_PassParamChkSumValid(i, TRUE);
    }
    if (pend_op[i]) {
      pend_op[i] = FALSE;
      (void)SNMTS_EnterOpState(i, TRUE, 0U, 0U);
    }
  }
}

void SAPL_SNMTS_ErrorAckClbk(BYTE_B_INSTNUM_ UINT8 b_errorGroup, UINT8 b_errorCode)
{
  osp_log("sn-ack inst=%u group=%u code=%u", (unsigned)B_INSTNUM_ b_errorGroup, b_errorCode);
}

BOOLEAN SAPL_SNMTS_ParameterSetProcessed(BYTE_B_INSTNUM) { return TRUE; }

void SAPL_ScmUdidMismatchClbk(UINT16 w_sadr, const UINT8 *pa_newUdid, UINT16 w_hdl)
{
  /* Reason: a mismatch is an operator decision; the peer logs it and does not acknowledge, so
   * OST-IOP-53 (negative interop) sees the SN stay out of the domain. */
  osp_log("udid-mismatch sadr=%u new=%02X%02X%02X%02X%02X%02X hdl=%u", w_sadr, pa_newUdid[0],
          pa_newUdid[1], pa_newUdid[2], pa_newUdid[3], pa_newUdid[4], pa_newUdid[5], w_hdl);
}

void SAPL_ScmSnFailClbk(UINT16 w_sadr, UINT8 b_errGroup, UINT8 b_errCode, UINT16 w_hdl)
{
  osp_log("sn-fail sadr=%u group=%u code=%u", w_sadr, b_errGroup, b_errCode);
  (void)SCM_SnFailAck(w_hdl, b_errGroup, b_errCode);
}

void SAPL_ScmNodeStatusChangedClbk(UINT16 w_sadr, UINT8 b_oldStatus, UINT8 b_newStatus)
{
  osp_log("scm-status sadr=%u %u->%u", w_sadr, b_oldStatus, b_newStatus);
}

BOOLEAN SAPL_ScmRevisionNumberClbk(UINT16 w_sadr, UINT32 dw_expRevNum, UINT32 dw_recRevNum)
{
  osp_log("scm-rev sadr=%u expected=%u received=%u", w_sadr, dw_expRevNum, dw_recRevNum);
  return (BOOLEAN)(dw_expRevNum == dw_recRevNum);
}

BOOLEAN SAPL_ScmProcessSn(UINT16 const w_sadr) { return (BOOLEAN)(w_sadr != 0U); }
