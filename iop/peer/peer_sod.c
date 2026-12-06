/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * peer_sod.c - safe object dictionary (SOD) tables of the openSAFETY 1.4 reference peer.
 *
 * Purpose: builds the SOD of every instance at start-up (the 1.4 stack wants a sorted table of
 * SOD_t_OBJECT per instance, SAPL_ps_OD): the mandatory communication objects, one Rx and one
 * Tx SPDO (1400h/1800h, 1C00h/C000h), and the example's data objects 6000h (CMD record, 5
 * entries) and 6100h (STS record, 7 entries) of. Instance 0 is the SCM node and also
 * carries the SCM lists (C400h SADR-DVI list, CC00h SADR-UDID list, 1201h, 1202h, 101Bh).
 * Test peer only.
 */
#include <string.h>

#include "peer.h"

#define OD_MAX 512U                  /* entries per instance, incl. the end marker */
#define MAP_MAX SPDO_cfg_MAX_RX_SPDO_MAPP_ENTRIES
#define NUM_ERR_CTR 13U              /* 1004h entries, SERR common counters, spec 5.6.4.2 */
#define PARAM_DL_LEN 64U             /* 101Ah buffer, bytes */
#define LEN_BITS 8U
#define IDX_CMD 0x6000U
#define IDX_STS 0x6100U
#define IDX_RX_COMM 0x1400U
#define IDX_RX_MAP 0x1800U
#define IDX_TX_COMM 0x1C00U
#define IDX_TX_MAP 0xC000U
#define IDX_SCM_LIST 0xC400U
#define IDX_UDID_LIST 0xCC00U
#define SPDO_NO_MAIN 1U              /* TxSPDO number of the main SADR */

#define CONS SOD_k_ATTR_RO_CONST
#define RO SOD_k_ATTR_RO
#define WO SOD_k_ATTR_WO
#define RW SOD_k_ATTR_RW
#define CRC SOD_k_ATTR_CRC
#define PDO SOD_k_ATTR_PDO_MAP
#define BEFWR SOD_k_ATTR_BEF_WR

/* Live values and defaults of one instance, same shape for both. */
typedef struct {
  UINT8 err_reg;
  UINT32 guard; UINT8 life; UINT32 preop; UINT8 retries;
  UINT32 vendor, product, rev, serial, fwcrc, ts;
  UINT8 chk[OSP_RESP_CHK_LEN];
  UINT8 udid[OSP_UDID_LEN];
  UINT8 dl[PARAM_DL_LEN];
  UINT16 sdn, scm_sadr; INT8 ctb; UINT8 scm_udid[OSP_UDID_LEN];
  UINT16 rx_sadr; UINT32 rx_sct; UINT8 rx_consec; UINT32 rx_dtreq, rx_dsync;
  UINT16 rx_minsync, rx_maxsync, rx_minspdo, rx_maxspdo, rx_best; UINT32 rx_treqcyc;
  UINT16 rx_txno;
  UINT8 rxm_n; UINT32 rxm[MAP_MAX];
  UINT16 tx_sadr, tx_presc; UINT8 tx_ntres;
  UINT8 txm_n; UINT32 txm[MAP_MAX];
  UINT32 snmt_to, ssdo_to; UINT8 snmt_re, ssdo_re;
  UINT8 cfg_mode;
} sod_vals_t;

/* Domain / octet string objects need an actual-length record next to the bytes. */
typedef struct {
  SOD_t_ACT_LEN_PTR_DATA chk, udid, dl, scm_udid;
} sod_act_t;

/* SCM-only list rows (C400h + n, CC00h + sadr). */
typedef struct {
  UINT16 sadr; UINT32 vendor, product, rev, sum; UINT8 status; UINT32 ts; UINT16 maxpl;
  UINT32 poll, plen; UINT8 chk[OSP_RESP_CHK_LEN], rchk[OSP_RESP_CHK_LEN];
  UINT8 pset[PARAM_DL_LEN]; UINT8 udid[OSP_UDID_LEN];
  SOD_t_ACT_LEN_PTR_DATA a_chk, a_rchk, a_pset, a_udid;
} sod_row_t;

static sod_vals_t act[EPLS_cfg_MAX_INSTANCES], def[EPLS_cfg_MAX_INSTANCES];
static sod_act_t actl[EPLS_cfg_MAX_INSTANCES], defl[EPLS_cfg_MAX_INSTANCES];
static sod_row_t row[SCM_cfg_MAX_NUM_OF_NODES + 1U];
static UINT8 udid_tab[SCM_cfg_MAX_SADR_VALUE + 1U][OSP_UDID_LEN];
static SOD_t_ACT_LEN_PTR_DATA udid_act[SCM_cfg_MAX_SADR_VALUE + 1U];
static UINT8 noe[256];
static SOD_t_OBJECT od[EPLS_cfg_MAX_INSTANCES][OD_MAX];
static UINT32 od_n[EPLS_cfg_MAX_INSTANCES];
const SOD_t_OBJECT *const SAPL_ps_OD[EPLS_cfg_MAX_INSTANCES] = {
  od[0], od[1], od[2], od[3], od[4], od[5], od[6], od[7] };

osp_rec_t osp_rec[EPLS_cfg_MAX_INSTANCES];

/** Reason: range objects are {low, high} pairs of the object's own type. */
static const UINT16 RG_U16_0_1023[2] = { 0U, 1023U };
static const UINT16 RG_U16_1_1023[2] = { 1U, 1023U };
static const UINT16 RG_U16_1_32767[2] = { 1U, 32767U };
static const UINT8 RG_U8_1_63[2] = { 1U, 63U };
static const UINT8 RG_U8_1_255[2] = { 1U, 255U };
static const UINT8 RG_U8_0_7[2] = { 0U, (UINT8)MAP_MAX };

/** Appends one SOD entry to instance i (entries must be added in ascending index/sub order). */
static void add(UINT8 i, UINT16 idx, UINT8 sub, UINT16 attr, EPLS_t_DATATYPE t, UINT32 len,
                const void *defv, void *data, const void *range)
{
  SOD_t_OBJECT *o = &od[i][od_n[i]];
  od_n[i]++;
  o->w_index = idx;
  o->b_subIndex = sub;
  o->s_attr.w_attr = attr;
  o->s_attr.e_dataType = t;
  o->s_attr.dw_objLen = len;
  o->s_attr.pv_defValue = defv;
  o->pv_objData = data;
  o->pv_range = range;
  o->pf_clbk = SOD_k_NO_CALLBACK;
}

/** Sub-index 0: constant "number of entries". */
static void add_n(UINT8 i, UINT16 idx, UINT8 n)
{
  noe[n] = n;
  add(i, idx, 0U, CONS, EPLS_k_UINT8, 1U, &noe[n], &noe[n], NULL);
}

#define U8_(i, idx, sub, a, f, rg) \
  add(i, idx, sub, a, EPLS_k_UINT8, 1U, &def[i].f, &act[i].f, rg)
#define U16_(i, idx, sub, a, f, rg) \
  add(i, idx, sub, a, EPLS_k_UINT16, 2U, &def[i].f, &act[i].f, rg)
#define U32_(i, idx, sub, a, f, rg) \
  add(i, idx, sub, a, EPLS_k_UINT32, 4U, &def[i].f, &act[i].f, rg)

/** Fills the actual-length records and sets the defaults of instance i. */
static void set_defaults(UINT8 i)
{
  const osp_node_t *n = &osp_node[i];
  sod_vals_t *d = &def[i];
  memset(d, 0, sizeof(*d));
  d->guard = osp_p.guard_time; d->life = osp_p.life_factor;
  d->preop = osp_p.preop_signal; d->retries = osp_p.preop_retries;
  d->vendor = osp_p.vendor_id; d->product = osp_p.product_code; d->rev = osp_p.revision;
  d->serial = n->serial; d->ts = osp_p.param_timestamp;
  memcpy(d->udid, n->udid, OSP_UDID_LEN);
  d->sdn = osp_p.sdn; d->scm_sadr = n->scm_sadr; d->ctb = OSP_CTB_100US;
  memcpy(d->scm_udid, n->scm_udid, OSP_UDID_LEN);
  d->rx_sadr = n->peer_sadr; d->rx_sct = osp_p.sct; d->rx_consec = osp_p.consec_treq;
  d->rx_dtreq = osp_p.delay_treq; d->rx_dsync = osp_p.delay_sync;
  d->rx_minsync = osp_p.min_sync_delay; d->rx_maxsync = osp_p.max_sync_delay;
  d->rx_minspdo = osp_p.min_spdo_delay; d->rx_maxspdo = osp_p.max_spdo_delay;
  d->rx_best = osp_p.best_tres_delay; d->rx_treqcyc = osp_p.treq_cycle; d->rx_txno = SPDO_NO_MAIN;
  d->tx_sadr = OSP_NO_SADR; d->tx_presc = osp_p.refresh_prescale; d->tx_ntres = osp_p.num_tres;
  d->snmt_to = osp_p.snmt_timeout; d->ssdo_to = osp_p.ssdo_timeout;
  d->snmt_re = osp_p.snmt_retries; d->ssdo_re = osp_p.ssdo_retries; d->cfg_mode = 0U;
  /* Parameter checksum domain: timestamp then one CRC32 word (little endian), commissioned. */
  memcpy(&d->chk[0], &osp_p.param_timestamp, sizeof(UINT32));
  memcpy(&d->chk[sizeof(UINT32)], &osp_p.param_crc, sizeof(UINT32));
  actl[i].chk.dw_actLen = OSP_RESP_CHK_LEN; actl[i].chk.pv_objData = act[i].chk;
  actl[i].udid.dw_actLen = OSP_UDID_LEN; actl[i].udid.pv_objData = act[i].udid;
  actl[i].dl.dw_actLen = 0U; actl[i].dl.pv_objData = act[i].dl;
  actl[i].scm_udid.dw_actLen = OSP_UDID_LEN; actl[i].scm_udid.pv_objData = act[i].scm_udid;
  defl[i] = actl[i];
}

#define MAPE(idx, sub, bits) \
  (((UINT32)(idx) << 16) | ((UINT32)(sub) << LEN_BITS) | (UINT32)(bits))
#define B(n) ((n) * LEN_BITS)

/** Mapping entries: CMD (5) and STS (7) records, mapped by kind (spec 5.6.4.5, 5.6.4.6). */
static void set_maps(UINT8 i)
{
  const UINT32 cmd[5] = { MAPE(IDX_CMD, 1, B(2)), MAPE(IDX_CMD, 2, B(1)), MAPE(IDX_CMD, 3, B(4)),
                         MAPE(IDX_CMD, 4, B(1)), MAPE(IDX_CMD, 5, B(1)) };
  const UINT32 sts[7] = { MAPE(IDX_STS, 1, B(2)), MAPE(IDX_STS, 2, B(4)), MAPE(IDX_STS, 3, B(1)),
                         MAPE(IDX_STS, 4, B(2)), MAPE(IDX_STS, 5, B(1)), MAPE(IDX_STS, 6, B(1)),
                         MAPE(IDX_STS, 7, B(1)) };
  sod_vals_t *d = &def[i];
  if (osp_node[i].kind == OSP_KIND_DEVICE) {        /* Rx CMD, Tx STS */
    d->rxm_n = 5U; memcpy(d->rxm, cmd, sizeof(cmd));
    d->txm_n = 7U; memcpy(d->txm, sts, sizeof(sts));
  } else if (osp_node[i].kind == OSP_KIND_CONTROLLER) {  /* Tx CMD, Rx STS */
    d->txm_n = 5U; memcpy(d->txm, cmd, sizeof(cmd));
    d->rxm_n = 7U; memcpy(d->rxm, sts, sizeof(sts));
  }
}

/** Common communication objects 1001h to 101Ah. */
static void build_comm(UINT8 i)
{
  static const EPLS_t_DATATYPE u32 = EPLS_k_UINT32;
  add(i, 0x1001U, 0U, RO, EPLS_k_UINT8, 1U, NULL, &act[i].err_reg, NULL);
  add_n(i, 0x1004U, NUM_ERR_CTR);
  for (UINT8 s = 1U; s <= NUM_ERR_CTR; s++) {
    add(i, 0x1004U, s, RO, u32, 4U, NULL, &SERR_aadwCommonEvtCtr[i][s - 1U], NULL);
  }
  add_n(i, 0x100CU, 2U);
  U32_(i, 0x100CU, 1U, RW | CRC, guard, NULL);
  U8_(i, 0x100CU, 2U, RW | CRC, life, RG_U8_1_255);
  U32_(i, 0x100DU, 0U, RW, preop, NULL);
  U8_(i, 0x100EU, 0U, RW, retries, NULL);
  add_n(i, 0x1018U, 7U);
  U32_(i, 0x1018U, 1U, RO, vendor, NULL);
  U32_(i, 0x1018U, 2U, RO, product, NULL);
  U32_(i, 0x1018U, 3U, RO, rev, NULL);
  U32_(i, 0x1018U, 4U, RO, serial, NULL);
  U32_(i, 0x1018U, 5U, RO, fwcrc, NULL);
  add(i, 0x1018U, 6U, RW, EPLS_k_DOMAIN, OSP_RESP_CHK_LEN, def[i].chk, &actl[i].chk, NULL);
  U32_(i, 0x1018U, 7U, RO, ts, NULL);
  add(i, 0x1019U, 0U, CONS, EPLS_k_OCTET_STRING, OSP_UDID_LEN, def[i].udid, &actl[i].udid, NULL);
  add(i, 0x101AU, 0U, WO, EPLS_k_DOMAIN, PARAM_DL_LEN, NULL, &actl[i].dl, NULL);
  if (osp_node[i].kind == OSP_KIND_SCM) {
    add_n(i, 0x101BU, 1U);
    U8_(i, 0x101BU, 1U, RW, cfg_mode, NULL);
  }
}

/** 1200h common parameters, 1201h/1202h (SCM), SPDO parameter objects. */
static void build_spdo(UINT8 i)
{
  add_n(i, 0x1200U, 4U);
  U16_(i, 0x1200U, 1U, RO, sdn, RG_U16_0_1023);
  U16_(i, 0x1200U, 2U, RO, scm_sadr, RG_U16_0_1023);
  add(i, 0x1200U, 3U, RW | CRC, EPLS_k_INT8, 1U, &def[i].ctb, &act[i].ctb, NULL);
  add(i, 0x1200U, 4U, RW, EPLS_k_OCTET_STRING, OSP_UDID_LEN, def[i].scm_udid,
      &actl[i].scm_udid, NULL);
  if (osp_node[i].kind == OSP_KIND_SCM) {
    add_n(i, 0x1201U, 2U);
    U32_(i, 0x1201U, 1U, RW, ssdo_to, NULL);
    U8_(i, 0x1201U, 2U, RW, ssdo_re, NULL);
    add_n(i, 0x1202U, 2U);
    U32_(i, 0x1202U, 1U, RW, snmt_to, NULL);
    U8_(i, 0x1202U, 2U, RW, snmt_re, NULL);
  }
  add_n(i, IDX_RX_COMM, 12U);
  U16_(i, IDX_RX_COMM, 1U, RW | CRC, rx_sadr, RG_U16_0_1023);
  U32_(i, IDX_RX_COMM, 2U, RW | CRC, rx_sct, NULL);
  U8_(i, IDX_RX_COMM, 3U, RW | CRC, rx_consec, RG_U8_1_63);
  U32_(i, IDX_RX_COMM, 4U, RW | CRC, rx_dtreq, NULL);
  U32_(i, IDX_RX_COMM, 5U, RW | CRC, rx_dsync, NULL);
  U16_(i, IDX_RX_COMM, 6U, RW | CRC, rx_minsync, NULL);
  U16_(i, IDX_RX_COMM, 7U, RW | CRC, rx_maxsync, NULL);
  U16_(i, IDX_RX_COMM, 8U, RW | CRC, rx_minspdo, NULL);
  U16_(i, IDX_RX_COMM, 9U, RW | CRC, rx_maxspdo, NULL);
  U16_(i, IDX_RX_COMM, 10U, RW | CRC, rx_best, NULL);
  U32_(i, IDX_RX_COMM, 11U, RW | CRC, rx_treqcyc, NULL);
  U16_(i, IDX_RX_COMM, 12U, RW | CRC, rx_txno, RG_U16_1_1023);
}

/** Mapping objects: sub 0 count and MAP_MAX entries, with the stack's mapping callbacks. */
static void build_map(UINT8 i, UINT16 idx, UINT8 *cnt, UINT32 *ent, BOOLEAN rx)
{
  SOD_t_CLBK cb = rx ? SPDO_SOD_RxMappPara_CLBK : SPDO_SOD_TxMappPara_CLBK;
  UINT32 first = od_n[i];
  add(i, idx, 0U, RW | CRC | BEFWR, EPLS_k_UINT8, 1U, rx ? &def[i].rxm_n : &def[i].txm_n,
      cnt, RG_U8_0_7);
  for (UINT8 s = 1U; s <= MAP_MAX; s++) {
    add(i, idx, s, RW | CRC | BEFWR, EPLS_k_UINT32, 4U, &(rx ? def[i].rxm : def[i].txm)[s - 1U],
        &ent[s - 1U], NULL);
  }
  for (UINT32 k = first; k < od_n[i]; k++) {
    od[i][k].pf_clbk = cb;
  }
}

/** Data objects 6000h and 6100h: the writable side is the consumer (Rx), the read-only the Tx. */
static void build_data(UINT8 i)
{
  osp_rec_t *r = &osp_rec[i];
  UINT16 a5 = (osp_node[i].kind == OSP_KIND_DEVICE) ? (RW | PDO) : (RO | PDO);
  UINT16 a7 = (osp_node[i].kind == OSP_KIND_DEVICE) ? (RO | PDO) : (RW | PDO);
  /* Reason: a writable PDO object must carry a default (stack check SOD_k_ERR_NO_DEFAULT_VALUE);
   * the default is the example's safe image: CMD stop bit set, STS FFh/FFFFh. */
  static const UINT16 d_u16 = 0U, d_fault = 0xFFFFU;
  static const UINT8 d_u8 = 0U, d_stop = 0x02U, d_state = 0xFFU;
  static const UINT32 d_u32 = 0U;
  add_n(i, IDX_CMD, 5U);
  add(i, IDX_CMD, 1U, a5, EPLS_k_UINT16, 2U, &d_u16, &r->cmd.device_id, NULL);
  add(i, IDX_CMD, 2U, a5, EPLS_k_UINT8, 1U, &d_stop, &r->cmd.flags, NULL);
  add(i, IDX_CMD, 3U, a5, EPLS_k_UINT32, 4U, &d_u32, &r->cmd.install, NULL);
  add(i, IDX_CMD, 4U, a5, EPLS_k_UINT8, 1U, &d_u8, &r->cmd.seq, NULL);
  add(i, IDX_CMD, 5U, a5, EPLS_k_UINT8, 1U, &d_u8, &r->cmd.ct_hi, NULL);
  add_n(i, IDX_STS, 7U);
  add(i, IDX_STS, 1U, a7, EPLS_k_UINT16, 2U, &d_u16, &r->sts.device_id, NULL);
  add(i, IDX_STS, 2U, a7, EPLS_k_UINT32, 4U, &d_u32, &r->sts.install, NULL);
  add(i, IDX_STS, 3U, a7, EPLS_k_UINT8, 1U, &d_state, &r->sts.state, NULL);
  add(i, IDX_STS, 4U, a7, EPLS_k_UINT16, 2U, &d_fault, &r->sts.fault, NULL);
  add(i, IDX_STS, 5U, a7, EPLS_k_UINT8, 1U, &d_u8, &r->sts.echo, NULL);
  add(i, IDX_STS, 6U, a7, EPLS_k_UINT8, 1U, &d_u8, &r->sts.seq, NULL);
  add(i, IDX_STS, 7U, a7, EPLS_k_UINT8, 1U, &d_u8, &r->sts.ct_hi, NULL);
}

/** SCM lists: C400h + n SADR-DVI rows (sub 1..15), CC00h + sadr UDID rows. */
static void build_scm_rows(UINT8 i)
{
  for (UINT32 n = 0U; n < SCM_cfg_MAX_NUM_OF_NODES; n++) {
    sod_row_t *w = &row[n];
    UINT16 ix = (UINT16)(IDX_SCM_LIST + n);
    w->a_chk = (SOD_t_ACT_LEN_PTR_DATA){ OSP_RESP_CHK_LEN, w->chk };
    w->a_rchk = (SOD_t_ACT_LEN_PTR_DATA){ OSP_RESP_CHK_LEN, w->rchk };
    w->a_pset = (SOD_t_ACT_LEN_PTR_DATA){ 0U, w->pset };
    add_n(i, ix, 15U);
    add(i, ix, 1U, RW, EPLS_k_UINT16, 2U, NULL, &w->sadr, NULL);
    add(i, ix, 2U, RW, EPLS_k_UINT32, 4U, NULL, &w->vendor, NULL);
    add(i, ix, 3U, RW, EPLS_k_UINT32, 4U, NULL, &w->product, NULL);
    add(i, ix, 4U, RW, EPLS_k_UINT32, 4U, NULL, &w->rev, NULL);
    add(i, ix, 5U, RW, EPLS_k_UINT8, 1U, NULL, &w->status, NULL);
    add(i, ix, 6U, RW, EPLS_k_UINT32, 4U, NULL, &w->sum, NULL);
    add(i, ix, 7U, RW, EPLS_k_UINT32, 4U, NULL, &w->ts, NULL);
    add(i, ix, 8U, RW, EPLS_k_UINT16, 2U, NULL, &w->maxpl, NULL);
    add(i, ix, 9U, RW, EPLS_k_UINT32, 4U, NULL, &w->poll, NULL);
    add(i, ix, 10U, RW, EPLS_k_UINT32, 4U, NULL, &w->plen, NULL);
    add(i, ix, 11U, RW, EPLS_k_DOMAIN, PARAM_DL_LEN, NULL, &w->a_pset, NULL);
    add(i, ix, 14U, RW, EPLS_k_DOMAIN, OSP_RESP_CHK_LEN, NULL, &w->a_chk, NULL);
    add(i, ix, 15U, RW, EPLS_k_DOMAIN, OSP_RESP_CHK_LEN, NULL, &w->a_rchk, NULL);
  }
}

/** CC00h + sadr: the UDIDs the SCM expects for each SADR (one entry per SADR). */
static void build_udid_rows(UINT8 i)
{
  for (UINT32 sa = 1U; sa <= SCM_cfg_MAX_SADR_VALUE; sa++) {
    UINT16 ix = (UINT16)(IDX_UDID_LIST + sa);
    udid_act[sa] = (SOD_t_ACT_LEN_PTR_DATA){ OSP_UDID_LEN, udid_tab[sa] };
    add_n(i, ix, 1U);
    add(i, ix, 1U, RW, EPLS_k_OCTET_STRING, OSP_UDID_LEN, NULL, &udid_act[sa], NULL);
  }
}

static UINT16 pend_sadr[SCM_cfg_MAX_NUM_OF_NODES];
static UINT8 pend_udid[SCM_cfg_MAX_NUM_OF_NODES][OSP_UDID_LEN];

/** Registers SN number idx (0-based) for the SCM lists; applied by osp_scm_list_apply(). */
void osp_scm_list_add(UINT8 idx, UINT16 sadr, const UINT8 *udid)
{
  if (idx < SCM_cfg_MAX_NUM_OF_NODES) {
    pend_sadr[idx] = sadr;
    memcpy(pend_udid[idx], udid, OSP_UDID_LEN);
  }
}

/** Writes the registered SNs into the SCM rows: its SADR, UDID and expected checksum.
 * Reason: SOD_Init zeroes every object that has no default, so this runs after SSC_InitAll(). */
void osp_scm_list_apply(void)
{
  for (UINT32 n = 0U; n < SCM_cfg_MAX_NUM_OF_NODES; n++) {
    sod_row_t *w = &row[n];
    UINT16 sadr = pend_sadr[n];
    if (sadr == 0U) { continue; }
    w->sadr = sadr;
    w->vendor = osp_p.vendor_id; w->product = osp_p.product_code; w->rev = osp_p.revision;
    w->maxpl = osp_p.max_ssdo_payload; w->poll = osp_p.poll_interval;
    w->status = 0U; w->ts = osp_p.param_timestamp;
    memcpy(w->chk, &osp_p.param_timestamp, sizeof(UINT32));
    memcpy(&w->chk[sizeof(UINT32)], &osp_p.param_crc, sizeof(UINT32));
    w->a_chk.dw_actLen = OSP_RESP_CHK_LEN;
    w->a_rchk.dw_actLen = OSP_RESP_CHK_LEN;
    if (sadr <= SCM_cfg_MAX_SADR_VALUE) {
      memcpy(udid_tab[sadr], pend_udid[n], OSP_UDID_LEN);
    }
  }
}

/** Test hook: overrides the timestamp and CRC word the SCM expects for list row idx. */
void osp_scm_row_set(UINT8 idx, UINT32 ts, UINT32 crc)
{
  sod_row_t *w = &row[idx];
  w->ts = ts;
  memcpy(w->chk, &ts, sizeof(UINT32));
  memcpy(&w->chk[sizeof(UINT32)], &crc, sizeof(UINT32));
}

/** Test hook: the SCM sends this timestamp in SN_set_to_OP for list row idx (CRC domain kept). */
void osp_scm_row_ts(UINT8 idx, UINT32 ts) { row[idx].ts = ts; }

/** Test hook: the SCM expects the all-zero UDID for this SADR (it then asks the SN for it). */
void osp_scm_udid_clear(UINT16 sadr)
{
  if (sadr <= SCM_cfg_MAX_SADR_VALUE) {
    memset(udid_tab[sadr], 0, OSP_UDID_LEN);
  }
}

/** Builds the SOD tables of every active instance. Call before SSC_InitAll(). */
void osp_sod_build(void)
{
  for (UINT8 i = 0U; i < EPLS_cfg_MAX_INSTANCES; i++) {
    sod_vals_t *a = &act[i];
    od_n[i] = 0U;
    if (osp_node[i].kind == OSP_KIND_NONE) {
      osp_node[i].kind = OSP_KIND_CONTROLLER;   /* Reason: the stack inits all instances; idle ones */
      osp_node[i].used = FALSE;           /* get a valid SN table and are never started */
    }
    set_defaults(i);
    set_maps(i);
    build_comm(i);
    build_spdo(i);
    build_map(i, IDX_RX_MAP, &a->rxm_n, a->rxm, TRUE);
    add_n(i, IDX_TX_COMM, 3U);
    U16_(i, IDX_TX_COMM, 1U, RW | CRC, tx_sadr, RG_U16_0_1023);
    U16_(i, IDX_TX_COMM, 2U, RW | CRC, tx_presc, RG_U16_1_32767);
    U8_(i, IDX_TX_COMM, 3U, RW | CRC, tx_ntres, NULL);
    build_data(i);
    build_map(i, IDX_TX_MAP, &a->txm_n, a->txm, FALSE);
    if (osp_node[i].kind == OSP_KIND_SCM) {
      build_scm_rows(i);
      build_udid_rows(i);
    }
    add(i, SOD_k_END_OF_THE_OD, 0xFFU, 0U, EPLS_k_BOOLEAN, 1U, NULL, &noe[0], NULL);
    od[i][od_n[i] - 1U].s_attr.w_attr = 0U;
  }
}

/** Current SADR held by an instance: 1C00h sub 1 (the main TxSPDO address). */
UINT16 osp_sod_sadr(UINT8 inst) { return act[inst].tx_sadr; }
