/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * peer_hnf.c - Safety Hardware Near Firmware (SHNF) of the openSAFETY 1.4 reference peer.
 *
 * Purpose: the three things the 1.4 stack asks of its hardware layer: the openSAFETY CRCs (as
 * SHNF.h names them), the transmit memory blocks (SHNF_GetTxMemBlock / SHNF_MarkTxMemBlock), and
 * the connection-valid arrays. CRCs are the App. 1 reference algorithm (spec V1.5.0 Annex, line
 * 3340 of the text): MSB first, zero initial value passed by the stack, no final XOR.
 * Test peer only.
 */
#include "peer.h"

#define CRC8_POLY 0x2FU      /* x8+x5+x3+x2+x+1, spec Tab. 8, App. 1 c_poly1 */
#define CRC16_POLY_SLIM 0x5935U  /* x16+x14+x12+x11+x8+x5+x4+x2+1, Tab. 8, SLIM SSDO, c_poly3 */
#define CRC16_POLY_LONG 0x755BU  /* x16+x14+x13+x12+x10+x8+x6+x4+x3+x+1, Tab. 8, c_poly4 */
#define BITS_PER_BYTE 8U
#define MSB8 0x80U
#define MSB16 0x8000U
#define HDR_BYTE_ID 1U       /* ID is in byte 1 of sub frame one, bits 7..2 (SFSint.h) */
#define HDR_BYTE_LE 2U       /* LE byte of sub frame one */
#define ID_SHIFT 2U
#define ADR_HI_MASK 0x03U    /* ADR bits 8 and 9 sit in the low two bits of byte 1 */
#define ADR_HI_SHIFT 8U
#define LE_SHORT_MAX 8U      /* payload up to 8 byte: short frame (CRC-8) */
#define LEN_SHORT_ADD 11U    /* frame bytes = 2*LE + 11 for LE <= 8 (demo and spec 5.3) */
#define LEN_LONG_ADD 13U     /* frame bytes = 2*LE + 13 for LE > 8 */
#define SLIM_ID_MASK 0x3AU   /* SSDOS k_SERVICE_REQ_FAST */
#define SF1_HDR_BYTES 4U
#define SUB2_HDR 5U          /* sub frame two header bytes before the payload (SFSint.h) */
#define SHORT_TOTAL_MAX (2U * LE_SHORT_MAX + LEN_SHORT_ADD)   /* largest short frame, 27 bytes */

UINT32 SHNF_aaulConnValidBit[EPLS_cfg_MAX_INSTANCES][(SPDO_cfg_MAX_NO_RX_SPDO + 31) / 32];
UINT32 SHNF_aaulConnValidStatistic[EPLS_cfg_MAX_INSTANCES][SPDO_cfg_MAX_NO_RX_SPDO];

/** CRC-8 (App. 1 algorithm), polynomial `poly`. Args: poly, init, length, data. */
UINT8 osp_ref_crc8(UINT8 poly, UINT8 b_initCrc, INT32 l_subFrameLength, const void *pv_subFrame)
{
  const UINT8 *p = (const UINT8 *)pv_subFrame;
  UINT8 crc = b_initCrc;
  for (INT32 i = 0; i < l_subFrameLength; i++) {
    crc ^= p[i];
    for (UINT32 b = 0; b < BITS_PER_BYTE; b++) {
      crc = (UINT8)((crc & MSB8) ? (((UINT32)crc << 1) ^ poly) : ((UINT32)crc << 1));
    }
  }
  return crc;
}

/** CRC-16 (App. 1 algorithm), polynomial `poly`. Args: poly, init, length, data. */
UINT16 osp_ref_crc16(UINT16 poly, UINT16 init, INT32 len, const UINT8 *p)
{
  UINT16 crc = init;
  for (INT32 i = 0; i < len; i++) {
    crc ^= (UINT16)((UINT16)p[i] << BITS_PER_BYTE);
    for (UINT32 b = 0; b < BITS_PER_BYTE; b++) {
      crc = (UINT16)((crc & MSB16) ? (((UINT32)crc << 1) ^ poly) : ((UINT32)crc << 1));
    }
  }
  return crc;
}

/** CRC-8 for the short frames (SHNF_Crc8Calc maps here in 1.4 SHNF.h). */
UINT8 HNFiff_Crc8CalcSwp(UINT8 b_initCrc, INT32 l_subFrameLength, const void *pv_subFrame)
{
  return osp_ref_crc8(CRC8_POLY, b_initCrc, l_subFrameLength, pv_subFrame);
}

/** CRC-16 for SLIM SSDO frames (SHNF_Crc16CalcSlim maps here in 1.4 SHNF.h). */
UINT16 HNFiff_Crc16CalcSwp(UINT16 w_initCrc, INT32 l_subFrameLength, const void *pv_subFrame)
{
  return osp_ref_crc16(CRC16_POLY_SLIM, w_initCrc, l_subFrameLength, (const UINT8 *)pv_subFrame);
}

/** CRC-16 for all other long frames (SHNF_Crc16Calc maps here in 1.4 SHNF.h). */
UINT16 HNFiff_Crc16_755B_CalcSwp(UINT16 w_initCrc, INT32 l_subFrameLength,
                                 const void *pv_subFrame)
{
  return osp_ref_crc16(CRC16_POLY_LONG, w_initCrc, l_subFrameLength, (const UINT8 *)pv_subFrame);
}

/** Reason: a SLIM SSDO frame (ID 0x3A/0x3B) has no payload in sub frame two (SFSser.c). */
BOOLEAN osp_id_is_slim(UINT8 id) { return (BOOLEAN)((id & SLIM_ID_MASK) == SLIM_ID_MASK); }

UINT16 osp_frame_len(const UINT8 *f)
{
  UINT16 le = f[HDR_BYTE_LE];
  UINT16 crc = (le <= LE_SHORT_MAX) ? 1U : 2U;
  if (osp_id_is_slim(osp_frame_id(f))) {
    return (UINT16)(SF1_HDR_BYTES + le + crc + SUB2_HDR + crc);
  }
  return (UINT16)((le <= LE_SHORT_MAX) ? (2U * le + LEN_SHORT_ADD) : (2U * le + LEN_LONG_ADD));
}
UINT8 osp_frame_id(const UINT8 *f) { return (UINT8)(f[HDR_BYTE_ID] >> ID_SHIFT); }
UINT16 osp_frame_adr(const UINT8 *f)
{
  return (UINT16)(f[0] | ((UINT16)(f[HDR_BYTE_ID] & ADR_HI_MASK) << ADR_HI_SHIFT));
}

/* ---- transmit memory blocks -------------------------------------------------------------- */
static UINT8 pool[OSP_TX_POOL][OSP_MAX_FRAME];
static UINT16 pool_len[OSP_TX_POOL];
static BOOLEAN pool_slim[OSP_TX_POOL];
static UINT32 pool_next;
static osp_tx_fn tx_hook;

void osp_hnf_init(osp_tx_fn tx)
{
  tx_hook = tx;
  pool_next = 0;
}

UINT8 *SHNF_GetTxMemBlock(BYTE_B_INSTNUM_ UINT16 w_blockSize, SHNF_t_TEL_TYPE e_telType,
                          UINT16 w_txSpdoNum)
{
  UINT32 slot = pool_next % OSP_TX_POOL;
  (void)w_txSpdoNum;
  if (w_blockSize > OSP_MAX_FRAME) {
    return (UINT8 *)NULL;
  }
  pool_next++;
  pool_len[slot] = w_blockSize;
  pool_slim[slot] = (BOOLEAN)(e_telType == SHNF_k_SSDO_SLIM);
  return pool[slot];
}

/**
 * Reason: the stack builds a frame as sub frame TWO followed by sub frame ONE in the block
 * (1.4 demo SHNF note and the memory layout SFS_FrmSerialize writes); the wire carries sub
 * frame ONE first. The peer swaps the two parts before it sends. The split point follows from
 * the block size: LE = (size - 11) / 2 for a short frame, (size - 13) / 2 for a long one.
 */
static UINT16 wire_order(const UINT8 *blk, UINT16 total, BOOLEAN slim, UINT8 *out)
{
  UINT16 le;
  UINT16 crc;
  UINT16 sub2;
  if (slim) {   /* total = 9 + LE + 2 CRC bytes; the 8 bit CRC is used up to LE = 8 */
    crc = (total <= (SF1_HDR_BYTES + LE_SHORT_MAX + 1U + SUB2_HDR + 1U)) ? 1U : 2U;
    sub2 = (UINT16)(SUB2_HDR + crc);
  } else {
    le = (UINT16)((total <= SHORT_TOTAL_MAX) ? (total - LEN_SHORT_ADD) / 2U
                                             : (total - LEN_LONG_ADD) / 2U);
    crc = (le <= LE_SHORT_MAX) ? 1U : 2U;
    sub2 = (UINT16)(SUB2_HDR + le + crc);
  }
  memcpy(out, blk + sub2, (size_t)(total - sub2));
  memcpy(out + (total - sub2), blk, sub2);
  return total;
}

BOOLEAN SHNF_MarkTxMemBlock(BYTE_B_INSTNUM_ const UINT8 *pb_memBlock)
{
  UINT8 wire[OSP_MAX_FRAME];
  for (UINT32 s = 0; s < OSP_TX_POOL; s++) {
    if (pb_memBlock == pool[s]) {
      UINT16 n = wire_order(pool[s], pool_len[s], pool_slim[s], wire);
      if (tx_hook != NULL) {
        tx_hook(B_INSTNUM_ wire, n);
      }
      return TRUE;
    }
  }
  return FALSE;
}
