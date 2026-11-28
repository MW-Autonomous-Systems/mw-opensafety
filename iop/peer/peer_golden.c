/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * peer_golden.c - frame decoder for the golden files of the openSAFETY 1.4 reference peer.
 *
 * Purpose: turns a wire frame the 1.4 stack produced (sub frame ONE then sub frame TWO) into a
 * key and a one-line description naming every field, and checks both CRCs with the App. 1
 * algorithm (spec V1.5.0 Annex, Tab. 8). Field layout: SFSint.h of the 1.4 stack and spec 5.3.
 * Test peer only.
 */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "peer_golden.h"

#define SF1_ID 1U            /* byte of sub frame one holding ID (bits 7..2) and ADR 9..8 */
#define SF1_LE 2U
#define SF1_CT 3U
#define SF1_DATA 4U
#define SF1_HDR 4U
#define SF2_HDR 5U
#define LE_SHORT_MAX 8U
#define ID_SHIFT 2U
#define ADR_HI_MASK 0x03U
#define ADR_HI_SHIFT 8U
#define TR_SHIFT 2U
#define POLY8_SF1 0x2FU      /* Tab. 8 */
#define POLY8_SF2 0xD5U      /* App. 1 c_poly2 */
#define POLY16_SF1 0x5935U   /* App. 1 c_poly3 */
#define POLY16_SF2 0x755BU   /* App. 1 c_poly4 */
#define UDID_CODED_BYTES 6U  /* SCM UDID is XORed onto the first 6 bytes of sub frame two */
#define SF2_MAX (SF2_HDR + 12U + 2U)

typedef struct { UINT8 code; const char *name; } name_t;
static const name_t SNMT_SVC[] = {
  { 0x00, "SN_set_to_PRE_OP" }, { 0x01, "SN_status_PRE_OP" }, { 0x02, "SN_set_to_OP" },
  { 0x03, "SN_status_OP" }, { 0x04, "SCM_set_to_STOP" }, { 0x05, "assigned_additional_SADR" },
  { 0x06, "SCM_set_to_OP" }, { 0x07, "SN_FAIL" }, { 0x08, "SCM_guard_SN" }, { 0x09, "SN_busy" },
  { 0x0A, "assign_additional_SADR" }, { 0x0C, "SN_ACK" }, { 0x0E, "assign_UDID_SCM" },
  { 0x0F, "assigned_UDID_SCM" }, { 0x10, "assign_Init_CT" }, { 0x11, "assigned_Init_CT" },
};
#define ID_SNMT_REQ_UDID 0x28U
#define ID_SNMT_RESP_UDID 0x29U
#define ID_SNMT_ASSIGN_SADR 0x2AU
#define ID_SNMT_SADR_ASSIGNED 0x2BU
#define ID_SNMT_SVC_REQ 0x2CU
#define ID_SNMT_SVC_RESP 0x2DU
#define ID_SNMT_RESET_GUARD 0x2FU
#define ID_SSDO_MASK 0x3CU
#define ID_SSDO_REQ 0x38U
#define ID_SSDO_RESP 0x39U
#define ID_SPDO_MASK 0x38U
#define ID_SPDO 0x30U
#define ID_SPDO_TYPE_MASK 0x06U
#define ID_SPDO_TREQ 0x02U
#define ID_SPDO_TRES 0x04U

static const char *snmt_name(UINT8 db0)
{
  for (size_t i = 0; i < sizeof(SNMT_SVC) / sizeof(SNMT_SVC[0]); i++) {
    if (SNMT_SVC[i].code == db0) { return SNMT_SVC[i].name; }
  }
  return "unknown";
}

static UINT16 adr_of(const UINT8 *p)
{
  return (UINT16)(p[0] | ((UINT16)(p[1] & ADR_HI_MASK) << ADR_HI_SHIFT));
}

static UINT8 le_of(const UINT8 *f) { return f[SF1_LE]; }
static UINT16 crc_len(UINT8 le) { return (le <= LE_SHORT_MAX) ? 1U : 2U; }

/** Classifies a wire frame into a key. */
void gold_classify(const UINT8 *f, UINT16 len, char *key, size_t n)
{
  UINT8 id = (UINT8)(f[SF1_ID] >> ID_SHIFT);
  (void)len;
  if ((id & ID_SPDO_MASK) == ID_SPDO) {
    UINT8 t = (UINT8)(id & ID_SPDO_TYPE_MASK);
    snprintf(key, n, "spdo.%s.len%u", t == ID_SPDO_TREQ ? "treq" : t == ID_SPDO_TRES ? "tres"
             : "data", le_of(f));
  } else if (id == ID_SNMT_SVC_REQ || id == ID_SNMT_SVC_RESP) {
    snprintf(key, n, "snmt.%s", snmt_name(f[SF1_DATA]));
  } else if (id == ID_SNMT_REQ_UDID) { snprintf(key, n, "snmt.Request_UDID");
  } else if (id == ID_SNMT_RESP_UDID) { snprintf(key, n, "snmt.Response_UDID");
  } else if (id == ID_SNMT_ASSIGN_SADR) { snprintf(key, n, "snmt.Assign_SADR");
  } else if (id == ID_SNMT_SADR_ASSIGNED) { snprintf(key, n, "snmt.SADR_assigned");
  } else if (id == ID_SNMT_RESET_GUARD) { snprintf(key, n, "snmt.SN_reset_guarding_SCM");
  } else if (osp_id_is_slim(id)) {
    snprintf(key, n, "ssdo-slim.%s.%02X", (id & 1U) ? "resp" : "req", f[SF1_DATA]);
  } else if ((id & ID_SSDO_MASK) == ID_SSDO_REQ ||
             (id & ID_SSDO_MASK) == (ID_SSDO_RESP & ID_SSDO_MASK)) {
    snprintf(key, n, "ssdo.%s.%02X.%02X%02X.%02X", (id & 1U) ? "resp" : "req", f[SF1_DATA],
             f[SF1_DATA + 2U], f[SF1_DATA + 1U], f[SF1_DATA + 3U]);
  } else {
    snprintf(key, n, "other.id%02X", id);
  }
}

/** Appends text to a bounded buffer (never overflows, always terminated). */
static void put(char *out, size_t n, const char *fmt, ...) __attribute__((format(printf, 3, 4)));
static void put(char *out, size_t n, const char *fmt, ...)
{
  size_t used = strlen(out);
  va_list ap;
  if (used >= n) { return; }
  va_start(ap, fmt);
  vsnprintf(out + used, n - used, fmt, ap);
  va_end(ap);
}

static void put_hex(char *out, size_t n, const UINT8 *p, UINT16 len)
{
  for (UINT16 i = 0U; i < len; i++) { put(out, n, "%02X", p[i]); }
}

/** CRC check of one sub frame: which polynomial reproduces the stored CRC, and in which order. */
static void crc_check(char *out, size_t n, const UINT8 *sub, UINT16 body, UINT8 le)
{
  if (crc_len(le) == 1U) {
    UINT8 a = osp_ref_crc8(POLY8_SF1, 0U, (INT32)body, sub);
    UINT8 b = osp_ref_crc8(POLY8_SF2, 0U, (INT32)body, sub);
    put(out, n, "c8[2F=%s D5=%s]", a == sub[body] ? "ok" : "no", b == sub[body] ? "ok" : "no");
  } else {
    UINT16 a = osp_ref_crc16(POLY16_SF1, 0U, (INT32)body, sub);
    UINT16 b = osp_ref_crc16(POLY16_SF2, 0U, (INT32)body, sub);
    UINT16 st = (UINT16)(((UINT16)sub[body] << 8) | sub[body + 1U]);
    UINT16 sw = (UINT16)(((UINT16)sub[body + 1U] << 8) | sub[body]);
    put(out, n, "c16[5935=%s 755B=%s]", a == st ? "hi-first" : a == sw ? "lo-first" : "no",
        b == st ? "hi-first" : b == sw ? "lo-first" : "no");
  }
}

UINT8 gold_scm_udid[OSP_UDID_LEN];
BOOLEAN gold_scm_udid_known;

static BOOLEAN is_udid_coded(UINT8 id)
{
  UINT8 cls = (UINT8)(id & ID_SPDO_MASK);
  return (BOOLEAN)(gold_scm_udid_known && (cls == ID_SPDO || (id & ID_SSDO_MASK) == ID_SSDO_REQ ||
                   (id & ID_SSDO_MASK) == (ID_SSDO_RESP & ID_SSDO_MASK)));
}

/** Describes the fields of a wire frame in one comment line. Sub frame two is shown with the
 * SCM UDID removed when the frame class carries it (SPDO, SSDO), and its CRC is checked over
 * both the coded and the decoded bytes: that answers the CRC and UDID coding order question for the 1.4 stack. */
void gold_describe(const UINT8 *f, UINT16 len, char *out, size_t n)
{
  UINT8 le = le_of(f);
  UINT16 c = crc_len(le);
  UINT16 l1 = (UINT16)(SF1_HDR + le + c);
  UINT8 id = (UINT8)(f[SF1_ID] >> ID_SHIFT);
  UINT16 dl = osp_id_is_slim(id) ? 0U : le;   /* payload bytes in sub frame two */
  UINT16 l2 = (UINT16)(SF2_HDR + dl + c);
  UINT8 d[SF2_MAX];
  char key[GOLD_KEY_LEN];
  out[0] = '\0';
  if (len != osp_frame_len(f) || l2 > SF2_MAX || len < l1 + l2) {
    put(out, n, "malformed frame: %u bytes, LE=%u", len, le);   /* Reason: never read past it */
    return;
  }
  memcpy(d, f + l1, l2);
  if (is_udid_coded(id)) {
    for (UINT32 i = 0U; i < UDID_CODED_BYTES && i < l2; i++) { d[i] ^= gold_scm_udid[i]; }
  }
  gold_classify(f, len, key, sizeof(key));
  put(out, n, "%s: sf1 ADR=%u ID=0x%02X LE=%u CT=0x%02X DB=", key, adr_of(f), id, le, f[SF1_CT]);
  put_hex(out, n, f + SF1_DATA, le);
  put(out, n, " CRC1=");
  put_hex(out, n, f + SF1_DATA + le, c);
  put(out, n, " | sf2%s ADRxSDN=%u ID=0x%02X CT_hi=0x%02X TADR=%u TR=%u DB=",
      is_udid_coded(id) ? "(UDID removed)" : "", adr_of(d), (unsigned)(d[1] >> ID_SHIFT), d[2],
      (unsigned)(d[3] | ((d[4] & ADR_HI_MASK) << 8)), (unsigned)(d[4] >> TR_SHIFT));
  put_hex(out, n, d + SF2_HDR, dl);
  put(out, n, " CRC2=");
  put_hex(out, n, d + SF2_HDR + dl, c);
  put(out, n, " | sdn=%u sf1:", (unsigned)(adr_of(f) ^ adr_of(d)));
  crc_check(out, n, f, (UINT16)(SF1_HDR + le), le);
  put(out, n, " sf2:");
  crc_check(out, n, d, (UINT16)(SF2_HDR + dl), le);
  if (is_udid_coded(id)) {
    put(out, n, " sf2 over coded bytes:");
    crc_check(out, n, f + l1, (UINT16)(SF2_HDR + dl), le);
  }
}

/** Writes "# comment" and the hex line of one frame. */
void gold_write_frame(FILE *fp, const char *label, const UINT8 *f, UINT16 len)
{
  char desc[GOLD_DESC_LEN];
  gold_describe(f, len, desc, sizeof(desc));
  fprintf(fp, "# %s: %s\n", label, desc);
  for (UINT16 i = 0U; i < len; i++) { fprintf(fp, "%02X", f[i]); }
  fprintf(fp, "\n");
}

/* The 1.4 CRC library (tools/oschecksum): prototypes only, the stack's own tables stay inside. */
uint8_t uc_openSAFETY_CRC8(uint8_t len, uint8_t poly, uint8_t *sub);
uint16_t ui_openSAFETY_CRC16(uint16_t len, uint16_t poly, uint8_t *sub);
uint8_t crc8Checksum(uint32_t len, const uint8_t *p, uint8_t init);
uint8_t crc8ChecksumCalculator(uint32_t len, const uint8_t *p, uint8_t init);
uint16_t crc16Checksum(uint32_t len, const uint8_t *p, uint16_t init);
uint16_t crc16Checksum_AC9A(uint32_t len, const uint8_t *p, uint16_t init);
uint16_t crc16ChecksumCalculator(uint32_t len, const uint8_t *p, uint16_t init);
uint16_t crc16ChecksumCalculator_AC9A(uint32_t len, const uint8_t *p, uint16_t init);

#define PAYLOAD_APP1 8U      /* App. 1 reference sub frames carry 8 payload bytes */
#define SF1_APP1_LEN (SF1_HDR + PAYLOAD_APP1)
#define SF2_APP1_LEN (SF2_HDR + PAYLOAD_APP1)

static const UINT8 APP1_SF1[SF1_APP1_LEN] = { 0x23, 0xC8, 0x08, 0x34, 0x11, 0x22, 0x33, 0x44,
                                              0x55, 0x66, 0x77, 0x88 };
static const UINT8 APP1_SF2[SF2_APP1_LEN] = { 0x22, 0xC8, 0x12, 0x56, 0x30, 0x11, 0x22, 0x33,
                                              0x44, 0x55, 0x66, 0x77, 0x88 };

typedef struct {
  const char *name; const UINT8 *sf; UINT16 len; BOOLEAN wide; UINT16 poly; UINT16 expect;
} vec_t;

static const char *mark(UINT32 got, UINT32 want) { return got == want ? "ok" : "DIFF"; }

/** One vector: expected value, App. 1 algorithm (peer), 1.4 reference code, 1.4 table code. */
static void vector_line(FILE *fp, const vec_t *v)
{
  UINT8 buf[SF2_APP1_LEN + 2U];
  UINT16 ref, ref14, table, calc;
  memcpy(buf, v->sf, v->len);
  if (!v->wide) {
    ref = osp_ref_crc8((UINT8)v->poly, 0U, v->len, v->sf);
    ref14 = uc_openSAFETY_CRC8((UINT8)v->len, (UINT8)v->poly, buf);
    table = (v->poly == POLY8_SF1) ? crc8Checksum(v->len, v->sf, 0U) : 0U;
    calc = (v->poly == POLY8_SF1) ? crc8ChecksumCalculator(v->len, v->sf, 0U) : 0U;
  } else {
    ref = osp_ref_crc16(v->poly, 0U, v->len, v->sf);
    ref14 = ui_openSAFETY_CRC16(v->len, v->poly, buf);
    table = (v->poly == POLY16_SF1) ? crc16Checksum_AC9A(v->len, v->sf, 0U)
                                    : crc16Checksum(v->len, v->sf, 0U);
    calc = (v->poly == POLY16_SF1) ? crc16ChecksumCalculator_AC9A(v->len, v->sf, 0U)
                                   : crc16ChecksumCalculator(v->len, v->sf, 0U);
  }
  fprintf(fp, "# %s poly 0x%X expected 0x%X: peer App.1 %s (0x%X); 1.4 uc_openSAFETY_CRC %s "
          "(0x%X); 1.4 table %s (0x%X); 1.4 bitwise calculator %s (0x%X)\n", v->name, v->poly,
          v->expect, mark(ref, v->expect), ref, mark(ref14, v->expect), ref14,
          mark(table, v->expect), table, mark(calc, v->expect), calc);
  for (UINT16 i = 0U; i < v->len; i++) { fprintf(fp, "%02X", v->sf[i]); }
  if (v->wide) { fprintf(fp, "%04X\n", v->expect); } else { fprintf(fp, "%02X\n", v->expect); }
}

/** Writes the four App. 1 CRC vectors with the results of the 1.4 CRC code. */
BOOLEAN gold_write_crc(const char *path)
{
  static const vec_t V[4] = {
    { "App1 vector 1: sub frame 1, CRC-8", APP1_SF1, SF1_APP1_LEN, FALSE, POLY8_SF1, 0x3CU },
    { "App1 vector 2: sub frame 2, CRC-8", APP1_SF2, SF2_APP1_LEN, FALSE, POLY8_SF2, 0x4FU },
    { "App1 vector 3: sub frame 1, CRC-16", APP1_SF1, SF1_APP1_LEN, TRUE, POLY16_SF1, 0x0374U },
    { "App1 vector 4: sub frame 2, CRC-16", APP1_SF2, SF2_APP1_LEN, TRUE, POLY16_SF2, 0x7031U },
  };
  FILE *fp = fopen(path, "w");
  if (fp == NULL) { return FALSE; }
  fprintf(fp, "# Sub frames of spec V1.5.0 Annex App. 1 with the reference CRC appended "
          "(CRC-16 high byte first, as the Annex lists it). Zero initial value, no final XOR.\n");
  for (UINT32 i = 0U; i < 4U; i++) { vector_line(fp, &V[i]); }
  return (BOOLEAN)(fclose(fp) == 0);
}
