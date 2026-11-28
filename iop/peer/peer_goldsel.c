/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * peer_goldsel.c - selection and writing of the golden files of the openSAFETY 1.4 peer.
 *
 * Purpose: from the frames recorded in the five scenarios pick the ones the os_frame tests need
 *: the App. 1 CRC vectors, SPDO Data_Only CMD and STS, TReq and TRes, every SNMT
 * service our SN must answer, and an SSDO read of 1018h sub 6; plus every frame of every
 * scenario, and a summary of which CRC polynomial the 1.4 stack used per sub frame.
 * Test peer only.
 */
#include <stdio.h>
#include <string.h>

#include "peer_goldsel.h"

#define PICK_MAX 6U
#define ALL_FRAMES_MAX 160U     /* frames written per scenario file; the rest is counted only */
#define NOT_FOUND 0xFFFFFFFFU

typedef struct { UINT8 scen; const char *key; UINT32 nth; BOOLEAN after_prev; } pick_t;
typedef struct { const char *file; const char *title; UINT32 n; pick_t p[PICK_MAX]; } gfile_t;

enum { S_START, S_PARAM, S_TS, S_GUARD, S_UDID, S_NOSCM };

static const gfile_t FILES[] = {
  { "snmt_assign_sadr.hex", "SNMT_Assign_SADR and SNMT_SADR_assigned", 2U,
    { { S_START, "snmt.Assign_SADR", 0U, FALSE }, { S_START, "snmt.SADR_assigned", 0U, TRUE } } },
  { "snmt_assign_udid_scm.hex", "SNMT_assign_UDID_SCM and SNMT_assigned_UDID_SCM", 2U,
    { { S_START, "snmt.assign_UDID_SCM", 0U, FALSE },
      { S_START, "snmt.assigned_UDID_SCM", 0U, TRUE } } },
  { "snmt_set_to_op.hex", "SNMT_SN_set_to_OP, SN_busy, SN_status_OP", 3U,
    { { S_START, "snmt.SN_set_to_OP", 0U, FALSE }, { S_START, "snmt.SN_busy", 0U, TRUE },
      { S_START, "snmt.SN_status_OP", 0U, TRUE } } },
  { "snmt_set_to_pre_op.hex", "SNMT_SN_set_to_PRE_OP and SN_status_PRE_OP", 2U,
    { { S_PARAM, "snmt.SN_set_to_PRE_OP", 0U, FALSE },
      { S_PARAM, "snmt.SN_status_PRE_OP", 0U, TRUE } } },
  { "snmt_fail_ack.hex", "SNMT_SN_FAIL (refused timestamp) and SNMT_SN_ACK", 2U,
    { { S_TS, "snmt.SN_FAIL", 0U, FALSE }, { S_TS, "snmt.SN_ACK", 0U, TRUE } } },
  { "snmt_guard.hex", "SNMT_SCM_guard_SN and the SN status response", 2U,
    { { S_START, "snmt.SCM_guard_SN", 0U, FALSE }, { S_START, "snmt.SN_status_OP", 0U, TRUE } } },
  { "snmt_reset_guarding.hex", "SNMT_SN_reset_guarding_SCM from an SN no SCM has assigned", 2U,
    { { S_NOSCM, "snmt.SN_reset_guarding_SCM", 0U, FALSE },
      { S_NOSCM, "snmt.SN_reset_guarding_SCM", 1U, FALSE } } },
  { "snmt_request_udid.hex", "SNMT_Request_UDID and SNMT_Response_UDID", 2U,
    { { S_UDID, "snmt.Request_UDID", 0U, FALSE }, { S_UDID, "snmt.Response_UDID", 0U, TRUE } } },
  { "ssdo_slim_download.hex", "SLIM SSDO request and response (sub frame two has no payload)", 2U,
    { { S_TS, "ssdo-slim.req.*", 0U, FALSE }, { S_TS, "ssdo-slim.resp.*", 0U, TRUE } } },
  { "ssdo_read_1018_06.hex", "SSDO read of 1018h sub 6: request and response", 2U,
    { { S_START, "ssdo.req.20.1018.06", 0U, FALSE }, { S_START, "ssdo.resp.*", 0U, TRUE } } },
  { "spdo_data_cmd.hex", "SPDO Data_Only CMD (9 byte payload, CRC-16), three periods", 3U,
    { { S_START, "spdo.data.len9", 0U, FALSE }, { S_START, "spdo.data.len9", 1U, FALSE },
      { S_START, "spdo.data.len9", 2U, FALSE } } },
  { "spdo_data_sts.hex", "SPDO Data_Only STS (12 byte payload, CRC-16), three periods", 3U,
    { { S_START, "spdo.data.len12", 0U, FALSE }, { S_START, "spdo.data.len12", 1U, FALSE },
      { S_START, "spdo.data.len12", 2U, FALSE } } },
  { "spdo_treq.hex", "SPDO with time request (TReq), CMD and STS payload", 2U,
    { { S_START, "spdo.treq.len9", 0U, FALSE }, { S_START, "spdo.treq.len12", 0U, FALSE } } },
  { "spdo_tres.hex", "SPDO with time response (TRes), CMD and STS payload", 2U,
    { { S_START, "spdo.tres.len9", 0U, FALSE }, { S_START, "spdo.tres.len12", 0U, FALSE } } },
};

static BOOLEAN key_match(const char *key, const char *want)
{
  size_t n = strlen(want);
  if (n > 0U && want[n - 1U] == '*') { return (BOOLEAN)(strncmp(key, want, n - 1U) == 0); }
  return (BOOLEAN)(strcmp(key, want) == 0);
}

/** Index of the nth frame of scenario scen with the key, searching from index `from`. */
static UINT32 find(UINT8 scen, const char *want, UINT32 nth, UINT32 from)
{
  char key[GOLD_KEY_LEN];
  UINT32 seen = 0U;
  for (UINT32 i = from; i < gold_cap_n; i++) {
    if (gold_cap[i].scen != scen) { continue; }
    gold_classify(gold_cap[i].f, gold_cap[i].len, key, sizeof(key));
    if (key_match(key, want)) {
      if (seen == nth) { return i; }
      seen++;
    }
  }
  return NOT_FOUND;
}

static void label_of(const cap_t *c, char *out, size_t n)
{
  snprintf(out, n, "%s t=%uus from instance %u", GOLD_SCEN_NAME[c->scen], c->t_us, c->inst);
}

static BOOLEAN write_one(const char *dir, const gfile_t *g)
{
  char path[512], label[160];
  UINT32 prev = 0U;
  BOOLEAN ok = TRUE;
  FILE *fp;
  snprintf(path, sizeof(path), "%s/%s", dir, g->file);
  fp = fopen(path, "w");
  if (fp == NULL) { return FALSE; }
  fprintf(fp, "# %s. Frames made by the openSAFETY 1.4 stack (wire order, sub frame one first).\n",
          g->title);
  for (UINT32 k = 0U; k < g->n; k++) {
    const pick_t *p = &g->p[k];
    UINT32 i = find(p->scen, p->key, p->nth, p->after_prev ? prev : 0U);
    if (i == NOT_FOUND) {
      fprintf(fp, "# MISSING: %s in scenario %s\n", p->key, GOLD_SCEN_NAME[p->scen]);
      fprintf(stderr, "golden: %s: frame %s not produced\n", g->file, p->key);
      ok = FALSE;
      continue;
    }
    label_of(&gold_cap[i], label, sizeof(label));
    gold_write_frame(fp, label, gold_cap[i].f, gold_cap[i].len);
    prev = i + 1U;
  }
  return (BOOLEAN)(fclose(fp) == 0 && ok);
}

static BOOLEAN write_scenario(const char *dir, UINT8 scen)
{
  char path[512], label[160];
  UINT32 written = 0U, skipped = 0U;
  FILE *fp;
  snprintf(path, sizeof(path), "%s/all_%s.hex", dir, GOLD_SCEN_NAME[scen]);
  fp = fopen(path, "w");
  if (fp == NULL) { return FALSE; }
  fprintf(fp, "# Every frame of scenario %s in order of sending (1.4 stack, wire order).\n",
          GOLD_SCEN_NAME[scen]);
  for (UINT32 i = 0U; i < gold_cap_n; i++) {
    if (gold_cap[i].scen != scen) { continue; }
    if (written++ >= ALL_FRAMES_MAX) { skipped++; continue; }
    label_of(&gold_cap[i], label, sizeof(label));
    gold_write_frame(fp, label, gold_cap[i].f, gold_cap[i].len);
  }
  if (skipped > 0U) {
    fprintf(fp, "# %u further frames of this scenario are not written\n", skipped);
  }
  return (BOOLEAN)(fclose(fp) == 0);
}

static UINT32 count_has(const char *needle, BOOLEAN shortf)
{
  UINT32 n = 0U;
  char d[GOLD_DESC_LEN];
  for (UINT32 i = 0U; i < gold_cap_n; i++) {
    gold_describe(gold_cap[i].f, gold_cap[i].len, d, sizeof(d));
    if ((strstr(d, "c8[") != NULL) == shortf && strstr(d, needle) != NULL) { n++; }
  }
  return n;
}

/** Summary of the polynomial the 1.4 stack used for each sub frame (OST-IOP-01). */
static BOOLEAN write_poly_summary(const char *dir)
{
  char path[512];
  UINT32 ns = count_has(" sf1:", TRUE), nl = count_has(" sf1:", FALSE);
  FILE *fp;
  snprintf(path, sizeof(path), "%s/crc_stack_polys.txt", dir);
  fp = fopen(path, "w");
  if (fp == NULL) { return FALSE; }
  fprintf(fp, "# CRC polynomials the openSAFETY 1.4 stack used, from %u captured frames\n",
          gold_cap_n);
  fprintf(fp, "short frames (LE <= 8, CRC-8): %u\n", ns);
  fprintf(fp, "  sf1 poly 0x2F matches: %u\n", count_has(" sf1:c8[2F=ok", TRUE));
  fprintf(fp, "  sf2 poly 0x2F matches: %u\n", count_has(" sf2:c8[2F=ok", TRUE));
  fprintf(fp, "  sf2 poly 0xD5 matches: %u\n", count_has(" sf2:c8[2F=no D5=ok", TRUE) +
          count_has(" sf2:c8[2F=ok D5=ok", TRUE));
  fprintf(fp, "long frames (LE > 8, CRC-16): %u\n", nl);
  fprintf(fp, "  sf1 poly 0x5935 matches: %u\n", count_has(" sf1:c16[5935=h", FALSE) +
          count_has(" sf1:c16[5935=l", FALSE));
  fprintf(fp, "  sf1 poly 0x755B matches: %u\n", count_has(" 755B=hi", FALSE) +
          count_has(" 755B=lo", FALSE));
  fprintf(fp, "  sf2 poly 0x755B hi-first matches: %u\n",
          count_has(" sf2:c16[5935=no 755B=hi", FALSE));
  return (BOOLEAN)(fclose(fp) == 0);
}

#define KEYS_MAX 96U

/** Writes every distinct frame key of every scenario with its count (what the stack sent). */
static BOOLEAN write_keys(const char *dir)
{
  static char keys[KEYS_MAX][GOLD_KEY_LEN];
  static UINT32 cnt[KEYS_MAX];
  char path[512], k[GOLD_KEY_LEN];
  UINT32 n = 0U;
  FILE *fp;
  memset(cnt, 0, sizeof(cnt));
  for (UINT32 i = 0U; i < gold_cap_n; i++) {
    UINT32 j;
    gold_classify(gold_cap[i].f, gold_cap[i].len, k, sizeof(k));
    for (j = 0U; j < n && strcmp(keys[j], k) != 0; j++) { }
    if (j == n && n < KEYS_MAX) { snprintf(keys[n++], GOLD_KEY_LEN, "%s", k); }
    if (j < KEYS_MAX) { cnt[j]++; }
  }
  snprintf(path, sizeof(path), "%s/frame_keys.txt", dir);
  fp = fopen(path, "w");
  if (fp == NULL) { return FALSE; }
  fprintf(fp, "# Distinct frame kinds the 1.4 stack sent in all scenarios, with counts\n");
  for (UINT32 j = 0U; j < n; j++) { fprintf(fp, "%5u  %s\n", cnt[j], keys[j]); }
  return (BOOLEAN)(fclose(fp) == 0);
}

BOOLEAN gold_write_all(const char *dir)
{
  char path[512];
  BOOLEAN ok = TRUE;
  snprintf(path, sizeof(path), "%s/crc_app1.hex", dir);
  ok = (BOOLEAN)(gold_write_crc(path) && ok);
  ok = (BOOLEAN)(write_keys(dir) && ok);
  for (UINT32 i = 0U; i < sizeof(FILES) / sizeof(FILES[0]); i++) {
    ok = (BOOLEAN)(write_one(dir, &FILES[i]) && ok);
  }
  for (UINT8 s = 0U; s < GOLD_SCEN_N; s++) { ok = (BOOLEAN)(write_scenario(dir, s) && ok); }
  ok = (BOOLEAN)(write_poly_summary(dir) && ok);
  return ok;
}
