/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * peer_main.c - command line and run loop of the openSAFETY 1.4 reference peer (ost_peer).
 *
 * Purpose: starts one role of the 1.4 stack as a test peer:
 *   ost_peer sn-device  ...  one SN with the DEVICE profile (Rx CMD 9 B, Tx STS 12 B), UDP
 *   ost_peer scm-controller  ...  1.4 SCM plus one SN per device link (mirror profile), up to 7, UDP
 *   ost_peer frames --out DIR   golden frames from an in-process SCM, CONTROLLER SN and DEVICE SN
 * The clock is the test's: "--clock virtual" advances only on stdin commands, "--clock real"
 * follows the monotonic clock. See README.md for every option.
 * Test peer only.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "peer.h"
#include "peer_net.h"
#include "peer_frames.h"

#define USAGE \
  "usage: ost_peer sn-device|scm-controller|frames [options]\n" \
  "  common:   --bind IP:PORT --trace FILE --clock real|virtual --set key=value --verbose\n" \
  "            --run-ms N (stop after N ms of peer time; 0 = until stdin 'quit')\n" \
  "  sn-device: --remote IP:PORT --sadr N --peer-sadr N --udid HEX12 --scm-sadr N\n" \
  "            --scm-udid HEX12\n" \
  "  scm-controller: --scm-sadr N --scm-udid HEX12 --device RSADR:RUDID:LSADR:LUDID:IP:PORT (x1..7)\n" \
  "  frames:   --out DIR\n"
#define US_PER_MS 1000U
#define NS_PER_US 1000L
#define US_PER_S 1000000L
#define HEX_PER_UDID (OSP_UDID_LEN * 2U)

typedef struct {
  const char *role, *bind, *trace, *out, *remote;
  BOOLEAN virt, verbose;
  UINT32 run_ms;
  UINT16 sadr, peer_sadr, scm_sadr;
  UINT8 udid[OSP_UDID_LEN], scm_udid[OSP_UDID_LEN];
  const char *devices[OSP_MAX_LINKS];
  UINT32 device_n;
} args_t;

static void log_stderr(const char *line) { fprintf(stderr, "[%u us] %s\n", osp_now_us, line); }

static BOOLEAN parse_udid(const char *hex, UINT8 *out)
{
  if (strlen(hex) != HEX_PER_UDID) { return FALSE; }
  for (UINT32 i = 0U; i < OSP_UDID_LEN; i++) {
    char b[3] = { hex[2U * i], hex[2U * i + 1U], 0 };
    char *end = NULL;
    out[i] = (UINT8)strtoul(b, &end, 16);
    if (*end != '\0') { return FALSE; }
  }
  return TRUE;
}

static BOOLEAN parse_args(int argc, char **argv, args_t *a)
{
  memset(a, 0, sizeof(*a));
  if (argc < 2) { return FALSE; }
  a->role = argv[1];
  a->virt = TRUE;
  for (int i = 2; i < argc; i++) {
    const char *k = argv[i];
    const char *v = (i + 1 < argc) ? argv[i + 1] : NULL;
    if (strcmp(k, "--verbose") == 0) { a->verbose = TRUE; continue; }
    if (v == NULL) { return FALSE; }
    i++;
    if (strcmp(k, "--bind") == 0) { a->bind = v; }
    else if (strcmp(k, "--trace") == 0) { a->trace = v; }
    else if (strcmp(k, "--out") == 0) { a->out = v; }
    else if (strcmp(k, "--remote") == 0) { a->remote = v; }
    else if (strcmp(k, "--clock") == 0) { a->virt = (BOOLEAN)(strcmp(v, "virtual") == 0); }
    else if (strcmp(k, "--run-ms") == 0) { a->run_ms = (UINT32)strtoul(v, NULL, 0); }
    else if (strcmp(k, "--sadr") == 0) { a->sadr = (UINT16)strtoul(v, NULL, 0); }
    else if (strcmp(k, "--peer-sadr") == 0) { a->peer_sadr = (UINT16)strtoul(v, NULL, 0); }
    else if (strcmp(k, "--scm-sadr") == 0) { a->scm_sadr = (UINT16)strtoul(v, NULL, 0); }
    else if (strcmp(k, "--udid") == 0) { if (!parse_udid(v, a->udid)) { return FALSE; } }
    else if (strcmp(k, "--scm-udid") == 0) { if (!parse_udid(v, a->scm_udid)) { return FALSE; } }
    else if (strcmp(k, "--set") == 0) { if (!osp_params_set(v)) { return FALSE; } }
    else if (strcmp(k, "--device") == 0) {
      if (a->device_n >= OSP_MAX_LINKS) { return FALSE; }
      a->devices[a->device_n++] = v;
    } else { return FALSE; }
  }
  return TRUE;
}

static void node_set(UINT8 i, osp_kind_t kind, UINT16 sadr, const UINT8 *udid, const args_t *a)
{
  osp_node_t *n = &osp_node[i];
  n->kind = kind;
  n->used = TRUE;
  n->sadr = sadr;
  memcpy(n->udid, udid, OSP_UDID_LEN);
  memcpy(n->scm_udid, a->scm_udid, OSP_UDID_LEN);
  n->scm_sadr = a->scm_sadr;
  n->serial = sadr;   /* Reason: a distinct, deterministic serial number per node */
  n->spdo_peer = OSP_NO_INST;
  n->link = -1;
}

static BOOLEAN setup_sn_device(const args_t *a)
{
  int link;
  if (a->remote == NULL || a->sadr == 0U || a->scm_sadr == 0U) { return FALSE; }
  link = osp_net_add_link(a->remote);
  if (link < 0) { return FALSE; }
  node_set(OSP_INST_SCM, OSP_KIND_SCM, a->scm_sadr, a->scm_udid, a);
  osp_node[OSP_INST_SCM].used = FALSE;   /* the SCM is remote in this role */
  node_set(1U, OSP_KIND_DEVICE, a->sadr, a->udid, a);
  osp_node[1].peer_sadr = a->peer_sadr;
  osp_node[1].link = link;
  osp_scm_local = FALSE;
  return TRUE;
}

static BOOLEAN setup_one_device(UINT8 k, const char *spec, const args_t *a)
{
  unsigned rs = 0U, ls = 0U, port = 0U;
  char ru[16], lu[16], ip[64], addr[96];
  UINT8 rud[OSP_UDID_LEN], lud[OSP_UDID_LEN];
  int link;
  if (sscanf(spec, "%u:%15[0-9A-Fa-f]:%u:%15[0-9A-Fa-f]:%63[^:]:%u", &rs, ru, &ls, lu, ip,
             &port) != 6) { return FALSE; }
  if (!parse_udid(ru, rud) || !parse_udid(lu, lud)) { return FALSE; }
  snprintf(addr, sizeof(addr), "%s:%u", ip, port);
  link = osp_net_add_link(addr);
  if (link < 0) { return FALSE; }
  node_set(k, OSP_KIND_CONTROLLER, (UINT16)ls, lud, a);
  osp_node[k].peer_sadr = (UINT16)rs;
  osp_node[k].link = link;
  osp_remote[osp_remote_n].sadr = (UINT16)rs;
  osp_remote[osp_remote_n].link = link;
  osp_remote_n++;
  osp_scm_list_add((UINT8)(2U * (k - 1U)), (UINT16)rs, rud);
  osp_scm_list_add((UINT8)(2U * (k - 1U) + 1U), (UINT16)ls, lud);
  return TRUE;
}

static BOOLEAN setup_scm_controller(const args_t *a)
{
  if (a->device_n == 0U || a->scm_sadr == 0U) { return FALSE; }
  node_set(OSP_INST_SCM, OSP_KIND_SCM, a->scm_sadr, a->scm_udid, a);
  osp_scm_local = TRUE;
  for (UINT32 k = 0U; k < a->device_n; k++) {
    if (!setup_one_device((UINT8)(k + 1U), a->devices[k], a)) { return FALSE; }
  }
  return TRUE;
}

/** Advances the peer by one pass: poll UDP, run the stack, then move the clock. */
static void one_pass(BOOLEAN virt, UINT32 start_us)
{
  struct timespec ts;
  (void)osp_net_poll();
  osp_app_step(osp_ct());
  if (virt) {
    osp_now_us += osp_p.cycle_us;
  } else {
    clock_gettime(CLOCK_MONOTONIC, &ts);
    osp_now_us = (UINT32)((ts.tv_sec * US_PER_S) + (ts.tv_nsec / NS_PER_US)) - start_us;
    usleep(osp_p.cycle_us);
  }
}

static int run_loop(const args_t *a)
{
  UINT32 start_us = 0U;
  char line[128];
  if (!a->virt) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    start_us = (UINT32)((ts.tv_sec * US_PER_S) + (ts.tv_nsec / NS_PER_US));
  }
  if (a->run_ms != 0U) {
    while (osp_now_us < a->run_ms * US_PER_MS) { one_pass(a->virt, start_us); }
    return 0;
  }
  if (!a->virt) {   /* real clock, no limit: run until killed */
    for (;;) { one_pass(FALSE, start_us); }
  }
  while (fgets(line, sizeof(line), stdin) != NULL) {   /* virtual: "tick N" / "quit" */
    unsigned n = 0U;
    if (sscanf(line, "tick %u", &n) == 1) {
      for (unsigned t = 0U; t < n; t++) { one_pass(TRUE, 0U); }
      printf("t=%u us tx=%u rx=%u err=%u\n", osp_now_us, osp_net_tx_count(), osp_net_rx_count(),
             osp_err_count);
      fflush(stdout);
    } else if (strncmp(line, "quit", 4) == 0) { break; }
  }
  return 0;
}

int main(int argc, char **argv)
{
  args_t a;
  osp_params_default();
  if (!parse_args(argc, argv, &a)) { fputs(USAGE, stderr); return 2; }
  if (a.verbose) { osp_log_hook = log_stderr; }
  if (strcmp(a.role, "frames") == 0) {
    return osp_frames_run(a.out != NULL ? a.out : "golden");
  }
  if (a.bind == NULL || !osp_net_open(a.bind) || !osp_net_trace_open(a.trace)) {
    fputs("ost_peer: --bind IP:PORT is required and must be free\n", stderr);
    return 2;
  }
  if (strcmp(a.role, "sn-device") == 0 ? !setup_sn_device(&a) :
      strcmp(a.role, "scm-controller") == 0 ? !setup_scm_controller(&a) : TRUE) {
    fputs(USAGE, stderr);
    return 2;
  }
  osp_hnf_init(osp_net_tx);
  osp_sod_build();
  osp_app_init();
  if (osp_scm_local && !osp_app_scm_start()) { return 1; }
  return run_loop(&a);
}
