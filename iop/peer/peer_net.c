/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * peer_net.c - transport of the openSAFETY 1.4 reference peer: UDP datagrams, one frame each.
 *
 * Purpose: carries frames between the 1.4 stack and a UDP socket (loopback or the bench switch)
 * and keeps the frame trace (time, direction, instance, hex bytes). Frames for an instance in
 * this process are queued without leaving the process. Time is the caller's: the peer never
 * reads a clock here.
 * Test peer only.
 */
#include <arpa/inet.h>
#include <errno.h>
#include <netinet/in.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#include "peer.h"
#include "peer_net.h"

static int sock = -1;
static struct sockaddr_in links[OSP_MAX_LINKS + 1U];
static UINT32 link_n;
static FILE *trace;
static UINT32 tx_count, rx_count;

/** Opens the trace file (NULL path = no trace). Returns FALSE if it cannot be created. */
BOOLEAN osp_net_trace_open(const char *path)
{
  if (path == NULL) { return TRUE; }
  trace = fopen(path, "w");
  return (BOOLEAN)(trace != NULL);
}

void osp_net_trace_close(void)
{
  if (trace != NULL) { fclose(trace); trace = NULL; }
}

/** One trace line: "<us> TX|RX inst=<n> link=<n> <hex>". */
void osp_net_trace(const char *dir, UINT8 inst, int link, const UINT8 *f, UINT16 len)
{
  if (trace == NULL) { return; }
  fprintf(trace, "%u %s inst=%u link=%d ", (unsigned)osp_now_us, dir, inst, link);
  for (UINT16 i = 0U; i < len; i++) { fprintf(trace, "%02X", f[i]); }
  fprintf(trace, "\n");
  fflush(trace);
}

static BOOLEAN parse_addr(const char *s, struct sockaddr_in *out)
{
  char ip[64];
  unsigned port = 0U;
  if (sscanf(s, "%63[^:]:%u", ip, &port) != 2 || port > UINT16_MAX) { return FALSE; }
  memset(out, 0, sizeof(*out));
  out->sin_family = AF_INET;
  out->sin_port = htons((uint16_t)port);
  return (BOOLEAN)(inet_pton(AF_INET, ip, &out->sin_addr) == 1);
}

/** Binds the UDP socket to "IP:PORT" (non-blocking). Returns FALSE on error. */
BOOLEAN osp_net_open(const char *bind_addr)
{
  struct sockaddr_in a;
  if (!parse_addr(bind_addr, &a)) { return FALSE; }
  sock = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK, 0);
  if (sock < 0) { return FALSE; }
  if (bind(sock, (struct sockaddr *)&a, sizeof(a)) != 0) {
    osp_log("bind %s failed: %s", bind_addr, strerror(errno));
    return FALSE;
  }
  return TRUE;
}

/** Adds a UDP link "IP:PORT"; returns its index or -1. */
int osp_net_add_link(const char *addr)
{
  if (link_n >= OSP_MAX_LINKS || !parse_addr(addr, &links[link_n])) { return -1; }
  return (int)link_n++;
}

/** Transmit hook for the SHNF: route a frame to an instance here or a UDP link. */
void osp_net_tx(UINT8 inst, const UINT8 *f, UINT16 len)
{
  osp_dest_t d = osp_app_dest(inst, f);
  tx_count++;
  osp_net_trace("TX", inst, d.local ? -1 : d.link, f, len);
  if (!d.valid) {
    osp_log("no route for frame from inst=%u id=0x%02X adr=%u", inst, osp_frame_id(f),
            osp_frame_adr(f));
  } else if (d.local) {
    osp_app_queue_rx(d.inst, f, len);
  } else if (sock >= 0 && d.link >= 0 && (UINT32)d.link < link_n) {
    (void)sendto(sock, f, len, 0, (struct sockaddr *)&links[d.link], sizeof(links[0]));
  }
}

/** Reads all pending datagrams and queues them for their instance. Returns the count. */
UINT32 osp_net_poll(void)
{
  UINT8 buf[OSP_MAX_FRAME];
  UINT32 n = 0U;
  for (;;) {
    struct sockaddr_in from;
    socklen_t fl = sizeof(from);
    ssize_t got;
    if (sock < 0) { break; }
    got = recvfrom(sock, buf, sizeof(buf), 0, (struct sockaddr *)&from, &fl);
    if (got <= 0) { break; }
    int link = -1;
    for (UINT32 l = 0U; l < link_n; l++) {
      if (links[l].sin_addr.s_addr == from.sin_addr.s_addr && links[l].sin_port == from.sin_port) {
        link = (int)l;
      }
    }
    if (got < (ssize_t)SSC_k_MIN_TEL_LEN_SHORT || (UINT16)got != osp_frame_len(buf)) {
      osp_log("datagram of %d bytes does not match its LE field, dropped", (int)got);
      continue;
    }
    UINT8 inst = osp_app_rx_inst(link, buf);
    rx_count++;
    osp_net_trace("RX", inst, link, buf, (UINT16)got);
    if (inst == OSP_NO_INST) {
      osp_log("no instance for frame id=0x%02X adr=%u", osp_frame_id(buf), osp_frame_adr(buf));
    } else {
      osp_app_queue_rx(inst, buf, (UINT16)got);
      n++;
    }
  }
  return n;
}

UINT32 osp_net_tx_count(void) { return tx_count; }
UINT32 osp_net_rx_count(void) { return rx_count; }
