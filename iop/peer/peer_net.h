/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * peer_net.h - transport interface of the openSAFETY 1.4 reference peer (see peer_net.c).
 * Test peer only.
 */
#ifndef PEER_NET_H
#define PEER_NET_H

#include "peer.h"

BOOLEAN osp_net_trace_open(const char *path);
void osp_net_trace_close(void);
void osp_net_trace(const char *dir, UINT8 inst, int link, const UINT8 *f, UINT16 len);
BOOLEAN osp_net_open(const char *bind_addr);
int osp_net_add_link(const char *addr);
void osp_net_tx(UINT8 inst, const UINT8 *f, UINT16 len);
UINT32 osp_net_poll(void);
UINT32 osp_net_tx_count(void);
UINT32 osp_net_rx_count(void);

#endif /* PEER_NET_H */
