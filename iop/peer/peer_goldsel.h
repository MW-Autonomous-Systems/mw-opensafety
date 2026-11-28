/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * peer_goldsel.h - captured frames and golden file selection of the openSAFETY 1.4 peer.
 * Test peer only.
 */
#ifndef PEER_GOLDSEL_H
#define PEER_GOLDSEL_H

#include "peer_golden.h"

#define GOLD_CAP_MAX 3000U      /* captured frames over all scenarios */

typedef struct {
  UINT32 t_us; UINT8 inst; UINT8 scen; UINT16 len; UINT8 f[OSP_MAX_FRAME];
} cap_t;

extern cap_t gold_cap[GOLD_CAP_MAX];
extern UINT32 gold_cap_n;
extern const char *const GOLD_SCEN_NAME[];
extern const UINT32 GOLD_SCEN_N;

/** Writes all golden files into dir. Returns FALSE if a required frame was not produced. */
BOOLEAN gold_write_all(const char *dir);

#endif /* PEER_GOLDSEL_H */
