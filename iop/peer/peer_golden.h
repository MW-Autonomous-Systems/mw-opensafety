/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * peer_golden.h - frame decoder and golden file writer of the openSAFETY 1.4 reference peer.
 * Test peer only.
 */
#ifndef PEER_GOLDEN_H
#define PEER_GOLDEN_H

#include <stdio.h>

#include "peer.h"

#define GOLD_KEY_LEN 48U
#define GOLD_DESC_LEN 480U

/** SCM UDID the frames were coded with (set by the emitter before describing frames). */
extern UINT8 gold_scm_udid[OSP_UDID_LEN];
extern BOOLEAN gold_scm_udid_known;

/** Classifies a wire frame into a key such as "snmt.SN_set_to_OP.req" or "spdo.data". */
void gold_classify(const UINT8 *f, UINT16 len, char *key, size_t n);
/** Describes the fields of a wire frame (header, data, CRC check) in one comment line. */
void gold_describe(const UINT8 *f, UINT16 len, char *out, size_t n);
/** Writes "# comment" and the hex line of one frame to fp. */
void gold_write_frame(FILE *fp, const char *label, const UINT8 *f, UINT16 len);
/** Writes the file of the four App. 1 CRC vectors; returns FALSE on a write error. */
BOOLEAN gold_write_crc(const char *path);

#endif /* PEER_GOLDEN_H */
