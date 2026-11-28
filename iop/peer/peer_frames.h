/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * peer_frames.h - golden frame emitter interface of the openSAFETY 1.4 reference peer.
 * Test peer only.
 */
#ifndef PEER_FRAMES_H
#define PEER_FRAMES_H

/** Runs the in-process scenarios and writes the golden hex files into outdir.
 * Returns 0 on success. */
int osp_frames_run(const char *outdir);

#endif /* PEER_FRAMES_H */
