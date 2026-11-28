/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * ostn.h: internal interface of the harness node program `ostn` (one process = one node of our
 * stack, DEVICE or CONTROLLER build, on a UDP socket and a scripted clock). The node is driven over
 * stdin by the Python rig (iop_rig.py): "tick N" runs N passes of 500 us of scripted time.
 * Test tool only.
 */
#ifndef OSTN_H
#define OSTN_H

#include <stdint.h>
#include <stdio.h>

#include "os_port.h"
#include "tb_sod.h"

/** Scripted time of one pass in microseconds (the 0.5 ms pass of). */
#define OSTN_PASS_US 500u
/** Longest line of the command channel. */
#define OSTN_LINE_MAX 256u
/** Longest key text of --set. */
#define OSTN_KEY_MAX 32u

/** Everything the command line decides. */
typedef struct {
    uint16_t bind_port;
    uint16_t peer_port[OS_NLINKS];
    uint8_t idx;             /* DEVICE index k (SADR 200 + k, UDID byte 5) */
    const char *trace_path;
    uint8_t n_set;
    const char *set[32];     /* "key=value" or "key@k=value" */
} ostn_args_t;

/** Parse the command line. Returns: 0 ok, 1 on a bad option (message on stderr). */
int ostn_parse(int argc, char **argv, ostn_args_t *a);
/** Apply one --set to the value table v (n entries). Returns: 0 ok, 1 unknown key or value. */
int ostn_apply_set(tb_inst_t *v, uint8_t n, const char *kv);
/** Build the slot file of this node (variant fixed at compile time) into the fake flash. */
void ostn_build_flash(const ostn_args_t *a);
/** Port configuration of this node. */
void ostn_port_cfg(const ostn_args_t *a, os_port_cfg_t *c);
/** Boot the stack (os_stack_init on a stepping clock). Returns: its result. */
int ostn_boot(const ostn_args_t *a);
/** Run the command loop on stdin until "quit". Returns: exit status. */
int ostn_command_loop(const ostn_args_t *a);

#endif /* OSTN_H */
