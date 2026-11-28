/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_stack_priv.h: state and helpers shared by os_stack.c (init, callbacks, readers) and
 * os_stack_pass.c (the pass and its jobs). Internal: not a public interface.
 */
#ifndef OS_STACK_PRIV_H
#define OS_STACK_PRIV_H

#include "os_stack.h"

/** State of the stack; one set per node (defined in os_stack.c). */
typedef struct {
    os_sod_t sod[OS_SOD_INST];
    os_sn_t sn[OS_NLINKS];
    os_snmt_params_t sn_par[OS_NLINKS];
    os_spdo_params_t sp_cfg[OS_NLINKS];
    os_spdo_t spdo[OS_NLINKS];
    os_frame_ctx_t ctx[OS_NLINKS];
    os_ssdo_t ssdo[OS_NLINKS];
#if OS_SNMT_WITH_SCM
    os_scm_rec_t rec[OS_SCM_REC_MAX];
    os_scm_cfg_t scm_cfg;
#endif
    uint32_t now_us;     /* time of the running pass (callbacks need it) */
    uint8_t op_mask;     /* bit i: SN instance i is OPERATIONAL */
    uint8_t urgent_mask; /* CONTROLLER: bit i: an urgent CMD for device i is still to be built */
    /* CONTROLLER: bit i: first periodic CMD of device i waits until hold_us[i] */
    uint8_t hold_mask;
    uint32_t hold_us[OS_NLINKS];
    uint8_t rr;          /* round robin start of the due-send job */
    uint8_t booted;      /* os_stack_init ran */
    int init_res;
} os_stack_t;

extern os_stack_t os_stack_i;
/** Installed application hooks (never NULL; kept across os_stack_init). */
extern const os_stack_app_t *os_stack_app_p;

/** Index of an SN instance of this stack. Args: sn. Returns: index, or -1 if it is not ours. */
int os_stack_i_index(const os_sn_t *sn);
/** Send step helpers (os_stack_pass.c). */
void os_stack_i_send(uint8_t inst, os_frame_t *f, uint8_t urgent);

#endif /* OS_STACK_PRIV_H */
