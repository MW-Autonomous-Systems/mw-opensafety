/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * tfl_hooks.c: the glue between the two-frame safety link example and os_stack: the hook table
 * the application installs with os_stack_set_app. It binds tfl to the stack's records, and in
 * the controller configuration writes the first command frame of every link (no enable, no
 * stop) so a link that comes up always has a defined frame to send.
 */
#include "tfl.h"

/** BOOT hook: bind the table of record accessors and start the example. Returns: 0 ok. */
static int hook_init(os_sod_t *sod, os_spdo_t *spdo, uint32_t now_us)
{
    tfl_io_t io;

    tfl_io_default(&io, sod, spdo);
    tfl_bind(&io);
    if (tfl_init(TFL_LINKS, now_us) != TFL_OK) {
        return 1;
    }
#if OS_SNMT_WITH_SCM
    for (uint8_t i = 0u; i < OS_NLINKS; i++) { /* the first command of each link */
        tfl_controller_cmd(i, 0u);
    }
#endif
    return 0;
}

/** Urgent hook: 1 if the example has an urgent frame for the link. Args: link. */
static uint8_t hook_urgent(uint8_t link)
{
#if OS_SNMT_WITH_SCM
    return (uint8_t)(tfl_tx_take(link) == TFL_TX_URGENT);
#else
    (void)link; /* Reason: only the controller sends command frames, so no urgent frame exists */
    return 0u;
#endif
}

static const os_stack_app_t hooks = {hook_init, tfl_tick, tfl_sn_op, hook_urgent,
                                     tfl_stagger_us};

const os_stack_app_t *tfl_stack_app(void) { return &hooks; }
