/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_stack.h: the one entry the application uses to run the own openSAFETY stack: init for the
 * variant, one call per 0.5 ms pass in the design order, status and health readers. It owns
 * the module instances (os_sod, os_snmt, os_spdo, os_ssdo, SCM) and wires them: the receive
 * and send jobs, the os_snmt callbacks, the parameter snapshots, the commissioning lock.
 *
 * Call order in the application pass: the fixed part (inputs), the application's own commands
 * (so an urgent frame is built in the same pass), then os_stack_pass, then the application's
 * logic reading its own state. Nothing here waits, allocates or recurses.
 *
 * The application above the stack is a table of hooks (os_stack_app_t, os_stack_set_app); the
 * worked example is examples/two_frame_link.
 */
#ifndef OS_STACK_H
#define OS_STACK_H

#include "os_frame.h"
#include "os_port.h"
#include "os_snmt.h"
#include "os_sod.h"
#include "os_spdo.h"
#include "os_ssdo.h"
#include "os_types.h"

/** os_stack_init return codes: the first failing stage; every stage still runs. */
#define OS_STACK_OK 0
#define OS_STACK_E_PORT 1  /* os_port_init refused (config, time base or socket) */
/* os_port_selftest failed: the application must treat the node as faulty */
#define OS_STACK_E_TIME 2
#define OS_STACK_E_SOD 3   /* no valid parameter block: nodes stay in PRE-OP, not commissioned */
#define OS_STACK_E_SPDO 4  /* an os_spdo snapshot failed its check: that node stays out of OP */
#define OS_STACK_E_APP 5   /* the application's init hook refused: its links are not served */

/** SN_FAIL group and code the set_to_OP gate sends: group 2 "Parameter", code 0 . */
#define OS_STACK_FAIL_GROUP_PARAM 2u
#define OS_STACK_FAIL_CODE_PARAM 0u

/** Hooks of the application above the stack. Every call runs in the cooperative pass. */
typedef struct {
    /** BOOT: bind the application to the stack's records. Returns: 0 ok, else refused. */
    int (*init)(os_sod_t *sod, os_spdo_t *spdo, uint32_t now_us);
    /** Every pass, after the SPDO ticks. */
    void (*tick)(uint32_t now_us);
    /** SN instance `link` entered (op = 1) or left (op = 0) OPERATIONAL. */
    void (*link_op)(uint8_t link, uint8_t op, uint32_t now_us);
    /** Returns 1 if `link` has an urgent frame to send now (and clears that event). */
    uint8_t (*urgent_take)(uint8_t link);
    /** Offset in us of the first periodic frame of `link`, so the links do not send together. */
    uint32_t (*first_frame_offset_us)(uint8_t link, uint8_t n_links);
} os_stack_app_t;

/** The default hooks: an application that does nothing. Returns: the const table. */
const os_stack_app_t *os_stack_no_app(void);
/** Install the application hooks; call before os_stack_init. Args: app (NULL = no_app). */
void os_stack_set_app(const os_stack_app_t *app);

/**
 * BOOT: bring the stack up for this variant. Order: os_frame_init, os_port_init and selftest,
 * os_sod_init, per instance the os_snmt, os_spdo and codec snapshots, the SCM (if built), the
 * application's init hook.
 * Args: port configuration (peer table, local port, time base), now_us time of the call.
 * Returns: OS_STACK_OK or the first failing stage. A failure never stops the other stages, so
 * status and the commissioning path stay readable; the node serves nothing it could not check.
 */
int os_stack_init(const os_port_cfg_t *port, uint32_t now_us);

/**
 * One 0.5 ms pass of the stack, the polled steps plus the background check of
 * os_sod in the spare slot: CT clock, os_port_poll, at most jobs_per_pass jobs (urgent send,
 * receive, due send), os_frame_tick, SN and SCM timers, os_spdo_tick per instance,
 * the application's tick hook, os_sod_bg. Args: now_us from os_port_time_us().
 */
void os_stack_pass(uint32_t now_us);

/** Result of the last os_stack_init. Returns: OS_STACK_OK or the first failing stage. */
int os_stack_init_result(void);
/** Returns 1 if the last init passed, the codec self-checks hold and no block faulted. */
uint8_t os_stack_healthy(void);
/**
 * State of SN instance i (0 on the DEVICE, 0..6 on the CONTROLLER). Returns: INIT if out of range.
 */
os_sn_state_t os_stack_sn_state(uint8_t i);
/** Returns 1 while any SN instance is OPERATIONAL (the commissioning lock follows it). */
uint8_t os_stack_any_op(void);
/** Number of flash slots os_sod ignored at start-up (interrupted write). */
uint8_t os_stack_slot_event(void);
/** The os_sod instance array (commissioning service, diagnosis). Returns: OS_SOD_INST items. */
os_sod_t *os_stack_sod(void);
/** SN instance i (diagnosis, tests). Returns: pointer, NULL if i is out of range. */
const os_sn_t *os_stack_sn(uint8_t i);
/** os_spdo instance i (diagnosis, tests). Returns: pointer, NULL if i is out of range. */
const os_spdo_t *os_stack_spdo(uint8_t i);

#ifdef OS_HOST_TEST
/** Host build only: forget the boot (state as before os_stack_init). */
void os_stack_test_reset(void);
#endif

#endif /* OS_STACK_H */
