/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * tfl.h: the two-frame safety link example: CMD and STS meaning, link state, enable and stop logic.
 * A worked example of an application above os_stack; the stack does not depend on it.
 *
 * Rule of the example: a flag only adds a stop.
 *
 * tfl pulls: it reads the typed records of os_sod after os_spdo mapped a frame. Link i is
 * SN instance i (0 on the DEVICE, 0..6 on the CONTROLLER). All calls run in the cooperative
 * executive,
 * never in an interrupt; none waits or allocates. It reports; fsm, timers and fault decide.
 */
#ifndef TFL_H
#define TFL_H

#include "os_sod.h"
#include "os_spdo.h"
#include "os_stack.h"
#include "os_types.h"

/** Links of this build: SN instances (1 DEVICE, 7 CONTROLLER). */
#define TFL_LINKS OS_NLINKS
/** Device state codes. */
#define TFL_ST_IDLE 0u
#define TFL_ST_ARMED 1u
#define TFL_ST_CONTROL 2u
#define TFL_ST_DEGRADED 3u
#define TFL_ST_STOPPED 4u
#define TFL_ST_BOOT 5u
#define TFL_ST_TAKEOVER 6u
#define TFL_ST_LOCKOUT 7u
/** Largest device state code a CONTROLLER accepts in an STS. */
#define TFL_ST_MAX TFL_ST_LOCKOUT
/** Device enable_age_ms saturation value. */
#define TFL_AGE_SAT_MS 65535u
/** Tx event kinds returned by tfl_tx_take. */
#define TFL_TX_NONE 0u
#define TFL_TX_NORMAL 1u
#define TFL_TX_URGENT 2u
/** tfl_init return codes. */
#define TFL_OK 0
#define TFL_E_ARG 1   /* link count out of range */
#define TFL_E_BIND 2  /* tfl_bind not called */
#define TFL_E_IDENT 3 /* device ID or install code is 0 */

/** CMD flag bits (controller to device). */
#define OS_CMD_ENABLE 0x01u    /* b0 enable held */
#define OS_CMD_STOP_THIS 0x02u /* b1 stop this device */
#define OS_CMD_STOP_ALL 0x04u  /* b2 stop all devices */
#define OS_CMD_ESTOP 0x08u     /* b3 physical E-STOP active */
#define OS_CMD_RESERVED 0xF0u  /* b4..b7 must be 0 */
#define OS_CMD_SAFE 0x02u      /* effective flags when not LIVE: stop this device */

/** Cause of the last stop or loss, for the fault code and the ID frame. */
typedef enum {
    TFL_C_NONE, TFL_C_STOP_THIS, TFL_C_STOP_ALL, TFL_C_ESTOP, TFL_C_LINK_DOWN, TFL_C_BAD_RUN,
    TFL_C_SN_NOT_OP, TFL_C_SCT, TFL_C_TIMESYNC
} tfl_cause_t; /* uint8_t storage */

/** Bits of tfl_link_t.valid. */
#define TFL_V_OK 0x01u   /* last_ok_us is a real time */
#define TFL_V_EN 0x02u   /* last_enable_us is a real time */
#define TFL_V_SEEN 0x04u /* seen_seq holds a sequence number */
#define TFL_V_OP 0x08u   /* the SN is in OPERATIONAL */
#define TFL_V_REC 0x10u  /* the Tx record was written once (STS DEVICE, CMD CONTROLLER) */

/** Reasons of a frame refused by tfl (rej_cause), never an os_rej_t. */
typedef enum {
    TFL_REJ_NONE = 0, TFL_REJ_FLAGS, TFL_REJ_DEVICE, TFL_REJ_INSTALL,
    TFL_REJ_STATE, TFL_REJ_ECHO
} tfl_rej_t;

/** One per link, 32 B. */
typedef struct {
    uint32_t last_ok_us;     /* last new frame past the checks: the input */
    uint32_t last_enable_us; /* last such frame with b0 set */
    uint16_t acc, rej;       /* saturating counters */
    uint8_t seen_seq;        /* seq of the last CMD handled; new frame = seq differs */
    uint8_t flags;           /* effective flags b0..b3, held at stop (02h) unless LIVE */
    uint8_t cause;           /* tfl_cause_t */
    uint8_t rej_cause;       /* last reject reason, diagnosis */
    uint8_t echo_seq;        /* DEVICE: goes into STS */
    uint8_t live;            /* 1 = os_spdo state LIVE and checks passed on the last frame */
    uint8_t cmd, sent;       /* CONTROLLER: wanted and last sent flags */
    uint8_t valid;           /* TFL_V_* bits: timestamps and flags that hold real data */
    uint8_t stop;            /* stop bits b1..b3 of the newest frame (or of a peeked one) */
    uint8_t rej_run;         /* rejects since the last good frame, saturating (BAD_RUN) */
    uint8_t pend;            /* CONTROLLER: TFL_TX_* event not yet taken */
    uint16_t sts_fault;       /* DEVICE: last values written into the STS record */
    uint8_t sts_state, sts_echo;
    uint8_t pad;
} tfl_link_t;

/** CONTROLLER only, per device, 12 B: the STS view. */
typedef struct {
    uint32_t last_ret_us;
    uint16_t ret_fault;
    uint8_t ret_state, ret_ok, ret_age, pad;
} tfl_ret_t;

/**
 * What tfl needs of os_sod, os_spdo and os_snmt, as a table so a test can substitute a
 * fake. tfl_io_default fills it with the real calls. Link i is SN instance i.
 */
typedef struct {
    void *ctx;
    /** Identity of a link (device ID, install code). */
    void (*ident)(void *ctx, uint8_t link, os_sod_ident_t *out);
    /** Rx data state of the link's Rx SPDO and the last reason for SAFE. */
    os_rx_data_t (*rx_state)(void *ctx, uint8_t link, os_safe_cause_t *why);
    /** Unsynchronised CMD app bytes (7), or NULL. */
    const uint8_t *(*rx_peek)(void *ctx, uint8_t link);
    void (*cmd_get)(void *ctx, uint8_t link, os_cmd_t *out);
    void (*cmd_set)(void *ctx, uint8_t link, const os_cmd_t *in);
    void (*sts_get)(void *ctx, uint8_t link, os_sts_t *out);
    void (*sts_set)(void *ctx, uint8_t link, const os_sts_t *in);
    /** Pack the link's Tx record and hand its app bytes to os_spdo (new-data event). */
    void (*tx_put)(void *ctx, uint8_t link);
    /** Sequence byte of the newest frame os_spdo built on the link's Tx (CONTROLLER echo check). */
    uint8_t (*tx_seq)(void *ctx, uint8_t link);
    /** CONTROLLER: 1 if the SCM record of the link is in OPERATIONAL. */
    uint8_t (*scm_op)(void *ctx, uint8_t link);
} tfl_io_t;

/** The hook table that installs this example on os_stack (os_stack_set_app). */
const os_stack_app_t *tfl_stack_app(void);

/** Fill io with the real os_sod, os_spdo and os_snmt calls. Args: io out, sod, spdo array. */
void tfl_io_default(tfl_io_t *io, os_sod_t *sod, os_spdo_t *spdo);
/** Install the table (copied), or NULL to unbind. Call before tfl_init. Args: io. */
void tfl_bind(const tfl_io_t *io);

/** Device ID and install code from os_sod. Args: nlinks, now_us. Returns: 0 ok, else error. */
int tfl_init(uint8_t nlinks, uint32_t now_us);
/** Every pass, after the rx job. Args: now_us. */
void tfl_tick(uint32_t now_us);
/** os_snmt enter or leave OPERATIONAL. Args: link, op (1 enter, 0 leave), now_us. */
void tfl_sn_op(uint8_t link, uint8_t op, uint32_t now_us);
/** Returns 1 if LIVE, enable bit set, no stop and the age is below link_down. Args: link. */
uint8_t tfl_enable(uint8_t link);
/** Returns 1 while the newest frame has a stop. Args: link, why (may be NULL). */
uint8_t tfl_stop(uint8_t link, tfl_cause_t *why);
/** Returns 1 if LIVE and the last good frame is younger than link_down. Args: link. */
uint8_t tfl_link_up(uint8_t link);
/** Returns 1 if link up, enable, no stop and the SN is in OPERATIONAL. Args: link. */
uint8_t tfl_arm_ok(uint8_t link);
/** Device enable_age_ms, saturates at 65535. Args: link. Returns: age in ms. */
uint16_t tfl_enable_age_ms(uint8_t link);
/** DEVICE: status from the fsm and fault latch, every pass. Args: state, fault code. */
void tfl_sc_status(uint8_t state, uint16_t fault);
/** CONTROLLER: wanted flags of a device (estop, gwreq, device_tab). Args: link, flags. */
void tfl_controller_cmd(uint8_t link, uint8_t flags);
/** CONTROLLER: the STS view of a device. Args: link. Returns: pointer to the record. */
const tfl_ret_t *tfl_controller_ret(uint8_t link);

/**
 * Cause that forces the safe stop in an application state, else TFL_C_NONE.
 * Args: link, fsm_state TFL_ST_*. Only ARMED, TAKEOVER, CONTROL and DEGRADED stop.
 */
tfl_cause_t tfl_class_s(uint8_t link, uint8_t fsm_state);
/** CONTROLLER: take and clear the Tx event of a link. Returns: TFL_TX_NONE, _NORMAL or _URGENT. */
uint8_t tfl_tx_take(uint8_t link);
/**
 * Offset of the first periodic frame of a link so the links do not send together.
 * Args: link, n_links commissioned links. Returns: link x frame period / n_links in us.
 */
uint32_t tfl_stagger_us(uint8_t link, uint8_t n_links);
/** Read-only view of a link record (diagnosis, tests). Args: link. Returns: NULL if invalid. */
const tfl_link_t *tfl_link(uint8_t link);

#endif /* TFL_H */
