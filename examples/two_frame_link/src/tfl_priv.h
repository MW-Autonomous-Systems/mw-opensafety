/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * tfl_priv.h: state and helpers shared by the tfl files (tfl.c, tfl_device.c,
 * tfl_controller.c). Internal: not a public interface.
 */
#ifndef TFL_PRIV_H
#define TFL_PRIV_H

#include "tfl.h"

#define LINK_DOWN_US (OS_DERIVED_LINK_DOWN_MS * OS_US_PER_MS)
#define RETURN_LOSS_US (OS_EXAMPLE_RETURN_LOSS_MS * OS_US_PER_MS)
#define FRAME_PERIOD_US (OS_EXAMPLE_COMMAND_PERIOD_MS * OS_US_PER_MS)
/* Reason: a timestamp older than this is dropped (valid bit cleared), so the 2^32 us wrap
 * (71 min) can never make an old time look recent; it is above every age that is tested. */
#define STALE_US (TFL_AGE_SAT_MS * OS_US_PER_MS)
#define CMD_FLAGS_MASK (OS_CMD_ENABLE | OS_CMD_STOP_THIS | OS_CMD_STOP_ALL | OS_CMD_ESTOP)
#define CMD_STOPS (OS_CMD_STOP_THIS | OS_CMD_STOP_ALL | OS_CMD_ESTOP)
#define CMD_OFF_FLAGS 2u
#define CMD_OFF_INSTALL 3u
#define U8_MAX 0xFFu
#define STAGGER_MAX 7u /* largest link count the stagger table covers */
#define MS_RECIP 1099511628ull /* ceil(2^40 / OS_US_PER_MS) */
#define MS_SHIFT 40u
#define U16_MAX 0xFFFFu

/* State (defined in tfl.c). Link i is SN instance i. */
extern tfl_link_t tfl_i_lk[TFL_LINKS];
extern tfl_io_t tfl_i_io;
extern uint8_t tfl_i_nl;                    /* links served, 0 until tfl_init succeeded */
extern uint32_t tfl_i_tick_us;              /* time of the last tfl_tick */
extern uint16_t tfl_i_device[TFL_LINKS];  /* commissioned device ID per link */
extern uint32_t tfl_i_install[TFL_LINKS]; /* commissioned install code per link */
#if OS_SNMT_WITH_SCM
extern tfl_ret_t tfl_i_ret[TFL_LINKS];
#endif

/** Cause of the strongest stop bit. Args: stop bits. Returns: tfl_cause_t, TFL_C_NONE if none. */
tfl_cause_t tfl_i_stop_cause(uint8_t stop);
/** Saturating 16 bit counter step. Args: v. Returns: v + 1 or v. */
uint16_t tfl_i_sat16(uint16_t v);
/** Age in us of a timestamp. Args: then. Returns: tfl_i_tick_us - then (mod 2^32). */
uint32_t tfl_i_age_us(uint32_t then);
/** Cause of the loss of the Rx data. Args: why os_spdo reason. Returns: tfl_cause_t. */
tfl_cause_t tfl_i_loss_cause(os_safe_cause_t why);
/** The Rx data is not LIVE: effective flags are stop this device. Args: l, c cause. */
void tfl_i_link_lost(tfl_link_t *l, tfl_cause_t c);
/** Returns 1 if link i is served. Args: i. */
uint8_t tfl_i_link_ok(uint8_t i);
/** Receive step of link i. Args: i, now_us. Only the variant's own one is defined. */
void tfl_i_rx_cmd(uint8_t i, uint32_t now_us);
void tfl_i_rx_sts(uint8_t i, uint32_t now_us);
/** CONTROLLER: recompute ret_ok of link i. Args: i. */
void tfl_i_ret_update(uint8_t i);

#endif /* TFL_PRIV_H */
