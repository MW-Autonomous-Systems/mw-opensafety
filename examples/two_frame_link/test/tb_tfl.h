/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * tb_tfl.h: test bench of the tfl suites: a fake of the tfl_io_t table with one scripted
 * state per link, a bench clock and a boot helper.
 */
#ifndef TB_APP_H
#define TB_APP_H

#include "tfl.h"

/** Device ID of link i is TBA_DEVICE + i; every link has install code TBA_INSTALL. */
#define TBA_DEVICE 0x1234u
#define TBA_INSTALL 0xA1B2C3D4u

/** Scripted state of one link. */
typedef struct {
    os_rx_data_t st;
    os_safe_cause_t why;
    uint8_t peek_on, peek[7];
    os_cmd_t cmd;
    os_sts_t sts;
    os_sod_ident_t id;
    uint8_t txseq, scm_op;
    uint32_t puts, cmd_sets, sts_sets; /* calls of tx_put, cmd_set, sts_set */
    os_cmd_t last_cmd;                 /* last record written by tfl */
    os_sts_t last_sts;
} tba_link_t;

extern tba_link_t tba[TFL_LINKS];
/** Bench time in microseconds. */
extern uint32_t tba_now;

/** Reset the scripted state and bind the fake table; does not call tfl_init. */
void tba_reset(void);
/** tba_reset then tfl_init(n, tba_now) with the standard identities. Args: n. */
void tba_boot(uint8_t n);
/** Advance the bench clock by ms and run tfl_tick. Args: ms. */
void tba_tick(uint32_t ms);
/** DEVICE: script link i as LIVE with an CMD and tick one millisecond. Args: i, seq, flags. */
void tba_cmd(uint8_t i, uint8_t seq, uint8_t flags);
/**
 * CONTROLLER: script link i as LIVE with an STS and tick one millisecond. Args: i, seq, echo,
 * state.
 */
void tba_sts(uint8_t i, uint8_t seq, uint8_t echo, uint8_t state);

#endif
