/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_spdo_priv.h: constants and internal helpers shared by the files of the SPDO engine
 * (os_spdo.c, os_spdo_rx.c, os_spdo_tx.c, os_spdo_cfg.c). Not a public header.
 * Internal names start with os_spdo_i_.
 */
#ifndef OS_SPDO_PRIV_H
#define OS_SPDO_PRIV_H

#include "os_spdo.h"

/* ID code of the three SPDO frame types in id6 (ID bits 7..2, Tab. 5): 11000x, 11001x, 11010x;
 * bit 0 of id6 is ID bit 2, the connection valid bit. */
#define OS_SPDO_ID_DATA 0x30u
#define OS_SPDO_ID_TREQ 0x32u
#define OS_SPDO_ID_TRES 0x34u
#define OS_SPDO_ID_VALID 0x01u

/** Last two payload bytes are the sequence number and ct_hi, the high byte of the frame CT. */
#define OS_SPDO_TAIL_BYTES 2u
/** Shift that gives the CT high byte. */
#define OS_SPDO_CT_HI_SHIFT 8u
/** Sequence number is one byte: window arithmetic is mod 256. */
#define OS_SPDO_SEQ_MASK 0xFFu
/** TR is 6 bit. */
#define OS_SPDO_TR_MASK 0x3Fu
/** CT order and delay arithmetic is 16 bit; half range is the signed limit. */
#define OS_SPDO_CT_MASK 0xFFFFu
#define OS_SPDO_CT_HALF 0x8000u
/** Largest window or timer in CT (signed 16 bit delay, os_spdo 2.6 check 9). */
#define OS_SPDO_CT_LIMIT 32767u
/** Largest timer in CT whose microsecond value stays below 2^31 (wrap safe compares). */
#define OS_SPDO_TIMER_CT_LIMIT (0x7FFFFFFFu / OS_CT_US)
/** Largest seq window and confirm count the YAML allows (os_spdo 2.9). */
#define OS_SPDO_SEQ_WINDOW_LIMIT 64u
#define OS_SPDO_CONFIRM_LIMIT 8u
/** Largest refresh period, 1C00h/2 (os_spdo 2.3). */
#define OS_SPDO_REFRESH_LIMIT 32767u
/** Both sides of rule 2: request sets that must fit in the cycle. */
#define OS_SPDO_RULE2_SETS 2u
/** Eq. 1 uses 2 x quartz tolerance in ppm over 10^6. */
#define OS_SPDO_PPM_DIV 1000000u
#define OS_SPDO_XTAL_COUNT 2u

/* os_spdo_t.in_op values */
#define OS_SPDO_OP_OFF 0u
#define OS_SPDO_OP_ON 1u
#define OS_SPDO_OP_BAD 2u /* snapshot refused at init: never enters OP */

/* os_spdo_tx_t.flags */
#define OS_SPDO_TXF_DATA_NEW 0x01u
#define OS_SPDO_TXF_ANSWERING 0x02u
#define OS_SPDO_TXF_CVALID_LAST 0x08u
#define OS_SPDO_TXF_CT_VALID 0x10u /* last_tx_ct holds a real value */

/* os_spdo_rx_t.flags */
#define OS_SPDO_RXF_REF_VALID 0x01u
#define OS_SPDO_RXF_BASE_OK 0x02u
#define OS_SPDO_RXF_CVALID_RX 0x04u
#define OS_SPDO_RXF_PEEK_VALID 0x08u

/** Microseconds of n CT ticks. */
#define OS_SPDO_CT_TO_US(n) ((uint32_t)(n) * OS_CT_US)

/** Zero n bytes (no libc memset on the target). Args: p, n. */
void os_spdo_i_zero(void *p, size_t n);
/** Rx data to the safe image with a cause; base cleared. Args: r, cause. */
void os_spdo_i_rx_safe(os_spdo_rx_t *r, os_safe_cause_t cause);
/** Time synchronisation failure: reference and baseline lost, new set at once. Args: r, now. */
void os_spdo_i_sync_fail(os_spdo_rx_t *r, uint32_t now_us);
/** Rx timers of one Rx in OP: SCT and the time synchronisation machine. Args: r, now. */
void os_spdo_i_rx_timers(os_spdo_rx_t *r, uint32_t now_us);
/**
 * TRes handling of one Rx in REQ or WAIT_RES (ignored in the other states).
 * Args: r, f the TRes frame (TADR is ours), now. Returns: NONE to go on, else TR or EARLY.
 */
os_rej_t os_spdo_i_sync_rx(os_spdo_rx_t *r, const os_frame_t *f, uint32_t now_us);
/** Reset one Rx at enter_op. Args: r, now. */
void os_spdo_i_rx_enter(os_spdo_rx_t *r, uint32_t now_us);
/** Returns the Rx bound to Tx t that is in REQ with TReq still to send, else NULL. */
os_spdo_rx_t *os_spdo_i_treq_rx(os_spdo_t *s, uint8_t t);
/** Connection valid bit for Tx t: AND over the active Rx bound to it, 1 if none. */
uint8_t os_spdo_i_cvalid(const os_spdo_t *s, uint8_t t);

#endif /* OS_SPDO_PRIV_H */
