/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_port_hw_fake.h: test controls of the fake hardware seam (host build only).
 * Purpose: let a test set and advance the clock, inject received datagrams, pop sent
 * datagrams, hold a RAM flash image with fault switches and install the fault injector.
 * The seam itself is os_port_hw.h.
 */
#ifndef OS_PORT_HW_FAKE_H
#define OS_PORT_HW_FAKE_H

#include "os_port_hw.h"

/** Entries each datagram queue holds. */
#define OS_FAKE_QUEUE_LEN 16u
/** Bytes per flash slot of the fake image; two slots (OS_SOD_SLOT_MAX is 1700). */
#define OS_FAKE_FLASH_SLOT_BYTES 2048u
#define OS_FAKE_FLASH_BYTES (2u * OS_FAKE_FLASH_SLOT_BYTES)
/** Value of an erased flash byte. */
#define OS_FAKE_FLASH_ERASED 0xFFu

/** Flash operations a fault can be attached to. */
typedef enum {
    OS_FAKE_OP_READ = 0, OS_FAKE_OP_ERASE, OS_FAKE_OP_PROGRAM, OS_FAKE_OP_VERIFY, OS_FAKE_OP_COUNT
} os_fake_flash_op_t;

/** Reset every state of the fake to power-on (clock 0, queues empty, flash erased, no faults). */
void os_fake_reset(void);

/* clock */
/** Set the tick counter (100 us). Args: ticks. */
void os_fake_set_ticks(uint32_t ticks);
/** Advance the tick counter. Args: ticks. */
void os_fake_advance_ticks(uint32_t ticks);
/** Each os_hw_ticks() call adds this many ticks after it returns (0 = off). Args: step. */
void os_fake_set_auto_step(uint32_t step);
/** Set the raw RTI counter value (otherwise it follows ticks x 100 at 10 MHz units). */
void os_fake_set_rti_raw(uint32_t raw);
/** Make os_hw_time_init() fail (1) or succeed (0). Args: refuse. */
void os_fake_refuse_time_init(int refuse);
/** Last clock handed to os_hw_time_init, and last port handed to os_hw_udp_open. */
uint32_t os_fake_last_rti_clk_hz(void);
uint16_t os_fake_last_open_port(void);

/* datagrams */
/** Queue a datagram for os_hw_udp_rx. Returns: 0 queued, 1 queue full. */
int os_fake_inject_datagram(const uint8_t ip[4], uint16_t port, const uint8_t *buf, uint16_t len);
/** Queue a skipped datagram: os_hw_udp_rx returns -1 once for it. Returns: 0 or 1 if full. */
int os_fake_inject_skipped(void);
/** Pop the oldest sent datagram. Returns: 1 and fills the outputs, 0 if none. */
int os_fake_pop_sent(uint8_t ip[4], uint16_t *port, uint8_t *buf, uint16_t cap, uint16_t *len);
/** Number of sent datagrams waiting. Returns: count. */
uint16_t os_fake_sent_count(void);
/** Make os_hw_udp_tx refuse (1) as if the socket were busy. Args: refuse. */
void os_fake_refuse_tx(int refuse);

/** Make os_hw_udp_open() fail (1) or succeed (0). Args: refuse. */
void os_fake_refuse_open(int refuse);
/** Set the value os_hw_rx_resync() returns. Args: n. */
void os_fake_set_rx_resync(uint32_t n);

/* flash */
/** Pointer to the RAM flash image (OS_FAKE_FLASH_BYTES), for tests to read and patch. */
uint8_t *os_fake_flash_image(void);
/** Attach a fault to the nth next call (1 = the next one) of an operation. Args: op, nth, code. */
void os_fake_flash_fault(os_fake_flash_op_t op, uint32_t nth, int code);
/** Program stops after n bytes and returns OS_FLASH_TIMEOUT (a power cut); 0 = off. */
void os_fake_flash_cut_after(uint16_t n);
/** Flip one bit of the image (an ECC-style corruption seen by read and verify). */
void os_fake_flash_flip_bit(uint32_t off, uint8_t bit);
/** Count of calls to an operation since reset. Returns: count. */
uint32_t os_fake_flash_calls(os_fake_flash_op_t op);

/* firmware CRC and the CRC self-check */
/** Set the value os_hw_fw_crc() returns. Args: crc. */
void os_fake_set_fw_crc(uint32_t crc);
/** Set the result os_hw_crc_selfcheck() returns (0 pass). Args: result. */
void os_fake_set_crc_selfcheck(int result);

#endif /* OS_PORT_HW_FAKE_H */
