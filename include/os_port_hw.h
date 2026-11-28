/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_port_hw.h: the hardware seam under os_port. Everything the stack needs from the board goes
 * through these functions, so the same source runs on the host (fake, port/host) and on the
 * TMS570 (port/tms570: W5500 UDP, RTI counter, F021 flash).
 *
 * Time is in 100 us CT ticks (a u32 that wraps every 119 h; 2^16 divides 2^32 so the low 16 bit
 * are the CT). Every call is non-blocking and bounded; the flash calls are the only ones that
 * may take a bounded time and are allowed in BOOT and IDLE only (flash.timeout_ms).
 */
#ifndef OS_PORT_HW_H
#define OS_PORT_HW_H

#include "os_types.h"

/** Flash result codes. */
#define OS_FLASH_OK 0
#define OS_FLASH_TIMEOUT 1
#define OS_FLASH_ECC 2
#define OS_FLASH_NOT_ALLOWED 3

/** Datagram sizes of the safety socket in bytes (OS_FRAME_LEN(16) = 45, rounded up to 4). */
#define OS_HW_DGRAM_MAX 48u

/** Direction tag given to the fault injector. */
#define OS_HW_DIR_RX 0
#define OS_HW_DIR_TX 1

/** Time base in 100 us ticks, free running from init, never stopped. Returns: ticks. */
uint32_t os_hw_ticks(void);
/** Raw RTI counter value (for the time base self-check and cycle measurements). */
uint32_t os_hw_rti_raw(void);
/** Start the free-running time base. Args: rti_clk_hz. Returns: 0 ok, non-zero on refusal. */
int os_hw_time_init(uint32_t rti_clk_hz);

/**
 * Poll the safety socket for one datagram. Args: src_ip (4 bytes out), src_port out, buf,
 * cap its size, len out. Returns: 1 if a datagram was copied (len set), 0 if none, -1 if one
 * was skipped (too long or too short) and counted by the seam.
 */
int os_hw_udp_rx(uint8_t src_ip[4], uint16_t *src_port, uint8_t *buf, uint16_t cap,
                 uint16_t *len);
/**
 * Queue one datagram to a destination. Args: dst_ip (4 bytes), dst_port, buf, len.
 * Returns: 0 queued, 1 refused (busy or queue full).
 */
int os_hw_udp_tx(const uint8_t dst_ip[4], uint16_t dst_port, const uint8_t *buf, uint16_t len);
/**
 * Times the seam found its receive-pointer shadow different from the chip at the periodic
 * self-check and re-read it. Returns: running count.
 */
uint32_t os_hw_rx_resync(void);
/** Open the safety socket on a local port. Args: port. Returns: 0 ok. */
int os_hw_udp_open(uint16_t port);

/** Data-flash read. Args: off byte offset, p out, n bytes. Returns: OS_FLASH_*. */
int os_hw_flash_read(uint32_t off, uint8_t *p, uint16_t n);
/** Erase one commissioning slot. Args: slot 0 or 1. Returns: OS_FLASH_*. */
int os_hw_flash_erase(uint8_t slot);
/** Program bytes into erased flash (no overwrite). Args: off, p, n. Returns: OS_FLASH_*. */
int os_hw_flash_program(uint32_t off, const uint8_t *p, uint16_t n);
/** Verify flash against a buffer. Args: off, p, n. Returns: OS_FLASH_OK or OS_FLASH_ECC. */
int os_hw_flash_verify(uint32_t off, const uint8_t *p, uint16_t n);

/** CRC-32 of the firmware image as boot computed it (not a second scan). */
uint32_t os_hw_fw_crc(void);
/** Self-check of the hardware CRC engine against a known vector. Returns: 0 pass. */
int os_hw_crc_selfcheck(void);

#ifdef OS_HOST_TEST
/**
 * Fault injector, host build only: called for every datagram before it is delivered (rx, before
 * os_frame_decode) or sent (tx). It may change the bytes or the length. Returns: 1 to deliver,
 * 0 to drop. NULL means no injector.
 */
extern int (*os_hw_fi_filter)(int dir, uint8_t *buf, uint16_t *len);
#endif

#endif /* OS_PORT_HW_H */
