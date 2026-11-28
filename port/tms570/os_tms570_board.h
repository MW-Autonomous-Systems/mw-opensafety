/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_tms570_board.h: what the TMS570 example port needs from the board. The RTI register block
 * comes from the TI register header in third_party/ (BSD-2-Clause, kept with its own licence
 * text). The W5500 Ethernet driver and the interrupt pin are NOT part of this repository: the
 * integrator provides the functions declared below (a WIZnet W5500 driver and one GPIO read).
 * WIZnet W5500 datasheet v1.1.0. Every call must be a bounded number of SPI transfers.
 */
#ifndef OS_TMS570_BOARD_H
#define OS_TMS570_BOARD_H

#include <stdint.h>

#include <bsp/ti_herc/reg_rti.h>

/** RTI register block of the TMS570LS11x/12x (TI SPNS188B peripheral map). */
#define RTI (*(volatile tms570_rti_t *)0xFFFFFC00U)

/**
 * Open UDP socket `sock` on `port` with rx_kb and tx_kb KB of buffer; every other socket gets
 * 0 KB so the 16 KB total holds. Returns 1 if the chip reports the UDP state, else 0.
 */
int w5500_sock_open(unsigned sock, unsigned port, unsigned rx_kb, unsigned tx_kb);
/**
 * One received datagram. Returns 1 (copied: src_ip, src_port, buf, *len), 0 if none, -1 if one
 * was skipped (longer than cap) and its buffer space released.
 */
int w5500_sock_rx(unsigned sock, uint8_t src_ip[4], uint16_t *src_port, uint8_t *buf,
                  unsigned cap, unsigned *len);
/** Queue one datagram. Returns 0 queued, 1 refused (previous send running, no room, bad len). */
int w5500_sock_tx(unsigned sock, const uint8_t dst_ip[4], unsigned dst_port, const uint8_t *buf,
                  unsigned len);
/** Compare the receive-pointer shadow with the chip. Returns 1 if they differed (reset). */
int w5500_sock_resync(unsigned sock);
/** Level of the W5500 INTn pin (active low). Returns: 0 low (a datagram is announced), else 1. */
int os_board_eth_int_high(void);

#endif /* OS_TMS570_BOARD_H */
