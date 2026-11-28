/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * udp_seam.h: UDP transport of the interop harness (udp_seam.c). os_port_hw_fake.c is built
 * with os_hw_udp_open/rx/tx renamed to fake_*, and the three functions of this file are
 * the seam the stack links against (see os_port_hw.h for the contract of os_hw_udp_*).
 * Test tool only.
 */
#ifndef UDP_SEAM_H
#define UDP_SEAM_H

#include <stdint.h>
#include <stdio.h>

/** Set the trace file (NULL = none); lines are "<us> TX|RX port=<n> <hex>". */
void udp_seam_set_trace(FILE *f);
/** Datagrams delivered to the stack, sent by it, and skipped (too long). Returns: counts. */
uint32_t udp_seam_rx_count(void);
uint32_t udp_seam_tx_count(void);
uint32_t udp_seam_rx_skipped(void);

/** Time in 100 us ticks since power on, continuous across the wrap of the 32 bit RTI counter. */
uint32_t udp_seam_now_ticks(void);

/** Send the held transmit datagrams that are due (called once per pass). */
void udp_seam_flush(void);

/** Take the datagram a hold rule parked (copied to out). Returns: its length, 0 if none. */
uint16_t udp_seam_take(uint8_t *out, uint16_t cap);
/** Send a datagram to the port of the last parked one. Returns: 0 sent, 1 nothing sent. */
int udp_seam_put(const uint8_t *b, uint16_t n);

#endif /* UDP_SEAM_H */
