/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_port.h: the platform port of the stack: one safety UDP socket, the peer table, the receive
 * and send state machines, the time base and the flash service for os_sod.
 *
 * Wire frames: os_port_send(conn, buf, len, urgent) is the only send entry; frames are encoded
 * by os_frame before they reach it. DEVICE: conn 0 is the CONTROLLER. CONTROLLER: conn k is device
 * k (0..6),
 * which is also its SN instance k. A datagram from a source not in the table is dropped and
 * counted (a plain filter; the safety check is the profile's SADR, SDN and UDID coding).
 */
#ifndef OS_PORT_H
#define OS_PORT_H

#include "os_frame.h"
#include "os_port_hw.h"
#include "os_types.h"

/** Largest datagram in the queue and rx buffer: OS_FRAME_LEN(16) = 45 B rounded up to 4 B. */
#define OS_PORT_FRAME_MAX 48u
OS_STATIC_ASSERT(OS_PORT_FRAME_MAX >= OS_FRAME_LEN_MAX, "port buffer smaller than a frame");
OS_STATIC_ASSERT(OS_PORT_FRAME_MAX <= 255u, "frame length must fit the uint8_t of os_port_send");

/** Datagram length limits of the safety socket: OS_FRAME_LEN_MIN (n = 0) to the buffer size. */
#define OS_PORT_FRAME_MIN OS_FRAME_LEN_MIN
/** Receive queue and send queue depths. */
#if OS_SNMT_WITH_SCM
#define OS_PORT_TXQ_LEN 8u
#define OS_PORT_RXQ_LEN 8u
#else
#define OS_PORT_TXQ_LEN 4u
#define OS_PORT_RXQ_LEN 4u
#endif
/** Upper bound of key port.jobs_per_pass. */
#define OS_PORT_JOBS_MAX 7u
/** Microseconds per second. */
#define OS_PORT_US_PER_S 1000000u
/** Ticks per second of the 100 us time base. */
#define OS_PORT_TICK_HZ (OS_PORT_US_PER_S / OS_CT_US)
/** Value of os_port_rti_prescale for a clock that is not a multiple of the tick rate. */
#define OS_PORT_PRESCALE_BAD 0xFFFFFFFFu
/** os_port_init return codes. */
#define OS_PORT_OK 0
#define OS_PORT_E_CFG 1  /* bad configuration */
#define OS_PORT_E_TIME 2 /* seam refused the time base */
#define OS_PORT_E_OPEN 3 /* seam refused the socket */
/** Time base self-check: ticks to wait for, accepted overshoot, bound of the polling loop. */
#define OS_PORT_SELFTEST_TICKS 10u
#define OS_PORT_SELFTEST_SLACK 1u
#define OS_PORT_SELFTEST_SPINS 200000u

/** Peer table row, 12 B. */
typedef struct {
    uint8_t ip[4];          /* peer IPv4 address */
    uint16_t port;          /* peer UDP port */
    uint16_t rx_ok, tx_ok;  /* saturating counters */
    uint16_t drop;          /* datagrams of this source dropped */
} os_port_peer_t;

/** Port configuration, built by the integrator from the `site` data and the build keys. */
typedef struct {
    os_port_peer_t peer[OS_NLINKS]; /* one row per link (const after boot except counters) */
    uint8_t n_peers;                /* 1 (DEVICE) or 1..7 (CONTROLLER) */
    uint16_t local_port;            /* key port.local_port */
    uint32_t rti_clk_hz;            /* key port.rti_clk_hz */
    uint16_t tx_stale_ms;           /* key port.tx_stale_ms */
    uint8_t jobs_per_pass;          /* key port.jobs_per_pass */
} os_port_cfg_t;

/** One received datagram taken from the port, 50 B. */
typedef struct {
    uint8_t conn, len;
    uint8_t b[OS_PORT_FRAME_MAX];
} os_port_rx_t;

/** Port counters (reach the ID frame and the black box). */
typedef enum {
    OS_PORT_CTR_RX_DROP = 0, /* bad source, length or queue */
    OS_PORT_CTR_TX_REFUSED,  /* queue full */
    OS_PORT_CTR_TX_STALE,    /* queue slot older than tx_stale_ms */
    OS_PORT_CTR_RX_RESYNC,   /* receive pointer shadow differed from the chip */
    OS_PORT_CTR_COUNT
} os_port_ctr_t;

/** BOOT: open the socket, start the time base, clear the queue. Returns: 0 ok. */
int os_port_init(const os_port_cfg_t *c);
/** BOOT, once: the time base advanced as expected. Returns: 0 = pass. */
int os_port_selftest(void);
/** Every pass: poll the seam, advance the receive and send steps. Args: now_us. */
void os_port_poll(uint32_t now_us);
/** Take one received datagram. Returns: 1 if copied to *o, 0 if none. */
int os_port_rx_take(os_port_rx_t *o);
/**
 * Queue one encoded frame. Args: conn link index, b frame bytes, len length, urgent leaves
 * first. Returns: 0 queued, 1 refused (counted).
 */
int os_port_send(uint8_t conn, const uint8_t *b, uint8_t len, uint8_t urgent);
/** Time in 100 us ticks, wraps at 2^32. */
uint32_t os_port_time_ticks(void);
/** Time in microseconds (ticks x 100, mod 2^32); differences stay exact across the wrap. */
uint32_t os_port_time_us(void);
/** Consecutive time: the low 16 bit of the ticks. */
uint16_t os_port_ct(void);
/** CRC-32 of the firmware image that boot computed. */
uint32_t os_port_fw_crc(void);
/** Read a port counter. Args: c. Returns: value, 0 if out of range. */
uint32_t os_port_stat(uint8_t c);
/**
 * RTI counter prescale register value for a one-tick-per-100-us time base.
 * Args: rti_clk_hz. Returns: rti_clk_hz / 10,000 - 1, or OS_PORT_PRESCALE_BAD if the clock is
 * not a multiple of 10,000 Hz.
 */
uint32_t os_port_rti_prescale(uint32_t rti_clk_hz);
/** Peer table row with its counters. Args: i link. Returns: row, NULL if i is out of range. */
const os_port_peer_t *os_port_peer(uint8_t i);
/** Number of jobs the executive may run per pass (validated at init). Returns: 1..7. */
uint8_t os_port_jobs_per_pass(void);
/**
 * Allow or forbid the flash service (BOOT and IDLE with relays down only).
 * Args: on 1 allows. Allowed after os_port_init until the integrator calls this with 0.
 */
void os_port_flash_allow(uint8_t on);
/** Call the installed watchdog service (no-op without one); the flash seam calls it in waits. */
void os_port_wdg_service(void);
/** Install the watchdog service called before and after every flash step. Args: fn or NULL. */
void os_port_set_wdg_hook(void (*fn)(void));
/** Store a 16 bit value big endian. Args: p, v. */
void os_put_be16(uint8_t *p, uint16_t v);
/** Read a 16 bit big endian value. Args: p. Returns: value. */
uint16_t os_get_be16(const uint8_t *p);

/* Flash service for os_sod (commissioning slots): blocking, bounded. Erase and write are
 * BOOT or IDLE only (os_port_flash_allow); read is always allowed. */
/** Erase a slot. Args: slot. Returns: OS_FLASH_* (0 ok, 1 timeout, 2 ECC, 3 not allowed). */
int os_port_flash_erase_slot(uint8_t slot);
/** Program bytes. Args: off, p, n. Returns: OS_FLASH_*. */
int os_port_flash_write(uint32_t off, const uint8_t *p, uint16_t n);
/** Read bytes. Args: off, p out, n. Returns: OS_FLASH_*. */
int os_port_flash_read(uint32_t off, uint8_t *p, uint16_t n);

#endif /* OS_PORT_H */
