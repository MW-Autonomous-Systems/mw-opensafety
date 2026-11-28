/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_port_hw_tms570.c: the target hardware seam under os_port (os_port_hw.h) for the
 * TMS570LS1114: W5500 safety socket through the bring-up driver ../../../src/w5500.c and the
 * SPI of ../../../src/board.c, and the 100 us time base on RTI counter block 1. The data flash
 * (bank 7) is in os_port_hw_tms570_flash.c; the firmware CRC and the CRC-engine check are
 * handed in by the boot code (os_port_hw_tms570.h).
 * Everything marked ASSUMED waits for the bench
 * (os/README.md, "Waits for the bench"). Not built for the host; the host uses os_port_hw_fake.
 * Calls are synchronous groups of SPI transfers (blocking SPI of board.c), each bounded; the
 * flash calls are the only ones that wait, bounded by OS_PORT_FLASH_TIMEOUT_MS.
 */
#include "os_port_hw_tms570.h"

#include "os_port.h"
#include "os_tms570_board.h"

/* Reason: a datagram that arrives while INTn is not seen (to confirm: RECV re-raise) is found
 * by polling the chip once a second; the same pass compares the receive pointer shadow. */
#define CHIP_POLL_TICKS (OS_PORT_TICK_HZ)
#define RAW_READ_TRIES 2u

static uint32_t last_chip_poll, rx_resync_count, fw_crc_boot;
static int (*crc_check_boot)(void);

void os_hw_tms570_boot(uint32_t fw_crc, int (*crc_check)(void))
{
    fw_crc_boot = fw_crc;
    crc_check_boot = crc_check;
}

uint32_t os_hw_fw_crc(void) { return fw_crc_boot; }

int os_hw_crc_selfcheck(void)
{
    /* Reason: without a registered check nothing was measured, so it must not report a pass. */
    return crc_check_boot != NULL ? crc_check_boot() : 1;
}

/* ---- time base: RTI counter block 1 (SPNU489), block 0 stays with the scheduler ----------- */

int os_hw_time_init(uint32_t rti_clk_hz)
{
    uint32_t prescale = os_port_rti_prescale(rti_clk_hz);

    if (prescale == OS_PORT_PRESCALE_BAD) {
        return 1;
    }
    RTI.GCTRL &= ~TMS570_RTI_GCTRL_CNT1EN;
    RTI.CNT[1].CPUCx = prescale; /* one FRC1 increment per (prescale + 1) RTICLK = 100 us */
    RTI.CNT[1].UCx = 0u;
    RTI.CNT[1].FRCx = 0u;
    RTI.GCTRL |= TMS570_RTI_GCTRL_CNT1EN;
    return 0;
}

uint32_t os_hw_ticks(void) { return RTI.CNT[1].FRCx; }

uint32_t os_hw_rti_raw(void)
{
    uint32_t frc = RTI.CNT[1].FRCx;
    uint32_t uc = 0u;
    uint32_t n;

    /* Reason: FRC1 may step between the reads of UC1 and FRC1; the pair is accepted when it
     * did not, else the newer FRC1 is used with a fresh UC1 (at most RAW_READ_TRIES passes). */
    for (n = 0u; n < RAW_READ_TRIES; n++) {
        uint32_t next;
        uc = RTI.CNT[1].UCx;
        next = RTI.CNT[1].FRCx;
        if (next == frc) {
            break;
        }
        frc = next;
    }
    return frc * (RTI.CNT[1].CPUCx + 1u) + uc;
}

/* ---- safety socket ----------------------------------------------------------------------- */

int os_hw_udp_open(uint16_t port)
{
    last_chip_poll = os_hw_ticks();
    return w5500_sock_open(OS_PORT_SAFETY_SOCKET, port, OS_PORT_RX_BUF_KB, OS_PORT_TX_BUF_KB)
               ? 0
               : 1;
}

uint32_t os_hw_rx_resync(void) { return rx_resync_count; }

int os_hw_udp_rx(uint8_t src_ip[4], uint16_t *src_port, uint8_t *buf, uint16_t cap,
                 uint16_t *len)
{
    uint32_t now = os_hw_ticks();
    unsigned n = 0u;
    int r;

    if (os_board_eth_int_high() != 0) { /* INTn high: no datagram announced */
        if ((uint32_t)(now - last_chip_poll) < CHIP_POLL_TICKS) {
            return 0;
        }
        last_chip_poll = now;
        rx_resync_count += (uint32_t)w5500_sock_resync(OS_PORT_SAFETY_SOCKET);
    }
    r = w5500_sock_rx(OS_PORT_SAFETY_SOCKET, src_ip, src_port, buf, cap, &n);
    *len = (uint16_t)n;
    return r;
}

int os_hw_udp_tx(const uint8_t dst_ip[4], uint16_t dst_port, const uint8_t *buf, uint16_t len)
{
    return w5500_sock_tx(OS_PORT_SAFETY_SOCKET, dst_ip, dst_port, buf, len);
}
