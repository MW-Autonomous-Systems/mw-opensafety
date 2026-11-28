/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_port_hw_tms570.h: what the application's boot code hands to the target seam
 * (os_port_hw_tms570.c).
 */
#ifndef OS_PORT_HW_TMS570_H
#define OS_PORT_HW_TMS570_H

#include <stdint.h>

/**
 * Hand over the boot results. Call once at BOOT, before os_port_selftest.
 * Args: fw_crc the CRC-32 boot computed over the image (returned by os_hw_fw_crc), crc_check a
 * function that checks the hardware CRC engine against a known vector and returns 0 on pass
 * (NULL = no check available: os_hw_crc_selfcheck then reports a failure, never a pass).
 */
void os_hw_tms570_boot(uint32_t fw_crc, int (*crc_check)(void));

#endif /* OS_PORT_HW_TMS570_H */
