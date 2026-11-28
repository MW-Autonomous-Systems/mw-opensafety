/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_port_hw_tms570_flash.c: data flash part of the target seam: the two commissioning slots
 * of os_sod on the TMS570LS1114 data flash (bank 7) through the TI F021 Flash API (os_f021.h,
 * SPNU501).
 *
 * Logical offsets are os_sod's (slot k at k x OS_SOD_SLOT_STRIDE); physically each slot owns
 * one erase sector (OS_PORT_FLASH_SECTOR_BYTES, key port.flash_sector_bytes) so a slot
 * erases alone. Operations are blocking and bounded by OS_PORT_FLASH_TIMEOUT_MS; the watchdog is
 * serviced while waiting. ASSUMED values and the unverified ECC reporting wait for the bench.
 */
#include "os_f021.h"
#include "os_port.h"
#include "os_sod.h"

#define SLOT_COUNT 2u
#define PROG_BUF_MAX 8u
#define SECTOR_MASK_SLOTS ((1u << SLOT_COUNT) - 1u)
#define TIMEOUT_TICKS (OS_PORT_FLASH_TIMEOUT_MS * OS_CT_PER_MS)

OS_STATIC_ASSERT(OS_PORT_FLASH_PROG_UNIT_BYTES <= PROG_BUF_MAX, "program unit buffer");
OS_STATIC_ASSERT(OS_SOD_SLOT_STRIDE <= OS_PORT_FLASH_SECTOR_BYTES,
                 "a commissioning slot must fit one erase sector");

static uint8_t flash_ready;

/** Physical address of a logical range. Args: off, n. Returns: address, 0 if not allowed. */
static uint32_t phys(uint32_t off, uint16_t n)
{
    uint32_t slot = off / OS_SOD_SLOT_STRIDE;
    uint32_t within = off % OS_SOD_SLOT_STRIDE;

    if (slot >= SLOT_COUNT || n > OS_SOD_SLOT_STRIDE - within) {
        return 0u;
    }
    return OS_PORT_FLASH_BASE_ADDR + slot * OS_PORT_FLASH_SECTOR_BYTES + within;
}

/** Start the F021 library once and enable the two slot sectors. Returns: OS_FLASH_*. */
static int flash_setup(void)
{
    if (flash_ready != 0u) {
        return OS_FLASH_OK;
    }
    if (Fapi_initializeFlashBanks(OS_PORT_HCLK_MHZ) != OS_F021_OK ||
        Fapi_setActiveFlashBank(OS_PORT_FLASH_BANK) != OS_F021_OK ||
        Fapi_enableEepromBankSectors(SECTOR_MASK_SLOTS, 0u) != OS_F021_OK) {
        return OS_FLASH_NOT_ALLOWED;
    }
    flash_ready = 1u;
    return OS_FLASH_OK;
}

/** Wait for the flash state machine. Returns: OS_FLASH_OK, _TIMEOUT or _ECC (command failed). */
static int fsm_wait(void)
{
    uint32_t t0 = os_hw_ticks();

    while (Fapi_checkFsmForReady() != OS_F021_FSM_READY) {
        os_port_wdg_service();
        if ((uint32_t)(os_hw_ticks() - t0) >= TIMEOUT_TICKS) {
            return OS_FLASH_TIMEOUT;
        }
    }
    return Fapi_getFsmStatus() == 0u ? OS_FLASH_OK : OS_FLASH_ECC;
}

int os_hw_flash_read(uint32_t off, uint8_t *p, uint16_t n)
{
    const volatile uint8_t *src;
    uint32_t a = phys(off, n);
    uint16_t i;

    if (a == 0u) {
        return OS_FLASH_NOT_ALLOWED;
    }
    src = (const volatile uint8_t *)a;
    for (i = 0u; i < n; i++) {
        p[i] = src[i];
    }
    /* ASSUMED: a double-bit ECC error aborts or sets the flash ECC flag; neither is read here
     * (bench item), so this call never returns OS_FLASH_ECC. */
    return OS_FLASH_OK;
}

int os_hw_flash_erase(uint8_t slot)
{
    int r = flash_setup();

    if (slot >= SLOT_COUNT) {
        return OS_FLASH_NOT_ALLOWED;
    }
    if (r != OS_FLASH_OK) {
        return r;
    }
    if (Fapi_issueAsyncCommandWithAddress(
            OS_F021_CMD_ERASE_SECTOR,
            (uint32_t *)(OS_PORT_FLASH_BASE_ADDR + slot * OS_PORT_FLASH_SECTOR_BYTES)) !=
        OS_F021_OK) {
        return OS_FLASH_NOT_ALLOWED;
    }
    return fsm_wait();
}

int os_hw_flash_program(uint32_t off, const uint8_t *p, uint16_t n)
{
    uint32_t a = phys(off, n);
    uint8_t unit[PROG_BUF_MAX];
    int r = flash_setup();
    uint16_t i, k;

    /* Reason: one ECC word is programmed once; a partial or unaligned word could not be
     * completed later, so only whole programming units are accepted. */
    if (a == 0u || (a % OS_PORT_FLASH_PROG_UNIT_BYTES) != 0u ||
        (n % OS_PORT_FLASH_PROG_UNIT_BYTES) != 0u) {
        return OS_FLASH_NOT_ALLOWED;
    }
    for (i = 0u; r == OS_FLASH_OK && i < n; i = (uint16_t)(i + OS_PORT_FLASH_PROG_UNIT_BYTES)) {
        for (k = 0u; k < OS_PORT_FLASH_PROG_UNIT_BYTES; k++) {
            unit[k] = p[i + k]; /* Reason: the API takes a writable buffer */
        }
        if (Fapi_issueProgrammingCommand((uint32_t *)(a + i), unit,
                                         OS_PORT_FLASH_PROG_UNIT_BYTES, 0, 0,
                                         OS_F021_MODE_AUTO_ECC) != OS_F021_OK) {
            return OS_FLASH_NOT_ALLOWED;
        }
        r = fsm_wait();
    }
    return r;
}

int os_hw_flash_verify(uint32_t off, const uint8_t *p, uint16_t n)
{
    const volatile uint8_t *src;
    uint32_t a = phys(off, n);
    uint16_t i;

    if (a == 0u) {
        return OS_FLASH_NOT_ALLOWED;
    }
    src = (const volatile uint8_t *)a;
    for (i = 0u; i < n; i++) {
        if (src[i] != p[i]) {
            return OS_FLASH_ECC;
        }
    }
    return OS_FLASH_OK;
}
