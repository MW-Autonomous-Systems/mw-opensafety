/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_f021.h: the few TI F021 Flash API entry points the target seam calls, declared here so
 * the stack builds without the TI header. Document: TI SPNU501 (F021 Flash API Reference
 * Guide); device data flash: TMS570LS1114 data SPNS188B (data flash = flash bank 7, the EEPROM
 * emulation bank). The library itself is linked at application level (its code runs from RAM,
 * in RAM); the `target` library of this tree compiles against these prototypes but does not
 * link it.
 *
 * ASSUMED, not read from the PDF here: every value below was recalled from F021.h and must be
 * compared with the TI header of the library version that is linked (os/README.md, "Waits for
 * the bench"). Enumerations are 32 bit in the EABI, so they are declared as uint32_t.
 */
#ifndef OS_F021_H
#define OS_F021_H

#include <stdint.h>

/** Fapi_Status_Success: the first enumerator of Fapi_StatusType (SPNU501 Fapi_StatusType). */
#define OS_F021_OK 0u
/** Fapi_EraseSector of Fapi_FlashStateCommandsType (SPNU501). */
#define OS_F021_CMD_ERASE_SECTOR 0x0006u
/** Fapi_AutoEccGeneration of Fapi_FlashProgrammingCommandsType (SPNU501). */
#define OS_F021_MODE_AUTO_ECC 1u
/** Fapi_Status_FsmReady of Fapi_FlashStatusType (SPNU501); Fapi_Status_FsmBusy is 0. */
#define OS_F021_FSM_READY 1u

/** SPNU501 Fapi_initializeFlashBanks. Args: hclk_mhz. */
uint32_t Fapi_initializeFlashBanks(uint32_t hclk_mhz);
/** SPNU501 Fapi_setActiveFlashBank. Args: bank. */
uint32_t Fapi_setActiveFlashBank(uint32_t bank);
/** SPNU501 Fapi_enableEepromBankSectors. Args: sectors 0..31 mask, sectors 32..63 mask. */
uint32_t Fapi_enableEepromBankSectors(uint32_t low, uint32_t high);
/** SPNU501 Fapi_issueAsyncCommandWithAddress. Args: command, sector start address. */
uint32_t Fapi_issueAsyncCommandWithAddress(uint32_t command, uint32_t *address);
/** SPNU501 Fapi_issueProgrammingCommand. Args: address, data, bytes, ecc (0), ecc bytes, mode. */
uint32_t Fapi_issueProgrammingCommand(uint32_t *address, uint8_t *data, uint32_t bytes,
                                      uint8_t *ecc, uint32_t ecc_bytes, uint32_t mode);
/** SPNU501 Fapi_checkFsmForReady. Returns: OS_F021_FSM_READY when idle. */
uint32_t Fapi_checkFsmForReady(void);
/** SPNU501 Fapi_getFsmStatus. Returns: 0 if the last command succeeded. */
uint32_t Fapi_getFsmStatus(void);

#endif /* OS_F021_H */
