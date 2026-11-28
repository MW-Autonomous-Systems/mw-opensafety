/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_snmt_priv.h: constants and helpers shared by os_snmt.c (SN machine) and os_scm.c (minimal
 * SCM) of the safety-node stack. Not a public header.
 */
#ifndef OS_SNMT_PRIV_H
#define OS_SNMT_PRIV_H

#include "os_snmt.h"

/* Frame ID codes, ID byte bits 7..2 (Tab. 27,. */
#define SNMT_ID_REQ_UDID 0x28u      /* 101000b SNMT_Request_UDID */
#define SNMT_ID_RSP_UDID 0x29u      /* 101001b SNMT_Response_UDID */
#define SNMT_ID_ASSIGN_SADR 0x2Au   /* 101010b SNMT_Assign_SADR */
#define SNMT_ID_SADR_ASSIGNED 0x2Bu /* 101011b SNMT_SADR_assigned */
#define SNMT_ID_SVC_REQ 0x2Cu       /* 101100b SNMT_Service_Request */
#define SNMT_ID_SVC_RSP 0x2Du       /* 101101b SNMT_Service_Response */
#define SNMT_ID_RESET_GUARD 0x2Fu   /* 101111b SNMT_SN_reset_guarding_SCM */

/* DB0 service codes (Tab. 31,. */
#define SNMT_CMD_SET_PREOP 0x00u    /* SNMT_SN_set_to_PRE_OP */
#define SNMT_CMD_STATUS_PREOP 0x01u /* SNMT_SN_status_PRE_OP */
#define SNMT_CMD_SET_OP 0x02u       /* SNMT_SN_set_to_OP */
#define SNMT_CMD_STATUS_OP 0x03u    /* SNMT_SN_status_OP */
#define SNMT_CMD_ADD_SADR 0x0Au     /* SNMT_assign_additional_SADR */
#define SNMT_CMD_ADD_SADR_RSP 0x05u /* SNMT_assigned_additional_SADR */
#define SNMT_CMD_FAIL 0x07u         /* SNMT_SN_FAIL */
#define SNMT_CMD_GUARD 0x08u        /* SNMT_SCM_guard_SN */
#define SNMT_CMD_BUSY 0x09u         /* SNMT_SN_busy (alias calc_CRC) */
#define SNMT_CMD_ACK 0x0Cu          /* SNMT_SN_ACK */
#define SNMT_CMD_UDID_SCM 0x0Eu     /* SNMT_assign_UDID_SCM */
#define SNMT_CMD_UDID_SCM_RSP 0x0Fu /* SNMT_assigned_UDID_SCM */

/* Payload lengths LE of each frame (Tab. 28 to 42). */
#define SNMT_LE_UDID 6u
#define SNMT_LE_CMD1 1u
#define SNMT_LE_FAIL 3u
#define SNMT_LE_SET_OP 5u
#define SNMT_LE_ADD_SADR 5u
#define SNMT_LE_UDID_SCM 7u

/* Payload byte positions. */
#define SNMT_DB_GROUP 1u
#define SNMT_DB_CODE 2u
#define SNMT_DB_TS 1u        /* DB1-DB4 timestamp */
#define SNMT_DB_ADD_SADR 1u  /* DB1-DB2 additional SADR */
#define SNMT_DB_ADD_NO 3u    /* DB3-DB4 Tx SPDO number */
#define SNMT_DB_UDID_SCM 1u  /* DB1-DB6 SCM UDID */
#define SNMT_UDID_LEN 6u

/* Reset guarding carries SADR 1 and SDN 1 always (Tab. 30,. */
#define SNMT_RESET_SDN 1u
/* "endless" value of the reset-guarding retry limit (100Eh,. */
#define SNMT_RETRIES_ENDLESS 255u
/* Largest interval the wrap-safe deadline test accepts: 2^31 - 1 us (OS_TIME_REACHED). */
#define SNMT_INTERVAL_MAX 0x7FFFFFFFul

/* SN_FAIL error groups and the codes used here (Tab. 34). */
#define SNMT_FG_PARAM 2u    /* Parameter */
#define SNMT_FC_PARAM 0u    /* checksum or timestamp wrong (spec default code) */
#define SNMT_FG_STACK 4u    /* openSAFETY stack */
#define SNMT_FC_NO_ADDR 1u  /* SADR or SCM UDID not assigned */
#define SNMT_FC_SCM_UDID 2u /* SCM answered with an all-zero UDID (SCM side, local) */
#define SNMT_FC_GUARD 3u    /* guard lost (local, never sent) */

/* SCM record steps (os_scm.c; the tests read them). Each *_TX step is followed by its
 * *_WAIT step (+1); a timeout goes back (-1). */
#define ST_SADR_TX 0u    /* send Assign_SADR */
#define ST_SADR_WAIT 1u
#define ST_UDID_TX 2u    /* send assign_UDID_SCM */
#define ST_UDID_WAIT 3u
#define ST_ADD_TX 4u     /* send assign_additional_SADR (skipped when tx2_sadr = 0) */
#define ST_ADD_WAIT 5u
#define ST_OP_TX 6u      /* send set_to_OP with the parameter timestamp */
#define ST_OP_WAIT 7u
#define ST_OP_BUSY 8u    /* SN answered busy: resend at deadline */
#define ST_GUARD_IDLE 9u /* idle until the next guard is due */
#define ST_GUARD_TX 10u
#define ST_GUARD_WAIT 11u
#define ST_SKIP 12u      /* IDLE 2: wait one GuardTime, then restart the chain */

/* pend_kind values: 0 nothing pending, 1 a reset-guarding frame is due at the next tick. */
#define PEND_RESET 1u

/* SN flag bits. */
#define SNF_SADR 0x01u
#define SNF_SCM_UDID 0x02u
#define SNF_FAIL 0x04u

/** Reset an outgoing frame and set its header (CT 0, TR 0,. Args: f, id6, le. */
void os_snmt_x_new(os_frame_t *f, uint8_t id6, uint8_t le, uint16_t adr, uint16_t tadr,
                   uint16_t sdn);
/** Copy a UDID (6 bytes). Args: dst, src. */
void os_snmt_x_cpy(uint8_t *dst, const uint8_t *src);
/** Compare two UDIDs (6 bytes). Args: a, b. Returns: 1 if equal. */
uint8_t os_snmt_x_eq(const uint8_t *a, const uint8_t *b);
/** Returns 1 if a UDID (6 bytes) is all zero. Args: a. */
uint8_t os_snmt_x_zero(const uint8_t *a);

#endif /* OS_SNMT_PRIV_H */
