/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_ssdo.h: the minimal SSDO server: upload initiate (read) and aborts only; every download
 * is refused.
 * No segments, no slim upload, no client.
 */
#ifndef OS_SSDO_H
#define OS_SSDO_H

#include "os_frame.h"
#include "os_snmt.h"
#include "os_sod.h"
#include "os_types.h"

/** SSDO abort codes used (Tab. 25). */
#define OS_SSDO_ABORT_CMD_UNKNOWN 0x05040001ul
#define OS_SSDO_ABORT_SEQ_INVALID 0x05040003ul
#define OS_SSDO_ABORT_UNSUPPORTED 0x06010000ul
#define OS_SSDO_ABORT_READ_ONLY 0x06010002ul
#define OS_SSDO_ABORT_NO_OBJECT 0x06020000ul
#define OS_SSDO_ABORT_LEN_MISMATCH 0x06070010ul
#define OS_SSDO_ABORT_NO_SUBINDEX 0x06090011ul
#define OS_SSDO_ABORT_DEVICE_STATE 0x08000022ul

/** Largest value an upload reply can carry: payload less the 4 B of command, index, sub. The
 * spec limit is 236 B; this build's frame payload (OS_FRAME_PAYLOAD_MAX) is smaller. */
#define OS_SSDO_VALUE_MAX (OS_FRAME_PAYLOAD_MAX - 4u)
/** Frame class codes (id6) of the SSDO frames. */
#define OS_SSDO_ID_REQ 0x38u
#define OS_SSDO_ID_RSP 0x39u
#define OS_SSDO_ID_REQ_SLIM 0x3Au
#define OS_SSDO_ID_RSP_SLIM 0x3Bu

#ifdef OS_HOST_TEST
/** Host tests only: key ssdo.enabled as a variable (the build uses OS_SSDO_ENABLED). */
extern uint8_t os_ssdo_test_enabled;
#endif

/** State of one SSDO server instance (6 B). */
typedef struct {
    uint16_t last_sano, last_client;
    uint8_t have, pad;
} os_ssdo_t;

/**
 * Serve one SSDO request. Args: z state, sod, i instance, own_sadr, rx request, tx reply,
 * st os_snmt_sn_state of the instance.
 * Returns: 1 and fills *tx if a reply is due, 0 if none.
 */
int os_ssdo_rx(os_ssdo_t *z, os_sod_t *sod, uint8_t i, uint16_t own_sadr, const os_frame_t *rx,
               os_frame_t *tx, os_sn_state_t st);

#endif /* OS_SSDO_H */
