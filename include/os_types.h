/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_types.h: common types, result codes, reject causes and build switches of the own
 * openSAFETY safety-node stack.
 *
 * Build configuration: the number of SN instances and the SCM switch are the keys
 * build.sn_instances and build.scm of config/opensafety.yaml (OS_BUILD_SN_INSTANCES and
 * OS_BUILD_SCM in gen/os_params_gen.h; a -D on the command line overrides them, which is how
 * the test matrix builds the "device" (1 SN, no SCM) and "controller" (7 SN, SCM) configurations).
 *   OS_HOST_TEST      host build: fake seam, fault-injection hooks and test accessors.
 * Tunables come from gen/os_params_gen.h (build time) or the commissioned block (run time).
 */
#ifndef OS_TYPES_H
#define OS_TYPES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "os_params_gen.h"

/** Compile-time assertion with a message (C11). */
#define OS_STATIC_ASSERT(cond, msg) _Static_assert((cond), msg)

/* Instances of this build (the YAML keys build.sn_instances and build.scm). */
#define OS_SNMT_SN_INST OS_BUILD_SN_INSTANCES /* one SN instance per safety link */
#define OS_SNMT_WITH_SCM OS_BUILD_SCM         /* 1 = minimal SCM role present */
OS_STATIC_ASSERT(OS_SNMT_SN_INST >= 1u && OS_SNMT_SN_INST <= 7u, "build.sn_instances is 1..7");
#define OS_NLINKS OS_SNMT_SN_INST /* safety links per node = SN instances */
#define OS_SPDO_N_TX 1u           /* one Tx SPDO per SN instance */
#define OS_SPDO_N_RX 1u           /* one Rx SPDO per SN instance */

/* Time base: 1 CT tick = 100 us (ConsecutiveTimeBase 1200h/3 = 2,. */
#define OS_CT_US 100u
#define OS_CT_PER_MS 10u
#define OS_US_PER_MS 1000u
#define OS_PASS_US 500u /* the polled pass of */

/** Consecutive time, 100 us ticks, wraps every 6.5536 s (16 bit,. */
typedef uint16_t os_ct_t;

/** Deadline test valid for intervals below 2^31 us: true when now has reached deadline. */
#define OS_TIME_REACHED(now, deadline) ((int32_t)((uint32_t)(now) - (uint32_t)(deadline)) >= 0)

/** Generic result of a module call that has no richer code. */
typedef enum {
    OS_RES_OK = 0, /* done */
    OS_RES_FAIL,   /* refused or failed; the module counted it */
    OS_RES_BUSY    /* not yet; call again next pass */
} os_res_t;

/** Reject causes and counters, one enum for all modules. Uses uint8_t storage. */
typedef enum {
    OS_REJ_NONE = 0, /* accepted */
    OS_REJ_CRC1,     /* CRC of sub frame 1 wrong */
    OS_REJ_CRC2,     /* CRC of sub frame 2 wrong */
    OS_REJ_COMPARE,  /* sub frames differ on the wire */
    OS_REJ_DOMAIN,   /* SDN differs from the commissioned one */
    OS_REJ_LENGTH,   /* datagram length or LE field inconsistent */
    OS_REJ_TYPE,     /* illegal, reserved or unsupported frame ID */
    OS_REJ_RANGE,    /* ADR or SDN outside 1..1023 */
    OS_REJ_ADDR,     /* ADR is not a known producer (os_spdo, os_snmt) */
    OS_REJ_OLD_CT,   /* CT equal or older than the last one */
    OS_REJ_LATE,     /* delay above the maximum */
    OS_REJ_NOT_SYNCED, /* connection valid 0 or no time reference */
    OS_REJ_EARLY,    /* delay below the minimum (time sync failure) */
    OS_REJ_SEQ,      /* rolling sequence outside the window */
    OS_REJ_CT_HI,    /* last payload byte is not the high byte of the CT */
    OS_REJ_TR,       /* TRes with an unknown or stale TR, ignored */
    OS_REJ_INTERNAL, /* node fault: table, two code paths, self-check */
    OS_REJ_COUNT
} os_rej_t;

/** Statistic ids: the reject causes, then the two success counters (read by os_stat_get). */
typedef enum {
    OS_STAT_RX_OK = OS_REJ_COUNT, /* frames decoded and delivered */
    OS_STAT_TX_OK,                /* frames encoded and handed to os_port */
    OS_STAT_COUNT
} os_stat_id_t;

#endif /* OS_TYPES_H */
