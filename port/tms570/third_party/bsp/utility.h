/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 MW Autonomous Systems (MW-AS) */
/* Minimal replacement for RTEMS <bsp/utility.h>: bit-field helpers used by the ti_herc headers. */
#ifndef OS_BSP_UTILITY_H
#define OS_BSP_UTILITY_H

#include <stdint.h>

#define BSP_BIT32(bit) ((uint32_t)1 << (bit))
#define BSP_MSK32(first, last) ((((uint32_t)1 << ((last) - (first) + 1)) - 1U) << (first))
#define BSP_FLD32(val, first, last) (((uint32_t)(val) << (first)) & BSP_MSK32(first, last))
#define BSP_FLD32GET(reg, first, last) (((reg) & BSP_MSK32(first, last)) >> (first))
#define BSP_FLD32SET(reg, val, first, last) \
    (((reg) & ~BSP_MSK32(first, last)) | BSP_FLD32(val, first, last))

#endif
