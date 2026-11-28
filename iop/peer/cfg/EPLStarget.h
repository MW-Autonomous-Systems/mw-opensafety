/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * EPLStarget.h - host target definitions of the openSAFETY 1.4 reference peer.
 *
 * Purpose: platform types and helper macros the 1.4 stack expects (EPLStarget.h of the stack
 * contrib folder is NOT copied; this file is written for the peer). Host build, little endian,
 * x86-64 or aarch64. Test peer only: never part of firmware.
 */
#ifndef EPLS_TARGET_H
#define EPLS_TARGET_H

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#ifdef BIG
#undef BIG
#endif
#define BIG 0
#ifdef LITTLE
#undef LITTLE
#endif
#define LITTLE 1

#define EPLS_k_TARGET_STRING "mw-opensafety IOP host peer"

#define SAFE_INIT_SEKTOR
#define SAFE_NO_INIT_SEKTOR
#define ENDIAN LITTLE
#define SET_PIN
#define RESET_PIN

typedef unsigned char BOOLEAN;
typedef uint8_t UINT8;
typedef uint16_t UINT16;
typedef uint32_t UINT32;
typedef uint64_t UINT64;
typedef int8_t INT8;
typedef int16_t INT16;
typedef int32_t INT32;
typedef int64_t INT64;
typedef float REAL32;
typedef double REAL64;
typedef char CHAR;

#define PTR_TYPE UINT32
#define oS_UNUSED_VAR(x) ((void)(sizeof((x), 0)))

#undef TRUE
#undef FALSE
#undef NULL
#define TRUE ((BOOLEAN)(1 == 1))
#define FALSE ((BOOLEAN)(1 == 0))
#define NULL ((void *)(0))

#define ADD_OFFSET(ptr, offset) (((UINT8 *)(ptr)) + (offset))
#define MEMCOPY(dst, src, len) memcpy((void *)(dst), (const void *)(src), (size_t)(len))
#define MEMMOVE(dst, src, len) memmove((void *)(dst), (const void *)(src), (size_t)(len))
#define MEMCMP_IDENT 0
#define MEMCOMP(b1, b2, len) memcmp((const void *)(b1), (const void *)(b2), (size_t)(len))
#define MEMSET(dst, c, count) memset((void *)(dst), (int)(c), (size_t)(count))

#define HIGH8(wert) (*(((UINT8 *)&(wert)) + 1U))
#define LOW8(wert) (*((UINT8 *)&(wert)))
#define HIGH16(wert) ((UINT16)((wert) >> 16U))
#define LOW16(wert) ((UINT16)(wert))

/* Reason: the stack prints only through these macros; the peer keeps them silent so runs
 * produce clean traces (the peer logs frames itself). */
#define DBG_PRINTF(str) ((void)0)
#define DBG_PRINTF1(str, p1) ((void)0)
#define DBG_PRINTF2(str, p1, p2) ((void)0)
#define DBG_PRINTF3(str, p1, p2, p3) ((void)0)

#define SPRINTF(buffer, format) sprintf((buffer), (format))
#define SPRINTF1(buffer, format, p1) sprintf((buffer), (format), (p1))
#define SPRINTF2(buffer, format, p1, p2) sprintf((buffer), (format), (p1), (p2))
#define SPRINTF3(buffer, format, p1, p2, p3) sprintf((buffer), (format), (p1), (p2), (p3))
#define SPRINTF4(buffer, format, p1, p2, p3, p4) \
  sprintf((buffer), (format), (p1), (p2), (p3), (p4))
#define SPRINTCMD(buffer, format, p1, p2, p3, p4, p5) \
  sprintf((buffer), (format), (p1), (p2), (p3), (p4), (p5))

#endif /* EPLS_TARGET_H */
