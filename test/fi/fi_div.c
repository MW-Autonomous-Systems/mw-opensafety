/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * fi_div.c: unsigned integer division for the big-endian qemu run (OS_BE_TEST only). The
 * Cortex-R4 build of the tests links no libgcc (os_be_rt.c has its own mem*), and the verification
 * sweeps use `%` and `/`. The two run-time ABI helpers below are the whole need: they are
 * assembler because a C function cannot return the quotient and remainder in r0 and r1. A
 * shift-and-subtract loop, at most 32 steps, no data. Not part of the product firmware.
 */
#include <stdint.h>

#ifdef OS_BE_TEST
__asm__(
    ".syntax unified\n"
    ".arm\n"
    ".global __aeabi_uidivmod\n"
    ".type __aeabi_uidivmod, %function\n"
    "__aeabi_uidivmod:\n"          /* r0 = n, r1 = d; returns r0 = n / d, r1 = n % d */
    "    cmp r1, #0\n"
    "    moveq r0, #0\n"           /* division by zero: 0 and 0 (the tests never do it) */
    "    bxeq lr\n"
    "    mov r2, #0\n"             /* quotient */
    "    mov r3, #1\n"             /* current quotient bit */
    "1:  cmp r1, #0x80000000\n"
    "    cmpcc r1, r0\n"
    "    lslcc r1, r1, #1\n"       /* align the divisor under the dividend */
    "    lslcc r3, r3, #1\n"
    "    bcc 1b\n"
    "2:  cmp r0, r1\n"
    "    subcs r0, r0, r1\n"
    "    orrcs r2, r2, r3\n"
    "    lsrs r3, r3, #1\n"
    "    lsrne r1, r1, #1\n"
    "    bne 2b\n"
    "    mov r1, r0\n"
    "    mov r0, r2\n"
    "    bx lr\n"
    ".global __aeabi_uidiv\n"
    ".type __aeabi_uidiv, %function\n"
    "__aeabi_uidiv:\n"
    "    b __aeabi_uidivmod\n");
#else
typedef int fi_div_host_unused_t; /* nothing to define on the host: libc and the CPU divide */
#endif
