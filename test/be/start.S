/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * start.S: entry of the big-endian ARM test binary run under qemu-armeb (user mode).
 * Purpose: set the stack, clear .bss, call main and leave through the Linux exit_group
 * syscall (EABI: r7 = number, svc 0). The target firmware has its own start-up (src/startup.S).
 */
    .syntax unified
    .arm
    .text
    .global _start
_start:
    ldr sp, =__stack_top
    ldr r0, =__bss_start
    ldr r1, =__bss_end
    mov r2, #0
1:  cmp r0, r1
    bhs 2f
    str r2, [r0], #4
    b   1b
2:  bl  main
    mov r7, #248          /* __NR_exit_group */
    svc #0
3:  b   3b
