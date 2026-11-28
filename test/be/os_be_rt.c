/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_be_rt.c: runtime of the big-endian test binary: the memory functions gcc may emit,
 * and the test log and exit through Linux syscalls (write, exit_group) under qemu-armeb.
 * No libc, no libgcc.
 */
#include <stddef.h>
#include <stdint.h>

#include "os_test.h"

#define SYS_WRITE 4
#define SYS_EXIT_GROUP 248
#define STDOUT_FD 1

/** Linux EABI syscall with three arguments. Returns: the kernel result. */
static int sys3(int nr, int a, const void *b, size_t c)
{
    register int r0 __asm__("r0") = a;
    register const void *r1 __asm__("r1") = b;
    register size_t r2 __asm__("r2") = c;
    register int r7 __asm__("r7") = nr;
    __asm__ volatile("svc #0" : "+r"(r0) : "r"(r1), "r"(r2), "r"(r7) : "memory");
    return r0;
}

void *memcpy(void *d, const void *s, size_t n);
void *memset(void *d, int c, size_t n);
int memcmp(const void *a, const void *b, size_t n);
void *memmove(void *d, const void *s, size_t n);

void *memcpy(void *d, const void *s, size_t n)
{
    uint8_t *dp = (uint8_t *)d;
    const uint8_t *sp = (const uint8_t *)s;
    while (n-- > 0u) {
        *dp++ = *sp++;
    }
    return d;
}

void *memmove(void *d, const void *s, size_t n)
{
    uint8_t *dp = (uint8_t *)d;
    const uint8_t *sp = (const uint8_t *)s;
    if (dp < sp) {
        return memcpy(d, s, n);
    }
    while (n-- > 0u) {
        dp[n] = sp[n];
    }
    return d;
}

void *memset(void *d, int c, size_t n)
{
    uint8_t *dp = (uint8_t *)d;
    while (n-- > 0u) {
        *dp++ = (uint8_t)c;
    }
    return d;
}

int memcmp(const void *a, const void *b, size_t n)
{
    const uint8_t *ap = (const uint8_t *)a;
    const uint8_t *bp = (const uint8_t *)b;
    while (n-- > 0u) {
        if (*ap != *bp) {
            return (int)*ap - (int)*bp;
        }
        ap++;
        bp++;
    }
    return 0;
}

void os_test_puts(const char *s)
{
    size_t n = 0u;
    while (s[n] != '\0') {
        n++;
    }
    (void)sys3(SYS_WRITE, STDOUT_FD, s, n);
}

void os_test_exit(int code)
{
    (void)sys3(SYS_EXIT_GROUP, code, NULL, 0u);
    for (;;) {
    }
}
