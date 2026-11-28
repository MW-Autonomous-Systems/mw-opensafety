/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * test_main.c: runner of the own openSAFETY stack tests. Registers every OS_TEST found by the
 * Makefile (out/os_suites.inc, lines OS_REG(suite, test)), runs them in order, prints one line
 * per failed check and one summary line, and exits non-zero on any failure.
 * Runs on the host and, with be/os_be_rt.c, under qemu-armeb.
 */
#include "os_test.h"

#define OS_REG(suite, test) void test(void);
#include "os_suites.inc"
#undef OS_REG

#define OS_REG(suite, test) {#suite, #test, test},
static const os_test_case_t cases[] = {
#include "os_suites.inc"
    {NULL, NULL, NULL}};
#undef OS_REG

#define OS_NUM_BUF 12u /* digits of a u32 plus NUL */
#define OS_DEC 10u

static uint32_t n_pass, n_fail, n_tests, n_test_fail;
static const char *cur_name = "";

/** Write an unsigned decimal. Args: v. */
static void put_u(uint32_t v)
{
    char buf[OS_NUM_BUF];
    size_t i = OS_NUM_BUF - 1u;
    buf[i] = '\0';
    do {
        i--;
        buf[i] = (char)('0' + (v % OS_DEC));
        v /= OS_DEC;
    } while (v != 0u && i > 0u);
    os_test_puts(&buf[i]);
}

/** Write an unsigned hexadecimal with 8 digits. Args: v. */
static void put_hex(uint32_t v)
{
    char buf[11];
    uint32_t k;
    buf[0] = '0';
    buf[1] = 'x';
    for (k = 0u; k < 8u; k++) {
        uint32_t nib = (v >> (28u - 4u * k)) & 0xFu;
        buf[2u + k] = (char)(nib < 10u ? '0' + nib : 'a' + (nib - 10u));
    }
    buf[10] = '\0';
    os_test_puts(buf);
}

void os_test_pass(void) { n_pass++; }

void os_test_fail(const char *file, int line, const char *expr)
{
    n_fail++;
    n_test_fail++;
    os_test_puts("FAIL ");
    os_test_puts(cur_name);
    os_test_puts(" ");
    os_test_puts(file);
    os_test_puts(":");
    put_u((uint32_t)line);
    os_test_puts(" ");
    os_test_puts(expr);
    os_test_puts("\n");
}

void os_test_eq_u32(uint32_t got, uint32_t want, const char *file, int line, const char *expr)
{
    if (got == want) {
        os_test_pass();
        return;
    }
    os_test_fail(file, line, expr);
    os_test_puts("  got ");
    put_hex(got);
    os_test_puts(" want ");
    put_hex(want);
    os_test_puts("\n");
}

void os_test_mem(const void *got, const void *want, size_t n, const char *file, int line,
                 const char *expr)
{
    const uint8_t *a = (const uint8_t *)got;
    const uint8_t *b = (const uint8_t *)want;
    size_t i;
    for (i = 0u; i < n; i++) {
        if (a[i] != b[i]) {
            os_test_fail(file, line, expr);
            os_test_puts("  first difference at byte ");
            put_u((uint32_t)i);
            os_test_puts("\n");
            return;
        }
    }
    os_test_pass();
}

const char *os_test_current(void) { return cur_name; }

int os_test_run_all(void)
{
    const os_test_case_t *c;
    uint32_t failed_tests = 0u;
    for (c = cases; c->fn != NULL; c++) {
        cur_name = c->name;
        n_test_fail = 0u;
        c->fn();
        n_tests++;
        if (n_test_fail != 0u) {
            failed_tests++;
        }
    }
    os_test_puts("os_test: ");
    put_u(n_tests - failed_tests);
    os_test_puts(" passed, ");
    put_u(failed_tests);
    os_test_puts(" failed (");
    put_u(n_pass);
    os_test_puts(" checks, ");
    put_u(n_fail);
    os_test_puts(" check failures)\n");
    return (failed_tests != 0u || n_fail != 0u) ? 1 : 0;
}

int main(void)
{
    int rc = os_test_run_all();
    os_test_exit(rc);
    return rc;
}
