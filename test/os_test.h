/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * os_test.h: assert runner macros of the own openSAFETY stack tests.
 * Purpose: a tiny runner with no libc (it also runs big-endian under qemu-armeb).
 *
 * A test file holds one `OS_SUITE(name)` line and any number of `OS_TEST(ID)` functions. The
 * Makefile collects both with grep into out/os_suites.inc, so no list is kept by hand.
 * Test ids are C identifiers: OST-FRM-01 is OST_FRM_01.
 * Output goes through os_test_puts (host: stdio, big-endian run: Linux write syscall).
 */
#ifndef OS_TEST_H
#define OS_TEST_H

#include <stddef.h>
#include <stdint.h>

#include "os_types.h"

/** Marker line of a test file; the Makefile reads the suite name from it. */
#define OS_SUITE(name) typedef int os_suite_marker_##name##_t
/** Define one test (non-static so the generated table can reference it). */
#define OS_TEST(name) \
    void name(void);  \
    void name(void)

/**
 * Configuration-only test: defined only in the named configuration (device = no SCM, controller
 * = SCM), so the file that holds it wraps its tests in #if OS_SNMT_WITH_SCM; the Makefile wraps
 * the registration line the same way.
 */
#if !OS_SNMT_WITH_SCM
#define OS_TEST_DEVICE(name) OS_TEST(name)
#else
#define OS_TEST_CONTROLLER(name) OS_TEST(name)
#endif

/** Check a condition; on failure print file, line and expression and count it. */
#define OS_CHECK(cond) \
    ((cond) ? os_test_pass() : os_test_fail(__FILE__, __LINE__, #cond))
/** Check two 32 bit values for equality; prints both on failure. */
#define OS_CHECK_EQ_U32(a, b) os_test_eq_u32((uint32_t)(a), (uint32_t)(b), __FILE__, __LINE__, #a)
/** Check two memory blocks for equality over n bytes. */
#define OS_CHECK_MEM(a, b, n) os_test_mem((a), (b), (size_t)(n), __FILE__, __LINE__, #a)

/** One registered test. */
typedef struct {
    const char *suite;
    const char *name;
    void (*fn)(void);
} os_test_case_t;

/** Count a passed check. */
void os_test_pass(void);
/** Count a failed check and print it. Args: file, line, expression text. */
void os_test_fail(const char *file, int line, const char *expr);
/** Compare two u32. Args: got, want, file, line, text of the first expression. */
void os_test_eq_u32(uint32_t got, uint32_t want, const char *file, int line, const char *expr);
/** Compare memory. Args: got, want, n, file, line, text. */
void os_test_mem(const void *got, const void *want, size_t n, const char *file, int line,
                 const char *expr);
/** Name of the running test (for messages). */
const char *os_test_current(void);

/* Platform hooks: host_io.c on the host, be/os_be_rt.c in the big-endian run. */
/** Write a string to the test log. Args: s NUL-terminated. */
void os_test_puts(const char *s);
/** End the process with a status. Args: code 0 = all passed. */
void os_test_exit(int code);

/** Run every registered test once. Returns: 0 if no check failed. */
int os_test_run_all(void);

#endif /* OS_TEST_H */
