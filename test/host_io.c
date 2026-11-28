/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * host_io.c: test log and exit for the host build (stdio). The big-endian run uses
 * be/os_be_rt.c instead.
 */
#include <stdio.h>
#include <stdlib.h>

#include "os_test.h"

void os_test_puts(const char *s) { (void)fputs(s, stdout); }

void os_test_exit(int code)
{
    (void)fflush(stdout);
    exit(code);
}
