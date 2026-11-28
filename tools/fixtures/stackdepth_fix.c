/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * stackdepth_fix.c: fixture of OST-VER-09. A chain fx_a > fx_b > fx_c with frames the compiler
 * must keep (volatile arrays of known size), so tools/stack_depth.py can be checked against the
 * sum of the .su frame sizes it reads. Built by `make ver` with the target flags; never linked.
 */
#include <stdint.h>

#define FX_A 64u
#define FX_B 128u
#define FX_C 32u

uint8_t fx_c(uint8_t v);
uint8_t fx_b(uint8_t v);
uint8_t fx_a(uint8_t v);

uint8_t fx_c(uint8_t v)
{
    volatile uint8_t buf[FX_C];

    buf[v % FX_C] = v;
    return buf[0];
}

uint8_t fx_b(uint8_t v)
{
    volatile uint8_t buf[FX_B];

    buf[v % FX_B] = (uint8_t)(v + 1u);
    return (uint8_t)(fx_c(buf[0]) + buf[1]);
}

uint8_t fx_a(uint8_t v)
{
    volatile uint8_t buf[FX_A];

    buf[v % FX_A] = (uint8_t)(v + 2u);
    return (uint8_t)(fx_b(buf[0]) + fx_c(buf[1]));
}
