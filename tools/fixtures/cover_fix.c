/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * cover_fix.c: fixture of OST-VER-10. One function with a branch that the driver never takes,
 * built with gcov flags by `make ver`; tools/cover_gate.py must fail on it unless the reason
 * file lists the line. The driver main() takes only the first branch.
 */
#include <stdint.h>

#define FX_LIMIT 10u

uint8_t fixture_clamp(uint8_t v);
uint8_t fixture_clamp(uint8_t v)
{
    if (v > FX_LIMIT) {
        return FX_LIMIT; /* line 15: never reached by the driver */
    }
    return v;
}

int main(void) { return fixture_clamp(1u) == 1u ? 0 : 1; }
