/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 MW Autonomous Systems (MW-AS) */
/* Link script of the big-endian user-mode test binary (qemu-armeb). */
ENTRY(_start)
STACK_SIZE = 0x10000;
SECTIONS
{
    . = 0x10000;
    .text : { *(.text*) *(.rodata*) . = ALIGN(4); }
    .data : { *(.data*) . = ALIGN(4); }
    .bss (NOLOAD) : {
        . = ALIGN(4);
        __bss_start = .;
        *(.bss*) *(COMMON)
        . = ALIGN(8);
        __bss_end = .;
        . = . + STACK_SIZE;
        __stack_top = .;
    }
    /DISCARD/ : { *(.ARM.exidx*) *(.ARM.extab*) *(.comment) *(.note*) }
}
