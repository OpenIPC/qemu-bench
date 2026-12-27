/* SPDX-License-Identifier: GPL-2.0-or-later */
ENTRY(_start)
SECTIONS {
    . = 0;
    .text : { *(.entry) *(.text*) *(.rodata*) }
    . = 0x5000;
    .abi : { *(.abi) }
    /DISCARD/ : { *(.comment) *(.note*) *(.eh_frame*) }
}
