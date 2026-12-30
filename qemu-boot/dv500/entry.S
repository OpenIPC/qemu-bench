/* SPDX-License-Identifier: GPL-2.0-or-later */
.file "entry.S"
.section .entry,"ax"
.global _start
_start:
    ldr x0, =0x04021000
    mov sp, x0
    mov x0, #3
    msr cnthctl_el2, x0
    msr cntvoff_el2, xzr
    b boot

/* Public GSL shared-driver ABI: a table of 32-bit addresses. Unsupported
 * services (including any signed/encrypted boot path) are fatal. */
.section .abi,"a"
.word idle_service, idle_service, unsupported, unsupported /* 0-3 */
.word copy_dma, unsupported, unsupported, unsupported
.word unsupported, hash_init, hash_update, hash_final
.word random_word
.rept 12
.word unsupported
.endr
.word idle_service, otp_word, otp_byte, unsupported /* 25-28 */
.word unsupported, unsupported, unsupported, unsupported
.word idle_service
.rept 12
.word unsupported
.endr
.word put_char, get_char, has_char, idle_service /* 46-49 */
.word put_string, receive, idle_service, idle_service
.word timer_start, timer_elapsed, delay_us, delay_ms
.word idle_service, idle_service, idle_service
.word cmp_checked, copy_checked, fill_checked, copy_s, fill_s /* 61-65 */
.word idle_service, unsupported
