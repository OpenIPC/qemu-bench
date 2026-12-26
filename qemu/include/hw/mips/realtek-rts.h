/*
 * Realtek RTS39xx (Lexra RLX4181/Taroko) IP-camera SoC definitions.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MIPS_REALTEK_RTS_H
#define HW_MIPS_REALTEK_RTS_H

#define RTS3903_RAM_BASE        0x80000000u
#define RTS3903_RAM_DEFAULT     (64 * 1024 * 1024)

/* Placeholder addresses (WIP): UART/INTC/SPI need confirmation from
 * vendor kernel / register map. */
#define RTS3903_UART0_BASE      0x18101000u
#define RTS3903_UART1_BASE      0x18102000u
#define RTS3903_SPI_BASE        0x18000000u

#endif
