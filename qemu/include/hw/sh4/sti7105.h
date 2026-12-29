/*
 * STi7105 / ST40 (SuperH SH-4) SoC definitions.
 *
 * Used by the Motorola VIP1003G machine model (STB).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_SH4_STI7105_H
#define HW_SH4_STI7105_H

#include "hw/boards.h"
#include "qom/object.h"

#define TYPE_STI7105_MACHINE MACHINE_TYPE_NAME("sti7105")
OBJECT_DECLARE_TYPE(STI7105MachineState, STI7105MachineClass, STI7105_MACHINE)

/* 29-bit physical layout (STLinux SE mode, as used on VIP1003G). */
#define STI7105_EMI_BASE        0x00000000u
#define STI7105_LMI_BASE        0x0c000000u  /* LMI/sys RAM (DDR) */
#define STI7105_COMMS_BASE      0xfd000000u
#define STI7105_SYSCONF_BASE    0xfe001000u
#define STI7105_ST40_BASE       0xff000000u  /* ST40 core peripherals (P4-ish) */

/* ST ASC UARTs (comms block). VIP1003G console is ttyAS1 @ 0xfd031000. */
#define STI7105_ASC0_BASE       (STI7105_COMMS_BASE + 0x30000)
#define STI7105_ASC1_BASE       (STI7105_COMMS_BASE + 0x31000)
#define STI7105_ASC_SIZE        0x1000

/* ILC3 interrupt controller (comms block). */
#define STI7105_ILC_BASE        (STI7105_COMMS_BASE + 0x00000)
#define STI7105_ILC_SIZE        0x1000

/* VIP1003G: ttyAS0/1 IRQs (from boot log: ttyAS0 irq = 122). */
#define STI7105_ASC1_IRQ        122

#define STI7105_NOR_SIZE_DEFAULT (4 * MiB)

#endif /* HW_SH4_STI7105_H */
