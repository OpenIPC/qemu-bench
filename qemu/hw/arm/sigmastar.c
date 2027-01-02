/*
 * SigmaStar (MStar) ARMv7 SoC machines.
 *
 * Table-driven like hisilicon.c, xiongmai.c, goke.c and anyka.c;
 * include/hw/arm/sigmastar.h has the family.  Boots a board's SPI NOR
 * image (flash-file=) through its own IPL and U-Boot, the way the mask
 * ROM does, or a kernel with -kernel.
 *
 * Copyright (c) 2026 Daniel Palmer <daniel@thingy.jp>
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "qemu/config-file.h"
#include "qemu/error-report.h"
#include "qemu/option.h"
#include "qemu/log.h"
#include "qemu/units.h"
#include "qemu/bswap.h"
#include "hw/arm/boot.h"
#include "exec/cputlb.h"
#include "hw/arm/machines-qom.h"
#include "hw/arm/sigmastar.h"
#include "system/runstate.h"
#include "hw/boards.h"
#include "hw/cpu/a15mpcore.h"
#include "hw/intc/arm_gicv3_common.h"
#include "hw/arm/bsa.h"
#include "qobject/qlist.h"
#include "hw/i2c/i2c.h"
#include "hw/i2c/image-sensor.h"
#include "hw/ide/ahci.h"
#include "hw/ide/ahci-sysbus.h"
#include "hw/irq.h"
#include "hw/loader.h"
#include "hw/misc/sstar-riu.h"
#include "hw/misc/sstar-xzdec.h"
#include "hw/misc/unimp.h"
#include "hw/or-irq.h"
#include "hw/qdev-properties.h"
#include "hw/sd/sd.h"
#include "hw/ssi/ssi.h"
#include "hw/ssi/sstar-fsp.h"
#include "hw/sysbus.h"
#include "net/net.h"
#include "system/address-spaces.h"
#include "system/block-backend.h"
#include "system/blockdev.h"
#include "system/reset.h"
#include "system/system.h"
#include "target/arm/arm-powerctl.h"
#include "target/arm/cpu.h"
#include "target/arm/cpregs.h"

#define SS_BOOTROM_BASE     0x00000000
#define SS_BOOTROM_SIZE     (16 * KiB)
/*
 * infinity6: U-Boot on an SSC325 reads the ROM's own version tag,
 * "MVX1##I6ga0348edCMN_ROM######XVM", at 0x7FE0, the last 32 bytes of 32 KiB
 * (openipc.org's SSC325 page).  There is no dump to check the size against.
 */
#define SS_I6_BOOTROM_SIZE  (32 * KiB)
#define SS_XIU_BASE         0x14000000
#define SS_PERIPHBASE       0x16000000
#define SS_DRAM_BASE        0x20000000
#define SS_DRAM_WINDOW      (512 * MiB)
#define SS_DRAM_ALIASED     (2 * SS_DRAM_WINDOW)    /* to 0x60000000 */
#define SS_IMI_BASE         0xA0000000
#define SS_IMI_SIZE         (64 * KiB)

#define SS_MAX_CPUS         2
#define SS_GIC_NUM_SPI      128
#define SS_GICV3_NUM_IRQ    256         /* Iford: MS_FIQ ends at SPI 191 */
#define SS_GICV3_REDIST     0x16040000  /* Iford DTS */
#define SS_CNTFRQ_HZ        6000000     /* arm,armv7-timer clock-frequency */
#define SS_MIDR_A35         0x411FD040  /* r1p0, __v7_ca35_proc_info */
#define SS_MIDR_A53         0x410FD034  /* r0p4 */
/*
 * Iford's Cortex-A32, r0p1 by the A32 TRM's MIDR (part 0xD01).  Its
 * OP-TEE is built for ARMv8 AArch32 and takes locks with LDAEX/STLEX,
 * which an A7 does not have: the cores are QEMU's "max", saying A32.
 */
#define SS_MIDR_A32         0x410FD011

/* RIU blocks with models; bank numbers as the vendor code names them. */
#define SS_ISP_BASE         SSTAR_RIU_ADDR(0x0008, 0)
#define SS_FSP_BASE         SSTAR_RIU_ADDR(0x0016, 0)
#define SS_QSPI_BASE        SSTAR_RIU_ADDR(0x0017, 0)
#define SS_TIMER_BASE       SSTAR_RIU_ADDR(0x0030, 0)   /* wdt + 3 timers */
#define SS_BDMA_BASE        SSTAR_RIU_ADDR(0x1002, 0)
#define SS_INTC_BASE        SSTAR_RIU_ADDR(0x1009, 0)
#define SS_SMPCTRL_BASE     SSTAR_RIU_ADDR(0x1020, 0)

/*
 * The smpctrl mailbox (bank 0x1020): CPU1 runs the mask ROM and parks
 * until the kernel writes its entry address to 0x13 (high half) and
 * 0x14 (low half) and the magic 0xBABE to 0x16 (smp_platform.c:
 * SECOND_START_ADDR_HI/LO, SECOND_MAGIC_NUMBER_ADDR).  Here CPU1 is
 * powered off instead and the magic powers it on at that address, as
 * Daniel Palmer's model does.  The bank otherwise reads back.
 *
 * Iford keeps the address (smp_platform.c) but no magic: 0x15 takes two bits
 * per core, bit 2n wake and bit 2n + 1 Non-secure.  Nothing on the flash
 * looks at them (the IPL brings up CPU0's GIC only), so what parks CPU1 is
 * the ROM's or a secure firmware's, and QEMU stands in for it: the core comes
 * up at that address, in the state asked for, as arm_set_cpu_on() leaves it.
 *
 * Ifliegen's TF-A (SP_MIN) wakes CPU1 the Iford way for PSCI CPU_ON, with
 * 0x15 = 0x0C and its own warm-boot entry, which must run Secure (it goes
 * to Monitor mode): there bit 3 is not a Non-secure start, and the core
 * starts Secure, as a core leaves reset.  At its own cold boot it also
 * writes its entry and 0xBEEF to 0x16; nothing here acts on that.
 */
#define SMPCTRL_BOOT_HI     0x13
#define SMPCTRL_BOOT_LO     0x14
#define SMPCTRL_WAKE        0x15
#define SMPCTRL_WAKE_CPU1   (1u << 2)
#define SMPCTRL_NS_CPU1     (1u << 3)
#define SMPCTRL_UNLOCK      0x16
#define SMPCTRL_MAGIC       0xBABE

/*
 * Iford's cores are Cortex-A32s, which QEMU does not have.  An A7 runs its
 * code; its SMF stub only adds these two A32 implementation registers.
 */
static const ARMCPRegInfo ss_a32_cp_reginfo[] = {
    { .name = "CPUACTLR", .cp = 15, .opc1 = 0, .crm = 15,
      .type = ARM_CP_CONST | ARM_CP_64BIT | ARM_CP_OVERRIDE,
      .access = PL1_RW, .resetvalue = 0 },
    { .name = "CPUECTLR", .cp = 15, .opc1 = 1, .crm = 15,
      .type = ARM_CP_CONST | ARM_CP_64BIT | ARM_CP_OVERRIDE,
      .access = PL1_RW, .resetvalue = 0 },
};

/* GIC SPIs, which are also the vendor DTS interrupt numbers. */
#define SS_SPI_FSP          37
#define SS_SPI_DISP0        52          /* INT_IRQ_DISP0, the MOP vsync */
#define SS_SPI_SATA         50
#define SS_SPI_GE           57
#define SS_SPI_EMAC         58
#define SS_SPI_VPU          53
#define SS_SPI_UART0        66
#define SS_SPI_UART1        67
#define SS_SPI_UART2        71
#define SS_SPI_FUART        79
#define SS_SPI_BDMA0        72
#define SS_SPI_BDMA1        73
#define SS_SPI_BDMA2        93
#define SS_SPI_BDMA3        94
#define SS_SPI_DISP_TOP     82
#define SS_SPI_UHC2         63
#define SS_SPI_UHC1         65
#define SS_SPI_UHC0         87
#define SS_SPI_VENC         53          /* Ifado; the VPU's on infinity2m */
#define SS_SPI_ISP          57          /* Ifado */
#define SS_SPI_VIF          89          /* Ifado: the DTS vif's first */
#define SS_SPI_CMDQ         49          /* Ifado: cmdq0-3 */
#define SS_SPI_SC_TOP       52          /* infinity6e: "VPE-MainSclIRQ" */
#define SS_SPI_JPE          61          /* Ifado: the DTS "jpe-irq0" */
#define SS_SPI_AUDIO        74          /* Ifado sstar,audio; I3 BACH */
#define SS_SPI_PM_SLEEP     34          /* infinity3: INT_IRQ_PM_SLEEP */
#define SS_SPI_MIIC0        68          /* Ifado */
#define SS_SPI_MIIC1        69
#define SS_SPI_MIIC2        92
#define SS_SPI_MSPI0        70          /* Ifado; MSPI1 is the next */
#define SS_SPI_FURDMA       80          /* Ifado */
#define SS_SPI_URDMA0       93          /* Ifado; BDMA2 on infinity2m */
#define SS_SPI_URDMA1       94          /* Ifado; BDMA3 on infinity2m */
#define SS_SPI_IVE          85          /* Ifado: the DTS ive */
#define SS_SPI_IFADO_IPU    86          /* INT_IRQ_DLA_TOP_0 */
#define SS_SPI_IFADO_SAR    75          /* INT_IRQ_KEYPAD, the DTS adclp's */
#define SS_SPI_IFADO_AES    55          /* INT_IRQ_AESDMA */
#define SS_SPI_IFADO_SDIO_CDZ 116       /* INT_FIQ_SDIO_CDZ_IN */
#define SS_SPI_IFADO_SD_CDZ 119         /* INT_FIQ_SD_CDZ, SAR_GPIO_0-3 */
#define SS_SPI_IFADO_GPI    88          /* INT_IRQ_GPI_OUT */
#define SS_SPI_IFADO_RTC    43          /* INT_IRQ_RTC_PWRGD, the DTS rtcpwc's */
#define SS_SPI_I6C_SCL      52          /* infinity6c: the DTS's vpe, first */
#define SS_SPI_I6C_IPU      85          /* infinity6c: the DTS's "sstar,dla" */
#define SS_SPI_I6C_IVE      87          /* infinity6c: INT_IRQ_IVE */
#define SS_SPI_RTC          76          /* infinity3: INT_IRQ_RTC */
#define SS_SPI_I3_SCL       52          /* infinity3: INT_IRQ_SC_TOP */
#define SS_SPI_I3_ISP       57          /* infinity3: INT_IRQ_ISP */
#define SS_SPI_I3_CSI       65          /* infinity3: INT_IRQ_MIPI_CSI2 */
#define SS_SPI_I3_MFE       60          /* infinity3: INT_IRQ_MFE */
#define SS_SPI_I3_CMDQ      49          /* infinity3: INT_IRQ_CMDQ */
#define SS_SPI_I3_JPE       61          /* infinity3: INT_IRQ_JPE */
#define SS_SPI_I3_VHE       53          /* infinity3: INT_IRQ_VHE */
#define SS_SPI_I3_SDIO      51          /* infinity3: INT_IRQ_SDIO */
#define SS_SPI_I3_FCIE      50          /* infinity3: INT_IRQ_FCIE */
#define SS_SPI_I6_SD2       51          /* INT_IRQ_SDIO */
#define SS_SPI_I6C_SD2      86          /* infinity6c: INT_IRQ_FCIE_TOP */
#define SS_SPI_I3_IVE       56          /* infinity3: INT_IRQ_IVE_INT */
/* Iford's numbers: MS_IRQ from SPI 32, MS_FIQ from 160 (irqs.h) */
#define SS_IPU_BASE         0x19000000
#define SS_IPU_SIZE         0x390000
#define SS_SPI_IFADO_CSI    65          /* INT_IRQ_MIPI_CSI2 */
#define SS_SPI_IFADO_ISP_DMA 84         /* INT_IRQ_ISP_DMA */
#define SS_SPI_IFORD_ISP_DMA 56         /* INT_IRQ_ISP0_DMA */
#define SS_SPI_IFORD_RTC    40          /* INT_IRQ_RTC0 */
#define SS_SPI_IFORD_UART1  69
#define SS_SPI_IFORD_UR0    67          /* the _MERGE lines */
#define SS_SPI_IFORD_UR1    92
#define SS_SPI_IFORD_EMAC   51
#define SS_SPI_IFORD_PM_MIIC 43
#define SS_SPI_IFORD_XZDEC  86
#define SS_SPI_IFORD_VENC   58          /* INT_IRQ_MHE_0 */
#define SS_SPI_IFORD_UHC    63
#define SS_SPI_IFORD_SD     50
#define SS_SPI_IFORD_TIMER  160         /* INT_FIQ_TIMER: all three */
/* The infinity6 dies, as their irqs.h number them */
#define SS_SPI_I6_SD        50          /* INT_IRQ_SD, INT_IRQ_FCIE */
#define SS_SPI_I6E_RTC      40          /* INT_IRQ_RTC */
#define SS_SPI_I6E_MIIC2    44
#define SS_SPI_I6E_DIVP     95          /* INT_IRQ_DIP: mi_divp_isr */
#define SS_SPI_I6E_IPU      85          /* CCIF_RISC2CPU_IRQ */
#define SS_SPI_M6_UART2     114         /* Mercury6: INT_IRQ_UART_2 */
#define SS_SPI_M6_ISPSCL    113         /* Mercury6: DTS ispscl */
#define SS_SPI_M6_SCL_DMA   91          /* Mercury6: DTS scl, the second */
#define SS_SPI_M6_MOVEDMA   92          /* Mercury6: DTS movdma */
#define SS_SPI_M6_IVE       77          /* Mercury6: DTS ive */
#define SS_SPI_M6_CMDQ1     119         /* Mercury6: INT_IRQ_CMDQ_1, cmdq4-7 */
#define SS_SPI_M6_SD2       51          /* Mercury6: INT_IRQ_SDIO */
#define SS_SPI_M6_EMAC1     120         /* Mercury6: INT_IRQ_EMAC_1 */
#define SS_SPI_I6E_TIMER2   99          /* INT_FIQ_TIMER_2 */
#define SS_SPI_I6C_RTC      40          /* INT_IRQ_DIG_TOP, the DTS rtcpwc's */
#define SS_SPI_I6C_UART1    60          /* INT_IRQ_FUART1_28 */
#define SS_SPI_I6C_UR1      75          /* INT_IRQ_URDMA1_0 */
#define SS_SPI_IFORD_WDT    161
/*
 * Ifliegen's (its irqs.h): Iford's groups, many lines moved.  The timers
 * are MS_IRQ lines here, INT_IRQ_TIMER0-2, and the watchdog INT_FIQ_WDT_ADD.
 */
#define SS_SPI_IFL_UART1    60          /* INT_IRQ_FUART1 */
#define SS_SPI_IFL_UR0      69          /* INT_IRQ_FUART0_MERGE */
#define SS_SPI_IFL_UR1      53          /* INT_IRQ_FUART1_MERGE */
#define SS_SPI_IFL_FURDMA   92          /* INT_IRQ_FUART_MERGE */
#define SS_SPI_IFL_MIIC0    98          /* INT_IRQ_MIIC0; i2c1-2 INT_IRQ_MIIC */
#define SS_SPI_IFL_TIMER0   101
#define SS_SPI_IFL_TIMER1   102
#define SS_SPI_IFL_TIMER2   103
#define SS_SPI_IFL_WDT      162
#define SS_SPI_IFL_VENC     174         /* INT_FIQ_HST_2, the DTS venc's */
#define SS_SPI_IFL_IPU1     67          /* INT_IRQ_DLA_TOP_1 */
#define SS_SPI_IFL_CMDQ1    77          /* INT_IRQ_CMDQ1, cmdq4-7 */
#define SS_SPI_TIMER0       96
#define SS_SPI_TIMER1       97
#define SS_SPI_WDT          98
#define SS_SPI_TIMER2       108

/*
 * Reset values the boot chain reads back without writing first, captured
 * on an SSD202D with contrib/mstarpoker by Daniel Palmer (mstar-clean,
 * hw/arm/mstarv7.c).  Same die family as the SSR621Q.
 */
static const SstarRegDefault ss_i2m_defaults[] = {
    /* clkgen (0x1F207000) */
    { 0x1F207008, 0x0001 }, { 0x1F20700C, 0x0001 }, { 0x1F2070CC, 0x1101 },
    { 0x1F2070D0, 0x0211 }, { 0x1F2070D4, 0x45A9 }, { 0x1F2070DC, 0x0101 },
    { 0x1F207108, 0x0001 }, { 0x1F207114, 0x0001 }, { 0x1F207118, 0x0101 },
    { 0x1F207144, 0x0001 }, { 0x1F207148, 0x0001 }, { 0x1F20714C, 0x0101 },
    { 0x1F207150, 0x0001 }, { 0x1F207154, 0x0101 }, { 0x1F207158, 0x0101 },
    { 0x1F20715C, 0x0001 }, { 0x1F207180, 0x0001 }, { 0x1F207184, 0x0001 },
    { 0x1F20718C, 0x0009 }, { 0x1F2071A8, 0x0001 }, { 0x1F2071B0, 0x0100 },
    { 0x1F2071B4, 0x003D }, { 0x1F2071B8, 0x0001 }, { 0x1F2071BC, 0x0001 },
    { 0x1F2071C4, 0xFFFF }, { 0x1F2071CC, 0x0A40 }, { 0x1F2071F8, 0x0101 },
    { 0x1F2071FC, 0xFFFF },
    /* PM clkgen (0x1F001C00) */
    { 0x1F001C00, 0x0003 }, { 0x1F001C20, 0x00FF }, { 0x1F001C50, 0x000F },
    { 0x1F001C58, 0x003F }, { 0x1F001C70, 0x0300 }, { 0x1F001C7C, 0x1800 },
    { 0x1F001CB8, 0x00FF }, { 0x1F001CC0, 0x0003 }, { 0x1F001CD4, 0x0008 },
    { 0x1F001CDC, 0xFFFF }, { 0x1F001CEC, 0xFFFF }, { 0x1F001CF0, 0xFFFF },
    { 0x1F001CF4, 0x003F }, { 0x1F001D24, 0x0020 }, { 0x1F001D28, 0x000F },
    { 0x1F001D30, 0x000F }, { 0x1F001D58, 0x003F }, { 0x1F001D84, 0x3C3F },
    { 0x1F001D88, 0x4000 }, { 0x1F001D8C, 0x0600 }, { 0x1F001D90, 0x2000 },
    { 0x1F001D94, 0x01FF }, { 0x1F001D98, 0x0006 }, { 0x1F001DBC, 0x0003 },
    /* chiptop (0x1F203C00), the bond strap at +0x120 aside */
    { 0x1F203C04, 0x0200 }, { 0x1F203C74, 0x7FF2 }, { 0x1F203C78, 0x800D },
    { 0x1F203C80, 0xFFFF }, { 0x1F203C88, 0xFFFF }, { 0x1F203CC4, 0x7FFF },
    { 0x1F203CC8, 0x7F00 }, { 0x1F203CE0, 0xFFFF }, { 0x1F203CE4, 0x0FFF },
    { 0x1F203CE8, 0xFFFF }, { 0x1F203CEC, 0x0FFF }, { 0x1F203CF0, 0xFFFF },
    { 0x1F203CF4, 0x0FFF }, { 0x1F203D00, 0x0003 }, { 0x1F203D10, 0xFFFF },
    { 0x1F203D14, 0xFFFF }, { 0x1F203D18, 0xFFFF }, { 0x1F203D50, 0x0054 },
    { 0x1F203D94, 0x1006 }, { 0x1F203DCC, 0xFFFF }, { 0x1F203DF0, 0xFFFF },
    { 0x1F203DF4, 0x0003 }, { 0x1F203DF8, 0x000F },
    /* chipver (0x1F003C00): +0x19C revision, read by the GOP code */
    { 0x1F003D9C, 0x0100 },
    /*
     * efuse (0x1F004000): the DDR ZQ / drive-strength calibration and the
     * USB/ETH/MIPI/HDMI analog trims the IPL reads (read_config_word)
     */
    { 0x1F004014, 0x0809 }, { 0x1F004018, 0xE148 }, { 0x1F00401C, 0x000D },
    { 0x1F004020, 0x0010 }, { 0x1F004024, 0x0591 }, { 0x1F004028, 0x4210 },
    { 0x1F00402C, 0x0F70 }, { 0x1F004058, 0x10BD }, { 0x1F00405C, 0x741A },
    { 0x1F004060, 0x84D1 }, { 0x1F004068, 0x5B65 }, { 0x1F00406C, 0x254A },
    { 0x1F004070, 0x4385 }, { 0x1F004074, 0x85CC },
    /* USB PLL, clock gate, UTMI PHYs (powered down) and USBC */
    { 0x1F283E00, 0x11B2 }, { 0x1F284000, 0x11B2 },
    { 0x1F284200, 0xFF05 }, { 0x1F284204, 0x9080 }, { 0x1F284210, 0x04AF },
    { 0x1F284600, 0x0200 },
    { 0x1F284A00, 0xFF05 }, { 0x1F284A04, 0x9080 }, { 0x1F284A10, 0x04AF },
    { 0x1F284E00, 0x0200 },
    { 0x1F285200, 0xFF05 }, { 0x1F285204, 0x9080 }, { 0x1F285210, 0x04AF },
    { 0x1F286200, 0x0200 },
    /* MIPI/DSI analog */
    { 0x1F2A4A00, 0x1000 }, { 0x1F2A4F40, 0x8002 },
    /* DID key: the boot-media strap, 0x20 = SPI NOR */
    { 0x1F0071C0, 0x0020 },
    /*
     * MIU DDR PLL frequency set: what the IPL programs, for a -kernel
     * boot that skips it (the kernel's MIU clock driver divides by it)
     */
    { 0x1F202060, 0x8000 }, { 0x1F202064, 0x0029 },
    { 0 }
};

/*
 * SSR621Q: the infinity2m die in Xiongmai's 4/8/16-channel NVRs, with
 * SATA, HDMI and the video decoder bonded out and DDR3 in the package.
 * The vendor DTS (model "INFINITY2M SSC010A-S01A-S") has memory at
 * 0x20000000 and the U-Boot bootargs LX_MEM=0xFF00000: 256 MiB.
 * Bond 0x1B, as a real SSR621Q's IPL prints it ("D-1b"). Xiongmai's IPL
 * (gf77b33a) sets miupll_233MHz for it; the i2m SDK's (g6759541) knows
 * only 0x1D and 0x1E, prints "unknown miupll" and hangs on silicon.
 */
static const SsSoCConfig ssr621q_soc = {
    .desc               = "SigmaStar SSR621Q (infinity2m, 2x Cortex-A7)",
    .num_cpus           = 2,
    .ram_size_default   = 256 * MiB,
    .chip_id            = 0xF0,
    .bond               = 0x1B,
    .flash_jedec        = 0xC22018,         /* MX25L12835F, 16 MiB */
};

/* The SD slot of SSD20x boards: SDIO0, as on infinity3 */
#define SS_I2M_SD                                                     \
    .sd_bank            = 0x1410,                                     \
    .sd_spi             = SS_SPI_I3_SDIO,                             \
    .sd_cd_addr         = SSTAR_RIU_ADDR(0x000F, 0x47),               \
    .sd_cd_bit          = 1 << 2

/* SSD202D: 128 MiB DDR3 in the package (bond 0x1E). */
static const SsSoCConfig ssd202d_soc = {
    .desc               = "SigmaStar SSD202D (infinity2m, 2x Cortex-A7)",
    .num_cpus           = 2,
    .ram_size_default   = 128 * MiB,
    .chip_id            = 0xF0,
    .bond               = 0x1E,
    .flash_jedec        = 0xEF4018,         /* W25Q128 */
    SS_I2M_SD,
};

/* SSD201: 64 MiB DDR2 in the package (bond 0x1D). */
static const SsSoCConfig ssd201_soc = {
    .desc               = "SigmaStar SSD201 (infinity2m, 2x Cortex-A7)",
    .num_cpus           = 2,
    .ram_size_default   = 64 * MiB,
    .chip_id            = 0xF0,
    .bond               = 0x1D,
    .flash_jedec        = 0xEF4018,
    SS_I2M_SD,
};

/*
 * SSC375 (die "Ifado", Linux "sstar,ifado"): one Cortex-A7 at 1 GHz with
 * DDR in a QFN88, the infinity map with a later FSP-QSPI.  Sources: the
 * kernel DTB and boot chain in a Dahua IPC-HDW1433V-A-IL2 NOR (model
 * "IFADO SSC032B-S01A", Linux 4.9.84, U-Boot 2021.10).  Its IPL picks
 * the DRAM profile by the bond strap, 0x10-0x19 (QFN88 WB512M/ESMT512M/
 * ETRON512M DDR2, NTC1G/WB1G/PM1G DDR3); 0x15, WB1G DDR3, gives the
 * board's mem=128M.  It runs from IMI past 64 KiB (stack 0xA00155E0).
 */
static const SstarRegDefault ss_ifado_defaults[] = {
    /*
     * PM clkgen +0x7C [14:10], the boot device strap: U-Boot's flash
     * driver loads the CIS's NRI records only when (x & 0x19) is 0x18
     * or 0x19, SPI NOR.  The infinity2m value, 0x1800, reads as none.
     */
    { 0x1F001C7C, 0x7800 },
    /*
     * CPU PLL (bank 0x1032): the current LPF word, regs 0x60 and 0x61
     * [7:0], which the clock driver reads while no frequency has been set
     * (ms_cpuclk_recalc_rate in the Maruko SDK's infinity6c clock driver;
     * zero makes the kernel divide by it), and post divider - 1 in reg 0x19.
     * 432 MHz * 2^19 * 16 / 0x374BC6 is the 1 GHz the IPL reports.
     */
    { 0x1F206464, 0x0001 },
    { 0x1F206580, 0x4BC6 }, { 0x1F206584, 0x0037 },
    /*
     * IPU PLL (bank 0x1035): what the kernel's hal_clk_ipupll_init writes
     * when reg 0x11 bit 8 says the PLL is off.  The clock framework works
     * out its rate from the LPF word in regs 0x60/0x61 before that, and
     * divides by it.
     */
    { 0x1F206A44, 0x0180 }, { 0x1F206A48, 0x1088 }, { 0x1F206A64, 0x0001 },
    { 0x1F206B80, 0x6666 }, { 0x1F206B84, 0x0026 }, { 0x1F206B88, 0x0001 },
    { 0 }
};

static const SsSoCConfig ssc375_soc = {
    .desc               = "SigmaStar SSC375 (ifado, 1x Cortex-A7)",
    .die                = SS_DIE_IFADO,
    .num_cpus           = 1,
    .ram_size_default   = 128 * MiB,
    .chip_id            = 0xFF,
    .bond               = 0x15,
    .flash_jedec        = 0xEF4018,         /* W25Q128 */
    .imi_size           = 240 * KiB,          /* IMI_SIZE, registers.h */
    .fsp_sw_cs          = true,
    .smf_ack            = true,
    .defaults           = ss_ifado_defaults,
    .urdma              = true,
    .miic               = 3,
    .miic_sensor_bus    = 1,
    .default_sensor     = "sc431hai",
    .ipc                = true,
    .rtcpwc_spi         = SS_SPI_IFADO_RTC,
    .sd_bank            = 0x1413,           /* DTS sdmmc0 0x1F282600 */
    .sd_spi             = SS_SPI_I6_SD,
    .sd2_bank           = 0x1410,           /* DTS sdmmc1 0x1F282000 */
    .sd2_spi            = SS_SPI_I6_SD2,
};

/*
 * SSC373: Ifado as SSC032A with 64 MiB DDR2, from a Tiandy TC-C320N v2
 * NOR (model "IFADO SSC032A-S01A", Linux 5.10.117, coupler#78).
 */
static const SsSoCConfig ssc373_soc = {
    .desc               = "SigmaStar SSC373 (ifado, 1x Cortex-A7)",
    .die                = SS_DIE_IFADO,
    .num_cpus           = 1,
    .ram_size_default   = 64 * MiB,
    .chip_id            = 0xFF,
    .bond               = 0x14,             /* QFN88: "D-14" on a camera */
    .flash_jedec        = 0xEF4017,         /* W25Q64 */
    .imi_size           = 240 * KiB,          /* IMI_SIZE, registers.h */
    .fsp_sw_cs          = true,
    .smf_ack            = true,
    .defaults           = ss_ifado_defaults,
    .urdma              = true,
    .miic               = 3,
    .miic_sensor_bus    = 1,
    .default_sensor     = "sc2337p",
    .ipc                = true,
    .rtcpwc_spi         = SS_SPI_IFADO_RTC,
    .sd_bank            = 0x1413,           /* DTS sdmmc0 0x1F282600 */
    .sd_spi             = SS_SPI_I6_SD,
    .sd2_bank           = 0x1410,           /* DTS sdmmc1 0x1F282000 */
    .sd2_spi            = SS_SPI_I6_SD2,
};

/*
 * MSC313E (die "infinity3", Linux "mstar,infinity3"): one Cortex-A7 with
 * 64 MiB DDR2 in a QFN.  Sources: the vendor I3 SDK
 * (MSC3XX_SDK_V_1711291828-I3: U-Boot 2015.01, Linux 3.18.30, the
 * prebuilt image_QFN64M-MSC313E flash image) and the MSC313E datasheet.
 * Its mask ROM looks for the IPL at NOR 0x4000 (linux-chenxing.org
 * blobs/bootrom.md); the chip ID is 0xC2.  The IPL sizes DRAM by the wrap
 * and reads no bond strap.  Also booted: the 8 MiB W25Q64 (0xEF4017) NOR
 * of a retail camera with the same chain.
 */
static const SsSoCConfig msc313e_soc = {
    .desc               = "MStar MSC313E (infinity3, 1x Cortex-A7)",
    .die                = SS_DIE_INFINITY3,
    .num_cpus           = 1,
    .ram_size_default   = 64 * MiB,
    .chip_id            = 0xC2,
    .flash_jedec        = 0xEF4018,         /* W25Q128 */
    .ipl_offset         = 0x4000,
    .ipc                = true,
    /*
     * MIIC0/1 only (DTS i2c0@0, i2c1@1); the F22 on MIIC1, the bus the
     * camera's U-Boot sets ("Setting bus to 1").
     */
    .miic               = 2,
    .miic_sensor_bus    = 1,
    .default_sensor     = "jxf22",
};

/*
 * MSC316DC and MSC316DM: the same die and map with 128 MiB in the package.
 * The IPL brings up that DDR by its own tables and sizes it by the wrap,
 * so RAM alone tells them from the MSC313E.
 */
static const SstarRegDefault ss_msc316_defaults[] = {
    /* DID key: the boot-media strap, 0x20 = SPI NOR */
    { 0x1F0071C0, 0x0020 },
    { 0 }
};

#define SS_MSC316_SOC(name, soc)                                      \
    static const SsSoCConfig name##_soc = {                           \
        .desc               = "MStar " soc " (infinity3, 1x Cortex-A7)", \
        .die                = SS_DIE_INFINITY3,                       \
        .num_cpus           = 1,                                      \
        .ram_size_default   = 128 * MiB,                              \
        .chip_id            = 0xC2,                                   \
        .flash_jedec        = 0xEF4018,                               \
        .ipl_offset         = 0x4000,                                 \
        .no_i2m_defaults    = true,                                   \
        .defaults           = ss_msc316_defaults,                     \
        .ipc                = true,                                   \
        .miic               = 2,                                      \
        .miic_sensor_bus    = 1,                                      \
        .default_sensor     = "jxf22",                                \
    }

SS_MSC316_SOC(msc316dc, "MSC316DC");
SS_MSC316_SOC(msc316dm, "MSC316DM");

/*
 * MIU: DRAM size, log2 of MiB, which the kernel's reg_miu_dram_get_size and
 * so mi_sys read.  The IPL writes it once it has found where DRAM wraps
 * (sstar-riu's fill engine); for a boot with no IPL (-kernel) it starts at
 * the machine's own size (sigmastar_common_init).
 */
#define SS_MIU_DRAM_SIZE    SSTAR_RIU_ADDR(0x1659, 0x0D)

/*
 * SSC029 (die "iford", Linux "sstar,iford"): two Cortex-A32s, run here by
 * A7s (see ss_a32_cp_reginfo), a GICv3, and its blocks moved from where
 * the older dies have them.  Sources: the vendor Iford SDK (IMD00V2.1.0:
 * U-Boot 2021.10, Linux 5.10.117) and its prebuilt NOR image
 * ssz029c.128.qfn128_ddr3.  The boot flash is on the non-PM FSP-QSPI,
 * banks 0x100D/0x100E (hal_fsp_qspi_is_boot_storage).
 *
 * Not from the SDK: the chip ID, which nothing in that image reads, and
 * the bond, which the IPL takes as its DRAM profile (0-5 are valid; 0
 * works for this QFN128 DDR3 image).  IMI is the kernel's IMI_SIZE
 * (registers.h), 240 KiB.
 */
/* SD card detect: PAD_SD0_CDZ (vendor hal_card_platform.c), low = card */
#define SS_IFORD_COMMON                                               \
    .die                = SS_DIE_IFORD,                               \
    .num_cpus           = 2,                                          \
    .chip_id            = 0xF0,                                       \
    .flash_jedec        = 0xEF4018,         /* W25Q128 */             \
    .imi_size           = 240 * KiB,                                  \
    .fsp_sw_cs          = true,                                       \
    .fsp_bank           = 0x100D,                                     \
    .qspi_bank          = 0x100E,                                     \
    .smf_ack            = true,                                       \
    .urdma              = true,                                       \
    .sd_cd_addr         = SSTAR_RIU_ADDR(0x103E, 0x14),               \
    .sd_cd_bit          = 1 << 0,                                     \
    .miic               = 3,                                          \
    .miic_sensor_bus    = 1,                /* DTS snr0_mipi_i2c */   \
    .default_sensor     = "os04d10",                                  \
    .ipc                = true,                                       \
    .gpio_bank          = 0x103E

static const SsSoCConfig iford_soc = {
    .desc               = "SigmaStar SSC029 (iford, 2x Cortex-A32)",
    .ram_size_default   = 128 * MiB,
    .bond               = 0,
    SS_IFORD_COMMON,
};

/*
 * The SDK's other Iford parts, by its NOR IPLs and defconfigs: SSC029A,
 * 512 MiB DDR4 in a BGA (DDR4_3200_NTC4G_BGA2, ...ssc029a.512.bga12_ddr4),
 * whose IPL takes any bond; SSC029B, 256 MiB DDR3 (BGA1_DDR3,
 * ...ssc029b.256.bga11_ddr3), whose IPL decodes the bond to its DRAM part
 * and accepts 0x10-0x1D, 0x34-0x35 and 0x50-0x5D only.  Which of those a
 * real SSC029B carries is not known: it has none until bond= is given.
 */
static const SsSoCConfig ssc029a_soc = {
    .desc               = "SigmaStar SSC029A (iford, 2x Cortex-A32)",
    .ram_size_default   = 512 * MiB,
    .bond               = 0,
    SS_IFORD_COMMON,
};

static const SsSoCConfig ssc029b_soc = {
    .desc               = "SigmaStar SSC029B (iford, 2x Cortex-A32)",
    .ram_size_default   = 256 * MiB,
    .bond               = 0,
    .bond_unknown       = "the BGA1 DDR3 IPL takes 0x10-0x1D, 0x34-0x35 or "
                          "0x50-0x5D, and no board value is known",
    SS_IFORD_COMMON,
};

/*
 * SSC034A/B (die "ifliegen", Linux "sgs,ifliegen"): Iford's register map
 * on two Cortex-A7s and a GIC-400 (distributor 0x16001000, CPU interface
 * 0x16002000), its interrupt lines renumbered.  Sources: the vendor
 * Ifliegen SDK (ILSSV01C12: U-Boot 2021.10, TF-A SP_MIN 2.5 as BL32) --
 * its device tree, irqs.h and registers.h, NOR IPLs and defconfigs:
 * SSC034A with 128 MiB in a QFN128 (...ssc034a.128.qfn128), SSC034B with
 * 64 MiB in a QFN88 (...ssc034b.64.qfn88).  The SDK's Linux is 4.9.84.
 *
 * The bond is the IPL's DRAM profile, which it prints: the QFN88 IPL takes
 * 0, 1, 4 and 5 (DDR2 512 Mbit, DDR3 1 Gbit), the QFN128 one 9, 10, 13 and
 * 14 (DDR3 1 Gbit, 2 Gbit), bit 2 making no difference to either.  The
 * defaults are the one profile of each that is the part's DRAM size.  Not
 * from the SDK: the chip ID byte, which nothing in the boot chain checks.
 */
#define SS_IFLIEGEN_COMMON                                            \
    .die                = SS_DIE_IFLIEGEN,                            \
    .num_cpus           = 2,                                          \
    .chip_id            = 0xF0,                                       \
    .flash_jedec        = 0xEF4018,         /* W25Q128 */             \
    .imi_size           = 240 * KiB,                                  \
    .fsp_sw_cs          = true,                                       \
    .fsp_bank           = 0x100D,                                     \
    .qspi_bank          = 0x100E,                                     \
    .smf_ack            = true,                                       \
    .urdma              = true,                                       \
    .sd_bank            = 0x1413,           /* DTS sdmmc0 0x1F282600 */ \
    .sd_spi             = 50,               /* INT_IRQ_SD */          \
    /* PAD_PM_SD_CDZ: GPIO22_IN_REG 0x103E2C BIT0 (hal_gpio_common.c) */ \
    .sd_cd_addr         = SSTAR_RIU_ADDR(0x103E, 0x16),               \
    .sd_cd_bit          = 1 << 0,                                     \
    /* sdmmc1 0x1F282C00, INT_IRQ_SDIO; PAD_SD1_IO6, 0x103E0C BIT0 */  \
    .sd2_bank           = 0x1416,                                     \
    .sd2_spi            = 86,                                         \
    .sd_cd2_addr        = SSTAR_RIU_ADDR(0x103E, 0x06),               \
    .miic               = 3,                                          \
    .miic_sensor_bus    = 1,                                          \
    .ipc                = true,                                       \
    .gpio_bank          = 0x103E

static const SsSoCConfig ssc034a_soc = {
    .desc               = "SigmaStar SSC034A (ifliegen, 2x Cortex-A7)",
    .ram_size_default   = 128 * MiB,
    .bond               = 0x09,             /* QFN128 DDR3 1 Gbit */
    SS_IFLIEGEN_COMMON,
};

static const SsSoCConfig ssc034b_soc = {
    .desc               = "SigmaStar SSC034B (ifliegen, 2x Cortex-A7)",
    .ram_size_default   = 64 * MiB,
    .bond               = 0x00,             /* QFN88 DDR2 512 Mbit */
    SS_IFLIEGEN_COMMON,
};

/*
 * The SSC385 family is the same die in SSC034B's QFN88 (bonds from the SDK's
 * IPL table: 0 and 4 the 64 MiB DDR2, 1 and 5 the 128 MiB DDR3).  The chip
 * ID byte is an SSC385 camera's; stock cameras of both boot these machines.
 */
static const SsSoCConfig ssc385_soc = {
    .desc               = "SigmaStar SSC385 (ifliegen, 2x Cortex-A7)",
    .ram_size_default   = 64 * MiB,
    .bond               = 0x00,             /* QFN88 DDR2 512 Mbit */
    SS_IFLIEGEN_COMMON,
    .chip_id            = 0xAC,
    .default_sensor     = "sc535hai",
};

static const SsSoCConfig ssc385d_soc = {
    .desc               = "SigmaStar SSC385D (ifliegen, 2x Cortex-A7)",
    .ram_size_default   = 128 * MiB,
    .bond               = 0x01,             /* QFN88 DDR3 1 Gbit */
    SS_IFLIEGEN_COMMON,
    .chip_id            = 0xAC,
    .default_sensor     = "os03a10",
};

/*
 * The infinity6 dies.  Sources: the vendor Pudding (infinity6, 6b0, 6e) and
 * Maruko (6c) SDKs' device trees, irqs.h, registers.h and flash HALs, and
 * the chip IDs of ipctool (src/hal/sstar.h).  Their IPLs are the vendor's
 * and do the DDR bring-up themselves, so nothing of the SSD202D capture
 * applies (its efuse trim at 0x1F004014 stops the 6b0 IPL dead): the strap
 * is all they need.
 */
static const SstarRegDefault ss_i6_defaults[] = {
    /* PM clkgen +0x7C [14:10], the boot device strap: SPI NOR, as on Ifado */
    { 0x1F001C7C, 0x7800 },
    /* DID key reg 0x70, the storage strap of chip.c: BIT5, SPI NOR */
    { 0x1F0071C0, 0x0020 },
    { 0 }
};

/*
 * The kernel's mstar_get_revision: the high byte + 1.  It says 2 on every
 * infinity6e read, an MC-K45 and two MC800Gs.
 */
static const SstarRegDefault ss_i6e_revision[] = {
    { SSTAR_RIU_ADDR(0x001E, 0x67), 0x0100 },
    { 0 }
};

/*
 * The boot straps on SPI NAND, each reader its own: U-Boot's
 * ms_devinfo_boot_type and the kernel's mstar_get_storage_type.  On
 * infinity6 and 6b0 U-Boot wants PM clkgen +0x7C [14:10] STORAGE_SPI_NAND
 * (BIT4|BIT0) and the kernel DID key reg 0x70 BIT2; on infinity6e and 6c
 * both want DID key reg 0x70 BIT4.
 */
static const SstarRegDefault ss_nand_straps[] = {
    { 0x1F001C7C, 0x4400 },
    { 0x1F0071C0, 0x0004 },
    { 0 }
};

static const SstarRegDefault ss_i6e_nand_straps[] = {
    { 0x1F0071C0, 0x0010 },
    { 0 }
};

/*
 * What is known of a part's DRAM: OpenIPC/firmware's defconfigs name the
 * vendor SKU of each part, and the SDK's device trees and board configs
 * give the SKU's sizes.  The 6b0 SKUs have one size each.  The others give
 * no way to a size for the part: the SDK offers two, or only a device tree
 * "to be replaced with LX_MEM" that nothing else confirms.  Those defaults
 * are a place to start, and the machine says so unless -m chose.
 */
#define SS_RAM_I6_009A "the vendor SSC009A DTS says 126 MiB, nothing else"
#define SS_RAM_I6_009B "the vendor SSC009B DTS says 254 MiB, nothing else"
#define SS_RAM_012B    "the SDK builds SSC012B for 128 or 256 MiB"
#define SS_RAM_027A    "the SDK builds SSC027A for 64 or 128 MiB"
#define SS_RAM_027D    "the SDK builds SSC027D for 128 or 256 MiB"

#define SS_I6_COMMON                                                  \
    .no_i2m_defaults    = true,                                       \
    .defaults           = ss_i6_defaults,                             \
    .ipc                = true,                                       \
    .sd_bank            = 0x1413,                                     \
    .flash_jedec        = 0xEF4018          /* W25Q128 */

/* infinity6 and 6b0: one Cortex-A7, 96 KiB IMI, the older peripheral map */
#define SS_I6_SOC(name, ram, die_, id, dietxt, ram_note)              \
    static const SsSoCConfig name##_soc = {                           \
        .desc               = "SigmaStar " dietxt ", 1x Cortex-A7)",  \
        .die                = die_,                                   \
        .num_cpus           = 1,                                      \
        .ram_size_default   = ram,                                    \
        .ram_unknown        = ram_note,                               \
        .chip_id            = id,                                     \
        .imi_size           = 96 * KiB,                               \
        .sd_spi             = SS_SPI_I6_SD,                           \
        .sd2_bank           = 0x1410,                                 \
        .sd2_spi            = SS_SPI_I6_SD2,                          \
        .sd_cd_addr         = SSTAR_RIU_ADDR(0x000F, 0x47),           \
        .sd_cd_bit          = 1 << 2,                                 \
        .miic               = 2,                                      \
        .miic_sensor_bus    = 1,                                      \
        .default_sensor     = "imx307",                               \
        SS_I6_COMMON,                                                 \
    }

/*
 * infinity6e: two Cortex-A7s, 184 KiB IMI; the FSP follows the bond.  A part
 * with one core has the GIC of two, and a CPU1 that never starts.
 */
#define SS_I6E_SOC(name, cores, ram, bond_, dietxt, ram_note)         \
    static const SsSoCConfig name##_soc = {                           \
        .desc               = "SigmaStar " dietxt " (infinity6e, "    \
                              #cores "x Cortex-A7)",                  \
        .die                = SS_DIE_INFINITY6E,                      \
        .num_cpus           = 2,                                      \
        .cpu1_dead          = (cores) == 1,                           \
        .ram_size_default   = ram,                                    \
        .ram_unknown        = ram_note,                               \
        .chip_id            = 0xF1,                                   \
        .bond               = bond_,                                  \
        .imi_size           = 184 * KiB,                              \
        .sd_spi             = SS_SPI_I6_SD,                           \
        .sd2_bank           = 0x1410,                                 \
        .sd2_spi            = SS_SPI_I6_SD2,                          \
        .sd_cd_addr         = SSTAR_RIU_ADDR(0x103C, 0x11),           \
        .gpio_bank          = 0x103C,                                 \
        .sd_cd_bit          = 1 << 0,                                 \
        .sd_cd2_addr        = SSTAR_RIU_ADDR(0x103C, 0x26),           \
        .phy_bank           = 0x1514,                                 \
        .rtcpwc_spi         = SS_SPI_I6E_RTC,                         \
        .miic               = 3,                                      \
        .miic_sensor_bus    = 1,                                      \
        .default_sensor     = "imx415",                               \
        SS_I6_COMMON,                                                 \
    }

/*
 * infinity6c: a Cortex-A35 run here by QEMU's ARMv8 "max", a GICv3 and
 * Iford's interrupt groups, 240 KiB IMI.
 */
#define SS_I6C_SOC(name, ram, dietxt, ram_note)                       \
    static const SsSoCConfig name##_soc = {                           \
        .desc               = "SigmaStar " dietxt " (infinity6c, Cortex-A35)", \
        .die                = SS_DIE_INFINITY6C,                      \
        .num_cpus           = 1,                                      \
        .ram_size_default   = ram,                                    \
        .ram_unknown        = ram_note,                               \
        .chip_id            = 0xF9,                                   \
        .imi_size           = 240 * KiB,                              \
        .fsp_sw_cs          = true,                                   \
        .urdma              = true,                                   \
        .sd_spi             = SS_SPI_IFORD_SD,                        \
        .sd2_bank           = 0x1410,                                 \
        .sd2_spi            = SS_SPI_I6C_SD2,                         \
        .sd_cd_addr         = SSTAR_RIU_ADDR(0x103E, 0x06),           \
        .sd_cd_bit          = 1 << 0,                                 \
        .sd_cd2_addr        = SSTAR_RIU_ADDR(0x103E, 0x16),           \
        .gpio_bank          = 0x103E,                                 \
        .phy_bank           = 0x1518,                                 \
        .rtcpwc_spi         = SS_SPI_I6C_RTC,                         \
        .miic               = 3,                                      \
        .miic_sensor_bus    = 1,                                      \
        .default_sensor     = "imx415",                               \
        SS_I6_COMMON,                                                 \
    }

SS_I6_SOC(ssc325, 128 * MiB, SS_DIE_INFINITY6, 0xEF, "SSC325 (infinity6",
          SS_RAM_I6_009A);
SS_I6_SOC(ssc325de, 256 * MiB, SS_DIE_INFINITY6, 0xEF,
          "SSC325DE (infinity6", SS_RAM_I6_009B);
/*
 * The one board seen, a Raysharp camera, says "ChipType: SC327DE_128M" and
 * its U-Boot passes LX_MEM=0x7fc6000.  Its kernel's device tree is SSC009B.
 */
SS_I6_SOC(ssc327de, 128 * MiB, SS_DIE_INFINITY6, 0xEF,
          "SSC327DE (infinity6", NULL);
SS_I6_SOC(ssc333, 64 * MiB, SS_DIE_INFINITY6B0, 0xF2, "SSC333 (infinity6b0",
          NULL);
SS_I6_SOC(ssc335, 64 * MiB, SS_DIE_INFINITY6B0, 0xF2, "SSC335 (infinity6b0",
          NULL);
SS_I6_SOC(ssc335de, 128 * MiB, SS_DIE_INFINITY6B0, 0xF2,
          "SSC335DE (infinity6b0", NULL);
SS_I6_SOC(ssc337, 64 * MiB, SS_DIE_INFINITY6B0, 0xF2, "SSC337 (infinity6b0",
          NULL);
SS_I6_SOC(ssc337de, 128 * MiB, SS_DIE_INFINITY6B0, 0xF2,
          "SSC337DE (infinity6b0", NULL);
SS_I6E_SOC(ssc30kd, 2, 128 * MiB, 0x10, "SSC30KD", SS_RAM_012B);
/*
 * One core: the stock SMP kernel of an Anjoy MC-K45, listed as an SSC30KQ,
 * says "CPU1: failed to boot: -38", and OpenIPC's ssc30kq board has one CPU
 * too.  The bond is the MC-K45's, whose IPL prints it ("D-11"); that camera
 * has 256 MiB.
 */
SS_I6E_SOC(ssc30kq, 1, 128 * MiB, 0x11, "SSC30KQ", SS_RAM_012B);
SS_I6E_SOC(ssc338q, 2, 256 * MiB, 0x10, "SSC338Q", SS_RAM_012B);
/*
 * SSC013A, a BGA with its DRAM outside.  Read on an Anjoy MC800G: CHIPTOP
 * reg 0x48 0x3F, LX_MEM=0x1ffe0000, DID key reg 0x70 0x0A04 (SPI NAND,
 * without the SD card first).
 */
SS_I6E_SOC(ssc339g, 2, 512 * MiB, 0x3F, "SSC339G", NULL);
SS_I6C_SOC(ssc377, 128 * MiB, "SSC377", SS_RAM_027A);
SS_I6C_SOC(ssc377d, 128 * MiB, "SSC377D", SS_RAM_027A);
SS_I6C_SOC(ssc377de, 128 * MiB, "SSC377DE", SS_RAM_027D);
SS_I6C_SOC(ssc377qe, 256 * MiB, "SSC377QE", SS_RAM_027D);
SS_I6C_SOC(ssc378de, 128 * MiB, "SSC378DE", SS_RAM_027D);
SS_I6C_SOC(ssc378qe, 256 * MiB, "SSC378QE", SS_RAM_027D);

/* SSC359G (MSC359G): Mercury6, SSC016A, from an Anjoy MC-D80 NOR */
static const SsSoCConfig ssc359g_soc = {
    .desc               = "SigmaStar SSC359G (mercury6, 2x Cortex-A53)",
    .die                = SS_DIE_MERCURY6,
    .num_cpus           = 2,
    .ram_size_default   = 1 * GiB,
    .chip_id            = 0xF4,
    .imi_size           = 240 * KiB,
    .no_i2m_defaults    = true,
    .defaults           = ss_i6_defaults,
    .ipc                = true,
    .flash_jedec        = 0xEF4018,         /* W25Q128 */
    .sd_bank            = 0x1413,
    .sd_spi             = SS_SPI_IFORD_SD,
    .sd_cd_addr         = SSTAR_RIU_ADDR(0x103E, 0x00),
    .sd_cd_bit          = 1 << 0,
    .sd2_bank           = 0x1410,
    .sd2_spi            = SS_SPI_M6_SD2,
    .sd_cd2_addr        = SSTAR_RIU_ADDR(0x103E, 0x7B),
    .phy_bank           = 0x1518,
    .miic               = 3,
    .miic_sensor_bus    = 1,
    .miic_sensor2_bus   = 2,
    .default_sensor     = "gc5623",
    .gpio_bank          = 0x103E,
};

#define TYPE_SS_MACHINE MACHINE_TYPE_NAME("sigmastar")
OBJECT_DECLARE_SIMPLE_TYPE(SsMachineState, SS_MACHINE)

struct SsMachineState {
    MachineState parent_obj;

    char *flash_file;
    uint32_t flash_jedec;
    uint32_t bond;
    bool bond_set;
    uint32_t flash_nand_id;
    char *sensor;
    char *sensor2;
    char *lens;
    char *rtc;
    uint64_t uuid;
    bool night;
    DeviceState *i3_gpio;
    ARMCPU *cpus[SS_MAX_CPUS];
    MemoryRegion smpctrl;
    uint16_t smpctrl_regs[0x80];
    bool cpu1_dead;
    bool iford;
    bool gicv3;
    bool cpu1_stub;             /* SS_IFORD_CPU1_STUB is installed */
    /* what bus masters see: MIU bus addresses, DRAM from 0 */
    MemoryRegion miu_root;
    MemoryRegion miu_sys;
    MemoryRegion miu_low;
    MemoryRegion miu_hi;
    AddressSpace miu_as;
    MemoryRegion sata_win;
};

static char *ss_machine_get_flash_file(Object *obj, Error **errp)
{
    return g_strdup(SS_MACHINE(obj)->flash_file);
}

static void ss_machine_set_flash_file(Object *obj, const char *value,
                                      Error **errp)
{
    SsMachineState *s = SS_MACHINE(obj);

    g_free(s->flash_file);
    s->flash_file = g_strdup(value);
}

static char *ss_machine_get_rtc(Object *obj, Error **errp)
{
    return g_strdup(SS_MACHINE(obj)->rtc);
}

static void ss_machine_set_rtc(Object *obj, const char *value, Error **errp)
{
    SsMachineState *s = SS_MACHINE(obj);

    g_free(s->rtc);
    s->rtc = g_strdup(value);
}

static char *ss_machine_get_sensor(Object *obj, Error **errp)
{
    return g_strdup(SS_MACHINE(obj)->sensor);
}

static void ss_machine_set_sensor(Object *obj, const char *value,
                                  Error **errp)
{
    SsMachineState *s = SS_MACHINE(obj);

    g_free(s->sensor);
    s->sensor = g_strdup(value);
}

static char *ss_machine_get_sensor2(Object *obj, Error **errp)
{
    return g_strdup(SS_MACHINE(obj)->sensor2);
}

static void ss_machine_set_sensor2(Object *obj, const char *value,
                                  Error **errp)
{
    SsMachineState *s = SS_MACHINE(obj);

    g_free(s->sensor2);
    s->sensor2 = g_strdup(value);
}

static void ss_machine_get_flash_jedec(Object *obj, Visitor *v,
                                      const char *name, void *opaque,
                                      Error **errp)
{
    visit_type_uint32(v, name, &SS_MACHINE(obj)->flash_jedec, errp);
}

static void ss_machine_set_flash_jedec(Object *obj, Visitor *v,
                                      const char *name, void *opaque,
                                      Error **errp)
{
    visit_type_uint32(v, name, &SS_MACHINE(obj)->flash_jedec, errp);
}

static void ss_machine_get_nand_id(Object *obj, Visitor *v, const char *name,
                                   void *opaque, Error **errp)
{
    visit_type_uint32(v, name, &SS_MACHINE(obj)->flash_nand_id, errp);
}

static void ss_machine_set_nand_id(Object *obj, Visitor *v, const char *name,
                                   void *opaque, Error **errp)
{
    visit_type_uint32(v, name, &SS_MACHINE(obj)->flash_nand_id, errp);
}

static void ss_machine_get_bond(Object *obj, Visitor *v, const char *name,
                                void *opaque, Error **errp)
{
    visit_type_uint32(v, name, &SS_MACHINE(obj)->bond, errp);
}

static void ss_machine_set_bond(Object *obj, Visitor *v, const char *name,
                                void *opaque, Error **errp)
{
    SsMachineState *s = SS_MACHINE(obj);

    if (visit_type_uint32(v, name, &s->bond, errp)) {
        s->bond_set = true;
    }
}

static void ss_machine_get_uuid(Object *obj, Visitor *v, const char *name,
                                void *opaque, Error **errp)
{
    visit_type_uint64(v, name, &SS_MACHINE(obj)->uuid, errp);
}

static void ss_machine_set_uuid(Object *obj, Visitor *v, const char *name,
                                void *opaque, Error **errp)
{
    visit_type_uint64(v, name, &SS_MACHINE(obj)->uuid, errp);
}

static char *ss_machine_get_lens(Object *obj, Error **errp)
{
    return g_strdup(SS_MACHINE(obj)->lens ?: "none");
}

static void ss_machine_set_lens(Object *obj, const char *value, Error **errp)
{
    SsMachineState *s = SS_MACHINE(obj);

    if (strcmp(value, "ms41929") && strcmp(value, "none")) {
        error_setg(errp, "lens is ms41929 or none");
        return;
    }
    if (phase_check(PHASE_MACHINE_INITIALIZED)) {
        error_setg(errp, "lens is set before the machine starts");
        return;
    }
    g_free(s->lens);
    s->lens = g_strdup(value);
}

/*
 * lens=ms41929: the zoom / focus lens of an MSC316DM camera with an SC5235
 * (OpenIPC/majestic#527), as /machine/lens-chip.  Its stock firmware drives
 * an MS41929 through /dev/spidev0.0 with the bytes bit-reversed, its reset
 * on GPIO 98 (SAR_GPIO0) and VD_FZ on 99 (SAR_GPIO1); the chip's DC output
 * moves the IR-cut filter.  The controller selects low and the chip high,
 * so the board turns the line around.  The travels are not known: a round
 * figure each, which -global an41908.travel-ab=... overrides.
 */
static void ss_i3_lens(MachineState *machine, DeviceState *mspi,
                       DeviceState *gpio)
{
    SsMachineState *sms = SS_MACHINE(machine);
    DeviceState *d;

    if (!sms->lens || !strcmp(sms->lens, "none")) {
        return;
    }
    d = qdev_new("an41908");
    object_property_add_child(OBJECT(machine), "lens-chip", OBJECT(d));
    qdev_prop_set_uint32(d, "travel-ab", 20000);
    qdev_prop_set_uint32(d, "travel-cd", 20000);
    qdev_prop_set_bit(d, "msb-first", true);
    qdev_prop_set_bit(d, "dc-ircut", true);
    qdev_prop_set_globals(d);
    ssi_realize_and_unref(d, (SSIBus *)qdev_get_child_bus(mspi, "spi"),
                          &error_fatal);
    qdev_connect_gpio_out_named(mspi, "cs", 0,
        qemu_irq_invert(qdev_get_gpio_in_named(d, SSI_GPIO_CS, 0)));
    qdev_connect_gpio_out_named(gpio, "sar-out", 0,
                                qdev_get_gpio_in_named(d, "rstb", 0));
    qdev_connect_gpio_out_named(gpio, "sar-out", 1,
                                qdev_get_gpio_in_named(d, "vd-fz", 0));
}

static char *ss_machine_get_daynight(Object *obj, Error **errp)
{
    return g_strdup(SS_MACHINE(obj)->night ? "night" : "day");
}

/* Before init it is the board's start; afterwards, a change of light. */
static void ss_machine_set_daynight(Object *obj, const char *value,
                                    Error **errp)
{
    SsMachineState *s = SS_MACHINE(obj);

    if (strcmp(value, "day") && strcmp(value, "night")) {
        error_setg(errp, "daynight is day or night");
        return;
    }
    s->night = !strcmp(value, "night");
    if (s->i3_gpio) {
        object_property_set_bool(OBJECT(s->i3_gpio), "night", s->night,
                                 errp);
    }
}

static uint64_t ss_smpctrl_read(void *opaque, hwaddr off, unsigned size)
{
    SsMachineState *s = opaque;
    uint16_t v;

    if ((off & 3) >= 2) {
        return 0;
    }
    v = s->smpctrl_regs[(off >> 2) & 0x7F];
    if (off & 1) {
        return v >> 8;
    }
    return size == 1 ? (v & 0xFF) : v;
}

/*
 * Iford CPU1's way out of the mask ROM, at the top of its stand-in: in
 * Monitor mode ICC_PMR = 0xF0, ICC_IGRPEN0 = 1, ICC_MGRPEN1 = 3 (the
 * IPL's own sequence for CPU0), back to Secure SVC, and on to the entry
 * in smpctrl 0x13/0x14.  Inferred, as the rest of the ROM is.
 */
#define SS_IFORD_CPU1_STUB  (SS_BOOTROM_BASE + SS_BOOTROM_SIZE - 0x100)
static const uint32_t ss_iford_cpu1_stub[] = {
    0xF1020016, 0xE3A000F0, 0xEE040F16, 0xE3A00001, 0xEE0C0FDC,
    0xE3A00003, 0xEECC0FFC, 0xF1020013, 0xE59F100C, 0xE5912050,
    0xE591304C, 0xE1822803, 0xE12FFF12, SS_SMPCTRL_BASE,
};

static void ss_smpctrl_write(void *opaque, hwaddr off, uint64_t val,
                             unsigned size)
{
    SsMachineState *s = opaque;
    int reg = (off >> 2) & 0x7F;
    uint16_t *r = &s->smpctrl_regs[reg];

    if ((off & 3) >= 2) {
        return;
    }
    if (size == 1) {
        *r = (off & 1) ? (*r & 0x00FF) | ((val & 0xFF) << 8)
                       : (*r & 0xFF00) | (val & 0xFF);
    } else {
        *r = val;
    }
    if (s->cpus[1] && !s->cpu1_dead && (s->iford ?
                       reg == SMPCTRL_WAKE && (*r & SMPCTRL_WAKE_CPU1) :
                       reg == SMPCTRL_UNLOCK && *r == SMPCTRL_MAGIC)) {
        uint32_t entry = s->smpctrl_regs[SMPCTRL_BOOT_LO] |
                         ((uint32_t)s->smpctrl_regs[SMPCTRL_BOOT_HI] << 16);
        /* Released from the mask ROM, so in the Secure state. */
        int el = arm_feature(&s->cpus[1]->env, ARM_FEATURE_EL3) &&
                 !(s->iford && s->gicv3 && (*r & SMPCTRL_NS_CPU1)) ? 3 : 1;
        int ret;

        if (s->gicv3 && s->iford) {
            /*
             * The IPL's GIC init, for this core: its redistributor awake
             * (GICR_WAKER.ProcessorSleep clear, a Secure-only write the
             * IPL makes for CPU0) and its lines Non-secure.  A kernel that
             * runs Secure does both itself; under OP-TEE it runs
             * Non-secure, and CPU1's timer would never reach it.
             */
            MemTxAttrs secure = { .secure = 1 };

            address_space_stl_le(&address_space_memory,
                                 SS_GICV3_REDIST + 0x20000 + 0x14, 0,
                                 secure, NULL);
            address_space_stl_le(&address_space_memory,
                                 SS_GICV3_REDIST + 0x20000 +
                                 0x10000 + 0x80, UINT32_MAX, secure, NULL);
        }
        /*
         * A Secure start goes through the stub ROM code below, which
         * gives CPU1's interface what the IPL gives CPU0's from Monitor
         * mode.  A Secure firmware that hands the core to a Non-secure
         * kernel (Iford's OP-TEE does) relies on it: an NS write to
         * ICC_PMR is ignored while PMR is in the Secure half.
         */
        if (s->cpu1_stub && el == 3) {
            entry = SS_IFORD_CPU1_STUB;
        }
        ret = arm_set_cpu_on(s->cpus[1]->mp_affinity, entry, 0, el, false);

        if (ret != QEMU_ARM_POWERCTL_RET_SUCCESS &&
            ret != QEMU_ARM_POWERCTL_ALREADY_ON) {
            qemu_log_mask(LOG_GUEST_ERROR, "sigmastar: cannot start CPU1 "
                          "at 0x%08x (%d)\n", entry, ret);
        }
    }
}

static const MemoryRegionOps ss_smpctrl_ops = {
    .read = ss_smpctrl_read,
    .write = ss_smpctrl_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

/*
 * The IPL header at the start of the SPI NOR (and of the IPL image the
 * ROM copies to IMI):
 *
 *   +0x00  branch over the header      +0x04  "IPL_"
 *   +0x08  image size (16 bits)        +0x0C  CRC-16 of the rest, reflected
 *                                             0x8005 from 0xFFFF
 *   last 4 bytes of the size: "_LPI"
 *
 * The mask ROM checks the magic through the XIU window, copies the
 * image into IMI at 0xA0000000 with BDMA and enters it there, the stack
 * in IMI at 0xA000D000 (Daniel Palmer's ROM notes, docs/system/arm/
 * mstarv7/bootrom.rst).  The IPL then brings up DDR, loads IPL_CUST,
 * which unpacks U-Boot.
 */
#define SS_IPL_MAGIC        0x5F4C5049      /* "IPL_" */
#define SS_IPL_END          0x49504C5F      /* "_LPI" */
#define SS_IPL_STACK        0xA000D000

/*
 * What stands in for the mask ROM: the writes the ROM makes before it
 * enters the IPL -- watchdog off, timer 0 free-running from 0 to
 * 0xFFFFFFFF, the UART0 pad mux and clock -- then sp and a jump to the
 * IPL.  The same {address, value} table runner as anyka.c:
 *
 *     ldr   sp, [pc, #20]
 *     add   r2, pc, #20        @ r2 = table
 *  1: ldmia r2!, {r0, r1}
 *     cmp   r0, #0
 *     strne r1, [r0]
 *     bne   1b
 *     ldr   pc, [r2]
 *     .word SS_IPL_STACK
 */
static const uint32_t ss_bootrom_stub[] = {
    0xE59FD014, 0xE28F2014, 0xE8B20003, 0xE3500000, 0x15801000, 0x1AFFFFFB,
    0xE592F000, SS_IPL_STACK,
};

static const uint32_t ss_bootrom_script[] = {
    0x1F006010, 0x0000, 0x1F006014, 0x0000,     /* WDT MAX_PRD = 0: off */
    0x1F006040, 0x0000,                         /* timer 0 stopped */
    0x1F006048, 0xFFFF, 0x1F00604C, 0xFFFF,     /* MAX = 0xFFFFFFFF */
    0x1F006040, 0x0001,                         /* EN */
    0x1F2070C4, 0x0009,                         /* clk_uart */
    0x1F203D4C, 0x3210,                         /* UART pad mux */
};

/*
 * The NAND layout the vendor's flash writer leaves, in page + spare form:
 * an SNI (the CIS) at the start of a block, whose BL0PBA and BL1PBA name
 * the blocks of the IPL and its copy.  There is no dump of this path of
 * the ROM: the order of the search, the first ten blocks as mdrvPni.c's
 * MAX_CIS_BLOCK_NUM and a bad block's spare byte 0 are the vendor drivers'
 * own rules, taken to be the ROM's.
 */
#define SS_NAND_CIS_BLOCKS  10
#define SS_SNI_MAGIC        "MSTARSEMIUSFDCIS"
/*
 * Where the ROM leaves page 0 (the SNI) and page 1 (the PNI) of the block
 * it found them in: the IPLs of infinity6, 6b0 and 6e take the flash
 * geometry from these two copies and read neither before their first use.
 */
#define SS_IMI_SNI          (SS_IMI_BASE + 0x10000)
#define SS_IMI_PNI          (SS_IMI_BASE + 0x10A00)
#define SS_SNI_SIZE         0x200
/*
 * infinity6c's IPL looks for the PNI further up, and takes up to 62 records
 * of it, not the 0x200 bytes the older IPLs read: the same inference, from
 * the address and magic it checks in the Maruko SDK's IPL.bin.
 */
#define SS_I6C_IMI_PNI      (SS_IMI_BASE + 0x18000)
/*
 * infinity2m's IPL (the SSD20x SDK's board/i2m/boot/ipl) has its copies
 * lower: the SNI at 0xA000A000, its ID count read at +0x10, and the PNI at
 * 0xA000AA00, the same 0xA00 apart.  Without them it reads page 0 forever.
 */
#define SS_I2M_IMI_SNI      (SS_IMI_BASE + 0xA000)
#define SS_I2M_IMI_PNI      (SS_IMI_BASE + 0xAA00)

/*
 * Two forms of SNI.  The older dies' starts "MSTARSEMIUSFDCIS" (the SDKs'
 * snigenerator SPINAND_INFO_t); Iford's starts "SNIB" and has the same
 * fields further on, its ID count at 0x2C (the Iford SDK's own
 * images/cis.bin: page 0x800 at 0x36, BL0PBA 10 and BL1PBA 27 as its
 * partition_layout.txt lists IPL and the backup IPL).  The part itself is
 * in the "SNIF" profile at 0x100, the older layout from its +8: the ID
 * count at 0x108.  The SDK's flash.sni has a generic SNIF, all zero, which
 * the IPL cannot drive the flash with; a board has the record of its part
 * from flash_list-fb.sni there.
 */
typedef struct SsSniForm {
    const char *magic;
    unsigned magic_len, id, spare, page, block_pages, bl0, bl1;
} SsSniForm;

static const SsSniForm ss_sni_mstar = {
    SS_SNI_MAGIC, 16, 0x10, 0x20, 0x22, 0x24, 0x2F, 0x30,
};
static const SsSniForm ss_sni_snib = {
    "SNIB", 4, 0x108, 0x34, 0x36, 0x3A, 0x3F, 0x40,
};

static const SsSniForm *ss_sni_form(const uint8_t *img, gsize len)
{
    if (len < SS_SNI_SIZE) {
        return NULL;
    }
    if (!memcmp(img, ss_sni_mstar.magic, ss_sni_mstar.magic_len)) {
        return &ss_sni_mstar;
    }
    if (!memcmp(img, ss_sni_snib.magic, ss_sni_snib.magic_len)) {
        return &ss_sni_snib;
    }
    return NULL;
}

/* The SNI in block 0 names its own geometry; so do its copies. */
typedef struct SsNandGeom {
    uint32_t page, spare, block_pages;
} SsNandGeom;

static SsNandGeom ss_nand_geom(const uint8_t *img, const SsSniForm *f)
{
    SsNandGeom g = {
        .page = lduw_le_p(img + f->page),
        .spare = lduw_le_p(img + f->spare),
        .block_pages = lduw_le_p(img + f->block_pages),
    };

    return g;
}

static const uint8_t *ss_nand_block(const uint8_t *img, gsize len,
                                    const SsNandGeom *g, uint32_t b)
{
    gsize raw = g->page + g->spare;
    gsize off = (gsize)b * g->block_pages * raw;

    if (off + g->block_pages * raw > len || img[off + g->page] != 0xFF) {
        return NULL;
    }
    return img + off;
}

/*
 * Mercury6's SNI leaves both IPL blocks 0 and the PNI, the page after it,
 * says where the IPL is: a count at 0x0C and 8-byte records from 0x10, first
 * block, blocks a copy, type (3 the IPL), backups.  On a stock Anjoy MC-H12S
 * that is block 10, one block, five backups, blank ones here.  Copy @n's
 * block, or -1.
 */
#define SS_PNI_TYPE_IPL     3
#define SS_PNI_MAX_PARTS    62
#define SS_PNI_SIZE         (0x10 + SS_PNI_MAX_PARTS * 8)

static int ss_pni_ipl_block(const uint8_t *pni, int n)
{
    int parts = lduw_le_p(pni + 0x0C), i;

    for (i = 0; i < MIN(parts, SS_PNI_MAX_PARTS); i++) {
        const uint8_t *r = pni + 0x10 + i * 8;

        if (lduw_le_p(r + 4) == SS_PNI_TYPE_IPL) {
            return n <= lduw_le_p(r + 6) ?
                   lduw_le_p(r) + n * lduw_le_p(r + 2) : -1;
        }
    }
    return -1;
}

/* The IPL's bytes without the spares; the CIS goes to IMI on the way. */
static uint8_t *ss_nand_find_ipl(const uint8_t *img, gsize len,
                                 SsDie die, gsize *out)
{
    bool i6c = die == SS_DIE_INFINITY6C, i2m = die == SS_DIE_INFINITY2M;
    const SsSniForm *f = ss_sni_form(img, len);
    SsNandGeom g = ss_nand_geom(img, f);
    gsize raw = g.page + g.spare, max = g.block_pages * g.page;
    uint32_t b;
    int copy, p;
    bool from_pni;

    if (!g.page || !g.block_pages || len < raw) {
        return NULL;
    }
    for (b = 0; b < SS_NAND_CIS_BLOCKS; b++) {
        const uint8_t *cis = ss_nand_block(img, len, &g, b);

        if (!cis || memcmp(cis, f->magic, f->magic_len)) {
            continue;
        }
        /* the PNI is inside the block, so inside the image */
        from_pni = die == SS_DIE_MERCURY6 && !cis[f->bl0] && !cis[f->bl1] &&
                   g.block_pages >= 2 && g.page >= SS_PNI_SIZE;
        for (copy = 0; copy < (from_pni ? SS_NAND_CIS_BLOCKS : 2); copy++) {
            int at = from_pni ? ss_pni_ipl_block(cis + raw, copy) :
                     cis[copy ? f->bl1 : f->bl0];
            const uint8_t *ipl = at < 0 ? NULL :
                                 ss_nand_block(img, len, &g, at);

            if (ipl && ldl_le_p(ipl + 4) == SS_IPL_MAGIC) {
                uint8_t *buf = g_malloc(max);

                for (p = 0; p < g.block_pages; p++) {
                    memcpy(buf + p * g.page, ipl + p * raw, g.page);
                }
                rom_add_blob_fixed("sigmastar.sni", cis, SS_SNI_SIZE,
                                   i2m ? SS_I2M_IMI_SNI : SS_IMI_SNI);
                rom_add_blob_fixed("sigmastar.pni", cis + raw,
                                   i6c ? g.page : SS_SNI_SIZE,
                                   i6c ? SS_I6C_IMI_PNI :
                                   i2m ? SS_I2M_IMI_PNI : SS_IMI_PNI);
                *out = max;
                return buf;
            }
        }
    }
    return NULL;
}

/* What a chip refuses with "E:CDSPI HDR ERR", inferred: docs/sigmastar.md */
static bool ss_ipl_sealed(const uint8_t *ipl, uint32_t size, const char *path)
{
    uint16_t want = lduw_le_p(ipl + 0x0C), crc = 0xFFFF;
    uint32_t i, end;
    int bit;

    for (i = 0x10; i < size; i++) {
        crc ^= ipl[i];
        for (bit = 0; bit < 8; bit++) {
            crc = crc & 1 ? crc >> 1 ^ 0xA001 : crc >> 1;
        }
    }
    if (crc != want) {
        error_report("sigmastar: %s: the IPL's CRC is 0x%04x, its header says "
                     "0x%04x: a chip would refuse it", path, crc,
                     want);
        return false;
    }
    end = ldl_le_p(ipl + size - 4);
    if (end != SS_IPL_END) {
        error_report("sigmastar: %s: the IPL's 0x%x bytes end in 0x%08x, not "
                     "in \"_LPI\": a chip would refuse it", path,
                     size, end);
        return false;
    }
    return true;
}

static uint64_t ss_bootrom_size(const SsSoCConfig *c)
{
    return c->die == SS_DIE_INFINITY6 ? SS_I6_BOOTROM_SIZE : SS_BOOTROM_SIZE;
}

static bool ss_boot_rom_setup(const uint8_t *img, gsize len, const char *path,
                              uint32_t ipl_offset, bool monitor, bool sealed)
{
    GArray *rom = g_array_new(false, false, sizeof(uint32_t));
    const uint32_t end[3] = { 0, 0, SS_IMI_BASE };
    const uint32_t cps_mon = 0xF1020016;        /* cps #22 */
    uint32_t size;
    guint i;

    if (len < ipl_offset + 0x10) {
        error_report("sigmastar: %s is too short for an IPL at 0x%x",
                     path, ipl_offset);
        return false;
    }
    img += ipl_offset;
    len -= ipl_offset;
    if (ldl_le_p(img + 4) != SS_IPL_MAGIC) {
        error_report("sigmastar: %s has no IPL header (\"IPL_\" at 0x%x)",
                     path, ipl_offset + 4);
        return false;
    }
    size = lduw_le_p(img + 8);
    if (size < (sealed ? 0x14 : 0x10) || size > len) {
        error_report("sigmastar: %s: IPL size 0x%x does not fit IMI",
                     path, size);
        return false;
    }
    if (sealed && !ss_ipl_sealed(img, size, path)) {
        return false;
    }
    /*
     * Iford's IPL toggles SCR.NS around its ICC_HSRE write, which only a
     * core in Monitor mode survives: the ROM must leave it there.  An
     * inference from the IPL: there is no dump of this ROM.
     */
    if (monitor) {
        g_array_append_val(rom, cps_mon);
    }
    g_array_append_vals(rom, ss_bootrom_stub, ARRAY_SIZE(ss_bootrom_stub));
    g_array_append_vals(rom, ss_bootrom_script,
                        ARRAY_SIZE(ss_bootrom_script));
    g_array_append_vals(rom, end, ARRAY_SIZE(end));
    for (i = 0; i < rom->len; i++) {
        g_array_index(rom, uint32_t, i) =
            cpu_to_le32(g_array_index(rom, uint32_t, i));
    }
    rom_add_blob_fixed("sigmastar.bootrom", rom->data, rom->len * 4,
                       SS_BOOTROM_BASE);
    g_array_free(rom, true);
    rom_add_blob_fixed("sigmastar.ipl", img, size, SS_IMI_BASE);
    return true;
}

/* A reset parks CPU1 again: the mailbox forgets its magic and address. */
static void ss_smpctrl_reset(void *opaque)
{
    SsMachineState *s = opaque;

    memset(s->smpctrl_regs, 0, sizeof(s->smpctrl_regs));
}

/* Secondaries wait on smpctrl, never on boot.c's pen. */
static void ss_write_secondary_boot(ARMCPU *cpu,
                                    const struct arm_boot_info *info)
{
}

static void ss_reset_secondary(ARMCPU *cpu, const struct arm_boot_info *info)
{
}

/*
 * Iford's and infinity6c's MIU MMU seen from the CPU: mi_sys maps its buffers
 * at 0x60000000 on, MIU 0x40000000, the MMU's VPA region, and the CPU's
 * accesses go through the table as a bus master's do.
 */
#define SS_VPA_BASE         0x60000000
#define SS_VPA_SIZE         (512 * MiB)
#define SS_M6_MIU_HI        0x100000000ULL

/* Iford's generation: a GICv3 and 128 MS_IRQ lines */
static bool ss_gicv3(const SsSoCConfig *c)
{
    return c->die == SS_DIE_IFORD || c->die == SS_DIE_INFINITY6C ||
           c->die == SS_DIE_MERCURY6;
}

/* Iford's register map: Iford, and Ifliegen on its GIC-400 */
static bool ss_iford_gen(const SsSoCConfig *c)
{
    return c->die == SS_DIE_IFORD || c->die == SS_DIE_IFLIEGEN;
}

/* 128 MS_IRQ lines from SPI 32, MS_FIQ from 160 */
static bool ss_wide_intc(const SsSoCConfig *c)
{
    return c->die == SS_DIE_IFORD || c->die == SS_DIE_INFINITY6C ||
           c->die == SS_DIE_IFLIEGEN;
}

/* the infinity6 dies */
static bool ss_i6(const SsSoCConfig *c)
{
    return c->die == SS_DIE_INFINITY6 || c->die == SS_DIE_INFINITY6B0 ||
           c->die == SS_DIE_INFINITY6E || c->die == SS_DIE_INFINITY6C ||
           c->die == SS_DIE_MERCURY6;
}

/*
 * infinity6e's MMU region is a window above DRAM: mi_sys picks region 3 on a
 * 256 MiB part, CPU 0x50000000, where QEMU would otherwise repeat DRAM from 0
 * and its buffers land on the kernel.  Outside the region the window repeats
 * DRAM as the mirrors do, which is how the IPL sizes it; inside, an address
 * with no entry reaches nothing: a hole that reads zero.
 *
 * It is an IOMMU region, so that a CPU's accesses go to DRAM through its TLB.
 * As plain I/O each word was an exit from the translated code, and an
 * SSC339G's 4K pipeline, whose ISP threads copy their statistics out of such
 * buffers every frame, left the vCPUs no time for anything else.  Mercury6
 * has two, the second at the MIU's place above 4 GiB, which its kernel uses.
 * Iford's and infinity6c's window is the VPA region alone (vpa_only): nothing
 * is there while the MMU is off.
 */
#define TYPE_SS_I6E_WINDOW  "sigmastar-i6e-window"
OBJECT_DECLARE_SIMPLE_TYPE(SsI6eWindow, SS_I6E_WINDOW)

struct SsI6eWindow {
    IOMMUMemoryRegion parent_obj;

    uint64_t ram_size;
    uint64_t miu_base;      /* the window's first MIU address */
    bool vpa_only;          /* no DRAM repeats outside the MMU's region */
    MemoryRegion hole;
    AddressSpace hole_as;
};

static IOMMUTLBEntry ss_i6e_window_translate(IOMMUMemoryRegion *mr, hwaddr off,
                                             IOMMUAccessFlags flag,
                                             int iommu_idx)
{
    SsI6eWindow *w = SS_I6E_WINDOW(mr);
    uint64_t miu = w->miu_base + off, pa, mask;
    bool missed;
    IOMMUTLBEntry e = { .perm = IOMMU_RW };

    sstar_miu_cpu_page(miu, &pa, &mask, &missed);
    e.addr_mask = mask;
    e.iova = off & ~mask;
    if (missed || (w->vpa_only && pa >= w->miu_base)) {
        e.target_as = &w->hole_as;
        e.translated_addr = e.iova;
    } else {
        e.target_as = &address_space_memory;
        e.translated_addr = (SS_DRAM_BASE + (pa & (w->ram_size - 1))) & ~mask;
    }
    return e;
}

/* TCG calls these two without looking whether they are there */
static int ss_i6e_window_attrs_to_index(IOMMUMemoryRegion *mr, MemTxAttrs attrs)
{
    return 0;
}

static int ss_i6e_window_num_indexes(IOMMUMemoryRegion *mr)
{
    return 1;
}

static void ss_i6e_window_class_init(ObjectClass *oc, const void *data)
{
    IOMMUMemoryRegionClass *imrc = IOMMU_MEMORY_REGION_CLASS(oc);

    imrc->translate = ss_i6e_window_translate;
    imrc->attrs_to_index = ss_i6e_window_attrs_to_index;
    imrc->num_indexes = ss_i6e_window_num_indexes;
}

static const TypeInfo ss_i6e_window_info = {
    .name = TYPE_SS_I6E_WINDOW,
    .parent = TYPE_IOMMU_MEMORY_REGION,
    .instance_size = sizeof(SsI6eWindow),
    .class_init = ss_i6e_window_class_init,
};

static uint64_t ss_hole_read(void *opaque, hwaddr off, unsigned size)
{
    return 0;
}

static void ss_hole_write(void *opaque, hwaddr off, uint64_t v, unsigned size)
{
}

static const MemoryRegionOps ss_hole_ops = {
    .read = ss_hole_read,
    .write = ss_hole_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 8,
    .valid.unaligned = true,
    .impl.min_access_size = 1,
    .impl.max_access_size = 8,
    .impl.unaligned = true,
};

static void ss_i6e_window_flush(void)
{
    CPUState *cpu = current_cpu ? current_cpu : first_cpu;

    if (cpu) {
        tlb_flush_all_cpus_synced(cpu);
    }
}

static MemoryRegion *ss_miu_window_new(MachineState *machine, uint64_t base,
                                       uint64_t size, bool vpa_only)
{
    SsI6eWindow *w = g_new0(SsI6eWindow, 1);

    memory_region_init_iommu(w, sizeof(*w), TYPE_SS_I6E_WINDOW, NULL,
                             "sigmastar.miu-mmu", size);
    w->ram_size = machine->ram_size;
    w->miu_base = base;
    w->vpa_only = vpa_only;
    memory_region_init_io(&w->hole, NULL, &ss_hole_ops, NULL,
                          "sigmastar.miu-hole", size);
    address_space_init(&w->hole_as, &w->hole, "sigmastar.miu-hole");
    sstar_miu_set_flush(ss_i6e_window_flush);
    return MEMORY_REGION(w);
}

static qemu_irq ss_spi(DeviceState *gic, DeviceState *intc, int spi)
{
    /*
     * SPI 32 up are the main-intc's MS_IRQ and MS_FIQ groups: to 127, on
     * Iford, whose first group is twice the size, to 191, and past 127 by
     * a second bank's lines (Mercury6: to 159).
     */
    if (spi >= 32 &&
        spi < (object_property_get_bool(OBJECT(intc), "iford",
                                        &error_abort) ? 192 :
               128 + object_property_get_uint(OBJECT(intc), "bank2-lines",
                                              &error_abort))) {
        return qdev_get_gpio_in(intc, spi - 32);
    }
    return qdev_get_gpio_in(gic, spi);
}

/* One FCIE, and the SD card -drive if=sd,index= puts on it. */
static void ss_sd_host(uint32_t bank, qemu_irq irq, int index)
{
    DriveInfo *di = drive_get(IF_SD, 0, index);
    DeviceState *dev = sysbus_create_simple("sstar-fcie",
                                            SSTAR_RIU_ADDR(bank, 0), irq);

    if (di) {
        DeviceState *card = qdev_new(TYPE_SD_CARD);

        qdev_prop_set_drive_err(card, "drive", blk_by_legacy_dinfo(di),
                                &error_fatal);
        qdev_realize_and_unref(card, qdev_get_child_bus(dev, "sd-bus"),
                               &error_fatal);
    }
}

/* The second sensor's name, or NULL without one */
static const char *sms_sensor2(MachineState *machine)
{
    const char *name = SS_MACHINE(machine)->sensor2;

    return name && strcmp(name, "none") ? name : NULL;
}

static void sigmastar_common_init(MachineState *machine, const SsSoCConfig *c)
{
    SsMachineState *sms = SS_MACHINE(machine);
    static struct arm_boot_info binfo;
    static SstarRegDefault chip_id[2];
    MemoryRegion *sysmem = get_system_memory();
    MemoryRegion *imi = g_new(MemoryRegion, 1);
    MemoryRegion *bootrom = g_new(MemoryRegion, 1);
    g_autofree uint8_t *img = NULL;
    gsize img_len = 0;
    DeviceState *gic, *intc, *riu, *fsp, *dev, *i3_isp = NULL, *isp0 = NULL;
    DeviceState *vif = NULL;
    DeviceState *i6e_vif[2] = { NULL };
    const char *sensor1 = sms->sensor ? sms->sensor : c->default_sensor;
    const char *sensor2 = sms_sensor2(machine);
    bool nand, one_uhc;
    const SsSniForm *sni;
    const int ncpus = MIN(machine->smp.cpus, c->num_cpus);
    const uint16_t bond = sms->bond_set ? sms->bond : c->bond;
    const bool sealed = c->die == SS_DIE_IFADO || c->die == SS_DIE_INFINITY6C;
    /* vendor halSERFLASH.c: only the QFN88 has the flash on the PM FSP */
    const bool nonpm_fsp = c->die == SS_DIE_INFINITY6E && (bond & 0x30);

    assert(c->num_cpus <= SS_MAX_CPUS);
    uint64_t off;
    int n;

    /* The MIU decodes a power of two; the window repeats it. */
    if (machine->ram_size > (ss_i6(c) ? SS_DRAM_ALIASED : SS_DRAM_WINDOW) ||
        !is_power_of_2(machine->ram_size)) {
        error_report("sigmastar: DRAM must be a power of two up to %" PRIu64
                     " MiB", (uint64_t)(ss_i6(c) ? SS_DRAM_ALIASED :
                                        SS_DRAM_WINDOW) / MiB);
        exit(1);
    }
    if (sensor2 && (c->die != SS_DIE_INFINITY6E || !sensor1 ||
                    !strcmp(sensor1, "none"))) {
        error_report("sigmastar: sensor2= is infinity6e's, next to sensor=");
        exit(1);
    }
    if (sms->lens && strcmp(sms->lens, "none") && c->die != SS_DIE_INFINITY3) {
        error_report("sigmastar: lens= is infinity3's");
        exit(1);
    }
    if (sms->flash_file) {
        GError *gerr = NULL;

        if (!g_file_get_contents(sms->flash_file, (gchar **)&img, &img_len,
                                 &gerr)) {
            error_report("sigmastar: cannot read %s: %s", sms->flash_file,
                         gerr->message);
            g_error_free(gerr);
            exit(1);
        }
    }

    if (c->bond_unknown && !sms->bond_set) {
        warn_report("sigmastar: this part's bond strap is unknown (%s): "
                    "set it with bond=", c->bond_unknown);
    }
    if (c->ram_unknown &&
        !qemu_opt_get(qemu_find_opts_singleton("memory"), "size")) {
        warn_report("sigmastar: this part's DRAM size is unknown (%s): "
                    "running with %" PRIu64 " MiB, set it with -m",
                    c->ram_unknown, machine->ram_size / MiB);
    }

    /* The image says which chip the board carries, the straps follow it. */
    sni = img ? ss_sni_form(img, img_len) : NULL;
    nand = sni && (ss_i6(c) || c->die == SS_DIE_INFINITY2M ||
                   c->die == SS_DIE_IFADO || ss_iford_gen(c));
    if (nand) {
        SsNandGeom g = ss_nand_geom(img, sni);

        if (!is_power_of_2(g.page) || !is_power_of_2(g.block_pages)) {
            error_report("sigmastar: NAND image with page %u, %u pages a block",
                         g.page, g.block_pages);
            exit(1);
        }
    }

    sms->cpu1_dead = c->cpu1_dead;
    for (n = 0; n < ncpus; n++) {
        Object *o = object_new(machine->cpu_type);

        object_property_set_int(o, "reset-cbar", SS_PERIPHBASE,
                                &error_fatal);
        /*
         * 6 MHz, as the vendor DTS pins arm,armv7-timer: the kernel
         * scales the counter by it.
         */
        object_property_set_int(o, "cntfrq", SS_CNTFRQ_HZ, &error_fatal);
        /*
         * QEMU's "max" runs infinity6c's A35 code, but must say A35: that MIDR
         * is what selects the kernel's __v7_ca35_setup (proc-v7.S), which
         * leaves Monitor mode Non-secure.  In the Secure state the kernel's
         * Group 1 NS interrupts never arrive as IRQs.
         */
        if (c->die == SS_DIE_INFINITY6C) {
            object_property_set_int(o, "midr", SS_MIDR_A35, &error_fatal);
        } else if (c->die == SS_DIE_MERCURY6) {
            object_property_set_int(o, "midr", SS_MIDR_A53, &error_fatal);
        } else if (c->die == SS_DIE_IFORD &&
                   !strcmp(machine->cpu_type, ARM_CPU_TYPE_NAME("max"))) {
            object_property_set_int(o, "midr", SS_MIDR_A32, &error_fatal);
        }
        /* CPU1 parks in the mask ROM until smpctrl releases it. */
        object_property_set_bool(o, "start-powered-off", n > 0,
                                 &error_fatal);
        qdev_realize(DEVICE(o), NULL, &error_fatal);
        sms->cpus[n] = ARM_CPU(o);
        if (ss_gicv3(c)) {
            define_arm_cp_regs(sms->cpus[n], ss_a32_cp_reginfo);
        }
    }

    /*
     * DRAM, mirrored through the whole 512 MiB MIU0 window as the address
     * decode wraps: the IPL sizes DRAM by looking for the wrap.  The next
     * 512 MiB repeat it again: the Xiongmai U-Boot converts its logo into
     * "dstAddr + 0x20000000" with dstAddr already a CPU address (0x2DD00000
     * becomes 0x4DD00000), and the NVR shows it.
     */
    memory_region_add_subregion(sysmem, SS_DRAM_BASE, machine->ram);
    for (off = machine->ram_size; off + machine->ram_size <= SS_DRAM_ALIASED;
         off += machine->ram_size) {
        MemoryRegion *alias = g_new(MemoryRegion, 1);

        memory_region_init_alias(alias, NULL, "sigmastar.dram-mirror",
                                 machine->ram, 0, machine->ram_size);
        memory_region_add_subregion(sysmem, SS_DRAM_BASE + off, alias);
    }

    if (c->die == SS_DIE_IFORD || c->die == SS_DIE_INFINITY6C) {
        memory_region_add_subregion(sysmem, SS_VPA_BASE,
            ss_miu_window_new(machine, SS_VPA_BASE - SS_DRAM_BASE,
                              SS_VPA_SIZE, true));
    }

    if (c->die == SS_DIE_INFINITY6E || c->die == SS_DIE_MERCURY6) {
        /* Mercury6's 512 KiB pages put region 3 at MIU 0x60000000 */
        uint64_t size = c->die == SS_DIE_MERCURY6 ?
                        SS_IMI_BASE - SS_DRAM_BASE - machine->ram_size :
                        3ull * SS_DRAM_WINDOW - machine->ram_size;

        memory_region_add_subregion_overlap(sysmem,
                                            SS_DRAM_BASE + machine->ram_size,
                                            ss_miu_window_new(machine,
                                                machine->ram_size, size, false),
                                            1);
    }

    /* Mercury6's kernel reaches the MIU at CPU 0x1_0000_0000 + MIU too */
    if (c->die == SS_DIE_MERCURY6) {
        MemoryRegion *hi = g_new(MemoryRegion, 1);

        memory_region_init_alias(hi, NULL, "sigmastar.miu-hi", machine->ram,
                                 0, machine->ram_size);
        memory_region_add_subregion(sysmem, SS_M6_MIU_HI, hi);
        memory_region_add_subregion(sysmem, SS_M6_MIU_HI + machine->ram_size,
            ss_miu_window_new(machine, machine->ram_size,
                              SS_DRAM_ALIASED * 2 - machine->ram_size, false));
    }

    memory_region_init_ram(imi, NULL, "sigmastar.imi",
                           c->imi_size ? c->imi_size : SS_IMI_SIZE,
                           &error_fatal);
    memory_region_add_subregion(sysmem, SS_IMI_BASE, imi);
    memory_region_init_rom(bootrom, NULL, "sigmastar.bootrom",
                           ss_bootrom_size(c), &error_fatal);
    memory_region_add_subregion(sysmem, SS_BOOTROM_BASE, bootrom);

    if (ss_gicv3(c)) {
        /* GICv3: the IPL itself reaches for ICC_MSRE. */
        QList *redist = qlist_new();

        qlist_append_int(redist, ncpus);
        gic = qdev_new(gicv3_class_name());
        qdev_prop_set_uint32(gic, "revision", 3);
        qdev_prop_set_uint32(gic, "num-cpu", ncpus);
        qdev_prop_set_uint32(gic, "num-irq", SS_GICV3_NUM_IRQ);
        qdev_prop_set_bit(gic, "has-security-extensions",
                          c->die != SS_DIE_MERCURY6);
        qdev_prop_set_array(gic, "redist-region-count", redist);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(gic), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(gic), 0, SS_PERIPHBASE);
        sysbus_mmio_map(SYS_BUS_DEVICE(gic), 1, SS_GICV3_REDIST);
        for (n = 0; n < ncpus; n++) {
            DeviceState *cpu = DEVICE(sms->cpus[n]);
            int base = SS_GICV3_NUM_IRQ - GIC_INTERNAL + n * GIC_INTERNAL;
            static const int timer_ppi[] = {
                [GTIMER_PHYS] = ARCH_TIMER_NS_EL1_IRQ,
                [GTIMER_VIRT] = ARCH_TIMER_VIRT_IRQ,
                [GTIMER_HYP]  = ARCH_TIMER_NS_EL2_IRQ,
                [GTIMER_SEC]  = ARCH_TIMER_S_EL1_IRQ,
            };
            int t;

            for (t = 0; t < ARRAY_SIZE(timer_ppi); t++) {
                qdev_connect_gpio_out(cpu, t, qdev_get_gpio_in(gic,
                                      base + timer_ppi[t]));
            }
            qdev_connect_gpio_out_named(cpu, "gicv3-maintenance-interrupt",
                                        0, qdev_get_gpio_in(gic,
                                        base + ARCH_GIC_MAINT_IRQ));
        }
    } else {
        /* GIC-400 in the A7 private region: distributor +0x1000, CPU +0x2000 */
        gic = qdev_new(TYPE_A15MPCORE_PRIV);
        qdev_prop_set_uint32(gic, "num-cpu", ncpus);
        qdev_prop_set_uint32(gic, "num-irq",
                             (ss_wide_intc(c) ? 192 : SS_GIC_NUM_SPI) + 32);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(gic), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(gic), 0, SS_PERIPHBASE);
    }
    for (n = 0; n < ncpus; n++) {
        DeviceState *cpu = DEVICE(sms->cpus[n]);
        SysBusDevice *sbd = SYS_BUS_DEVICE(gic);

        sysbus_connect_irq(sbd, n, qdev_get_gpio_in(cpu, ARM_CPU_IRQ));
        sysbus_connect_irq(sbd, n + ncpus,
                           qdev_get_gpio_in(cpu, ARM_CPU_FIQ));
        sysbus_connect_irq(sbd, n + 2 * ncpus,
                           qdev_get_gpio_in(cpu, ARM_CPU_VIRQ));
        sysbus_connect_irq(sbd, n + 3 * ncpus,
                           qdev_get_gpio_in(cpu, ARM_CPU_VFIQ));
    }
    create_unimplemented_device("sigmastar.periphbase", SS_PERIPHBASE,
                                0x8000);

    /* Storage under every RIU bank, and the boot chain's status bits. */
    riu = qdev_new(TYPE_SSTAR_RIU);
    qdev_prop_set_uint16(riu, "bond", bond);
    qdev_prop_set_bit(riu, "smf-ack", c->smf_ack);
    qdev_prop_set_bit(riu, "infinity3", c->die == SS_DIE_INFINITY3);
    qdev_prop_set_bit(riu, "iford", ss_iford_gen(c));
    /*
     * Iford's, Mercury6's and infinity6e's PM pads: a reset button, on
     * PM_GPIO2 of the D80 and PM_GPIO4 of Anjoy's MC800G.  Read low it is
     * held: the vendor's application restores the defaults and restarts.
     */
    qdev_prop_set_bit(riu, "pm-gpio", ss_iford_gen(c) ||
                                      c->die == SS_DIE_MERCURY6 ||
                                      c->die == SS_DIE_INFINITY6E);
    /* the same button on infinity6b0's PM_GPIO4 (an Anjoy MC-J10) */
    qdev_prop_set_bit(riu, "i6b0-gpio", c->die == SS_DIE_INFINITY6B0);
    qdev_prop_set_bit(riu, "miu-bist", ss_i6(c) || c->die == SS_DIE_IFADO);
    qdev_prop_set_bit(riu, "fcie-ack", ss_i6(c) || c->sd_bank);
    qdev_prop_set_bit(riu, "miu-mmu", ss_iford_gen(c) ||
                                      c->die == SS_DIE_INFINITY6C);
    qdev_prop_set_bit(riu, "i6e-mmu", c->die == SS_DIE_INFINITY6E ||
                                      c->die == SS_DIE_MERCURY6);
    qdev_prop_set_bit(riu, "m6-mmu", c->die == SS_DIE_MERCURY6);
    qdev_prop_set_uint16(riu, "phy-bank", c->phy_bank);
    /* card detect: input pads, low with a card in */
    if (c->sd_cd_addr) {
        qdev_prop_set_uint32(riu, "pad0-addr", c->sd_cd_addr);
        qdev_prop_set_uint16(riu, "pad0-mask", c->sd_cd_bit);
        qdev_prop_set_uint16(riu, "pad0-level",
                             drive_get(IF_SD, 0, 0) ? 0 : c->sd_cd_bit);
    }
    if (c->sd_cd2_addr) {
        qdev_prop_set_uint32(riu, "pad1-addr", c->sd_cd2_addr);
        qdev_prop_set_uint16(riu, "pad1-mask", 1);
        qdev_prop_set_uint16(riu, "pad1-level",
                             c->sd2_bank && drive_get(IF_SD, 0, 1) ? 0 : 1);
    }
    sms->iford = ss_iford_gen(c);
    sms->gicv3 = ss_gicv3(c);
    qdev_prop_set_uint16(riu, "gpio-bank", c->gpio_bank);
    qdev_prop_set_uint64(riu, "uuid", sms->uuid);
    if (c->die == SS_DIE_MERCURY6 || c->die == SS_DIE_INFINITY6C ||
        c->die == SS_DIE_IFLIEGEN) {
        qdev_prop_set_uint16(riu, "uuid-bank", 0x101F);
    } else if (c->die == SS_DIE_INFINITY6E) {
        qdev_prop_set_uint16(riu, "uuid-bank", 0x1018);
        qdev_prop_set_uint8(riu, "uuid-reg", 0x54);
        qdev_prop_set_uint8(riu, "uuid-words", 3);
    } else if (c->die == SS_DIE_INFINITY6B0) {
        qdev_prop_set_uint16(riu, "uuid-bank", 0x0020);
        qdev_prop_set_uint8(riu, "uuid-reg", 0x16);
        qdev_prop_set_uint8(riu, "uuid-words", 3);
    }
    if (!c->no_i2m_defaults) {
        sstar_riu_add_defaults(SSTAR_RIU(riu), ss_i2m_defaults);
    }
    if (c->defaults) {
        sstar_riu_add_defaults(SSTAR_RIU(riu), c->defaults);
    }
    if (ss_iford_gen(c)) {
        static SstarRegDefault miu_size[2];

        miu_size[0].addr = SS_MIU_DRAM_SIZE;
        miu_size[0].val = ctz64(machine->ram_size / MiB);
        sstar_riu_add_defaults(SSTAR_RIU(riu), miu_size);
    }
    if (c->die == SS_DIE_INFINITY6E) {
        sstar_riu_add_defaults(SSTAR_RIU(riu), ss_i6e_revision);
    }
    if (nand) {
        sstar_riu_add_defaults(SSTAR_RIU(riu),
                               c->die == SS_DIE_INFINITY6E ||
                               c->die == SS_DIE_INFINITY6C ?
                               ss_i6e_nand_straps : ss_nand_straps);
    }
    /* chipver +0x00: the chip ID byte U-Boot and the kernel identify by */
    chip_id[0].addr = SSTAR_RIU_ADDR(0x001E, 0x00);
    chip_id[0].val = c->chip_id;
    sstar_riu_add_defaults(SSTAR_RIU(riu), chip_id);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(riu), &error_fatal);
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(riu), 0, SSTAR_RIU_BASE, -2);

    intc = qdev_new("sstar-intc");
    qdev_prop_set_bit(intc, "iford", ss_wide_intc(c));
    if (c->die == SS_DIE_MERCURY6) {
        qdev_prop_set_uint32(intc, "bank2-lines", 32);
    }
    object_property_add_child(OBJECT(machine), "intc", OBJECT(intc));
    sysbus_realize_and_unref(SYS_BUS_DEVICE(intc), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(intc), 0, SS_INTC_BASE);
    if (c->die == SS_DIE_MERCURY6) {
        sysbus_mmio_map(SYS_BUS_DEVICE(intc), 1, SSTAR_RIU_ADDR(0x1015, 0));
    }
    for (n = 0; n < (ss_wide_intc(c) ? 160 :
                     c->die == SS_DIE_MERCURY6 ? 128 : 96); n++) {
        qdev_connect_gpio_out(intc, n, qdev_get_gpio_in(gic, 32 + n));
    }

    dev = qdev_new("sstar-timer");
    object_property_set_link(OBJECT(dev), "riu", OBJECT(riu), &error_fatal);
    qdev_prop_set_bit(dev, "level", c->die == SS_DIE_IFLIEGEN);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, SS_TIMER_BASE);
    if (c->die == SS_DIE_IFORD) {
        /* one line for the timers: the first; the others go unconnected */
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ss_spi(gic, intc, SS_SPI_IFORD_TIMER));
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 2,
                           ss_spi(gic, intc, SS_SPI_IFORD_WDT));
    } else if (c->die == SS_DIE_IFLIEGEN) {
        static const int spi[4] = {
            SS_SPI_IFL_TIMER0, SS_SPI_IFL_TIMER1, SS_SPI_IFL_WDT,
            SS_SPI_IFL_TIMER2,
        };

        for (n = 0; n < 4; n++) {
            sysbus_connect_irq(SYS_BUS_DEVICE(dev), n,
                               ss_spi(gic, intc, spi[n]));
        }
    } else if (c->die == SS_DIE_INFINITY6C || c->die == SS_DIE_MERCURY6) {
        /* INT_FIQ_TIMER_0, _1, WDT, _2: MS_FIQ from SPI 160, Mercury6's 128 */
        for (n = 0; n < 4; n++) {
            sysbus_connect_irq(SYS_BUS_DEVICE(dev), n,
                               ss_spi(gic, intc, (c->die == SS_DIE_MERCURY6 ?
                                                  128 : 160) + n));
        }
    } else {
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ss_spi(gic, intc, SS_SPI_TIMER0));
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 1,
                           ss_spi(gic, intc, SS_SPI_TIMER1));
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 2,
                           ss_spi(gic, intc, SS_SPI_WDT));
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 3,
                           ss_spi(gic, intc, c->die == SS_DIE_INFINITY6E ?
                                  SS_SPI_I6E_TIMER2 : SS_SPI_TIMER2));
    }

    /* UART0 is the console (DTS alias serial0), then uart1, fuart, uart2 */
    for (n = 0; n < 4; n++) {
        static const hwaddr base[4] = {
            0x1F221000, 0x1F221200, 0x1F220400, 0x1F221400,
        };
        static const int spi[4] = {
            SS_SPI_UART0, SS_SPI_UART1, SS_SPI_FUART, SS_SPI_UART2,
        };
        static const int iford_spi[4] = {
            SS_SPI_UART0, SS_SPI_IFORD_UART1, SS_SPI_FUART, SS_SPI_UART2,
        };
        /* Ifado DTS: each UART's URDMA block and line; UART2 has none */
        static const hwaddr ur_base[3] = {
            0x1F220C00, 0x1F220E00, 0x1F220600,
        };
        static const int ur_spi[3] = {
            SS_SPI_URDMA0, SS_SPI_URDMA1, SS_SPI_FURDMA,
        };
        static const hwaddr iford_ur_base[3] = {
            0x1F220E00, 0x1F221C00, 0x1F220600,
        };
        static const int iford_ur_spi[3] = {
            SS_SPI_IFORD_UR0, SS_SPI_IFORD_UR1, SS_SPI_FURDMA,
        };
        static const int i6c_spi[4] = {
            SS_SPI_UART0, SS_SPI_I6C_UART1, SS_SPI_FUART, SS_SPI_UART2,
        };
        static const int i6c_ur_spi[3] = {
            SS_SPI_IFORD_UR0, SS_SPI_I6C_UR1, SS_SPI_FURDMA,
        };
        static const int ifl_spi[4] = {
            SS_SPI_UART0, SS_SPI_IFL_UART1, SS_SPI_FUART, SS_SPI_UART2,
        };
        static const int m6_spi[4] = {
            SS_SPI_UART0, SS_SPI_UART1, SS_SPI_FUART, SS_SPI_M6_UART2,
        };
        static const int ifl_ur_spi[3] = {
            SS_SPI_IFL_UR0, SS_SPI_IFL_UR1, SS_SPI_IFL_FURDMA,
        };
        bool iford = ss_wide_intc(c);
        const int *uspi = c->die == SS_DIE_INFINITY6C ? i6c_spi :
                          c->die == SS_DIE_MERCURY6 ? m6_spi :
                          c->die == SS_DIE_IFLIEGEN ? ifl_spi :
                          c->die == SS_DIE_IFORD ? iford_spi : spi;
        const int *urspi = c->die == SS_DIE_INFINITY6C ? i6c_ur_spi :
                           c->die == SS_DIE_IFLIEGEN ? ifl_ur_spi :
                           c->die == SS_DIE_IFORD ? iford_ur_spi : ur_spi;
        bool ur = c->urdma && n < 3;

        /* Ifliegen and Ifado have uart0, uart1 and fuart only */
        if ((c->die == SS_DIE_IFLIEGEN || c->die == SS_DIE_IFADO) && n == 3) {
            break;
        }
        dev = qdev_new("sstar-uart");
        qdev_prop_set_chr(dev, "chardev", serial_hd(n));
        qdev_prop_set_bit(dev, "urdma", ur);
        qdev_prop_set_bit(dev, "urdma-tx-v2", ur);
        qdev_prop_set_bit(dev, "urdma-txfifo",
                          ur && c->die == SS_DIE_IFLIEGEN);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, base[n]);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ss_spi(gic, intc, uspi[n]));
        if (ur) {
            sysbus_mmio_map(SYS_BUS_DEVICE(dev), 1,
                            iford ? iford_ur_base[n] : ur_base[n]);
            sysbus_connect_irq(SYS_BUS_DEVICE(dev), 1,
                               ss_spi(gic, intc, urspi[n]));
        }
    }

    fsp = qdev_new(TYPE_SSTAR_FSP);
    if (sms->flash_file) {
        qdev_prop_set_string(fsp, "flash-file", sms->flash_file);
    }
    {
        /*
         * Without flash-jedec=, the board's part in the size of the image:
         * the same maker and type, the capacity byte log2 of the size
         * (W25Q128 0xEF4018 dumped as 8 MiB is a W25Q64, 0xEF4017).
         */
        uint32_t jedec = c->flash_jedec;

        if (sms->flash_jedec) {
            jedec = sms->flash_jedec;
        } else if (img_len && is_power_of_2(img_len)) {
            jedec = (jedec & ~0xFFu) | ctz64(img_len);
        }
        qdev_prop_set_uint32(fsp, "jedec", jedec);
    }
    qdev_prop_set_bit(fsp, "sw-cs", c->fsp_sw_cs || nand);
    qdev_prop_set_bit(fsp, "out-plus-one", c->fsp_sw_cs || nand);
    if (nand) {
        /*
         * Without flash-nand-id=, the part the SNI names; a generic SNI,
         * whose ID is 0xEE 0xEE and a version, names none, and the board
         * then gets a GD5F1GQ4U, one of the vendor's tested parts.
         */
        uint32_t id = sms->flash_nand_id;
        int i;

        if (!id && img[sni->id + 1] != 0xEE && img[sni->id] <= 4) {
            for (i = 0; i < img[sni->id]; i++) {
                id = id << 8 | img[sni->id + 1 + i];
            }
        }
        qdev_prop_set_bit(fsp, "nand", true);
        qdev_prop_set_uint32(fsp, "page-size", lduw_le_p(img + sni->page));
        qdev_prop_set_uint32(fsp, "spare-size", lduw_le_p(img + sni->spare));
        qdev_prop_set_uint32(fsp, "block-pages",
                             lduw_le_p(img + sni->block_pages));
        qdev_prop_set_uint32(fsp, "nand-id", id ?: 0xC8F1);
    }
    sysbus_realize_and_unref(SYS_BUS_DEVICE(fsp), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(fsp), 0, SS_ISP_BASE);
    sysbus_mmio_map(SYS_BUS_DEVICE(fsp), 1, c->fsp_bank ?
                    SSTAR_RIU_ADDR(c->fsp_bank, 0) : nonpm_fsp ?
                    SSTAR_RIU_ADDR(0x100D, 0) : SS_FSP_BASE);
    sysbus_mmio_map(SYS_BUS_DEVICE(fsp), 2, c->qspi_bank ?
                    SSTAR_RIU_ADDR(c->qspi_bank, 0) : nonpm_fsp ?
                    SSTAR_RIU_ADDR(0x100E, 0) : SS_QSPI_BASE);
    sysbus_mmio_map(SYS_BUS_DEVICE(fsp), 3, SS_XIU_BASE);
    sysbus_connect_irq(SYS_BUS_DEVICE(fsp), 0, ss_spi(gic, intc, SS_SPI_FSP));

    /*
     * The infinity/infinity3 PM RTC, bank 0x0012 (DTS "mstar,infinity-rtc"
     * at 0x1F002400).  infinity2m and later have the RTCPWC instead; its
     * interrupt goes unconnected on infinity2m, whose driver takes none.
     */
    if (c->die == SS_DIE_IFORD) {
        /*
         * The IPU's space (MI_IPU_Mapping_Riu_ChipTop_IPU_Space): SRAM and
         * registers, as plain storage.  A STUB: the driver can power it up
         * and clear it, and nothing behind it computes.
         */
        MemoryRegion *ipu = g_new(MemoryRegion, 1);

        memory_region_init_ram(ipu, NULL, "sigmastar.ipu-stub", SS_IPU_SIZE,
                               &error_fatal);
        memory_region_add_subregion(sysmem, SS_IPU_BASE, ipu);

        dev = qdev_new("sstar-rtcpwc");
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, SSTAR_RIU_ADDR(0x0034, 0));
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ss_spi(gic, intc, SS_SPI_IFORD_RTC));
    }
    if (c->die == SS_DIE_IFLIEGEN) {
        /* the DTS rtcpwc: INT_IRQ_FLAG_POC, Iford's line */
        dev = qdev_new("sstar-rtcpwc");
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, SSTAR_RIU_ADDR(0x0034, 0));
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ss_spi(gic, intc, SS_SPI_IFORD_RTC));
    }
    if (c->rtcpwc_spi) {
        dev = qdev_new("sstar-rtcpwc");
        /* the IPL on 6e checks the handshake; 6c is Iford's, without it */
        qdev_prop_set_bit(dev, "iso-fsm", c->die == SS_DIE_INFINITY6E ||
                                           c->die == SS_DIE_IFADO);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, SSTAR_RIU_ADDR(0x0034, 0));
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ss_spi(gic, intc, c->rtcpwc_spi));
    }
    if (c->die == SS_DIE_INFINITY6 || c->die == SS_DIE_INFINITY6B0) {
        /* The DTS has the infinity PM RTC here, at the infinity3 SPI */
        dev = qdev_new("sstar-rtc");
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, SSTAR_RIU_ADDR(0x0012, 0));
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ss_spi(gic, intc, SS_SPI_RTC));
    }
    if (c->die == SS_DIE_INFINITY2M) {
        dev = qdev_new("sstar-rtcpwc");
        qdev_prop_set_bit(dev, "iso-fsm", true);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, SSTAR_RIU_ADDR(0x0034, 0));
    }
    if (c->die == SS_DIE_INFINITY3) {
        dev = qdev_new("sstar-rtc");
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, SSTAR_RIU_ADDR(0x0012, 0));
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ss_spi(gic, intc, SS_SPI_RTC));

        /* the scaler VIP's YUV gamma SRAM port, SCNR bank regs 0x40-0x4F */
        dev = qdev_new("sstar-vip-gamma");
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, SSTAR_RIU_ADDR(0x1226, 0x40));
        /* and its RGB gamma SRAM ports, HVSP1 bank regs 0x7A-0x7F */
        dev = qdev_new("sstar-rgb-gamma");
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, SSTAR_RIU_ADDR(0x1211, 0x7A));

        /*
         * The video input: the ISP top (bank 0x1302), its menuload (0x1306)
         * and the CSI MAC (0x1204) are the frame clock, which drives the
         * scaler's frame interrupts and DMA clients (SCL0 bank 0x1218),
         * and the pixel pipeline, which renders the sensor's picture (the
         * "sensor" link, set below) and hands it to the scaler.
         */
        {
            DeviceState *isp = qdev_new("sstar-i3-isp");

            i3_isp = isp;
            object_property_add_child(OBJECT(machine), "isp", OBJECT(isp));
            object_property_set_link(OBJECT(isp), "riu", OBJECT(riu),
                                     &error_fatal);
            sysbus_realize_and_unref(SYS_BUS_DEVICE(isp), &error_fatal);
            sysbus_mmio_map(SYS_BUS_DEVICE(isp), 0,
                            SSTAR_RIU_ADDR(0x1302, 0));
            sysbus_mmio_map(SYS_BUS_DEVICE(isp), 1,
                            SSTAR_RIU_ADDR(0x1306, 0));
            sysbus_mmio_map(SYS_BUS_DEVICE(isp), 2,
                            SSTAR_RIU_ADDR(0x1204, 0));
            sysbus_connect_irq(SYS_BUS_DEVICE(isp), 0,
                               ss_spi(gic, intc, SS_SPI_I3_ISP));
            sysbus_connect_irq(SYS_BUS_DEVICE(isp), 1,
                               ss_spi(gic, intc, SS_SPI_I3_CSI));

            dev = qdev_new("sstar-i3-scl");
            object_property_set_link(OBJECT(dev), "riu", OBJECT(riu),
                                     &error_fatal);
            object_property_set_link(OBJECT(dev), "isp", OBJECT(isp),
                                     &error_fatal);
            sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
            sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0,
                            SSTAR_RIU_ADDR(0x1218, 0));
            sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                               ss_spi(gic, intc, SS_SPI_I3_SCL));
            qdev_connect_gpio_out(isp, 0, qdev_get_gpio_in(dev, 0));
            qdev_connect_gpio_out(isp, 1, qdev_get_gpio_in(dev, 1));
        }

        /*
         * The GPIO pads (PADGPIO 0x103C, PM GPIO 0x000F), the SAR ADC
         * (0x0014) and the PM-sleep interrupt controller (PMSLEEP 0x000E
         * regs 0x00-0x0F), cascaded into the main controller's MS_IRQ 2.
         */
        dev = qdev_new("sstar-i3-gpio");
        object_property_set_bool(OBJECT(dev), "night", sms->night,
                                 &error_fatal);
        /* PM_SD_CDZ reads "card in" when -drive if=sd gives one */
        object_property_set_bool(OBJECT(dev), "sd-card",
                                 drive_get(IF_SD, 0, 0) != NULL,
                                 &error_fatal);
        object_property_add_child(OBJECT(machine), "gpio", OBJECT(dev));
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, SSTAR_RIU_ADDR(0x000E, 0));
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 1, SSTAR_RIU_ADDR(0x000F, 0));
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 2, SSTAR_RIU_ADDR(0x103C, 0));
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 3, SSTAR_RIU_ADDR(0x0014, 0));
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ss_spi(gic, intc, SS_SPI_PM_SLEEP));
        sms->i3_gpio = dev;

        /* MSPI0 and MSPI1, banks 0x1110 and 0x1111 */
        {
            DeviceState *mspi = sysbus_create_simple("sstar-mspi", 0x1F222000,
                                    ss_spi(gic, intc, SS_SPI_MSPI0));

            sysbus_create_simple("sstar-mspi", 0x1F222200,
                                 ss_spi(gic, intc, SS_SPI_MSPI0 + 1));
            ss_i3_lens(machine, mspi, dev);
        }

        /*
         * The SD slot: SDIO0 (banks 0x1410-0x1411), an FCIE5 on its SDIO
         * port, with the card from -drive if=sd
         */
        ss_sd_host(0x1410, ss_spi(gic, intc, SS_SPI_I3_SDIO), 0);
        /* The FCIE on the NAND pads; the vendor DTS leaves it unused. */
        ss_sd_host(0x1402, ss_spi(gic, intc, SS_SPI_I3_FCIE), 1);

        /*
         * Audio: BACH's DMAs (bank 0x1502) and its interrupt enable (bank
         * 0x1503); playback to the machine's audiodev, if it has one.
         */
        dev = qdev_new("sstar-i3-bach");
        if (machine->audiodev) {
            qdev_prop_set_string(dev, "audiodev", machine->audiodev);
        }
        object_property_add_child(OBJECT(machine), "audio", OBJECT(dev));
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, SSTAR_RIU_ADDR(0x1502, 0));
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 1, SSTAR_RIU_ADDR(0x1503, 0));
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ss_spi(gic, intc, SS_SPI_AUDIO));

        /*
         * The scaler's command queue, one engine at bank 0x1120: it
         * applies scaling changes at a frame end while streaming.
         */
        dev = qdev_new("sstar-cmdq");
        qdev_prop_set_bit(dev, "infinity3", true);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, SSTAR_RIU_ADDR(0x1120, 0));
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ss_spi(gic, intc, SS_SPI_I3_CMDQ));

        /* the H.264 encoder, banks 0x1324-0x1325 */
        dev = qdev_new("sstar-mfe");
        qdev_prop_set_uint64(dev, "dram-size", machine->ram_size);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, 0x1F264800);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ss_spi(gic, intc, SS_SPI_I3_MFE));

        /* the image engine, banks 0x1520 and 0x1521 */
        dev = qdev_new("sstar-ive");
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, 0x1F2A4000);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 1, 0x1F2A4200);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ss_spi(gic, intc, SS_SPI_I3_IVE));

        /* the JPEG encoder, bank 0x1320 */
        dev = qdev_new("sstar-i3-jpe");
        qdev_prop_set_uint64(dev, "dram-size", machine->ram_size);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, 0x1F264000);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ss_spi(gic, intc, SS_SPI_I3_JPE));

        /*
         * The H.265 encoder (Hantro H2 v3): its conf bank 0x1328 and the
         * Hantro registers, two RIU words each, in banks 0x1329-0x132B.
         */
        dev = qdev_new("sstar-vhe");
        qdev_prop_set_uint64(dev, "dram-size", machine->ram_size);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, 0x1F265000);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 1, 0x1F265200);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ss_spi(gic, intc, SS_SPI_I3_VHE));
    }

    /* SHA, RSA, AES and Ifado's random generator, bank 0x1122 */
    dev = qdev_new("sstar-crypto");
    qdev_prop_set_bit(dev, "rng", c->die == SS_DIE_IFADO);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, SSTAR_RIU_ADDR(0x1122, 0));
    if (c->die == SS_DIE_IFADO) {
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ss_spi(gic, intc, SS_SPI_IFADO_AES));
    }

    dev = qdev_new("sstar-bdma");
    object_property_set_link(OBJECT(dev), "fsp", OBJECT(fsp), &error_fatal);
    if (c->die == SS_DIE_INFINITY6E || c->die == SS_DIE_MERCURY6) {
        /*
         * The registers hold 32 bits (reg_ch0_dst_a1 is a full word; the
         * IPLs' 12-bit mask is theirs): mi_sys clears buffers in the MMU
         * region this way, MIU 0x30000000 on a 256 MiB part.
         */
        qdev_prop_set_uint32(dev, "addr-mask", 0x7FFFFFFF);
    }
    if (c->die == SS_DIE_INFINITY6 || c->die == SS_DIE_INFINITY6B0) {
        /* BDMA1-3 at banks 0x100220/40/60 there (registers.h) */
        qdev_prop_set_uint32(dev, "chan-regs", 0x10);
    }
    if (ss_iford_gen(c)) {
        DeviceState *xzd = qdev_new(TYPE_SSTAR_XZDEC);

        sysbus_realize_and_unref(SYS_BUS_DEVICE(xzd), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(xzd), 0, SSTAR_RIU_ADDR(0x11D7, 0));
        /* Ifliegen's irqs.h has no XZ_DEC line: polled, as its IPL does */
        if (c->die == SS_DIE_IFORD) {
            sysbus_connect_irq(SYS_BUS_DEVICE(xzd), 0,
                               ss_spi(gic, intc, SS_SPI_IFORD_XZDEC));
        }
        object_property_set_link(OBJECT(dev), "xzdec", OBJECT(xzd),
                                 &error_fatal);
    }
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, SS_BDMA_BASE);
    {
        static const int spi[4] = {
            SS_SPI_BDMA0, SS_SPI_BDMA1, SS_SPI_BDMA2, SS_SPI_BDMA3,
        };

        if (c->die == SS_DIE_IFLIEGEN || c->die == SS_DIE_INFINITY6C ||
            c->die == SS_DIE_IFADO) {
            /*
             * bdma0-3 share INT_IRQ_BDMA (DTS); msys copies on channel 2.
             * infinity6c likewise: its kernel's HalBdma device 0 is
             * these four channels on SPI 72 ("BdmaIsr", HalBdma_ISR
             * polls each), where msys_dma_fill_lineoffset runs on
             * channel 1 and waits for it; the DTS's SPI 73 is "bdma1",
             * another block at 0x1F201600.
             */
            DeviceState *or = qdev_new(TYPE_OR_IRQ);

            qdev_prop_set_uint16(or, "num-lines", 4);
            qdev_realize_and_unref(or, NULL, &error_fatal);
            qdev_connect_gpio_out(or, 0, ss_spi(gic, intc, SS_SPI_BDMA0));
            for (n = 0; n < 4; n++) {
                sysbus_connect_irq(SYS_BUS_DEVICE(dev), n,
                                   qdev_get_gpio_in(or, n));
            }
        } else {
            for (n = 0; n < 4; n++) {
                sysbus_connect_irq(SYS_BUS_DEVICE(dev), n,
                                   ss_spi(gic, intc, spi[n]));
            }
        }
    }
    if (c->die == SS_DIE_IFADO) {
        DeviceState *or = qdev_new(TYPE_OR_IRQ);

        /* DTS bdma4-7 */
        dev = qdev_new("sstar-bdma");
        object_property_set_link(OBJECT(dev), "fsp", OBJECT(fsp),
                                 &error_fatal);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, 0x1F201600);
        qdev_prop_set_uint16(or, "num-lines", 4);
        qdev_realize_and_unref(or, NULL, &error_fatal);
        qdev_connect_gpio_out(or, 0, ss_spi(gic, intc, SS_SPI_BDMA1));
        for (n = 0; n < 4; n++) {
            sysbus_connect_irq(SYS_BUS_DEVICE(dev), n, qdev_get_gpio_in(or, n));
        }
    }
    if (c->die == SS_DIE_IFADO) {
        DeviceState *gpio;

        dev = qdev_new("sstar-adclp");
        object_property_add_child(OBJECT(machine), "adc", OBJECT(dev));
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, SSTAR_RIU_ADDR(0x0014, 0));
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ss_spi(gic, intc, SS_SPI_IFADO_SAR));

        gpio = qdev_new("sstar-gpio");
        object_property_add_child(OBJECT(machine), "gpio", OBJECT(gpio));
        object_property_set_bool(OBJECT(gpio), "gpio22",
                                 !drive_get(IF_SD, 0, 0), &error_fatal);
        object_property_set_bool(OBJECT(gpio), "gpio6",
                                 !drive_get(IF_SD, 0, 1), &error_fatal);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(gpio), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(gpio), 0, SSTAR_RIU_ADDR(0x103E, 0));
        sysbus_mmio_map(SYS_BUS_DEVICE(gpio), 1, SSTAR_RIU_ADDR(0x103D, 0));
        sysbus_connect_irq(SYS_BUS_DEVICE(gpio), 0,
                           ss_spi(gic, intc, SS_SPI_IFADO_GPI));
        for (n = 0; n < 6; n++) {
            qdev_connect_gpio_out_named(gpio, "direct", n,
                                        ss_spi(gic, intc, n ?
                                               SS_SPI_IFADO_SD_CDZ + n - 1 :
                                               SS_SPI_IFADO_SDIO_CDZ));
        }
        for (n = 0; n < 4; n++) {
            qdev_connect_gpio_out_named(dev, "sar-pad", n,
                                        qdev_get_gpio_in_named(gpio,
                                                               "sar-pad", n));
        }
        for (n = 0; n < 2; n++) {
            dev = qdev_new("sstar-gop");
            qdev_prop_set_uint32(dev, "index", n);
            object_property_set_link(OBJECT(dev), "riu", OBJECT(riu),
                                     &error_fatal);
            sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
            sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0,
                            SSTAR_RIU_ADDR(n ? 0x1683 : 0x1231, 0));
        }
        sysbus_create_simple("sstar-mspi", 0x1F222000,
                             ss_spi(gic, intc, SS_SPI_MSPI0));
        sysbus_create_simple("sstar-mspi", 0x1F222200,
                             ss_spi(gic, intc, SS_SPI_MSPI0 + 1));
        dev = qdev_new("sstar-ifado-ipu");
        object_property_set_link(OBJECT(dev), "riu", OBJECT(riu),
                                 &error_fatal);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, 0x1F366000);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ss_spi(gic, intc, SS_SPI_IFADO_IPU));
    }
    if (c->die == SS_DIE_MERCURY6) {
        /* the kernel's copies and blits (msys_dma_copy, msys_dma_blit) */
        sysbus_create_simple("sstar-movedma", SSTAR_RIU_ADDR(0x100B, 0),
                             ss_spi(gic, intc, SS_SPI_M6_MOVEDMA));
        /* the image engine, banks 0x1190/1 (DTS "sstar,infinity-ive") */
        dev = sysbus_create_simple("sstar-ive", SSTAR_RIU_ADDR(0x1190, 0),
                                   ss_spi(gic, intc, SS_SPI_M6_IVE));
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 1, SSTAR_RIU_ADDR(0x1191, 0));
    }

    /*
     * Ifliegen's encoder is Iford's: the RISC firmware interface at
     * 0x1F34C800 (mi_venc.ko DRV_VENC_TOP_RiscHostFwInit), whose window the
     * DTS venc's "vpu-bit" 0x1F34D000 lies in; its interrupt INT_FIQ_HST_2.
     * Beside it a 32-bit wrapper page at 0x1F34E000, as plain storage
     * (DRV_VENC_DEV_GpCtrlInit and EnableHskMode write +0x204, +0x420,
     * +0x480): +0x404 [28:27] = 2 is its buffers in MIU, not shared IMI,
     * which DRV_VENC_DEV_ImiShareCheck requires.
     */
    if (c->die == SS_DIE_IFLIEGEN) {
        MemoryRegion *gp = g_new(MemoryRegion, 1);

        memory_region_init_ram(gp, NULL, "sigmastar.venc-wrapper", 0x1000,
                               &error_fatal);
        stl_le_p((uint8_t *)memory_region_get_ram_ptr(gp) + 0x404,
                 0x10000000);
        memory_region_add_subregion(sysmem, 0x1F34E000, gp);

        dev = qdev_new("sstar-venc");
        qdev_prop_set_bit(dev, "iford", true);
        qdev_prop_set_bit(dev, "cmd-ring", true);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, 0x1F34C800);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ss_spi(gic, intc, SS_SPI_IFL_VENC));

        /* the image engine, the DTS "sgs,infinity-ive": infinity6c's */
        dev = qdev_new("sstar-ive");
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, 0x1F232000);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 1, 0x1F232200);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ss_spi(gic, intc, SS_SPI_I6C_IVE));

        /* the JPEG encoder, the DTS "sgs,cedric-jpe" */
        dev = qdev_new("sstar-jpe");
        qdev_prop_set_bit(dev, "ifado", true);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, SSTAR_RIU_ADDR(0x1232, 0));
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ss_spi(gic, intc, SS_SPI_JPE));

        /* the neural network unit: two cores the CPU drives itself */
        dev = sysbus_create_varargs("sstar-ifl-ipu", 0x18000000,
                                    ss_spi(gic, intc, SS_SPI_I6E_IPU),
                                    ss_spi(gic, intc, SS_SPI_IFL_IPU1), NULL);

        /* the overlay planes of the scaler and of the JPEG encoder */
        for (n = 0; n < 2; n++) {
            dev = qdev_new("sstar-gop");
            qdev_prop_set_uint32(dev, "index", n ? 2 : 0);
            qdev_prop_set_bit(dev, "ifliegen", true);
            object_property_set_link(OBJECT(dev), "riu", OBJECT(riu),
                                     &error_fatal);
            sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
            sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0,
                            SSTAR_RIU_ADDR(n ? 0x1235 : 0x1281, 0));
        }

        dev = qdev_new("sstar-bach");
        qdev_prop_set_uint32(dev, "unit-shift", 4);
        qdev_prop_set_bit(dev, "rate-sel", true);
        qdev_prop_set_bit(dev, "ifliegen", true);
        qdev_prop_set_bit(dev, "playback", true);
        if (machine->audiodev) {
            qdev_prop_set_string(dev, "audiodev", machine->audiodev);
        }
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, SSTAR_RIU_ADDR(0x1502, 0));
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ss_spi(gic, intc, SS_SPI_AUDIO));

        /* two groups of four engines, an interrupt and a trigger mux each */
        dev = qdev_new("sstar-cmdq");
        qdev_prop_set_uint32(dev, "idle-bits", 1u << 11);
        qdev_prop_set_bit(dev, "mask-hi", true);
        qdev_prop_set_bit(dev, "end-inclusive", true);
        qdev_prop_set_bit(dev, "trig-mux", true);
        qdev_prop_set_bit(dev, "mux-ifl", true);
        qdev_prop_set_uint32(dev, "irq-split", 4);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        for (n = 0; n < 8; n++) {
            sysbus_mmio_map(SYS_BUS_DEVICE(dev), n,
                            SSTAR_RIU_ADDR(n ? 0x1122 + n : 0x1120, 0));
        }
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ss_spi(gic, intc, SS_SPI_CMDQ));
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 1,
                           ss_spi(gic, intc, SS_SPI_IFL_CMDQ1));
    }

    /*
     * Ifado's video encoder, at its firmware interface: the RISC control
     * block at 0x1F34C800 and the encoder's at 0x1F34CC00 (sstar_mi.ko's
     * HalVencIos*; the DTS "venc" node, "mhe-irq").
     */
    if (c->die == SS_DIE_IFADO || c->die == SS_DIE_IFORD ||
        c->die == SS_DIE_INFINITY6C) {
        bool i6c = c->die == SS_DIE_INFINITY6C;
        bool iford = c->die == SS_DIE_IFORD || i6c;

        if (i6c) {
            /* the Wave5 encoder: "vpu-bit" at 0x1F34D000, INT_IRQ_MHE_1 */
            dev = qdev_new("sstar-wave5");
            /* the 0x40000000 mi_sys configures, less 1 MiB (SetDevConfig) */
            qdev_prop_set_uint32(dev, "mem-base", 0x3FF00000);
            qdev_prop_set_uint32(dev, "fw-version", 0x23121119);
            sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
            sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, 0x1F34D000);
            sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                               ss_spi(gic, intc, SS_SPI_IFORD_VENC));
        } else {
            dev = qdev_new("sstar-venc");
            qdev_prop_set_bit(dev, "iford", iford);
            qdev_prop_set_bit(dev, "ifado", c->die == SS_DIE_IFADO);
            sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
            sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, 0x1F34C800);
            sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                               ss_spi(gic, intc, iford ? SS_SPI_IFORD_VENC
                                                       : SS_SPI_VENC));
        }

        if (c->die != SS_DIE_IFADO) {
            /* the ISP0 top, bank 0x1302: its interrupts and the frame clock */
            dev = qdev_new("sstar-isp");
            isp0 = dev;
            /*
             * infinity6c: HalIspIsr's frame done is group 0 bit 10, armed by
             * bit 9; without it FrameDoneProc never runs, the statistics stay in
             * one buffer and /dev/isp_fe never wakes the vendor's 3A.
             */
            if (i6c) {
                qdev_prop_set_uint32(dev, "events0",
                                     (1u << 12) | (1u << 10) | (1u << 9));
                qdev_prop_set_bit(dev, "cmdq-lines", true);
            }
            sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
            if (i6c) {
                sysbus_mmio_map(SYS_BUS_DEVICE(dev), 2,
                                SSTAR_RIU_ADDR(0x1303, 0x50));
                sysbus_mmio_map(SYS_BUS_DEVICE(dev), 3,
                                SSTAR_RIU_ADDR(0x1304, 0x60));
                sysbus_mmio_map(SYS_BUS_DEVICE(dev), 4,
                                SSTAR_RIU_ADDR(0x1210, 0x20));
                sysbus_mmio_map(SYS_BUS_DEVICE(dev), 5,
                                SSTAR_RIU_ADDR(0x1211, 0x40));
                sysbus_connect_irq(SYS_BUS_DEVICE(dev), 1,
                                   ss_spi(gic, intc, SS_SPI_I6C_SCL));
            }
            sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, SSTAR_RIU_ADDR(0x1302, 0));
            sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                               ss_spi(gic, intc, SS_SPI_ISP));

            /* VIF channels 0-3, bank 0x1308: their frame interrupts */
            dev = qdev_new("sstar-vif");
            sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
            sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, SSTAR_RIU_ADDR(0x1308, 0));
            sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                               ss_spi(gic, intc, SS_SPI_VIF));
        }

        /* the image engine: banks 0x1520/0x1521, 0x1190/0x1191 on infinity6c */
        if (c->die == SS_DIE_IFADO || i6c) {
            hwaddr ive = i6c ? 0x1F232000 : 0x1F2A4000;

            dev = qdev_new("sstar-ive");
            sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
            sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, ive);
            sysbus_mmio_map(SYS_BUS_DEVICE(dev), 1, ive + 0x200);
            sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                               ss_spi(gic, intc, i6c ? SS_SPI_I6C_IVE
                                                     : SS_SPI_IVE));
        }

        /* the JPEG encoder, bank 0x1237 (the DTS "sstar,cedric-jpe") */
        dev = qdev_new("sstar-jpe");
        qdev_prop_set_bit(dev, "ifado", c->die == SS_DIE_IFADO || i6c);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0,
                        SSTAR_RIU_ADDR(i6c ? 0x1232 : 0x1237, 0));
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ss_spi(gic, intc, SS_SPI_JPE));

        /* the audio DMAs, BACH bank 0x1502: the microphone's capture */
        dev = qdev_new("sstar-bach");
        if (i6c) {
            qdev_prop_set_uint32(dev, "unit-shift", 4);
            qdev_prop_set_uint32(dev, "channels", 2);
            qdev_prop_set_uint32(dev, "rate", 64000);
        }
        if (c->die == SS_DIE_IFADO) {
            qdev_prop_set_bit(dev, "rate-sel", true);
            qdev_prop_set_bit(dev, "playback", true);
            if (machine->audiodev) {
                qdev_prop_set_string(dev, "audiodev", machine->audiodev);
            }
        }
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, SSTAR_RIU_ADDR(0x1502, 0));
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ss_spi(gic, intc, SS_SPI_AUDIO));

        /* the four CMDQ engines (sstar_mi.ko g_halRegCmdCtlBase) */
        dev = qdev_new("sstar-cmdq");
        if (i6c) {
            qdev_prop_set_uint32(dev, "idle-bits", 1u << 11);
        }
        /* HalCmdqSetIsrMsk, Hal_cmdq_SetIsrMsk: the mask is reg 0x47 */
        qdev_prop_set_bit(dev, "mask-hi", true);
        /* _MHal_cmdq_SetBufInfo: the end is the ring's last 16 bytes */
        qdev_prop_set_bit(dev, "end-inclusive", true);
        qdev_prop_set_bit(dev, "trig-mux", c->die == SS_DIE_IFADO || i6c);
        qdev_prop_set_bit(dev, "mux-i6c", i6c);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        {
            /* g_halRegCmdCtlBase; Iford has eight, infinity6c twelve */
            static const uint32_t bank[12] = {
                0x1120, 0x1123, 0x1124, 0x1125, 0x1126, 0x1127, 0x1128, 0x1129,
                0x1360, 0x1361, 0x1362, 0x1363,
            };

            for (n = 0; n < (i6c ? 12 : iford ? 8 : 4); n++) {
                sysbus_mmio_map(SYS_BUS_DEVICE(dev), n,
                                SSTAR_RIU_ADDR(bank[n], 0));
            }
        }
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ss_spi(gic, intc, SS_SPI_CMDQ));
    }

    /*
     * infinity6e and infinity6b0 share Ifado's ISP top (bank 0x1302), CMDQ
     * banks and interrupt numbers; VIF has its own layout (bank 0x1304).
     * infinity6 follows 6b0, its VIF at bank 0x1319 and an MFE for encoder.
     */
    if (c->die == SS_DIE_INFINITY6E || c->die == SS_DIE_INFINITY6B0 ||
        c->die == SS_DIE_INFINITY6 || c->die == SS_DIE_MERCURY6) {
        dev = qdev_new("sstar-isp");
        isp0 = dev;
        qdev_prop_set_bit(dev, "gated", true);
        qdev_prop_set_uint32(dev, "groups", 5);
        qdev_prop_set_uint32(dev, "fps", 30);
        /*
         * infinity6b0: group 0 bit 1 is the frame mi_vpe counts, and it
         * drops a realtime channel's first ten against that count
         * (HalIspCheckIrqMapTable, _MI_VPE_IspIsr).
         */
        if (c->die == SS_DIE_INFINITY6B0) {
            qdev_prop_set_uint32(dev, "events0", (1u << 12) | (1u << 1));
        }
        /* infinity6: DrvIspISR, bit 14 frame start, bit 15 process done */
        /* mercury6: HalIspIsr groups 5, 6 bits 1/4/7/10: sensor frame done */
        if (c->die == SS_DIE_MERCURY6) {
            qdev_prop_set_uint32(dev, "groups", 6);
            qdev_prop_set_uint32(dev, "events4", 0x9 | 0x492);
            qdev_prop_set_uint32(dev, "events5", 0x492);
            qdev_prop_set_uint32(dev, "end-events0", 1u << 10);
        }
        if (c->die == SS_DIE_INFINITY6) {
            qdev_prop_set_bit(dev, "i6-layout", true);
            qdev_prop_set_uint32(dev, "events0", (1u << 14) | (1u << 15));
            qdev_prop_set_uint32(dev, "events1", 0);
            qdev_prop_set_uint32(dev, "events4", 0);
        }
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, SSTAR_RIU_ADDR(0x1302, 0));
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ss_spi(gic, intc, SS_SPI_ISP));

        if (c->die == SS_DIE_MERCURY6) {
            DeviceState *irq_or = qdev_new(TYPE_OR_IRQ);
            DeviceState *frame_or = qdev_new(TYPE_OR_IRQ);

            qdev_prop_set_uint16(irq_or, "num-lines", 4);
            qdev_realize_and_unref(irq_or, NULL, &error_fatal);
            qdev_connect_gpio_out(irq_or, 0, ss_spi(gic, intc, SS_SPI_VIF));
            qdev_prop_set_uint16(frame_or, "num-lines", 4);
            qdev_realize_and_unref(frame_or, NULL, &error_fatal);
            for (n = 0; n < 4; n++) {
                dev = qdev_new("sstar-vif");
                qdev_prop_set_uint32(dev, "fps", 30);
                qdev_prop_set_bit(dev, "sync", true);
                /* DrvVif_ITU_TDM_ISR: bit 0 frame start, bit 1 frame end */
                qdev_prop_set_uint32(dev, "events", 0x1111);
                qdev_prop_set_uint32(dev, "end-events", 0x2222);
                sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
                sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0,
                                SSTAR_RIU_ADDR(0x1304 + n, 0));
                sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                                   qdev_get_gpio_in(irq_or, n));
                qdev_connect_gpio_out_named(dev, "frame", 0,
                                            qdev_get_gpio_in(frame_or, n));
            }
            vif = frame_or;
        } else {
            DeviceState *irq_or = qdev_new(TYPE_OR_IRQ);
            const int channels = c->die == SS_DIE_INFINITY6E ? 2 : 1;

            qdev_prop_set_uint16(irq_or, "num-lines", channels);
            qdev_realize_and_unref(irq_or, NULL, &error_fatal);
            qdev_connect_gpio_out(irq_or, 0, ss_spi(gic, intc, SS_SPI_VIF));
            /* the driver's physical channels 0 and 1; 1 is a second sensor's */
            for (n = 0; n < channels; n++) {
                dev = qdev_new("sstar-vif");
                qdev_prop_set_bit(dev, "i6e", true);
                qdev_prop_set_uint32(dev, "fps", 30);
                qdev_prop_set_bit(dev, "sync", sensor2 != NULL);
                if (c->die == SS_DIE_INFINITY6E) {
                    object_property_set_link(OBJECT(dev), "riu", OBJECT(riu),
                                             &error_fatal);
                    qdev_prop_set_uint32(dev, "channel", n);
                    qdev_prop_set_bit(dev, "mask-latch", true);
                    /* gc2053_MIPI_master.ko pCus_SetFPS: VTS = 33750 / fps */
                    if (sensor2 && !strcmp(n ? sensor2 : sensor1, "gc2053")) {
                        qdev_prop_set_uint32(dev, "line-hz", 33750);
                    }
                    i6e_vif[n] = dev;
                }
                /* DrvVif_ISR: bit 0 frame start; frame end bit 5, i6 bit 1 */
                qdev_prop_set_uint32(dev, "events",
                                     c->die == SS_DIE_INFINITY6 ? 0x03 : 0x21);
                sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
                sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0,
                                SSTAR_RIU_ADDR(c->die == SS_DIE_INFINITY6 ?
                                               0x1319 : 0x1304, n * 0x40));
                sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                                   qdev_get_gpio_in(irq_or, n));
                qdev_connect_gpio_out_named(dev, "stored", 0,
                    qdev_get_gpio_in_named(isp0, "stored", n));
                qdev_connect_gpio_out_named(dev, "store", 0,
                    qdev_get_gpio_in_named(isp0, "storing", n));
            }
        }

        dev = qdev_new("sstar-cmdq");
        /*
         * infinity6 and Mercury6: HAL_CMDQ_Read_Idle_Done, bit 11; bit 12
         * is an error, which _HalUtilityReadCmdqStatus waits 1.1 s out
         */
        if (c->die == SS_DIE_INFINITY6 || c->die == SS_DIE_MERCURY6) {
            qdev_prop_set_uint32(dev, "idle-bits", 1u << 11);
        }
        qdev_prop_set_bit(dev, "end-inclusive", c->die != SS_DIE_INFINITY6);
        if (c->die == SS_DIE_MERCURY6) {
            qdev_prop_set_uint32(dev, "irq-split", 4);
            /* JPE_TRIG, WDMA_0_DONE of mhal.ko's gstCmd0TrigEvt */
            qdev_prop_set_uint32(dev, "wait-events", 0x0420);
        } else if (c->die == SS_DIE_INFINITY6E ||
                   c->die == SS_DIE_INFINITY6B0) {
            /* the scaler's frame done, between two jobs of mi_vpe */
            qdev_prop_set_uint32(dev, "wait-events", 0x0004);
            /* and from memory: the ISP's (sstar-isp), the scaler's */
            if (sensor2) {
                qdev_prop_set_uint32(dev, "wait-events", 0x000D);
            }
        }
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        {
            static const uint32_t bank[8] = {
                0x1120, 0x1123, 0x1124, 0x1125, 0x1126, 0x1127, 0x1128, 0x1129,
            };

            for (n = 0; n < (c->die == SS_DIE_MERCURY6 ? 8 : 4); n++) {
                sysbus_mmio_map(SYS_BUS_DEVICE(dev), n,
                                SSTAR_RIU_ADDR(bank[n], 0));
            }
        }
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ss_spi(gic, intc, SS_SPI_CMDQ));
        if (c->die == SS_DIE_MERCURY6) {
            sysbus_connect_irq(SYS_BUS_DEVICE(dev), 1,
                               ss_spi(gic, intc, SS_SPI_M6_CMDQ1));
        }

        /* the audio DMAs, BACH bank 0x1502: the microphone's capture */
        dev = qdev_new("sstar-bach");
        /* mi_ai reads the ring as two interleaved channels */
        qdev_prop_set_uint32(dev, "channels", 2);
        qdev_prop_set_uint32(dev, "rate", 64000);
        /*
         * mi_ao's reader, DMA 1: run against an ssc337's driver. Not on
         * infinity6e, whose AO has not been: the registers stay storage.
         */
        if (c->die == SS_DIE_INFINITY6 || c->die == SS_DIE_INFINITY6B0) {
            qdev_prop_set_bit(dev, "playback", true);
            if (machine->audiodev) {
                qdev_prop_set_string(dev, "audiodev", machine->audiodev);
            }
        }
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, SSTAR_RIU_ADDR(0x1502, 0));
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ss_spi(gic, intc, SS_SPI_AUDIO));

        /* JPE, jpe2's register family at the DTS's "sstar,cedric-jpe" */
        dev = qdev_new("sstar-i3-jpe");
        qdev_prop_set_uint64(dev, "dram-size", machine->ram_size);
        qdev_prop_set_bit(dev, "i6-irq", true);
        qdev_prop_set_bit(dev, "mask-1c", c->die == SS_DIE_INFINITY6);
        qdev_prop_set_bit(dev, "mask-both", c->die == SS_DIE_INFINITY6B0);
        if (c->die == SS_DIE_MERCURY6) {
            qdev_prop_set_uint32(dev, "cmdq-event", 0x0020);
        }
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0,
                        c->die == SS_DIE_INFINITY6 ? 0x1F264000 : 0x1F2C4000);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ss_spi(gic, intc, SS_SPI_I3_JPE));

        if (c->die == SS_DIE_INFINITY6) {
            /* H.265: the DTS's "mhe-0" to "mhe-2" */
            dev = qdev_new("sstar-mhe");
            qdev_prop_set_uint64(dev, "dram-size", machine->ram_size);
            object_property_set_link(OBJECT(dev), "riu", OBJECT(riu),
                                     &error_fatal);
            sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
            sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, 0x1F264800);
            sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                               ss_spi(gic, intc, SS_SPI_VENC));
            /* H.264: the DTS's "mfe-0" and "mfe-1" */
            dev = qdev_new("sstar-mfe");
            qdev_prop_set_uint64(dev, "dram-size", machine->ram_size);
            object_property_set_link(OBJECT(dev), "riu", OBJECT(riu),
                                     &error_fatal);
            sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
            sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, 0x1F264E00);
            sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                               ss_spi(gic, intc, SS_SPI_I3_MFE));
        } else {
            /* the Wave5 encoder (DTS "sstar,venc", INT_IRQ_MHE) */
            dev = qdev_new("sstar-wave5");
            qdev_prop_set_bit(dev, "venc3", c->die == SS_DIE_MERCURY6);
            qdev_prop_set_bit(dev, "async", c->die == SS_DIE_INFINITY6E ||
                                            c->die == SS_DIE_INFINITY6B0 ||
                                            c->die == SS_DIE_MERCURY6);
            sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
            sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, 0x1F345200);
            sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                               ss_spi(gic, intc, SS_SPI_VENC));
        }
    }

    /*
     * MIIC0-2 (Ifado DTS i2c@1f223000, @1f223200, @1f222e00); infinity3
     * has the first two, at the same addresses and SPIs.
     */
    if (c->miic) {
        static const hwaddr base[3] = { 0x1F223000, 0x1F223200, 0x1F222E00 };
        static const int spi[3] = {
            SS_SPI_MIIC0, SS_SPI_MIIC1, SS_SPI_MIIC2,
        };
        static const hwaddr iford_base[3] = {
            0x1F222800, 0x1F222A00, 0x1F007C00,
        };
        /* i2c0 and i2c1 share INT_IRQ_MIIC; the OR gate below is theirs */
        static const int iford_spi[3] = {
            SS_SPI_MIIC0, SS_SPI_MIIC0, SS_SPI_IFORD_PM_MIIC,
        };
        static const hwaddr i6c_base[3] = {
            0x1F222800, 0x1F222A00, 0x1F222C00,
        };
        static const hwaddr i6e_base[3] = {
            0x1F223000, 0x1F223200, 0x1F223400,
        };
        static const int i6e_spi[3] = {
            SS_SPI_MIIC0, SS_SPI_MIIC1, SS_SPI_I6E_MIIC2,
        };
        /* i2c1 and i2c2 share INT_IRQ_MIIC, i2c0 has its own */
        static const int ifl_spi[3] = {
            SS_SPI_IFL_MIIC0, SS_SPI_MIIC0, SS_SPI_MIIC0,
        };
        qemu_irq iford_miic = NULL;
        DeviceState *or_gate = NULL;
        bool iford = c->die == SS_DIE_IFORD;
        bool ifl = c->die == SS_DIE_IFLIEGEN;
        bool shared = (ss_gicv3(c) && c->die != SS_DIE_MERCURY6) ||
                      ifl;                      /* the OR gate */
        const char *sensor = sensor1;
        bool stitched;
        I2CBus *bus[3];

        assert(c->miic <= 3 && c->miic_sensor_bus < c->miic);
        for (n = 0; n < c->miic; n++) {
            dev = qdev_new("sstar-i2c");
            sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
            sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0,
                            iford ? iford_base[n] :
                            c->die == SS_DIE_INFINITY6C || ifl ? i6c_base[n] :
                            c->die == SS_DIE_INFINITY6E ||
                            c->die == SS_DIE_MERCURY6 ? i6e_base[n] :
                            base[n]);
            if (shared && (ifl ? n > 0 :
                           n < 2 || c->die == SS_DIE_INFINITY6C)) {
                if (!iford_miic) {
                    DeviceState *or = qdev_new(TYPE_OR_IRQ);

                    or_gate = or;
                    qdev_prop_set_uint16(or, "num-lines", 3);
                    qdev_realize_and_unref(or, NULL, &error_fatal);
                    qdev_connect_gpio_out(or, 0, ss_spi(gic, intc,
                                                        ifl ? ifl_spi[n] :
                                                        iford_spi[n]));
                    iford_miic = qdev_get_gpio_in(or, 0);
                }
                sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                                   qdev_get_gpio_in(or_gate, n));
            } else {
                sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                                   ss_spi(gic, intc,
                                          iford ? iford_spi[n] :
                                          ifl ? ifl_spi[n] :
                                          c->die == SS_DIE_INFINITY6E ||
                                          c->die == SS_DIE_MERCURY6 ?
                                          i6e_spi[n] : spi[n]));
            }
            bus[n] = I2C_BUS(qdev_get_child_bus(dev, "i2c"));
        }
        /*
         * A board's battery RTC, on the first bus: the Raysharp app reads
         * a DS1307-family part at 0xD0 (8-bit), which the SoC has no twin of.
         */
        if (sms->rtc && strcmp(sms->rtc, "none")) {
            if (strcmp(sms->rtc, "ds1338")) {
                error_report("sigmastar: unknown rtc '%s' (none, ds1338)",
                             sms->rtc);
                exit(1);
            }
            i2c_slave_create_simple(bus[0], "ds1338", 0x68);
        }

        dev = image_sensor_create(bus[c->miic_sensor_bus], sensor);
        /* two sensors are the D80's board; any other has the one */
        stitched = c->miic_sensor2_bus &&
                   !g_strcmp0(sensor, c->default_sensor);
        if (dev && stitched) {
            image_sensor_create(bus[c->miic_sensor2_bus], sensor);
        }
        if (dev && sensor2) {
            /* sensor pad 2, on the first bus (an Anjoy MC-040-4G) */
            object_property_set_link(OBJECT(i6e_vif[0]), "sensor",
                                     OBJECT(dev), &error_fatal);
            object_property_set_link(OBJECT(i6e_vif[1]), "sensor",
                OBJECT(image_sensor_create(bus[0], sensor2)),
                &error_fatal);
        }
        /*
         * infinity6c's ISP takes its window from the sensor: the IMX335
         * gives the one its mode registers set
         */
        if (dev && c->die == SS_DIE_INFINITY6C &&
            object_property_find(OBJECT(dev), "window")) {
            object_property_set_bool(OBJECT(dev), "window", true,
                                     &error_fatal);
        }
        if (c->die == SS_DIE_IFADO || ifl) {
            DeviceState *pipe = qdev_new("sstar-iford-isp");
            DeviceState *isp = qdev_new("sstar-ifado-isp");

            qdev_prop_set_bit(isp, "ifliegen", ifl);
            qdev_prop_set_bit(pipe, "sensor-window", true);
            qdev_prop_set_bit(pipe, "ae-grid-32", true);
            qdev_prop_set_bit(pipe, "histo-grid", true);
            if (dev) {
                object_property_set_link(OBJECT(pipe), "sensor", OBJECT(dev),
                                         &error_fatal);
                object_property_set_link(OBJECT(isp), "sensor", OBJECT(dev),
                                         &error_fatal);
            }
            object_property_set_link(OBJECT(pipe), "riu", OBJECT(riu),
                                     &error_fatal);
            object_property_add_child(OBJECT(machine), "isp", OBJECT(pipe));
            sysbus_realize_and_unref(SYS_BUS_DEVICE(pipe), &error_fatal);
            object_property_set_link(OBJECT(isp), "pipe", OBJECT(pipe),
                                     &error_fatal);
            object_property_set_link(OBJECT(isp), "riu", OBJECT(riu),
                                     &error_fatal);
            sysbus_realize_and_unref(SYS_BUS_DEVICE(isp), &error_fatal);
            sysbus_mmio_map(SYS_BUS_DEVICE(isp), 0, SSTAR_RIU_ADDR(0x1302, 0));
            sysbus_mmio_map(SYS_BUS_DEVICE(isp), 1, SSTAR_RIU_ADDR(0x1308, 0));
            if (ifl) {
                sysbus_mmio_map(SYS_BUS_DEVICE(isp), 9,
                                SSTAR_RIU_ADDR(0x1210, 0));
            } else {
                sysbus_mmio_map(SYS_BUS_DEVICE(isp), 2,
                                SSTAR_RIU_ADDR(0x1218, 0));
            }
            sysbus_mmio_map(SYS_BUS_DEVICE(isp), 3, SSTAR_RIU_ADDR(0x1358, 0));
            sysbus_mmio_map(SYS_BUS_DEVICE(isp), 4, SSTAR_RIU_ADDR(0x130C, 0));
            sysbus_mmio_map(SYS_BUS_DEVICE(isp), 5, SSTAR_RIU_ADDR(0x1368, 0));
            sysbus_mmio_map(SYS_BUS_DEVICE(isp), 6, SSTAR_RIU_ADDR(0x130D, 0));
            sysbus_mmio_map(SYS_BUS_DEVICE(isp), 7, SSTAR_RIU_ADDR(0x153B, 0));
            sysbus_mmio_map(SYS_BUS_DEVICE(isp), 8, SSTAR_RIU_ADDR(0x153E, 0));
            sysbus_connect_irq(SYS_BUS_DEVICE(isp), 0,
                               ss_spi(gic, intc, SS_SPI_ISP));
            sysbus_connect_irq(SYS_BUS_DEVICE(isp), 1,
                               ss_spi(gic, intc, SS_SPI_VIF));
            sysbus_connect_irq(SYS_BUS_DEVICE(isp), 2,
                               ss_spi(gic, intc, SS_SPI_SC_TOP));
            sysbus_connect_irq(SYS_BUS_DEVICE(isp), 3,
                               ss_spi(gic, intc, ifl ? SS_SPI_IFORD_ISP_DMA :
                                                       SS_SPI_IFADO_ISP_DMA));
            sysbus_connect_irq(SYS_BUS_DEVICE(isp), 4,
                               ss_spi(gic, intc, SS_SPI_IFADO_CSI));
        }
        if (dev && (iford || c->die == SS_DIE_INFINITY6C)) {
            DeviceState *scl = qdev_new("sstar-iford-scl");
            DeviceState *pipe = qdev_new("sstar-iford-isp");

            qdev_prop_set_bit(pipe, "sensor-window",
                              c->die == SS_DIE_INFINITY6C);
            qdev_prop_set_bit(pipe, "ae-grid-32",
                              c->die == SS_DIE_INFINITY6C);
            qdev_prop_set_bit(pipe, "ispscl",
                              c->die == SS_DIE_INFINITY6C);
            object_property_set_link(OBJECT(pipe), "sensor", OBJECT(dev),
                                     &error_fatal);
            object_property_set_link(OBJECT(pipe), "riu", OBJECT(riu),
                                     &error_fatal);
            object_property_add_child(OBJECT(machine), "isp", OBJECT(pipe));
            sysbus_realize_and_unref(SYS_BUS_DEVICE(pipe), &error_fatal);
            sysbus_mmio_map(SYS_BUS_DEVICE(pipe), 0,
                            SSTAR_RIU_ADDR(0x1358, 0));
            sysbus_mmio_map(SYS_BUS_DEVICE(pipe), 1,
                            SSTAR_RIU_ADDR(0x130C, 0));
            sysbus_connect_irq(SYS_BUS_DEVICE(pipe), 0,
                               ss_spi(gic, intc, SS_SPI_IFORD_ISP_DMA));
            qdev_connect_gpio_out_named(isp0, "frame", 0,
                                        qdev_get_gpio_in(pipe, 0));
            object_property_set_link(OBJECT(scl), "isp", OBJECT(pipe),
                                     &error_fatal);
            qdev_prop_set_bit(scl, "ring", c->die == SS_DIE_INFINITY6C);
            /* MI_RGN's planes: the scaler's and the encoder's */
            for (n = 0; c->die == SS_DIE_INFINITY6C && n < 2; n++) {
                DeviceState *gop = qdev_new("sstar-gop");

                qdev_prop_set_bit(gop, "i6c", true);
                qdev_prop_set_uint32(gop, "index", n);
                object_property_set_link(OBJECT(gop), "riu", OBJECT(riu),
                                         &error_fatal);
                sysbus_realize_and_unref(SYS_BUS_DEVICE(gop), &error_fatal);
                sysbus_mmio_map(SYS_BUS_DEVICE(gop), 0,
                                SSTAR_RIU_ADDR(n ? 0x1687 : 0x1281, 0));
            }
            sysbus_realize_and_unref(SYS_BUS_DEVICE(scl), &error_fatal);
            sysbus_mmio_map(SYS_BUS_DEVICE(scl), 0,
                            SSTAR_RIU_ADDR(0x1253, 0));
        }
        /*
         * infinity6e: Iford's pipe draws the picture (no VIF DMA banks here)
         * and the scaler output takes it on the ISP's clock.
         */
        if (dev && (c->die == SS_DIE_INFINITY6E ||
                    c->die == SS_DIE_INFINITY6B0 ||
                    c->die == SS_DIE_INFINITY6 ||
                    c->die == SS_DIE_MERCURY6)) {
            DeviceState *scl = qdev_new("sstar-i6e-scl");
            DeviceState *pipe = qdev_new("sstar-iford-isp");
            DeviceState *m6 = NULL;

            qdev_prop_set_bit(pipe, "sensor-window", true);
            qdev_prop_set_bit(pipe, "ae-grid-32", true);
            qdev_prop_set_bit(pipe, "ispscl", c->die == SS_DIE_MERCURY6);
            qdev_prop_set_bit(pipe, "m6-di", c->die == SS_DIE_MERCURY6);
            /* mercury6: two sensors (VIF devs 0 and 8), LDC stitches them */
            if (stitched || sensor2) {
                qdev_prop_set_uint32(pipe, "views", 2);
                qdev_prop_set_uint32(pipe, "overlap", 152);
            }
            object_property_set_link(OBJECT(pipe), "sensor", OBJECT(dev),
                                     &error_fatal);
            object_property_set_link(OBJECT(pipe), "riu", OBJECT(riu),
                                     &error_fatal);
            object_property_add_child(OBJECT(machine), "isp", OBJECT(pipe));
            sysbus_realize_and_unref(SYS_BUS_DEVICE(pipe), &error_fatal);
            if (c->die == SS_DIE_MERCURY6) {
                sysbus_mmio_map(SYS_BUS_DEVICE(pipe), 1,
                                SSTAR_RIU_ADDR(0x1342, 0));
                sysbus_connect_irq(SYS_BUS_DEVICE(pipe), 0,
                                   ss_spi(gic, intc, SS_SPI_M6_ISPSCL));
                qdev_connect_gpio_out(vif, 0,
                    qdev_get_gpio_in_named(pipe, "vif-frame", 0));

                /* LDC (DTS "sstar,ldc") and the scaler's write DMAs */
                m6 = qdev_new("sstar-m6-ldc");
                object_property_set_link(OBJECT(m6), "isp", OBJECT(pipe),
                                         &error_fatal);
                sysbus_realize_and_unref(SYS_BUS_DEVICE(m6), &error_fatal);
                sysbus_mmio_map(SYS_BUS_DEVICE(m6), 0,
                                SSTAR_RIU_ADDR(0x12F0, 0));
                m6 = qdev_new("sstar-m6-scl");
                object_property_set_link(OBJECT(m6), "riu", OBJECT(riu),
                                         &error_fatal);
                sysbus_realize_and_unref(SYS_BUS_DEVICE(m6), &error_fatal);
                sysbus_mmio_map(SYS_BUS_DEVICE(m6), 0,
                                SSTAR_RIU_ADDR(0x1223, 0));
            }
            object_property_set_link(OBJECT(scl), "isp", OBJECT(pipe),
                                     &error_fatal);
            object_property_set_link(OBJECT(scl), "riu", OBJECT(riu),
                                     &error_fatal);
            qdev_prop_set_bit(scl, "m6", c->die == SS_DIE_MERCURY6);
            qdev_prop_set_bit(scl, "ports", c->die == SS_DIE_INFINITY6E ||
                                            c->die == SS_DIE_INFINITY6B0);
            qdev_prop_set_bit(scl, "short-ring", c->die == SS_DIE_INFINITY6B0);
            sysbus_realize_and_unref(SYS_BUS_DEVICE(scl), &error_fatal);
            sysbus_mmio_map(SYS_BUS_DEVICE(scl), 0,
                            SSTAR_RIU_ADDR(c->die == SS_DIE_MERCURY6 ?
                                           0x1210 : 0x1218, 0));
            sysbus_connect_irq(SYS_BUS_DEVICE(scl), 0,
                               ss_spi(gic, intc, SS_SPI_SC_TOP));
            qdev_connect_gpio_out_named(isp0, "frame", 0,
                                        qdev_get_gpio_in(scl, 0));
            if (sensor2) {
                /* the ISP works from memory: LDC stitches, the scaler reads */
                sysbus_mmio_map(SYS_BUS_DEVICE(isp0), 1,
                                SSTAR_RIU_ADDR(0x130A, 0x10));
                qdev_connect_gpio_out_named(isp0, "fetched", 0,
                                            qdev_get_gpio_in(pipe, 0));
                dev = qdev_new("sstar-m6-ldc");
                object_property_set_link(OBJECT(dev), "isp", OBJECT(pipe),
                                         &error_fatal);
                sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
                sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0,
                                SSTAR_RIU_ADDR(0x143C, 0));
                dev = qdev_new("sstar-i6e-mscl");
                object_property_set_link(OBJECT(dev), "riu", OBJECT(riu),
                                         &error_fatal);
                sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
                sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0,
                                SSTAR_RIU_ADDR(0x1211, 0x5D));
                qdev_connect_gpio_out_named(dev, "done", 0,
                    qdev_get_gpio_in_named(scl, "dma-done", 0));
            }
            if (m6) {
                /* the scaler's second device, fed from memory */
                qdev_connect_gpio_out_named(m6, "done", 0,
                    qdev_get_gpio_in_named(scl, "dma-done", 0));
                sysbus_connect_irq(SYS_BUS_DEVICE(scl), 1,
                                   ss_spi(gic, intc, SS_SPI_M6_SCL_DMA));
            }
        }
        if (c->die == SS_DIE_INFINITY6E || c->die == SS_DIE_INFINITY6B0 ||
            c->die == SS_DIE_IFADO) {
            DeviceState *divp = qdev_new("sstar-i6e-divp");
            /* MI_RGN's planes; infinity6b0's go to one place each */
            static const uint32_t gop_bank[] = {
                0x1231, 0x1234, 0x1237, 0x1220,
            };
            int gops = c->die == SS_DIE_INFINITY6E ? 3 :
                       c->die == SS_DIE_INFINITY6B0 ? 4 : 0;

            for (n = 0; n < gops; n++) {
                dev = qdev_new("sstar-gop");
                qdev_prop_set_bit(dev, "i6e", true);
                qdev_prop_set_bit(dev, "fixed-bind",
                                  c->die == SS_DIE_INFINITY6B0);
                qdev_prop_set_uint32(dev, "index", n);
                object_property_set_link(OBJECT(dev), "riu", OBJECT(riu),
                                         &error_fatal);
                sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
                sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0,
                                SSTAR_RIU_ADDR(gop_bank[n], 0));
            }

            qdev_prop_set_bit(divp, "ifado", c->die == SS_DIE_IFADO);
            qdev_prop_set_bit(divp, "i6b0", c->die == SS_DIE_INFINITY6B0);
            object_property_set_link(OBJECT(divp), "riu", OBJECT(riu),
                                     &error_fatal);
            sysbus_realize_and_unref(SYS_BUS_DEVICE(divp), &error_fatal);
            sysbus_mmio_map(SYS_BUS_DEVICE(divp), 0,
                            SSTAR_RIU_ADDR(0x123B, 0));
            sysbus_connect_irq(SYS_BUS_DEVICE(divp), 0,
                               ss_spi(gic, intc, SS_SPI_I6E_DIVP));
        }
        if (c->die == SS_DIE_INFINITY6E || c->die == SS_DIE_MERCURY6) {
            /* the IPU's RISC-V's mailbox (MDRV_IPU_MappingIO) */
            sysbus_create_simple("sstar-i6e-ipu", 0x18000000,
                                 ss_spi(gic, intc, SS_SPI_I6E_IPU));
        }
        if (c->die == SS_DIE_INFINITY6C) {
            /* Ifado's job registers, mapped whole */
            DeviceState *ipu = qdev_new("sstar-ifado-ipu");

            qdev_prop_set_bit(ipu, "flat", true);
            sysbus_realize_and_unref(SYS_BUS_DEVICE(ipu), &error_fatal);
            sysbus_mmio_map(SYS_BUS_DEVICE(ipu), 0, 0x19000000);
            sysbus_connect_irq(SYS_BUS_DEVICE(ipu), 0,
                               ss_spi(gic, intc, SS_SPI_I6C_IPU));
        }
        /* the infinity3 ISP renders its picture from the sensor's */
        if (dev && i3_isp) {
            object_property_set_link(OBJECT(i3_isp), "sensor", OBJECT(dev),
                                     &error_fatal);
        }
    } else if (sms->sensor && strcmp(sms->sensor, "none")) {
        error_report("sigmastar: this machine has no sensor bus");
        exit(1);
    } else if (sms->rtc && strcmp(sms->rtc, "none")) {
        error_report("sigmastar: this machine has no I2C bus for an rtc");
        exit(1);
    }

    /*
     * EMAC: RIU view, X32 view (vendor DTS emac0); its internal PHY's
     * registers are in the RIU storage at 0x1F006200.
     */
    dev = qdev_new("sstar-emac");
    qemu_configure_nic_device(dev, true, NULL);
    if (ss_iford_gen(c)) {
        qdev_prop_set_uint32(dev, "phy-bank", 0x1518);  /* 0x1F2A3000 */
    } else if (c->phy_bank) {
        qdev_prop_set_uint32(dev, "phy-bank", c->phy_bank);
    }
    object_property_set_link(OBJECT(dev), "riu", OBJECT(riu), &error_fatal);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, 0x1F2A2000);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 1,
                    c->die == SS_DIE_IFORD ? 0x1F304200 : 0x1F343C00);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                       ss_spi(gic, intc, ss_wide_intc(c) ?
                              SS_SPI_IFORD_EMAC : SS_SPI_EMAC));

    /* Mercury6's second EMAC (DTS emac1), with no PHY on its MDIO */
    if (c->die == SS_DIE_MERCURY6) {
        dev = qdev_new("sstar-emac");
        qemu_configure_nic_device(dev, true, NULL);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, 0x1F2A2800);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 1, 0x1F345A00);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ss_spi(gic, intc, SS_SPI_M6_EMAC1));
    }

    /*
     * The bus masters' view of memory (sstar_ahci_sata_bus_address()):
     * MIU bus addresses below 512 MiB are DRAM; above, physical.
     */
    memory_region_init(&sms->miu_root, OBJECT(sms), "sigmastar.miu",
                       UINT64_MAX);
    memory_region_init_alias(&sms->miu_sys, OBJECT(sms), "sigmastar.miu-sys",
                             sysmem, 0, UINT64_MAX);
    memory_region_init_alias(&sms->miu_low, OBJECT(sms), "sigmastar.miu-dram",
                             sysmem, SS_DRAM_BASE, SS_DRAM_WINDOW);
    memory_region_add_subregion_overlap(&sms->miu_root, 0, &sms->miu_sys, 0);
    memory_region_add_subregion_overlap(&sms->miu_root, 0, &sms->miu_low, 1);
    /*
     * The SATA driver puts its PRD high words through the same
     * phys-to-bus subtraction: 0 becomes 0xE0000000.  The 32-bit MIU
     * ignores them; QEMU's AHCI does not, so the bus repeats there.
     */
    memory_region_init_alias(&sms->miu_hi, OBJECT(sms), "sigmastar.miu-hi",
                             &sms->miu_root, 0, 4 * GiB);
    memory_region_add_subregion(&sms->miu_root, 0xE0000000ULL << 32,
                                &sms->miu_hi);
    address_space_init(&sms->miu_as, &sms->miu_root, "sigmastar.miu");

    /*
     * The NVR die's SATA, display, video decoder and GE.  An IPC die has
     * other blocks at those addresses (Ifado's video encoder is at
     * 0x1F34D000, inside the VPU's window), so it gets none of them.
     */
    if (!c->ipc) {
        /*
         * SATA: a one-port AHCI at 0x1F345000 (HBA, port 0 at +0x100), its
         * PHY and misc banks (0x1525-0x1527) RIU storage.  The vendor driver
         * hands it MIU bus addresses.  The disk is -drive if=ide,index=0.
         */
        dev = qdev_new(TYPE_SYSBUS_AHCI);
        qdev_prop_set_uint32(dev, "num-ports", 1);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        SYSBUS_AHCI(dev)->ahci.as = &sms->miu_as;
        memory_region_init_alias(&sms->sata_win, OBJECT(sms), "sigmastar.sata",
                                 sysbus_mmio_get_region(SYS_BUS_DEVICE(dev), 0),
                                 0, 0x200);
        memory_region_add_subregion(sysmem, SSTAR_RIU_ADDR(0x1A28, 0),
                                    &sms->sata_win);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ss_spi(gic, intc, SS_SPI_SATA));
        {
            DriveInfo *hd[1] = { drive_get(IF_IDE, 0, 0) };

            ahci_ide_create_devs(&SYSBUS_AHCI(dev)->ahci, hd);
        }

        /*
         * The display: GOP 1 (banks 0x1234/0x1235, the plane fbdev uses), GOP
         * 0 (0x1231/0x1232, its hardware cursor), the
         * display top (frame timing, vsync) and the MOP video plane, scanned
         * out to a graphic console.
         */
        dev = qdev_new("mstar-disp");
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, SSTAR_RIU_ADDR(0x1234, 0));
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 1, SSTAR_RIU_ADDR(0x1128, 0));
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 2, SSTAR_RIU_ADDR(0x1405, 0));
        /* GOP 0 (banks 0x1231/0x1232): fbdev's hardware cursor */
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 3, SSTAR_RIU_ADDR(0x1231, 0));
        /* the OP2 timing generator: the output's size */
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 4, SSTAR_RIU_ADDR(0x1129, 0));
        /* DISP_TOP's gamma table */
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 5, SSTAR_RIU_ADDR(0x112b, 0));
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ss_spi(gic, intc, SS_SPI_DISP_TOP));
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 1,
                           ss_spi(gic, intc, SS_SPI_DISP0));

        /*
         * The video decoder, a Chips&Media WAVE5 VPU (mi_vdec: ioremap of
         * 0x1F344000, registers from +0x800).  The vendor driver reaches WAVE5
         * offsets up to the backbone at 0xFE00, through the kernel's static
         * map of the RIU, so the window spans 64 KiB: under every other model,
         * over the RIU's storage.
         */
        dev = qdev_new("sstar-vpu");
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dev), 0, 0x1F344800, -1);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ss_spi(gic, intc, SS_SPI_VPU));

        /* GE 2D engine: MI_GFX composites the GUI through it */
        dev = qdev_new("mstar-ge");
        qdev_prop_set_uint32(dev, "dram-base", SS_DRAM_BASE);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, SSTAR_RIU_ADDR(0x1409, 0));
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ss_spi(gic, intc, SS_SPI_GE));
    }

    /*
     * The three EHCI hosts (UHC0-2, DTS Sstar-ehci-1..3), each beside its
     * UTMI PHY and USBC wrapper banks (ehci-mstar-chip.h).  -device
     * usb-tablet / usb-kbd / usb-storage attach as USB 2.0 devices.
     */
    one_uhc = ss_iford_gen(c) || ss_i6(c) || c->die == SS_DIE_IFADO;
    for (n = 0; n < (one_uhc ? 1 : 3); n++) {
        static const uint32_t bank[3] = { 0x1424, 0x1428, 0x1432 };
        static const int spi[3] = { SS_SPI_UHC0, SS_SPI_UHC1, SS_SPI_UHC2 };

        dev = qdev_new("sstar-uhc");
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, SSTAR_RIU_ADDR(bank[n], 0));
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ss_spi(gic, intc, one_uhc ? SS_SPI_IFORD_UHC :
                                                        spi[n]));
    }

    /*
     * The one SD slot of Iford and the infinity6 dies, FCIE at bank 0x1413,
     * CIFD above (DTS sdmmc0), and of SSD20x boards, at 0x1410
     */
    if (c->die == SS_DIE_IFORD || c->sd_bank) {
        ss_sd_host(c->sd_bank ? c->sd_bank : 0x1413,
                   ss_spi(gic, intc, c->sd_bank ? c->sd_spi : SS_SPI_IFORD_SD),
                   0);
    }
    if (c->sd2_bank) {
        ss_sd_host(c->sd2_bank, ss_spi(gic, intc, c->sd2_spi), 1);
    }

    memory_region_init_io(&sms->smpctrl, OBJECT(sms), &ss_smpctrl_ops, sms,
                          "sigmastar.smpctrl", 0x200);
    memory_region_add_subregion(sysmem, SS_SMPCTRL_BASE, &sms->smpctrl);
    qemu_register_reset(ss_smpctrl_reset, sms);

    binfo.ram_size = machine->ram_size;
    binfo.loader_start = SS_DRAM_BASE;
    /*
     * The vendor kernel is entered by U-Boot in the Secure state and
     * does Secure-only setup (ACTLR.SMP, the L2 controls).
     */
    binfo.secure_boot = true;
    binfo.write_secondary_boot = ss_write_secondary_boot;
    binfo.secondary_cpu_reset_hook = ss_reset_secondary;
    arm_load_kernel(sms->cpus[0], machine, &binfo);

    /* without a ROM dump, CPU1's Secure way out of the ROM is ours */
    if (c->die == SS_DIE_IFORD && !machine->firmware) {
        uint32_t stub[ARRAY_SIZE(ss_iford_cpu1_stub)];
        int k;

        for (k = 0; k < ARRAY_SIZE(stub); k++) {
            stub[k] = cpu_to_le32(ss_iford_cpu1_stub[k]);
        }
        rom_add_blob_fixed("sigmastar.cpu1", stub, sizeof(stub),
                           SS_IFORD_CPU1_STUB);
        sms->cpu1_stub = true;
    }
    if (machine->kernel_filename) {
        return;
    }
    if (machine->firmware) {
        /* A real mask ROM dump: it loads the IPL itself, through BDMA. */
        if (load_image_targphys(machine->firmware, SS_BOOTROM_BASE,
                                ss_bootrom_size(c), NULL) < 0) {
            error_report("sigmastar: cannot load ROM %s (this part's is "
                         "%" PRIu64 " KiB)", machine->firmware,
                         ss_bootrom_size(c) / KiB);
            exit(1);
        }
    } else if (nand) {
        gsize ipl_len = 0;

        g_autofree uint8_t *ipl = ss_nand_find_ipl(img, img_len, c->die,
                                                    &ipl_len);

        if (!ipl) {
            error_report("sigmastar: %s has no SNI naming a good IPL block; "
                         "it needs the spares, see "
                         "tools/sstar-nand-image.py", sms->flash_file);
            exit(1);
        }
        if (!ss_boot_rom_setup(ipl, ipl_len, sms->flash_file, 0,
                               ss_gicv3(c), sealed)) {
            exit(1);
        }
    } else if (img && !ss_boot_rom_setup(img, img_len, sms->flash_file,
                                         c->ipl_offset, ss_gicv3(c),
                                         sealed)) {
        exit(1);
    }
}

/* The RTCPWC's alarm ends a power-down: the CPUs start over, DRAM stays. */
static void ss_machine_wakeup(MachineState *machine)
{
    qemu_system_reset(SHUTDOWN_CAUSE_GUEST_RESET);
}

static void ss_machine_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->default_ram_id = "sigmastar.ram";
    mc->wakeup = ss_machine_wakeup;
    mc->ignore_memory_transaction_failures = true;
    mc->default_cpu_type = ARM_CPU_TYPE_NAME("cortex-a7");
    /*
     * 4 KiB target pages, as on virt.  With QEMU's default 1 KiB pages a
     * region starting inside one 1 KiB page and covering the next (the
     * MOP at 0x1F280A00, the EMAC PHY bank at 0x1F006200) is mapped with a
     * misaligned offset that corrupts its TLB entry ("iotlb_to_section:
     * Assertion `section_index < d->map.sections_nb'").  The RIU's blocks
     * are 512-byte aligned; none spans a whole 4 KiB page from inside one.
     */
    mc->minimum_page_bits = 12;
    object_class_property_add_str(oc, "flash-file",
        ss_machine_get_flash_file, ss_machine_set_flash_file);
    object_class_property_set_description(oc, "flash-file",
        "SPI NOR image as dumped from the board (IPL at 0, at 0x4000 on "
        "infinity3); erases and programs are written back to it");
    object_class_property_add(oc, "flash-jedec", "uint32",
        ss_machine_get_flash_jedec, ss_machine_set_flash_jedec, NULL, NULL);
    object_class_property_set_description(oc, "flash-jedec",
        "JEDEC ID the SPI NOR answers with (e.g. 0xEF4018); by default "
        "the board's part, its capacity byte taken from the image size");
    object_class_property_add(oc, "flash-nand-id", "uint32",
        ss_machine_get_nand_id, ss_machine_set_nand_id, NULL, NULL);
    object_class_property_set_description(oc, "flash-nand-id",
        "The READ ID bytes of the SPI NAND, 0xC8F1; the default is the part "
        "the image's SNI names");
    object_class_property_add(oc, "bond", "uint32",
        ss_machine_get_bond, ss_machine_set_bond, NULL, NULL);
    object_class_property_set_description(oc, "bond",
        "The package bond strap, CHIPTOP reg 0x48; on infinity6e [5:4] says "
        "where the flash is: 0 QFN88 (FSP 0x0016), else FSP 0x100D");
    object_class_property_add_str(oc, "rtc",
        ss_machine_get_rtc, ss_machine_set_rtc);
    object_class_property_set_description(oc, "rtc",
        "Battery RTC on the first I2C bus: ds1338 (a DS1307 at 0x68), "
        "or none, the default");
    object_class_property_add_str(oc, "sensor",
        ss_machine_get_sensor, ss_machine_set_sensor);
    object_class_property_set_description(oc, "sensor",
        "Image sensor on the sensor I2C bus, by its catalogue name "
        "(hw/i2c/image-sensor.c; ssc375: sc431hai, the "
        "default; ssc373: sc2337p, the default; msc313e: jxf22, the default; or none)");
    object_class_property_add_str(oc, "sensor2",
        ss_machine_get_sensor2, ss_machine_set_sensor2);
    object_class_property_set_description(oc, "sensor2",
        "infinity6e: a second image sensor, on the first I2C bus (sensor pad "
        "2), by its catalogue name; none is the default");
    object_class_property_add_str(oc, "lens",
        ss_machine_get_lens, ss_machine_set_lens);
    object_class_property_set_description(oc, "lens",
        "infinity3: a zoom / focus lens chip on MSPI0, ms41929, whose DC "
        "output moves the IR-cut filter; none is the default");
    object_class_property_add_str(oc, "daynight",
        ss_machine_get_daynight, ss_machine_set_daynight);
    object_class_property_set_description(oc, "daynight",
        "msc313e: the light the camera sees, day (the default) or night: "
        "PM_IRIN's level and the light sensor on SAR channel 2; "
        "qom-set /machine daynight changes it while running");
    machine_add_audiodev_property(mc);
    object_class_property_add(oc, "uuid", "uint64",
        ss_machine_get_uuid, ss_machine_set_uuid, NULL, NULL);
    object_class_property_set_description(oc, "uuid",
        "The die's unique ID (msys_read_uuid; 48 bits on infinity6e), as read from the "
        "board; vendor licences are bound to it");
}

static const TypeInfo ss_machine_info = {
    .name           = TYPE_SS_MACHINE,
    .parent         = TYPE_MACHINE,
    .abstract       = true,
    .instance_size  = sizeof(SsMachineState),
    .class_init     = ss_machine_class_init,
    .interfaces     = arm_machine_interfaces,
};

static void ss_machine_register_types(void)
{
    type_register_static(&ss_machine_info);
    type_register_static(&ss_i6e_window_info);
}

type_init(ss_machine_register_types)

#define DEFINE_SS_MACHINE(namestr, tag, config)                      \
    static void tag##_init(MachineState *machine)                    \
    {                                                                \
        sigmastar_common_init(machine, &config);                     \
    }                                                                \
    static void tag##_class_init(MachineClass *mc)                   \
    {                                                                \
        mc->desc = config.desc;                                      \
        mc->init = tag##_init;                                       \
        mc->default_ram_size = config.ram_size_default;              \
        mc->max_cpus = config.num_cpus;                              \
        mc->default_cpus = config.num_cpus;                          \
        /* "max" is ARMv8 AArch32: userland built for the A35 needs it */ \
        if (config.die == SS_DIE_INFINITY6C ||                       \
            config.die == SS_DIE_IFORD ||                            \
            config.die == SS_DIE_MERCURY6) {                         \
            mc->default_cpu_type = ARM_CPU_TYPE_NAME("max");         \
        }                                                            \
    }                                                                \
    DEFINE_MACHINE_EXTENDED(namestr, SS_MACHINE, SsMachineState,     \
                            tag##_class_init, false,                  \
                            arm_machine_interfaces)

DEFINE_SS_MACHINE("ssr621q", ssr621q, ssr621q_soc)
DEFINE_SS_MACHINE("ssc375", ssc375, ssc375_soc)
DEFINE_SS_MACHINE("ssc373", ssc373, ssc373_soc)
DEFINE_SS_MACHINE("ssc359g", ssc359g, ssc359g_soc)
DEFINE_SS_MACHINE("ssd202d", ssd202d, ssd202d_soc)
DEFINE_SS_MACHINE("ssd201", ssd201, ssd201_soc)
DEFINE_SS_MACHINE("msc313e", msc313e, msc313e_soc)
DEFINE_SS_MACHINE("msc316dc", msc316dc, msc316dc_soc)
DEFINE_SS_MACHINE("msc316dm", msc316dm, msc316dm_soc)
DEFINE_SS_MACHINE("ssc029", ssc029, iford_soc)
DEFINE_SS_MACHINE("ssc029a", ssc029a, ssc029a_soc)
DEFINE_SS_MACHINE("ssc029b", ssc029b, ssc029b_soc)
DEFINE_SS_MACHINE("ssc034a", ssc034a, ssc034a_soc)
DEFINE_SS_MACHINE("ssc034b", ssc034b, ssc034b_soc)
DEFINE_SS_MACHINE("ssc385", ssc385, ssc385_soc)
DEFINE_SS_MACHINE("ssc385d", ssc385d, ssc385d_soc)
DEFINE_SS_MACHINE("ssc325", ssc325, ssc325_soc)
DEFINE_SS_MACHINE("ssc325de", ssc325de, ssc325de_soc)
DEFINE_SS_MACHINE("ssc327de", ssc327de, ssc327de_soc)
DEFINE_SS_MACHINE("ssc333", ssc333, ssc333_soc)
DEFINE_SS_MACHINE("ssc335", ssc335, ssc335_soc)
DEFINE_SS_MACHINE("ssc335de", ssc335de, ssc335de_soc)
DEFINE_SS_MACHINE("ssc337", ssc337, ssc337_soc)
DEFINE_SS_MACHINE("ssc337de", ssc337de, ssc337de_soc)
DEFINE_SS_MACHINE("ssc30kd", ssc30kd, ssc30kd_soc)
DEFINE_SS_MACHINE("ssc30kq", ssc30kq, ssc30kq_soc)
DEFINE_SS_MACHINE("ssc338q", ssc338q, ssc338q_soc)
DEFINE_SS_MACHINE("ssc339g", ssc339g, ssc339g_soc)
DEFINE_SS_MACHINE("ssc377", ssc377, ssc377_soc)
DEFINE_SS_MACHINE("ssc377d", ssc377d, ssc377d_soc)
DEFINE_SS_MACHINE("ssc377de", ssc377de, ssc377de_soc)
DEFINE_SS_MACHINE("ssc377qe", ssc377qe, ssc377qe_soc)
DEFINE_SS_MACHINE("ssc378de", ssc378de, ssc378de_soc)
DEFINE_SS_MACHINE("ssc378qe", ssc378qe, ssc378qe_soc)
