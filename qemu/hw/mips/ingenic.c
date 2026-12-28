/*
 * Ingenic T-series IP-camera SoC machines: T10, T20, T21, T23, T30, T31
 * (XBurst1, Linux 3.10) and T40, T41 (XBurst2, Linux 4.4).
 *
 * One little-endian MIPS32 core (two on XBurst2) with DDR from physical
 * 0 and the peripherals from 0x10000000, nearly at the same addresses
 * and interrupt numbers on every part (arch/mips/xburst/soc-<soc>/include/
 * soc/{base,irq}.h of the OpenIPC 3.10 kernels; the T40/T41 device trees
 * of the 4.4 ones):
 *
 *   0x10000000 CPM: clocks, PLLs, gates          hw/misc/ingenic-cpm.c
 *   0x10001000 INTC (64 sources -> IP2)          hw/intc/ingenic-intc.c
 *   0x10002000 TCU, watchdog, boot loader OST    hw/timer/ingenic-tcu.c
 *   0x10003000 RTC / hibernation                 hw/rtc/ingenic-rtc.c
 *   0x10010000 GPIO                              hw/gpio/ingenic-gpio.c
 *   0x10030000 + n * 0x1000  UART0..            16550, 4-byte stride
 *   0x12000000 system OST (-> IP4), the kernel's clock
 *                                                hw/timer/ingenic-ost.c
 *   0x13010000 DDR PHY and APB, 0x134F0000 DDRC  hw/misc/ingenic-ddr.c
 *   0x13440000 SFC + SPI NOR (m25p80) or SPI NAND hw/ssi/ingenic-sfc.c,
 *                                                hw/block/ingenic-spinand.c
 *   0x13450000 T41's second SFC (IRQ 19)
 *   0x13450000 / 0x13460000 MSC0/1 (SD)          hw/sd/ingenic-msc.c
 *   0x134B0000 Synopsys GMAC                     hw/net/ingenic-gmac.c
 *   0x10050000 + n * 0x1000  I2C0..              hw/i2c/ingenic-i2c.c
 *   0x13500000 DWC2 USB OTG, host                QEMU's dwc2-usb
 *   0x13540000 EFUSE (blank)                     hw/misc/ingenic-efuse.c
 *   0x13200000 AVPU video encoder (T31, T40; T41 hw/misc/ingenic-avpu.c
 *              at 0x13100000), interrupt 62
 *   0x13300000 ISP core, 0x133E0000 VIC, 0x10023000 CSI, 0x10022000 D-PHY
 *              (T31, T23; T21: VIC at 0x13310000, no CSI); the sensor=
 *              image sensor on I2C0               hw/misc/ingenic-isp.c
 *   0x13380000 T10's, T20's and T30's Apical ISP core, 0x13300000 VIC,
 *              0x13320000 their interrupt block, 0x10040000 CSI (and T30's
 *              scaler at 0x130B0000, an ingenic-isp)
 *                                                hw/misc/ingenic-isp-apical.c
 *   0x13080000 IPU, interrupt 6: libimp's OSD    hw/misc/ingenic-ipu.c
 *   0x130B0000 I2D, 45, rotation (T40, T41)     hw/misc/ingenic-i2d.c
 *   0x130D0000 DRAWBOX, 42, OSD boxes (T40, T41) hw/misc/ingenic-drawbox.c
 *
 * XBurst2 moves the interrupt controller and timers next to the cores:
 * a global OST at 0x12000000 (the clock source), a per-core OST at
 * 0x12100000 + 0x100 n (IP4), the CCU at 0x12200000 (core reset and
 * entry, mailboxes on IP3, per-core enables) and a per-core INTC at
 * 0x12300000 + 0x100 n (IP2); hw/intc/ingenic-ccu.c has those.
 * Everything else in 0x10000000-0x13FFFFFF reads as zero.
 *
 * Boot, two ways:
 *
 * -kernel boots a uImage (LZMA, gzip or none) or an ELF the way U-Boot's
 *   bootm does: a0 = argc, a1 = argv (argv[1] the command line), a2 =
 *   envp, from a stub in the boot ROM that also leaves UART1's LCR set --
 *   the kernels' early console picks the first UART whose LCR is not
 *   zero.  The kernels size memory from mem= alone (no DT memory node, no
 *   DDR registers), so a command line without one gets the U-Boot
 *   default for the RAM size, mem= plus the rmem= the ISP driver takes.
 *   -initrd is placed at 16 MiB and passed as rd_start/rd_size.
 *
 * flash-file= boots a camera's SPI NOR image as the mask ROM does: it
 *   checks the SPL header at offset 0 (06 05 04 03 02 55 aa 55 aa, CRC7,
 *   length at 0xC), copies the SPL to 0x80001000 and enters it at
 *   0x80001800 with sp at 0x80008000, which the SPL never sets.  That is
 *   cache-as-RAM on silicon, and here too: the CPU's car-size window
 *   (qemu/patches/0016) keeps KSEG0 0x80000000-0x80007FFF out of DDR
 *   until the SPL jumps on, because the T41 SPL tests all of DDR through
 *   KSEG1 underneath itself.  The SPL brings up clocks and
 *   DDR, loads U-Boot from flash 0x6800 and U-Boot boots the kernel from
 *   flash.  Erases and programs are written back to the file.
 *
 *   An image of SPI NAND size (128/256 MiB of page data, or the pages
 *   with their OOB) is a SPI NAND on the same SFC, and boots the mask
 *   ROM's NAND way: the same header with byte 8 = 00 and the geometry in
 *   bytes 10-11, the SPL from the data of the first pages
 *   (ingenic_nand_boot); the SFC NAND SPL loads U-Boot from 0x6C00.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "qemu/units.h"
#include "qemu/bswap.h"
#include "qemu/cutils.h"
#include "qobject/qdict.h"
#include "hw/boards.h"
#include "hw/char/serial-mm.h"
#include "hw/i2c/i2c.h"
#include "hw/i2c/image-sensor.h"
#include "hw/i2c/bitbang_i2c.h"
#include "hw/clock.h"
#include "hw/qdev-clock.h"
#include "hw/irq.h"
#include "hw/loader.h"
#include "hw/mips/bootloader.h"
#include "hw/mips/ingenic.h"
#include "hw/misc/unimp.h"
#include "hw/qdev-properties.h"
#include "hw/sd/sd.h"
#include "hw/sd/sdhci.h"
#include "hw/ssi/ssi.h"
#include "hw/sysbus.h"
#include "hw/arm/nvt-lzma.h"
#include "elf.h"
#include "exec/tb-flush.h"
#include "net/net.h"
#include "system/address-spaces.h"
#include "system/block-backend.h"
#include "system/blockdev.h"
#include "system/device_tree.h"
#include <libfdt.h>
#include "system/qtest.h"
#include "system/reset.h"
#include "system/system.h"
#include "target/mips/cpu.h"

#define TYPE_INGENIC_MACHINE MACHINE_TYPE_NAME("ingenic")
OBJECT_DECLARE_SIMPLE_TYPE(IngenicMachineState, INGENIC_MACHINE)

#define BOOTROM_BASE    0x1FC00000
#define BOOTROM_SIZE    0x10000
#define LOW_RAM_MAX     (256 * MiB)
#define A1_DDR_BASE     0x20000000  /* all of the A1's DDR, from 0 */
#define CAR_BASE        0x1F000000  /* the cache lines the ROM locks */
#define CAR_SIZE        0x8000
#define ORAM_BASE       0x12600000  /* XBurst2 ORAM: the NNA's, 1 MiB */
#define IVDC_STORE_BASE 0x80000000  /* T41 direct_mode: the IVDC's frame */
#define IVDC_STORE_SIZE 0x02000000
#define IVDC_BASE       0x13200000  /* T41: the IVDC's registers */
#define IRQ_IVDC_T41    13          /* core INTC; "isp-ivdc" in tx-isp */
#define IRQ_IVDC_T23    38          /* tx-isp-t23.ko's ivdc resource: 46 */
#define ORAM_SIZE       0x100000
#define NNDMA_BASE      0x12500000  /* T40, T41: the NNA's DMA */
#define IO_BASE         0x10000000
#define IO_SIZE         0x04000000

#define CPM_BASE        0x10000000
#define INTC_BASE       0x10001000
#define TCU_BASE        0x10002000
#define RTC_BASE        0x10003000
#define GPIO_BASE       0x10010000
#define UART_BASE       0x10030000
#define I2C_BASE        0x10050000
#define OTG_BASE        0x13500000
#define EFUSE_BASE      0x13540000
#define HARB0_BASE      0x13000000
#define AIC_BASE        0x10020000
#define CODEC_BASE      0x10021000
#define PDMA_BASE       0x13420000
#define IRQ_AIC         1
#define IRQ_PDMA        10
#define DMIC_BASE       0x10034000  /* T31, T40 */
#define ASDMIC_BASE     0x134D0000  /* T41's audio system: DMA, DMIC */
#define IRQ_ASDMIC      33
#define IRQ_DMIC        12
#define GMAC_BASE       0x134B0000
#define OST_BASE        0x12000000
#define DDR_PHY_BASE    0x13010000
#define DDRC_BASE       0x134F0000
#define SFC_BASE        0x13440000
#define SFC1_BASE       0x13450000  /* T41's second SFC (NAND) */
#define CCU_BASE        0x12200000
#define CORE_OST_BASE   0x12100000
#define CORE_INTC_BASE  0x12300000
#define MSC0_BASE       0x13450000
#define MSC1_BASE       0x13460000
#define SDHCI0_BASE     0x13060000
#define SDHCI1_BASE     0x13070000
#define AVPU_BASE       0x13200000
#define AVPU_BASE_T41   0x13100000
#define ISP_BASE        0x13300000
#define VIC_BASE        0x133E0000
#define CSI_BASE        0x10023000
#define DPHY_BASE       0x10022000

#define IRQ_SFC         7
#define IRQ_SFC1        19
#define IRQ_GPIO0       17
#define IRQ_TCU0        27
#define IRQ_TCU1        26
#define IRQ_TCU2        25
#define IRQ_UART0       51
#define IRQ_UART4       57      /* T41 */
#define T41_JPEG_BASE   0x13280000
#define DPU_BASE        0x13050000  /* T40, T41 */
#define IRQ_LCD         20
#define IRQ_I2C0        60
#define IRQ_OTG         21
#define IRQ_GMAC        55
#define IRQ_MSC0        37
#define IRQ_MSC1        36
#define IRQ_AVPU        62      /* HELIX0: Linux IRQ 70 */
#define IRQ_ISP         29      /* Linux 37, "isp-m0" */
#define IRQ_VIC         30      /* Linux 38, "isp-w02" */
#define IRQ_SCALER_T30  19      /* Linux 27, "isp-m3" */
#define IPU_BASE        0x13080000
#define SADC_BASE       0x10070000
#define IRQ_SADC        18
#define USBPHY_BASE     0x10060000  /* the OTG PHY's own registers */
#define DES_BASE        0x10061000
#define DTRNG_BASE      0x10072000
#define AES_BASE        0x13430000
#define HASH_BASE       0x13480000
#define RSA_BASE        0x134C0000
#define SSI0_BASE       0x10043000
#define SSI1_BASE       0x10044000
#define IRQ_SSI0        9
#define IRQ_SSI1        8
#define IRQ_HASH        22
#define IRQ_AES         23
#define IRQ_DTRNG       34
#define PWM_BASE        0x13460000  /* T41, A1; the others use TCU channels */
#define AIP_BASE        0x12B00000  /* T41: T, F, P at +0, +0x200, +0x300 */
#define AIP_ALIAS       0x13090000  /* the same units, as libaip maps them */
#define IRQ_AIP_T       40
#define IRQ_AIP_F       39
#define IRQ_AIP_P       38
#define MONITOR_BASE    0x130A0000  /* T40, T41 */
#define BSCALER_BASE    0x13090000  /* T40 */
#define IRQ_BSCALER_T   40
#define IRQ_BSCALER_C   39
#define VO_BASE         0x130C0000  /* T41 */
#define IRQ_VO          43
#define IRQ_MONITOR     53
#define IRQ_IPU         6       /* Linux 14, "ipu" */
#define I2D_BASE        0x130B0000  /* T40, T41 */
#define DRAWBOX_BASE    0x130D0000  /* T40, T41 */
#define IRQ_DRAWBOX     42
#define IRQ_I2D         45
#define A1_GMAC0_BASE   0x130B0000
#define A1_GMAC1_BASE   0x130C0000
#define IRQ_A1_GMAC0    56
#define IRQ_A1_GMAC1    55
#define A1_VC8000D_BASE 0x13100000
#define A1_SATA_BASE    0x130D0000
#define IRQ_A1_SATA     43
#define A1_SATA_PHY_BASE 0x10080000
#define A1_VDE_BASE     0x13300000
#define A1_HDMI_PHY_BASE 0x10075000
#define A1_VGA_PHY_BASE 0x10076000
#define IRQ_A1_VDE      20
#define IRQ_A1_HDMI     18
#define A1_AIC1_BASE    0x10021000
#define A1_CODEC_BASE   0x10022000
#define IRQ_A1_AIC1     0
#define IRQ_A1_VC8000D  42
#define A1_AIP_BASE     0x13090000  /* T41's units and interrupts */

/* the SPL's place in the boot ROM's world (U-Boot isvp_<soc>.h) */
#define SPL_LOAD        0x80001000
#define SPL_ENTRY       0x80001800
#define SPL_SP          0x80008000
#define SPL_MAX         0x6800
#define SPL_MAX_NAND    0x7000      /* to the top of the cache-as-RAM */

#define KERNEL_ARGS_RESERVE (64 * KiB)
#define INITRD_OFFSET   (16 * MiB)

typedef struct IngenicSocInfo {
    const char *name;
    const char *desc;
    IngenicSoc soc;
    const char *cpu;
    uint64_t ram_default;
    int num_uarts;
    int gpio_ports;
    uint32_t gpio_stride, gpio_shadow;
    uint32_t sfc_version;
    const char *mtd_id;     /* the kernel's SFC mtd name */
    const char *nand_mtd_id; /* ... with a SPI NAND */
    bool has_sfc1;          /* a second SFC at 0x13450000 */
    hwaddr rtc_base;
    int max_cpus;
    int num_i2c;
    int msc0_cd;            /* MSC0 card-detect GPIO, port * 32 + pin */
    uint32_t soc_id;        /* HARB0 0x2C */
    uint32_t prid;          /* 0: the CPU model's */
    uint32_t l1_kib;        /* 0: the CPU model's */
    const char *isp;        /* ingenic-isp layout, NULL: none */
    hwaddr isp_base, vic_base, csi_base, dphy_base;  /* csi 0: none */
    hwaddr scaler_base;     /* T30's MSCA scaler (ingenic-isp "t30") */
    int irq_isp, irq_vic;   /* INTC sources, 0: IRQ_ISP / IRQ_VIC */
    int sensor_bus;         /* the I2C bus sinfo / tx-isp probe */
    int sensor1_bus;        /* > 0: sensor1= (a second sensor) is on bus - 1 */
    int sensor2_bus;        /* > 0: sensor2= (a third sensor) is on bus - 1 */
    int sensor_gpio_sda;    /* > 0: the sensor bus is bit-banged on GPIOs
                               sda / sda + 1 (T10's i2c-gpio) */
    int irq_sfc1;           /* the second SFC's INTC source */
    uint32_t car_size;      /* the ROM's cache-as-RAM, 0: CAR_SIZE */
    uint32_t spl_sp;        /* the sp the ROM enters the SPL with, 0: SPL_SP */
    bool nvr;               /* A1: NVR blocks in place of the camera's */
} IngenicSocInfo;

/*
 * The grades within a family, as ipctool (src/hal/ingenic.c) tells them
 * apart: CPPSR's low byte, and the code in the upper half of the EFUSE's
 * SUBSOCTYPE1 (0x238; SUBSOCTYPE2, 0x250, on XBurst2).  The first entry
 * of each SoC is its default.
 */
typedef struct IngenicVariant {
    const char *name;
    IngenicSoc soc;
    uint8_t cppsr;
    uint16_t code;
    uint32_t soc_id;        /* HARB0 0x2C where the grade's differs from
                             * its family's; 0: the family's */
} IngenicVariant;

static const IngenicVariant ingenic_variants[] = {
    { "t10",   INGENIC_T10, 0x01, 0 },
    { "t10l",  INGENIC_T10, 0x10, 0 },
    { "t20",   INGENIC_T20, 0x01, 0x1111 },
    { "t20l",  INGENIC_T20, 0x10, 0x3333 },
    { "t20x",  INGENIC_T20, 0x01, 0x2222 },
    { "t21n",  INGENIC_T21, 0x01, 0x1111 },
    { "t21l",  INGENIC_T21, 0x01, 0x3333 },
    { "t21x",  INGENIC_T21, 0x01, 0x2222 },
    { "t21z",  INGENIC_T21, 0x01, 0x5555 },
    { "t23n",  INGENIC_T23, 0x01, 0x1111 },
    { "t23x",  INGENIC_T23, 0x01, 0x2222 },
    { "t30n",  INGENIC_T30, 0x01, 0x1111 },
    { "t30l",  INGENIC_T30, 0x10, 0 },
    { "t30x",  INGENIC_T30, 0x01, 0x2222 },
    { "t30a",  INGENIC_T30, 0x01, 0x4444 },
    { "t30z",  INGENIC_T30, 0x01, 0x5555 },
    { "t31n",  INGENIC_T31, 0x01, 0x1111 },
    { "t31l",  INGENIC_T31, 0x01, 0x3333 },
    { "t31x",  INGENIC_T31, 0x01, 0x2222 },
    { "t31a",  INGENIC_T31, 0x01, 0x4444 },
    { "t31zl", INGENIC_T31, 0x01, 0x5555 },
    { "t31zx", INGENIC_T31, 0x01, 0x6666 },
    { "t31al", INGENIC_T31, 0x01, 0xcccc },
    { "t31zc", INGENIC_T31, 0x01, 0xdddd },
    { "t31lc", INGENIC_T31, 0x01, 0xeeee },
    { "t40n",  INGENIC_T40, 0x01, 0x1111 },
    { "t40nn", INGENIC_T40, 0x01, 0x8888 },
    { "t40xp", INGENIC_T40, 0x01, 0x7777 },
    { "t40a",  INGENIC_T40, 0x01, 0x4444 },
    /* 0x10040003 read on an owner's T41NQ (OpenIPC/majestic#376): the T40
     * family's ID, so ipctool goes down its T40 branch, where 0xAAAA has
     * no name */
    { "t41nq", INGENIC_T41, 0x01, 0xaaaa, 0x10040003 },
    { "t41n",  INGENIC_T41, 0x01, 0x1111 },
    { "t41l",  INGENIC_T41, 0x01, 0x3333 },
    { "t41lq", INGENIC_T41, 0x01, 0x9999 },
    { "t41lc", INGENIC_T41, 0x01, 0x8888 },
    { "t41zl", INGENIC_T41, 0x01, 0x5555 },
    { "t41zn", INGENIC_T41, 0x01, 0x7777 },
    /* 0x6666 and 0x4444 as the T41 SDK's own SPL names them (Ingenic
     * SDK 1.2.0, u-boot common/spl/spl.c), and as ipctool names them.
     * The SDK gives no code to the T41XQ, whose U-Boot is the T41ZX's
     * with another DDR skew, so its images boot on t41zx. */
    { "t41zx", INGENIC_T41, 0x01, 0x6666 },
    { "t41a",  INGENIC_T41, 0x01, 0x4444 },
    { "a1n",   INGENIC_A1,  0x01, 0x1111 },
    { "a1x",   INGENIC_A1,  0x01, 0x2222 },
    { "a1l",   INGENIC_A1,  0x01, 0x3333 },
    { "a1a",   INGENIC_A1,  0x01, 0x4444 },
    { "a1nt",  INGENIC_A1,  0x01, 0x5555 },
};

static const IngenicVariant *ingenic_variant(IngenicSoc soc, const char *name)
{
    int i;

    for (i = 0; i < ARRAY_SIZE(ingenic_variants); i++) {
        if (ingenic_variants[i].soc == soc &&
            (!name || !strcmp(name, ingenic_variants[i].name))) {
            return &ingenic_variants[i];
        }
    }
    return NULL;
}

struct IngenicMachineState {
    MachineState parent_obj;

    char *flash_file;
    char *flash_type;
    char *variant;
    char *sensor;
    DeviceState *sensor_dev;        /* the sensor= model, for the ISP */
    int sensor_bus;                 /* sensor-bus=, or -1: the SoC's own */
    int msc0_cd;                    /* msc0-cd=, or -1: the SoC's own */
    bool auto_mem;                  /* -kernel: append mem=/rmem= if absent */
    char *sensor1;
    DeviceState *sensor1_dev;       /* sensor1=, T40's second pipe */
    char *sensor2;
    char *wifi;         /* an SDIO Wi-Fi chip on MSC1: none or "atbm" */
    char *motor;        /* a motor driver chip: ms41929 (SSI0), ms32006 (I2C1) */
    char *wifi_ssid, *wifi_psk;     /* its access point: SSID, WPA2 passphrase */
    DeviceState *sensor2_dev;       /* sensor2=, T40's third sensor (VIC2) */
    const IngenicSocInfo *info;
    MIPSCPU *cpu[2];
    Clock *cpuclk;
    DeviceState *intc, *sfc, *sfc1;
    DeviceState *nand;      /* the boot flash is a SPI NAND */
    uint32_t uart_ext[6][8];        /* each UART's registers past the 16550 */
};

typedef struct IngenicMachineClass {
    MachineClass parent_class;
    const IngenicSocInfo *info;
} IngenicMachineClass;

DECLARE_CLASS_CHECKERS(IngenicMachineClass, INGENIC_MACHINE,
                       TYPE_INGENIC_MACHINE)

/* --- the UARTs' registers past the 16550's eight --------------------------- */

/*
 * 0x20 ISR (IrDA select), 0x24 UMR (the baud M divisor), 0x28 UACR (its
 * fine adjust), ...: the boot loaders and the kernels' jz_uart / 8250
 * set them for each baud rate; the 16550 model times by its divisor
 * alone, so these hold what is written.
 */
static uint64_t ingenic_uart_ext_read(void *opaque, hwaddr off, unsigned size)
{
    uint32_t *r = opaque;

    return r[off >> 2];
}

static void ingenic_uart_ext_write(void *opaque, hwaddr off, uint64_t val,
                                   unsigned size)
{
    uint32_t *r = opaque;

    r[off >> 2] = val;
}

static const MemoryRegionOps ingenic_uart_ext_ops = {
    .read = ingenic_uart_ext_read,
    .write = ingenic_uart_ext_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

/* --- interrupt lines ---------------------------------------------------- */

static qemu_irq ingenic_irq(IngenicMachineState *ims, int n)
{
    return qdev_get_gpio_in(ims->intc, n);
}

/* --- the video encoders before the AVPU ----------------------------------- */

/*
 * T10/T20: the VPU ("jz-vpu.0"); T21/T23: HELIX, which takes its chain at
 * 0x84; T30: HELIX and RADIX (H.265).  Bases and interrupts are the
 * kernels' platform.c / soc/irq.h (Linux IRQ = INTC source + 8).
 */
static void ingenic_vpu_one(IngenicMachineState *ims, DeviceState *cpm,
                            hwaddr base, int irq, uint32_t kind,
                            uint32_t taskrg, int srbc_sr)
{
    DeviceState *dev = qdev_new("ingenic-vpu");
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

    qdev_prop_set_uint32(dev, "kind", kind);
    qdev_prop_set_uint32(dev, "taskrg", taskrg);
    sysbus_realize_and_unref(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, base);
    sysbus_connect_irq(sbd, 0, ingenic_irq(ims, irq));
    /* the kernel resets the engine through CPM SRBC before every task */
    qdev_connect_gpio_out_named(cpm, "srbc", srbc_sr,
                                qdev_get_gpio_in_named(dev, "reset", 0));
}

/*
 * T41's JPEG engine ("ingenic,t41-jpeg", the 4.4 kernel's
 * ingenic_vpu/helix): HELIX's JPEG half with its units renumbered (layout
 * 1), its chain at 0x84, reset through SRBC bit 28 (stop 27, ack 26),
 * core INTC source 0; libimp encodes a JPEG channel on it when the
 * channel asks for IMP_ENC_TPYE_IVPU (/dev/soc_vpu).
 */
static void ingenic_jpeg_t41(IngenicMachineState *ims, DeviceState *cpm)
{
    DeviceState *dev = qdev_new("ingenic-vpu");
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);
    MemoryRegion *win = g_new(MemoryRegion, 1);

    qdev_prop_set_uint32(dev, "kind", 0);
    qdev_prop_set_uint32(dev, "taskrg", 0x84);
    qdev_prop_set_uint32(dev, "layout", 1);
    object_property_add_child(OBJECT(ims), "jpeg", OBJECT(dev));
    sysbus_realize_and_unref(sbd, &error_fatal);
    /* the device tree's 256 KiB: SCH, VDMA, EFE, JPGC */
    memory_region_init_alias(win, OBJECT(dev), "ingenic.jpeg",
                             sysbus_mmio_get_region(sbd, 0), 0, 0x40000);
    memory_region_add_subregion(get_system_memory(), T41_JPEG_BASE, win);
    sysbus_connect_irq(sbd, 0, ingenic_irq(ims, 0));
    qdev_connect_gpio_out_named(cpm, "srbc", 28,
                                qdev_get_gpio_in_named(dev, "reset", 0));
}

static void ingenic_vpu_create(IngenicMachineState *ims, DeviceState *cpm,
                               IngenicSoc soc)
{
    switch (soc) {
    case INGENIC_T10:
    case INGENIC_T20:
        ingenic_vpu_one(ims, cpm, 0x13200000, 62, 0, 0x10008, 31);
        break;
    case INGENIC_T21:
        ingenic_vpu_one(ims, cpm, 0x13200000, 62, 0, 0x84, 31);
        break;
    case INGENIC_T23:
        ingenic_vpu_one(ims, cpm, 0x13100000, 40, 0, 0x84, 31);
        break;
    case INGENIC_T30:
        ingenic_vpu_one(ims, cpm, 0x13200000, 62, 0, 0x10008, 31);
        ingenic_vpu_one(ims, cpm, 0x13600000, 45, 1, 0, 28);
        break;
    case INGENIC_T41:
        ingenic_jpeg_t41(ims, cpm);
        break;
    case INGENIC_A1:                /* HELIX's JPEG half; SRBC0 bits 22..20 */
        ingenic_vpu_one(ims, cpm, 0x13200000, 33, 0, 0x84, 22);
        break;
    default:
        break;                      /* T31, T40: the AVPU does JPEG too */
    }
}

/* --- flash -------------------------------------------------------------- */

#define TYPE_SPINAND    "ingenic-spinand"

static const char *ingenic_flash_part(int64_t size)
{
    if (size <= 8 * MiB) {
        return "w25q64";            /* 0xef4017 */
    } else if (size <= 16 * MiB) {
        return "mx25l12805d";       /* 0xc22018, in every vendor table */
    }
    return "w25q256";               /* 0xef4019, 4-byte addresses */
}

/*
 * A SPI NAND image is the data of every page (128 or 256 MiB), or every
 * page with its OOB after it; the size picks the part.  Parts with the
 * same geometry (w25n01gv and gd5f1gq4ub without OOB) need flash-type=.
 */
static const struct {
    int64_t size;
    const char *part;
} ingenic_nand_sizes[] = {
    { 128 * MiB, "w25n01gv" },              /* 2048 + 64, 1 Gbit */
    { 65536 * (2048 + 64), "w25n01gv" },    /* 132 MiB */
    { 65536 * (2048 + 128), "gd5f1gq4ub" }, /* 136 MiB */
    { 256 * MiB, "gd5f2gq4ub" },            /* 2048 + 128, 2 Gbit */
    { 131072 * (2048 + 128), "gd5f2gq4ub" },/* 272 MiB */
    { 131072 * (2048 + 64), "mx35lf2ge4ab" },/* 264 MiB, two planes */
};

static const char *ingenic_nand_part(int64_t size)
{
    int i;

    for (i = 0; i < ARRAY_SIZE(ingenic_nand_sizes); i++) {
        if (ingenic_nand_sizes[i].size == size) {
            return ingenic_nand_sizes[i].part;
        }
    }
    return NULL;
}

static BlockBackend *ingenic_open_flash(const char *file)
{
    QDict *opts = qdict_new();
    Error *err = NULL;
    BlockBackend *blk;

    qdict_put_str(opts, "driver", "raw");
    blk = blk_new_open(file, NULL, opts, BDRV_O_RDWR, &err);
    if (!blk) {
        error_reportf_err(err, "ingenic: %s: ", file);
        exit(1);
    }
    return blk;
}

/* A NOR (m25p80) or SPI NAND (ingenic-spinand) chip on an SFC's bus. */
static DeviceState *ingenic_attach_flash(DeviceState *sfc, BlockBackend *blk,
                                         const char *type)
{
    int64_t size = blk ? blk_getlength(blk) : 16 * MiB;
    DeviceState *flash;

    if (!type) {
        type = size > 32 * MiB ? ingenic_nand_part(size) :
               ingenic_flash_part(size);
    }
    if (!type) {
        error_report("ingenic: a %" PRId64 "-byte flash image is neither a "
                     "NOR (up to 32 MiB) nor a SPI NAND image (128/256 MiB "
                     "of data, or with the OOB: 132/136/264/272 MiB); "
                     "flash-type= names the part", size);
        exit(1);
    }
    if (!object_class_by_name(type)) {
        error_report("ingenic: flash-type %s is not a flash part", type);
        exit(1);
    }
    flash = qdev_new(type);
    if (blk) {
        qdev_prop_set_drive_err(flash, "drive", blk, &error_fatal);
    }
    qdev_realize_and_unref(flash, qdev_get_child_bus(sfc, "spi"),
                           &error_fatal);
    sysbus_connect_irq(SYS_BUS_DEVICE(sfc), 1,
                       qdev_get_gpio_in_named(flash, SSI_GPIO_CS, 0));
    return flash;
}

static void ingenic_create_flash(IngenicMachineState *ims)
{
    BlockBackend *blk = NULL;
    DriveInfo *di = drive_get(IF_MTD, 0, 0);
    DeviceState *flash;

    if (ims->flash_file) {
        blk = ingenic_open_flash(ims->flash_file);
    } else if (di) {
        blk = blk_by_legacy_dinfo(di);
    }
    flash = ingenic_attach_flash(ims->sfc, blk, ims->flash_type);
    if (object_dynamic_cast(OBJECT(flash), TYPE_SPINAND)) {
        ims->nand = flash;
    }
    if (ims->flash_file) {
        /* the device holds its own reference on the node (cf. grainmedia) */
        blk_unref(blk);
    }

    /* T41's second SFC: -drive if=mtd,index=1, NOR or NAND by size */
    di = drive_get(IF_MTD, 0, 1);
    if (ims->sfc1 && di) {
        ingenic_attach_flash(ims->sfc1, blk_by_legacy_dinfo(di), NULL);
    }
}

/* --- boot: mask ROM stand-in -------------------------------------------- */

static const uint8_t spl_magic[9] = {
    0x06, 0x05, 0x04, 0x03, 0x02, 0x55, 0xaa, 0x55, 0xaa,
};

static uint8_t crc7(const uint8_t *p, size_t len)
{
    uint8_t crc = 0;
    size_t i;
    int b;

    for (i = 0; i < len; i++) {
        crc ^= p[i];
        for (b = 0; b < 8; b++) {
            crc = (crc & 0x80) ? (crc << 1) ^ (0x09 << 1) : crc << 1;
        }
    }
    return crc >> 1;
}

static uint32_t ingenic_car_size(const IngenicSocInfo *info)
{
    return info->car_size ? info->car_size : CAR_SIZE;
}

static uint32_t ingenic_spl_max(const IngenicSocInfo *info)
{
    return info->car_size ? info->car_size - (SPL_LOAD & (info->car_size - 1))
                          : SPL_MAX;
}

static uint32_t ingenic_spl_sp(const IngenicSocInfo *info)
{
    return info->spl_sp ? info->spl_sp : SPL_SP;
}

static void ingenic_flash_boot(IngenicMachineState *ims)
{
    g_autofree uint8_t *spl = NULL;
    g_autoptr(GError) gerr = NULL;
    uint8_t rom[64];
    void *p = rom;
    gsize len;
    uint32_t spl_len;

    if (!g_file_get_contents(ims->flash_file, (gchar **)&spl, &len, &gerr)) {
        error_report("ingenic: cannot read %s: %s", ims->flash_file,
                     gerr->message);
        exit(1);
    }
    if (len < 0x800 + 16 || memcmp(spl, spl_magic, sizeof(spl_magic))) {
        error_report("ingenic: %s has no SPL header at offset 0 "
                     "(06 05 04 03 02 55 aa 55 aa)", ims->flash_file);
        exit(1);
    }
    spl_len = ldl_le_p(spl + 12);
    if (spl_len <= 0x800 || spl_len > ingenic_spl_max(ims->info) ||
        spl_len > len) {
        error_report("ingenic: SPL length 0x%x in %s is out of range",
                     spl_len, ims->flash_file);
        exit(1);
    }
    if (crc7(spl + 0x800, spl_len - 0x800) != spl[9]) {
        warn_report("ingenic: SPL CRC7 mismatch in %s; the mask ROM "
                    "would refuse it", ims->flash_file);
    }

    rom_add_blob_fixed("ingenic.spl", spl, spl_len,
                       CAR_BASE + (SPL_LOAD &
                                   (ingenic_car_size(ims->info) - 1)));
    bl_gen_jump_kernel(&p, true, ingenic_spl_sp(ims->info), false, 0, false, 0,
                       false, 0, false, 0, SPL_ENTRY);
    rom_add_blob_fixed("ingenic.bootrom", rom, (uint8_t *)p - rom,
                       BOOTROM_BASE);
}

/*
 * The mask ROM's SFC NAND path.  The SPL header is the NOR one with byte
 * 8 = 00 (NOR: aa) and the geometry in bytes 10-11 (start.S):
 * PPB / 32 and BPP / 1024, BPP being page + OOB in bytes (2112 -> 2).
 * The SPL is in the data area of the first pages, the length at 0xC and
 * the CRC7 at 9 as on NOR; the ROM reads it with the on-die ECC on and
 * never looks at the OOB.  The U-Boot SFC NAND SPL then loads U-Boot from
 * data offset 0x6C00 (27 KiB) with page reads of its own.
 */
static void ingenic_nand_boot(IngenicMachineState *ims)
{
    g_autofree uint8_t *img = NULL, *spl = NULL;
    g_autoptr(GError) gerr = NULL;
    uint32_t page = object_property_get_uint(OBJECT(ims->nand), "page-size",
                                             &error_abort);
    uint32_t oob = object_property_get_uint(OBJECT(ims->nand), "oob-size",
                                            &error_abort);
    uint32_t ppb = object_property_get_uint(OBJECT(ims->nand),
                                            "pages-per-block", &error_abort);
    uint32_t pages = object_property_get_uint(OBJECT(ims->nand), "pages",
                                              &error_abort);
    uint32_t stride, spl_len, hdr_ppb, hdr_bpp, i;
    uint8_t rom[64];
    void *p = rom;
    gsize len;

    if (!g_file_get_contents(ims->flash_file, (gchar **)&img, &len, &gerr)) {
        error_report("ingenic: cannot read %s: %s", ims->flash_file,
                     gerr->message);
        exit(1);
    }
    stride = len == (gsize)pages * (page + oob) ? page + oob : page;

    /* the data area of the pages the SPL can fill */
    if (len < (gsize)((SPL_MAX_NAND + page - 1) / page - 1) * stride +
              MIN(page, SPL_MAX_NAND - (SPL_MAX_NAND - 1) / page * page)) {
        error_report("ingenic: %s is shorter than the SPI NAND SPL area",
                     ims->flash_file);
        exit(1);
    }
    spl = g_malloc(SPL_MAX_NAND);
    for (i = 0; i * page < SPL_MAX_NAND; i++) {
        memcpy(spl + i * page, img + (gsize)i * stride,
               MIN(page, SPL_MAX_NAND - i * page));
    }
    if (memcmp(spl, spl_magic, 8) || spl[8] == 0xaa) {
        error_report("ingenic: %s has no SPI NAND SPL header in page 0 "
                     "(06 05 04 03 02 55 aa 55 00)%s", ims->flash_file,
                     spl[8] == 0xaa ? ": it is a NOR SPL" : "");
        exit(1);
    }
    hdr_ppb = spl[10] * 32;
    hdr_bpp = spl[11] * 1024;
    if (hdr_ppb != ppb || hdr_bpp / 1024 != (page + oob) / 1024) {
        warn_report("ingenic: the SPL header of %s says %u pages per block "
                    "and %u-byte pages, the %s has %u and %u + %u",
                    ims->flash_file, hdr_ppb, hdr_bpp,
                    object_get_typename(OBJECT(ims->nand)), ppb, page, oob);
    }
    spl_len = ldl_le_p(spl + 12);
    if (spl_len <= 0x800 || spl_len > SPL_MAX_NAND) {
        error_report("ingenic: SPL length 0x%x in %s is out of range",
                     spl_len, ims->flash_file);
        exit(1);
    }
    if (crc7(spl + 0x800, spl_len - 0x800) != spl[9]) {
        warn_report("ingenic: SPL CRC7 mismatch in %s; the mask ROM "
                    "would refuse it", ims->flash_file);
    }

    rom_add_blob_fixed("ingenic.spl", spl, spl_len,
                       CAR_BASE + (SPL_LOAD &
                                   (ingenic_car_size(ims->info) - 1)));
    bl_gen_jump_kernel(&p, true, ingenic_spl_sp(ims->info), false, 0, false, 0,
                       false, 0, false, 0, SPL_ENTRY);
    rom_add_blob_fixed("ingenic.bootrom", rom, (uint8_t *)p - rom,
                       BOOTROM_BASE);
}

/* --- boot: -kernel ------------------------------------------------------ */

#define UIMAGE_MAGIC    0x27051956
#define UIMAGE_HDR      64

/* A uImage describes its payload, but omits the size of the kernel's BSS. */
static uint64_t ingenic_load_kernel(const char *file, hwaddr *end,
                                    hwaddr *uimage_start)
{
    g_autofree uint8_t *img = NULL;
    g_autoptr(GError) gerr = NULL;
    g_autofree uint8_t *data = NULL;
    uint64_t entry, high;
    uint32_t load, ep, dlen;
    ssize_t n;
    gsize len;

    if (load_elf(file, NULL, cpu_mips_kseg0_to_phys, NULL, &entry, NULL,
                 &high, NULL, ELFDATA2LSB, EM_MIPS, 1, 0) > 0) {
        *uimage_start = HWADDR_MAX;
        *end = cpu_mips_kseg0_to_phys(NULL, high);
        return entry;
    }
    if (!g_file_get_contents(file, (gchar **)&img, &len, &gerr)) {
        error_report("ingenic: cannot read kernel %s: %s", file,
                     gerr->message);
        exit(1);
    }
    if (len < UIMAGE_HDR || ldl_be_p(img) != UIMAGE_MAGIC) {
        error_report("ingenic: %s is neither an ELF nor a uImage", file);
        exit(1);
    }
    dlen = ldl_be_p(img + 12);
    load = ldl_be_p(img + 16);
    ep = ldl_be_p(img + 20);
    if (dlen > len - UIMAGE_HDR) {
        error_report("ingenic: %s is truncated", file);
        exit(1);
    }
    switch (img[31]) {
    case 0:     /* none */
        data = g_memdup2(img + UIMAGE_HDR, dlen);
        n = dlen;
        break;
    case 1:     /* gzip */
        data = g_malloc(64 * MiB);
        n = gunzip(data, 64 * MiB, img + UIMAGE_HDR, dlen);
        break;
    case 3:     /* lzma */
        data = g_malloc(64 * MiB);
        n = nvt_lzma_decode(img + UIMAGE_HDR, dlen, data, 64 * MiB);
        break;
    default:
        error_report("ingenic: %s: unsupported uImage compression %d",
                     file, img[31]);
        exit(1);
    }
    if (n <= 0) {
        error_report("ingenic: %s: cannot decompress the kernel", file);
        exit(1);
    }
    *uimage_start = cpu_mips_kseg0_to_phys(NULL, load);
    rom_add_blob_fixed("ingenic.kernel", data, n, *uimage_start);
    *end = *uimage_start + n;
    return (int32_t)ep;
}

/* mem=/rmem= as the OpenIPC U-Boot environment has them (isvp_common.h) */
static char *ingenic_mem_args(uint64_t ram)
{
    uint64_t os = ram >= 128 * MiB ? ram / 2 : ram * 5 / 8;

    if (ram > LOW_RAM_MAX) {
        os = 254 * MiB;
        return g_strdup_printf("mem=%" PRIu64 "M rmem=%" PRIu64 "M@0x%" PRIx64,
                               os / MiB, (ram - os) / MiB,
                               (uint64_t)A1_DDR_BASE + os);
    }
    return g_strdup_printf("mem=%" PRIu64 "M rmem=%" PRIu64 "M@0x%" PRIx64,
                           os / MiB, (ram - os) / MiB, os);
}

static void ingenic_kernel_boot(IngenicMachineState *ims)
{
    MachineState *ms = MACHINE(ims);
    const IngenicSocInfo *info = ims->info;
    g_autofree char *cmdline = NULL, *mem = NULL, *rd = NULL;
    const char *append = ms->kernel_cmdline;
    uint64_t low_ram = MIN(ms->ram_size, LOW_RAM_MAX);
    hwaddr kend, uimage_start, args, initrd = 0;
    int64_t initrd_size = 0;
    uint64_t entry;
    uint32_t *argv;
    char *s;
    uint8_t rom[256];
    void *p = rom;
    size_t pos;
    uint8_t *buf;

    entry = ingenic_load_kernel(ms->kernel_filename, &kend, &uimage_start);

    if (ms->initrd_filename) {
        initrd = INITRD_OFFSET;
        if (initrd < kend) {
            initrd = ROUND_UP(kend, 64 * KiB);
        }
        initrd_size = load_image_targphys(ms->initrd_filename, initrd,
                                          low_ram - initrd -
                                          KERNEL_ARGS_RESERVE, NULL);
        if (initrd_size < 0) {
            error_report("ingenic: cannot load initrd %s",
                         ms->initrd_filename);
            exit(1);
        }
        rd = g_strdup_printf(" rd_start=0x%08" PRIx32 " rd_size=%" PRId64,
                             (uint32_t)cpu_mips_phys_to_kseg0(NULL, initrd),
                             initrd_size);
    }
    if (!append || !*append) {
        append = NULL;
    }
    mem = (!ims->auto_mem || (append && strstr(append, "mem="))) ?
          g_strdup("") : ingenic_mem_args(ms->ram_size);
    cmdline = g_strdup_printf("%s%s%s%s%s",
        append ? append : "console=ttyS1,115200n8 panic=20 init=/init",
        append ? "" : (initrd ? " root=/dev/ram0 rootfstype=squashfs" :
                       ims->nand ? " ubi.mtd=2 ubi.block=0,0 "
                                   "root=/dev/ubiblock0_0 "
                                   "rootfstype=squashfs" :
                       " root=/dev/mtdblock3 rootfstype=squashfs"),
        *mem ? " " : "", mem, rd ? rd : "");
    if (!append) {
        s = cmdline;
        if (ims->nand) {
            /* qemu-boot/ingenic-nand-image.sh's layout */
            cmdline = g_strdup_printf("%s mtdparts=%s:1M(boot),8M(kernel),"
                                      "40M(rootfs),-(data)", s,
                                      info->nand_mtd_id);
        } else {
            cmdline = g_strdup_printf("%s mtdparts=%s:256k(boot),64k(env),"
                                      "2048k(kernel),5120k(rootfs),"
                                      "-(rootfs_data)", s, info->mtd_id);
        }
        g_free(s);
    }
    if (initrd && initrd + initrd_size > low_ram * 5 / 8 &&
        ims->auto_mem && !(append && strstr(append, "mem="))) {
        warn_report("ingenic: the initrd ends past mem=; pass a larger "
                    "-m or a mem= that covers 0x%" PRIx64,
                    (uint64_t)(initrd + initrd_size));
    }

    args = low_ram - KERNEL_ARGS_RESERVE;
    if (ms->dtb) {
        int dt_size, len = 0;
        void *fdt = load_device_tree(ms->dtb, &dt_size);
        const char *dtb_args;
        hwaddr dtb_pa;

        if (!fdt) {
            exit(1);
        }
        qemu_fdt_add_path(fdt, "/chosen");
        dtb_args = qemu_fdt_getprop(fdt, "/chosen", "bootargs", &len, NULL);
        if (append) {
            qemu_fdt_setprop_string(fdt, "/chosen", "bootargs", cmdline);
        } else if (dtb_args && len > 0 && *dtb_args &&
                   memchr(dtb_args, '\0', len)) {
            const char *m = (ims->auto_mem && !strstr(dtb_args, "mem=")) ?
                            mem : "";
            g_autofree char *chosen = g_strdup_printf("%s%s%s%s", dtb_args,
                                                      *m ? " " : "", m,
                                                      rd ? rd : "");

            qemu_fdt_setprop_string(fdt, "/chosen", "bootargs", chosen);
        } else {
            qemu_fdt_setprop_string(fdt, "/chosen", "bootargs", cmdline);
        }
        if (ms->initrd_filename) {
            qemu_fdt_setprop_cell(fdt, "/chosen", "linux,initrd-start", initrd);
            qemu_fdt_setprop_cell(fdt, "/chosen", "linux,initrd-end",
                                  initrd + initrd_size);
        }
        fdt_pack(fdt);
        dt_size = fdt_totalsize(fdt);
        if (initrd || uimage_start == HWADDR_MAX) {
            dtb_pa = ROUND_UP(initrd ? initrd + initrd_size : kend, 64 * KiB);
        } else if (uimage_start >= ingenic_car_size(ims->info) + dt_size) {
            /* Low KSEG0 maps the locked cache until the guest unlocks it. */
            dtb_pa = ROUND_DOWN(uimage_start - dt_size, 8);
        } else {
            /* The image occupies low RAM. Leave maximum room for its BSS. */
            dtb_pa = args >= dt_size ? ROUND_DOWN(args - dt_size, 64 * KiB) : 0;
            if (dtb_pa < kend) {
                error_report("ingenic: no room for DTB above the uImage");
                exit(1);
            }
        }
        if (dtb_pa + dt_size > args) {
            error_report("ingenic: DTB does not fit in RAM (0x%" PRIx64 " + 0x%x)",
                         (uint64_t)dtb_pa, dt_size);
            g_free(fdt);
            exit(1);
        }
        rom_add_blob_fixed("ingenic.dtb", fdt, dt_size, dtb_pa);
        g_free(fdt);

        /* UHI: a0 = -2, a1 = KSEG0(dtb); UART1 LCR 8N1 as U-Boot leaves it */
        bl_gen_write_u32(&p, 0xb0000000 | (UART_BASE + 0x1000 + 0x0c), 0x03);
        bl_gen_jump_kernel(&p, true, cpu_mips_phys_to_kseg0(NULL, args),
                           true, (uint32_t)-2,
                           true, cpu_mips_phys_to_kseg0(NULL, dtb_pa),
                           true, 0, true, 0, entry);
    } else {
        /* argv[0] = "", argv[1] = command line, envp = { memsize, NULL } */
        buf = g_malloc0(KERNEL_ARGS_RESERVE);
        argv = (uint32_t *)buf;
        pos = 32;
        argv[0] = cpu_to_le32(cpu_mips_phys_to_kseg0(NULL, args + pos));
        pos += 1;
        argv[1] = cpu_to_le32(cpu_mips_phys_to_kseg0(NULL, args + pos));
        pstrcpy((char *)buf + pos, KERNEL_ARGS_RESERVE - pos - 64, cmdline);
        pos += strlen(cmdline) + 1;
        argv[2] = 0;
        /* envp at +16 */
        argv[4] = cpu_to_le32(cpu_mips_phys_to_kseg0(NULL, args + pos));
        argv[5] = 0;
        snprintf((char *)buf + pos, 32, "memsize=%" PRIu64, ms->ram_size / MiB);
        rom_add_blob_fixed("ingenic.args", buf, KERNEL_ARGS_RESERVE, args);
        g_free(buf);

        /* what U-Boot leaves: UART1 programmed (LCR 8N1), then bootm */
        bl_gen_write_u32(&p, 0xb0000000 | (UART_BASE + 0x1000 + 0x0c), 0x03);
        bl_gen_jump_kernel(&p, true, cpu_mips_phys_to_kseg0(NULL, args),
                           true, 2,
                           true, cpu_mips_phys_to_kseg0(NULL, args),
                           true, cpu_mips_phys_to_kseg0(NULL, args + 16),
                           true, 0, entry);
    }
    rom_add_blob_fixed("ingenic.bootrom", rom, (uint8_t *)p - rom,
                       BOOTROM_BASE);
}

/* --- image sensors ------------------------------------------------------ */

/*
 * sensor=: the parts the OpenIPC rootfs has drivers for that a repo model
 * answers, at the address and with the ID sinfo.ko's table probes
 * (g_sinfo; the sensor drivers' _detect reads the same registers).  The
 * sensor sits on I2C0 (I2C1 on T40); MCLK and the PA18 reset pulse need
 * nothing here -- the models answer whether or not they are clocked.
 */
/* --- machine ------------------------------------------------------------ */

static void ingenic_cpu_reset(void *opaque)
{
    cpu_reset(CPU(opaque));
}

/*
 * A reset leaves nothing of the code the cores ran before it; here the
 * translations of it have to go as well.  QEMU files every block it
 * translates under the physical page it came from and keeps it until the
 * page is written.  A shared library page that the last boot's processes
 * mapped at as many randomised addresses carries its blocks once per
 * mapping -- up to 64k of them on one page, measured after a T40 lite
 * boot.  The next boot hands those pages out as plain memory, and every
 * store into one searches that list (and each block it drops searches it
 * again): after a guest reboot the second T40 boot crawled for minutes
 * and then stalled RCU.  The flush runs on core 0 before it executes
 * again.
 */
static void ingenic_tb_reset(void *opaque)
{
    queue_tb_flush(CPU(opaque));
}

/*
 * the SDIO Wi-Fi chip on MSC1: wifi=atbm, the ATBM6031 (/machine/atbm), or
 * wifi=atbm6441, the IoT-mode ATBM6441 already on its network
 * (/machine/atbm6441)
 */
static bool ingenic_has_wifi(IngenicMachineState *ims)
{
    return ims->wifi && (!strcmp(ims->wifi, "atbm") ||
                         !strcmp(ims->wifi, "atbm6441"));
}

static void ingenic_wifi_card(IngenicMachineState *ims, DeviceState *host)
{
    const bool iot = !strcmp(ims->wifi, "atbm6441");
    DeviceState *card = qdev_new(iot ? "atbm6441-sdio" : "atbm-sdio");

    object_property_add_child(OBJECT(ims), iot ? "atbm6441" : "atbm",
                              OBJECT(card));
    if (ims->wifi_ssid) {
        qdev_prop_set_string(card, "ssid", ims->wifi_ssid);
    }
    if (ims->wifi_psk) {
        if (iot) {
            error_report("wifi-psk: the ATBM6441 joins an open network");
            exit(1);
        }
        qdev_prop_set_string(card, "psk", ims->wifi_psk);
    }
    qemu_configure_nic_device(card, false, NULL);
    qdev_realize_and_unref(card, qdev_get_child_bus(host, "sd-bus"),
                           &error_fatal);
}

/* Ethernet: Synopsys GMAC, an IP101G PHY */
static void ingenic_gmac_create(IngenicMachineState *ims, DeviceState *gpio)
{
    const IngenicSocInfo *info = ims->info;
    SysBusDevice *sbd;
    DeviceState *dev;

    dev = qdev_new("ingenic-gmac");
    qemu_configure_nic_device(dev, true, NULL);
    sbd = SYS_BUS_DEVICE(dev);
    sysbus_realize_and_unref(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, GMAC_BASE);
    sysbus_connect_irq(sbd, 0, ingenic_irq(ims, IRQ_GMAC));
    {
        const int64_t pin = object_property_get_int(OBJECT(dev),
                                                    "phy-rst-gpio",
                                                    &error_abort);

        if (pin < -1) {
            error_report("ingenic-gmac: phy-rst-gpio %" PRId64 ": -1 (not "
                         "wired) or a pin from 0 to %d", pin,
                         info->gpio_ports * 32 - 1);
            exit(1);
        }
        if (pin >= (int64_t)info->gpio_ports * 32) {
            error_report("ingenic-gmac: phy-rst-gpio %" PRId64 " is past "
                         "the last pin (%d)", pin, info->gpio_ports * 32 - 1);
            exit(1);
        }
        if (pin >= 0) {
            if (qdev_get_gpio_out_connector(gpio, "drive", pin)) {
                error_report("ingenic-gmac: GPIO pin %" PRId64 " is wired "
                             "to another device", pin);
                exit(1);
            }
            qdev_connect_gpio_out_named(gpio, "drive", pin,
                                        qdev_get_gpio_in_named(dev,
                                                               "phy-rst", 0));
        }
    }
}

static void ingenic_a1_ethernet(IngenicMachineState *ims)
{
    int i;

    for (i = 0; i < 2; i++) {
        DeviceState *dev = qdev_new("ingenic-xgmac");
        SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

        qemu_configure_nic_device(dev, i == 0, NULL);
        sysbus_realize_and_unref(sbd, &error_fatal);
        sysbus_mmio_map(sbd, 0, i ? A1_GMAC1_BASE : A1_GMAC0_BASE);
        sysbus_connect_irq(sbd, 0, ingenic_irq(ims, i ? IRQ_A1_GMAC1
                                                      : IRQ_A1_GMAC0));
    }
}

static void ingenic_a1_sata(IngenicMachineState *ims)
{
    MemoryRegion *sysmem = get_system_memory();
    SysBusDevice *sbd;
    int i;

    sbd = SYS_BUS_DEVICE(qdev_new("sysbus-ahci"));
    qdev_prop_set_uint32(DEVICE(sbd), "num-ports", 2);
    sysbus_realize_and_unref(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, A1_SATA_BASE);
    sysbus_connect_irq(sbd, 0, ingenic_irq(ims, IRQ_A1_SATA));
    for (i = 0; i < 2; i++) {
        MemoryRegion *phy = g_new(MemoryRegion, 1);

        memory_region_init_ram(phy, NULL, i ? "ingenic.sata-phy1"
                                            : "ingenic.sata-phy0",
                               0x10000, &error_fatal);
        memory_region_add_subregion(sysmem, A1_SATA_PHY_BASE + i * 0x10000,
                                    phy);
    }
}

static void ingenic_a1_video(IngenicMachineState *ims)
{
    SysBusDevice *sbd;

    sbd = SYS_BUS_DEVICE(qdev_new("ingenic-aip"));
    object_property_add_child(OBJECT(ims), "aip", OBJECT(sbd));
    sysbus_realize_and_unref(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, A1_AIP_BASE);
    sysbus_connect_irq(sbd, 0, ingenic_irq(ims, IRQ_AIP_T));
    sysbus_connect_irq(sbd, 1, ingenic_irq(ims, IRQ_AIP_F));
    sysbus_connect_irq(sbd, 2, ingenic_irq(ims, IRQ_AIP_P));
    sysbus_create_simple("ingenic-vc8000d", A1_VC8000D_BASE,
                         ingenic_irq(ims, IRQ_A1_VC8000D));
    sbd = SYS_BUS_DEVICE(qdev_new("ingenic-vde"));
    DEVICE(sbd)->id = g_strdup("vde");      /* screendump device=vde */
    object_property_add_child(OBJECT(ims), "vde", OBJECT(sbd));
    sysbus_realize_and_unref(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, A1_VDE_BASE);
    sysbus_mmio_map(sbd, 1, A1_HDMI_PHY_BASE);
    sysbus_mmio_map(sbd, 2, A1_VGA_PHY_BASE);
    sysbus_connect_irq(sbd, 0, ingenic_irq(ims, IRQ_A1_VDE));
    sysbus_connect_irq(sbd, 1, ingenic_irq(ims, IRQ_A1_HDMI));
}

static void ingenic_init(MachineState *ms)
{
    IngenicMachineState *ims = INGENIC_MACHINE(ms);
    const IngenicSocInfo *info = INGENIC_MACHINE_GET_CLASS(ms)->info;
    MemoryRegion *sysmem = get_system_memory();
    MemoryRegion *rom = g_new(MemoryRegion, 1);
    MemoryRegion *car = g_new(MemoryRegion, 1);
    MemoryRegion *usbphy;
    const IngenicVariant *var;
    uint32_t soc_id;
    CPUMIPSState *env;
    DeviceState *dev, *gpio, *cpm, *pdma, *uart[6] = { NULL };
    DeviceState *i2c[5] = { NULL };
    DeviceState *ssi[2] = { NULL };
    SysBusDevice *sbd;
    int sensor_bus;
    int i;

    if (ms->dtb && !ms->kernel_filename) {
        error_report("ingenic: -dtb requires -kernel");
        exit(1);
    }
    ims->info = info;
    var = ingenic_variant(info->soc, ims->variant);
    if (!var) {
        error_report("ingenic: %s is not a %s grade; one of:", ims->variant,
                     info->name);
        for (i = 0; i < ARRAY_SIZE(ingenic_variants); i++) {
            if (ingenic_variants[i].soc == info->soc) {
                error_printf("  %s\n", ingenic_variants[i].name);
            }
        }
        exit(1);
    }
    soc_id = var->soc_id ? var->soc_id : info->soc_id;
    if (ms->ram_size > (info->nvr ? 2 * GiB : LOW_RAM_MAX)) {
        error_report("ingenic: at most %s of RAM",
                     info->nvr ? "2 GiB" : "256 MiB");
        exit(1);
    }

    ims->cpuclk = clock_new(OBJECT(ms), "cpu-refclk");
    clock_set_hz(ims->cpuclk, 24000000);
    for (i = 0; i < ms->smp.cpus; i++) {
        dev = qdev_new(ms->cpu_type);
        qdev_connect_clock_in(dev, "clk-in", ims->cpuclk);
        object_property_set_bool(OBJECT(dev), "big-endian", false,
                                 &error_abort);
        object_property_set_uint(OBJECT(dev), "car-size",
                                 ingenic_car_size(info),
                                 &error_abort);
        object_property_set_uint(OBJECT(dev), "car-phys", CAR_BASE,
                                 &error_abort);
        object_property_set_uint(OBJECT(dev), "prid", info->prid,
                                 &error_abort);
        object_property_set_uint(OBJECT(dev), "l1-kib", info->l1_kib,
                                 &error_abort);
        if (ingenic_is_xburst2(info->soc)) {
            /*
             * The L2: 128 KiB (the T40 product briefs), 8 ways of 64-byte
             * lines (U-Boot's isvp_t40.h), so 256 sets -- Config2 SS 2,
             */
            object_property_set_uint(OBJECT(dev), "config2",
                                     (1u << 31) |
                                     ((info->soc == INGENIC_A1 ? 5 : 2) << 8) |
                                     (5 << 4) | 7, &error_abort);
        } else if (info->soc == INGENIC_T23) {
            /*
             * T23 L2: 128 KiB (U-Boot isvp_t23.h / Linux sc-jz.c), 8 ways
             * of 32-byte lines -> 512 sets (SS 3, SL 4, SA 7), Config2.M set
             */
            object_property_set_uint(OBJECT(dev), "config2",
                                     (1u << 31) | (3 << 8) | (4 << 4) | 7,
                                     &error_abort);
        }
        /*
         * No hidden tlbwr shadow entries: on two cores the T40/T41 4.4
         * kernel otherwise leaves a user page translated to stale data
         */
        object_property_set_bool(OBJECT(dev), "tlb-shadow", false,
                                 &error_abort);
        /* the CCU releases the second core */
        object_property_set_bool(OBJECT(dev), "start-powered-off", i > 0,
                                 &error_abort);
        qdev_realize(dev, NULL, &error_fatal);
        ims->cpu[i] = MIPS_CPU(dev);
        cpu_mips_irq_init_cpu(ims->cpu[i]);
        cpu_mips_clock_init(ims->cpu[i]);
        qemu_register_reset(ingenic_cpu_reset, ims->cpu[i]);
    }
    qemu_register_reset(ingenic_tb_reset, ims->cpu[0]);
    env = &ims->cpu[0]->env;

    if (info->nvr) {
        MemoryRegion *low = g_new(MemoryRegion, 1);
        MemoryRegion *all = g_new(MemoryRegion, 1);

        memory_region_init_alias(low, NULL, "ingenic.ram-low", ms->ram, 0,
                                 MIN(ms->ram_size, LOW_RAM_MAX));
        memory_region_add_subregion(sysmem, 0, low);
        memory_region_init_alias(all, NULL, "ingenic.ram-all", ms->ram, 0,
                                 ms->ram_size);
        memory_region_add_subregion(sysmem, A1_DDR_BASE, all);
    } else {
        memory_region_add_subregion(sysmem, 0, ms->ram);
    }
    memory_region_init_rom(rom, NULL, "ingenic.bootrom", BOOTROM_SIZE,
                           &error_fatal);
    memory_region_add_subregion(sysmem, BOOTROM_BASE, rom);
    memory_region_init_ram(car, NULL, "ingenic.car", ingenic_car_size(info),
                           &error_fatal);
    memory_region_add_subregion(sysmem, CAR_BASE, car);
    create_unimplemented_device("ingenic.io", IO_BASE, IO_SIZE);
    if (ingenic_is_xburst2(info->soc)) {
        /*
         * The T41 SPL (epc_debug.c) copies a stub here and starts core 1
         * on it through the CCU; without RAM core 1 runs zeros off the
         * end of the I/O space into the boot ROM's exception vector and
         * back into the SPL, which then hangs at random.
         */
        MemoryRegion *oram = g_new(MemoryRegion, 1);

        memory_region_init_ram(oram, NULL, "ingenic.oram", ORAM_SIZE,
                               &error_fatal);
        memory_region_add_subregion(sysmem, ORAM_BASE, oram);

        /*
         * The NNA's DMA between DDR and that ORAM, as libvenus drives it
         * from user space; its waits are CPU hardware registers.
         */
        dev = qdev_new("ingenic-nndma");
        object_property_add_child(OBJECT(ims), "nndma", OBJECT(dev));
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, NNDMA_BASE);
    }
    if (info->soc == INGENIC_T41) {
        /*
         * T41's always-on RTC memory (RTC_FTBT_IOBASE): pm_fastboot.c keeps
         * the resume code and the saved DDR settings there across a sleep
         */
        MemoryRegion *rtcmem = g_new(MemoryRegion, 1);

        memory_region_init_ram(rtcmem, NULL, "ingenic.rtc-mem", 0x1000,
                               &error_fatal);
        memory_region_add_subregion(sysmem, 0x10004000, rtcmem);
    }
    if (info->soc == INGENIC_T41 || info->soc == INGENIC_T23) {
        /*
         * IVDC (direct_mode): tx-isp queues channel 0 the pair 0x80000000 /
         * 0x81000000, which the scaler writes into the IVDC and the encoder
         * (T41's AVPU, T23's HELIX) reads back; RAM there stands in for its
         * store
         */
        MemoryRegion *ivdc = g_new(MemoryRegion, 1);

        memory_region_init_ram(ivdc, NULL, "ingenic.ivdc", IVDC_STORE_SIZE,
                               &error_fatal);
        memory_region_add_subregion(sysmem, IVDC_STORE_BASE, ivdc);
    }
    /* CPM */
    dev = cpm = qdev_new("ingenic-cpm");
    qdev_prop_set_uint32(dev, "soc", info->soc);
    qdev_prop_set_uint32(dev, "cppsr", var->cppsr);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, CPM_BASE);

    if (ingenic_is_xburst2(info->soc)) {
        /* CCU + core INTC -> IP2/IP3/IP4 of each core */
        ims->intc = qdev_new("ingenic-ccu");
        qdev_prop_set_uint32(ims->intc, "num-cores", ms->smp.cpus);
        sbd = SYS_BUS_DEVICE(ims->intc);
        sysbus_realize_and_unref(sbd, &error_fatal);
        sysbus_mmio_map(sbd, 0, CCU_BASE);
        sysbus_mmio_map(sbd, 1, CORE_INTC_BASE);
        for (i = 0; i < ms->smp.cpus; i++) {
            CPUMIPSState *e = &ims->cpu[i]->env;

            sysbus_connect_irq(sbd, 3 * i, e->irq[2]);
            sysbus_connect_irq(sbd, 3 * i + 1, e->irq[3]);
            sysbus_connect_irq(sbd, 3 * i + 2, e->irq[4]);
        }
        /* global OST: the clock source; core OSTs: the ticks */
        dev = qdev_new("ingenic-ost");
        qdev_prop_set_uint32(dev, "layout", 1);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, OST_BASE);
        for (i = 0; i < ms->smp.cpus; i++) {
            dev = qdev_new("ingenic-ost");
            qdev_prop_set_uint32(dev, "layout", 2);
            sbd = SYS_BUS_DEVICE(dev);
            sysbus_realize_and_unref(sbd, &error_fatal);
            sysbus_mmio_map(sbd, 0, CORE_OST_BASE + i * 0x100);
            sysbus_connect_irq(sbd, 0,
                               qdev_get_gpio_in_named(ims->intc, "ost", i));
        }
    } else {
        /* INTC -> IP2 */
        ims->intc = qdev_new("ingenic-intc");
        sbd = SYS_BUS_DEVICE(ims->intc);
        sysbus_realize_and_unref(sbd, &error_fatal);
        sysbus_mmio_map(sbd, 0, INTC_BASE);
        sysbus_connect_irq(sbd, 0, env->irq[2]);

        /* system OST -> IP4 */
        dev = qdev_new("ingenic-ost");
        sbd = SYS_BUS_DEVICE(dev);
        sysbus_realize_and_unref(sbd, &error_fatal);
        sysbus_mmio_map(sbd, 0, OST_BASE);
        sysbus_connect_irq(sbd, 0, env->irq[4]);
    }

    /* TCU + watchdog */
    dev = qdev_new("ingenic-tcu");
    qdev_prop_set_bit(dev, "xburst2", ingenic_is_xburst2(info->soc));
    object_property_add_child(OBJECT(ims), "tcu", OBJECT(dev));
    sbd = SYS_BUS_DEVICE(dev);
    sysbus_realize_and_unref(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, TCU_BASE);
    sysbus_connect_irq(sbd, 0, ingenic_irq(ims, IRQ_TCU0));
    sysbus_connect_irq(sbd, 1, ingenic_irq(ims, IRQ_TCU1));
    sysbus_connect_irq(sbd, 2, ingenic_irq(ims, IRQ_TCU2));

    /* the RTC: INTC 32 on T10..T31, 3 on T41 and A1; T40 names no line */
    dev = qdev_new("ingenic-rtc");
    qdev_prop_set_bit(dev, "a1", info->soc == INGENIC_A1);
    sbd = SYS_BUS_DEVICE(dev);
    sysbus_realize_and_unref(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, info->rtc_base);
    if (!ingenic_is_xburst2(info->soc)) {
        sysbus_connect_irq(sbd, 0, ingenic_irq(ims, 32));
    } else if (info->soc != INGENIC_T40) {
        sysbus_connect_irq(sbd, 0, ingenic_irq(ims, 3));
    }

    /* GPIO */
    dev = gpio = qdev_new("ingenic-gpio");
    object_property_add_child(OBJECT(ims), "gpio", OBJECT(dev));
    qdev_prop_set_uint32(dev, "num-ports", info->gpio_ports);
    qdev_prop_set_uint32(dev, "stride", info->gpio_stride);
    qdev_prop_set_uint32(dev, "shadow", info->gpio_shadow);
    sbd = SYS_BUS_DEVICE(dev);
    sysbus_realize_and_unref(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, GPIO_BASE);
    for (i = 0; i < info->gpio_ports; i++) {
        /* A1's port D has no line; E takes GPIO3's, 14 (a1-irq.h) */
        if (info->nvr && i == 3) {
            continue;
        }
        sysbus_connect_irq(sbd, i, ingenic_irq(ims, IRQ_GPIO0 -
                                               (info->nvr && i == 4 ? 3 : i)));
    }

    /*
     * UARTs.  The console is UART1 on every board, so it takes the first
     * -serial; UART0 the second, then UART2 and up.  They transmit at the
     * line rate ("paced"): the 4.4 kernels' ingenic_uart.c stops its
     * transmitter from the interrupt without the port lock, racing the
     * other core's start, and an interrupt after every instant burst
     * leaves heavy console output stalled with data queued.
     */
    for (i = 0; i < info->num_uarts; i++) {
        int hd = i == 1 ? 0 : (i == 0 ? 1 : i);

        dev = qdev_new(TYPE_SERIAL_MM);
        qdev_prop_set_uint8(dev, "regshift", 2);
        /* EXTAL / 16: the divisor the drivers program is for 24 MHz */
        qdev_prop_set_uint32(dev, "baudbase", 24000000 / 16);
        qdev_prop_set_chr(dev, "chardev", serial_hd(hd));
        qdev_prop_set_bit(dev, "paced", true);
        qdev_prop_set_uint32(dev, "tx-fifo", 64);   /* ingenic_uart.c's */
        /*
         * The jz47xx UART: a 64-byte receive FIFO (triggers 1/16/32/60),
         * IER bit 4 the receive timeout's own enable (jz_uart.c's DMA
         * mode sets it without RDI), and the PDMA requests
         */
        qdev_prop_set_uint32(dev, "rx-fifo", 64);
        qdev_prop_set_bit(dev, "rtoie", true);
        qdev_prop_set_bit(dev, "dma-requests", true);
        uart[i] = dev;
        qdev_set_legacy_instance_id(dev, UART_BASE + i * 0x1000, 2);
        qdev_prop_set_uint8(dev, "endianness", DEVICE_LITTLE_ENDIAN);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        /* UART0..3 on 51..48; T41's UART4 / UART5 on 57 / 56 */
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ingenic_irq(ims, i < 4 ? IRQ_UART0 - i
                                                  : IRQ_UART4 + 4 - i));
        memory_region_add_subregion(sysmem, UART_BASE + i * 0x1000,
                                    sysbus_mmio_get_region(SYS_BUS_DEVICE(dev),
                                                           0));
        {
            MemoryRegion *ext = g_new(MemoryRegion, 1);

            memory_region_init_io(ext, OBJECT(ims), &ingenic_uart_ext_ops,
                                  ims->uart_ext[i], "ingenic.uart-ext", 0x20);
            memory_region_add_subregion(sysmem, UART_BASE + i * 0x1000 + 0x20,
                                        ext);
        }
    }

    /* I2C, the sensor's bus on I2C0, or where sensor-bus= puts it */
    sensor_bus = ims->sensor_bus >= 0 ? ims->sensor_bus : info->sensor_bus;
    if (sensor_bus >= info->num_i2c) {
        error_report("sensor-bus=%d: this SoC has I2C0..%d", sensor_bus,
                     info->num_i2c - 1);
        exit(1);
    }
    if (ims->sensor_bus >= 0 && info->sensor_gpio_sda) {
        /* T10 bit-bangs the sensor bus: there is no adapter to move it to */
        error_report("sensor-bus: this SoC's sensor is on GPIO I2C "
                     "(i2c-gpio), not an I2C adapter");
        exit(1);
    }
    if (ims->sensor_bus >= 0 &&
        ((info->sensor1_bus && sensor_bus == info->sensor1_bus - 1 &&
          ims->sensor1 && strcmp(ims->sensor1, "none")) ||
         (info->sensor2_bus && sensor_bus == info->sensor2_bus - 1 &&
          ims->sensor2 && strcmp(ims->sensor2, "none")))) {
        /* the same model twice on one adapter answers at one address */
        error_report("sensor-bus=%d: sensor1= or sensor2= is already on "
                     "I2C%d", sensor_bus, sensor_bus);
        exit(1);
    }
    for (i = 0; i < info->num_i2c; i++) {
        dev = i2c[i] = sysbus_create_simple("ingenic-i2c",
                                            I2C_BASE + i * 0x1000,
                                            ingenic_irq(ims, IRQ_I2C0 - i));
        if (i == sensor_bus && !info->sensor_gpio_sda && ims->sensor &&
            strcmp(ims->sensor, "none")) {
            ims->sensor_dev = image_sensor_create(I2C_BUS(qdev_get_child_bus(dev, "i2c")), ims->sensor);
        }
        /*
         * the second sensor: T40's on I2C3 through CSI1, T23's (the SDK's
         * gc2053s1, at 0x3f) on I2C0 beside the first (the SDK's samples)
         */
        if (info->sensor1_bus && i == info->sensor1_bus - 1 && ims->sensor1 &&
            strcmp(ims->sensor1, "none")) {
            ims->sensor1_dev = image_sensor_create(I2C_BUS(qdev_get_child_bus(dev, "i2c")), ims->sensor1);
        }
        /* and its third, on I2C0 through VIC2 (the kernel has I2C2 off) */
        if (info->sensor2_bus && i == info->sensor2_bus - 1 && ims->sensor2 &&
            strcmp(ims->sensor2, "none")) {
            ims->sensor2_dev = image_sensor_create(I2C_BUS(qdev_get_child_bus(dev, "i2c")), ims->sensor2);
        }
    }

    /*
     * T10's kernel bit-bangs the sensor bus (i2c-gpio, SDA PA12, SCL
     * PA13): QEMU's gpio_i2c on the pins, open-drain through the GPIO
     * model's "drive" outputs.
     */
    if (info->sensor_gpio_sda && ims->sensor && strcmp(ims->sensor, "none")) {
        int sda = info->sensor_gpio_sda;

        dev = sysbus_create_simple(TYPE_GPIO_I2C, -1, NULL);
        qdev_connect_gpio_out_named(gpio, "drive", sda,
                                    qdev_get_gpio_in(dev, 0));
        qdev_connect_gpio_out_named(gpio, "drive", sda + 1,
                                    qdev_get_gpio_in(dev, 1));
        qdev_connect_gpio_out(dev, 0, qdev_get_gpio_in(gpio, sda));
        ims->sensor_dev = image_sensor_create(I2C_BUS(qdev_get_child_bus(dev, "i2c")), ims->sensor);
    }

    /* the image pipeline: ISP core, VIC, MIPI CSI host and D-PHY */
    if (info->isp && !strcmp(info->isp, "apical")) {
        /* T10, T20, T30: the Apical core, the VIC, their interrupt block */
        dev = qdev_new("ingenic-isp-apical");
        /* T10's VIC has its control at 0x20 */
        qdev_prop_set_uint32(dev, "vic-ctrl",
                             info->soc == INGENIC_T10 ? 0x20 : 0);
        object_property_add_child(OBJECT(ims), "isp", OBJECT(dev));
        if (ims->sensor_dev) {
            /* the exposure the AE programs lights the picture */
            object_property_set_link(OBJECT(dev), "sensor",
                                     OBJECT(ims->sensor_dev), &error_abort);
        }
        sbd = SYS_BUS_DEVICE(dev);
        sysbus_realize_and_unref(sbd, &error_fatal);
        sysbus_mmio_map(sbd, 0, info->isp_base);
        sysbus_mmio_map(sbd, 1, info->vic_base);
        sysbus_mmio_map(sbd, 2, info->vic_base + 0x20000);
        sysbus_mmio_map(sbd, 3, info->csi_base);
        sysbus_connect_irq(sbd, 0, ingenic_irq(ims, IRQ_ISP));
        if (info->scaler_base) {
            /* T30: the frames come out of the scaler, on its own IRQ */
            dev = qdev_new("ingenic-isp");
            qdev_prop_set_string(dev, "soc", "t30");
            sbd = SYS_BUS_DEVICE(dev);
            sysbus_realize_and_unref(sbd, &error_fatal);
            sysbus_mmio_map(sbd, 0, info->scaler_base);
            sysbus_connect_irq(sbd, 0, ingenic_irq(ims, IRQ_SCALER_T30));
            /* the NCU (noise) and LDC (lens) units: storage */
            for (i = 0; i < 2; i++) {
                MemoryRegion *mr = g_new(MemoryRegion, 1);

                memory_region_init_ram(mr, NULL, i ? "ingenic.isp-ldc" :
                                       "ingenic.isp-ncu", 0x10000,
                                       &error_fatal);
                memory_region_add_subregion(sysmem, i ? 0x130A0000 :
                                            0x13090000, mr);
            }
        }
    } else if (info->isp) {
        dev = qdev_new("ingenic-isp");
        qdev_prop_set_string(dev, "soc", info->isp);
        object_property_add_child(OBJECT(ims), "isp", OBJECT(dev));
        if (ims->sensor_dev) {
            /* the exposure the AE programs lights the picture */
            object_property_set_link(OBJECT(dev), "sensor",
                                     OBJECT(ims->sensor_dev), &error_abort);
        }
        if (ims->sensor1_dev) {
            /* T40's second pipe: its own sensor and exposure */
            object_property_set_link(OBJECT(dev), "sensor1",
                                     OBJECT(ims->sensor1_dev), &error_abort);
        }
        if (ims->sensor2_dev) {
            object_property_set_link(OBJECT(dev), "sensor2",
                                     OBJECT(ims->sensor2_dev), &error_abort);
        }
        sbd = SYS_BUS_DEVICE(dev);
        sysbus_realize_and_unref(sbd, &error_fatal);
        sysbus_mmio_map(sbd, 0, info->isp_base);
        sysbus_mmio_map(sbd, 1, info->vic_base);
        if (info->csi_base) {
            sysbus_mmio_map(sbd, 2, info->csi_base);
            sysbus_mmio_map(sbd, 3, info->dphy_base);
        }
        if (info->soc == INGENIC_T41) {
            /* T41's scaler sits past the VIC, at core + 0xF0000 */
            sysbus_mmio_map(sbd, 4, info->isp_base + 0xF0000);
        }
        if (info->soc == INGENIC_T40) {
            /* VIC1 and VIC2, 64 KiB apart past VIC0, INTC 29 and 28 */
            sysbus_mmio_map(sbd, 5, info->vic_base + 0x10000);
            sysbus_mmio_map(sbd, 6, info->vic_base + 0x20000);
            sysbus_connect_irq(sbd, 2, ingenic_irq(ims, info->irq_vic - 1));
            sysbus_connect_irq(sbd, 3, ingenic_irq(ims, info->irq_vic - 2));
        }
        sysbus_connect_irq(sbd, 0, ingenic_irq(ims, info->irq_isp ?
                                               info->irq_isp : IRQ_ISP));
        sysbus_connect_irq(sbd, 1, ingenic_irq(ims, info->irq_vic ?
                                               info->irq_vic : IRQ_VIC));
        if (info->soc == INGENIC_T41 || info->soc == INGENIC_T23) {
            /*
             * the IVDC's registers (its store is RAM, above): T41's core
             * INTC source 13 (IRQ_IVDC: tx-isp's "isp-ivdc"; the device
             * tree's node names 0, which is jpeg0's), T23's INTC 38
             * (tx-isp-t23.ko's tx_isp_ivdc_resource: Linux IRQ 46); the ISP
             * tells it of each picture it writes into the store
             */
            DeviceState *ivdc = qdev_new("ingenic-ivdc");

            object_property_add_child(OBJECT(ims), "ivdc", OBJECT(ivdc));
            sysbus_realize_and_unref(SYS_BUS_DEVICE(ivdc), &error_fatal);
            sysbus_mmio_map(SYS_BUS_DEVICE(ivdc), 0, IVDC_BASE);
            sysbus_connect_irq(SYS_BUS_DEVICE(ivdc), 0,
                               ingenic_irq(ims, info->soc == INGENIC_T41 ?
                                           IRQ_IVDC_T41 : IRQ_IVDC_T23));
            qdev_connect_gpio_out_named(dev, "ivdc-frame", 0,
                                        qdev_get_gpio_in_named(ivdc,
                                                               "frame", 0));
        }
    }

    /*
     * T10's and T20's NCU (noise reduction before the VPU, 0x13090000):
     * jz_nvpu writes its registers and starts it with the VPU, polling
     * nothing (jz_ncu.h) -- storage, the picture passing un-denoised, as
     * on T30
     */
    if (info->soc == INGENIC_T10 || info->soc == INGENIC_T20) {
        MemoryRegion *ncu = g_new(MemoryRegion, 1);

        memory_region_init_ram(ncu, NULL, "ingenic.ncu", 0x10000,
                               &error_fatal);
        memory_region_add_subregion(sysmem, 0x13090000, ncu);
    }

    if (!info->nvr) {
        sysbus_create_simple("ingenic-ipu", IPU_BASE,
                             ingenic_irq(ims, IRQ_IPU));
    }

    if (ingenic_is_xburst2(info->soc) && !info->nvr) {
        sysbus_create_simple("ingenic-i2d", I2D_BASE,
                             ingenic_irq(ims, IRQ_I2D));
        sysbus_create_simple("ingenic-drawbox", DRAWBOX_BASE,
                             ingenic_irq(ims, IRQ_DRAWBOX));
    }

    /*
     * Sound: the PDMA, and the AIC with the internal codec, which request
     * it on lines 6 (play), 7 (record) and 5 (loop record).
     */
    pdma = qdev_new("ingenic-pdma");
    sbd = SYS_BUS_DEVICE(pdma);
    sysbus_realize_and_unref(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, PDMA_BASE);
    sysbus_connect_irq(sbd, 0, ingenic_irq(ims, IRQ_PDMA));
    /* UART n requests the PDMA on lines 0x14 - 2n (TX) and 0x15 - 2n (RX) */
    for (i = 0; i < ARRAY_SIZE(uart) && uart[i]; i++) {
        DeviceState *ser = DEVICE(object_resolve_path_component(
                                      OBJECT(uart[i]), "serial"));

        qdev_connect_gpio_out_named(ser, "drq-tx", 0,
            qdev_get_gpio_in_named(pdma, "drq", 0x14 - 2 * i));
        qdev_connect_gpio_out_named(ser, "drq-rx", 0,
            qdev_get_gpio_in_named(pdma, "drq", 0x15 - 2 * i));
    }
    /* I2C n on lines 0x24 + 2n (TX) and 0x25 + 2n (RX) */
    for (i = 0; i < info->num_i2c; i++) {
        qdev_connect_gpio_out_named(i2c[i], "drq-tx", 0,
            qdev_get_gpio_in_named(pdma, "drq", 0x24 + 2 * i));
        qdev_connect_gpio_out_named(i2c[i], "drq-rx", 0,
            qdev_get_gpio_in_named(pdma, "drq", 0x25 + 2 * i));
    }
    dev = qdev_new("ingenic-aic");
    switch (info->soc) {
    case INGENIC_T10: case INGENIC_T20: case INGENIC_T21: case INGENIC_T30:
        qdev_prop_set_string(dev, "codec", "t10");
        break;
    case INGENIC_T23: case INGENIC_T31:
        qdev_prop_set_string(dev, "codec", "t31");
        break;
    case INGENIC_T40:
        qdev_prop_set_string(dev, "codec", "t40");
        break;
    case INGENIC_T41:
        qdev_prop_set_string(dev, "codec", "t41");
        break;
    default:
        break;                      /* A1: no model of its codec's gains */
    }
    object_property_set_link(OBJECT(dev), "cpm", OBJECT(cpm), &error_fatal);
    if (ms->audiodev) {
        qdev_prop_set_string(dev, "audiodev", ms->audiodev);
    }
    object_property_add_child(OBJECT(ims), "aic", OBJECT(dev));
    sbd = SYS_BUS_DEVICE(dev);
    sysbus_realize_and_unref(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, AIC_BASE);
    /* A1's codec is at 0x10022000: AIC1 (HDMI) has 0x10021000 */
    sysbus_mmio_map(sbd, 1, info->nvr ? A1_CODEC_BASE : CODEC_BASE);
    sysbus_connect_irq(sbd, 0, ingenic_irq(ims, IRQ_AIC));
    qdev_connect_gpio_out_named(dev, "drq-tx", 0,
                                qdev_get_gpio_in_named(pdma, "drq", 6));
    qdev_connect_gpio_out_named(dev, "drq-rx", 0,
                                qdev_get_gpio_in_named(pdma, "drq", 7));
    qdev_connect_gpio_out_named(dev, "drq-loop", 0,
                                qdev_get_gpio_in_named(pdma, "drq", 5));
    if (info->nvr) {
        /* A1's AIC1: HDMI audio out (hdmi_audio.ko), INTC 0, request 4 */
        dev = qdev_new("ingenic-aic");
        qdev_prop_set_uint32(dev, "index", 1);
        object_property_set_link(OBJECT(dev), "cpm", OBJECT(cpm),
                                 &error_fatal);
        if (ms->audiodev) {
            qdev_prop_set_string(dev, "audiodev", ms->audiodev);
        }
        object_property_add_child(OBJECT(ims), "aic1", OBJECT(dev));
        sbd = SYS_BUS_DEVICE(dev);
        sysbus_realize_and_unref(sbd, &error_fatal);
        sysbus_mmio_map(sbd, 0, A1_AIC1_BASE);
        sysbus_connect_irq(sbd, 0, ingenic_irq(ims, IRQ_A1_AIC1));
        qdev_connect_gpio_out_named(dev, "drq-tx", 0,
                                    qdev_get_gpio_in_named(pdma, "drq", 4));
    }

    /*
     * The SPI masters, on PDMA lines 0x16 / 0x17 (SSI0) and 0x18 / 0x19
     * (SSI1); their buses "ssi0" / "ssi1" take -device SPI peripherals.
     */
    for (i = 0; i < 2; i++) {
        if (i && (info->soc == INGENIC_T10 || info->soc == INGENIC_T20 ||
                  info->soc == INGENIC_T23)) {
            break;
        }
        dev = ssi[i] = qdev_new("ingenic-ssi");
        qdev_prop_set_string(dev, "bus-name", i ? "ssi1" : "ssi0");
        qdev_prop_set_bit(dev, "a1", info->soc == INGENIC_A1);
        sbd = SYS_BUS_DEVICE(dev);
        sysbus_realize_and_unref(sbd, &error_fatal);
        sysbus_mmio_map(sbd, 0, i ? SSI1_BASE : SSI0_BASE);
        sysbus_connect_irq(sbd, 0, ingenic_irq(ims, i ? IRQ_SSI1 : IRQ_SSI0));
        qdev_connect_gpio_out_named(dev, "drq-tx", 0,
                                    qdev_get_gpio_in_named(pdma, "drq",
                                                           0x16 + 2 * i));
        qdev_connect_gpio_out_named(dev, "drq-rx", 0,
                                    qdev_get_gpio_in_named(pdma, "drq",
                                                           0x17 + 2 * i));
    }

    /*
     * motor=: the motor driver chips of the SDKs' samples -- ms41929 on
     * SSI0's CE (sample_motor3: VD on PB25, reset on PB26), ms32006 at
     * 0x10 on I2C1 (sample_motor_i2c); /machine/motor-chip
     */
    if (ims->motor && !strcmp(ims->motor, "ms41929") && ssi[0]) {
        DeviceState *m = qdev_new("ingenic-ms41929");

        object_property_add_child(OBJECT(ims), "motor-chip", OBJECT(m));
        qdev_prop_set_uint8(m, "cs", 0);
        qdev_realize_and_unref(m, qdev_get_child_bus(ssi[0], "ssi0"),
                               &error_fatal);
        qdev_connect_gpio_out_named(gpio, "drive", 32 + 25,
                                    qdev_get_gpio_in_named(m, "vd", 0));
        qdev_connect_gpio_out_named(gpio, "drive", 32 + 26,
                                    qdev_get_gpio_in_named(m, "reset", 0));
    } else if (ims->motor && !strcmp(ims->motor, "ms32006")) {
        I2CSlave *m = i2c_slave_new("ingenic-ms32006", 0x10);

        object_property_add_child(OBJECT(ims), "motor-chip", OBJECT(m));
        i2c_slave_realize_and_unref(m, I2C_BUS(qdev_get_child_bus(
                                    i2c[info->num_i2c > 1 ? 1 : 0], "i2c")),
                                    &error_fatal);
    } else if (ims->motor && strcmp(ims->motor, "none")) {
        error_report("ingenic: motor=%s: ms41929, ms32006 or none",
                     ims->motor);
        exit(1);
    }

    /* T41's digital microphones: its audio system's own DMA, not the PDMA */
    if (info->soc == INGENIC_T41) {
        dev = qdev_new("ingenic-asdmic");
        object_property_add_child(OBJECT(ims), "dmic", OBJECT(dev));
        sbd = SYS_BUS_DEVICE(dev);
        sysbus_realize_and_unref(sbd, &error_fatal);
        sysbus_mmio_map(sbd, 0, ASDMIC_BASE);
        sysbus_connect_irq(sbd, 0, ingenic_irq(ims, IRQ_ASDMIC));
    }

    /*
     * The digital microphones: T31 and T40 at 0x10034000, INTC 12, request
     * line 13; T10/T20 at 0x10022000, INTC 0, and T30 at 0x10023000, INTC
     * 40, both on request line 0x21 (the T30 kernel's JZDMA_REQ_DMIC_RX,
     * the slot T10/T20's lists call PCM0) -- the same block (the T30 SDK's
     * oss2 dmic_hal.h), its driver behind CONFIG_JZ_TS_DMIC on all of them
     */
    {
        hwaddr base = 0;
        int irq = 0, drq = 0;

        switch (info->soc) {
        case INGENIC_T31: case INGENIC_T40:
            base = DMIC_BASE, irq = IRQ_DMIC, drq = 13;
            break;
        case INGENIC_T10: case INGENIC_T20:
            base = 0x10022000, irq = 0, drq = 0x21;
            break;
        case INGENIC_T30:
            base = 0x10023000, irq = 40, drq = 0x21;
            break;
        default:
            break;
        }
        if (base) {
            dev = qdev_new("ingenic-dmic");
            object_property_add_child(OBJECT(ims), "dmic", OBJECT(dev));
            sbd = SYS_BUS_DEVICE(dev);
            sysbus_realize_and_unref(sbd, &error_fatal);
            sysbus_mmio_map(sbd, 0, base);
            sysbus_connect_irq(sbd, 0, ingenic_irq(ims, irq));
            qdev_connect_gpio_out_named(dev, "drq", 0,
                                        qdev_get_gpio_in_named(pdma, "drq",
                                                               drq));
        }
    }

    if (!info->nvr) {
        dev = qdev_new("ingenic-sadc");
        object_property_add_child(OBJECT(ims), "sadc", OBJECT(dev));
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, SADC_BASE);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ingenic_irq(ims, IRQ_SADC));
        qdev_connect_gpio_out_named(dev, "drq", 0,
                                    qdev_get_gpio_in_named(pdma, "drq", 9));
    }

    /* T41's and A1's PWM controller: /machine/pwm */
    if (info->soc == INGENIC_T41 || info->soc == INGENIC_A1) {
        dev = qdev_new("ingenic-pwm");
        qdev_prop_set_bit(dev, "a1", info->soc == INGENIC_A1);
        object_property_add_child(OBJECT(ims), "pwm", OBJECT(dev));
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, PWM_BASE);
    }

    /* T40's and T41's bus monitor: /machine/monitor */
    if (ingenic_is_xburst2(info->soc)) {
        dev = qdev_new("ingenic-monitor");
        object_property_add_child(OBJECT(ims), "monitor", OBJECT(dev));
        sbd = SYS_BUS_DEVICE(dev);
        sysbus_realize_and_unref(sbd, &error_fatal);
        sysbus_mmio_map(sbd, 0, MONITOR_BASE);
        sysbus_connect_irq(sbd, 0, ingenic_irq(ims, IRQ_MONITOR));
    }

    /* T41's video output (BT.656 / BT.1120): /machine/vo, the display */
    if (info->soc == INGENIC_T41) {
        dev = qdev_new("ingenic-vo");
        object_property_add_child(OBJECT(ims), "vo", OBJECT(dev));
        sbd = SYS_BUS_DEVICE(dev);
        sysbus_realize_and_unref(sbd, &error_fatal);
        sysbus_mmio_map(sbd, 0, VO_BASE);
        sysbus_connect_irq(sbd, 0, ingenic_irq(ims, IRQ_VO));
    }

    /* the LCD controller (fb_v12's DPU): /machine/dpu; not on A1 */
    if (ingenic_is_xburst2(info->soc) && !info->nvr) {
        dev = qdev_new("ingenic-dpu");
        dev->id = g_strdup("dpu");      /* screendump device=dpu */
        object_property_add_child(OBJECT(ims), "dpu", OBJECT(dev));
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, DPU_BASE);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, ingenic_irq(ims, IRQ_LCD));
    }

    /*
     * The XBurst1 parts' LCDC at the same address (jz_fb_v14, jz-fb):
     * T21, T23, T31 on INTC 31, T30 on 5; /machine/lcdc, display "lcdc"
     */
    if (info->soc == INGENIC_T21 || info->soc == INGENIC_T23 ||
        info->soc == INGENIC_T30 || info->soc == INGENIC_T31) {
        dev = qdev_new("ingenic-lcdc");
        dev->id = g_strdup("lcdc");
        object_property_add_child(OBJECT(ims), "lcdc", OBJECT(dev));
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, DPU_BASE);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ingenic_irq(ims, info->soc == INGENIC_T30 ? 5 : 31));
    }

    /* T40's BSCALER, the NNA's image engine: /machine/bscaler */
    if (info->soc == INGENIC_T40) {
        dev = qdev_new("ingenic-bscaler");
        object_property_add_child(OBJECT(ims), "bscaler", OBJECT(dev));
        sbd = SYS_BUS_DEVICE(dev);
        sysbus_realize_and_unref(sbd, &error_fatal);
        sysbus_mmio_map(sbd, 0, BSCALER_BASE);
        sysbus_connect_irq(sbd, 0, ingenic_irq(ims, IRQ_BSCALER_T));
        sysbus_connect_irq(sbd, 1, ingenic_irq(ims, IRQ_BSCALER_C));
    }

    /*
     * T41's AIP, the NNA's image pre-processor: the kernel driver maps it
     * at 0x12B00000, libaip and its chains at 0x13090000
     */
    if (info->soc == INGENIC_T41) {
        MemoryRegion *mr = g_new(MemoryRegion, 1);

        dev = qdev_new("ingenic-aip");
        object_property_add_child(OBJECT(ims), "aip", OBJECT(dev));
        sbd = SYS_BUS_DEVICE(dev);
        sysbus_realize_and_unref(sbd, &error_fatal);
        sysbus_mmio_map(sbd, 0, AIP_BASE);
        memory_region_init_alias(mr, OBJECT(dev), "ingenic-aip.alias",
                                 sysbus_mmio_get_region(sbd, 0), 0, 0x1000);
        memory_region_add_subregion(sysmem, AIP_ALIAS, mr);
        sysbus_connect_irq(sbd, 0, ingenic_irq(ims, IRQ_AIP_T));
        sysbus_connect_irq(sbd, 1, ingenic_irq(ims, IRQ_AIP_F));
        sysbus_connect_irq(sbd, 2, ingenic_irq(ims, IRQ_AIP_P));
    }

    /*
     * The security blocks: AES and DES (on PDMA lines 0x2E / 0x2F) on
     * every part; HASH and the DTRNG from T21 on; RSA (polled) on T23,
     * T31, T40 and T41.
     */
    sysbus_create_simple("ingenic-aes", AES_BASE, ingenic_irq(ims, IRQ_AES));
    dev = sysbus_create_simple("ingenic-des", DES_BASE, NULL);
    qdev_connect_gpio_out_named(dev, "drq-tx", 0,
                                qdev_get_gpio_in_named(pdma, "drq", 0x2E));
    qdev_connect_gpio_out_named(dev, "drq-rx", 0,
                                qdev_get_gpio_in_named(pdma, "drq", 0x2F));
    if (info->soc != INGENIC_T10 && info->soc != INGENIC_T20 &&
        info->soc != INGENIC_T30) {
        sysbus_create_simple("ingenic-hash", HASH_BASE,
                             ingenic_irq(ims, IRQ_HASH));
        dev = qdev_new("ingenic-dtrng");
        qdev_prop_set_bit(dev, "a1", info->soc == INGENIC_A1);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, DTRNG_BASE);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           ingenic_irq(ims, IRQ_DTRNG));
        if (info->soc != INGENIC_T21) {
            sysbus_create_simple("ingenic-rsa", RSA_BASE, NULL);
        }
    }

    /*
     * The OTG PHY's registers (byte-wide tuning bits the kernels set:
     * cpm_usb.c, phy-ingenic-inno.c); nothing is polled, so storage.
     */
    usbphy = g_new(MemoryRegion, 1);
    memory_region_init_ram(usbphy, NULL, "ingenic.usbphy", 0x1000,
                           &error_fatal);
    memory_region_add_subregion(sysmem, USBPHY_BASE, usbphy);

    dev = qdev_new("ingenic-efuse");
    object_property_add_child(OBJECT(ims), "efuse", OBJECT(dev));
    /* the chip ID's first word: the SoC ID, unless -global set one */
    if (!object_property_get_uint(OBJECT(dev), "chipid0", NULL)) {
        qdev_prop_set_uint32(dev, "chipid0", soc_id);
    }
    qdev_prop_set_uint32(dev, ingenic_is_xburst2(info->soc) ?
                         "subsoctype2" : "subsoctype1",
                         (uint32_t)var->code << 16);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, EFUSE_BASE);

    /* the AHB0 arbiter, with the SoC ID */
    dev = qdev_new("ingenic-harb");
    qdev_prop_set_uint32(dev, "soc-id", soc_id);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, HARB0_BASE);

    /*
     * The AVPU (Allegro) encoder of T31, T40 and T41: avpu.ko's own
     * platform device, registers from 0x8000 in the block (from 0 on T41)
     */
    if (info->soc == INGENIC_T31 || info->soc == INGENIC_T40 ||
        info->soc == INGENIC_T41) {
        const bool t41 = info->soc == INGENIC_T41;

        dev = qdev_new("ingenic-avpu");
        qdev_prop_set_uint32(dev, "reg-base", t41 ? 0 : 0x8000);
        /* T41's core is the next generation: core pages, 4 KiB entries */
        qdev_prop_set_uint8(dev, "gen", t41 ? 2 : 1);
        qdev_prop_set_uint32(dev, "hw-id", t41 ? 0x71000260 :
                             info->soc == INGENIC_T40 ? 0x72000760 :
                             0x72000460);
        sbd = SYS_BUS_DEVICE(dev);
        sysbus_realize_and_unref(sbd, &error_fatal);
        sysbus_mmio_map(sbd, 0, t41 ? AVPU_BASE_T41 : AVPU_BASE);
        sysbus_connect_irq(sbd, 0, ingenic_irq(ims, IRQ_AVPU));
    }

    /*
     * USB: the DWC2 OTG core, host mode (QEMU's Raspberry Pi model).  The
     * cameras' ID pin makes it an A-device -- the kernels' dwc2 starts the
     * host only from the connector ID change it reports (otg-a-device) --
     * and it has 16 host channels, which that driver uses in turn without
     * asking GHWCFG2 (MAX_EPS_CHANNELS); with 8, every ninth transfer of a
     * USB device went nowhere and enumeration never finished
     */
    for (i = 0; i < (info->nvr ? 3 : 1); i++) {
        static const hwaddr a1_otg[] = { 0x13600000, 0x13640000, 0x13680000 };
        static const int a1_otg_irq[] = { 21, 28, 29 };

        dev = qdev_new("dwc2-usb");
        object_property_add_const_link(OBJECT(dev), "dma-mr", OBJECT(sysmem));
        qdev_prop_set_bit(dev, "otg-a-device", true);
        qdev_prop_set_uint32(dev, "host-channels", 16);
        sbd = SYS_BUS_DEVICE(dev);
        sysbus_realize_and_unref(sbd, &error_fatal);
        sysbus_mmio_map(sbd, 0, info->nvr ? a1_otg[i] : OTG_BASE);
        sysbus_connect_irq(sbd, 0, ingenic_irq(ims, info->nvr ? a1_otg_irq[i]
                                                              : IRQ_OTG));
    }

    if (info->nvr) {
        ingenic_a1_ethernet(ims);
        ingenic_a1_video(ims);
        ingenic_a1_sata(ims);
    } else {
        ingenic_gmac_create(ims, gpio);
    }

    ingenic_vpu_create(ims, cpm, info->soc);

    /* DDR controller and PHY */
    dev = qdev_new("ingenic-ddr");
    qdev_prop_set_uint32(dev, "soc", info->soc);
    sbd = SYS_BUS_DEVICE(dev);
    sysbus_realize_and_unref(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, DDR_PHY_BASE);
    sysbus_mmio_map(sbd, 1, DDRC_BASE);

    /* SFC + NOR */
    ims->sfc = qdev_new("ingenic-sfc");
    qdev_prop_set_uint32(ims->sfc, "version", info->sfc_version);
    sbd = SYS_BUS_DEVICE(ims->sfc);
    sysbus_realize_and_unref(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, SFC_BASE);
    sysbus_connect_irq(sbd, 0, ingenic_irq(ims, IRQ_SFC));
    if (info->has_sfc1) {
        ims->sfc1 = qdev_new("ingenic-sfc");
        qdev_prop_set_uint32(ims->sfc1, "version", info->sfc_version);
        sbd = SYS_BUS_DEVICE(ims->sfc1);
        sysbus_realize_and_unref(sbd, &error_fatal);
        sysbus_mmio_map(sbd, 0, SFC1_BASE);
        sysbus_connect_irq(sbd, 0, ingenic_irq(ims, info->irq_sfc1 ?
                                               info->irq_sfc1 : IRQ_SFC1));
    }
    ingenic_create_flash(ims);

    if (ingenic_is_xburst2(info->soc)) {
        /* MSC0/1 are SDHCI 3.0 hosts on XBurst2 (sdhci-ingenic) */
        for (i = 0; i < 2; i++) {
            DriveInfo *di = drive_get(IF_SD, 0, i);

            dev = qdev_new(TYPE_SYSBUS_SDHCI);
            qdev_prop_set_uint8(dev, "sd-spec-version", 3);
            qdev_prop_set_uint64(dev, "capareg", 0x057834b4);
            sbd = SYS_BUS_DEVICE(dev);
            sysbus_realize_and_unref(sbd, &error_fatal);
            sysbus_mmio_map(sbd, 0, i ? SDHCI1_BASE : SDHCI0_BASE);
            sysbus_connect_irq(sbd, 0, ingenic_irq(ims, i ? IRQ_MSC1 :
                                                   IRQ_MSC0));
            if (di) {
                DeviceState *card = qdev_new(TYPE_SD_CARD);

                qdev_prop_set_drive_err(card, "drive",
                                        blk_by_legacy_dinfo(di),
                                        &error_fatal);
                qdev_realize_and_unref(card, qdev_get_child_bus(dev, "sd-bus"),
                                       &error_fatal);
                if (i == 0 && info->nvr) {
                    /* the A1 boards' card detect, PC11, low with a card */
                    qemu_irq_lower(qdev_get_gpio_in(gpio, 2 * 32 + 11));
                }
            } else if (i == 1 && ingenic_has_wifi(ims)) {
                /* the SDIO Wi-Fi chip on MSC1, as on the XBurst1 parts */
                ingenic_wifi_card(ims, dev);
            }
        }
    } else {
        /*
         * MSC0/1, the jzmmc hosts; MSC0's card detect is a GPIO the host
         * drives as QEMU inserts or ejects the card (-drive if=sd,index=0)
         */
        for (i = 0; i < 2; i++) {
            DriveInfo *di = drive_get(IF_SD, 0, i);

            dev = qdev_new("ingenic-msc");
            sbd = SYS_BUS_DEVICE(dev);
            sysbus_realize_and_unref(sbd, &error_fatal);
            sysbus_mmio_map(sbd, 0, i ? MSC1_BASE : MSC0_BASE);
            sysbus_connect_irq(sbd, 0, ingenic_irq(ims, i ? IRQ_MSC1 :
                                                   IRQ_MSC0));
            if (i == 0) {
                int cd = ims->msc0_cd >= 0 ? ims->msc0_cd : info->msc0_cd;

                if (cd >= info->gpio_ports * 32) {
                    error_report("msc0-cd=%d: out of GPIO range (0..%d)",
                                 cd, info->gpio_ports * 32 - 1);
                    exit(1);
                }
                qdev_connect_gpio_out_named(dev, "cd", 0,
                        qdev_get_gpio_in(gpio, cd));
            }
            if (di) {
                DeviceState *card = qdev_new(TYPE_SD_CARD);

                qdev_prop_set_drive_err(card, "drive",
                                        blk_by_legacy_dinfo(di), &error_fatal);
                qdev_realize_and_unref(card, qdev_get_child_bus(dev, "sd-bus"),
                                       &error_fatal);
            } else if (i == 1 && ingenic_has_wifi(ims)) {
                /* an SDIO Wi-Fi chip on MSC1 (the camera boards' slot) */
                ingenic_wifi_card(ims, dev);
            }
        }
    }

    if (ms->kernel_filename) {
        ingenic_kernel_boot(ims);
    } else if (ims->flash_file && ims->nand) {
        ingenic_nand_boot(ims);
    } else if (ims->flash_file) {
        ingenic_flash_boot(ims);
    } else if (!qtest_enabled()) {
        error_report("ingenic: nothing to boot: give -kernel or "
                     "-machine %s,flash-file=<image>", info->name);
        exit(1);
    }
}

static char *ingenic_get_flash_file(Object *obj, Error **errp)
{
    return g_strdup(INGENIC_MACHINE(obj)->flash_file);
}

static void ingenic_set_flash_file(Object *obj, const char *value,
                                   Error **errp)
{
    IngenicMachineState *ims = INGENIC_MACHINE(obj);

    g_free(ims->flash_file);
    ims->flash_file = g_strdup(value);
}

static char *ingenic_get_flash_type(Object *obj, Error **errp)
{
    return g_strdup(INGENIC_MACHINE(obj)->flash_type);
}

static void ingenic_set_flash_type(Object *obj, const char *value,
                                   Error **errp)
{
    IngenicMachineState *ims = INGENIC_MACHINE(obj);

    g_free(ims->flash_type);
    ims->flash_type = g_strdup(value);
}

static char *ingenic_get_variant(Object *obj, Error **errp)
{
    return g_strdup(INGENIC_MACHINE(obj)->variant);
}

static void ingenic_set_variant(Object *obj, const char *value, Error **errp)
{
    IngenicMachineState *ims = INGENIC_MACHINE(obj);

    g_free(ims->variant);
    ims->variant = g_strdup(value);
}

static char *ingenic_get_sensor(Object *obj, Error **errp)
{
    return g_strdup(INGENIC_MACHINE(obj)->sensor);
}

static void ingenic_set_sensor(Object *obj, const char *value, Error **errp)
{
    IngenicMachineState *ims = INGENIC_MACHINE(obj);

    g_free(ims->sensor);
    ims->sensor = g_strdup(value);
}

static void ingenic_machine_instance_init(Object *obj)
{
    IngenicMachineState *ims = INGENIC_MACHINE(obj);

    ims->sensor_bus = -1;
    ims->msc0_cd = -1;
    ims->auto_mem = true;
}

static char *ingenic_get_msc0_cd(Object *obj, Error **errp)
{
    return g_strdup_printf("%d", INGENIC_MACHINE(obj)->msc0_cd);
}

static void ingenic_set_msc0_cd(Object *obj, const char *value, Error **errp)
{
    int cd;

    if (qemu_strtoi(value, NULL, 0, &cd) < 0 || cd < -1) {
        error_setg(errp, "msc0-cd: -1 or a GPIO number (port * 32 + pin)");
        return;
    }
    INGENIC_MACHINE(obj)->msc0_cd = cd;
}

static bool ingenic_get_auto_mem(Object *obj, Error **errp)
{
    return INGENIC_MACHINE(obj)->auto_mem;
}

static void ingenic_set_auto_mem(Object *obj, bool value, Error **errp)
{
    INGENIC_MACHINE(obj)->auto_mem = value;
}

static char *ingenic_get_sensor_bus(Object *obj, Error **errp)
{
    return g_strdup_printf("%d", INGENIC_MACHINE(obj)->sensor_bus);
}

static void ingenic_set_sensor_bus(Object *obj, const char *value,
                                   Error **errp)
{
    int bus;

    if (qemu_strtoi(value, NULL, 0, &bus) < 0 || bus < -1) {
        error_setg(errp, "sensor-bus: -1 or an I2C adapter number");
        return;
    }
    INGENIC_MACHINE(obj)->sensor_bus = bus;
}

static char *ingenic_get_sensor1(Object *obj, Error **errp)
{
    return g_strdup(INGENIC_MACHINE(obj)->sensor1);
}

static void ingenic_set_sensor1(Object *obj, const char *value, Error **errp)
{
    IngenicMachineState *ims = INGENIC_MACHINE(obj);

    g_free(ims->sensor1);
    ims->sensor1 = g_strdup(value);
}

static char *ingenic_get_sensor2(Object *obj, Error **errp)
{
    return g_strdup(INGENIC_MACHINE(obj)->sensor2);
}

static void ingenic_set_sensor2(Object *obj, const char *value, Error **errp)
{
    IngenicMachineState *ims = INGENIC_MACHINE(obj);

    g_free(ims->sensor2);
    ims->sensor2 = g_strdup(value);
}

static char *ingenic_get_motor(Object *obj, Error **errp)
{
    return g_strdup(INGENIC_MACHINE(obj)->motor);
}

static void ingenic_set_motor(Object *obj, const char *value, Error **errp)
{
    IngenicMachineState *ims = INGENIC_MACHINE(obj);

    g_free(ims->motor);
    ims->motor = g_strdup(value);
}

static char *ingenic_get_wifi(Object *obj, Error **errp)
{
    return g_strdup(INGENIC_MACHINE(obj)->wifi);
}

static void ingenic_set_wifi(Object *obj, const char *value, Error **errp)
{
    IngenicMachineState *ims = INGENIC_MACHINE(obj);

    g_free(ims->wifi);
    ims->wifi = g_strdup(value);
}

static char *ingenic_get_wifi_ssid(Object *obj, Error **errp)
{
    return g_strdup(INGENIC_MACHINE(obj)->wifi_ssid);
}

static void ingenic_set_wifi_ssid(Object *obj, const char *value,
                                  Error **errp)
{
    IngenicMachineState *ims = INGENIC_MACHINE(obj);

    g_free(ims->wifi_ssid);
    ims->wifi_ssid = g_strdup(value);
}

static char *ingenic_get_wifi_psk(Object *obj, Error **errp)
{
    return g_strdup(INGENIC_MACHINE(obj)->wifi_psk);
}

static void ingenic_set_wifi_psk(Object *obj, const char *value, Error **errp)
{
    IngenicMachineState *ims = INGENIC_MACHINE(obj);

    g_free(ims->wifi_psk);
    ims->wifi_psk = g_strdup(value);
}

static void ingenic_machine_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->default_ram_id = "ingenic.ram";
    mc->ignore_memory_transaction_failures = true;
    machine_add_audiodev_property(mc);
    object_class_property_add_str(oc, "flash-file",
        ingenic_get_flash_file, ingenic_set_flash_file);
    object_class_property_set_description(oc, "flash-file",
        "SPI NOR image (SPL header at 0, U-Boot at 0x6800) or SPI NAND "
        "image (128/256 MiB of page data, or pages with their OOB); booted "
        "without -kernel, and erases and programs are written back");
    object_class_property_add_str(oc, "flash-type",
        ingenic_get_flash_type, ingenic_set_flash_type);
    object_class_property_set_description(oc, "flash-type",
        "flash part: an m25p80 NOR, default by size w25q64 (8 MiB), "
        "mx25l12805d (16 MiB), w25q256 (32 MiB), zb25vq64 (8 MiB), "
        "zb25vq128 (16 MiB); or a SPI NAND, w25n01gv (128/132 MiB), "
        "gd5f1gq4ub (136 MiB), gd5f2gq4ub (256/272 MiB), mx35lf2ge4ab "
        "(264 MiB); gd5f1gq5ue (136 MiB) by name only");
    object_class_property_add_str(oc, "variant",
        ingenic_get_variant, ingenic_set_variant);
    object_class_property_set_description(oc, "variant",
        "the grade within the family the SoC reports in CPPSR and the "
        "EFUSE (e.g. t31x, t40xp, t41lq); DRAM is still -m");
    object_class_property_add_str(oc, "msc0-cd",
        ingenic_get_msc0_cd, ingenic_set_msc0_cd);
    object_class_property_set_description(oc, "msc0-cd",
        "MSC0 card-detect GPIO (port * 32 + pin, e.g. 61 for PB29); "
        "-1 (default) uses the SoC's reference pin");
    object_class_property_add_bool(oc, "auto-mem",
        ingenic_get_auto_mem, ingenic_set_auto_mem);
    object_class_property_set_description(oc, "auto-mem",
        "-kernel: append OpenIPC mem=/rmem= when absent from -append "
        "(default on; off lets the DTB memory node size RAM)");
    object_class_property_add_str(oc, "sensor-bus",
        ingenic_get_sensor_bus, ingenic_set_sensor_bus);
    object_class_property_set_description(oc, "sensor-bus",
        "the I2C adapter sensor= sits on, for boards wired unlike the SoC's "
        "reference design (OpenIPC/firmware#1884); -1 (default) keeps the "
        "SoC's own (I2C0, or I2C1 on T40)");
    object_class_property_add_str(oc, "sensor",
        ingenic_get_sensor, ingenic_set_sensor);
    object_class_property_set_description(oc, "sensor",
        "image sensor on the sensor I2C bus: none (default), gc2053, "
        "gc2083, gc1084, gc4653, gc4663, sc2336, sc2335, sc1a4t, sc1a4ts1, "
        "sc2336p, sc2336ps1, sc2337p, sc2337ps1, jxf37, jxf22, jxf23, "
        "jxq03, jxk05, ov2735b, ov2735");
    object_class_property_add_str(oc, "sensor1",
        ingenic_get_sensor1, ingenic_set_sensor1);
    object_class_property_set_description(oc, "sensor1",
        "T23: second image sensor on I2C0 (MIPI port 1); T40: second image "
        "sensor on I2C3 (CSI1, the second pipe); the same names as sensor=");
    object_class_property_add_str(oc, "sensor2",
        ingenic_get_sensor2, ingenic_set_sensor2);
    object_class_property_set_description(oc, "sensor2",
        "T40: a third image sensor, on I2C0 (VIC2); the same names as "
        "sensor=");
    object_class_property_add_str(oc, "motor",
        ingenic_get_motor, ingenic_set_motor);
    object_class_property_set_description(oc, "motor",
        "A motor driver chip: ms41929 (SSI0, VD PB25, reset PB26), "
        "ms32006 (I2C1 at 0x10) or none");
    object_class_property_add_str(oc, "wifi",
        ingenic_get_wifi, ingenic_set_wifi);
    object_class_property_set_description(oc, "wifi",
        "an SDIO Wi-Fi chip on MSC1: none (default), atbm (AltoBeam "
        "ATBM6031) or atbm6441 (the IoT-mode ATBM6441, associated on its "
        "own); give it a -nic and the guest's driver brings up wlan0");
    object_class_property_add_str(oc, "wifi-ssid",
        ingenic_get_wifi_ssid, ingenic_set_wifi_ssid);
    object_class_property_set_description(oc, "wifi-ssid",
        "the SSID the wifi= chip's emulated access point offers "
        "(default OpenIPC)");
    object_class_property_add_str(oc, "wifi-psk",
        ingenic_get_wifi_psk, ingenic_set_wifi_psk);
    object_class_property_set_description(oc, "wifi-psk",
        "a WPA2-PSK passphrase (8..63 characters) for that access point; "
        "without it the network is open");
}

static void ingenic_soc_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);
    const IngenicSocInfo *info = data;

    INGENIC_MACHINE_CLASS(oc)->info = info;
    mc->desc = info->desc;
    mc->init = ingenic_init;
    mc->default_cpu_type = info->cpu;
    mc->default_ram_size = info->ram_default;
    mc->max_cpus = info->max_cpus;
    mc->default_cpus = info->max_cpus;
}

static const IngenicSocInfo ingenic_socs[] = {
    {
        .name = "t10", .desc = "Ingenic T10 (XBurst1)",
        .soc = INGENIC_T10, .cpu = MIPS_CPU_TYPE_NAME("XBurst1"),
        .ram_default = 64 * MiB, .num_uarts = 3,
        .gpio_ports = 6, .gpio_stride = 0x100, .gpio_shadow = 0xF00,
        .sfc_version = 1, .mtd_id = "jz_sfc", .nand_mtd_id = "sfc_nand",
        .rtc_base = RTC_BASE, .max_cpus = 1, .num_i2c = 2,
        .soc_id = 0x10005003, .prid = 0, .l1_kib = 0,
        .sensor_gpio_sda = 12,
        .msc0_cd = 32 + 27, .isp = "apical", .isp_base = 0x13380000,
        .vic_base = 0x13300000, .csi_base = 0x10040000,
    }, {
        .name = "t20", .desc = "Ingenic T20 (XBurst1)",
        .soc = INGENIC_T20, .cpu = MIPS_CPU_TYPE_NAME("XBurst1"),
        .ram_default = 64 * MiB, .num_uarts = 3,
        .gpio_ports = 6, .gpio_stride = 0x100, .gpio_shadow = 0xF00,
        .sfc_version = 1, .mtd_id = "jz_sfc", .nand_mtd_id = "sfc_nand",
        .rtc_base = RTC_BASE, .max_cpus = 1, .num_i2c = 2,
        .soc_id = 0x12000002, .prid = 0x00d00101, .l1_kib = 0,
        .msc0_cd = 32 + 27, .isp = "apical", .isp_base = 0x13380000,
        .vic_base = 0x13300000, .csi_base = 0x10040000,
    }, {
        .name = "t21", .desc = "Ingenic T21 (XBurst1)",
        .soc = INGENIC_T21, .cpu = MIPS_CPU_TYPE_NAME("XBurst1"),
        .ram_default = 64 * MiB, .num_uarts = 3,
        .gpio_ports = 4, .gpio_stride = 0x1000, .gpio_shadow = 0x7000,
        .sfc_version = 1, .mtd_id = "jz_sfc", .nand_mtd_id = "sfc_nand",
        .rtc_base = RTC_BASE, .max_cpus = 1, .num_i2c = 2,
        .soc_id = 0x10021003, .prid = 0, .l1_kib = 16,
        .msc0_cd = 32 + 20, .isp = "t21", .isp_base = ISP_BASE,
        .vic_base = 0x13310000,
    }, {
        .name = "t23", .desc = "Ingenic T23 (XBurst1)",
        .soc = INGENIC_T23, .cpu = MIPS_CPU_TYPE_NAME("XBurst1"),
        .ram_default = 64 * MiB, .num_uarts = 3,
        .gpio_ports = 4, .gpio_stride = 0x1000, .gpio_shadow = 0x7000,
        .sfc_version = 1, .mtd_id = "jz_sfc", .nand_mtd_id = "sfc_nand",
        .rtc_base = RTC_BASE, .max_cpus = 1, .num_i2c = 3,
        .soc_id = 0x10023003, .prid = 0, .l1_kib = 16,
        .msc0_cd = 32 + 27, .isp = "t23", .isp_base = ISP_BASE,
        .vic_base = VIC_BASE, .csi_base = CSI_BASE, .dphy_base = DPHY_BASE,
        .sensor1_bus = 1,
    }, {
        .name = "t30", .desc = "Ingenic T30 (XBurst1)",
        .soc = INGENIC_T30, .cpu = MIPS_CPU_TYPE_NAME("XBurst1"),
        .ram_default = 64 * MiB, .num_uarts = 3,
        .gpio_ports = 4, .gpio_stride = 0x1000, .gpio_shadow = 0x7000,
        .sfc_version = 1, .mtd_id = "jz_sfc", .nand_mtd_id = "sfc_nand",
        .rtc_base = RTC_BASE, .max_cpus = 1, .num_i2c = 3,
        .soc_id = 0x10030005, .prid = 0, .l1_kib = 0,
        .msc0_cd = 32 + 27, .isp = "apical", .isp_base = 0x13380000,
        .vic_base = 0x13300000, .csi_base = 0x10040000,
        .scaler_base = 0x130B0000,
    }, {
        .name = "t31", .desc = "Ingenic T31 (XBurst1)",
        .soc = INGENIC_T31, .cpu = MIPS_CPU_TYPE_NAME("XBurst1"),
        .ram_default = 64 * MiB, .num_uarts = 3,
        .gpio_ports = 4, .gpio_stride = 0x1000, .gpio_shadow = 0x7000,
        .sfc_version = 1, .mtd_id = "jz_sfc", .nand_mtd_id = "sfc_nand",
        .rtc_base = RTC_BASE, .max_cpus = 1, .num_i2c = 2,
        .soc_id = 0x10031003, .prid = 0, .l1_kib = 0,
        .msc0_cd = 32 + 27, .isp = "t31", .isp_base = ISP_BASE,
        .vic_base = VIC_BASE, .csi_base = CSI_BASE, .dphy_base = DPHY_BASE,
    }, {
        .name = "t40", .desc = "Ingenic T40 (XBurst2, 2 cores)",
        .soc = INGENIC_T40, .cpu = MIPS_CPU_TYPE_NAME("XBurst2"),
        .ram_default = 128 * MiB, .num_uarts = 4,
        .gpio_ports = 4, .gpio_stride = 0x1000, .gpio_shadow = 0x7000,
        .sfc_version = 2, .mtd_id = "jz_sfc", .nand_mtd_id = "sfc_nand",
        .rtc_base = 0x132A0000, .max_cpus = 2, .num_i2c = 4,
        .soc_id = 0x10040003, .prid = 0, .l1_kib = 0,
        .sensor_bus = 1, .sensor1_bus = 4, .sensor2_bus = 1,
        /* VIC0 of three; CSI0 (the one a single sensor uses) */
        .isp = "t40", .isp_base = ISP_BASE, .vic_base = 0x13380000,
        .csi_base = 0x10054000, .dphy_base = DPHY_BASE,
        .irq_isp = 31, .irq_vic = 30,
    }, {
        .name = "t41", .desc = "Ingenic T41 (XBurst2, 2 cores)",
        .soc = INGENIC_T41, .cpu = MIPS_CPU_TYPE_NAME("XBurst2"),
        .ram_default = 128 * MiB, .num_uarts = 6,
        .gpio_ports = 4, .gpio_stride = 0x1000, .gpio_shadow = 0x7000,
        .sfc_version = 2, .mtd_id = "sfc0_nor",
        .nand_mtd_id = "sfc0_nand", .has_sfc1 = true,
        .rtc_base = RTC_BASE, .max_cpus = 2, .num_i2c = 3,
        /* not measured on a T41: the one read (a T41NQ) gave the T40
         * family's, which its variant overrides */
        .soc_id = 0x10041003, .prid = 0, .l1_kib = 0,
        /* one VIC, one CSI host; the scaler at 0x133F0000 */
        .isp = "t41", .isp_base = ISP_BASE, .vic_base = 0x13380000,
        .csi_base = 0x10023000, .dphy_base = DPHY_BASE,
        .irq_isp = 31, .irq_vic = 30,
    }, {
        .name = "a1", .desc = "Ingenic A1 (XBurst2, 2 cores, NVR)",
        .soc = INGENIC_A1, .cpu = MIPS_CPU_TYPE_NAME("XBurst2"),
        .ram_default = 256 * MiB, .num_uarts = 3,
        .gpio_ports = 5, .gpio_stride = 0x1000, .gpio_shadow = 0x7000,
        .sfc_version = 2, .mtd_id = "jz_sfc", .nand_mtd_id = "sfc_nand",
        .has_sfc1 = true, .irq_sfc1 = 6,
        .rtc_base = RTC_BASE, .max_cpus = 2, .num_i2c = 2,
        .soc_id = 0, .prid = 0, .l1_kib = 0,
        .car_size = 64 * KiB, .spl_sp = SPL_LOAD, .nvr = true,
    },
};

static void ingenic_machine_register_types(void)
{
    static const TypeInfo base = {
        .name = TYPE_INGENIC_MACHINE,
        .parent = TYPE_MACHINE,
        .abstract = true,
        .instance_size = sizeof(IngenicMachineState),
        .instance_init = ingenic_machine_instance_init,
        .class_size = sizeof(IngenicMachineClass),
        .class_init = ingenic_machine_class_init,
    };
    int i;

    type_register_static(&base);
    for (i = 0; i < ARRAY_SIZE(ingenic_socs); i++) {
        TypeInfo ti = {
            .name = g_strdup_printf(MACHINE_TYPE_NAME("%s"),
                                    ingenic_socs[i].name),
            .parent = TYPE_INGENIC_MACHINE,
            .class_init = ingenic_soc_class_init,
            .class_data = &ingenic_socs[i],
        };

        type_register_static(&ti);
    }
}

type_init(ingenic_machine_register_types)
