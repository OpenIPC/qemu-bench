/*
 * Fullhan IP-camera SoC machines.
 *
 * Table-driven like the other families: one FhSoCConfig per die.  Every
 * Fullhan camera die so far keeps one memory map -- DDR at 0xA0000000 and
 * mostly DesignWare peripherals -- and the generations differ in the CPU,
 * the DMA engine, the interrupt numbers and a few blocks:
 *
 *   0xE0200000 INTC (DW APB ICTL, 64 level IRQs)    hw/intc/fh-intc.c
 *   0xE0300000 DMAC: DW_axi_dmac on FH885xV200 /    hw/dma/fh-axi-dmac.c
 *              FH865x, DW_ahb_dmac before           hw/dma/fh-ahb-dmac.c
 *   0xE0600000 GMAC (DWMAC, normal descriptors)     hw/net/xm-dwmac.c
 *   0xE0700000 USB 2.0 OTG (DWC2, host)             QEMU's dwc2-usb
 *   0xE2000000 / 0xE2200000 SD0 / SD1 (DW MMC, IDMAC) hw/misc/hisi-himci.c
 *   0xF0000000 PMU: clocks, resets, pads, chip ID   hw/misc/fh-pmu.c
 *   0xF0200000 / 0xF0B00000 / 0xF0100000 I2C0-2 (DW) hw/i2c/fh-i2c.c
 *   0xF0300000 / 0xF4000000 GPIO0 / GPIO1 (DW)      hw/gpio/fh-gpio.c
 *   0xF0500000 / 0xF0600000 / 0xF0640000 SPI0-2     hw/ssi/fh-spi.c
 *   0xF0700000 / 0xF0800000 / 0xF1300000 UART0-2    hw/char/fh-uart.c
 *   0xF0C00000 timers (DW APB)                      hw/timer/fh-timer.c
 *   0xF0D00000 watchdog (DW)                        hw/watchdog/fh-wdt.c
 *   0xF1500000 RTC                                  hw/rtc/fh-rtc.c
 *   0xF1600000 eFuse                                hw/misc/fh-efuse.c
 *   0xE8200000 AES / DES engine                     hw/misc/fh-aes.c
 *   0xF1200000 SADC                                 hw/misc/fh-sadc.c
 *   0xE7000040 PTS (FH8632's clocksource)           hw/timer/fh-pts.c
 *   (no MMIO) FH8626V100's ARC600, run from DDR     hw/misc/fh-arc.c
 *   0xF1100000 / 0xF1000000 FH8626V100 CSI-2 + wrapper hw/misc/fh-csi.c
 *   0xE8400000 FH8626V100 ISP, the VPU in its window hw/misc/fh-isp.c
 *   0xE7000000 FH8626V100 PAE H.264 encoder          hw/misc/fh-pae.c
 *   0xE8300000 FH8626V100 JPEG encoder               hw/misc/fh-jpeg.c
 *
 * (mach-fh/<soc>/chip.h and the board files of the SDKs; docs/fullhan.md
 * has the tables.)  FH865x puts a Cortex-A7 around the FH885xV200 map and
 * swaps the DW ICTL for a GIC-400 at 0x30000000 (its kernel's init_irq),
 * the same interrupt numbers arriving as SPIs.  The kernels the SDKs and
 * the cameras ship are board-file ones, machine number 9999 for every part
 * (arch/arm/tools/mach-types), with no device tree.
 *
 * Boot: flash-file= boots a camera's SPI NOR image the way the mask ROM
 * does (fh_boot_rom_setup() below), or -kernel boots a uImage / zImage
 * with ATAGs.  The flash is a JEDEC part on SPI0's chip select 0, a GPIO.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qobject/qdict.h"
#include "qemu/error-report.h"
#include "qapi/visitor.h"
#include "qemu/units.h"
#include "qemu/bswap.h"
#include "hw/arm/boot.h"
#include "hw/arm/machines-qom.h"
#include "hw/boards.h"
#include "hw/cpu/a15mpcore.h"
#include "hw/i2c/i2c.h"
#include "hw/i2c/image-sensor.h"
#include "hw/irq.h"
#include "hw/loader.h"
#include "hw/misc/unimp.h"
#include "hw/qdev-clock.h"
#include "hw/qdev-properties.h"
#include "hw/sd/sd.h"
#include "hw/ssi/ssi.h"
#include "hw/sysbus.h"
#include "net/net.h"
#include "system/address-spaces.h"
#include "system/block-backend.h"
#include "system/blockdev.h"
#include "system/system.h"
#include "block/block-common.h"
#include "target/arm/cpu.h"

#define FH_SRAM_BASE        0x10000000
#define FH_DDR_BASE         0xA0000000
#define FH_INTC_BASE        0xE0200000
#define FH_DMAC_BASE        0xE0300000
#define FH_GMAC_BASE        0xE0600000
#define FH_USB_BASE         0xE0700000
#define FH_PMU_BASE         0xF0000000
#define FH_AES_BASE         0xE8200000
#define FH_SADC_BASE        0xF1200000
#define FH_TIMER_BASE       0xF0C00000
#define FH_WDT_BASE         0xF0D00000
#define FH_RTC_BASE         0xF1500000
#define FH_EFUSE_BASE       0xF1600000

#define FH_BOOTROM_SIZE     0x10000
#define FH_NUM_IRQ          64

/* arch/arm/tools/mach-types: every Fullhan board file. */
#define FH_MACH             9999

typedef struct FhSoCConfig {
    const char *desc;
    const char *cpu;
    uint64_t ram_size_default;
    uint32_t sram_size;
    hwaddr gic_base;            /* 0: the DW ICTL at 0xE0200000 */

    uint32_t chip_id;           /* PMU 0x000, platform ID */
    uint32_t ip_ver;            /* PMU 0x004, the V100 package ID */
    uint32_t chip_info;         /* PMU 0x33C, the V200 package ID */
    uint32_t ddr_mbit;          /* PMU 0x334 */
    bool ramboot_slots;         /* the ramboot fills 0x334 / 0x33C: 0 if
                                 * the ROM starts U-Boot itself */
    uint32_t pll_scheme;        /* fh-pmu: where the system PLL is */
    uint32_t tmr_prediv;        /* fh-pmu: scheme 2's PLL1 prediv, 0: 10 */
    bool tmr_div_low;           /* fh-pmu: the divider in CLK_DIV5[7:0] */
    int arc_irq;                /* fh-arc, FH8626V100's ARC600; 0: none */
    int xbus_irq;               /* fh-xbus, the V200 / FH865x ARC625's */
    bool v200_media;            /* fh-v200-isp, -vpu, -veu, -jpeg */
    bool bgm_v1;                /* fh-v200-bgm: FH885xV200's background model */
    bool raw_audio;             /* fh-xbus: FT-C20X's pool and raw mic ring */
    bool isp_window;            /* fh-v200-isp "window": FH8626V200 */
    int veu_arc_irq;            /* FT-C203: the VEU run by the ARC, PMU
                                 * 0x1D8 / 0x1DC, its frame done on this
                                 * IRQ, and the ISP's and VPU's events in
                                 * one cause word; 0: FH8652's way */
    int isp_irq;                /* fh-isp + fh-csi, FH8626V100's; 0: none */
    int pae_irq;                /* fh-pae, FH8626V100's H.264; 0: none */
    int jpeg_irq;               /* fh-jpeg, FH8626V100's; 0: none */
    const char *sensor;         /* default sensor= */
    uint32_t swrst_base;        /* fh-pmu: 0 for 0x040 */
    uint32_t spc_io_status;     /* PMU 0x054, FH8632's variant */
    bool rtc_v1;
    bool pts;                   /* the PAE PTS counter at 0xE7000040 */

    int timer_irq;
    int wdt_irq;
    int rtc_irq;
    int aes_irq;
    int sadc_irq;
    uint32_t sadc_version;      /* fh-sadc: 1 V100 / FH8632, 2, 3 V200 */
    int gmac_irq;
    int usb_irq;
    bool usb_fh_otg;            /* 3.0.8 fh_otg: check GHWCFG, DDMA */
    bool ahb_dmac;
    int dmac_irq;
    int num_uart;
    bool uart_slot_mirror;      /* each UART answers across its 1 MB slot */
    hwaddr uart_base[3];
    int uart_irq[3];
    int num_spi;
    hwaddr spi_base[3];
    int spi_irq[3];
    int spi_dma_rx[3];          /* DMAC handshake numbers */
    int spi_dma_tx[3];
    int flash_cs_gpio;
    const char *flash_type;     /* the board's 8 MiB NOR; NULL: w25q64 */
    int num_i2c;
    hwaddr i2c_base[3];
    int i2c_irq[3];
    int sdc_irq[2];
    int gpio_irq[2];
} FhSoCConfig;

/*
 * FH885xV200 (mach-fh/fh8856v200/chip.h, the SDK's fh8856v200.dts).  The
 * FH865x dies keep it (the FH8652 dump's kernel has the same static I/O
 * map and resources).
 */
#define FH_V200_MAP                                                     \
    .sram_size          = 256 * KiB,    /* enc.ko maps all of it */     \
    .timer_irq          = 3,                                            \
    .wdt_irq            = 2,                                            \
    .rtc_irq            = 33,                                           \
    .aes_irq            = 16,                                           \
    .sadc_irq           = 20,                                           \
    .sadc_version       = 3,                                            \
    .gmac_irq           = 44,                                           \
    .usb_irq            = 39,                                           \
    .dmac_irq           = 23,                                           \
    .num_uart           = 3,                                            \
    .uart_base          = { 0xF0700000, 0xF0800000, 0xF1300000 },       \
    .uart_irq           = { 30, 31, 41 },                               \
    .num_spi            = 3,                                            \
    .spi_base           = { 0xF0500000, 0xF0600000, 0xF0640000 },       \
    .spi_irq            = { 28, 21, 38 },                               \
    .spi_dma_rx         = { 4, 2, 14 },                                 \
    .spi_dma_tx         = { 5, 3, 15 },                                 \
    .flash_cs_gpio      = 6,                                            \
    .num_i2c            = 3,                                            \
    .i2c_base           = { 0xF0200000, 0xF0B00000, 0xF0100000 },       \
    .i2c_irq            = { 11, 12, 46 },                               \
    .sdc_irq            = { 42, 43 },                                   \
    .gpio_irq           = { 26, 40 }

#define FH885XV200_COMMON                                               \
    FH_V200_MAP,                                                        \
    .xbus_irq           = 32,                                           \
    .v200_media         = true,                                         \
    .bgm_v1             = true,                                         \
    .cpu                = ARM_CPU_TYPE_NAME("arm1176"),                 \
    .sensor             = "gc4653",                                     \
    .ramboot_slots      = true,                                         \
    .chip_id            = 0x19112201

/* mach-fh/fh_chipid.c: the package IDs, and the in-package DDR. */
static const FhSoCConfig fh8852v200_soc = {
    FH885XV200_COMMON,
    .desc               = "Fullhan FH8852V200 (ARM1176JZF-S, 64 MB DDR)",
    .ram_size_default   = 64 * MiB,
    .ip_ver             = 0x7850F,     /* the package (DDR script) ID */
    .chip_info          = 0x00000001,
    .ddr_mbit           = 512,
};

static const FhSoCConfig fh8856v200_soc = {
    FH885XV200_COMMON,
    .desc               = "Fullhan FH8856V200 (ARM1176JZF-S, 128 MB DDR)",
    .ram_size_default   = 128 * MiB,
    .ip_ver             = 0x7850B,     /* the package (DDR script) ID */
    .chip_info          = 0x00100001,
    .ddr_mbit           = 1024,
};

static const FhSoCConfig fh8858v200_soc = {
    FH885XV200_COMMON,
    .desc               = "Fullhan FH8858V200 (ARM1176JZF-S, 128 MB DDR)",
    .ram_size_default   = 128 * MiB,
    .ip_ver             = 0x78507,     /* the package (DDR script) ID */
    .chip_info          = 0x00410001,
    .ddr_mbit           = 1024,
};

/*
 * FH8652 / FH8656 / FH8658: package IDs from mach-fh/fh_chipid.c (masked
 * with 0xC); the FH8652 dump's U-Boot is ARMv7 code (MOVW) and its kernel
 * a Cortex-A7 build.  DDR sizes are the FH885xV200 siblings', not seen on
 * a dump.
 *
 * The media side is the FH885xV200's.  The FH8652 dump's xbus_rpc.ko loads
 * rtthread_arc_FH865X.bin at the same fa= (0xBFF80000), resets the ARC
 * through the kernel's fh_pmu_arxc_reset() and maps hwirq 64, GIC SPI 32;
 * media_process.ko names the same blocks (VEU 0xE7000000, VPU 0xEC000000
 * and 0xE7400000 / 0xE8700000, JPEG 0xE8300000).
 */
#define FH865X_COMMON                                                   \
    FH_V200_MAP,                                                        \
    .xbus_irq           = 32,                                           \
    .v200_media         = true,                                         \
    .cpu                = ARM_CPU_TYPE_NAME("cortex-a7"),               \
    .gic_base           = 0x30000000,                                   \
    .sensor             = "gc2063",                                     \
    .chip_id            = 0x20031601

static const FhSoCConfig fh8652_soc = {
    FH865X_COMMON,
    .desc               = "Fullhan FH8652 (Cortex-A7, 64 MB DDR)",
    .ram_size_default   = 64 * MiB,
    .chip_info          = 0xC,
    .ddr_mbit           = 512,
};

static const FhSoCConfig fh8656_soc = {
    FH865X_COMMON,
    .desc               = "Fullhan FH8656 (Cortex-A7, 128 MB DDR)",
    .ram_size_default   = 128 * MiB,
    .chip_info          = 0x8,
    .ddr_mbit           = 1024,
};

static const FhSoCConfig fh8658_soc = {
    FH865X_COMMON,
    .desc               = "Fullhan FH8658 (Cortex-A7, 128 MB DDR)",
    .ram_size_default   = 128 * MiB,
    .chip_info          = 0x4,
    .ddr_mbit           = 1024,
};

/*
 * FT-C203: the Wyze Window Cam's SoC (OpenIPC/qemu-bench#427), package
 * marked FT-C203W, kernel machine FT_C203S (number 9999).  An FH865x die:
 * every MMIO base and every interrupt of its board file is FH8652's.  Its
 * identity is its own, from the stock 4.9.129 kernel's ft_get_chip_info()
 * table: chip ID 0x20102801 and package 0x00010003 at 0x33C (mask
 * 0x00FFFFFF), model 0xC203A100, what ft_is_c203s() tests.  Its
 * media_process.ko accepts chip IDs 0x20102801 and 0x21072701 only and
 * refuses FH8652's ("Fail to Detect Chip info[0x20031601,0x0]").  Linux
 * gets 43 MiB of the 64 and the media pool 20 MiB at 0xA2B00000.  The
 * stock application drives an SC2336P (its configuration names it; the
 * APP partition also carries SC231HAI tables).
 *
 * Its enc.ko leaves the VEU to the ARC625: it rings it at PMU 0x1D8 and
 * takes a finished frame from PMU 0x1DC on GIC SPI 9 (hwirq 41), where the
 * ARC runs the job it staged in DDR (OpenIPC/qemu-bench#427).  That is
 * FH8652's VPU line, but the FT-C203 kernel has no vpu.ko: its isp.ko holds
 * the VPU and requests the loop buffers' 15 and 22 and the ISP's 7 only,
 * and reads the ISP's and the VPU's events from one cause word.
 */
static const FhSoCConfig ftc203_soc = {
    FH865X_COMMON,
    .desc               = "FT-C203 (Wyze Window Cam; FH865x die, Cortex-A7, "
                          "64 MB DDR)",
    .ram_size_default   = 64 * MiB,
    .chip_id            = 0x20102801,
    .chip_info          = 0x00010003,
    .ddr_mbit           = 512,
    .sensor             = "sc2336p",
    .veu_arc_irq        = 9,
    .raw_audio          = true,
    .isp_window         = true,
};

/*
 * FH8626V200 (OpenIPC/firmware#3149): the FT-C203 die under Fullhan's own
 * name.  A Yoosee / Gwell SC-B3's stock 4.9.129 kernel shows every GIC SPI
 * FT-C203's board file has -- the VEU's frame done from the ARC on SPI 9
 * ("veu-sw-irq") included -- and the same MMIO bases, and its U-Boot reads
 * the GIC at 0x30001000 / 0x30002000.  PMU 0x000 reads 0x20102801 and
 * 0x004 0x00008503 on a Tuya ZS2031-T board (peterheinrich-zhaw/
 * cleanFirmwarePoC, an open loader, U-Boot and Linux for the part).  The
 * package word at 0x33C is 0x00020003: the SC-B3's stock kernel's chip
 * table (an owner's dump) lists FH8626V200 as chip 0x20102801, package
 * 0x00020003 under mask 0x00FFFFFF, model 0x8626A200 -- and FT-C203's
 * 0x00010003 there as FH8636.
 *
 * The SC-B3 fits an SC2336 (pid 0xCB3A at 0x30) and an XMC XM25QH64C; the
 * ZS2031-T board a Puya P25Q64SH (flash-type=p25q64h).  The open firmware's
 * Linux takes its tick from the Cortex-A7's generic timer at 24 MHz, the
 * crystal, as its device tree says (CNTFRQ itself reads 0 on the board).
 */
static const FhSoCConfig fh8626v200_soc = {
    FH865X_COMMON,
    .desc               = "Fullhan FH8626V200 (Cortex-A7, 64 MB DDR)",
    .ram_size_default   = 64 * MiB,
    .chip_id            = 0x20102801,
    .ip_ver             = 0x00008503,
    .chip_info          = 0x00020003,
    .ddr_mbit           = 512,
    .sensor             = "sc2336",
    .flash_type         = "xm25qh64c",
    .veu_arc_irq        = 9,
    .isp_window         = true,
};

/*
 * FH8852V201 (OpenIPC/ipctool#319): the FT-C203 die again, package
 * 0x00000003 at 0x33C.  The stock U-Boot (2010.06, built 2025-12-03) of a
 * Huishi / Vatilon H41 (board MF5XGS3N-V1, owner report r-nsnsfacf) lists it
 * in its chip table as chip 0x20102801, package 0x00000003 under mask
 * 0x00FFFFFF, model 0x8852A201, 512 Mbit of DDR -- beside FH8852V202
 * (0x00200003) and FH8636 (0x00010003).  That U-Boot and its 4.9.129
 * kernel are ARMv7 (VBAR, movw; modules tagged 7-A): on the ARM1176
 * fh8852v200 the U-Boot faults before its UART is up.  The H41 fits a
 * GC2053 (ipctool reads 0x2053 at 0x37).
 */
static const FhSoCConfig fh8852v201_soc = {
    FH865X_COMMON,
    .desc               = "Fullhan FH8852V201 (Cortex-A7, 64 MB DDR)",
    .ram_size_default   = 64 * MiB,
    .chip_id            = 0x20102801,
    .ip_ver             = 0x00008503,
    .chip_info          = 0x00000003,
    .ddr_mbit           = 512,
    .sensor             = "gc2053",
    .flash_type         = "xm25qh64c",
    .veu_arc_irq        = 9,
    .isp_window         = true,
};

/*
 * FH8852 / FH8856 (V100, SDK FH8856_IPC_V1.2.0, Linux 3.0.8): the same map
 * with the AHB DMAC, two UARTs and I2Cs, the flash select on GPIO 54 and
 * their own interrupt numbers (mach-fh/include/mach/fh8856.h, the board
 * file's resources and DMA handshakes).
 */
#define FH885X_V100_COMMON                                              \
    .cpu                = ARM_CPU_TYPE_NAME("arm1176"),                 \
    .sram_size          = 32 * KiB,                                     \
    .chip_id            = 0x17092901,                                   \
    .sensor             = "gc2053",                                     \
    .pll_scheme         = 1,                                            \
    .timer_irq          = 3,                                            \
    .wdt_irq            = 2,                                            \
    .rtc_irq            = 33,                                           \
    .aes_irq            = 16,                                           \
    .sadc_irq           = 20,                                           \
    .sadc_version       = 1,                                            \
    .gmac_irq           = 15,                                           \
    .usb_irq            = 27,                                           \
    .usb_fh_otg         = true,                                         \
    .ahb_dmac           = true,                                         \
    .dmac_irq           = 23,                                           \
    .num_uart           = 2,                                            \
    .uart_base          = { 0xF0700000, 0xF0800000 },                   \
    .uart_irq           = { 30, 31 },                                   \
    .num_spi            = 3,                                            \
    .spi_base           = { 0xF0500000, 0xF0600000, 0xF0640000 },       \
    .spi_irq            = { 28, 21, 22 },                               \
    .spi_dma_rx         = { 2, 4, 12 },                                 \
    .spi_dma_tx         = { 3, 5, 13 },                                 \
    .flash_cs_gpio      = 54,                                           \
    .num_i2c            = 2,                                            \
    .i2c_base           = { 0xF0200000, 0xF0B00000 },                   \
    .i2c_irq            = { 11, 12 },                                   \
    .sdc_irq            = { 17, 18 },                                   \
    .gpio_irq           = { 26, 40 }

static const FhSoCConfig fh8852v100_soc = {
    FH885X_V100_COMMON,
    .desc               = "Fullhan FH8852 (ARM1176JZF-S, 64 MB DDR)",
    .ram_size_default   = 64 * MiB,
    .ip_ver             = 0xC,
    .ddr_mbit           = 512,
};

static const FhSoCConfig fh8856v100_soc = {
    FH885X_V100_COMMON,
    .desc               = "Fullhan FH8856 (ARM1176JZF-S, 128 MB DDR)",
    .ram_size_default   = 128 * MiB,
    /*
     * As two FH8856 V100 cameras (Vatilon IF56N) read it: fh_chipid.c
     * matches the low nibble, 0xD, and prints the whole word as pkg_id
     * (OpenIPC/firmware#1610).
     */
    .ip_ver             = 0x7840D,
    .ddr_mbit           = 1024,
};

/*
 * FH8626V100: no SDK; the camera dump's kernel (its kallsyms, IKCONFIG and
 * resource tables) gives a V100-family die with its own interrupt
 * numbers, SPI0 moved to 0xF0E00000, and the block resets at 0x04C.
 */
static const FhSoCConfig fh8626v100_soc = {
    .desc               = "Fullhan FH8626V100 (ARM1176JZF-S, 64 MB DDR)",
    .cpu                = ARM_CPU_TYPE_NAME("arm1176"),
    .ram_size_default   = 64 * MiB,
    .sram_size          = 32 * KiB,
    .chip_id            = 0x18112301,
    .ddr_mbit           = 512,
    .pll_scheme         = 2,
    .tmr_prediv         = 6,
    .tmr_div_low        = true,
    .arc_irq            = 32,
    .isp_irq            = 5,
    .pae_irq            = 4,
    .jpeg_irq           = 8,
    .sensor             = "gc2053",
    .swrst_base         = 0x04C,
    .timer_irq          = 3,
    .wdt_irq            = 2,
    .rtc_irq            = 33,
    .aes_irq            = 24,
    .sadc_irq           = 25,
    .sadc_version       = 2,
    .gmac_irq           = 13,
    .usb_irq            = 27,
    .usb_fh_otg         = true,
    .ahb_dmac           = true,
    .dmac_irq           = 21,
    .num_uart           = 3,
    .uart_slot_mirror   = true,
    .uart_base          = { 0xF0700000, 0xF0800000, 0xF1300000 },
    .uart_irq           = { 18, 19, 20 },
    .num_spi            = 2,
    .spi_base           = { 0xF0E00000, 0xF0500000 },
    .spi_irq            = { 17, 16 },
    .spi_dma_rx         = { 4, 2 },
    .spi_dma_tx         = { 5, 3 },
    .flash_cs_gpio      = 54,
    .num_i2c            = 3,
    .i2c_base           = { 0xF0200000, 0xF0B00000, 0xF0100000 },
    .i2c_irq            = { 9, 10, 11 },
    .sdc_irq            = { 14, 15 },
    .gpio_irq           = { 26, 40 },
};

/*
 * FH8632 (SDK FH8632_IPC_V1.0 and its FP62 patch, mach-fh board-fh8833.c,
 * Linux 3.0.8): the V100 interrupt numbers, the older RTC, and the PTS
 * as its clocksource.  The variant is PMU 0x054 bits 5:0 (0x37; 0x07 the
 * FH8632v2).
 */
static const FhSoCConfig fh8632_soc = {
    .desc               = "Fullhan FH8632 (ARM1176JZF-S, 64 MB DDR)",
    .cpu                = ARM_CPU_TYPE_NAME("arm1176"),
    .ram_size_default   = 64 * MiB,
    .sram_size          = 32 * KiB,
    .chip_id            = 0x46488302,
    .spc_io_status      = 0x37,
    .ddr_mbit           = 512,
    .pll_scheme         = 2,
    .rtc_v1             = true,
    .pts                = true,
    .timer_irq          = 3,
    .wdt_irq            = 2,
    .rtc_irq            = 33,
    .aes_irq            = 16,
    .sadc_irq           = 20,
    .sadc_version       = 1,
    .gmac_irq           = 15,
    .usb_irq            = 27,
    .usb_fh_otg         = true,
    .ahb_dmac           = true,
    .dmac_irq           = 23,
    .num_uart           = 2,
    .uart_base          = { 0xF0700000, 0xF0800000 },
    .uart_irq           = { 30, 31 },
    .num_spi            = 3,
    .spi_base           = { 0xF0500000, 0xF0600000, 0xF0640000 },
    .spi_irq            = { 28, 21, 22 },
    .spi_dma_rx         = { 2, 4, 12 },
    .spi_dma_tx         = { 3, 5, 13 },
    .flash_cs_gpio      = 54,
    .num_i2c            = 2,
    .i2c_base           = { 0xF0200000, 0xF0B00000 },
    .i2c_irq            = { 11, 12 },
    .sdc_irq            = { 17, 18 },
    .gpio_irq           = { 26, 40 },
};

#define TYPE_FH_MACHINE MACHINE_TYPE_NAME("fullhan")
OBJECT_DECLARE_SIMPLE_TYPE(FhMachineState, FH_MACHINE)

struct FhMachineState {
    MachineState parent_obj;
    char *flash_file;
    char *flash_type;
    char *sensor;
    DeviceState *irqc;
    DeviceState *scene;
    int32_t lamp_gpio, ircut_gpio;  /* -1: not wired */
};

/*
 * A UART's 1 MB APB slot past its register window.  OpenIPC's FH8626V100
 * kernel (4.19, mach-fullhan) needs it: its low-level debug UART is
 * DEBUG_UART_PHYS 0xF0700000 / DEBUG_UART_VIRT 0xFE020000, and head.S maps
 * that with one 1 MB section, VIRT & ~0xFFFFF to PHYS & ~0xFFFFF, so until
 * paging_init() replaces the mapping, the early console writes THR and
 * polls LSR at 0xF0720000.  The camera boots, so the slot answers there;
 * every FH8626 peripheral sits alone in its 1 MB slot (the DTS), which is
 * what a decoder that ignores the slot's low bits would give.  Accesses
 * are forwarded to the UART at base + (offset mod its 0x100 window).
 */
#define FH_UART_WINDOW      0x100
#define FH_UART_SLOT        (1 * MiB)

static uint64_t fh_uart_mirror_read(void *opaque, hwaddr addr, unsigned size)
{
    hwaddr base = (hwaddr)(uintptr_t)opaque;
    hwaddr a = base + (addr % FH_UART_WINDOW);

    switch (size) {
    case 1:
        return address_space_ldub(&address_space_memory, a,
                                  MEMTXATTRS_UNSPECIFIED, NULL);
    case 2:
        return address_space_lduw_le(&address_space_memory, a,
                                     MEMTXATTRS_UNSPECIFIED, NULL);
    default:
        return address_space_ldl_le(&address_space_memory, a,
                                    MEMTXATTRS_UNSPECIFIED, NULL);
    }
}

static void fh_uart_mirror_write(void *opaque, hwaddr addr, uint64_t val,
                                 unsigned size)
{
    hwaddr base = (hwaddr)(uintptr_t)opaque;
    hwaddr a = base + (addr % FH_UART_WINDOW);

    switch (size) {
    case 1:
        address_space_stb(&address_space_memory, a, val,
                          MEMTXATTRS_UNSPECIFIED, NULL);
        break;
    case 2:
        address_space_stw_le(&address_space_memory, a, val,
                             MEMTXATTRS_UNSPECIFIED, NULL);
        break;
    default:
        address_space_stl_le(&address_space_memory, a, val,
                             MEMTXATTRS_UNSPECIFIED, NULL);
        break;
    }
}

static const MemoryRegionOps fh_uart_mirror_ops = {
    .read = fh_uart_mirror_read,
    .write = fh_uart_mirror_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

static char *fh_machine_get_flash_file(Object *obj, Error **errp)
{
    return g_strdup(FH_MACHINE(obj)->flash_file);
}

static void fh_machine_set_flash_file(Object *obj, const char *value,
                                      Error **errp)
{
    FhMachineState *s = FH_MACHINE(obj);

    g_free(s->flash_file);
    s->flash_file = g_strdup(value);
}

static char *fh_machine_get_flash_type(Object *obj, Error **errp)
{
    return g_strdup(FH_MACHINE(obj)->flash_type);
}

static void fh_machine_set_flash_type(Object *obj, const char *value,
                                      Error **errp)
{
    FhMachineState *s = FH_MACHINE(obj);

    g_free(s->flash_type);
    s->flash_type = g_strdup(value);
}

static char *fh_machine_get_sensor(Object *obj, Error **errp)
{
    return g_strdup(FH_MACHINE(obj)->sensor);
}

static void fh_machine_set_sensor(Object *obj, const char *value,
                                  Error **errp)
{
    FhMachineState *s = FH_MACHINE(obj);

    g_free(s->sensor);
    s->sensor = g_strdup(value);
}

/*
 * Image sensors for sensor=, on I2C 0 where the vendor apps (SensorDevice_
 * Init on /dev/i2c-0), OpenIPC's sensor libraries and ipctool's Fullhan
 * HAL probe them.  The apps link their sensor drivers in and try them in
 * turn: the FH885xV200 ones GC2063 (0x37), GC4653 (0x29), MIS2006 (0x30);
 * the V100 / FH8626 ones GC2053, GC2093, GC1054, JX-F37, MIS2006.
 */
/* Interrupt n of the SoC's numbering: DW ICTL input n, or GIC SPI n. */
static qemu_irq fh_irq(FhMachineState *fms, int n)
{
    return qdev_get_gpio_in(fms->irqc, n);
}

/*
 * The mask ROM's boot header, the first 0x200-0x300 bytes of the SPI NOR
 * (the flash dumps; the SDK's flash_upgrade tools write it):
 *
 *   +0x00  "2BL*OABD", then version, image count, parameter count and
 *          header size (+0x14)
 *   +0x100 64-byte records: a name, and at record +0x20 size, +0x24
 *          flash offset, +0x28 load address, +0x2C entry, +0x30 type
 *
 * The parameter records ("DDR0".., or the DDR part's name; type 0x23 or
 * 0x43) point at register scripts the ROM runs for the fitted DDR --
 * 16-byte {address, value, mask, op} entries for the PMU PLLs and the DDR
 * controller at 0xED000000.  QEMU's DDR needs no training, so they are
 * skipped.  The image the ROM loads and enters is the one of type 0x10:
 * U-Boot itself on most cameras ("uboot"), FH8632's SPL in DDR, and on
 * FH865x and the V100 SDK's images a ramboot in SRAM, which trains and
 * sizes the DDR (by probing for address aliases, which QEMU's RAM does not
 * have) and then loads the U-Boot record (type 0x11 or 0x12).  For those
 * this stand-in loads that U-Boot itself.  Headers without types fall back
 * to the record named "uboot".
 *
 * The records run to the header size at +0x14.  Most headers declare
 * 0x180-0x300, but one with many DDR parts declares more -- a Vatilon PB4
 * (FH8856V200) lists ten parameter records and puts "ram" and "uboot" at
 * 0x380 and 0x3C0 of a 0x400-byte header -- so the walk goes to whichever
 * is larger, the declared size or 0x300, and no further than the image.
 *
 * Images made for secure boot (mkflashimgv4 with EnableCrypto, in the
 * FH8856 SDK's encrypted-boot document) carry an RSA-2048 signature with
 * each code record: record +0x38 is the payload's length, +0x3C the
 * signature's (0x100), the size their sum rounded up to 0x80.  Unsigned
 * images leave both 0 in code records (parameter records keep the SDK's
 * BistSize at +0x38).  With Encrypt as well, the payload is AES ciphertext
 * under a key and IV in the SoC's eFuse, which the ROM (and the ramboot,
 * for U-Boot) decrypts; the flash does not hold them, so such a record
 * cannot run here.  The header does not say whether a signed record is
 * encrypted, so the stand-in says what it found and loads it anyway.
 */
#define FH_HDR_MAGIC        "2BL*OABD"
#define FH_HDR_RECORDS      0x100
#define FH_HDR_END          0x300
#define FH_HDR_SIZE         0x14
#define FH_HDR_MAX          0x10000
#define FH_HDR_REC          0x40
#define FH_HDR_TYPE_ROM     0x10
#define FH_HDR_PAYLOAD      0x38
#define FH_HDR_SIGNATURE    0x3C

/*
 *     ldr  pc, [pc, #-4]
 *     .word entry
 */
static const uint32_t fh_bootrom_stub[] = { 0xE51FF004 };

static bool fh_record_fits(uint32_t load, uint32_t size, uint64_t base,
                           uint64_t len)
{
    return load >= base && load - base + (uint64_t)size <= len;
}

static void fh_boot_rom_setup(const uint8_t *img, gsize len,
                              MachineState *machine,
                              const FhSoCConfig *c, const char *path)
{
    uint32_t rec, size, off, load, entry, type, end;
    uint32_t pick = 0, named = 0, uboot = 0;
    g_autofree uint32_t *rom = g_malloc(FH_BOOTROM_SIZE);

    if (len < FH_HDR_END || memcmp(img, FH_HDR_MAGIC, 8)) {
        error_report("fullhan: %s has no Fullhan boot header", path);
        exit(1);
    }
    end = ldl_le_p(img + FH_HDR_SIZE);
    if (end < FH_HDR_END || end > FH_HDR_MAX) {
        end = FH_HDR_END;
    }
    end = MIN((uint64_t)end, len);
    for (rec = FH_HDR_RECORDS; rec + FH_HDR_REC <= end; rec += FH_HDR_REC) {
        type = ldl_le_p(img + rec + 0x30) & 0xFF;
        if (!pick && type == FH_HDR_TYPE_ROM) {
            pick = rec;
        }
        if (!uboot && (type == 0x11 || type == 0x12) &&
            ldl_le_p(img + rec + 0x28) >= FH_DDR_BASE) {
            uboot = rec;
        }
        if (!named && !g_ascii_strncasecmp((const char *)img + rec,
                                           "uboot", 6)) {
            named = rec;
        }
    }
    if (pick && ldl_le_p(img + pick + 0x28) < FH_DDR_BASE && uboot) {
        pick = uboot;           /* past the ramboot */
    } else if (pick && c->ramboot_slots &&
               ldl_le_p(img + pick + 0x28) >= FH_DDR_BASE) {
        object_property_set_bool(object_resolve_path_component(
                                     OBJECT(machine), "pmu"),
                                 "loader-slots", false, &error_abort);
    }
    rec = pick ? pick : named;
    if (!rec) {
        error_report("fullhan: %s: the boot header names no image to load",
                     path);
        exit(1);
    }
    size = ldl_le_p(img + rec + 0x20);
    off = ldl_le_p(img + rec + 0x24);
    load = ldl_le_p(img + rec + 0x28);
    entry = ldl_le_p(img + rec + 0x2C);
    if (!size || (uint64_t)off + size > len ||
        !(fh_record_fits(load, size, FH_DDR_BASE, machine->ram_size) ||
          fh_record_fits(load, size, FH_SRAM_BASE, c->sram_size))) {
        error_report("fullhan: %s: the boot image (0x%x bytes from flash "
                     "0x%x to 0x%08x) does not fit", path, size, off, load);
        exit(1);
    }
    if (ldl_le_p(img + rec + FH_HDR_SIGNATURE)) {
        warn_report("fullhan: %s: boot record \"%.16s\" is signed for "
                    "secure boot (loading 0x%x bytes: its header gives a "
                    "0x%x-byte payload and a 0x%x-byte signature); "
                    "if it is also AES-encrypted with the SoC's eFuse key, "
                    "the CPU will run ciphertext from its entry 0x%08x", path,
                    (const char *)img + rec, size,
                    ldl_le_p(img + rec + FH_HDR_PAYLOAD),
                    ldl_le_p(img + rec + FH_HDR_SIGNATURE), entry);
    }
    rom_add_blob_fixed("fullhan.boot", img + off, size, load);
    /*
     * The rest of the ROM reads as ones, not zeros: the FH8632 U-Boot
     * prints before serial_init() has set its UART pointer, so through a
     * NULL one, polling "USR" at 0x7C for TX-not-full -- which the real
     * ROM's contents evidently satisfy.
     */
    memset(rom, 0xFF, FH_BOOTROM_SIZE);
    rom[0] = cpu_to_le32(fh_bootrom_stub[0]);
    rom[1] = cpu_to_le32(entry);
    rom_add_blob_fixed("fullhan.bootrom", rom, FH_BOOTROM_SIZE, 0);
}

/* A part of the image's size the vendor drivers know. */
static const char *fh_flash_type(gsize len)
{
    switch (len) {
    case 4 * MiB:   return "w25q32";
    case 16 * MiB:  return "mx25l12805d";
    case 32 * MiB:  return "w25q256";
    default:        return "w25q64";
    }
}

static DeviceState *fh_create_flash(FhMachineState *fms,
                                    const FhSoCConfig *c, BusState *bus,
                                    gsize img_len)
{
    DeviceState *dev;
    BlockBackend *blk = NULL;
    DriveInfo *di = drive_get(IF_MTD, 0, 0);
    const char *type = fms->flash_type;

    if (fms->flash_file) {
        QDict *opts = qdict_new();
        Error *err = NULL;

        qdict_put_str(opts, "driver", "raw");
        blk = blk_new_open(fms->flash_file, NULL, opts, BDRV_O_RDWR, &err);
        if (!blk) {
            error_reportf_err(err, "fullhan: %s: ", fms->flash_file);
            exit(1);
        }
    } else if (di) {
        blk = blk_by_legacy_dinfo(di);
        img_len = blk_getlength(blk);
    }
    if (!type && c->flash_type && (!img_len || img_len == 8 * MiB)) {
        type = c->flash_type;
    }
    if (!type) {
        type = fh_flash_type(img_len);
    }
    dev = qdev_new(type);
    if (blk) {
        qdev_prop_set_drive_err(dev, "drive", blk, &error_fatal);
    }
    qdev_realize_and_unref(dev, bus, &error_fatal);
    if (fms->flash_file) {
        /*
         * The drive property names blk's node, and the device gets a
         * BlockBackend of its own on it.  Ours, writable and attached to
         * no device, would stay a parent of the node, and migration could
         * never inactivate it ("bdrv_inactivate_all() failed").
         */
        blk_unref(blk);
    }
    return dev;
}

static void fh_create_irqc(FhMachineState *fms, const FhSoCConfig *c,
                           DeviceState *cpu)
{
    SysBusDevice *sbd;

    if (!c->gic_base) {
        fms->irqc = qdev_new("fh-intc");
        sbd = SYS_BUS_DEVICE(fms->irqc);
        sysbus_realize_and_unref(sbd, &error_fatal);
        sysbus_mmio_map(sbd, 0, FH_INTC_BASE);
        sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(cpu, ARM_CPU_IRQ));
        sysbus_connect_irq(sbd, 1, qdev_get_gpio_in(cpu, ARM_CPU_FIQ));
        return;
    }
    /* The Cortex-A7 MPCore's private region: distributor at +0x1000. */
    fms->irqc = qdev_new(TYPE_A15MPCORE_PRIV);
    qdev_prop_set_uint32(fms->irqc, "num-cpu", 1);
    qdev_prop_set_uint32(fms->irqc, "num-irq", FH_NUM_IRQ + 32);
    sbd = SYS_BUS_DEVICE(fms->irqc);
    sysbus_realize_and_unref(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, c->gic_base);
    sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(cpu, ARM_CPU_IRQ));
    sysbus_connect_irq(sbd, 1, qdev_get_gpio_in(cpu, ARM_CPU_FIQ));
    sysbus_connect_irq(sbd, 2, qdev_get_gpio_in(cpu, ARM_CPU_VIRQ));
    sysbus_connect_irq(sbd, 3, qdev_get_gpio_in(cpu, ARM_CPU_VFIQ));
}

static void fullhan_common_init(MachineState *machine, const FhSoCConfig *c)
{
    FhMachineState *fms = FH_MACHINE(machine);
    static struct arm_boot_info binfo;
    MemoryRegion *sysmem = get_system_memory();
    MemoryRegion *bootrom = g_new(MemoryRegion, 1);
    MemoryRegion *sram = g_new(MemoryRegion, 1);
    g_autofree uint8_t *img = NULL;
    gsize img_len = 0;
    DeviceState *pmu, *dmac, *dev, *flash, *sensor = NULL, *xbus = NULL;
    DeviceState *v200_isp = NULL;
    DeviceState *gpio[2], *spi[3];
    Object *cpuobj;
    int n;

    if (fms->flash_file) {
        GError *gerr = NULL;

        if (!g_file_get_contents(fms->flash_file, (gchar **)&img, &img_len,
                                 &gerr)) {
            error_report("fullhan: cannot read %s: %s", fms->flash_file,
                         gerr->message);
            g_error_free(gerr);
            exit(1);
        }
    }

    cpuobj = object_new(machine->cpu_type);
    if (c->gic_base) {
        object_property_set_int(cpuobj, "reset-cbar", c->gic_base,
                                &error_abort);
        /*
         * The generic timer counts the 24 MHz crystal (the open FH8626V200
         * kernel's tick; the stock kernels use the DW timers), its PPIs
         * wired by the MPCore block.
         */
        object_property_set_uint(cpuobj, "cntfrq", 24000000, &error_abort);
    }
    qdev_realize(DEVICE(cpuobj), NULL, &error_fatal);

    memory_region_add_subregion(sysmem, FH_DDR_BASE, machine->ram);
    memory_region_init_ram(sram, NULL, "fullhan.sram", c->sram_size,
                           &error_fatal);
    memory_region_add_subregion(sysmem, FH_SRAM_BASE, sram);
    memory_region_init_rom(bootrom, NULL, "fullhan.bootrom",
                           FH_BOOTROM_SIZE, &error_fatal);
    memory_region_add_subregion(sysmem, 0, bootrom);

    /* Everything unmodelled in the peripheral space reads as zero. */
    create_unimplemented_device("fullhan.periph", 0xE0000000, 0x18000000);

    fh_create_irqc(fms, c, DEVICE(cpuobj));

    pmu = qdev_new("fh-pmu");
    object_property_add_child(OBJECT(machine), "pmu", OBJECT(pmu));
    qdev_prop_set_uint32(pmu, "chip-id", c->chip_id);
    qdev_prop_set_uint32(pmu, "ip-ver", c->ip_ver);
    qdev_prop_set_uint32(pmu, "chip-info", c->chip_info);
    qdev_prop_set_uint32(pmu, "ddr-mbit", c->ddr_mbit);
    qdev_prop_set_uint32(pmu, "pll-scheme", c->pll_scheme);
    if (c->tmr_prediv) {
        qdev_prop_set_uint32(pmu, "tmr-prediv", c->tmr_prediv);
    }
    if (c->tmr_div_low) {
        qdev_prop_set_uint32(pmu, "tmr-div-lsb", 0);
    }
    if (c->swrst_base) {
        qdev_prop_set_uint32(pmu, "swrst-base", c->swrst_base);
    }
    qdev_prop_set_uint32(pmu, "spc-io-status", c->spc_io_status);
    qdev_prop_set_bit(pmu, "arc", c->arc_irq || c->xbus_irq);
    if (c->xbus_irq) {
        qdev_prop_set_uint32(pmu, "arc-rst-reg", 0x078);
        qdev_prop_set_uint32(pmu, "arc-rst-bit", 22);
        qdev_prop_set_uint32(pmu, "arc-db-mask", 0xFFFFFFFF);
    }
    if (c->veu_arc_irq) {
        qdev_prop_set_uint32(pmu, "veu-done-reg", 0x1D8);
    }
    sysbus_realize_and_unref(SYS_BUS_DEVICE(pmu), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(pmu), 0, FH_PMU_BASE);

    if (c->arc_irq) {
        /*
         * The ARM starts the ARC through the PMU.  /machine/vbus answers for
         * the vendor's RT-Thread image and hands any other to /machine/arc.
         */
        DeviceState *vbus = qdev_new("fh-vbus");

        dev = qdev_new("fh-arc");
        object_property_add_child(OBJECT(machine), "arc", OBJECT(dev));
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        object_property_add_child(OBJECT(machine), "vbus", OBJECT(vbus));
        sysbus_realize_and_unref(SYS_BUS_DEVICE(vbus), &error_fatal);
        qdev_connect_gpio_out_named(vbus, "arc-run", 0,
                                    qdev_get_gpio_in_named(dev, "run", 0));
        qdev_connect_gpio_out_named(vbus, "arc-kick", 0,
                                    qdev_get_gpio_in_named(dev, "kick", 0));
        qdev_connect_gpio_out_named(pmu, "arc-run", 0,
                                    qdev_get_gpio_in_named(vbus, "run", 0));
        qdev_connect_gpio_out_named(pmu, "arc-kick", 0,
                                    qdev_get_gpio_in_named(vbus, "kick", 0));
        qdev_connect_gpio_out_named(pmu, "arc-irq", 0,
                                    fh_irq(fms, c->arc_irq));
    }

    if (c->xbus_irq) {
        /*
         * /machine/xbus, the ARC625 firmware's services.  The firmware is
         * linked at 0xBFF80000 and the ARM reaches it there, through the
         * DDR repeating up to 0xBFFFFFFF, as it does on the die.
         */
        for (hwaddr a = FH_DDR_BASE + machine->ram_size; a < 0xC0000000ULL;
             a += machine->ram_size) {
            MemoryRegion *alias = g_new(MemoryRegion, 1);

            /* the last window as far as 0xBFFFFFFF, whatever -m divides */
            memory_region_init_alias(alias, NULL, "fullhan.ddr-alias",
                                     machine->ram, 0,
                                     MIN(machine->ram_size,
                                         0xC0000000ULL - a));
            memory_region_add_subregion(sysmem, a, alias);
        }
        dev = xbus = qdev_new("fh-xbus");
        object_property_add_child(OBJECT(machine), "xbus", OBJECT(dev));
        if (c->raw_audio) {
            /* FT-C20X's ARC keeps a 0x9000 pool, 0x4000 below V200's */
            qdev_prop_set_bit(dev, "raw-audio", true);
            qdev_prop_set_uint32(dev, "audio-addr", 0xBFFF5000);
        }
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        qdev_connect_gpio_out_named(pmu, "arc-run", 0,
                                    qdev_get_gpio_in_named(dev, "run", 0));
        qdev_connect_gpio_out_named(pmu, "arc-kick", 0,
                                    qdev_get_gpio_in_named(dev, "kick", 0));
        qdev_connect_gpio_out_named(pmu, "arc-irq", 0,
                                    fh_irq(fms, c->xbus_irq));
    }

    if (c->v200_media) {
        /*
         * The V200 media blocks at the vendor drivers' interfaces, in front
         * of /machine/scene, what the camera looks at: the ISP (ISPP
         * 0xE8400000 IRQ 7, ISPF/ISPB 0xE8500000 IRQ 8) starts the VPU
         * (0xEC000000 IRQ 9; its loop blocks 0xE7400000, 0xE8700000).
         * On FT-C203, IRQ 9 is the VEU's frame done, through the PMU.
         */
        DeviceState *scene = qdev_new("hisi-scene"), *vpu;
        MemoryRegion *media_bus;

        object_property_add_child(OBJECT(machine), "scene", OBJECT(scene));
        qdev_realize_and_unref(scene, NULL, &error_fatal);
        fms->scene = scene;
        /*
         * The media masters' bus: the DDR as the CPU sees it, and over it
         * the loop blocks' windows while they are on (hw/misc/fh-v200-vpu.c
         * loop_map()): on the chip the VPU writes and the VEU reads them
         * through the block, the CPU not at all.
         */
        media_bus = g_new(MemoryRegion, 1);
        memory_region_init(media_bus, NULL, "fh-media-bus", UINT64_MAX);
        {
            MemoryRegion *ddr = g_new(MemoryRegion, 1);

            memory_region_init_alias(ddr, NULL, "fh-media-bus.sys",
                                     get_system_memory(), 0, UINT64_MAX);
            memory_region_add_subregion_overlap(media_bus, 0, ddr, 0);
        }
        vpu = qdev_new("fh-v200-vpu");
        object_property_add_child(OBJECT(machine), "vpu", OBJECT(vpu));
        object_property_set_link(OBJECT(vpu), "scene", OBJECT(scene),
                                 &error_fatal);
        object_property_set_link(OBJECT(vpu), "media-bus", OBJECT(media_bus),
                                 &error_fatal);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(vpu), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(vpu), 0, 0xEC000000);
        sysbus_mmio_map(SYS_BUS_DEVICE(vpu), 1, 0xE7400000);
        sysbus_mmio_map(SYS_BUS_DEVICE(vpu), 2, 0xE8700000);
        dev = v200_isp = qdev_new("fh-v200-isp");
        object_property_add_child(OBJECT(machine), "isp", OBJECT(dev));
        object_property_set_link(OBJECT(dev), "scene", OBJECT(scene),
                                 &error_fatal);
        qdev_prop_set_bit(dev, "ft-cause", c->veu_arc_irq != 0);
        qdev_prop_set_bit(dev, "window", c->isp_window);
        object_property_set_link(OBJECT(dev), "media-bus", OBJECT(media_bus),
                                 &error_fatal);
        object_property_set_link(OBJECT(dev), "loop-vpu", OBJECT(vpu),
                                 &error_fatal);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        if (c->veu_arc_irq) {
            sysbus_connect_irq(SYS_BUS_DEVICE(vpu), 0,
                               qdev_get_gpio_in_named(dev, "vpu-irq", 0));
        } else {
            sysbus_connect_irq(SYS_BUS_DEVICE(vpu), 0, fh_irq(fms, 9));
        }
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, 0xE8400000);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 1, 0xE8500000);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, fh_irq(fms, 7));
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 1, fh_irq(fms, 8));
        qdev_connect_gpio_out_named(dev, "vpu-frame", 0,
                                    qdev_get_gpio_in_named(vpu, "frame", 0));
        qdev_connect_gpio_out_named(vpu, "busy", 0,
                                    qdev_get_gpio_in_named(dev, "vpu-busy", 0));
        qdev_connect_gpio_out_named(vpu, "loop-irq", 0, fh_irq(fms, 15));
        qdev_connect_gpio_out_named(vpu, "loop-irq", 1, fh_irq(fms, 22));
        /* the encoders: the VEU (its RAM, mailbox, top, lambda table) */
        dev = qdev_new("fh-v200-veu");
        object_property_add_child(OBJECT(machine), "veu", OBJECT(dev));
        qdev_prop_set_bit(dev, "done-via-arc", c->veu_arc_irq != 0);
        object_property_set_link(OBJECT(dev), "media-bus", OBJECT(media_bus),
                                 &error_fatal);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        if (c->veu_arc_irq) {
            /* the ARC between the ARM's PMU words and the VEU */
            assert(xbus);
            qdev_connect_gpio_out_named(pmu, "veu-kick", 0,
                qdev_get_gpio_in_named(xbus, "veu-kick", 0));
            qdev_connect_gpio_out_named(dev, "arc-done", 0,
                qdev_get_gpio_in_named(xbus, "veu-done", 0));
            qdev_connect_gpio_out_named(xbus, "arm-veu-done", 0,
                qdev_get_gpio_in_named(pmu, "veu-done", 0));
            qdev_connect_gpio_out_named(pmu, "veu-irq", 0,
                                        fh_irq(fms, c->veu_arc_irq));
        }
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, 0xE70C0000);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 1, 0xE7080000);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 2, 0xE7000000);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 3, 0xE7046000);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, fh_irq(fms, 4));
        dev = qdev_new("fh-v200-jpeg");
        object_property_add_child(OBJECT(machine), "jpeg", OBJECT(dev));
        object_property_set_link(OBJECT(dev), "media-bus", OBJECT(media_bus),
                                 &error_fatal);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, 0xE8300000);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, fh_irq(fms, 13));
        if (c->bgm_v1) {
            /*
             * The background model of the encoder's smart mode, the v1
             * engine media_process.ko's chip table gives FH885xV200 (IP
             * version 32, 0xE8606000, IRQ 14); FH865x's is the v3 engine
             * at 0xE8600000, not modelled.
             */
            dev = qdev_new("fh-v200-bgm");
            object_property_add_child(OBJECT(machine), "bgm", OBJECT(dev));
            sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
            sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, 0xE8606000);
            sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, fh_irq(fms, 14));
        }
    }

    dev = qdev_new("fh-wdt");
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, FH_WDT_BASE);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, fh_irq(fms, c->wdt_irq));
    qdev_connect_gpio_out_named(pmu, "wdt-pause", 0,
                                qdev_get_gpio_in_named(dev, "pause", 0));

    dev = qdev_new("fh-rtc");
    qdev_prop_set_bit(dev, "v1", c->rtc_v1);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, FH_RTC_BASE);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, fh_irq(fms, c->rtc_irq));
    if (c->pts) {
        sysbus_create_simple("fh-pts", 0xE7000000, NULL);
    }
    sysbus_create_simple("fh-efuse", FH_EFUSE_BASE, NULL);
    sysbus_create_simple("fh-aes", FH_AES_BASE, fh_irq(fms, c->aes_irq));
    /* /machine/sadc: qom-set its chN to move what the inputs read */
    dev = qdev_new("fh-sadc");
    object_property_add_child(OBJECT(machine), "sadc", OBJECT(dev));
    qdev_prop_set_uint32(dev, "version", c->sadc_version);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, FH_SADC_BASE);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, fh_irq(fms, c->sadc_irq));

    /* Both channels on one line; the clock is the PMU's tmr0 divider. */
    dev = qdev_new("fh-timer");
    qdev_prop_set_uint32(dev, "num-timers", 2);
    qdev_connect_clock_in(dev, "clk", qdev_get_clock_out(pmu, "tmr-clk"));
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, FH_TIMER_BASE);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, fh_irq(fms, c->timer_irq));
    qdev_connect_gpio_out_named(pmu, "tmr-reset", 0,
                                qdev_get_gpio_in_named(dev, "reset", 0));

    for (n = 0; n < c->num_uart; n++) {
        dev = qdev_new("fh-uart");
        qdev_prop_set_chr(dev, "chardev", serial_hd(n));
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, c->uart_base[n]);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           fh_irq(fms, c->uart_irq[n]));
        if (c->uart_slot_mirror) {
            MemoryRegion *mr = g_new0(MemoryRegion, 1);

            /* Under the UART itself, over the unimplemented periph space */
            memory_region_init_io(mr, NULL, &fh_uart_mirror_ops,
                                  (void *)(uintptr_t)c->uart_base[n],
                                  "fh-uart.slot", FH_UART_SLOT);
            memory_region_add_subregion_overlap(get_system_memory(),
                                                c->uart_base[n], mr, -1);
        }
    }

    for (n = 0; n < 2; n++) {
        static const hwaddr base[2] = { 0xF0300000, 0xF4000000 };

        gpio[n] = qdev_new("fh-gpio");
        if (img && !machine->kernel_filename && c->flash_cs_gpio / 32 == n) {
            /*
             * A ROM that has read the NOR leaves its select an output,
             * deasserted: the open FH8626V200 loader only writes its data
             * bit (OpenIPC/firmware#3149).
             */
            uint32_t bit = 1u << (c->flash_cs_gpio % 32);

            qdev_prop_set_uint32(gpio[n], "porta-dr", bit);
            qdev_prop_set_uint32(gpio[n], "porta-ddr", bit);
        }
        sysbus_realize_and_unref(SYS_BUS_DEVICE(gpio[n]), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(gpio[n]), 0, base[n]);
        sysbus_connect_irq(SYS_BUS_DEVICE(gpio[n]), 0,
                           fh_irq(fms, c->gpio_irq[n]));
    }

    /*
     * The camera's own IR lamp and IR-cut filter, on the pads the board's
     * night settings name (lamp-gpio, ircut-gpio): they light the scene and
     * let its infrared in (hw/misc/hisi-scene.c), so a night under the lamp
     * reads as one does on a camera.  A pin is the kernel's number, 32 to a
     * GPIO block, as the flash select's.  Unset, nothing is wired.
     */
    if (fms->scene) {
        static const char *const in[2] = { "lamp", "ircut" };
        const int32_t pin[2] = { fms->lamp_gpio, fms->ircut_gpio };

        for (n = 0; n < 2; n++) {
            if (pin[n] < 0) {
                continue;
            }
            if (pin[n] >= 64) {
                error_report("%s-gpio=%d: GPIO 0..63 only", in[n], pin[n]);
                exit(1);
            }
            /* a GPIO output drives one input: a shared pad would leave all
             * but the last connection unwired, without a word */
            if (pin[n] == c->flash_cs_gpio || (n && pin[n] == pin[0])) {
                error_report("%s-gpio=%d: that pad is already the %s", in[n],
                             pin[n], pin[n] == c->flash_cs_gpio
                                     ? "flash select" : "lamp's");
                exit(1);
            }
            qdev_connect_gpio_out(gpio[pin[n] / 32], pin[n] % 32,
                qdev_get_gpio_in_named(fms->scene, in[n], 0));
        }
        /* A lamp and no filter to swing: a camera whose filter is out for
         * good, or the lamp, being infrared, would never show. */
        if (pin[0] >= 0 && pin[1] < 0) {
            object_property_set_uint(OBJECT(fms->scene), "ircut", 1,
                                     &error_fatal);
        }
    }

    dmac = qdev_new(c->ahb_dmac ? "fh-ahb-dmac" : "fh-axi-dmac");
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dmac), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dmac), 0, FH_DMAC_BASE);
    sysbus_connect_irq(SYS_BUS_DEVICE(dmac), 0, fh_irq(fms, c->dmac_irq));

    for (n = 0; n < c->num_spi; n++) {
        spi[n] = qdev_new("fh-spi");
        sysbus_realize_and_unref(SYS_BUS_DEVICE(spi[n]), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(spi[n]), 0, c->spi_base[n]);
        sysbus_connect_irq(SYS_BUS_DEVICE(spi[n]), 0,
                           fh_irq(fms, c->spi_irq[n]));
        qdev_connect_gpio_out_named(spi[n], "dma-rx-req", 0,
            qdev_get_gpio_in_named(dmac, "dma-req", c->spi_dma_rx[n]));
        qdev_connect_gpio_out_named(spi[n], "dma-tx-req", 0,
            qdev_get_gpio_in_named(dmac, "dma-req", c->spi_dma_tx[n]));
    }

    /*
     * SD0 / SD1: DesignWare MMC hosts, which the vendor fhmci driver runs
     * in IDMAC mode -- the himci model's.  -drive if=sd,index=N is a card
     * in slot N; an empty slot reads "no card" from CDETECT.
     */
    for (n = 0; n < 2; n++) {
        DriveInfo *di = drive_get(IF_SD, 0, n);

        dev = qdev_new("hisi-himci");
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, 0xE2000000 + n * 0x200000);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           fh_irq(fms, c->sdc_irq[n]));
        if (di) {
            DeviceState *card = qdev_new(TYPE_SD_CARD);

            qdev_prop_set_drive_err(card, "drive", blk_by_legacy_dinfo(di),
                                    &error_fatal);
            qdev_realize_and_unref(card, qdev_get_child_bus(dev, "sd-bus"),
                                   &error_fatal);
        }
    }

    for (n = 0; n < c->num_i2c; n++) {
        dev = qdev_new("fh-i2c");
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, c->i2c_base[n]);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           fh_irq(fms, c->i2c_irq[n]));
        if (n == 0) {
            sensor = image_sensor_create(
                I2C_BUS(qdev_get_child_bus(dev, "i2c")),
                fms->sensor ? fms->sensor : c->sensor);
        }
    }

    if (v200_isp && sensor) {
        /* its frames are lit as the sensor exposes them */
        object_property_set_link(OBJECT(v200_isp), "sensor", OBJECT(sensor),
                                 &error_fatal);
    }
    if (c->isp_irq) {
        /*
         * The CSI-2 receiver and the ISP (with the VPU in its window),
         * as OpenIPC's 4.19 media drivers drive them; frames come from
         * the sensor above.
         */
        DeviceState *csi = qdev_new("fh-csi");

        sysbus_realize_and_unref(SYS_BUS_DEVICE(csi), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(csi), 0, 0xF1100000);
        sysbus_mmio_map(SYS_BUS_DEVICE(csi), 1, 0xF1000000);
        dev = qdev_new("fh-isp");
        object_property_add_child(OBJECT(machine), "isp", OBJECT(dev));
        if (sensor) {
            object_property_set_link(OBJECT(dev), "sensor", OBJECT(sensor),
                                     &error_fatal);
        }
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, 0xE8400000);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, fh_irq(fms, c->isp_irq));
        qdev_connect_gpio_out_named(csi, "up", 0,
                                    qdev_get_gpio_in_named(dev, "csi-up", 0));
    }
    if (c->pae_irq) {
        /* registers, then the QP tables the driver calls "working" */
        dev = qdev_new("fh-pae");
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, 0xE7000000);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 1, 0xE7010000);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, fh_irq(fms, c->pae_irq));
    }
    if (c->jpeg_irq) {
        sysbus_create_simple("fh-jpeg", 0xE8300000, fh_irq(fms, c->jpeg_irq));
    }

    /*
     * Ethernet: a Synopsys GMAC with normal descriptors under the vendor
     * fh_gmac driver (drivers/net/ethernet/fullhan), MAC at 0, DMA at
     * 0x1000.  The driver scans MDIO for a PHY on its list, then attaches
     * the generic PHY code to address 0: an IP101G there suits it.  It
     * takes 4 off every received length (GMAC_DMA_RxStatus() never says
     * llc_snap), so the core keeps the FCS.
     */
    dev = qdev_new("xm-dwmac");
    qemu_configure_nic_device(dev, true, NULL);
    qdev_prop_set_uint32(dev, "regs-size", 0x2000);
    qdev_prop_set_uint32(dev, "phy-id", 0x02430C54);
    qdev_prop_set_uint32(dev, "phy-addr", 0);
    qdev_prop_set_bit(dev, "rx-fcs", true);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, FH_GMAC_BASE);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, fh_irq(fms, c->gmac_irq));

    /*
     * USB: a Synopsys DWC2 OTG core in host mode, which the 4.9 kernels
     * run under mainline dwc2 ("fh_usb") and the 3.0.8 ones under the
     * vendor's dwc_otg fork (fh_otg): QEMU's model.  -device usb-storage
     * and friends plug into its root port.
     */
    dev = qdev_new("dwc2-usb");
    object_property_add_const_link(OBJECT(dev), "dma-mr", OBJECT(sysmem));
    if (c->usb_fh_otg) {
        /*
         * fh_otg refuses its module parameters (-22) unless the synthesis
         * registers allow them: an HNP/SRP OTG core with a UTMI PHY, 5 device
         * endpoints, 64 KiB transfer and 511 packet counters, a 512-word
         * periodic Tx FIFO, dedicated Tx FIFOs -- and descriptor DMA, which
         * it always uses.
         */
        qdev_prop_set_uint32(dev, "ghwcfg2", 0x228DD550);
        qdev_prop_set_uint32(dev, "ghwcfg3", 0x100000E8);
        qdev_prop_set_uint32(dev, "ghwcfg4", 0x56000000);
        qdev_prop_set_uint32(dev, "hptxfsiz", 0x02000600);
    }
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, FH_USB_BASE);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, fh_irq(fms, c->usb_irq));

    /* The boot NOR, its select a GPIO through SPI0's cs-gpio. */
    flash = fh_create_flash(fms, c, qdev_get_child_bus(spi[0], "ssi"),
                            img_len);
    qdev_connect_gpio_out_named(spi[0], SSI_GPIO_CS, 0,
                                qdev_get_gpio_in_named(flash, SSI_GPIO_CS, 0));
    qdev_connect_gpio_out(gpio[c->flash_cs_gpio / 32], c->flash_cs_gpio % 32,
                          qdev_get_gpio_in_named(spi[0], "cs-gpio", 0));

    binfo.ram_size = machine->ram_size;
    binfo.loader_start = FH_DDR_BASE;
    binfo.board_id = FH_MACH;
    arm_load_kernel(ARM_CPU(cpuobj), machine, &binfo);

    if (!machine->kernel_filename && img) {
        fh_boot_rom_setup(img, img_len, machine, c, fms->flash_file);
    }
}

static void fh_machine_get_pin(Object *obj, Visitor *v, const char *name,
                               void *opaque, Error **errp)
{
    visit_type_int32(v, name, (int32_t *)opaque, errp);
}

static void fh_machine_set_pin(Object *obj, Visitor *v, const char *name,
                               void *opaque, Error **errp)
{
    visit_type_int32(v, name, (int32_t *)opaque, errp);
}

static void fh_machine_instance_init(Object *obj)
{
    FhMachineState *fms = FH_MACHINE(obj);

    fms->lamp_gpio = fms->ircut_gpio = -1;
    object_property_add(obj, "lamp-gpio", "int32", fh_machine_get_pin,
                        fh_machine_set_pin, NULL, &fms->lamp_gpio);
    object_property_set_description(obj, "lamp-gpio",
        "GPIO whose level lights the camera's IR lamp on the scene; "
        "default: not wired");
    object_property_add(obj, "ircut-gpio", "int32", fh_machine_get_pin,
                        fh_machine_set_pin, NULL, &fms->ircut_gpio);
    object_property_set_description(obj, "ircut-gpio",
        "GPIO whose level swings the IR-cut filter out of the light path "
        "(high = night, a single-pad filter); default: not wired");
}

static void fh_machine_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->default_ram_id = "fullhan.ram";
    mc->ignore_memory_transaction_failures = true;
    object_class_property_add_str(oc, "flash-file",
        fh_machine_get_flash_file, fh_machine_set_flash_file);
    object_class_property_set_description(oc, "flash-file",
        "SPI NOR image as dumped from the camera (boot header at 0); "
        "erases and programs are written back to it");
    object_class_property_add_str(oc, "flash-type",
        fh_machine_get_flash_type, fh_machine_set_flash_type);
    object_class_property_set_description(oc, "flash-type",
        "m25p80 part the SPI NOR is modelled as (e.g. w25q64); default: "
        "one the vendor drivers know, by image size");
    object_class_property_add_str(oc, "sensor",
        fh_machine_get_sensor, fh_machine_set_sensor);
    object_class_property_set_description(oc, "sensor",
        "Image sensor on I2C 0 (none, gc4653, gc2053, gc2063, gc2083, gc2093, "
        "gc1054, mis2006, mis4001, cv2003, f37, jxk05, sc2336, sc2336p); "
        "default: gc4653 on FH885xV200, gc2063 on FH865x, sc2336p on "
        "FT-C203, sc2336 on FH8626V200, gc2053 on the V100 dies, FH8626V100 "
        "and FH8852V201, none on FH8632");
}

static const TypeInfo fh_machine_info = {
    .name           = TYPE_FH_MACHINE,
    .parent         = TYPE_MACHINE,
    .abstract       = true,
    .instance_size  = sizeof(FhMachineState),
    .instance_init  = fh_machine_instance_init,
    .class_init     = fh_machine_class_init,
    .interfaces     = arm_machine_interfaces,
};

static void fh_machine_register_types(void)
{
    type_register_static(&fh_machine_info);
}

type_init(fh_machine_register_types)

#define DEFINE_FH_MACHINE(namestr, tag, config)                      \
    static void tag##_init(MachineState *machine)                    \
    {                                                                \
        fullhan_common_init(machine, &config);                       \
    }                                                                \
    static void tag##_class_init(MachineClass *mc)                   \
    {                                                                \
        mc->desc = config.desc;                                      \
        mc->init = tag##_init;                                       \
        mc->default_cpu_type = config.cpu;                           \
        mc->default_ram_size = config.ram_size_default;              \
    }                                                                \
    DEFINE_MACHINE_EXTENDED(namestr, FH_MACHINE, FhMachineState,     \
                            tag##_class_init, false,                  \
                            arm_machine_interfaces)

DEFINE_FH_MACHINE("fh8852v200", fh8852v200, fh8852v200_soc)
DEFINE_FH_MACHINE("fh8856v200", fh8856v200, fh8856v200_soc)
DEFINE_FH_MACHINE("fh8858v200", fh8858v200, fh8858v200_soc)
DEFINE_FH_MACHINE("fh8652", fh8652, fh8652_soc)
DEFINE_FH_MACHINE("fh8656", fh8656, fh8656_soc)
DEFINE_FH_MACHINE("fh8658", fh8658, fh8658_soc)
DEFINE_FH_MACHINE("ftc203", ftc203, ftc203_soc)
DEFINE_FH_MACHINE("fh8626v200", fh8626v200, fh8626v200_soc)
DEFINE_FH_MACHINE("fh8852v201", fh8852v201, fh8852v201_soc)
DEFINE_FH_MACHINE("fh8852v100", fh8852v100, fh8852v100_soc)
DEFINE_FH_MACHINE("fh8856v100", fh8856v100, fh8856v100_soc)
DEFINE_FH_MACHINE("fh8626v100", fh8626v100, fh8626v100_soc)
DEFINE_FH_MACHINE("fh8632", fh8632, fh8632_soc)
