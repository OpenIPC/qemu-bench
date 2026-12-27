/*
 * Molchip NVR / DVR SoCs: FY01 (MC6630, MC6830) and FY10P (MC6850)
 *
 * Molchip is a Fullhan company, but these are not Fullhan's camera SoCs:
 * two Cortex-A7 behind a GIC-400, DesignWare UARTs, I2C, EQOS Ethernet,
 * DWC2 USB and AHCI, and Molchip's own DMA, GPIO, timers, RTC, watchdog
 * and SPI flash controller (the mc-*.c files).
 *
 * The two dies share the blocks and mostly the addresses.  What differs is
 * in McSoCConfig, from the device trees of an MC6830 and an MC6850 NVR and
 * the MC6630 SDK V1.3.0 (its U-Boot's mach/molchip_fy01.h, its kernel):
 *
 *               FY01                    FY10P
 *   DRAM        0x80000000              0x40000000
 *   SRAM        0x38B00000              0x38A00000
 *   MPIDR       0xF00, 0xF01            0x100, 0x101
 *   core 1      AP_AHB 0x3C / 0x5C      CPU control 0x0C / 0x14
 *   UART0       0x18300000              0x18400000
 *   timers      DesignWare APB          Molchip's own
 *
 * Boot: with flash-file= and no -kernel, the machine does what the mask ROM
 * does for a flash boot: it copies the "PERF" image at the start of the
 * flash into SRAM and enters it, 0x100 in.  That SPL sets up the DRAM and
 * loads U-Boot, which the FY10P one enters through a ROM routine.  PERF
 * header: magic, load address, length.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "qobject/qdict.h"
#include "qobject/qlist.h"
#include "hw/arm/boot.h"
#include "hw/arm/machines-qom.h"
#include "hw/boards.h"
#include "hw/cpu/a15mpcore.h"
#include "hw/loader.h"
#include "hw/misc/unimp.h"
#include "hw/qdev-properties.h"
#include "hw/qdev-properties-system.h"
#include "hw/ssi/ssi.h"
#include "hw/i2c/i2c.h"
#include "hw/sysbus.h"
#include "net/net.h"
#include "system/address-spaces.h"
#include "system/block-backend.h"
#include "system/blockdev.h"
#include "system/reset.h"
#include "system/system.h"
#include "target/arm/cpu.h"

#define MC_BOOTROM_SIZE     (24 * KiB)
#define MC_IRAM_BASE        0x00100000
#define MC_IRAM_SIZE        (128 * KiB)     /* the size is a guess */
#define MC_PERIPH_BASE      0x00200000      /* the A7's: SCU, GIC */
#define MC_DMA_BASE         0x10200000
#define MC_TIMER_BASE       0x1A000000
#define MC_SYSTIMER_BASE    0x1A700000
#define MC_RTC_BASE         0x1A800000
#define MC_WDT_BASE         0x1A900000
#define MC_PWM_BASE         0x1C000000
#define MC_SPIC_BASE        0x1F000000
#define MC_PERFMON_BASE     0x2C700000
#define MC_SRAM_SIZE        (512 * KiB)
#define MC_NUM_SPI          128
#define MC_NUM_CPUS         2

/* DMA request lines */
#define MC_REQ_SPIC_RX      20
#define MC_REQ_SPIC_TX      21

#define GLB_APB_BASE        0x28000000
#define STRAP_NAND          (1u << 1)

#define PERF_MAGIC          0x46524550      /* "PERF" */
#define PERF_HEADER         0x100

#define TYPE_MOLCHIP_MACHINE MACHINE_TYPE_NAME("molchip")
OBJECT_DECLARE_TYPE(MolchipMachineState, MolchipMachineClass, MOLCHIP_MACHINE)

#define MC_EPHY_ID          0x00177C01  /* the PHY inside FY01 */

typedef struct McWired {
    hwaddr base;
    int irq;                    /* SPI number; -1: not wired */
} McWired;

typedef struct McBank {
    const char *name;
    hwaddr base;
    uint32_t size;
    uint32_t cpu1_reset_reg;
    uint32_t cpu1_start_reg;
    struct {
        uint32_t off, bits;
    } ready[12];                /* status the SPL waits for */
} McBank;

typedef struct McSoCConfig {
    const char *desc;
    hwaddr ram_base;
    hwaddr sram_base;
    uint32_t mpidr;
    uint64_t cntfrq;
    int dma_irq, timer_irq, wdt_irq, rtc_irq;
    bool dw_timer;              /* DesignWare APB timers, not Molchip's */
    uint32_t rom_jump;          /* ROM call: enter the PERF image at r0 */
    uint32_t strap;             /* in glb-apb: bit 1 set for a NAND boot */
    uint32_t reset, reset_key;  /* in glb-apb; FY01 uses the watchdog */
    McWired uart[4];
    int uart_req[4];            /* DMA request for Rx; Tx is the next one */
    McWired i2c[2];
    McWired gmac[2];
    uint8_t phy_addr[2];
    uint32_t phy_id[2];
    McWired usb[2];
    McWired sata[2];
    McWired aes;
    McWired ir, adc;
    int pwm_channels;
    hwaddr spinlock;
    hwaddr c2c[2];              /* chip to chip mailboxes: storage */
    hwaddr vou;                 /* 0: no media blocks known */
    int vou_irq[3];
    int media_version;          /* of the VOU, VPPU and their like */
    hwaddr hdmi;
    hwaddr vppu, vdma;
    int vppu_irq[3];
    McWired vdu, jpeg, vpu, bgm, nna, vdsp;
    hwaddr i2s;                 /* four of them, the last to HDMI */
    int i2s_req;                /* the first's for receiving; two each */
    hwaddr veu;                 /* the encoder's registers */
    int veu_irq;
    hwaddr efuse[2];
    hwaddr gpio_base, gpio_stride;
    int gpio_irq[13];           /* 0 ends the list */
    McBank banks[20];           /* no name ends the list */
} McSoCConfig;

struct MolchipMachineState {
    MachineState parent_obj;

    char *flash_file;
    char *flash_type;
    bool nand;
    DeviceState *gic;
};

struct MolchipMachineClass {
    MachineClass parent_class;
    const McSoCConfig *soc;
};

static const struct {
    const char *name;
    hwaddr base;
    uint64_t size;
} mc_dsp_ram[] = {
    { "molchip.dsp-dram1", 0x00A00000, 128 * KiB },
    { "molchip.dsp-dram0", 0x00E00000, 128 * KiB },
    { "molchip.dsp-iram",  0x01200000, 32 * KiB },
};

static const McSoCConfig fy01_soc = {
    .desc      = "Molchip FY01: MC6630 DVR, MC6830 NVR (dual Cortex-A7)",
    .ram_base  = 0x80000000,
    .sram_base = 0x38B00000,
    .mpidr     = 0xF00,
    .cntfrq    = 1308000000,
    .dma_irq   = 30,
    .timer_irq = 0,
    .wdt_irq   = 5,
    .rtc_irq   = 7,
    .dw_timer  = true,
    .strap     = 0x74,
    .uart      = { { 0x18300000, 18 }, { 0x18400000, 19 },
                   { 0x18200000, 61 } },
    .uart_req  = { 2, 4, 0 },
    .i2c       = { { 0x18D00000, 14 }, { 0x18E00000, 15 } },
    .gmac      = { { 0x1B900000, 32 } },
    .phy_addr  = { 10 },
    .phy_id    = { MC_EPHY_ID },
    .usb       = { { 0x10D00000, 36 }, { 0x10E00000, 37 } },
    .sata      = { { 0x27000000, 35 } },
    .aes       = { 0x11700000, 33 },
    .ir        = { 0x18500000, 17 },
    .pwm_channels = 4,
    .vou       = 0x34100000,
    .vou_irq   = { 77, 78 },
    .media_version = 1,
    .hdmi      = 0x34200000,
    .vppu      = 0x30200000,
    .vdma      = 0x30300000,
    .vppu_irq  = { 81, 71, 66 },
    .vdu       = { 0x24900000, 79 },
    .jpeg      = { 0x24300000, 82 },
    .vpu       = { 0x30D00000, 80 },
    .bgm       = { 0x11806000, 83 },
    .vdsp      = { 0x20000000, 9 },
    .i2s       = 0x19700000,
    .i2s_req   = 10,
    .veu       = 0x38A00000,
    .veu_irq   = 75,
    .efuse     = { 0x1BA00000 },
    .gpio_base = 0x1B000000,
    .gpio_stride = 0x100000,
    .gpio_irq  = { 20, 21, 22, 23, 58 },
    .banks     = {
        { "ap-ahb",    0x10000000, 0x1000, 0x3C, 0x5C },
        { "ap-apb",    0x18000000, 0x1000 },
        { "ap-clk",    0x19F00000, 0x1000 },
        { "vdu-sys",   0x24000000, 0x1000 },
        { "glb-apb",   GLB_APB_BASE, 0x1000 },
        { "top-clk",   0x28100000, 0x1000 },
        { "pinmux",    0x28200000, 0x1000 },
        { "ana",       0x28500000, 0x1000 },
        { "ddr-top",   0x2C000000, 0x1000, 0, 0, { { 0x004, 0x1 } } },
        /* 0x304 bit 24: nothing in flight, for the VPU's driver */
        { "ddrc",      0x2C100000, 0x1000, 0, 0,
          { { 0x304, 0x1000000 }, { 0x508, 0x1 } } },
        /* the PHY's firmware: loaded, and training passed */
        { "ddrphy",    0x2C200000, 0x8000, 0, 0,
          { { 0x5A58, 0x5A5A5A5A }, { 0x004, 0xE0000000 } } },
        { "vpu-sys",   0x30000000, 0x1000 },
        { "pinmux-b",  0x30100000, 0x1000 },
        { "vio-sys",   0x34000000, 0x1000 },
        { "pinmux-c",  0x34400000, 0x1000 },
        { "pinmux-a",  0x38000000, 0x1000 },
        { "veu-sys",   0x38900000, 0x1000 },
    },
};

static const McSoCConfig fy10p_soc = {
    .desc      = "Molchip FY10P: MC6850 NVR (dual Cortex-A7)",
    .ram_base  = 0x40000000,
    .sram_base = 0x38A00000,
    .mpidr     = 0x100,
    .cntfrq    = 1500000000,
    .dma_irq   = 9,
    .timer_irq = 0,
    .wdt_irq   = 4,
    .rtc_irq   = 5,
    .strap     = 0x6C,
    .reset     = 0xAC,
    .reset_key = 0xB0,
    .rom_jump  = 0x264,
    .uart      = { { 0x18400000, 14 }, { 0x18300000, 15 },
                   { 0x18200000, 16 }, { 0x18600000, 68 } },
    .uart_req  = { 0, 2, 4, 24 },           /* UART0's is seen in use */
    /* the device trees give the second one UART1's interrupt: left to it */
    .i2c       = { { 0x18D00000, 17 }, { 0x18E00000, -1 } },
    .gmac      = { { 0x1B800000, 31 }, { 0x1B900000, 36 } },
    .phy_addr  = { 1, 1 },
    .phy_id    = { 0x001CC916, 0x001CC916 },    /* RTL8211F, RGMII */
    .usb       = { { 0x10D00000, 41 }, { 0x10E00000, 42 } },
    .sata      = { { 0x20000000, 12 }, { 0x20400000, 43 } },
    .aes       = { 0x11600000, 11 },
    .ir        = { 0x18500000, 13 },
    .adc       = { 0x28400000, 59 },
    .pwm_channels = 8,
    .spinlock  = 0x10C00000,
    .c2c       = { 0x1C200000, 0x1C300000 },
    .vou       = 0x34100000,
    .vou_irq   = { 54, 55, 56 },
    .media_version = 2,
    .hdmi      = 0x34200000,
    .vppu      = 0x24300000,
    .vdma      = 0x24200000,            /* G2D */
    .vppu_irq  = { 75, 72 },
    .vdu       = { 0x24100000, 69 },
    .jpeg      = { 0x26000000, 73 },
    .vpu       = { 0x33000000, 79 },
    .bgm       = { 0x26200000, 70 },
    .nna       = { 0x39000000, 76 },
    .veu       = 0x38C00000,
    .veu_irq   = 62,
    .i2s       = 0x19700000,
    .i2s_req   = 10,
    .efuse     = { 0x1BA00000, 0x1BB00000 },
    .gpio_base = 0x1B000000,
    .gpio_stride = 0x10000,
    /* the device trees give GPIO11 UART3's interrupt: left to the UART */
    .gpio_irq  = { 23, 24, 25, 26, 27, 30, 58, 63, 64, 65, 66, -1, 74 },
    .banks     = {
        { "cpu-ctrl",  0x02E00000, 0x1000, 0x0C, 0x14 },
        { "ap-ahb",    0x10000000, 0x1000 },
        { "ap-apb",    0x18000000, 0x1000 },
        { "ap-clk",    0x19F00000, 0x1000 },
        /* 0x14 bit 17: nothing in flight, for the JPEG driver's reset */
        { "vdu-sys",   0x24000000, 0x2000, 0, 0, { { 0x014, 0x300FF } } },
        { "glb-apb",   GLB_APB_BASE, 0x1000, 0, 0,
          /* and the chip: revision B of "FY02" */
          { { 0x09C, 0x800 }, { 0x0DC, 0x800 },
            { 0x090, 0xB0 }, { 0x094, 0x46593032 } } },
        { "top-clk",   0x28100000, 0x1000 },
        { "pinmux",    0x28200000, 0x1000 },
        { "ana",       0x28500000, 0x1000 },
        { "ddr-top",   0x2C000000, 0x1000, 0, 0, { { 0x308, 0x1 } } },
        { "ddrc",      0x2C100000, 0x4000, 0, 0,
          { { 0x004, 0x1 }, { 0x1BC, 0x1 } } },
        { "ddrphy",    0x2C200000, 0x1000, 0, 0,
          { { 0x180, 0x4 }, { 0x184, 0x1F }, { 0x188, 0xF },
            { 0x840, 0xC }, { 0xA40, 0xC }, { 0x8E0, 0x3 }, { 0xAE0, 0x3 },
            { 0x258, 0x20 }, { 0x25C, 0x20 }, { 0x318, 0x20 },
            { 0x31C, 0x20 } } },
        { "vpu-sys",   0x30000000, 0x1000 },
        { "vio-sys",   0x34000000, 0x1000 },
        { "veu-sys",   0x38000000, 0x1000 },
    },
};

static qemu_irq mc_irq(MolchipMachineState *mms, int n)
{
    return qdev_get_gpio_in(mms->gic, n);
}

/* A device whose properties are its inputs or outputs: at /machine/name. */
static DeviceState *mc_new_named(MolchipMachineState *mms, const char *type,
                                 const char *name)
{
    DeviceState *dev = qdev_new(type);

    object_property_add_child(OBJECT(mms), name, OBJECT(dev));
    return dev;
}

/* Realize a sysbus device, map it, and wire its one interrupt. */
static void mc_place(MolchipMachineState *mms, DeviceState *dev, McWired at)
{
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

    sysbus_realize_and_unref(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, at.base);
    if (at.irq >= 0) {
        sysbus_connect_irq(sbd, 0, mc_irq(mms, at.irq));
    }
}

static void mc_create_bank(MolchipMachineState *mms, const McBank *b)
{
    const McSoCConfig *c = MOLCHIP_MACHINE_GET_CLASS(mms)->soc;
    DeviceState *dev = qdev_new("mc-regbank");
    QList *ready = qlist_new(), *values = qlist_new();

    qdev_prop_set_string(dev, "name", b->name);
    qdev_prop_set_uint32(dev, "size", b->size);
    qdev_prop_set_uint32(dev, "cpu1-reset-reg", b->cpu1_reset_reg);
    qdev_prop_set_uint32(dev, "cpu1-start-reg", b->cpu1_start_reg);
    qdev_prop_set_uint32(dev, "cpu1-mpidr", c->mpidr + 1);
    for (int i = 0; i < ARRAY_SIZE(b->ready) && b->ready[i].bits; i++) {
        qlist_append_int(ready, b->ready[i].off);
        qlist_append_int(ready, b->ready[i].bits);
    }
    if (b->base == GLB_APB_BASE) {
        qdev_prop_set_uint32(dev, "reset-reg", c->reset);
        qdev_prop_set_uint32(dev, "reset-key-reg", c->reset_key);
        if (mms->nand) {
            qlist_append_int(values, c->strap);
            qlist_append_int(values, STRAP_NAND);
        }
    }
    qdev_prop_set_array(dev, "ready", ready);
    qdev_prop_set_array(dev, "values", values);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, b->base);
}

/* The mask ROM's flash boot: the PERF image into SRAM, and jump. */
static void mc_boot_rom(MolchipMachineState *mms, const McSoCConfig *c,
                        BlockBackend *blk)
{
    g_autofree uint8_t *spl = g_malloc0(MC_SRAM_SIZE);
    uint32_t rom[2], load, len;
    int64_t size = blk_getlength(blk);

    if (size < PERF_HEADER || blk_pread(blk, 0, PERF_HEADER, spl, 0) < 0 ||
        ldl_le_p(spl) != PERF_MAGIC) {
        error_report("molchip: %s has no boot image at 0", mms->flash_file);
        exit(1);
    }
    load = ldl_le_p(spl + 4);
    len = ldl_le_p(spl + 8);
    if (load != c->sram_base + PERF_HEADER ||
        len > MC_SRAM_SIZE - PERF_HEADER || PERF_HEADER + len > size) {
        error_report("molchip: %s: a boot image for 0x%08x, 0x%x bytes: this "
                     "machine's SRAM is at 0x%08x", mms->flash_file, load,
                     len, (uint32_t)c->sram_base);
        exit(1);
    }
    if (blk_pread(blk, 0, PERF_HEADER + len, spl, 0) < 0) {
        error_report("molchip: cannot read %s", mms->flash_file);
        exit(1);
    }
    rom_add_blob_fixed("molchip.spl", spl, PERF_HEADER + len, c->sram_base);
    rom[0] = cpu_to_le32(0xE51FF004);       /* ldr pc, [pc, #-4] */
    rom[1] = cpu_to_le32(load);
    rom_add_blob_fixed("molchip.rom", rom, sizeof(rom), 0);
    if (c->rom_jump) {
        /* ldr r1, [r0, #4]; bx r1 */
        static const uint8_t jump[] = { 0x41, 0x68, 0x08, 0x47 };

        rom_add_blob_fixed("molchip.rom-jump", jump, sizeof(jump),
                           c->rom_jump);
    }
}

static const char *mc_nor_part(int64_t size)
{
    switch (size) {
    case 4 * MiB:
        return "w25q32";
    case 8 * MiB:
        return "w25q64";
    case 32 * MiB:
        return "w25q256";
    default:
        return "mx25l12805d";       /* 0xc22018, in both vendor U-Boots */
    }
}

static void mc_create_flash(MolchipMachineState *mms, DeviceState *dma,
                            BlockBackend *blk)
{
    DeviceState *spic = qdev_new("mc-spic"), *nor;

    qdev_prop_set_bit(spic, "nor", !mms->nand);
    if (mms->nand && blk) {
        qdev_prop_set_drive_err(spic, "drive", blk, &error_fatal);
    }
    mc_place(mms, spic, (McWired){ MC_SPIC_BASE, -1 });
    qdev_connect_gpio_out_named(spic, "dma-rx", 0,
                                qdev_get_gpio_in_named(dma, "req",
                                                       MC_REQ_SPIC_RX));
    qdev_connect_gpio_out_named(spic, "dma-tx", 0,
                                qdev_get_gpio_in_named(dma, "req",
                                                       MC_REQ_SPIC_TX));
    if (mms->nand) {
        return;
    }
    nor = qdev_new(mms->flash_type ? mms->flash_type
                                   : mc_nor_part(blk ? blk_getlength(blk)
                                                     : 0));
    if (blk) {
        qdev_prop_set_drive_err(nor, "drive", blk, &error_fatal);
    }
    qdev_realize_and_unref(nor, qdev_get_child_bus(spic, "ssi"),
                           &error_fatal);
    qdev_connect_gpio_out_named(spic, SSI_GPIO_CS, 0,
                                qdev_get_gpio_in_named(nor, SSI_GPIO_CS, 0));
}

static BlockBackend *mc_open_flash(MolchipMachineState *mms)
{
    DriveInfo *di = drive_get(IF_MTD, 0, 0);
    QDict *opts;
    Error *err = NULL;
    BlockBackend *blk;

    if (!mms->flash_file) {
        return di ? blk_by_legacy_dinfo(di) : NULL;
    }
    opts = qdict_new();
    qdict_put_str(opts, "driver", "raw");
    blk = blk_new_open(mms->flash_file, NULL, opts, BDRV_O_RDWR, &err);
    if (!blk) {
        error_reportf_err(err, "molchip: %s: ", mms->flash_file);
        exit(1);
    }
    return blk;
}

/* arm_load_kernel() registers one of these too, but a flash boot skips it. */
static void mc_cpu_reset(void *opaque)
{
    cpu_reset(CPU(opaque));
}

static void molchip_init(MachineState *machine)
{
    MolchipMachineState *mms = MOLCHIP_MACHINE(machine);
    const McSoCConfig *c = MOLCHIP_MACHINE_GET_CLASS(mms)->soc;
    static struct arm_boot_info binfo;
    MemoryRegion *sysmem = get_system_memory();
    MemoryRegion *bootrom = g_new(MemoryRegion, 1);
    MemoryRegion *sram = g_new(MemoryRegion, 1);
    MemoryRegion *iram = g_new(MemoryRegion, 1);
    MemoryRegion *scu = g_new(MemoryRegion, 1), *mr;
    DeviceState *cpu[MC_NUM_CPUS], *dev, *dma;
    BlockBackend *blk;
    SysBusDevice *sbd;

    for (int i = 0; i < MC_NUM_CPUS; i++) {
        Object *obj = object_new(machine->cpu_type);

        object_property_set_int(obj, "mp-affinity", c->mpidr + i,
                                &error_abort);
        object_property_set_int(obj, "reset-cbar", MC_PERIPH_BASE,
                                &error_abort);
        object_property_set_uint(obj, "cntfrq", c->cntfrq, &error_abort);
        object_property_set_bool(obj, "start-powered-off", i > 0,
                                 &error_abort);
        qdev_realize(DEVICE(obj), NULL, &error_fatal);
        cpu[i] = DEVICE(obj);
    }

    memory_region_add_subregion(sysmem, c->ram_base, machine->ram);
    memory_region_init_rom(bootrom, NULL, "molchip.bootrom", MC_BOOTROM_SIZE,
                           &error_fatal);
    memory_region_add_subregion(sysmem, 0, bootrom);
    create_unimplemented_device("molchip.periph", 0x02000000, 0x3E000000);
    memory_region_init_ram(sram, NULL, "molchip.sram", MC_SRAM_SIZE,
                           &error_fatal);
    memory_region_add_subregion(sysmem, c->sram_base, sram);
    /* the UART driver's receive rings: mc_dma64_uart.h */
    memory_region_init_ram(iram, NULL, "molchip.iram", MC_IRAM_SIZE,
                           &error_fatal);
    memory_region_add_subregion(sysmem, MC_IRAM_BASE, iram);
    /* the DSP's memories, where the I2S driver can put its buffers */
    for (int i = 0; c->i2s && i < ARRAY_SIZE(mc_dsp_ram); i++) {
        mr = g_new(MemoryRegion, 1);

        memory_region_init_ram(mr, NULL, mc_dsp_ram[i].name,
                               mc_dsp_ram[i].size, &error_fatal);
        memory_region_add_subregion(sysmem, mc_dsp_ram[i].base, mr);
    }

    mms->gic = qdev_new(TYPE_A15MPCORE_PRIV);
    qdev_prop_set_uint32(mms->gic, "num-cpu", MC_NUM_CPUS);
    qdev_prop_set_uint32(mms->gic, "num-irq", MC_NUM_SPI + 32);
    sbd = SYS_BUS_DEVICE(mms->gic);
    sysbus_realize_and_unref(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, MC_PERIPH_BASE);
    for (int i = 0; i < MC_NUM_CPUS; i++) {
        sysbus_connect_irq(sbd, i, qdev_get_gpio_in(cpu[i], ARM_CPU_IRQ));
        sysbus_connect_irq(sbd, MC_NUM_CPUS + i,
                           qdev_get_gpio_in(cpu[i], ARM_CPU_FIQ));
        sysbus_connect_irq(sbd, 2 * MC_NUM_CPUS + i,
                           qdev_get_gpio_in(cpu[i], ARM_CPU_VIRQ));
        sysbus_connect_irq(sbd, 3 * MC_NUM_CPUS + i,
                           qdev_get_gpio_in(cpu[i], ARM_CPU_VFIQ));
    }
    /* scu_enable() reads and writes the control register back */
    memory_region_init_ram(scu, NULL, "molchip.scu", 4 * KiB, &error_fatal);
    memory_region_add_subregion_overlap(sysmem, MC_PERIPH_BASE, scu, 1);

    blk = mc_open_flash(mms);
    if (blk && blk_getlength(blk) > 32 * MiB) {
        mms->nand = true;
    }

    for (int i = 0; i < ARRAY_SIZE(c->banks) && c->banks[i].name; i++) {
        mc_create_bank(mms, &c->banks[i]);
    }

    dma = qdev_new("mc-dma64");
    mc_place(mms, dma, (McWired){ MC_DMA_BASE, c->dma_irq });

    for (int i = 0; i < ARRAY_SIZE(c->uart) && c->uart[i].base; i++) {
        dev = qdev_new("fh-uart");
        qdev_prop_set_chr(dev, "chardev", serial_hd(i));
        qdev_prop_set_bit(dev, "dma-requests", true);
        mc_place(mms, dev, c->uart[i]);
        qdev_connect_gpio_out_named(dev, "dma-rx", 0,
                                    qdev_get_gpio_in_named(dma, "req",
                                                           c->uart_req[i]));
        qdev_connect_gpio_out_named(dev, "dma-tx", 0,
                                    qdev_get_gpio_in_named(dma, "req",
                                                           c->uart_req[i] + 1));
    }

    for (int i = 0; c->i2s && i < 4; i++) {
        dev = qdev_new("mc-i2s");
        qdev_prop_set_uint32(dev, "index", i);
        if (i == 3) {
            qdev_prop_set_uint32(dev, "mclk", 100000000);
            qdev_prop_set_uint8(dev, "sample-bits", 32);
        }
        if (MACHINE(mms)->audiodev) {
            qdev_prop_set_string(dev, "audiodev", MACHINE(mms)->audiodev);
        }
        mc_place(mms, dev, (McWired){ c->i2s + i * MiB, -1 });
        for (int d = 0; d < 2; d++) {
            qdev_connect_gpio_out_named(dev, "req", d,
                qdev_get_gpio_in_named(dma, "req", c->i2s_req + 2 * i + d));
        }
    }

    if (c->dw_timer) {
        dev = qdev_new("fh-timer");
        qdev_prop_set_uint32(dev, "num-timers", 3);
        qdev_prop_set_uint32(dev, "freq", 24000000);
    } else {
        dev = qdev_new("mc-timer");
    }
    mc_place(mms, dev, (McWired){ MC_TIMER_BASE, c->timer_irq });
    sysbus_create_simple("mc-systimer", MC_SYSTIMER_BASE, NULL);
    mc_place(mms, qdev_new("mc-rtc"), (McWired){ MC_RTC_BASE, c->rtc_irq });
    mc_place(mms, qdev_new("mc-wdt"), (McWired){ MC_WDT_BASE, c->wdt_irq });

    for (int i = 0; i < ARRAY_SIZE(c->gpio_irq) && c->gpio_irq[i]; i++) {
        mc_place(mms, qdev_new("mc-gpio"),
                 (McWired){ c->gpio_base + i * c->gpio_stride,
                            c->gpio_irq[i] });
    }
    for (int i = 0; i < ARRAY_SIZE(c->efuse) && c->efuse[i]; i++) {
        sysbus_create_simple("fh-efuse", c->efuse[i], NULL);
    }
    mc_place(mms, qdev_new("fh-aes"), c->aes);
    for (int i = 0; i < ARRAY_SIZE(c->i2c) && c->i2c[i].base; i++) {
        dev = qdev_new("dw-i2c");
        mc_place(mms, dev, c->i2c[i]);
        if (i == 0) {
            /* an ES8388: acw.ko's default, and the MC6850 boards' */
            i2c_slave_create_simple(I2C_BUS(qdev_get_child_bus(dev, "i2c")),
                                    "mc-codec", 0x10);
        }
    }
    mc_place(mms, mc_new_named(mms, "mc-ir", "ir"), c->ir);
    dev = mc_new_named(mms, "mc-pwm", "pwm");
    qdev_prop_set_uint32(dev, "channels", c->pwm_channels);
    mc_place(mms, dev, (McWired){ MC_PWM_BASE, -1 });
    if (c->adc.base) {
        mc_place(mms, mc_new_named(mms, "mc-adc", "adc"), c->adc);
    }
    if (c->spinlock) {
        sysbus_create_simple("mc-spinlock", c->spinlock, NULL);
    }
    for (int i = 0; i < ARRAY_SIZE(c->c2c) && c->c2c[i]; i++) {
        mc_create_bank(mms, &(McBank){ "c2c", c->c2c[i], 0x100 });
    }
    /* the DDR ports' traffic counters, which stay at 0 */
    for (int i = 0; i < 7; i++) {
        mc_create_bank(mms, &(McBank){ "perfmon", MC_PERFMON_BASE + i * MiB,
                                       0x400 });
    }

    for (int i = 0; i < ARRAY_SIZE(c->gmac) && c->gmac[i].base; i++) {
        dev = qdev_new("axera-eqos");
        qemu_configure_nic_device(dev, true, NULL);
        qdev_prop_set_uint8(dev, "phy-addr", c->phy_addr[i]);
        qdev_prop_set_uint32(dev, "phy-id", c->phy_id[i]);
        qdev_prop_set_bit(dev, "phy-paged", c->phy_id[i] == MC_EPHY_ID);
        mc_place(mms, dev, c->gmac[i]);
    }
    for (int i = 0; i < ARRAY_SIZE(c->usb) && c->usb[i].base; i++) {
        dev = qdev_new("dwc2-usb");
        object_property_add_const_link(OBJECT(dev), "dma-mr",
                                       OBJECT(sysmem));
        mc_place(mms, dev, c->usb[i]);
    }
    for (int i = 0; i < ARRAY_SIZE(c->sata) && c->sata[i].base; i++) {
        dev = qdev_new("sysbus-ahci");
        qdev_prop_set_uint32(dev, "num-ports", 1);
        mc_place(mms, dev, c->sata[i]);
    }

    if (c->vou) {
        dev = qdev_new("mc-vou");
        /* for screendump: head 0 HDMI; FY01 1 CVBS, FY10P 1 HD1, 2 CVBS */
        dev->id = g_strdup("vou");
        qdev_prop_set_uint32(dev, "version", c->media_version);
        mc_place(mms, dev, (McWired){ c->vou, c->vou_irq[0] });
        for (int i = 1; i < ARRAY_SIZE(c->vou_irq) && c->vou_irq[i]; i++) {
            sysbus_connect_irq(SYS_BUS_DEVICE(dev), i,
                               mc_irq(mms, c->vou_irq[i]));
        }
        sysbus_create_simple("mc-hdmi", c->hdmi, NULL);
        mc_place(mms, qdev_new("mc-jpeg"), c->jpeg);
        dev = qdev_new("mc-vppu");
        qdev_prop_set_uint32(dev, "version", c->media_version);
        mc_place(mms, dev, (McWired){ c->vppu, c->vppu_irq[0] });
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 1, c->vdma);
        for (int i = 1; i < ARRAY_SIZE(c->vppu_irq) && c->vppu_irq[i]; i++) {
            sysbus_connect_irq(SYS_BUS_DEVICE(dev), i,
                               mc_irq(mms, c->vppu_irq[i]));
        }
    }
    if (c->vdu.base) {
        mc_place(mms, qdev_new(c->media_version > 1 ? "mc-vdu2" : "mc-vdu"),
                 c->vdu);
    }
    if (c->vpu.base) {
        dev = qdev_new("mc-vpu");
        qdev_prop_set_uint32(dev, "version", c->media_version);
        mc_place(mms, dev, c->vpu);
    }
    if (c->bgm.base) {
        mc_place(mms, qdev_new(c->media_version > 1 ? "mc-bgm"
                                                    : "fh-v200-bgm"), c->bgm);
    }
    if (c->vdsp.base) {
        mc_place(mms, qdev_new("mc-vdsp"), c->vdsp);
    }
    if (c->nna.base) {
        mc_place(mms, qdev_new("mc-nna"), c->nna);
    }
    if (c->veu) {
        /* Fullhan's FH885xV200 encoder; its tables, which it has no use for */
        mr = g_new(MemoryRegion, 1);
        memory_region_init_ram(mr, NULL, "molchip.veu-tables", 0x4C000,
                               &error_fatal);
        memory_region_add_subregion_overlap(get_system_memory(),
                                            c->veu + 0x4000, mr, -1);
        if (c->media_version > 1) {
            mr = g_new(MemoryRegion, 1);
            memory_region_init_ram(mr, NULL, "molchip.veu-ctu", 256 * KiB,
                                   &error_fatal);
            memory_region_add_subregion(sysmem, c->veu + MiB, mr);
        }
        dev = qdev_new("fh-v200-veu");
        if (c->media_version == 1) {
            qdev_prop_set_uint32(dev, "fw-size", 0xC000);
            qdev_prop_set_uint32(dev, "job-offset", 0x9000);
            qdev_prop_set_bit(dev, "linear", true);
        }
        mc_place(mms, dev, (McWired){ c->veu + 0xC0000, c->veu_irq });
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 1, c->veu + 0x80000);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 2, c->veu);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 3, c->veu + 0x46000);
    }

    if (mms->flash_file && !machine->kernel_filename) {
        mc_boot_rom(mms, c, blk);
        mc_create_flash(mms, dma, blk);
        for (int i = 0; i < MC_NUM_CPUS; i++) {
            qemu_register_reset(mc_cpu_reset, cpu[i]);
        }
        return;
    }
    mc_create_flash(mms, dma, blk);
    binfo.ram_size = machine->ram_size;
    binfo.loader_start = c->ram_base;
    binfo.board_id = -1;
    binfo.psci_conduit = QEMU_PSCI_CONDUIT_DISABLED;
    /* no monitor: U-Boot enters the kernel in the secure state */
    binfo.secure_boot = true;
    arm_load_kernel(ARM_CPU(cpu[0]), machine, &binfo);
}

static char *molchip_get_flash_file(Object *obj, Error **errp)
{
    return g_strdup(MOLCHIP_MACHINE(obj)->flash_file);
}

static void molchip_set_flash_file(Object *obj, const char *value,
                                   Error **errp)
{
    MolchipMachineState *mms = MOLCHIP_MACHINE(obj);

    g_free(mms->flash_file);
    mms->flash_file = g_strdup(value);
}

static char *molchip_get_flash_type(Object *obj, Error **errp)
{
    return g_strdup(MOLCHIP_MACHINE(obj)->flash_type);
}

static void molchip_set_flash_type(Object *obj, const char *value,
                                   Error **errp)
{
    MolchipMachineState *mms = MOLCHIP_MACHINE(obj);

    g_free(mms->flash_type);
    mms->flash_type = g_strdup(value);
}

static bool molchip_get_nand(Object *obj, Error **errp)
{
    return MOLCHIP_MACHINE(obj)->nand;
}

static void molchip_set_nand(Object *obj, bool value, Error **errp)
{
    MOLCHIP_MACHINE(obj)->nand = value;
}

static void molchip_machine_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->init = molchip_init;
    mc->default_cpu_type = ARM_CPU_TYPE_NAME("cortex-a7");
    mc->min_cpus = mc->max_cpus = mc->default_cpus = MC_NUM_CPUS;
    mc->default_ram_size = 512 * MiB;
    mc->default_ram_id = "molchip.ram";
    mc->block_default_type = IF_IDE;
    mc->ignore_memory_transaction_failures = true;
    machine_add_audiodev_property(mc);
    object_class_property_add_str(oc, "flash-file", molchip_get_flash_file,
                                  molchip_set_flash_file);
    object_class_property_set_description(oc, "flash-file",
        "whole-flash image, boot image at 0 (a NAND one without OOB); "
        "erases and programs are written back to it");
    object_class_property_add_str(oc, "flash-type", molchip_get_flash_type,
                                  molchip_set_flash_type);
    object_class_property_set_description(oc, "flash-type",
        "m25p80 part the SPI NOR is modelled as; default: one of the "
        "image's size");
    object_class_property_add_bool(oc, "nand", molchip_get_nand,
                                   molchip_set_nand);
    object_class_property_set_description(oc, "nand",
        "the board has SPI NAND, not NOR; implied by an image over 32 MiB");
}

static void molchip_soc_class_init(ObjectClass *oc, const void *data)
{
    const McSoCConfig *soc = data;

    MACHINE_CLASS(oc)->desc = soc->desc;
    MOLCHIP_MACHINE_CLASS(oc)->soc = soc;
}

static const TypeInfo molchip_machine_types[] = {
    {
        .name          = TYPE_MOLCHIP_MACHINE,
        .parent        = TYPE_MACHINE,
        .abstract      = true,
        .instance_size = sizeof(MolchipMachineState),
        .class_size    = sizeof(MolchipMachineClass),
        .class_init    = molchip_machine_class_init,
        .interfaces    = arm_machine_interfaces,
    }, {
        .name          = MACHINE_TYPE_NAME("fy01"),
        .parent        = TYPE_MOLCHIP_MACHINE,
        .class_init    = molchip_soc_class_init,
        .class_data    = &fy01_soc,
    }, {
        .name          = MACHINE_TYPE_NAME("fy10p"),
        .parent        = TYPE_MOLCHIP_MACHINE,
        .class_init    = molchip_soc_class_init,
        .class_data    = &fy10p_soc,
    },
};

DEFINE_TYPES(molchip_machine_types)
