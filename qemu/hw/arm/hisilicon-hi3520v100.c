/*
 * HiSilicon Hi3520 V100 machine ("hi3520v100"): the 2008 DVR SoC, a
 * generation before the table-driven V1 parts of hisilicon.c.  It boots
 * from parallel NOR rather than SPI, has two DDR controllers and two
 * unlike cores, so it has a machine of its own.
 *
 * Two cores: an ARMv6 master that runs U-Boot and the main kernel (the
 * master rootfs's modules are "mod_unload ARMv6"; modelled as an arm1176)
 * and an ARM926EJ-S slave held in reset until the master releases it,
 * running its own U-Boot and a 2.6.24 "LINUX_2_6_24_SLAVE" kernel for the
 * media firmware ("tde run on slave arm").  The cores talk over IPCM.
 *
 * Layout read from a vendor DVR's NOR (master U-Boot 2008.10 "Sep 3 2010",
 * slave U-Boot "Aug 9 2010", slave kernel 2.6.24-rt1-hi3520v100, machine
 * 387):
 *
 *   0x00000000 the NOR, until SC_CTRL bit 8 drops the boot alias; then
 *              the 4 KiB ITCM the master U-Boot's start.S keeps its
 *              first stack in
 *   0x10000000 NAND controller: no NAND on these boards (U-Boot: "NAND:
 *              0 MiB"); the master kernel's driver selects a chip at +0x1c
 *              and waits for +0x20 bit 0, ready, which an idle one reads
 *   0x10070000 PL190 VIC, 32 lines, the master's (its kernel's init_irq)
 *   0x10080000 PL190 VIC, 32 lines, the slave's
 *   0x10090000 Ethernet (hisi-h2gmac), line 14: buffer addresses in, frames
 *              out by address FIFOs; a 100 Mb/s PHY at MDIO address 1
 *   0x100a0000 USB OHCI (line 22), the companion of the EHCI at 0x100b0000
 *              (line 23): -device usb-mouse drives the DVR's GUI
 *   0x100e0000 VEDU0, 0x100f0000 VEDU1 (hisi-vedu gen 1), lines 20 / 21:
 *              the slave's H.264 encoders; a job codes a captured picture
 *              as a channel's main and minor streams into their rings
 *   0x10100000 VIU, video capture (hisi-viu-v100), line 17: 16 channels
 *              from the four NVP1104s, D1 fields at 50 a second, each a
 *              test card naming its channel
 *   0x20000000 SP804 x3 at 0x10000 steps, at the 202 MHz bus clock / 2:
 *              the master kernel ticks on the first (0x20000000), the
 *              slave U-Boot and kernel on the third (0x20020000), each
 *              on line 4 of its own VIC
 *   0x20040000 SP805 watchdog: U-Boot arms it around the PLL setup and
 *              disarms it; not modelled
 *   0x20050000 system controller: hisi-sysctl, SCSYSID 0x35200100.  +0x50
 *              bit 1 runs the slave (0 holds it in reset), +0x74 bits 7:0
 *              are its boot address's top byte (slavestart: 0xE1)
 *   0x20080000 IPCM, the cores' mailbox (hisi-ipcm, PL320 layout):
 *              channel 0 the master's, channel 1 the slave's, each on
 *              line 31 of its core's VIC.  ipcmcom.ko on each side sends
 *              the other an initial message; the master's media modules
 *              wait for it ("IPCM_Check: remote not ready")
 *   0x20090000 PL011 uart:0, the master's console (serial0)
 *   0x200a0000 PL011 uart:1
 *   0x200b0000 PL011 uart:2, line 13: the slave's console (serial1)
 *   0x20130000 VOU, video output (hisi-vou-v100), line 19: the console
 *              shows its HD channel (VGA, 1024x768): the master's GUI
 *              (hifb, graphics layers) over the slave's live view (video
 *              layer, a mosaic the slave composes with the TDE)
 *   0x20140000 TDE, the 2D engine (hisi-tde-v100): both cores queue jobs
 *              (the master's GUI, the slave's video mosaic); each job's
 *              completion goes to the core that queued it, line 18
 *   0x20150000 GPIO0 (PL061): a bit-banged I2C bus on pins 0 (SDA) and 1
 *              (SCL) carries the NeoWine ALPU copy-protection chip
 *              (neowine-alpu, address 0x3D) the DVR app checks at start
 *   0x20110000 DDRC for DDR0 at 0xC0000000, 0x20120000 for DDR1 at
 *              0xE0000000: the slave's 32 MiB from 0xE0000000, the
 *              master's from 0xE2000000 (U-Boot at 0xE2500000)
 *   0x80000000 the NOR, CFI with the AMD command set, 128 KiB sectors
 *   0xB0000000 PCI host (hisi-hi3520v100-pci), line 29: registers, then
 *              the bus's I/O at 0xB0010000 and memory from 0xB0020000,
 *              addresses unchanged; configuration cycles by its DMA.
 *              At slot 1 the board's Acard ATP8624 SATA controller
 *              (atp862x): -drive if=ide,index=0..3 are its four ports
 *
 * Firmware boot (flash-file=): the master runs the NOR at 0.  start.S
 * reads the boot device from SYSSTAT (sysctl + 0x8c bits 6:5, 0 = NOR),
 * jumps to the NOR window, clears the remap, sets up the PLLs and both
 * DDRs and copies itself to 0xE2500000, waiting on sysctl + 0x8c bit 0
 * (PLL lock) and on SC_CTRL's mode status reading "normal".  With
 * slave_autostart=1 (or "slavestart") it copies the slave U-Boot from
 * 0x80200000 to 0xE1000000, the slave kernel and initrd to 0xE0300000 /
 * 0xE0A00000 and its environment to 0xE0080000, writes 0xE1 to +0x74 and
 * sets +0x50 bit 1.  The slave U-Boot moves to 0xE0500000 and boots its
 * kernel with ATAGs at 0xE0000100.  The master U-Boot passes ATAGs at
 * 0xE2000100, for a master kernel in its own RAM.
 *
 * -kernel boots on the master (kernel-core=master, ATAGs at 0xE2000100,
 * the slave parked) or, with kernel-core=slave, on an ARM926 alone (ATAGs
 * at 0xE0000100): the way to run a slave kernel without its U-Boot.
 *
 * Everything else (audio, the IR receiver, the RTC, the CRG) is storage
 * that reads as zero.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qobject/qdict.h"
#include "qemu/error-report.h"
#include "qemu/units.h"
#include "hw/arm/boot.h"
#include "hw/arm/machines-qom.h"
#include "hw/block/flash.h"
#include "hw/boards.h"
#include "hw/char/pl011.h"
#include "hw/core/split-irq.h"
#include "hw/i2c/i2c.h"
#include "chardev/char.h"
#include "migration/vmstate.h"
#include "hw/irq.h"
#include "hw/misc/unimp.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "hw/ide/ahci-pci.h"
#include "hw/ide/ide-dev.h"
#include "hw/pci/pci.h"
#include "net/net.h"
#include "system/address-spaces.h"
#include "system/block-backend.h"
#include "system/blockdev.h"
#include "system/reset.h"
#include "system/system.h"
#include "target/arm/arm-powerctl.h"
#include "target/arm/cpu.h"
#include "target/arm/cpregs.h"

#define HI3520V100_MACH         387
#define HI3520V100_SOC_ID       0x35200100

#define HI3520V100_ITCM_SIZE    (4 * KiB)
#define HI3520V100_VIC_MASTER   0x10070000
#define HI3520V100_VIC_SLAVE    0x10080000
#define HI3520V100_SYSCTL       0x20050000
#define HI3520V100_IPCM         0x20080000
#define HI3520V100_TDE          0x20140000
#define HI3520V100_VOU          0x20130000
#define HI3520V100_VIU          0x10100000
#define HI3520V100_VEDU0        0x100e0000
#define HI3520V100_PCI          0xb0000000
#define HI3520V100_GMAC         0x10090000
#define HI3520V100_OHCI         0x100a0000
#define HI3520V100_EHCI         0x100b0000
#define HI3520V100_UART_MCU     0x200b0000      /* UART2: the board MCU */
#define HI3520V100_SLAVE_RUN    0x50        /* bit 1: the slave runs */
#define HI3520V100_SLAVE_BOOT   0x74        /* bits 7:0: entry >> 24 */
#define HI3520V100_DDR0         0xC0000000
#define HI3520V100_DDR0_SIZE    (256 * MiB)
#define HI3520V100_DDR1         0xE0000000
#define HI3520V100_MASTER_RAM   0xE2000000  /* the master's ATAGs - 0x100 */
#define HI3520V100_NOR          0x80000000
#define HI3520V100_NOR_SECTOR   (128 * KiB)
#define HI3520V100_TIMER_HZ     101000000   /* 202 MHz bus clock / 2 */

#define TYPE_HI3520V100_MACHINE MACHINE_TYPE_NAME("hi3520v100")
OBJECT_DECLARE_SIMPLE_TYPE(Hi3520v100MachineState, HI3520V100_MACHINE)

struct Hi3520v100MachineState {
    MachineState parent_obj;
    char *flash_file;
    char *kernel_core;
    MemoryRegion boot_alias;
    MemoryRegion itcm;
    DeviceState *sysctl;
    ARMCPU *slave;          /* NULL when the ARM926 is the only core */
    bool slave_run;
    bool remapped;          /* SC_CTRL bit 8 has dropped the boot alias */
};

/*
 * Which VIC each block interrupts: the master's (0), the slave's (1) or
 * both (2).  From the kernels' boot logs: the ticks; uart:0 and uart:1 on
 * the master's line 12, uart:2 on line 13 of both.  The line of the
 * timer at 0x20010000 is a guess.
 */
static const struct {
    hwaddr base;
    int vic;
    int irq;
} hi3520v100_timers[] = {
    { 0x20000000, 0, 4 }, { 0x20010000, 0, 5 }, { 0x20020000, 1, 4 },
}, hi3520v100_uarts[] = {
    /* serial0 the master's console (uart:0), serial1 the slave's (uart:2) */
    { 0x20090000, 0, 12 }, { 0x200b0000, 2, 13 }, { 0x200a0000, 0, 12 },
};

static char *hi3520v100_get_flash_file(Object *obj, Error **errp)
{
    return g_strdup(HI3520V100_MACHINE(obj)->flash_file);
}

static void hi3520v100_set_flash_file(Object *obj, const char *value,
                                      Error **errp)
{
    Hi3520v100MachineState *s = HI3520V100_MACHINE(obj);

    g_free(s->flash_file);
    s->flash_file = g_strdup(value);
}

static char *hi3520v100_get_kernel_core(Object *obj, Error **errp)
{
    return g_strdup(HI3520V100_MACHINE(obj)->kernel_core);
}

static void hi3520v100_set_kernel_core(Object *obj, const char *value,
                                       Error **errp)
{
    Hi3520v100MachineState *s = HI3520V100_MACHINE(obj);

    if (strcmp(value, "master") && strcmp(value, "slave")) {
        error_setg(errp, "kernel-core must be master or slave");
        return;
    }
    g_free(s->kernel_core);
    s->kernel_core = g_strdup(value);
}

/* SC_CTRL bit 8: the NOR leaves address 0 to the ITCM */
static void hi3520v100_remap_clear(void *opaque, int n, int level)
{
    Hi3520v100MachineState *s = opaque;

    if (level) {
        s->remapped = true;
        memory_region_set_enabled(&s->boot_alias, false);
    }
}

/* sysctl + 0x50 bit 1: the ARM926 runs from (+0x74 & 0xff) << 24 */
static void hi3520v100_slave_run(void *opaque, int n, int level)
{
    Hi3520v100MachineState *s = opaque;
    uint64_t mpidr = arm_cpu_mp_affinity(s->slave);

    if (!!level == s->slave_run) {
        return;
    }
    s->slave_run = level;
    if (level) {
        uint32_t entry = object_property_get_uint(OBJECT(s->sysctl),
                                                  "cpu-boot-reg",
                                                  &error_abort) << 24;

        arm_set_cpu_on(mpidr, entry, 0, 1, false);
    } else {
        arm_set_cpu_off(mpidr);
    }
}

static void hi3520v100_reset(void *opaque)
{
    Hi3520v100MachineState *s = opaque;

    /*
     * The CPUs' own reset powers the ARM926 off again (start-powered-off)
     * and the sysctl run bit returns to its reset value, so only the
     * machine's view of both needs resetting here.
     */
    s->remapped = false;
    memory_region_set_enabled(&s->boot_alias, true);
    s->slave_run = false;
}

static int hi3520v100_post_load(void *opaque, int version_id)
{
    Hi3520v100MachineState *s = opaque;

    memory_region_set_enabled(&s->boot_alias, !s->remapped);
    return 0;
}

/*
 * State the machine keeps outside its devices: whether the boot alias
 * is gone (the sysctl does not redrive its outputs on load) and whether
 * the slave was released (the run-bit callback compares against it; the
 * ARM926's power state itself migrates with the CPU).
 */
static const VMStateDescription vmstate_hi3520v100 = {
    .name = "hi3520v100",
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = hi3520v100_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(remapped, Hi3520v100MachineState),
        VMSTATE_BOOL(slave_run, Hi3520v100MachineState),
        VMSTATE_END_OF_LIST()
    }
};

/* -kernel on the master: the slave stays parked until a release */
static void hi3520v100_write_secondary(ARMCPU *cpu,
                                       const struct arm_boot_info *info)
{
}

static void hi3520v100_reset_secondary(ARMCPU *cpu,
                                       const struct arm_boot_info *info)
{
}

static BlockBackend *hi3520v100_flash_blk(Hi3520v100MachineState *s,
                                          int64_t *len)
{
    DriveInfo *di = drive_get(IF_PFLASH, 0, 0);
    BlockBackend *blk = NULL;

    if (s->flash_file) {
        QDict *opts = qdict_new();
        Error *err = NULL;

        qdict_put_str(opts, "driver", "raw");
        blk = blk_new_open(s->flash_file, NULL, opts, BDRV_O_RDWR, &err);
        if (!blk) {
            error_reportf_err(err, "hi3520v100: %s: ", s->flash_file);
            exit(1);
        }
    } else if (di) {
        blk = blk_by_legacy_dinfo(di);
    }
    *len = blk ? blk_getlength(blk) : 16 * MiB;
    if (*len <= 0 || *len > 64 * MiB || *len % HI3520V100_NOR_SECTOR) {
        error_report("hi3520v100: the NOR image must be a whole number of "
                     "128 KiB sectors, up to 64 MiB");
        exit(1);
    }
    return blk;
}

static ARMCPU *hi3520v100_cpu(const char *type, bool powered_off)
{
    /* ARM926 / ARM1176 TCM region registers: U-Boot writes the ITCM's */
    static const ARMCPRegInfo tcm = {
        .name = "TCMREGION", .cp = 15, .crn = 9, .crm = 1, .opc1 = 0,
        .opc2 = CP_ANY, .access = PL1_RW,
        .type = ARM_CP_CONST | ARM_CP_OVERRIDE, .resetvalue = 0,
    };
    Object *cpu = object_new(type);

    object_property_set_bool(cpu, "start-powered-off", powered_off,
                             &error_fatal);
    qdev_realize(DEVICE(cpu), NULL, &error_fatal);
    define_one_arm_cp_reg(ARM_CPU(cpu), &tcm);
    return ARM_CPU(cpu);
}


/*
 * A peripheral's line to both cores' VICs, at the same number: either
 * core's driver may own the interrupt (the hardware raises it on both).
 */
static qemu_irq hi3520v100_both_vics(DeviceState **vic, int line)
{
    DeviceState *split = qdev_new(TYPE_SPLIT_IRQ);

    qdev_prop_set_uint16(split, "num-lines", 2);
    qdev_realize_and_unref(split, NULL, &error_fatal);
    qdev_connect_gpio_out(split, 0, qdev_get_gpio_in(vic[0], line));
    qdev_connect_gpio_out(split, 1, qdev_get_gpio_in(vic[1], line));
    return qdev_get_gpio_in(split, 0);
}
static void hi3520v100_init(MachineState *machine)
{
    static struct arm_boot_info binfo;
    Hi3520v100MachineState *s = HI3520V100_MACHINE(machine);
    MemoryRegion *sysmem = get_system_memory();
    MemoryRegion *ddr0 = g_new(MemoryRegion, 1);
    bool slave_only = s->kernel_core && !strcmp(s->kernel_core, "slave");
    ARMCPU *master, *arm926;
    DeviceState *vic[2], *dev;
    PFlashCFI02 *nor;
    BlockBackend *blk;
    Chardev *chr;
    int64_t nor_len;
    int n;

    if (slave_only && !machine->kernel_filename) {
        error_report("hi3520v100: kernel-core=slave needs -kernel");
        exit(1);
    }
    /* DDR1 sits at 0xE0000000: at most 512 MiB below 4 GiB */
    if (machine->ram_size > 4 * GiB - HI3520V100_DDR1) {
        error_report("hi3520v100: -m must be at most 512M (DDR1 at 0x%x)",
                     HI3520V100_DDR1);
        exit(1);
    }
    /* the slave's 32 MiB come first; the master needs RAM above them */
    if (!slave_only &&
        machine->ram_size <= HI3520V100_MASTER_RAM - HI3520V100_DDR1) {
        error_report("hi3520v100: -m must exceed 32M (the slave's share)");
        exit(1);
    }
    if (slave_only) {
        master = arm926 = hi3520v100_cpu(ARM_CPU_TYPE_NAME("arm926"), false);
    } else {
        master = hi3520v100_cpu(machine->cpu_type, false);
        arm926 = s->slave = hi3520v100_cpu(ARM_CPU_TYPE_NAME("arm926"), true);
    }

    memory_region_init_ram(ddr0, NULL, "hi3520v100.ddr0",
                           HI3520V100_DDR0_SIZE, &error_fatal);
    memory_region_add_subregion(sysmem, HI3520V100_DDR0, ddr0);
    memory_region_add_subregion(sysmem, HI3520V100_DDR1, machine->ram);

    blk = hi3520v100_flash_blk(s, &nor_len);
    nor = pflash_cfi02_register(HI3520V100_NOR, "hi3520v100.nor", nor_len,
                                blk, HI3520V100_NOR_SECTOR, 1, 2,
                                0x0001, 0x227e, 0x2221, 0x2201,
                                0x555, 0x2aa, 0);
    if (s->flash_file) {
        blk_unref(blk);     /* the pflash holds its own reference */
    }

    /* 0: the NOR's alias over the ITCM until the remap is cleared */
    memory_region_init_ram(&s->itcm, NULL, "hi3520v100.itcm",
                           HI3520V100_ITCM_SIZE, &error_fatal);
    memory_region_add_subregion(sysmem, 0, &s->itcm);
    memory_region_init_alias(&s->boot_alias, NULL, "hi3520v100.boot",
                             sysbus_mmio_get_region(SYS_BUS_DEVICE(nor), 0),
                             0, nor_len);
    memory_region_add_subregion_overlap(sysmem, 0, &s->boot_alias, 1);
    qemu_register_reset(hi3520v100_reset, s);
    vmstate_register_any(NULL, &vmstate_hi3520v100, s);

    /* kernel-core=slave: no master, its VIC interrupts nothing */
    vic[0] = sysbus_create_simple("pl190", HI3520V100_VIC_MASTER, NULL);
    if (!slave_only) {
        sysbus_connect_irq(SYS_BUS_DEVICE(vic[0]), 0,
                           qdev_get_gpio_in(DEVICE(master), ARM_CPU_IRQ));
        sysbus_connect_irq(SYS_BUS_DEVICE(vic[0]), 1,
                           qdev_get_gpio_in(DEVICE(master), ARM_CPU_FIQ));
    }
    vic[1] = sysbus_create_varargs("pl190", HI3520V100_VIC_SLAVE,
                                qdev_get_gpio_in(DEVICE(arm926), ARM_CPU_IRQ),
                                qdev_get_gpio_in(DEVICE(arm926), ARM_CPU_FIQ),
                                NULL);

    dev = s->sysctl = qdev_new("hisi-sysctl");
    qdev_prop_set_uint32(dev, "soc-id", HI3520V100_SOC_ID);
    qdev_prop_set_bit(dev, "byte-layout-id", true);
    /* SYSSTAT: PLL locked (bit 0), boot from NOR (bits 6:5 = 0) */
    qdev_prop_set_uint32(dev, "v1-chip-id-8c", 0x1);
    qdev_prop_set_uint32(dev, "cpu-run-offset", HI3520V100_SLAVE_RUN);
    qdev_prop_set_uint32(dev, "cpu-run-mask", 1 << 1);
    qdev_prop_set_uint32(dev, "cpu-boot-offset", HI3520V100_SLAVE_BOOT);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, HI3520V100_SYSCTL);
    qdev_connect_gpio_out_named(dev, "remap-clear", 0,
        qemu_allocate_irq(hi3520v100_remap_clear, s, 0));
    if (s->slave) {
        qdev_connect_gpio_out_named(dev, "cpu-run", 0,
            qemu_allocate_irq(hi3520v100_slave_run, s, 0));
    }

    for (n = 0; n < ARRAY_SIZE(hi3520v100_timers); n++) {
        dev = qdev_new("sp804");
        qdev_prop_set_uint32(dev, "freq0", HI3520V100_TIMER_HZ);
        qdev_prop_set_uint32(dev, "freq1", HI3520V100_TIMER_HZ);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, hi3520v100_timers[n].base);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           qdev_get_gpio_in(vic[hi3520v100_timers[n].vic],
                                            hi3520v100_timers[n].irq));
    }

    for (n = 0; n < ARRAY_SIZE(hi3520v100_uarts); n++) {
        int line = hi3520v100_uarts[n].irq;
        qemu_irq irq;

        if (hi3520v100_uarts[n].vic == 2) {
            dev = qdev_new(TYPE_SPLIT_IRQ);
            qdev_prop_set_uint16(dev, "num-lines", 2);
            qdev_realize_and_unref(dev, NULL, &error_fatal);
            qdev_connect_gpio_out(dev, 0, qdev_get_gpio_in(vic[0], line));
            qdev_connect_gpio_out(dev, 1, qdev_get_gpio_in(vic[1], line));
            irq = qdev_get_gpio_in(dev, 0);
        } else {
            irq = qdev_get_gpio_in(vic[hi3520v100_uarts[n].vic], line);
        }
        chr = serial_hd(n);
        /*
         * UART2 is the board MCU's link (the vendor McuServer polls an
         * 8051 there at 57600 8N1).  With no user chardev on that line in
         * a full-firmware boot, attach the modelled MCU so the app gets
         * its profile instead of hanging at "Unknow Vio Mode".
         */
        if (!chr && !slave_only &&
            hi3520v100_uarts[n].base == HI3520V100_UART_MCU) {
            chr = qemu_chardev_new(NULL, "chardev-hisi-mcu", NULL, NULL,
                                   &error_abort);
        }
        pl011_create(hi3520v100_uarts[n].base, irq, chr);
    }

    dev = qdev_new("hisi-regbank");
    qdev_prop_set_string(dev, "name", "hi3520v100.nandc");
    qdev_prop_set_uint32(dev, "size", 0x10000);
    qdev_prop_set_uint32(dev, "set-offset", 0x20);
    qdev_prop_set_uint32(dev, "set-bits", 1);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, 0x10000000);

    /* IPCM: channel 0 is the master's, channel 1 the slave's, line 31 */
    sysbus_create_varargs("hisi-ipcm", HI3520V100_IPCM,
                          qdev_get_gpio_in(vic[0], 31),
                          qdev_get_gpio_in(vic[1], 31), NULL);

    /* VIU: 16 capture channels, the slave's driver, line 17 */
    sysbus_create_simple("hisi-viu-v100", HI3520V100_VIU,
                         hi3520v100_both_vics(vic, 17));

    /*
     * USB 2.0 host, the master's: EHCI (line 23) with the OHCI (line 22)
     * as its companion, so a full-speed device (-device usb-mouse: the
     * DVR's GUI takes a USB mouse) lands on the OHCI
     */
    dev = qdev_new("platform-ehci-usb");
    qdev_prop_set_bit(dev, "companion-enable", true);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, HI3520V100_EHCI);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                       hi3520v100_both_vics(vic, 23));
    dev = qdev_new("sysbus-ohci");
    qdev_prop_set_string(dev, "masterbus", "usb-bus.0");
    qdev_prop_set_uint32(dev, "num-ports", 6);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, HI3520V100_OHCI);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                       hi3520v100_both_vics(vic, 22));

    /* Ethernet (the master's, line 14) */
    dev = qdev_new("hisi-h2gmac");
    qemu_configure_nic_device(dev, true, NULL);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, HI3520V100_GMAC);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                       hi3520v100_both_vics(vic, 14));

    /* PCI host (the master's, line 29): its I/O and memory windows */
    dev = qdev_new("hisi-hi3520v100-pci");
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, HI3520V100_PCI);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 1, HI3520V100_PCI + 0x10000);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 2, HI3520V100_PCI + 0x20000);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                       hi3520v100_both_vics(vic, 29));
    /*
     * The DVR's disk controller, an Acard ATP8624 (four SATA ports; the
     * firmware's atp8624.ko), at slot 1: -drive if=ide,index=0..3
     */
    {
        PCIBus *pci = PCI_BUS(qdev_get_child_bus(dev, "pci"));
        PCIDevice *sata = pci_create_simple(pci, PCI_DEVFN(1, 0), "atp862x");
        DriveInfo *hd[4];

        ide_drive_get(hd, ARRAY_SIZE(hd));
        ahci_ide_create_devs(&ICH9_AHCI(sata)->ahci, hd);
    }

    /* VEDU0 / VEDU1: H.264 encoders, the slave's, lines 20 / 21 */
    for (n = 0; n < 2; n++) {
        dev = qdev_new("hisi-vedu");
        qdev_prop_set_uint8(dev, "gen", 1);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0,
                        HI3520V100_VEDU0 + n * 0x10000);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           hi3520v100_both_vics(vic, 20 + n));
    }

    /* VOU: the slave's VO driver owns its line, 19 */
    sysbus_create_simple("hisi-vou-v100", HI3520V100_VOU,
                         hi3520v100_both_vics(vic, 19));

    /* TDE: one engine for both cores, each completing on its line 18 */
    sysbus_create_varargs("hisi-tde-v100", HI3520V100_TDE,
                          qdev_get_gpio_in(vic[0], 18),
                          qdev_get_gpio_in(vic[1], 18), NULL);

    /*
     * GPIO0 (PL061) at 0x20150000 and its bit-banged I2C bus (gpioi2c.ko:
     * SDA = pin 0, SCL = pin 1).  The lines are open-drain with pull-ups,
     * so a pin reads high when released; the hisi-gpio-i2c bridge turns
     * them into a normal I2C bus.  On it sit the DVR app's NeoWine ALPU
     * copy-protection chip (0x3D) and the NVP1104 analog-video decoder
     * (one channel per address 0x38..0x3b); without them the app hangs on
     * its ALPU check or stops with "Unknow Vio Mode".
     */
    dev = qdev_new("pl061");
    qdev_prop_set_uint8(dev, "pullups", 0x3);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, 0x20150000);
    {
        DeviceState *bridge = qdev_new("hisi-gpio-i2c");
        I2CBus *i2c;

        sysbus_realize_and_unref(SYS_BUS_DEVICE(bridge), &error_fatal);
        i2c = I2C_BUS(qdev_get_child_bus(bridge, "i2c"));
        qdev_connect_gpio_out(dev, 0,
                              qdev_get_gpio_in_named(bridge, "sda", 0));
        qdev_connect_gpio_out(dev, 1,
                              qdev_get_gpio_in_named(bridge, "scl", 0));
        qdev_connect_gpio_out_named(bridge, "sda-out", 0,
                                    qdev_get_gpio_in(dev, 0));
        i2c_slave_create_simple(i2c, "neowine-alpu", 0x3d);
        /* four 4-channel NVP1104s = a 16-channel DVR, at 0x38..0x3b */
        for (n = 0; n < 4; n++) {
            i2c_slave_create_simple(i2c, "nextchip-nvp1104", 0x38 + n);
        }
    }

    create_unimplemented_device("hi3520v100.apb-low", 0x10000000, 0x200000);
    create_unimplemented_device("hi3520v100.apb", 0x20000000, 0x200000);

    binfo.board_id = HI3520V100_MACH;
    if (slave_only) {
        binfo.loader_start = HI3520V100_DDR1;
        binfo.ram_size = machine->ram_size;
    } else {
        binfo.loader_start = HI3520V100_MASTER_RAM;
        binfo.ram_size = machine->ram_size -
                         (HI3520V100_MASTER_RAM - HI3520V100_DDR1);
        binfo.write_secondary_boot = hi3520v100_write_secondary;
        binfo.secondary_cpu_reset_hook = hi3520v100_reset_secondary;
    }
    arm_load_kernel(master, machine, &binfo);
}

static void hi3520v100_machine(MachineClass *mc)
{
    ObjectClass *oc = OBJECT_CLASS(mc);

    mc->desc = "HiSilicon Hi3520 V100 (ARM1176 master + ARM926 slave, DVR)";
    mc->init = hi3520v100_init;
    mc->default_cpu_type = ARM_CPU_TYPE_NAME("arm1176");
    mc->default_ram_size = 256 * MiB;
    mc->default_ram_id = "hi3520v100.ddr1";
    /* the master and the slave; TCG sizes its contexts from this */
    mc->min_cpus = mc->max_cpus = mc->default_cpus = 2;
    mc->ignore_memory_transaction_failures = true;
    object_class_property_add_str(oc, "flash-file", hi3520v100_get_flash_file,
                                  hi3520v100_set_flash_file);
    object_class_property_set_description(oc, "flash-file",
        "Parallel NOR image (a flat dump); erases and programs are written "
        "back to it");
    object_class_property_add_str(oc, "kernel-core",
                                  hi3520v100_get_kernel_core,
                                  hi3520v100_set_kernel_core);
    object_class_property_set_description(oc, "kernel-core",
        "Core -kernel boots: master (default; ATAGs at 0xE2000100, the "
        "ARM926 parked) or slave (an ARM926 alone, ATAGs at 0xE0000100)");
}

DEFINE_MACHINE_EXTENDED("hi3520v100", MACHINE, Hi3520v100MachineState,
                        hi3520v100_machine, false, arm_machine_interfaces)
