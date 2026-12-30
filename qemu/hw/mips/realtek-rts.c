/*
 * Realtek RTS3903 (Lexra Taroko) IP-camera SoC machine.
 *
 * Boots a stock camera's Linux 3.10.27 from its SPI NOR dump, to its RTSP
 * stream.
 * Addresses and interrupts are the vendor kernel's own platform resources
 * (arch/rlx/bsp/bspchip.h): IRQ 0-7 are the CPU's IP lines, IRQ 8-15 its
 * LOPI lines, and there is no other interrupt controller or timer.
 *
 * With flash-file= alone the CPU starts in the flash, as on the chip, and
 * the image's own U-Boot trains the DDR and boots; -kernel skips it.
 *
 * The picture path is the ISP (rts-isp, at its MCU's mailbox) in front of
 * /machine/scene, OSD2, the JPEG encoder and a Hantro H1 for H.264 (xm-h1).
 * The USB device port and MIPI are not modelled: like anything else with no
 * model, their registers read as zero and are logged (-d unimp).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "qemu/units.h"
#include "hw/block/flash.h"
#include "hw/boards.h"
#include "hw/char/serial-mm.h"
#include "hw/i2c/i2c.h"
#include "hw/i2c/image-sensor.h"
#include "hw/loader.h"
#include "hw/mips/mips.h"
#include "hw/mips/realtek-rts.h"#include "hw/qdev-clock.h"
#include "hw/qdev-properties.h"
#include "hw/qdev-properties-system.h"
#include "hw/sd/sd.h"
#include "hw/ssi/ssi.h"
#include "hw/sysbus.h"
#include "hw/usb/hcd-ehci.h"
#include "hw/usb/hcd-ohci.h"
#include "net/net.h"
#include "system/block-backend-global-state.h"
#include "system/block-backend-io.h"
#include "system/blockdev.h"
#include "qobject/qdict.h"
#include "system/system.h"
#include "target/mips/cpu.h"
#include "qemu/log.h"
#include "hw/irq.h"
#include "hw/or-irq.h"
#include "system/address-spaces.h"
#include "system/reset.h"

/* Three 16550s, 24 MHz, all on CPU interrupt 6 (kernel bsp_serial_init) */
#define RTS3903_UART_BASE   0x18810000
#define RTS3903_UART_IRQ    6
#define RTS3903_QSPI_BASE   0x18030000
#define RTS3903_QSPI_IRQ    5
#define RTS3903_SD_BASE     0x18300000
#define RTS3903_SD_IRQ      9
#define RTS3903_ETH_BASE    0x18400000
#define RTS3903_ETH_IRQ     10
#define RTS3903_EHCI_BASE   0x18100000
#define RTS3903_OHCI_BASE   0x18180000
#define RTS3903_USB_IRQ     11
#define RTS3903_GPIO_BASE   0x18800000
#define RTS3903_PWM_BASE    0x18820000
#define RTS3903_ADC_BASE    0x18840000
#define RTS3903_RTC_BASE    0x18850000
#define RTS3903_SYS_BASE    0x18860000
#define RTS3903_XB2_BASE    0x18870000
#define RTS3903_I2C_BASE    0x18880000
#define RTS3903_DDRC_BASE   0x18010000
#define RTS3903_DMAC_BASE   0x18020000
#define RTS3903_DMAC_IRQ    4
#define RTS3903_DDRPHY_BASE 0x18080000
#define RTS3903_ISP_BASE    0x18040000
#define RTS3903_OSD2_BASE   0x1805c000
#define RTS3903_JPG_BASE    0x1805e000
#define RTS3903_VIDEO_IRQ   13
#define RTS3903_H264_BASE   0x18060000
#define RTS3903_H264_IRQ    12
#define RTS3903_AUDIO_BASE  0x18500000
#define RTS3903_AUDIO_IRQ   14
#define RTS3903_CRYPTO_BASE 0x18600000
#define RTS3903_CRYPTO_IRQ  8
/* The flash, readable in place where the CPU starts */
#define RTS3903_XIP_BASE    0x1fc00000
#define RTS3903_XIP_SIZE    (4 * MiB)
#define KSEG0               0x80000000u
#define RTS3903_CPU_HZ      500000000
/* U-Boot's argv / envp: free RAM between the vectors and the kernel */
#define RTS3903_BOOTPARAM   0x2000

/* Everything on the bus with no model of its own */
static uint64_t rts3903_mmio_log_read(void *opaque, hwaddr addr, unsigned size)
{
    qemu_log_mask(LOG_UNIMP, "rts3903: read  0x%08x size %u\n",
                  (uint32_t)((uintptr_t)opaque + addr), size);
    return 0;
}

static void rts3903_mmio_log_write(void *opaque, hwaddr addr, uint64_t val,
                                   unsigned size)
{
    qemu_log_mask(LOG_UNIMP, "rts3903: write 0x%08x size %u value 0x%08x\n",
                  (uint32_t)((uintptr_t)opaque + addr), size, (uint32_t)val);
}

static const MemoryRegionOps rts3903_mmio_log_ops = {
    .read = rts3903_mmio_log_read,
    .write = rts3903_mmio_log_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

static const char *const rts3903_bootargs =
    "console=ttyS1,115200 "
    "rts-quadspi.channels=dual "
    "mtdparts=m25p80:256k(boot),64k(conf),1728k(kernel),1M(rom),"
    "2M(rootfs),3008k(ipc),64k(conf.bak),-@0(all) "
    "root=/dev/mtdblock4 ro rootfstype=squashfs";

#define TYPE_RTS3903_MACHINE MACHINE_TYPE_NAME("rts3903")
OBJECT_DECLARE_SIMPLE_TYPE(RtsMachineState, RTS3903_MACHINE)

struct RtsMachineState {
    MachineState parent_obj;

    MIPSCPU *cpu;
    Clock *cpuclk;
    MemoryRegion unimp[4];
    MemoryRegion xip;
    DeviceState *flash;
    char *flash_file;
    char *sensor;
    uint32_t entry;
    uint32_t argc;
};

/*
 * What U-Boot's bootm leaves: argv[0] unused, argv[1..] the words of
 * bootargs, envp "name=value" strings; both arrays of KSEG0 pointers.
 */
static void rts3903_boot_params(RtsMachineState *rms, const char *cmdline)
{
    uint64_t ram_size = MACHINE(rms)->ram_size;
    g_auto(GStrv) w = g_strsplit(cmdline, " ", -1);
    g_autofree char *mem = g_strdup_printf("memsize=0x%" PRIx64, ram_size);
    g_autofree char *freq = g_strdup_printf("cpufreq=%u", RTS3903_CPU_HZ);
    const char *env[] = { mem, freq, NULL };
    g_autofree uint8_t *page = g_malloc0(0x2000);
    uint32_t str = 0x800;

    assert(g_strv_length(w) < 0xff && strlen(cmdline) < 0x1000);
    for (int i = 0; w[i]; i++) {
        stl_le_p(page + 4 * (i + 1), KSEG0 + RTS3903_BOOTPARAM + str);
        strcpy((char *)page + str, w[i]);
        str += strlen(w[i]) + 1;
    }
    stl_le_p(page, KSEG0 + RTS3903_BOOTPARAM + 0x7fc);
    for (int i = 0; env[i]; i++) {
        stl_le_p(page + 0x400 + 4 * i, KSEG0 + RTS3903_BOOTPARAM + str);
        strcpy((char *)page + str, env[i]);
        str += strlen(env[i]) + 1;
    }
    rom_add_blob_fixed("bootparam", page, 0x2000, RTS3903_BOOTPARAM);
    rms->argc = g_strv_length(w) + 1;
}

static void rts3903_cpu_reset(void *opaque)
{
    RtsMachineState *rms = opaque;
    CPUMIPSState *env = &rms->cpu->env;

    cpu_reset(CPU(rms->cpu));
    if (!rms->entry) {
        /* U-Boot runs in place, from the flash as it is now */
        g_autofree uint8_t *boot = g_malloc(RTS3903_XIP_SIZE);

        if (blk_pread(m25p80_get_blk(rms->flash), 0, RTS3903_XIP_SIZE, boot,
                      0) < 0) {
            error_report("rts3903: cannot read the flash image");
            exit(1);
        }
        address_space_write_rom(&address_space_memory, RTS3903_XIP_BASE,
                                MEMTXATTRS_UNSPECIFIED, boot,
                                RTS3903_XIP_SIZE);
        return;
    }
    env->CP0_Status &= ~((1 << CP0St_BEV) | (1 << CP0St_ERL));
    env->active_tc.PC = (int32_t)rms->entry;
    env->active_tc.gpr[4] = rms->argc;
    env->active_tc.gpr[5] = (int32_t)(KSEG0 + RTS3903_BOOTPARAM);
    env->active_tc.gpr[6] = (int32_t)(KSEG0 + RTS3903_BOOTPARAM + 0x400);
    env->active_tc.gpr[7] = MACHINE(rms)->ram_size;
}

/* --- flash -------------------------------------------------------------- */

static const char *rts3903_flash_part(int64_t size)
{
    switch (size) {
    case 8 * MiB:
        return "w25q64";
    case 16 * MiB:
        return "mx25l12805d";
    default:
        error_report("rts3903: a %" PRId64 "-byte flash image is not a whole "
                     "8 or 16 MiB SPI NOR; an ipctool backup has to be "
                     "flattened first (docs/realtek.md)", size);
        exit(1);
    }
}

static void rts3903_create_flash(RtsMachineState *rms, DeviceState *qspi)
{
    DriveInfo *di = drive_get(IF_MTD, 0, 0);
    BlockBackend *blk = NULL;
    DeviceState *flash;

    if (rms->flash_file) {
        QDict *opts = qdict_new();
        Error *err = NULL;

        qdict_put_str(opts, "driver", "raw");
        blk = blk_new_open(rms->flash_file, NULL, opts, BDRV_O_RDWR, &err);
        if (!blk) {
            error_reportf_err(err, "rts3903: %s: ", rms->flash_file);
            exit(1);
        }
    } else if (di) {
        blk = blk_by_legacy_dinfo(di);
    }
    flash = qdev_new(rts3903_flash_part(blk ? blk_getlength(blk) : 8 * MiB));
    rms->flash = flash;
    if (blk) {
        qdev_prop_set_drive_err(flash, "drive", blk, &error_fatal);
    }
    qdev_realize_and_unref(flash, qdev_get_child_bus(qspi, "spi"),
                           &error_fatal);
    sysbus_connect_irq(SYS_BUS_DEVICE(qspi), 1,
                       qdev_get_gpio_in_named(flash, SSI_GPIO_CS, 0));
    if (rms->flash_file) {
        /* the device holds its own reference on the node */
        blk_unref(blk);
    }
}

/* --- machine ------------------------------------------------------------ */

static void rts3903_load_kernel(RtsMachineState *rms)
{
    MachineState *machine = MACHINE(rms);
    const char *cmdline = machine->kernel_cmdline;
    g_autofree uint8_t *buf = NULL;
    g_autoptr(GError) gerr = NULL;
    gsize len;
    uint32_t load, size;

    if (!g_file_get_contents(machine->kernel_filename, (gchar **)&buf, &len,
                             &gerr)) {
        error_report("rts3903: %s", gerr->message);
        exit(1);
    }
    /* The vendor's uImage is "uncompressed": its payload unpacks itself */
    if (len <= 64 || ldl_be_p(buf) != 0x27051956) {
        error_report("rts3903: %s is not a uImage", machine->kernel_filename);
        exit(1);
    }
    size = ldl_be_p(buf + 12);
    load = ldl_be_p(buf + 16) & 0x1fffffff;
    if (buf[31] != 0 || size > len - 64 || load >= machine->ram_size ||
        size > machine->ram_size - load) {
        error_report("rts3903: %s: a compressed, truncated or misplaced "
                     "uImage", machine->kernel_filename);
        exit(1);
    }
    rom_add_blob_fixed("kernel", buf + 64, size, load);
    rms->entry = ldl_be_p(buf + 20);
    rts3903_boot_params(rms, cmdline && *cmdline ? cmdline :
                        rts3903_bootargs);
}

static DeviceState *rts3903_or(int lines, qemu_irq out)
{
    DeviceState *dev = qdev_new(TYPE_OR_IRQ);

    object_property_set_int(OBJECT(dev), "num-lines", lines, &error_fatal);
    qdev_realize_and_unref(dev, NULL, &error_fatal);
    qdev_connect_gpio_out(dev, 0, out);
    return dev;
}

static void rts3903_create_usb(CPUMIPSState *env)
{
    DeviceState *irq = rts3903_or(2, env->lx_irq[RTS3903_USB_IRQ - 8]);
    DeviceState *ehci, *ohci;

    /* One port; a full- or low-speed device goes to the OHCI */
    ehci = qdev_new(TYPE_NPCM7XX_EHCI);
    object_property_set_bool(OBJECT(ehci), "companion-enable", true,
                             &error_fatal);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(ehci), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(ehci), 0, RTS3903_EHCI_BASE);
    sysbus_connect_irq(SYS_BUS_DEVICE(ehci), 0, qdev_get_gpio_in(irq, 0));

    ohci = qdev_new(TYPE_SYSBUS_OHCI);
    object_property_set_str(OBJECT(ohci), "masterbus", "usb-bus.0",
                            &error_fatal);
    qdev_prop_set_uint32(ohci, "num-ports", 1);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(ohci), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(ohci), 0, RTS3903_OHCI_BASE);
    sysbus_connect_irq(SYS_BUS_DEVICE(ohci), 0, qdev_get_gpio_in(irq, 1));
}

static void rts3903_create_sd(CPUMIPSState *env)
{
    DeviceState *sd = sysbus_create_simple("rts-sdhc", RTS3903_SD_BASE,
                                           env->lx_irq[RTS3903_SD_IRQ - 8]);
    DriveInfo *di = drive_get(IF_SD, 0, 0);

    if (di) {
        DeviceState *card = qdev_new(TYPE_SD_CARD);

        qdev_prop_set_drive_err(card, "drive", blk_by_legacy_dinfo(di),
                                &error_fatal);
        qdev_realize_and_unref(card, qdev_get_child_bus(sd, "sd-bus"),
                               &error_fatal);
    }
}

/* The ISP, OSD2 and the JPEG encoder share an interrupt */
static void rts3903_create_video(RtsMachineState *rms, CPUMIPSState *env)
{
    DeviceState *irq = rts3903_or(3, env->lx_irq[RTS3903_VIDEO_IRQ - 8]);
    DeviceState *scene = qdev_new("hisi-scene"), *dev;

    object_property_add_child(OBJECT(rms), "scene", OBJECT(scene));
    qdev_realize_and_unref(scene, NULL, &error_fatal);

    if (strcmp(rms->sensor, "none") && !image_sensor_known(rms->sensor)) {
        /* lists the catalogue and exits */
        image_sensor_create(NULL, rms->sensor);
    }
    dev = qdev_new("rts-isp");
    object_property_set_link(OBJECT(dev), "scene", OBJECT(scene),
                             &error_fatal);
    qdev_prop_set_string(dev, "sensor", rms->sensor);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, RTS3903_ISP_BASE);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, qdev_get_gpio_in(irq, 0));

    sysbus_create_simple("rts-osd2", RTS3903_OSD2_BASE,
                         qdev_get_gpio_in(irq, 1));
    sysbus_create_simple("rts-jpgenc", RTS3903_JPG_BASE,
                         qdev_get_gpio_in(irq, 2));

    /*
     * The vendor's encoder library initialises on any 0x4831 product, but
     * waits for a job on builds 0x4810 and 0x7011 alone, so the chip has one
     * of these; which one is not known.  Both stream.
     */
    dev = qdev_new("xm-h1");
    qdev_prop_set_uint32(dev, "id", 0x48314810);
    /*
     * The library clears its done flag after it has started a job, so an
     * interrupt from inside the start is lost.  7 ms for a 720p picture.
     */
    qdev_prop_set_uint32(dev, "mb-ns", 2000);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, RTS3903_H264_BASE);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                       env->lx_irq[RTS3903_H264_IRQ - 8]);
}

static void rts3903_create_audio(MachineState *machine, CPUMIPSState *env)
{
    DeviceState *dev = qdev_new("rts-audio");

    if (machine->audiodev) {
        qdev_prop_set_string(dev, "audiodev", machine->audiodev);
    }
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, RTS3903_AUDIO_BASE);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                       env->lx_irq[RTS3903_AUDIO_IRQ - 8]);
}

static void rts3903_init(MachineState *machine)
{
    RtsMachineState *rms = RTS3903_MACHINE(machine);
    MemoryRegion *sysmem = get_system_memory();
    DeviceState *cpu, *others, *dev;
    CPUMIPSState *env;

    rms->cpuclk = clock_new(OBJECT(machine), "cpuclk");
    clock_set_hz(rms->cpuclk, RTS3903_CPU_HZ);

    cpu = qdev_new(machine->cpu_type);
    qdev_connect_clock_in(cpu, "clk-in", rms->cpuclk);
    qdev_realize(cpu, NULL, &error_fatal);
    rms->cpu = MIPS_CPU(cpu);
    env = &rms->cpu->env;

    cpu_mips_irq_init_cpu(rms->cpu);
    cpu_mips_clock_init(rms->cpu);
    cpu_mips_lx_irq_init_cpu(rms->cpu);
    /* The CP0 timer is LOPI 7: the kernel takes it as IRQ 8 + 7 */
    env->irq[7] = env->lx_irq[7];

    memory_region_add_subregion(sysmem, 0, machine->ram);
    /*
     * The DRAM repeats through the bottom 256 MiB: U-Boot sizes it by
     * writing below 256, 128 and 64 MiB and looking what survives.
     */
    for (hwaddr at = machine->ram_size; at + machine->ram_size <= 256 * MiB;
         at += machine->ram_size) {
        MemoryRegion *wrap = g_new(MemoryRegion, 1);

        memory_region_init_alias(wrap, OBJECT(machine), "rts3903.dram-wrap",
                                 machine->ram, 0, machine->ram_size);
        memory_region_add_subregion(sysmem, at, wrap);
    }

    for (int i = 0; i < ARRAY_SIZE(rms->unimp); i++) {
        hwaddr base = 0x18000000 + (hwaddr)i * 0x01000000;
        g_autofree char *name = g_strdup_printf("rts3903.mmio.%d", i);

        memory_region_init_io(&rms->unimp[i], OBJECT(machine),
                              &rts3903_mmio_log_ops, (void *)(uintptr_t)base,
                              name, 0x01000000);
        memory_region_add_subregion_overlap(sysmem, base, &rms->unimp[i], -1);
    }

    /* The slow blocks share CPU interrupt 6 */
    others = rts3903_or(6, env->irq[RTS3903_UART_IRQ]);

    if (kernel_filename) {
        uint64_t entry = 0;
        ssize_t ksize;
        hwaddr kernel_paddr = 0;
        g_autofree char *cmdline = NULL;

        if (!kernel_cmdline || !*kernel_cmdline) {
            kernel_cmdline = rts3903_bootargs;
        }
        /*
         * WIP loader: RTS3903 stock uImage is uncompressed, load=entry=0x804bfc10.
         * For now load the full image file at phys(load) and set PC=entry.
         * TODO: parse uImage header properly and strip 64-byte header.
         */
        {
            g_autofree uint8_t *buf = NULL;
            gsize len = 0;
            if (g_file_get_contents(kernel_filename, (gchar **)&buf, &len, NULL)) {
                hwaddr paddr = 0x004bfc10; /* KSEG0 0x804bfc10 */
                if (len > 64 && buf[0] == 0x27 && buf[1] == 0x05 && buf[2] == 0x19 && buf[3] == 0x56) {
                    uint32_t ih_load = ((uint32_t)buf[16] << 24) | ((uint32_t)buf[17] << 16) | ((uint32_t)buf[18] << 8) | buf[19];
                    uint32_t ih_ep   = ((uint32_t)buf[20] << 24) | ((uint32_t)buf[21] << 16) | ((uint32_t)buf[22] << 8) | buf[23];
                    uint32_t ih_size = ((uint32_t)buf[12] << 24) | ((uint32_t)buf[13] << 16) | ((uint32_t)buf[14] << 8) | buf[15];
                    /*
                     * Stock RTS3903 uImage: uncompressed, load=entry=0x804bfc10.
                     * Entry stub clears BSS and jumps to internal decompressor/relocator
                     * which then jumps to the real kernel entry (observed 0x803bb550).
                     */
                    paddr = ih_load & 0x1fffffff;
                    entry = ih_ep;
                    rom_add_blob_fixed("kernel", buf + 64, ih_size, paddr);
                    ksize = ih_size;
                    kernel_paddr = paddr;
                    error_report("rts3903: loaded uImage payload size=0x%x load=0x%08x entry=0x%08x (paddr=0x%08x)",
                                 ih_size, ih_load, ih_ep, (uint32_t)paddr);
                } else {
                    entry = 0x804bfc10;
                    rom_add_blob_fixed("kernel", buf, len, paddr);
                    ksize = len;
                    kernel_paddr = paddr;
                    error_report("rts3903: loaded raw kernel size=%zd at 0x%08x entry=0x%08x",
                                 ksize, (uint32_t)paddr, (uint32_t)entry);
                }
            } else {
                ksize = -1;
            }
        }
        if (ksize > 0) {
            MIPSCPU *mcpu = MIPS_CPU(cpu);
            CPUMIPSState *env = &mcpu->env;
            hwaddr initrd_offset = 0;
            ssize_t initrd_size = 0;
            cmdline = g_strdup(kernel_cmdline);

            if (machine->initrd_filename) {
                int64_t isize = get_image_size(machine->initrd_filename, NULL);
                if (isize <= 0) {
                    error_report("rts3903: could not get initrd size '%s'",
                                 machine->initrd_filename);
                    exit(1);
                }
                initrd_offset = ROUND_UP(machine->ram_size - (hwaddr)isize - 128 * KiB,
                                         INITRD_PAGE_SIZE);
                if (initrd_offset < kernel_paddr + (hwaddr)ksize) {
                    error_report("rts3903: memory too small for initrd '%s'",
                                 machine->initrd_filename);
                    exit(1);
                }
                initrd_size = load_image_targphys(machine->initrd_filename,
                                                  initrd_offset,
                                                  machine->ram_size - initrd_offset,
                                                  NULL);
                if (initrd_size < 0) {
                    error_report("rts3903: could not load initrd '%s'",
                                 machine->initrd_filename);
                    exit(1);
                }
                {
                    g_autofree char *old = cmdline;
                    cmdline = g_strdup_printf(
                        "%s rd_start=0x%" PRIx64 " rd_size=%zd",
                        old,
                        cpu_mips_phys_to_kseg0(NULL, initrd_offset),
                        initrd_size);
                }
                error_report("rts3903: loaded initrd '%s' size=%zd at phys=0x%08x (kseg0=0x%08" PRIx64 ")",
                             machine->initrd_filename, initrd_size,
                             (uint32_t)initrd_offset,
                             cpu_mips_phys_to_kseg0(NULL, initrd_offset));
            }

            env->active_tc.PC = entry;
            /* Minimal MIPS/Linux boot args (WIP). */
            env->active_tc.gpr[4] = 0; /* a0 */
            env->active_tc.gpr[5] = 0; /* a1 */
            env->active_tc.gpr[6] = 0; /* a2 */
            env->active_tc.gpr[7] = 0; /* a3 */
            /*
             * Pass initrd info via cmdline (rd_start/rd_size). Place the
             * composed command line in low RAM and expose its KSEG0 address
             * in a1 as a best-effort boot-arg convention for direct boot.
             */
            if (machine->initrd_filename) {
                hwaddr cmdline_paddr = 0x00010000;
                size_t cmdline_size = strlen(cmdline) + 1;
                if (cmdline_paddr + cmdline_size > kernel_paddr) {
                    error_report("rts3903: cmdline blob overlaps kernel");
                    exit(1);
                }
                rom_add_blob_fixed("cmdline", cmdline, cmdline_size, cmdline_paddr);
                env->active_tc.gpr[5] = (target_ulong)cpu_mips_phys_to_kseg0(NULL, cmdline_paddr); /* a1 */
                env->active_tc.gpr[6] = (target_ulong)cpu_mips_phys_to_kseg0(NULL, initrd_offset); /* a2 */
                env->active_tc.gpr[7] = (target_ulong)(cpu_mips_phys_to_kseg0(NULL, initrd_offset) + initrd_size); /* a3 */
            }
        } else {
            error_report("rts3903: failed to load kernel %s", kernel_filename);
        }    }
    dev = sysbus_create_varargs("rts-ddrc", RTS3903_DDRC_BASE, NULL);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 1, RTS3903_DDRPHY_BASE);
    /* A DesignWare DW_ahb_dmac, the one Fullhan's older dies have */
    sysbus_create_simple("fh-ahb-dmac", RTS3903_DMAC_BASE,
                         env->irq[RTS3903_DMAC_IRQ]);
    sysbus_create_simple("rts-sysctl", RTS3903_SYS_BASE, NULL);
    sysbus_create_simple("rts-gpio", RTS3903_GPIO_BASE,
                         qdev_get_gpio_in(others, 3));
    dev = sysbus_create_varargs("rts-xb2", RTS3903_XB2_BASE,
                                qdev_get_gpio_in(others, 4), NULL);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 1, RTS3903_PWM_BASE);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 2, RTS3903_ADC_BASE);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 3, RTS3903_RTC_BASE);

    sysbus_create_simple("dw-i2c", RTS3903_I2C_BASE,
                         qdev_get_gpio_in(others, 5));
    sysbus_create_simple("rts-crypto", RTS3903_CRYPTO_BASE,
                         env->lx_irq[RTS3903_CRYPTO_IRQ - 8]);
    rts3903_create_audio(machine, env);
    rts3903_create_video(rms, env);

    dev = qdev_new("rts-r8168");
    qemu_configure_nic_device(dev, true, NULL);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, RTS3903_ETH_BASE);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                       env->lx_irq[RTS3903_ETH_IRQ - 8]);

    rts3903_create_usb(env);
    rts3903_create_sd(env);
    rts3903_create_flash(rms, sysbus_create_simple("rts-qspi",
                         RTS3903_QSPI_BASE, env->irq[RTS3903_QSPI_IRQ]));

    if (machine->kernel_filename) {
        rts3903_load_kernel(rms);
    } else if (m25p80_get_blk(rms->flash)) {
        memory_region_init_rom(&rms->xip, NULL, "rts3903.xip",
                               RTS3903_XIP_SIZE, &error_fatal);
        memory_region_add_subregion(sysmem, RTS3903_XIP_BASE, &rms->xip);
    } else {
        error_report("rts3903: give flash-file= (a whole-flash image, booted "
                     "through its U-Boot) or -kernel (the vendor's uImage)");
        exit(1);
    }
    qemu_register_reset(rts3903_cpu_reset, rms);
}

static char *rts3903_get_flash_file(Object *obj, Error **errp)
{
    return g_strdup(RTS3903_MACHINE(obj)->flash_file);
}

static void rts3903_set_flash_file(Object *obj, const char *value,
                                   Error **errp)
{
    RtsMachineState *rms = RTS3903_MACHINE(obj);

    g_free(rms->flash_file);
    rms->flash_file = g_strdup(value);
}

static char *rts3903_get_sensor(Object *obj, Error **errp)
{
    return g_strdup(RTS3903_MACHINE(obj)->sensor);
}

static void rts3903_set_sensor(Object *obj, const char *value, Error **errp)
{
    RtsMachineState *rms = RTS3903_MACHINE(obj);

    g_free(rms->sensor);
    rms->sensor = g_strdup(value);
}

static void rts3903_machine_instance_init(Object *obj)
{
    RTS3903_MACHINE(obj)->sensor = g_strdup("sc1245");
}

static void rts3903_machine_finalize(Object *obj)
{
    g_free(RTS3903_MACHINE(obj)->flash_file);
    g_free(RTS3903_MACHINE(obj)->sensor);
}

static void rts3903_machine_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "Realtek RTS3903 (Lexra Taroko)";
    mc->init = rts3903_init;
    mc->default_cpu_type = MIPS_CPU_TYPE_NAME("taroko");
    mc->default_ram_id = "rts3903.ddr";
    mc->default_ram_size = 64 * MiB;
    mc->block_default_type = IF_SD;
    mc->ignore_memory_transaction_failures = true;
    machine_add_audiodev_property(mc);
    object_class_property_add_str(oc, "flash-file",
        rts3903_get_flash_file, rts3903_set_flash_file);
    object_class_property_set_description(oc, "flash-file",
        "SPI NOR image (8 or 16 MiB); erases and programs are written back");
    object_class_property_add_str(oc, "sensor",
        rts3903_get_sensor, rts3903_set_sensor);
    object_class_property_set_description(oc, "sensor",
        "image sensor the ISP's MCU finds, from the catalogue; default "
        "sc1245, none for an empty socket");
}

static const TypeInfo rts3903_machine_info = {
    .name = TYPE_RTS3903_MACHINE,
    .parent = TYPE_MACHINE,
    .instance_size = sizeof(RtsMachineState),
    .instance_init = rts3903_machine_instance_init,
    .instance_finalize = rts3903_machine_finalize,
    .class_init = rts3903_machine_class_init,
};

static void rts3903_machine_register(void)
{
    type_register_static(&rts3903_machine_info);
}

type_init(rts3903_machine_register)
