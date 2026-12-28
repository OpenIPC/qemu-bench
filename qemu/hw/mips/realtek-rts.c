/*
 * Realtek RTS3903 (Lexra Taroko) IP-camera SoC machine (WIP).
 *
 * Boots the stock Linux 3.10.27 uImage up to mounting its root, which is
 * on the SPI NOR behind the QSPI controller (0x18030000, IRQ 5), not
 * modelled yet.  Addresses and interrupts are the vendor kernel's own
 * platform resources: IRQ 0-7 are the CPU's IP lines, IRQ 8-15 its LOPI
 * lines, and there is no other interrupt controller or timer.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "qemu/units.h"
#include "hw/boards.h"
#include "hw/char/serial-mm.h"
#include "hw/loader.h"
#include "hw/mips/realtek-rts.h"
#include "hw/qdev-clock.h"
#include "hw/qdev-properties.h"
#include "hw/ssi/ssi.h"
#include "hw/sysbus.h"
#include "system/block-backend-global-state.h"
#include "system/block-backend-io.h"
#include "system/system.h"
#include "target/mips/cpu.h"
#include "qemu/log.h"
#include "hw/irq.h"
#include "hw/or-irq.h"
#include "system/reset.h"

/* Three 16550s, 24 MHz, all on CPU interrupt 6 (kernel bsp_serial_init) */
#define RTS3903_UART_BASE   0x18810000
#define RTS3903_UART_IRQ    6
#define RTS3903_CPU_HZ      500000000
/* U-Boot's argv / envp: free RAM between the vectors and the kernel */
#define RTS3903_BOOTPARAM   0x2000

static uint64_t rts3903_mmio_log_read(void *opaque, hwaddr addr, unsigned size)
{
    hwaddr base = (hwaddr)(uintptr_t)opaque;
    qemu_log_mask(LOG_UNIMP, "rts3903: mmio read  base=0x%08x off=0x%08x size=%u\n",
                  (uint32_t)base, (uint32_t)addr, size);
    return 0;
}

static void rts3903_mmio_log_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    hwaddr base = (hwaddr)(uintptr_t)opaque;
    qemu_log_mask(LOG_UNIMP, "rts3903: mmio write base=0x%08x off=0x%08x size=%u val=0x%08x\n",
                  (uint32_t)base, (uint32_t)addr, size, (uint32_t)val);
}

static const MemoryRegionOps rts3903_mmio_log_ops = {
    .read = rts3903_mmio_log_read,
    .write = rts3903_mmio_log_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

static const char *const rts3903_bootargs =
    "console=ttyS1,115200 "
    "rts-quadspi.channels=dual "
    "mtdparts=m25p80:256k(boot),64k(conf),1728k(kernel),1M(rom),"
    "2M(rootfs),3008k(ipc),64k(conf.bak),-@0(all) "
    "root=/dev/mtdblock4 ro rootfstype=squashfs";

static uint32_t rts3903_entry, rts3903_memsize, rts3903_argc;

/*
 * What U-Boot's bootm leaves: argv[0] unused, argv[1..] the words of
 * bootargs, envp "name=value" strings; both arrays of KSEG0 pointers.
 */
static void rts3903_boot_params(uint64_t ram_size, const char *cmdline)
{
    g_auto(GStrv) w = g_strsplit(cmdline, " ", -1);
    g_autofree char *mem = g_strdup_printf("memsize=0x%" PRIx64, ram_size);
    g_autofree char *freq = g_strdup_printf("cpufreq=%u", RTS3903_CPU_HZ);
    const char *env[] = { mem, freq, NULL };
    g_autofree uint8_t *page = g_malloc0(0x2000);
    uint32_t str = 0x800;

    assert(g_strv_length(w) < 0xff && strlen(cmdline) < 0x1000);
    for (int i = 0; w[i]; i++) {
        stl_le_p(page + 4 * (i + 1), 0x80000000 + RTS3903_BOOTPARAM + str);
        strcpy((char *)page + str, w[i]);
        str += strlen(w[i]) + 1;
    }
    stl_le_p(page, 0x80000000 + RTS3903_BOOTPARAM + 0x7fc);
    for (int i = 0; env[i]; i++) {
        stl_le_p(page + 0x400 + 4 * i, 0x80000000 + RTS3903_BOOTPARAM + str);
        strcpy((char *)page + str, env[i]);
        str += strlen(env[i]) + 1;
    }
    rom_add_blob_fixed("bootparam", page, 0x2000, RTS3903_BOOTPARAM);
    rts3903_argc = g_strv_length(w) + 1;
}

static void rts3903_cpu_reset(void *opaque)
{
    CPUMIPSState *env = &MIPS_CPU(opaque)->env;

    cpu_reset(CPU(opaque));
    env->CP0_Status &= ~((1 << CP0St_BEV) | (1 << CP0St_ERL));
    env->active_tc.PC = (int32_t)rts3903_entry;
    env->active_tc.gpr[4] = rts3903_argc;
    env->active_tc.gpr[5] = (int32_t)(0x80000000 + RTS3903_BOOTPARAM);
    env->active_tc.gpr[6] = (int32_t)(0x80000000 + RTS3903_BOOTPARAM + 0x400);
    env->active_tc.gpr[7] = rts3903_memsize;
}

static void rts3903_init(MachineState *machine)
{
    DeviceState *cpu, *orgate;
    Clock *cpuclk;
    DriveInfo *dinfo;
    const char *kernel_filename = machine->kernel_filename;
    const char *kernel_cmdline = machine->kernel_cmdline;

    cpuclk = clock_new(OBJECT(machine), "cpuclk");
    clock_set_hz(cpuclk, RTS3903_CPU_HZ);

    cpu = qdev_new(machine->cpu_type);
    qdev_connect_clock_in(cpu, "clk-in", cpuclk);
    qdev_realize(DEVICE(cpu), NULL, &error_fatal);

    cpu_mips_irq_init_cpu(MIPS_CPU(cpu));
    cpu_mips_clock_init(MIPS_CPU(cpu));
    cpu_mips_lx_irq_init_cpu(MIPS_CPU(cpu));
    /* The CP0 timer is LOPI 7: the kernel takes it as IRQ 8 + 7 */
    MIPS_CPU(cpu)->env.irq[7] = MIPS_CPU(cpu)->env.lx_irq[7];

    orgate = qdev_new(TYPE_OR_IRQ);
    object_property_set_int(OBJECT(orgate), "num-lines", 3, &error_fatal);
    qdev_realize_and_unref(orgate, NULL, &error_fatal);
    qdev_connect_gpio_out(orgate, 0, MIPS_CPU(cpu)->env.irq[RTS3903_UART_IRQ]);

    /* RAM is provided by machine->ram (default_ram_id). */
    memory_region_add_subregion(get_system_memory(), 0, machine->ram);

    for (int i = 0; i < 4; i++) {
        static MemoryRegion mmio_log[4];
        hwaddr base = 0x18000000 + (hwaddr)i * 0x01000000;
        g_autofree char *name = g_strdup_printf("rts3903.mmio.%d", i);

        memory_region_init_io(&mmio_log[i], OBJECT(machine),
                              &rts3903_mmio_log_ops, (void *)(uintptr_t)base,
                              name, 0x01000000);
        memory_region_add_subregion_overlap(get_system_memory(), base,
                                            &mmio_log[i], -1);
    }

    /* The console is ttyS1, so the first -serial goes to UART1 */
    for (int i = 0; i < 3; i++) {
        static const int hd[3] = { 1, 0, 2 };

        serial_mm_init(get_system_memory(), RTS3903_UART_BASE + i * 0x100, 2,
                       qdev_get_gpio_in(orgate, i), 24000000 / 16,
                       serial_hd(hd[i]), DEVICE_LITTLE_ENDIAN);
    }

    /* SPI NOR: WIP - RTS quad-SPI controller not modeled yet.
     * Accept -drive if=mtd/pflash for future wiring. */
    dinfo = drive_get(IF_PFLASH, 0, 0);
    if (!dinfo) {
        dinfo = drive_get(IF_MTD, 0, 0);
    }
    if (dinfo) {
        BlockBackend *blk = blk_by_legacy_dinfo(dinfo);
        if (blk) {
            error_report("rts3903: flash image attached (%s) but RTS quad-SPI not modeled yet",
                         blk_name(blk));
        }
    }

    if (kernel_filename) {
        uint64_t entry = 0;
        ssize_t ksize;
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
                    error_report("rts3903: loaded uImage payload size=0x%x load=0x%08x entry=0x%08x (paddr=0x%08x)",
                                 ih_size, ih_load, ih_ep, (uint32_t)paddr);
                } else {
                    entry = 0x804bfc10;
                    rom_add_blob_fixed("kernel", buf, len, paddr);
                    ksize = len;
                    error_report("rts3903: loaded raw kernel size=%zd at 0x%08x entry=0x%08x",
                                 ksize, (uint32_t)paddr, (uint32_t)entry);
                }
            } else {
                ksize = -1;
            }
        }
        if (ksize > 0) {
            MIPSCPU *mcpu = MIPS_CPU(cpu);
            rts3903_boot_params(machine->ram_size, kernel_cmdline);
            rts3903_entry = entry;
            rts3903_memsize = machine->ram_size;
            qemu_register_reset(rts3903_cpu_reset, mcpu);
        } else {
            error_report("rts3903: failed to load kernel %s", kernel_filename);
        }
    }
}

static void rts3903_machine_init(MachineClass *mc)
{
    mc->desc = "Realtek RTS3903 (RLX4181/Taroko, WIP)";
    mc->init = rts3903_init;
    /* Uses local RLX4181 CPU def (WIP port). */
    mc->default_cpu_type = MIPS_CPU_TYPE_NAME("taroko");
    mc->default_ram_id = "rts3903.ddr";
    mc->default_ram_size = RTS3903_RAM_DEFAULT;
}

DEFINE_MACHINE("rts3903", rts3903_machine_init)
