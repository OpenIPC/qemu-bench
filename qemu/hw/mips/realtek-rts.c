/*
 * Realtek RTS3903 (Lexra RLX4181/Taroko) IP-camera SoC machine (WIP).
 *
 * Stock firmware (PS-Link PST-G90B / P03RT2H1N-V1.1): Linux 3.10.27,
 * U-Boot 2014.01-v1.2, 8MB SPI NOR, 64MB RAM, console ttyS1@115200.
 * Boot: sf probe; sf read ${loadaddr} 0x050000 0x1B0000; bootm
 * Args: console=ttyS1,115200 rts-quadspi.channels=dual mtdparts=m25p80:...
 *
 * This is a bring-up skeleton. It wires RAM, a 16550 UART, and SPI NOR
 * mapping enough to start kernel-loading experiments. Real peripheral
 * addresses/interrupts must be confirmed against the vendor kernel.
 *
 * CPU note: RTS3903 is Lexra RLX4181 (MIPS32r1-compatible binary, but
 * not a standard MIPS core). Stock/vendor kernels may need RLX CPU
 * emulation; see qemu/patches/ (lexra reference).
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
#include "hw/mips/mips.h"
#include "hw/mips/realtek-rts.h"
#include "hw/qdev-clock.h"
#include "hw/qdev-properties.h"
#include "hw/ssi/ssi.h"
#include "hw/sysbus.h"
#include "system/block-backend-global-state.h"
#include "system/block-backend-io.h"
#include "system/system.h"
#include "target/mips/cpu.h"
#include "qemu/timer.h"
#include "qemu/log.h"
#include "hw/irq.h"

#define RTS3903_INTC_BASE      0x18003000
#define RTS3903_TIMER_BASE     0x18003100
#define RTS3903_UART0_PHYS     0x18810000
#define RTS3903_UART1_PHYS     0x18810100
#define RTS3903_UART1_FALLBACK 0x18102000

/* RTL8196E-family IRQ guesses (NOT RTS3903-verified). */
#define RTS3903_IRQ_TC0   8
#define RTS3903_IRQ_TC1   9
#define RTS3903_IRQ_UART0 12
#define RTS3903_IRQ_UART1 13

typedef struct Rts3903State {
    MemoryRegion intc_mmio;
    MemoryRegion timer_mmio;
    qemu_irq cpu_irq;
    qemu_irq irq_inputs[32];
    uint32_t gimr;
    uint32_t gisr;
    uint32_t tccnr;
    uint32_t tcir;
    uint32_t tcdata[2];
    uint32_t tccnt[2];
    QEMUTimer *timer;
} Rts3903State;

static Rts3903State rts3903_state;

static void rts3903_intc_update(Rts3903State *s)
{
    qemu_set_irq(s->cpu_irq, (s->gimr & s->gisr) != 0);
}

static void rts3903_intc_set_irq(void *opaque, int irq, int level)
{
    Rts3903State *s = opaque;
    if (irq < 0 || irq >= 32) {
        return;
    }
    if (level) {
        s->gisr |= (1u << irq);
    } else {
        s->gisr &= ~(1u << irq);
    }
    rts3903_intc_update(s);
}

static uint64_t rts3903_intc_read(void *opaque, hwaddr addr, unsigned size)
{
    Rts3903State *s = opaque;
    switch (addr) {
    case 0x00: return s->gimr;
    case 0x04: return s->gisr;
    default: return 0;
    }
}

static void rts3903_intc_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    Rts3903State *s = opaque;
    switch (addr) {
    case 0x00:
        s->gimr = (uint32_t)val;
        rts3903_intc_update(s);
        break;
    case 0x04:
        /* WIP: family guess - write-1-to-clear pending bits. */
        s->gisr &= ~(uint32_t)val;
        rts3903_intc_update(s);
        break;
    default:
        break;
    }
}

static const MemoryRegionOps rts3903_intc_ops = {
    .read = rts3903_intc_read,
    .write = rts3903_intc_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void rts3903_timer_cb(void *opaque)
{
    Rts3903State *s = opaque;
    /* WIP: TC0 tick -> set pending bit 8. */
    s->gisr |= (1u << RTS3903_IRQ_TC0);
    rts3903_intc_update(s);
    timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 10 * 1000000); /* 10ms */
}

static uint64_t rts3903_timer_read(void *opaque, hwaddr addr, unsigned size)
{
    Rts3903State *s = opaque;
    switch (addr) {
    case 0x00: return s->tcdata[0];
    case 0x04: return s->tcdata[1];
    case 0x08: return s->tccnt[0];
    case 0x0c: return s->tccnt[1];
    case 0x10: return s->tccnr;
    case 0x14: return s->tcir;
    default: return 0;
    }
}

static void rts3903_timer_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    Rts3903State *s = opaque;
    switch (addr) {
    case 0x00: s->tcdata[0] = val; break;
    case 0x04: s->tcdata[1] = val; break;
    case 0x08: s->tccnt[0] = val; break;
    case 0x0c: s->tccnt[1] = val; break;
    case 0x10: s->tccnr = val; break;
    case 0x14:
        s->tcir = (uint32_t)val;
        /* WIP: clear timer pending on TCIR write bits (family guess). */
        if (val & (1u << 29)) { /* TC0IP */
            s->gisr &= ~(1u << RTS3903_IRQ_TC0);
        }
        if (val & (1u << 28)) { /* TC1IP */
            s->gisr &= ~(1u << RTS3903_IRQ_TC1);
        }
        rts3903_intc_update(s);
        break;
    default: break;
    }
}

static const MemoryRegionOps rts3903_timer_ops = {
    .read = rts3903_timer_read,
    .write = rts3903_timer_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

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

static void rts3903_init(MachineState *machine)
{
    DeviceState *cpu;
    Clock *cpuclk;
    DriveInfo *dinfo;
    const char *kernel_filename = machine->kernel_filename;
    const char *kernel_cmdline = machine->kernel_cmdline;

    cpuclk = clock_new(OBJECT(machine), "cpuclk");
    clock_set_hz(cpuclk, 500000000);

    cpu = qdev_new(machine->cpu_type);
    qdev_connect_clock_in(cpu, "clk-in", cpuclk);
    qdev_realize(DEVICE(cpu), NULL, &error_fatal);

    cpu_mips_irq_init_cpu(MIPS_CPU(cpu));

    /* RAM is provided by machine->ram (default_ram_id). */
    memory_region_add_subregion(get_system_memory(), 0, machine->ram);

    /* WIP: minimal BEV exception handler stub at 0xBFC00380.
     * Skips faulting instruction (EPC+=4) and returns. This is NOT a real
     * boot ROM; it only helps stock kernel probes (e.g. FPU) survive when
     * no real exception vectors are installed yet.
     */
    {
        uint8_t *rom = g_malloc0(0x1000);
        for (int base = 0x0; base < 0x1000; base += 0x80) {
            /* WIP: all BEV vectors retry (no skip). COP1 is NOPed in translate. */
            uint32_t w0 = 0x42000010, w1 = 0x00000000; /* eret/rfe; nop */
            int o = base;
            rom[o+0]=w0&0xff; rom[o+1]=(w0>>8)&0xff; rom[o+2]=(w0>>16)&0xff; rom[o+3]=(w0>>24)&0xff;
            rom[o+4]=w1&0xff; rom[o+5]=(w1>>8)&0xff; rom[o+6]=(w1>>16)&0xff; rom[o+7]=(w1>>24)&0xff;
        }
        {
            MemoryRegion *mr = g_new(MemoryRegion, 1);
            memory_region_init_ram(mr, NULL, "rts3903.bev", 0x1000, &error_fatal);
            memcpy(memory_region_get_ram_ptr(mr), rom, 0x1000);
            memory_region_set_readonly(mr, true);
            memory_region_add_subregion(get_system_memory(), 0x1fc00000, mr);
        }
        g_free(rom);
    }

    /* Minimal INTC + timer (RTL8196E-family guesses, WIP). */
    {
        MIPSCPU *mcpu = MIPS_CPU(cpu);
        CPUMIPSState *env = &mcpu->env;
        Rts3903State *s = &rts3903_state;
        qemu_irq *irq_inputs;
        static MemoryRegion mmio_log[4];

        memset(s, 0, sizeof(*s));
        s->cpu_irq = env->irq[2]; /* WIP: route INTC to CPU HW IRQ2 */

        /* WIP: log unmapped SoC MMIO accesses. */
        for (int i = 0; i < 4; i++) {
            hwaddr base = 0x18000000 + (hwaddr)i * 0x01000000;
            char name[32];
            snprintf(name, sizeof(name), "rts3903.mmio.%d", i);
            memory_region_init_io(&mmio_log[i], OBJECT(machine), &rts3903_mmio_log_ops,
                                  (void *)(uintptr_t)base, name, 0x01000000);
            memory_region_add_subregion_overlap(get_system_memory(), base, &mmio_log[i], -1);
        }

        memory_region_init_io(&s->intc_mmio, OBJECT(machine), &rts3903_intc_ops,
                              s, "rts3903.intc", 0x100);
        memory_region_add_subregion_overlap(get_system_memory(), RTS3903_INTC_BASE, &s->intc_mmio, 1);

        memory_region_init_io(&s->timer_mmio, OBJECT(machine), &rts3903_timer_ops,
                              s, "rts3903.timer", 0x100);
        memory_region_add_subregion_overlap(get_system_memory(), RTS3903_TIMER_BASE, &s->timer_mmio, 1);

        irq_inputs = qemu_allocate_irqs(rts3903_intc_set_irq, s, 32);
        for (int i = 0; i < 32; i++) {
            s->irq_inputs[i] = irq_inputs[i];
        }
        g_free(irq_inputs);

        /* WIP bring-up: unmask UART/timer by default so tty IRQ works
         * even when guest hasn't programmed this guessed INTC. */
        s->gimr = (1u << RTS3903_IRQ_UART0) | (1u << RTS3903_IRQ_UART1) |
                  (1u << RTS3903_IRQ_TC0) | (1u << RTS3903_IRQ_TC1);

        s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, rts3903_timer_cb, s);
        timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 10 * 1000000);

        /* UARTs (WIP). Stock console is ttyS1@115200. */
        if (serial_hd(0)) {
            /* Map serial_hd(0) to UART1 (ttyS1) at RTS3903 XB2 UART1 (from MMIO trace). */
            serial_mm_init(get_system_memory(), RTS3903_UART1_PHYS, 2,
                           s->irq_inputs[RTS3903_IRQ_UART1], 115200,
                           serial_hd(0), DEVICE_NATIVE_ENDIAN);
        }
        if (serial_hd(1)) {
            /* Optional second chardev as UART0. */
            serial_mm_init(get_system_memory(), RTS3903_UART0_PHYS, 2,
                           s->irq_inputs[RTS3903_IRQ_UART0], 115200,
                           serial_hd(1), DEVICE_NATIVE_ENDIAN);
        }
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
        }
    }
}

static void rts3903_machine_init(MachineClass *mc)
{
    mc->desc = "Realtek RTS3903 (RLX4181/Taroko, WIP)";
    mc->init = rts3903_init;
    /* Uses local RLX4181 CPU def (WIP port). */
    mc->default_cpu_type = MIPS_CPU_TYPE_NAME("rlx4181");
    mc->default_ram_id = "rts3903.ddr";
    mc->default_ram_size = RTS3903_RAM_DEFAULT;
}

DEFINE_MACHINE("rts3903", rts3903_machine_init)
