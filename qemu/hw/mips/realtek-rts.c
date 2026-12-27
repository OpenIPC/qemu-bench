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
#include "hw/mips/realtek-rts.h"
#include "hw/qdev-clock.h"
#include "hw/qdev-properties.h"
#include "hw/ssi/ssi.h"
#include "hw/sysbus.h"
#include "system/block-backend-global-state.h"
#include "system/block-backend-io.h"
#include "system/system.h"
#include "target/mips/cpu.h"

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

    /* UARTs (WIP: RTS3903 base/IRQ guessed). Stock console ttyS1@115200.
     * Try both RTL819x-family map and RTS3903 WIP stub map as aliases. */
    {
        MIPSCPU *mcpu = MIPS_CPU(cpu);
        CPUMIPSState *env = &mcpu->env;
        qemu_irq uart_irq = env->irq[2]; /* WIP: direct CPU IRQ2 */
        /* RTL8196E-family guess: UART0 0x18002000, UART1 0x18002100 */
        if (serial_hd(0)) {
            serial_mm_init(get_system_memory(), 0x18002000, 2,
                           uart_irq, 115200, serial_hd(0), DEVICE_NATIVE_ENDIAN);
        }
        if (serial_hd(1)) {
            serial_mm_init(get_system_memory(), 0x18002100, 2,
                           uart_irq, 115200, serial_hd(1), DEVICE_NATIVE_ENDIAN);
        } else if (serial_hd(0)) {
            serial_mm_init(get_system_memory(), 0x18002100, 2,
                           uart_irq, 115200, serial_hd(0), DEVICE_NATIVE_ENDIAN);
        }
        /* RTS3903 WIP-stub fallback: UART1 0x18102000 */
        if (serial_hd(0)) {
            serial_mm_init(get_system_memory(), 0x18102000, 2,
                           uart_irq, 115200, serial_hd(0), DEVICE_NATIVE_ENDIAN);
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
            CPUMIPSState *env = &mcpu->env;
            env->active_tc.PC = entry;
            /* Minimal MIPS/Linux boot args (WIP). */
            env->active_tc.gpr[4] = 0; /* a0 */
            env->active_tc.gpr[5] = 0; /* a1 */
            env->active_tc.gpr[6] = 0; /* a2 */
            env->active_tc.gpr[7] = 0; /* a3 */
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
