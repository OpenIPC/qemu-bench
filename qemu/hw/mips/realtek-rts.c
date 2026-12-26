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

    /* RAM is provided by machine->ram (default_ram_id). */
    memory_region_add_subregion(get_system_memory(), 0, machine->ram);

    /* UARTs (placeholder base addresses, 16550 4-byte regshift). */
    /* WIP: IRQ routing needs RTS3903 INTC model. */
    serial_mm_init(get_system_memory(), RTS3903_UART1_BASE, 2,
                   NULL, 115200, serial_hd(0), DEVICE_NATIVE_ENDIAN);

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
        /*
         * WIP: load uImage/ELF once RLX4181 CPU + memory map are confirmed.
         * Stock boot: sf read ${loadaddr} 0x050000 0x1B0000; bootm
         * (uImage load/entry 0x804bfc10, uncompressed).
         */
        if (!kernel_cmdline || !*kernel_cmdline) {
            kernel_cmdline = rts3903_bootargs;
        }
        error_report("rts3903: kernel loading not implemented yet (image=%s)",
                     kernel_filename);
    }
}

static void rts3903_machine_init(MachineClass *mc)
{
    mc->desc = "Realtek RTS3903 (RLX4181/Taroko, WIP)";
    mc->init = rts3903_init;
    /*
     * WIP: should become "rlx4181" after porting the Lexra CPU patch to
     * QEMU 10.2 (see docs/rts3903/reference-rlx4181-qemu-8.2.2.patch).
     * 24Kc is a temporary placeholder (MIPS32r2) and is NOT ABI-compatible
     * with the RTS3903 vendor kernel/userland.
     */
    mc->default_cpu_type = MIPS_CPU_TYPE_NAME("24Kc");
    mc->default_ram_id = "rts3903.ddr";
    mc->default_ram_size = RTS3903_RAM_DEFAULT;
}

DEFINE_MACHINE("rts3903", rts3903_machine_init)
