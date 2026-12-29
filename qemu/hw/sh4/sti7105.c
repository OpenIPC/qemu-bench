/*
 * STi7105 SoC / Motorola VIP1003G machine (ST40 / SuperH SH-4).
 *
 * Minimal MVP model for OpenIPC/qemu-bench. It is meant to let QEMU build a
 * SH4 target and boot/inspect STLinux kernels for the VIP1003G. It does NOT
 * model the full STi7105 peripheral set (video/ST231, full GMAC, NAND, etc.).
 *
 * Real VIP1003G boot-log facts (see docs/sti7105-vip1003g.md / QEMU_PLAN.md):
 *   - CPU: ST40-300 (SH-4), STx7105, "Booting machvec: vip19x3"
 *   - RAM: 256 MB DDR2 at 0x0C000000 (29-bit STLinux layout)
 *   - Console: stasc.0 ttyAS0 at MMIO 0xFD031000, irq 122, 115200 8N1
 *   - NOR: 4 MB CFI "Onboard_Flash" at EMI 0x00000000
 *   - NAND: 64 MB "NAND home"
 *   - GMAC: stmmaceth @ 0xFD110000, irq 134
 *   - Kernel: Linux 2.6.23.17_stm23_0123 (STLinux)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qemu/error-report.h"
#include "qemu/bswap.h"
#include "qapi/error.h"
#include "cpu.h"
#include "hw/boards.h"
#include "hw/loader.h"
#include "hw/qdev-properties.h"
#include "hw/qdev-properties-system.h"
#include "hw/sysbus.h"
#include "hw/misc/unimp.h"
#include "hw/block/flash.h"
#include "system/system.h"
#include "system/reset.h"
#include "system/blockdev.h"
#include "system/block-backend.h"
#include "chardev/char-fe.h"
#include "qemu/log.h"
#include "qom/object.h"
#include "qemu/module.h"
#include "hw/sh4/sh.h"
#include "hw/sh4/sti7105.h"
#include "elf.h"

/*
 * Kernel load parameters (borrowed from the common SH4/r2d convention).
 * STLinux 2.6.23 uses the SH "empty zero page" boot parameter layout.
 */
#define STI7105_KERNEL_LOAD_OFFSET  0x00800000  /* 8 MiB into RAM */
#define STI7105_INITRD_LOAD_OFFSET  0x01800000  /* 24 MiB into RAM */
#define STI7105_BOOT_PARAMS_OFFSET  0x00010000  /* 64 KiB into RAM */
#define STI7105_CMDLINE_MAX         256

struct STI7105MachineState {
    MachineState parent_obj;
    SuperHCPU *cpu;
};

struct STI7105MachineClass {
    MachineClass parent_obj;
    hwaddr ram_base;
    uint64_t ram_size;
    const char *desc;
};

typedef struct ResetData {
    SuperHCPU *cpu;
    uint32_t vector;
} ResetData;

static void main_cpu_reset(void *opaque)
{
    ResetData *s = opaque;
    CPUSH4State *env = &s->cpu->env;

    cpu_reset(CPU(s->cpu));
    env->pc = s->vector;
}

/*
 * Minimal ST ASC UART stub (MMIO). This is NOT a complete ST ASC model.
 * It exists so early console writes have somewhere to go and TX status polls
 * do not hang forever. Real ST ASC register semantics are TODO.
 */
#define STASC_BAUDRATE  0x00
#define STASC_TXBUF     0x04
#define STASC_RXBUF     0x08
#define STASC_CONTROL   0x0c
#define STASC_INTEN     0x10
#define STASC_STATUS    0x14
#define STASC_TXRESET   0x20
#define STASC_RXRESET   0x24

/* Status bits (ST ASC): TX empty/half-empty set, no RX data pending. */
#define STASC_STA_TE    (1u << 8)
#define STASC_STA_THE   (1u << 5)
#define STASC_STA_TF    (1u << 9)
#define STASC_STA_RBF   (1u << 0)

typedef struct STAscState {
    SysBusDevice parent_obj;
    MemoryRegion mmio;
    CharFrontend chr;
    uint32_t control;
    uint32_t inten;
    uint32_t status;
} STAscState;

#define TYPE_ST_ASC "st-asc"
OBJECT_DECLARE_SIMPLE_TYPE(STAscState, ST_ASC)

/*
 * Generic RAM-backed MMIO stub for early bring-up.
 * Reads return last written value (default 0). Writes are stored.
 * This avoids noisy unimplemented-device logs and gives deterministic behavior.
 */
typedef struct STI7105StubState {
    SysBusDevice parent_obj;
    MemoryRegion mmio;
    uint8_t *ram;
    uint32_t size;
    char *name;
} STI7105StubState;

#define TYPE_STI7105_STUB "sti7105-mmio-stub"
OBJECT_DECLARE_SIMPLE_TYPE(STI7105StubState, STI7105_STUB)

static uint64_t sti7105_stub_read(void *opaque, hwaddr offset, unsigned size)
{
    STI7105StubState *s = opaque;
    uint64_t val = 0;
    if (offset + size <= s->size) {
        for (unsigned i = 0; i < size; i++) {
            val |= (uint64_t)s->ram[offset + i] << (8 * i);
        }
    }
    return val;
}

static void sti7105_stub_write(void *opaque, hwaddr offset, uint64_t val, unsigned size)
{
    STI7105StubState *s = opaque;
    if (offset + size <= s->size) {
        for (unsigned i = 0; i < size; i++) {
            s->ram[offset + i] = (val >> (8 * i)) & 0xff;
        }
    }
}

static const MemoryRegionOps sti7105_stub_ops = {
    .read = sti7105_stub_read,
    .write = sti7105_stub_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

static void sti7105_stub_realize(DeviceState *dev, Error **errp)
{
    STI7105StubState *s = STI7105_STUB(dev);
    (void)errp;
    s->ram = g_malloc0(s->size);
    memory_region_init_io(&s->mmio, OBJECT(s), &sti7105_stub_ops, s,
                          s->name ? s->name : TYPE_STI7105_STUB, s->size);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->mmio);
}

static Property sti7105_stub_properties[] = {
    DEFINE_PROP_UINT32("size", STI7105StubState, size, 0x1000),
    DEFINE_PROP_STRING("name", STI7105StubState, name),
};

static void sti7105_stub_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    (void)data;
    dc->realize = sti7105_stub_realize;
    device_class_set_props_n(dc, sti7105_stub_properties, ARRAY_SIZE(sti7105_stub_properties));
}

static const TypeInfo sti7105_stub_type_info = {
    .name = TYPE_STI7105_STUB,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(STI7105StubState),
    .class_init = sti7105_stub_class_init,
};

static void sti7105_stub_register_types(void)
{
    type_register_static(&sti7105_stub_type_info);
}
type_init(sti7105_stub_register_types)

static void create_sti7105_stub(const char *name, hwaddr addr, hwaddr size)
{
    DeviceState *dev = qdev_new(TYPE_STI7105_STUB);
    qdev_prop_set_uint32(dev, "size", size);
    qdev_prop_set_string(dev, "name", name);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, addr);
}


static uint64_t st_asc_read(void *opaque, hwaddr offset, unsigned size)
{
    STAscState *s = opaque;

    switch (offset) {
    case STASC_STATUS:
        /* TX always ready, RX empty. */
        return s->status | STASC_STA_TE | STASC_STA_THE;
    case STASC_CONTROL:
        return s->control;
    case STASC_INTEN:
        return s->inten;
    case STASC_RXBUF:
        return 0;
    default:
        return 0;
    }
}

static void st_asc_write(void *opaque, hwaddr offset, uint64_t value,
                         unsigned size)
{
    STAscState *s = opaque;
    uint8_t ch;

    switch (offset) {
    case STASC_TXBUF:
        ch = value;
        qemu_chr_fe_write(&s->chr, &ch, 1);
        break;
    case STASC_CONTROL:
        s->control = value;
        break;
    case STASC_INTEN:
        s->inten = value;
        break;
    case STASC_TXRESET:
    case STASC_RXRESET:
        /* Reset strobes: ignore (TODO: model FIFO reset behaviour). */
        break;
    default:
        break;
    }
}

static const MemoryRegionOps st_asc_ops = {
    .read = st_asc_read,
    .write = st_asc_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
};

static void st_asc_init(Object *obj)
{
    STAscState *s = ST_ASC(obj);

    memory_region_init_io(&s->mmio, obj, &st_asc_ops, s, TYPE_ST_ASC,
                          STI7105_ASC_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
}

static const Property st_asc_properties[] = {
    DEFINE_PROP_CHR("chardev", STAscState, chr),
};

static void st_asc_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    device_class_set_props(dc, st_asc_properties);
    set_bit(DEVICE_CATEGORY_INPUT, dc->categories);
}

static const TypeInfo st_asc_info = {
    .name = TYPE_ST_ASC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(STAscState),
    .instance_init = st_asc_init,
    .class_init = st_asc_class_init,
};


/* --- SH4 "zero page" boot params (same layout r2d uses) --- */
static struct QEMU_PACKED {
    int mount_root_rdonly;
    int ramdisk_flags;
    int orig_root_dev;
    int loader_type;
    int initrd_start;
    int initrd_size;

    char pad[232];

    char kernel_cmdline[STI7105_CMDLINE_MAX] QEMU_NONSTRING;
} sti7105_boot_params;

static void sti7105_load_kernel(MachineState *machine, ResetData *reset_info)
{
    const char *kernel_filename = machine->kernel_filename;
    const char *kernel_cmdline = machine->kernel_cmdline;
    const char *initrd_filename = machine->initrd_filename;
    const char *dtb_filename = machine->dtb;
    hwaddr ram_base = STI7105_LMI_BASE;
    uint64_t ram_size = machine->ram_size;
    ssize_t kernel_size;

    memset(&sti7105_boot_params, 0, sizeof(sti7105_boot_params));

    if (dtb_filename) {
        /*
         * TODO: wire a proper SH4 DTB handoff (QEMU r2d uses SH boot params,
         * not FDT). For now we just warn and continue.
         */
        warn_report("vip1003g: -dtb is not wired yet, ignoring '%s'",
                    dtb_filename);
    }

    if (!kernel_filename) {
        return;
    }

    /*
     * Loader: try uImage, then ELF, then raw image.
     * Entry is set to P2 (uncached) alias like r2d.
     */
    {
        hwaddr ep = 0;
        hwaddr loadaddr = 0;
        int is_linux = 0;
        ssize_t uimage_size;

        uimage_size = load_uimage(kernel_filename, &ep, &loadaddr, &is_linux,
                                  NULL, NULL);
        if (uimage_size > 0) {
            kernel_size = uimage_size;
            reset_info->vector = (uint32_t)(ep | 0xA0000000);
        } else {
            /* Try ELF */
            uint64_t elf_entry = 0, elf_low = 0, elf_high = 0;
            ssize_t elf_size = load_elf(kernel_filename, NULL, NULL, NULL,
                                        &elf_entry, &elf_low, &elf_high, NULL,
                                        1 /* big-endian */, EM_SH, 0, 0);
            if (elf_size < 0) {
                /* Try little-endian ELF too */
                elf_size = load_elf(kernel_filename, NULL, NULL, NULL,
                                    &elf_entry, &elf_low, &elf_high, NULL,
                                    0 /* little-endian */, EM_SH, 0, 0);
            }
            if (elf_size > 0) {
                kernel_size = elf_size;
                /* ELF entry is already a virtual address (e.g. P1 0x8xxxxxxx). */
                reset_info->vector = (uint32_t)elf_entry;
            } else {
                /* Raw image (vmlinux.bin / zImage payload / bare-metal) */
                kernel_size = load_image_targphys(kernel_filename,
                                      ram_base + STI7105_KERNEL_LOAD_OFFSET,
                                      ram_size - STI7105_KERNEL_LOAD_OFFSET,
                                      NULL);
                if (kernel_size < 0) {
                    error_report("vip1003g: could not load kernel '%s'", kernel_filename);
                    exit(1);
                }
                reset_info->vector = (uint32_t)((ram_base + STI7105_KERNEL_LOAD_OFFSET) |
                                                 0xA0000000);
            }
        }
    }

    if (initrd_filename) {
        long initrd_size;

        initrd_size = load_image_targphys(initrd_filename,
                                          ram_base + STI7105_INITRD_LOAD_OFFSET,
                                          ram_size - STI7105_INITRD_LOAD_OFFSET,
                                          NULL);
        if (initrd_size < 0) {
            error_report("vip1003g: could not load initrd '%s'",
                         initrd_filename);
            exit(1);
        }

        sti7105_boot_params.loader_type = cpu_to_be32(1);
        sti7105_boot_params.initrd_start = cpu_to_be32(STI7105_INITRD_LOAD_OFFSET);
        sti7105_boot_params.initrd_size = cpu_to_be32((uint32_t)initrd_size);
    }

    if (kernel_cmdline && kernel_cmdline[0]) {
        /* Match r2d: copy without forcing NUL termination. */
        strncpy(sti7105_boot_params.kernel_cmdline, kernel_cmdline,
                sizeof(sti7105_boot_params.kernel_cmdline));
    } else {
        const char *def = "console=ttyAS0,115200 earlyprintk loglevel=8";
        strncpy(sti7105_boot_params.kernel_cmdline, def,
                sizeof(sti7105_boot_params.kernel_cmdline));
    }

    rom_add_blob_fixed("boot_params", &sti7105_boot_params,
                       sizeof(sti7105_boot_params),
                       ram_base + STI7105_BOOT_PARAMS_OFFSET);
}

static void sti7105_machine_init(MachineState *machine)
{
    STI7105MachineClass *mc = STI7105_MACHINE_GET_CLASS(machine);
    MemoryRegion *sysmem = get_system_memory();
    MemoryRegion *ram = g_new(MemoryRegion, 1);
    DeviceState *asc;
    DriveInfo *dinfo;
    ResetData *reset_info;

    /* 1) CPU: ST40-300 is SH-4; use sh7751r as the closest mainline model. */
    SuperHCPU *cpu = SUPERH_CPU(cpu_create(machine->cpu_type));
    reset_info = g_new0(ResetData, 1);
    reset_info->cpu = cpu;
    reset_info->vector = (uint32_t)(mc->ram_base | 0xA0000000);
    qemu_register_reset(main_cpu_reset, reset_info);

    /* 2) RAM. Map at 0x00000000 (kernel phys link base for vip19x3 is ~0x00600000)
     * and also alias at LMI0 0x0C000000 (29-bit STLinux layout). */
    memory_region_init_ram(ram, NULL, "sti7105.ddr", mc->ram_size,
                           &error_fatal);
    memory_region_add_subregion(sysmem, 0x00000000, ram);
    {
        MemoryRegion *ram_lmi = g_new(MemoryRegion, 1);
        memory_region_init_alias(ram_lmi, NULL, "sti7105.ddr.lmi", ram, 0, mc->ram_size);
        memory_region_add_subregion(sysmem, mc->ram_base, ram_lmi);
    }
    /* P1/P2 aliases (SH4: P1=0x8..., P2=0xA..., map to phys & 0x1FFFFFFF). */
    {
        MemoryRegion *ram_p1 = g_new(MemoryRegion, 1);
        MemoryRegion *ram_p2 = g_new(MemoryRegion, 1);
        memory_region_init_alias(ram_p1, NULL, "sti7105.ddr.p1", ram, 0, mc->ram_size);
        memory_region_init_alias(ram_p2, NULL, "sti7105.ddr.p2", ram, 0, mc->ram_size);
        memory_region_add_subregion(sysmem, 0x80000000u, ram_p1);
        memory_region_add_subregion(sysmem, 0xA0000000u, ram_p2);
    }

    /*
     * 3) NOR flash (optional). Mapped at 0x1F000000 in this MVP to avoid
     * overlap with RAM-at-0 layout needed by the vip19x3 kernel image.
     * TODO: model real EMI bank decode/window.
     */
    dinfo = drive_get(IF_PFLASH, 0, 0);
    if (dinfo) {
        pflash_cfi02_register(0x1F000000u, "sti7105.nor",
                              STI7105_NOR_SIZE_DEFAULT,
                              blk_by_legacy_dinfo(dinfo),
                              64 * KiB, 1, 2, 0x0001, 0x227e, 0x2220, 0x2200,
                              0x555, 0x2aa, 0);
    }

    /*
     * 4) ST ASC console UART at 0xFD031000 (ttyAS0 on VIP1003G).
     * Minimal MMIO stub (TX only) - enough to see early printk.
     * TODO: full ST ASC model, IRQ wiring via ILC.
     */
    asc = qdev_new(TYPE_ST_ASC);
    qdev_prop_set_chr(asc, "chardev", serial_hd(0));
    sysbus_realize_and_unref(SYS_BUS_DEVICE(asc), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(asc), 0, STI7105_ASC1_BASE);

    /* A second ASC instance (ttyAS1 / 0xFD030000) for completeness. */
    {
        DeviceState *asc0 = qdev_new(TYPE_ST_ASC);
        qdev_prop_set_chr(asc0, "chardev", serial_hd(1));
        sysbus_realize_and_unref(SYS_BUS_DEVICE(asc0), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(asc0), 0, STI7105_ASC0_BASE);
    }

    /*
     * 5) Stubs for key MMIO regions so early boot probes don't explode on
     * "bad memory access" (they will still need proper modelling later).
     */
    create_sti7105_stub("sti7105.ilc",       STI7105_ILC_BASE,    0x1000);
    create_sti7105_stub("sti7105.pio",       STI7105_COMMS_BASE + 0x20000, 0x6000);
    create_sti7105_stub("sti7105.sysconf",   STI7105_SYSCONF_BASE, 0x2000);
    create_sti7105_stub("sti7105.clockgen_a", 0xfe213000u,         0x1000);
    create_sti7105_stub("sti7105.clockgen_b", 0xfe000000u,         0x1000);
    create_sti7105_stub("sti7105.lmi",       0xfe901000u,         0x1000);
    create_sti7105_stub("sti7105.emi",       0xfe700000u,         0x1000);
    /* ST40 core/P4 regs are handled by SH4 CPU model; do not map blanket stub here. */

    /* 6) Load kernel / initrd (direct -kernel boot). */
    sti7105_load_kernel(machine, reset_info);
}

static void vip1003g_machine_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);
    STI7105MachineClass *smc = STI7105_MACHINE_CLASS(oc);

    mc->desc = "Motorola VIP1003G (STi7105, ST40/SH4, 256MB RAM)";
    mc->init = sti7105_machine_init;
    mc->default_cpu_type = TYPE_SH7751R_CPU;
    mc->default_ram_size = 256 * MiB;
    mc->block_default_type = IF_PFLASH;

    smc->ram_base = STI7105_LMI_BASE;
    smc->ram_size = mc->default_ram_size;
    smc->desc = mc->desc;
}

static const TypeInfo sti7105_machine_types[] = {
    {
        .name = TYPE_STI7105_MACHINE,
        .parent = TYPE_MACHINE,
        .instance_size = sizeof(STI7105MachineState),
        .class_size = sizeof(STI7105MachineClass),
        .abstract = true,
    },
    {
        .name = MACHINE_TYPE_NAME("vip1003g"),
        .parent = TYPE_STI7105_MACHINE,
        .class_init = vip1003g_machine_class_init,
    },
};

static void sti7105_register_types(void)
{
    type_register_static(&st_asc_info);
}

type_init(sti7105_register_types)
DEFINE_TYPES(sti7105_machine_types)
