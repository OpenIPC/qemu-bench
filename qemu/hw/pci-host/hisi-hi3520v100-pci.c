/*
 * HiSilicon Hi3520 V100 PCI host controller (0xB0000000, VIC source 29),
 * as the master's 2.6.24 kernel drives it in host mode (pcimod=host:
 * arch/arm/mach-hi3520v100 pci.c, hi3520_read_config / write_config,
 * pci_hi3520_preinit / setup / postinit).  Register map from the Hi3520
 * datasheet, chapter 9.
 *
 * The CPU has no configuration window: every configuration cycle goes
 * through the controller's DMA engines, between a dword in DDR and the
 * PCI side.
 *   0x00 / 0x04 / 0x08  write DMA: PCI address, DDR address, control
 *   0x20 / 0x24 / 0x28  read DMA: the same
 *       control: [31:8] bytes, [7:4] command (0xA configuration read,
 *       0xB configuration write), [0] start; it reads 0 again when the
 *       transfer is over (the kernel polls it)
 *   0x40 CPU_IMASK, 0x44 CPU_ISTATUS (write 1 to clear): [27:24] INTD ..
 *       INTA, [9] / [8] read DMA aborted / done, [1] / [0] write DMA
 *   0x74 / 0x98 the inbound prefetchable window (the kernel opens PCI
 *       0xC0000000-0xFFFFFFFF: all of DDR)
 * A configuration address on bus 0 selects the device by a one-hot IDSEL,
 * AD16 + slot (slots from 15 on all share AD31), function [10:8] and
 * register [7:2]; on other buses it is type 1 (bus [23:16], device and
 * function [15:8], [0] set).  The kernel reuses one buffer and never
 * looks at the abort bits, so a slot no device answers reads all-ones,
 * as on the bus.  Put devices at slots 0..14.
 *
 * Addresses pass through both ways unchanged: CPU 0xB0010000-0xB001FFFF
 * is PCI I/O there, 0xB0020000-0xBFFFFFFF PCI memory there, and a bus
 * master's address is the CPU's physical address (what the kernel's
 * dma_map_* return).  The kernel routes every device's pin to irq 29 and
 * unmasks only INTA, with no handler of its own: INTA..INTD in ISTATUS
 * follow the lines (they do not latch), and every device pin is wired to
 * INTA.  There is no host bridge device on the bus.
 *
 * Not modelled: the memory / I/O DMA commands (this kernel uses only the
 * configuration ones), device mode, the doorbells, the window error bits.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/units.h"
#include "hw/irq.h"
#include "hw/pci/pci.h"
#include "hw/pci/pci_bus.h"
#include "hw/pci/pci_host.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include "system/address-spaces.h"
#include "system/memory.h"

#define TYPE_HISI_HI3520V100_PCI "hisi-hi3520v100-pci"
OBJECT_DECLARE_SIMPLE_TYPE(HisiHi3520PciState, HISI_HI3520V100_PCI)

#define PCI_REGS_SIZE       0x10000
#define PCI_NREGS           (0x400 / 4)
#define HI_PCI_IO_BASE         0xb0010000
#define HI_PCI_IO_SIZE         0x10000
#define HI_PCI_MEM_BASE        0xb0020000
#define HI_PCI_MEM_SIZE        0x0ffe0000

#define WDMA_PCI_ADDR       0x00
#define WDMA_AHB_ADDR       0x04
#define WDMA_CONTROL        0x08
#define RDMA_PCI_ADDR       0x20
#define RDMA_AHB_ADDR       0x24
#define RDMA_CONTROL        0x28
#define CPU_IMASK           0x40
#define CPU_ISTATUS         0x44
#define CPU_VERSION         0x4c

#define DMA_START           1u
#define CMD_CFG_READ        0xa
#define CMD_CFG_WRITE       0xb

#define IST_WDMA_END        (1u << 0)
#define IST_WDMA_ABORT      (1u << 1)
#define IST_RDMA_END        (1u << 8)
#define IST_RDMA_ABORT      (1u << 9)
#define IST_INTX_SHIFT      24

struct HisiHi3520PciState {
    PCIHostState parent_obj;

    MemoryRegion regs;
    MemoryRegion pci_mem, pci_io;       /* the bus's spaces */
    MemoryRegion mem_abort, io_abort;   /* nothing there: all-ones */
    MemoryRegion mem_win, io_win;       /* the CPU's view of them */
    qemu_irq irq;

    uint32_t r[PCI_NREGS];
    uint32_t intx;                      /* INTA..INTD levels, bits 0..3 */
};

static uint32_t hi_pci_istatus(HisiHi3520PciState *s)
{
    return s->r[CPU_ISTATUS / 4] | s->intx << IST_INTX_SHIFT;
}

static void hi_pci_update_irq(HisiHi3520PciState *s)
{
    qemu_set_irq(s->irq, (hi_pci_istatus(s) & s->r[CPU_IMASK / 4]) != 0);
}

/* every pin to INTA: the kernel unmasks nothing else */
static int hi_pci_map_irq(PCIDevice *d, int pin)
{
    return 0;
}

static void hi_pci_set_irq(void *opaque, int n, int level)
{
    HisiHi3520PciState *s = opaque;

    s->intx = deposit32(s->intx, n, 1, level != 0);
    hi_pci_update_irq(s);
}

/* the device a configuration address selects, and the register */
static PCIDevice *hi_pci_cfg_device(HisiHi3520PciState *s, uint32_t a,
                                 uint32_t *reg)
{
    PCIBus *bus = PCI_HOST_BRIDGE(s)->bus;

    *reg = a & 0xfc;
    if ((a & 3) == 0) {
        uint32_t idsel = a >> 16;

        if (!idsel) {
            return NULL;
        }
        return pci_find_device(bus, 0, PCI_DEVFN(ctz32(idsel),
                                                 (a >> 8) & 7));
    }
    if ((a & 3) == 1) {
        return pci_find_device(bus, (a >> 16) & 0xff, (a >> 8) & 0xff);
    }
    return NULL;
}

/* a configuration read or write DMA; returns the ISTATUS bits it sets */
static uint32_t hi_pci_cfg_dma(HisiHi3520PciState *s, bool write)
{
    uint32_t ctl = s->r[(write ? WDMA_CONTROL : RDMA_CONTROL) / 4];
    uint32_t a = s->r[(write ? WDMA_PCI_ADDR : RDMA_PCI_ADDR) / 4];
    uint32_t ahb = s->r[(write ? WDMA_AHB_ADDR : RDMA_AHB_ADDR) / 4];
    uint32_t end = write ? IST_WDMA_END : IST_RDMA_END;
    uint32_t abort = write ? IST_WDMA_ABORT : IST_RDMA_ABORT;
    uint32_t bytes = MAX(4u, MIN(ctl >> 8, 256u)) & ~3u;
    uint32_t cmd = (ctl >> 4) & 0xf, reg;
    PCIDevice *d;

    if (cmd != (write ? CMD_CFG_WRITE : CMD_CFG_READ)) {
        qemu_log_mask(LOG_UNIMP, "hisi-hi3520v100-pci: DMA command 0x%x "
                      "not modelled\n", cmd);
        return end | abort;
    }
    d = hi_pci_cfg_device(s, a, &reg);
    for (uint32_t i = 0; i < bytes; i += 4, reg += 4) {
        uint32_t v = 0xffffffff;

        if (write) {
            if (address_space_read(&address_space_memory, ahb + i,
                                   MEMTXATTRS_UNSPECIFIED, &v, 4)) {
                return end | abort;
            }
            if (d && reg < PCI_CONFIG_SPACE_SIZE) {
                pci_host_config_write_common(d, reg, PCI_CONFIG_SPACE_SIZE,
                                             le32_to_cpu(v), 4);
            }
        } else {
            if (d && reg < PCI_CONFIG_SPACE_SIZE) {
                v = pci_host_config_read_common(d, reg,
                                                PCI_CONFIG_SPACE_SIZE, 4);
            }
            v = cpu_to_le32(v);
            address_space_write(&address_space_memory, ahb + i,
                                MEMTXATTRS_UNSPECIFIED, &v, 4);
        }
    }
    return d ? end : end | abort;
}

static uint64_t hi_pci_regs_read(void *opaque, hwaddr addr, unsigned size)
{
    HisiHi3520PciState *s = opaque;

    if (addr >= PCI_NREGS * 4) {
        return 0;
    }
    if (addr == CPU_ISTATUS) {
        return hi_pci_istatus(s);
    }
    return s->r[addr / 4];
}

static void hi_pci_regs_write(void *opaque, hwaddr addr, uint64_t val,
                           unsigned size)
{
    HisiHi3520PciState *s = opaque;

    if (addr >= PCI_NREGS * 4) {
        return;
    }
    switch (addr) {
    case CPU_ISTATUS:
        s->r[addr / 4] &= ~val;             /* INTx are levels: not here */
        hi_pci_update_irq(s);
        return;
    case CPU_IMASK:
        s->r[addr / 4] = val;
        hi_pci_update_irq(s);
        return;
    case CPU_VERSION:
        return;
    case WDMA_CONTROL:
    case RDMA_CONTROL:
        s->r[addr / 4] = val & ~DMA_START;
        if (val & DMA_START) {
            s->r[CPU_ISTATUS / 4] |= hi_pci_cfg_dma(s, addr == WDMA_CONTROL);
            hi_pci_update_irq(s);
        }
        return;
    }
    s->r[addr / 4] = val;
}

static const MemoryRegionOps hi_pci_regs_ops = {
    .read = hi_pci_regs_read,
    .write = hi_pci_regs_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

/* a bus address nothing decodes: master abort, all-ones */
static uint64_t hi_pci_abort_read(void *opaque, hwaddr addr, unsigned size)
{
    return MAKE_64BIT_MASK(0, size * 8);
}

static void hi_pci_abort_write(void *opaque, hwaddr addr, uint64_t val,
                            unsigned size)
{
}

static const MemoryRegionOps hi_pci_abort_ops = {
    .read = hi_pci_abort_read,
    .write = hi_pci_abort_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static void hi_pci_reset(DeviceState *dev)
{
    HisiHi3520PciState *s = HISI_HI3520V100_PCI(dev);

    memset(s->r, 0, sizeof(s->r));
    s->r[CPU_VERSION / 4] = 0x2380;         /* host mode */
    s->r[0x70 / 4] = 0xb0000001;
    s->r[0x74 / 4] = 0xb0000001;
    s->r[0x78 / 4] = 0x100;
    s->r[0x7c / 4] = 0x100;
    s->r[0x80 / 4] = 0x7;                   /* ready, memory, master */
    s->r[0x84 / 4] = 0x352019e5;
    s->r[0x94 / 4] = 0xffc00000;
    s->r[0x98 / 4] = 0xff800000;
    hi_pci_update_irq(s);
}

static void hi_pci_realize(DeviceState *dev, Error **errp)
{
    HisiHi3520PciState *s = HISI_HI3520V100_PCI(dev);
    PCIHostState *h = PCI_HOST_BRIDGE(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);
    Object *obj = OBJECT(dev);

    memory_region_init_io(&s->regs, obj, &hi_pci_regs_ops, s,
                          "hi3520v100-pci-regs", PCI_REGS_SIZE);
    memory_region_init(&s->pci_mem, obj, "hi3520v100-pci-mem", 4 * GiB);
    memory_region_init(&s->pci_io, obj, "hi3520v100-pci-io", 4 * GiB);
    memory_region_init_io(&s->mem_abort, obj, &hi_pci_abort_ops, s,
                          "hi3520v100-pci-mem-abort", 4 * GiB);
    memory_region_init_io(&s->io_abort, obj, &hi_pci_abort_ops, s,
                          "hi3520v100-pci-io-abort", 4 * GiB);
    memory_region_add_subregion_overlap(&s->pci_mem, 0, &s->mem_abort, -1);
    memory_region_add_subregion_overlap(&s->pci_io, 0, &s->io_abort, -1);
    memory_region_init_alias(&s->io_win, obj, "hi3520v100-pci-io-win",
                             &s->pci_io, HI_PCI_IO_BASE, HI_PCI_IO_SIZE);
    memory_region_init_alias(&s->mem_win, obj, "hi3520v100-pci-mem-win",
                             &s->pci_mem, HI_PCI_MEM_BASE, HI_PCI_MEM_SIZE);
    sysbus_init_mmio(sbd, &s->regs);
    sysbus_init_mmio(sbd, &s->io_win);
    sysbus_init_mmio(sbd, &s->mem_win);
    sysbus_init_irq(sbd, &s->irq);

    h->bus = pci_register_root_bus(dev, "pci", hi_pci_set_irq,
                                   hi_pci_map_irq, s, &s->pci_mem,
                                   &s->pci_io, PCI_DEVFN(0, 0), 4,
                                   TYPE_PCI_BUS);
}

static int hi_pci_post_load(void *opaque, int version_id)
{
    hi_pci_update_irq(opaque);
    return 0;
}

static const VMStateDescription vmstate_hi_pci = {
    .name = TYPE_HISI_HI3520V100_PCI,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = hi_pci_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(r, HisiHi3520PciState, PCI_NREGS),
        VMSTATE_UINT32(intx, HisiHi3520PciState),
        VMSTATE_END_OF_LIST()
    }
};

static void hi_pci_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = hi_pci_realize;
    device_class_set_legacy_reset(dc, hi_pci_reset);
    dc->vmsd = &vmstate_hi_pci;
    set_bit(DEVICE_CATEGORY_BRIDGE, dc->categories);
}

static const TypeInfo hi_pci_types[] = {
    {
        .name           = TYPE_HISI_HI3520V100_PCI,
        .parent         = TYPE_PCI_HOST_BRIDGE,
        .instance_size  = sizeof(HisiHi3520PciState),
        .class_init     = hi_pci_class_init,
    },
};

DEFINE_TYPES(hi_pci_types)
