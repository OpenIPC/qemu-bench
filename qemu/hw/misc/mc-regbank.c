/*
 * Molchip register windows kept as storage: clocks, resets, pads, DDR
 *
 * "ready" is a list of offset, bits pairs: status bits that read as set,
 * for the hardware the boot loader waits on.  "values" is a list of
 * offset, value pairs loaded at reset.  "cpu1-reset-reg" names the
 * register whose bit 1 holds the second core in reset, "cpu1-start-reg"
 * the one with its start address: clearing the bit starts the core there.
 * "reset-reg" bit 0 resets the chip while "reset-key-reg" holds 0x5A5A5A5A.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "target/arm/arm-powerctl.h"
#include "system/runstate.h"
#include "qom/object.h"

#define TYPE_MC_REGBANK "mc-regbank"
OBJECT_DECLARE_SIMPLE_TYPE(McRegbankState, MC_REGBANK)

#define RESET_KEY           0x5A5A5A5A
#define SOFT_RESET_CORE1    (1u << 1)

struct McRegbankState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    char *name;
    uint32_t size;
    uint32_t nregs;
    uint32_t *regs;
    uint32_t cpu1_reset_reg;
    uint32_t cpu1_start_reg;
    uint32_t reset_reg;
    uint32_t reset_key_reg;
    uint32_t cpu1_mpidr;
    uint32_t last_read;
    uint32_t last_val;
    uint32_t nready;
    uint32_t *ready;
    uint32_t nvalues;
    uint32_t *values;
};

static uint64_t mc_regbank_read(void *opaque, hwaddr off, unsigned size)
{
    McRegbankState *s = opaque;
    uint32_t val = s->regs[off / 4];

    for (int i = 0; i + 1 < s->nready; i += 2) {
        if (s->ready[i] == (off & ~3)) {
            val |= s->ready[i + 1];
        }
    }
    if (off != s->last_read || val != s->last_val) {
        qemu_log_mask(LOG_UNIMP, "%s: read  +0x%05" HWADDR_PRIx " = 0x%08x\n",
                      s->name, off, val);
        s->last_read = off;
        s->last_val = val;
    }
    return extract32(val, (off & 3) * 8, size * 8);
}

static void mc_regbank_write(void *opaque, hwaddr off, uint64_t val,
                             unsigned size)
{
    McRegbankState *s = opaque;
    uint32_t old = s->regs[off / 4];

    qemu_log_mask(LOG_UNIMP, "%s: write +0x%05" HWADDR_PRIx " = 0x%08x\n",
                  s->name, off, (uint32_t)val);
    s->regs[off / 4] = deposit32(old, (off & 3) * 8, size * 8, val);
    if (s->cpu1_reset_reg && (off & ~3) == s->cpu1_reset_reg) {
        uint32_t changed = old ^ s->regs[off / 4];

        if ((changed & SOFT_RESET_CORE1) && (old & SOFT_RESET_CORE1)) {
            arm_set_cpu_on(s->cpu1_mpidr, s->regs[s->cpu1_start_reg / 4], 0, 3,
                           false);
        } else if (changed & SOFT_RESET_CORE1) {
            arm_set_cpu_off(s->cpu1_mpidr);
        }
    }
    if (s->reset_reg && (off & ~3) == s->reset_reg &&
        (s->regs[off / 4] & 1) &&
        s->regs[s->reset_key_reg / 4] == RESET_KEY) {
        qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
    }
}

static const MemoryRegionOps mc_regbank_ops = {
    .read = mc_regbank_read,
    .write = mc_regbank_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static void mc_regbank_reset(DeviceState *dev)
{
    McRegbankState *s = MC_REGBANK(dev);

    memset(s->regs, 0, s->nregs * 4);
    s->last_read = UINT32_MAX;
    for (int i = 0; i + 1 < s->nvalues; i += 2) {
        s->regs[s->values[i] / 4] = s->values[i + 1];
    }
    if (s->cpu1_reset_reg) {
        s->regs[s->cpu1_reset_reg / 4] |= SOFT_RESET_CORE1;
    }
}

static void mc_regbank_realize(DeviceState *dev, Error **errp)
{
    McRegbankState *s = MC_REGBANK(dev);

    if (!s->name || !s->size || s->size % 4) {
        error_setg(errp, "mc-regbank: name and a word-sized size are needed");
        return;
    }
    if (s->cpu1_reset_reg >= s->size || s->cpu1_start_reg >= s->size ||
        s->reset_reg >= s->size || s->reset_key_reg >= s->size) {
        error_setg(errp, "mc-regbank: %s: control registers out of range",
                   s->name);
        return;
    }
    for (int i = 0; i + 1 < s->nvalues; i += 2) {
        if (s->values[i] >= s->size) {
            error_setg(errp, "mc-regbank: %s: value out of range", s->name);
            return;
        }
    }
    s->nregs = s->size / 4;
    s->regs = g_new0(uint32_t, s->nregs);
    memory_region_init_io(&s->iomem, OBJECT(dev), &mc_regbank_ops, s, s->name,
                          s->size);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
}

static const VMStateDescription vmstate_mc_regbank = {
    .name = TYPE_MC_REGBANK,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_VARRAY_UINT32(regs, McRegbankState, nregs, 0,
                              vmstate_info_uint32, uint32_t),
        VMSTATE_END_OF_LIST()
    }
};

static const Property mc_regbank_props[] = {
    DEFINE_PROP_STRING("name", McRegbankState, name),
    DEFINE_PROP_UINT32("size", McRegbankState, size, 0x1000),
    DEFINE_PROP_UINT32("cpu1-reset-reg", McRegbankState, cpu1_reset_reg, 0),
    DEFINE_PROP_UINT32("cpu1-start-reg", McRegbankState, cpu1_start_reg, 0),
    DEFINE_PROP_UINT32("reset-reg", McRegbankState, reset_reg, 0),
    DEFINE_PROP_UINT32("reset-key-reg", McRegbankState, reset_key_reg, 0),
    DEFINE_PROP_UINT32("cpu1-mpidr", McRegbankState, cpu1_mpidr, 0x101),
    DEFINE_PROP_ARRAY("ready", McRegbankState, nready, ready,
                      qdev_prop_uint32, uint32_t),
    DEFINE_PROP_ARRAY("values", McRegbankState, nvalues, values,
                      qdev_prop_uint32, uint32_t),
};

static void mc_regbank_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = mc_regbank_realize;
    dc->vmsd = &vmstate_mc_regbank;
    device_class_set_legacy_reset(dc, mc_regbank_reset);
    device_class_set_props(dc, mc_regbank_props);
}

static const TypeInfo mc_regbank_info = {
    .name          = TYPE_MC_REGBANK,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(McRegbankState),
    .class_init    = mc_regbank_class_init,
};

static void mc_regbank_register_types(void)
{
    type_register_static(&mc_regbank_info);
}

type_init(mc_regbank_register_types)
