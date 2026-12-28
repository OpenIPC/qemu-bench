/*
 * Molchip FY10P hardware spinlocks (0x10C00000, "molchip,spinlock"): 32
 * locks, lock n (from 1) at 0x1000 * n.
 *
 * The kernel frees one by writing 0x55AA10C5, all of them at probe, and
 * takes one by reading it.  It looks at nothing it reads, so the value is a
 * guess: 0 for a lock now taken, 1 for one that was held.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_MC_SPINLOCK "mc-spinlock"
OBJECT_DECLARE_SIMPLE_TYPE(McSpinlockState, MC_SPINLOCK)

#define SPINLOCK_SIZE       0x21000
#define SPINLOCK_PAGE       0x1000
#define SPINLOCK_FREE       0x55AA10C5

struct McSpinlockState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    uint64_t held;
};

static uint64_t mc_spinlock_read(void *opaque, hwaddr off, unsigned size)
{
    McSpinlockState *s = opaque;
    unsigned n = off / SPINLOCK_PAGE;
    bool was = extract64(s->held, n, 1);

    if (!n || off % SPINLOCK_PAGE) {
        return 0;
    }
    s->held |= 1ull << n;
    return was;
}

static void mc_spinlock_write(void *opaque, hwaddr off, uint64_t val,
                              unsigned size)
{
    McSpinlockState *s = opaque;

    if (off % SPINLOCK_PAGE == 0 && val == SPINLOCK_FREE) {
        s->held &= ~(1ull << (off / SPINLOCK_PAGE));
    }
}

static const MemoryRegionOps mc_spinlock_ops = {
    .read = mc_spinlock_read,
    .write = mc_spinlock_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void mc_spinlock_reset(DeviceState *dev)
{
    MC_SPINLOCK(dev)->held = 0;
}

static void mc_spinlock_init(Object *obj)
{
    McSpinlockState *s = MC_SPINLOCK(obj);

    memory_region_init_io(&s->iomem, obj, &mc_spinlock_ops, s,
                          TYPE_MC_SPINLOCK, SPINLOCK_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
}

static const VMStateDescription vmstate_mc_spinlock = {
    .name = TYPE_MC_SPINLOCK,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT64(held, McSpinlockState),
        VMSTATE_END_OF_LIST()
    }
};

static void mc_spinlock_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->vmsd = &vmstate_mc_spinlock;
    device_class_set_legacy_reset(dc, mc_spinlock_reset);
}

static const TypeInfo mc_spinlock_info = {
    .name           = TYPE_MC_SPINLOCK,
    .parent         = TYPE_SYS_BUS_DEVICE,
    .instance_size  = sizeof(McSpinlockState),
    .instance_init  = mc_spinlock_init,
    .class_init     = mc_spinlock_class_init,
};

static void mc_spinlock_register_types(void)
{
    type_register_static(&mc_spinlock_info);
}

type_init(mc_spinlock_register_types)
