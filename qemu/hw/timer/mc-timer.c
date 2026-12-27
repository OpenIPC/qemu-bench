/*
 * Molchip timer block: the one-shot delay channels, and the free-running
 * system counter
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qemu/host-utils.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_MC_TIMER "mc-timer"
OBJECT_DECLARE_SIMPLE_TYPE(McTimerState, MC_TIMER)

#define MC_TIMER_SIZE       0x400
#define MC_TIMER_CHANS      4
#define MC_TIMER_STRIDE     0x40

#define R_LOAD_LO           0x00
#define R_LOAD_HI           0x04
#define R_CTRL              0x10
#define R_INT               0x14

#define CTRL_EN             (1u << 0)
#define CTRL_START          (1u << 1)
#define INT_MASK            (1u << 0)
#define INT_RAW             (1u << 1)
#define INT_CLR             (1u << 3)

typedef struct McTimerChan {
    uint32_t load_lo, load_hi, ctrl;
    bool mask, raw;
    int64_t expiry;
} McTimerChan;

struct McTimerState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *timer;
    uint32_t freq;
    McTimerChan ch[MC_TIMER_CHANS];
};

static void mc_timer_update(McTimerState *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), next = INT64_MAX;
    bool level = false;

    for (int i = 0; i < MC_TIMER_CHANS; i++) {
        McTimerChan *c = &s->ch[i];

        if (c->expiry && c->expiry <= now) {
            c->expiry = 0;
            c->raw = true;
        }
        if (c->expiry) {
            next = MIN(next, c->expiry);
        }
        level |= c->raw && !c->mask;
    }
    if (next == INT64_MAX) {
        timer_del(s->timer);
    } else {
        timer_mod(s->timer, next);
    }
    qemu_set_irq(s->irq, level);
}

static void mc_timer_tick(void *opaque)
{
    mc_timer_update(opaque);
}

static uint64_t mc_timer_read(void *opaque, hwaddr off, unsigned size)
{
    McTimerState *s = opaque;
    McTimerChan *c;

    if (off >= MC_TIMER_CHANS * MC_TIMER_STRIDE) {
        return 0;
    }
    c = &s->ch[off / MC_TIMER_STRIDE];
    switch (off % MC_TIMER_STRIDE) {
    case R_LOAD_LO:
        return c->load_lo;
    case R_LOAD_HI:
        return c->load_hi;
    case R_CTRL:
        return c->ctrl;
    case R_INT:
        mc_timer_update(s);
        return (c->mask ? INT_MASK : 0) | (c->raw ? INT_RAW : 0);
    default:
        qemu_log_mask(LOG_UNIMP, "mc-timer: read 0x%03" HWADDR_PRIx "\n", off);
        return 0;
    }
}

static void mc_timer_write(void *opaque, hwaddr off, uint64_t val,
                           unsigned size)
{
    McTimerState *s = opaque;
    McTimerChan *c;

    if (off >= MC_TIMER_CHANS * MC_TIMER_STRIDE) {
        return;
    }
    c = &s->ch[off / MC_TIMER_STRIDE];
    switch (off % MC_TIMER_STRIDE) {
    case R_LOAD_LO:
        c->load_lo = val;
        break;
    case R_LOAD_HI:
        c->load_hi = val;
        break;
    case R_CTRL:
        if ((val & (CTRL_EN | CTRL_START)) == (CTRL_EN | CTRL_START)) {
            if ((c->ctrl & (CTRL_EN | CTRL_START)) !=
                (CTRL_EN | CTRL_START)) {
                uint64_t ticks = (uint64_t)c->load_hi << 32 | c->load_lo;

                c->raw = false;
                c->expiry = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1 +
                            muldiv64(ticks, NANOSECONDS_PER_SECOND, s->freq);
            }
        } else {
            c->expiry = 0;
        }
        c->ctrl = val;
        break;
    case R_INT:
        c->mask = val & INT_MASK;
        if (val & INT_CLR) {
            c->raw = false;
        }
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "mc-timer: write 0x%03" HWADDR_PRIx
                      " = 0x%08x\n", off, (uint32_t)val);
        break;
    }
    mc_timer_update(s);
}

static const MemoryRegionOps mc_timer_ops = {
    .read = mc_timer_read,
    .write = mc_timer_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void mc_timer_reset(DeviceState *dev)
{
    McTimerState *s = MC_TIMER(dev);

    memset(s->ch, 0, sizeof(s->ch));
    timer_del(s->timer);
}

static void mc_timer_init(Object *obj)
{
    McTimerState *s = MC_TIMER(obj);

    memory_region_init_io(&s->iomem, obj, &mc_timer_ops, s, TYPE_MC_TIMER,
                          MC_TIMER_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, mc_timer_tick, s);
}

static const VMStateDescription vmstate_mc_timer_chan = {
    .name = "mc-timer-chan",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(load_lo, McTimerChan),
        VMSTATE_UINT32(load_hi, McTimerChan),
        VMSTATE_UINT32(ctrl, McTimerChan),
        VMSTATE_BOOL(mask, McTimerChan),
        VMSTATE_BOOL(raw, McTimerChan),
        VMSTATE_INT64(expiry, McTimerChan),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_mc_timer = {
    .name = TYPE_MC_TIMER,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_TIMER_PTR(timer, McTimerState),
        VMSTATE_STRUCT_ARRAY(ch, McTimerState, MC_TIMER_CHANS, 1,
                             vmstate_mc_timer_chan, McTimerChan),
        VMSTATE_END_OF_LIST()
    }
};

static const Property mc_timer_props[] = {
    DEFINE_PROP_UINT32("freq", McTimerState, freq, 36000000),
};

static void mc_timer_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->vmsd = &vmstate_mc_timer;
    device_class_set_legacy_reset(dc, mc_timer_reset);
    device_class_set_props(dc, mc_timer_props);
}

static const TypeInfo mc_timer_info = {
    .name          = TYPE_MC_TIMER,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(McTimerState),
    .instance_init = mc_timer_init,
    .class_init    = mc_timer_class_init,
};

#define TYPE_MC_SYSTIMER "mc-systimer"
OBJECT_DECLARE_SIMPLE_TYPE(McSystimerState, MC_SYSTIMER)

#define MC_SYSTIMER_SIZE    0x100
#define R_COUNT             0x04

struct McSystimerState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    uint32_t rate;
};

static uint64_t mc_systimer_read(void *opaque, hwaddr off, unsigned size)
{
    McSystimerState *s = opaque;

    if (off == R_COUNT) {
        return (uint32_t)muldiv64(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL),
                                  s->rate, NANOSECONDS_PER_SECOND);
    }
    qemu_log_mask(LOG_UNIMP, "mc-systimer: read 0x%02" HWADDR_PRIx "\n", off);
    return 0;
}

static void mc_systimer_write(void *opaque, hwaddr off, uint64_t val,
                              unsigned size)
{
    qemu_log_mask(LOG_UNIMP, "mc-systimer: write 0x%02" HWADDR_PRIx
                  " = 0x%08x\n", off, (uint32_t)val);
}

static const MemoryRegionOps mc_systimer_ops = {
    .read = mc_systimer_read,
    .write = mc_systimer_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void mc_systimer_init(Object *obj)
{
    McSystimerState *s = MC_SYSTIMER(obj);

    memory_region_init_io(&s->iomem, obj, &mc_systimer_ops, s,
                          TYPE_MC_SYSTIMER, MC_SYSTIMER_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
}

static const Property mc_systimer_props[] = {
    DEFINE_PROP_UINT32("rate", McSystimerState, rate, 1000),
};

static void mc_systimer_class_init(ObjectClass *oc, const void *data)
{
    device_class_set_props(DEVICE_CLASS(oc), mc_systimer_props);
}

static const TypeInfo mc_systimer_info = {
    .name          = TYPE_MC_SYSTIMER,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(McSystimerState),
    .instance_init = mc_systimer_init,
    .class_init    = mc_systimer_class_init,
};

static void mc_timer_register_types(void)
{
    type_register_static(&mc_timer_info);
    type_register_static(&mc_systimer_info);
}

type_init(mc_timer_register_types)
