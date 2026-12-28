/*
 * Molchip watchdog ("mc,wdt", drivers/watchdog/molchip_wdt.c)
 *
 *   0x00 LOAD (writing it restarts the count)
 *   0x04 CTRL  bit 0 interrupt, 1 run, 2 new mode, 3 reset
 *   0x08 CLEAR   0x0C INTRAW   0x10 INT   0x14 VALUE
 *   0x18 LOCK: 0x1ACCE551 opens the registers, anything else shuts them
 *   0x20 IRQVAL
 *
 * A 32768 Hz down counter.  The registers are open at reset: the vendor
 * U-Boot's "reboot" command writes them without unlocking.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/irq.h"
#include "hw/ptimer.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "system/watchdog.h"
#include "qom/object.h"

#define TYPE_MC_WDT "mc-wdt"
OBJECT_DECLARE_SIMPLE_TYPE(McWdtState, MC_WDT)

#define MC_WDT_SIZE         0x400
#define MC_WDT_HZ           32768

#define R_LOAD              0x00
#define R_CTRL              0x04
#define R_CLEAR             0x08
#define R_INTRAW            0x0C
#define R_INT               0x10
#define R_VALUE             0x14
#define R_LOCK              0x18
#define R_IRQVAL            0x20

#define CTRL_IRQ_EN         (1u << 0)
#define CTRL_RUN            (1u << 1)
#define CTRL_RST_EN         (1u << 3)
#define UNLOCK_KEY          0x1ACCE551

struct McWdtState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    ptimer_state *pt;
    uint32_t load, ctrl, irqval;
    bool raw, locked;
};

static void mc_wdt_update(McWdtState *s)
{
    qemu_set_irq(s->irq, s->raw && (s->ctrl & CTRL_IRQ_EN));
}

/* Called inside a ptimer transaction. */
static void mc_wdt_restart(McWdtState *s)
{
    ptimer_set_limit(s->pt, MAX(s->load, 1), 1);
    if (s->ctrl & CTRL_RUN) {
        ptimer_run(s->pt, 0);
    } else {
        ptimer_stop(s->pt);
    }
}

static void mc_wdt_expire(void *opaque)
{
    McWdtState *s = opaque;

    s->raw = true;
    mc_wdt_update(s);
    if (s->ctrl & CTRL_RST_EN) {
        qemu_log_mask(CPU_LOG_RESET, "mc-wdt: timed out, resetting\n");
        watchdog_perform_action();
    }
}

static uint64_t mc_wdt_read(void *opaque, hwaddr off, unsigned size)
{
    McWdtState *s = opaque;

    switch (off) {
    case R_LOAD:
        return s->load;
    case R_CTRL:
        return s->ctrl;
    case R_INTRAW:
        return s->raw;
    case R_INT:
        return s->raw && (s->ctrl & CTRL_IRQ_EN);
    case R_VALUE:
        return ptimer_get_count(s->pt);
    case R_LOCK:
        return s->locked;
    case R_IRQVAL:
        return s->irqval;
    default:
        return 0;
    }
}

static void mc_wdt_write(void *opaque, hwaddr off, uint64_t val,
                         unsigned size)
{
    McWdtState *s = opaque;
    uint32_t old = s->ctrl;

    if (off == R_LOCK) {
        s->locked = val != UNLOCK_KEY;
        return;
    }
    if (s->locked) {
        return;
    }
    ptimer_transaction_begin(s->pt);
    switch (off) {
    case R_LOAD:
        s->load = val;
        mc_wdt_restart(s);
        break;
    case R_CTRL:
        s->ctrl = val & 0xF;
        if ((old ^ s->ctrl) & CTRL_RUN) {
            mc_wdt_restart(s);
        }
        break;
    case R_CLEAR:
        s->raw = false;
        break;
    case R_IRQVAL:
        s->irqval = val;
        break;
    }
    ptimer_transaction_commit(s->pt);
    mc_wdt_update(s);
}

static const MemoryRegionOps mc_wdt_ops = {
    .read = mc_wdt_read,
    .write = mc_wdt_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void mc_wdt_reset(DeviceState *dev)
{
    McWdtState *s = MC_WDT(dev);

    s->load = UINT32_MAX;
    s->ctrl = s->irqval = 0;
    s->raw = s->locked = false;
    ptimer_transaction_begin(s->pt);
    mc_wdt_restart(s);
    ptimer_transaction_commit(s->pt);
    mc_wdt_update(s);
}

static void mc_wdt_realize(DeviceState *dev, Error **errp)
{
    McWdtState *s = MC_WDT(dev);

    s->pt = ptimer_init(mc_wdt_expire, s,
                        PTIMER_POLICY_NO_IMMEDIATE_TRIGGER |
                        PTIMER_POLICY_NO_IMMEDIATE_RELOAD |
                        PTIMER_POLICY_NO_COUNTER_ROUND_DOWN);
    ptimer_transaction_begin(s->pt);
    ptimer_set_freq(s->pt, MC_WDT_HZ);
    ptimer_transaction_commit(s->pt);
}

static void mc_wdt_init(Object *obj)
{
    McWdtState *s = MC_WDT(obj);

    memory_region_init_io(&s->iomem, obj, &mc_wdt_ops, s, TYPE_MC_WDT,
                          MC_WDT_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static const VMStateDescription vmstate_mc_wdt = {
    .name = TYPE_MC_WDT,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_PTIMER(pt, McWdtState),
        VMSTATE_UINT32(load, McWdtState),
        VMSTATE_UINT32(ctrl, McWdtState),
        VMSTATE_UINT32(irqval, McWdtState),
        VMSTATE_BOOL(raw, McWdtState),
        VMSTATE_BOOL(locked, McWdtState),
        VMSTATE_END_OF_LIST()
    }
};

static void mc_wdt_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = mc_wdt_realize;
    dc->vmsd = &vmstate_mc_wdt;
    device_class_set_legacy_reset(dc, mc_wdt_reset);
    set_bit(DEVICE_CATEGORY_WATCHDOG, dc->categories);
}

static const TypeInfo mc_wdt_info = {
    .name          = TYPE_MC_WDT,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(McWdtState),
    .instance_init = mc_wdt_init,
    .class_init    = mc_wdt_class_init,
};

static void mc_wdt_register_types(void)
{
    type_register_static(&mc_wdt_info);
}

type_init(mc_wdt_register_types)
