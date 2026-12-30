/*
 * Molchip FY01 vision DSP, "VDSP" (0x20000000): the driver's side of it
 * (drivers/misc/mc_vdsp.c).  There is no core, so nothing is computed.
 *
 * 0x00 bit 0 tells the DSP there is a request, 0x20 bits 24:23 hold it off
 * and bit 3 in reset, 0x24 bit 2 stalls it, 0x30 its interrupt to the ARM
 * (write 0 to clear), 0x40 its boot vector, 0x44 / 0x48 the request's
 * source and result.  The rest of the page is clocks and pads: storage.
 *
 * The core is a Cadence Vision P6.  The SDK's sample program for it is a
 * neural network runtime made of that core's wide instructions, which are
 * described nowhere public.  A running DSP here answers a request with its
 * interrupt and leaves the result buffer alone; the first one says so
 * (-d unimp).
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/irq.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_MC_VDSP "mc-vdsp"
OBJECT_DECLARE_SIMPLE_TYPE(McVdspState, MC_VDSP)

#define VDSP_SIZE           0x1000

#define R_NOTIFY            0x00
#define R_RESET             0x20
#define R_RUN               0x24
#define R_INT               0x30

#define RESET_OFF           (3u << 23)
#define RUN_STALL           (1u << 2)
#define DONE_NS             (1 * SCALE_MS)

struct McVdspState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer timer;
    uint32_t regs[VDSP_SIZE / 4];
    bool warned;
};

static void mc_vdsp_done(void *opaque)
{
    McVdspState *s = opaque;

    if (!s->warned) {
        qemu_log_mask(LOG_UNIMP, "mc-vdsp: a request was answered, but "
                      "nothing is computed: its result is not valid\n");
        s->warned = true;
    }
    s->regs[R_INT / 4] = 1;
    qemu_irq_raise(s->irq);
}

static uint64_t mc_vdsp_read(void *opaque, hwaddr off, unsigned size)
{
    return ((McVdspState *)opaque)->regs[off / 4];
}

static void mc_vdsp_write(void *opaque, hwaddr off, uint64_t val,
                          unsigned size)
{
    McVdspState *s = opaque;

    s->regs[off / 4] = val;
    if (off == R_INT) {
        qemu_set_irq(s->irq, val & 1);
    } else if (off == R_NOTIFY && (val & 1) &&
               !(s->regs[R_RESET / 4] & RESET_OFF) &&
               !(s->regs[R_RUN / 4] & RUN_STALL)) {
        timer_mod(&s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + DONE_NS);
    }
}

static const MemoryRegionOps mc_vdsp_ops = {
    .read = mc_vdsp_read,
    .write = mc_vdsp_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void mc_vdsp_reset(DeviceState *dev)
{
    McVdspState *s = MC_VDSP(dev);

    timer_del(&s->timer);
    memset(s->regs, 0, sizeof(s->regs));
    s->regs[R_RESET / 4] = RESET_OFF;
    qemu_irq_lower(s->irq);
}

static void mc_vdsp_init(Object *obj)
{
    McVdspState *s = MC_VDSP(obj);

    memory_region_init_io(&s->iomem, obj, &mc_vdsp_ops, s, TYPE_MC_VDSP,
                          VDSP_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    timer_init_ns(&s->timer, QEMU_CLOCK_VIRTUAL, mc_vdsp_done, s);
}

static const VMStateDescription vmstate_mc_vdsp = {
    .name = TYPE_MC_VDSP,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, McVdspState, VDSP_SIZE / 4),
        VMSTATE_TIMER(timer, McVdspState),
        VMSTATE_END_OF_LIST()
    }
};

static void mc_vdsp_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->vmsd = &vmstate_mc_vdsp;
    device_class_set_legacy_reset(dc, mc_vdsp_reset);
}

static const TypeInfo mc_vdsp_info = {
    .name           = TYPE_MC_VDSP,
    .parent         = TYPE_SYS_BUS_DEVICE,
    .instance_size  = sizeof(McVdspState),
    .instance_init  = mc_vdsp_init,
    .class_init     = mc_vdsp_class_init,
};

static void mc_vdsp_register_types(void)
{
    type_register_static(&mc_vdsp_info);
}

type_init(mc_vdsp_register_types)
