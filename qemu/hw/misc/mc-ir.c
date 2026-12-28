/*
 * Molchip infrared receiver ("molchip,mcir", drivers/media/rc/ir-molchip.c)
 *
 * 0x00 enable, 0x04 config (31:16 the release time in 10 us), 0x08..0x18
 * the protocol's pulse widths, 0x20 / 0x24 DATAH / DATAL, 0x28 INTM (1 =
 * masked), 0x2C INTS (9:0 raw, 25:16 after the mask), 0x30 INTC (write 1 to
 * clear), 0x34 start.  Interrupt bits: 0 a code came in, 3 released, 4
 * repeated.
 *
 * There is no light: a remote's key is a write of its code to the
 * "scancode" property (qom-set).  The same code again before the release is
 * a repeat.  Pulses are not checked against the configured widths, and the
 * raw mode (interrupt bits 8 and 9) is not modelled.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "hw/irq.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_MC_IR "mc-ir"
OBJECT_DECLARE_SIMPLE_TYPE(McIrState, MC_IR)

#define IR_SIZE             0x100

#define R_ENABLE            0x00
#define R_CONFIG            0x04
#define R_DATAL             0x24
#define R_INTM              0x28
#define R_INTS              0x2C
#define R_INTC              0x30
#define R_START             0x34

#define INT_CODE            (1u << 0)
#define INT_RELEASE         (1u << 3)
#define INT_REPEAT          (1u << 4)
#define INT_ALL             0x33Fu

struct McIrState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *release;
    uint32_t regs[IR_SIZE / 4];
    uint32_t raw;
};

/* INTM and INTC have bits 9:8 of INTS at 17:16. */
static uint32_t mc_ir_bits(uint32_t v)
{
    return (v & 0xFF) | extract32(v, 16, 2) << 8;
}

static uint32_t mc_ir_ints(McIrState *s)
{
    uint32_t on = s->raw & ~mc_ir_bits(s->regs[R_INTM / 4]);

    return s->raw | on << 16;
}

static void mc_ir_update(McIrState *s)
{
    qemu_set_irq(s->irq, mc_ir_ints(s) >> 16);
}

static void mc_ir_release(void *opaque)
{
    McIrState *s = opaque;

    s->raw |= INT_RELEASE;
    mc_ir_update(s);
}

static void mc_ir_get_code(Object *obj, Visitor *v, const char *name,
                           void *opaque, Error **errp)
{
    visit_type_uint32(v, name, &MC_IR(obj)->regs[R_DATAL / 4], errp);
}

static void mc_ir_set_code(Object *obj, Visitor *v, const char *name,
                           void *opaque, Error **errp)
{
    McIrState *s = MC_IR(obj);
    uint32_t code;

    if (!visit_type_uint32(v, name, &code, errp)) {
        return;
    }
    if (!(s->regs[R_ENABLE / 4] & 1) || !(s->regs[R_START / 4] & 1)) {
        error_setg(errp, "the receiver is off: nothing has opened it");
        return;
    }
    if (timer_pending(s->release) && code == s->regs[R_DATAL / 4]) {
        s->raw |= INT_REPEAT;
    } else {
        s->regs[R_DATAL / 4] = code;
        s->raw |= INT_CODE;
    }
    timer_mod(s->release, qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) +
              MAX(extract32(s->regs[R_CONFIG / 4], 16, 16), 1) * 10);
    mc_ir_update(s);
}

static uint64_t mc_ir_read(void *opaque, hwaddr off, unsigned size)
{
    McIrState *s = opaque;

    return off == R_INTS ? mc_ir_ints(s) : s->regs[off / 4];
}

static void mc_ir_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    McIrState *s = opaque;

    if (off == R_INTC) {
        s->raw &= ~mc_ir_bits(val) & INT_ALL;
    } else if (off != R_INTS && off != R_DATAL && off != R_DATAL - 4) {
        s->regs[off / 4] = val;
    }
    mc_ir_update(s);
}

static const MemoryRegionOps mc_ir_ops = {
    .read = mc_ir_read,
    .write = mc_ir_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void mc_ir_reset(DeviceState *dev)
{
    McIrState *s = MC_IR(dev);

    timer_del(s->release);
    memset(s->regs, 0, sizeof(s->regs));
    s->regs[R_INTM / 4] = ~0u;
    s->raw = 0;
    mc_ir_update(s);
}

static void mc_ir_init(Object *obj)
{
    McIrState *s = MC_IR(obj);

    memory_region_init_io(&s->iomem, obj, &mc_ir_ops, s, TYPE_MC_IR, IR_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    s->release = timer_new_us(QEMU_CLOCK_VIRTUAL, mc_ir_release, s);
    object_property_add(obj, "scancode", "uint32", mc_ir_get_code,
                        mc_ir_set_code, NULL, NULL);
}

static const VMStateDescription vmstate_mc_ir = {
    .name = TYPE_MC_IR,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, McIrState, IR_SIZE / 4),
        VMSTATE_UINT32(raw, McIrState),
        VMSTATE_TIMER_PTR(release, McIrState),
        VMSTATE_END_OF_LIST()
    }
};

static void mc_ir_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->vmsd = &vmstate_mc_ir;
    device_class_set_legacy_reset(dc, mc_ir_reset);
}

static const TypeInfo mc_ir_info = {
    .name           = TYPE_MC_IR,
    .parent         = TYPE_SYS_BUS_DEVICE,
    .instance_size  = sizeof(McIrState),
    .instance_init  = mc_ir_init,
    .class_init     = mc_ir_class_init,
};

static void mc_ir_register_types(void)
{
    type_register_static(&mc_ir_info);
}

type_init(mc_ir_register_types)
