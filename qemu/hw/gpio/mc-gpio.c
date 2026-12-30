/*
 * Molchip GPIO ("molchip,gpioN", drivers/gpio/gpio-molchip.c): 16 pins
 *
 *   0x00 DATA   0x04 DMSK (pins DATA accesses reach)
 *   0x08 DIR (1 = output: mc_direction_output() sets it, whatever the
 *        comment next to the driver's #define says)
 *   0x0C IS (1 = level)   0x10 IBE (both edges)
 *   0x14 IEV (1 = rising / high)   0x18 IE   0x1C RIS   0x20 MIS
 *   0x24 IC (write 1 to clear)     0x28 INEN
 *
 * Input lines idle high, as with the pad pull-ups; "in" drives them, and
 * "out" follows the pins set as outputs.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_MC_GPIO "mc-gpio"
OBJECT_DECLARE_SIMPLE_TYPE(McGpioState, MC_GPIO)

#define MC_GPIO_SIZE        0x1000
#define MC_GPIO_PINS        16
#define PIN_MASK            0xFFFF

enum {
    G_DATA, G_DMSK, G_DIR, G_IS, G_IBE, G_IEV, G_IE, G_RIS, G_MIS, G_IC,
    G_INEN, G_NREGS
};

struct McGpioState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    qemu_irq out[MC_GPIO_PINS];
    uint32_t regs[G_NREGS];
    uint32_t in;
    uint32_t in_reset;
    uint32_t edge;              /* latched edge interrupts */
    uint32_t pins;              /* the levels last seen */
};

static uint32_t mc_gpio_ris(McGpioState *s)
{
    uint32_t level = ~(s->pins ^ s->regs[G_IEV]) & s->regs[G_IS];

    return (level | (s->edge & ~s->regs[G_IS])) & PIN_MASK;
}

static void mc_gpio_update(McGpioState *s)
{
    uint32_t dir = s->regs[G_DIR];
    uint32_t pins = ((s->regs[G_DATA] & dir) | (s->in & ~dir)) & PIN_MASK;
    uint32_t changed = pins ^ s->pins;

    s->edge |= changed & (s->regs[G_IBE] | ~(pins ^ s->regs[G_IEV]));
    s->pins = pins;
    for (int i = 0; i < MC_GPIO_PINS; i++) {
        if (changed >> i & 1) {
            qemu_set_irq(s->out[i], pins >> i & 1);
        }
    }
    qemu_set_irq(s->irq, !!(mc_gpio_ris(s) & s->regs[G_IE]));
}

static void mc_gpio_set_in(void *opaque, int n, int level)
{
    McGpioState *s = opaque;

    s->in = deposit32(s->in, n, 1, !!level);
    mc_gpio_update(s);
}

static uint64_t mc_gpio_read(void *opaque, hwaddr off, unsigned size)
{
    McGpioState *s = opaque;

    switch (off / 4) {
    case G_DATA:
        return s->pins & s->regs[G_DMSK];
    case G_RIS:
        return mc_gpio_ris(s);
    case G_MIS:
        return mc_gpio_ris(s) & s->regs[G_IE];
    case G_IC:
        return 0;
    default:
        return off / 4 < G_NREGS ? s->regs[off / 4] : 0;
    }
}

static void mc_gpio_write(void *opaque, hwaddr off, uint64_t val,
                          unsigned size)
{
    McGpioState *s = opaque;
    uint32_t mask = s->regs[G_DMSK];

    val &= PIN_MASK;
    switch (off / 4) {
    case G_DATA:
        s->regs[G_DATA] = (s->regs[G_DATA] & ~mask) | (val & mask);
        break;
    case G_IC:
        s->edge &= ~val;
        break;
    case G_RIS:
    case G_MIS:
        break;
    default:
        if (off / 4 < G_NREGS) {
            s->regs[off / 4] = val;
        } else {
            qemu_log_mask(LOG_UNIMP, "mc-gpio: write 0x%02" HWADDR_PRIx
                          " = 0x%04x\n", off, (uint32_t)val);
        }
        break;
    }
    mc_gpio_update(s);
}

static const MemoryRegionOps mc_gpio_ops = {
    .read = mc_gpio_read,
    .write = mc_gpio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void mc_gpio_reset(DeviceState *dev)
{
    McGpioState *s = MC_GPIO(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->in = s->in_reset;
    s->pins = s->in & PIN_MASK;
    s->edge = 0;
    mc_gpio_update(s);
}

static void mc_gpio_init(Object *obj)
{
    McGpioState *s = MC_GPIO(obj);

    memory_region_init_io(&s->iomem, obj, &mc_gpio_ops, s, TYPE_MC_GPIO,
                          MC_GPIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    qdev_init_gpio_in_named(DEVICE(obj), mc_gpio_set_in, "in", MC_GPIO_PINS);
    qdev_init_gpio_out_named(DEVICE(obj), s->out, "out", MC_GPIO_PINS);
}

static const VMStateDescription vmstate_mc_gpio = {
    .name = TYPE_MC_GPIO,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, McGpioState, G_NREGS),
        VMSTATE_UINT32(in, McGpioState),
        VMSTATE_UINT32(edge, McGpioState),
        VMSTATE_UINT32(pins, McGpioState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property mc_gpio_props[] = {
    DEFINE_PROP_UINT32("in-reset", McGpioState, in_reset, PIN_MASK),
};

static void mc_gpio_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->vmsd = &vmstate_mc_gpio;
    device_class_set_legacy_reset(dc, mc_gpio_reset);
    device_class_set_props(dc, mc_gpio_props);
}

static const TypeInfo mc_gpio_info = {
    .name          = TYPE_MC_GPIO,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(McGpioState),
    .instance_init = mc_gpio_init,
    .class_init    = mc_gpio_class_init,
};

static void mc_gpio_register_types(void)
{
    type_register_static(&mc_gpio_info);
}

type_init(mc_gpio_register_types)
