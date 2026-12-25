/*
 * SigmaStar Ifado pads as GPIO and their interrupt controller.
 *
 * From the SDK's drivers/sstar/gpio/ifado/hal_gpio_common.c and
 * irqchip/ifado/irq-gpi.c.
 *
 * PADTOP, bank 0x103E: a register for each of GPIO 0 to 77, with gaps (24 is
 * at 25, 42 at 49): bit 0 the level read, bit 1 the level driven, bit 2
 * output disabled, bit 3 the pad in its function mode.  A GPIO output reads
 * what it drives, any other pad its input: the QOM properties gpio0 to
 * gpio77, high unless cleared, as the boards' pull-ups hold them.
 *
 * GPI interrupts, bank 0x103D, 89 of them in six registers each: 0x00 mask,
 * 0x0C clear (acts once, reads 0), 0x12 falling edge instead of rising, 0x30
 * the status of those not masked.  A pad's interrupt has its register's
 * number; 85 to 88 are GPIO 78 to 81, SAR_GPIO3 to 0, whose levels come from
 * the ADC's bank on the lines "sar-pad" (by channel).  An
 * edge is kept while masked [assumed], and the reset value is all masked
 * [assumed: the kernel never masks what it does not use, and panics on one
 * that comes].
 *
 * Six pads also have a line of their own to the main controller, by level:
 * the card detects GPIO 22 and 6 and SAR_GPIO0 to 3 (irqs.h INT_FIQ_SD_CDZ,
 * INT_FIQ_SDIO_CDZ_IN, INT_FIQ_SAR_GPIO_0).
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/visitor.h"
#include "qemu/module.h"
#include "hw/irq.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"

#define TYPE_SSTAR_GPIO "sstar-gpio"
OBJECT_DECLARE_SIMPLE_TYPE(SstarGpioState, SSTAR_GPIO)

#define BANK_REGS       0x80
#define GPIOS           78
#define PADS            85
#define SAR_PADS        4
#define GPI_NUM         89
#define GPI_REGS        6

#define PAD_SDIO_CDZ    6
#define PAD_SD_CDZ      22
#define DIRECT_NUM      6

#define PAD_IN          BIT(0)
#define PAD_OUT         BIT(1)
#define PAD_OEN         BIT(2)
#define PAD_FUNC        BIT(3)

#define GPI_MASK        0x00
#define GPI_CLEAR       0x0C
#define GPI_FALLING     0x12
#define GPI_STATUS      0x30

struct SstarGpioState {
    SysBusDevice parent_obj;

    MemoryRegion pad_mr;
    MemoryRegion gpi_mr;
    qemu_irq irq;
    qemu_irq direct[DIRECT_NUM];
    uint16_t pad[BANK_REGS];
    uint16_t gpi[BANK_REGS];
    uint16_t pending[GPI_REGS];
    bool input[PADS];
    bool level[GPI_NUM];
};

static bool pad_level(SstarGpioState *s, int n)
{
    uint16_t v = s->pad[n];

    return v & (PAD_OEN | PAD_FUNC) ? s->input[n] : v & PAD_OUT;
}

static uint16_t gpi_status(SstarGpioState *s, int i)
{
    return s->pending[i] & ~s->gpi[GPI_MASK + i];
}

static void gpi_update(SstarGpioState *s)
{
    bool any = false;
    int i;

    for (i = 0; i < GPI_REGS; i++) {
        any |= gpi_status(s, i) != 0;
    }
    qemu_set_irq(s->irq, any);
}

static void pad_direct(SstarGpioState *s)
{
    int i;

    qemu_set_irq(s->direct[0], s->level[PAD_SDIO_CDZ]);
    qemu_set_irq(s->direct[1], s->level[PAD_SD_CDZ]);
    for (i = 0; i < SAR_PADS; i++) {
        qemu_set_irq(s->direct[2 + i], s->level[GPI_NUM - 1 - i]);
    }
}

static void gpi_edge(SstarGpioState *s, int n, bool level)
{
    if (level == s->level[n]) {
        return;
    }
    s->level[n] = level;
    pad_direct(s);
    if (level != !!(s->gpi[GPI_FALLING + n / 16] & BIT(n % 16))) {
        s->pending[n / 16] |= BIT(n % 16);
        gpi_update(s);
    }
}

static uint64_t bank_value(uint16_t v, hwaddr off, unsigned size)
{
    return off & 1 ? v >> 8 : size == 1 ? v & 0xFF : v;
}

static uint16_t bank_merge(uint16_t old, hwaddr off, uint64_t val,
                           unsigned size)
{
    if (size != 1) {
        return val;
    }
    return off & 1 ? (old & 0xFF) | (val & 0xFF) << 8 :
                     (old & 0xFF00) | (val & 0xFF);
}

static uint64_t pad_read(void *opaque, hwaddr off, unsigned size)
{
    SstarGpioState *s = opaque;
    int r = off >> 2;
    uint16_t v = s->pad[r];

    if (off & 2) {
        return 0;
    }
    if (r < PADS) {
        v = (v & ~PAD_IN) | (pad_level(s, r) ? PAD_IN : 0);
    }
    return bank_value(v, off, size);
}

static void pad_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    SstarGpioState *s = opaque;
    int r = off >> 2;

    if (off & 2) {
        return;
    }
    s->pad[r] = bank_merge(s->pad[r], off, val, size);
    if (r < PADS) {
        gpi_edge(s, r, pad_level(s, r));
    }
}

static uint64_t gpi_read(void *opaque, hwaddr off, unsigned size)
{
    SstarGpioState *s = opaque;
    int r = off >> 2;
    uint16_t v = s->gpi[r];

    if (off & 2) {
        return 0;
    }
    if (r >= GPI_STATUS && r < GPI_STATUS + GPI_REGS) {
        v = gpi_status(s, r - GPI_STATUS);
    }
    return bank_value(v, off, size);
}

static void gpi_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    SstarGpioState *s = opaque;
    int r = off >> 2;
    uint16_t v;

    if (off & 2) {
        return;
    }
    v = bank_merge(s->gpi[r], off, val, size);
    if (r >= GPI_CLEAR && r < GPI_CLEAR + GPI_REGS) {
        s->pending[r - GPI_CLEAR] &= ~v;
        /* the kernel takes the line as an edge: show it what is left */
        qemu_set_irq(s->irq, 0);
    } else if (r < GPI_STATUS || r >= GPI_STATUS + GPI_REGS) {
        s->gpi[r] = v;
    }
    gpi_update(s);
}

static const MemoryRegionOps pad_ops = {
    .read = pad_read,
    .write = pad_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 1,
    .impl.max_access_size = 2,
};

static const MemoryRegionOps gpi_ops = {
    .read = gpi_read,
    .write = gpi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 1,
    .impl.max_access_size = 2,
};

static void sar_pad(void *opaque, int ch, int level)
{
    gpi_edge(opaque, GPI_NUM - 1 - ch, level);
}

static void gpio_get_input(Object *obj, Visitor *v, const char *name,
                           void *opaque, Error **errp)
{
    visit_type_bool(v, name, opaque, errp);
}

static void gpio_set_input(Object *obj, Visitor *v, const char *name,
                           void *opaque, Error **errp)
{
    SstarGpioState *s = SSTAR_GPIO(obj);
    bool *input = opaque;
    int n = input - s->input;

    if (visit_type_bool(v, name, input, errp) && DEVICE(obj)->realized) {
        gpi_edge(s, n, pad_level(s, n));
    }
}

static void sstar_gpio_reset(DeviceState *dev)
{
    SstarGpioState *s = SSTAR_GPIO(dev);
    int i;

    memset(s->pad, 0, sizeof(s->pad));
    memset(s->gpi, 0, sizeof(s->gpi));
    memset(s->pending, 0, sizeof(s->pending));
    for (i = 0; i < GPI_REGS; i++) {
        s->gpi[GPI_MASK + i] = 0xFFFF;
    }
    for (i = 0; i < PADS; i++) {
        s->pad[i] = PAD_OEN;
        s->level[i] = pad_level(s, i);
    }
    pad_direct(s);
    gpi_update(s);
}

static void sstar_gpio_init(Object *obj)
{
    SstarGpioState *s = SSTAR_GPIO(obj);
    int i;

    memory_region_init_io(&s->pad_mr, obj, &pad_ops, s, "sstar-gpio.pad",
                          BANK_REGS * 4);
    memory_region_init_io(&s->gpi_mr, obj, &gpi_ops, s, "sstar-gpio.gpi",
                          BANK_REGS * 4);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->pad_mr);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->gpi_mr);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    qdev_init_gpio_out_named(DEVICE(obj), s->direct, "direct", DIRECT_NUM);
    qdev_init_gpio_in_named(DEVICE(obj), sar_pad, "sar-pad", SAR_PADS);
    for (i = 0; i < SAR_PADS; i++) {
        s->level[PADS + i] = true;
    }
    for (i = 0; i < PADS; i++) {
        s->input[i] = true;
    }
    for (i = 0; i < GPIOS; i++) {
        g_autofree char *name = g_strdup_printf("gpio%d", i);
        int n = i < 24 ? i : i < 42 ? i + 1 : i + 7;

        object_property_add(obj, name, "bool", gpio_get_input,
                            gpio_set_input, NULL, &s->input[n]);
    }
}

static const VMStateDescription vmstate_sstar_gpio = {
    .name = TYPE_SSTAR_GPIO,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_ARRAY(pad, SstarGpioState, BANK_REGS),
        VMSTATE_UINT16_ARRAY(gpi, SstarGpioState, BANK_REGS),
        VMSTATE_UINT16_ARRAY(pending, SstarGpioState, GPI_REGS),
        VMSTATE_BOOL_ARRAY(input, SstarGpioState, PADS),
        VMSTATE_BOOL_ARRAY(level, SstarGpioState, GPI_NUM),
        VMSTATE_END_OF_LIST()
    }
};

static void sstar_gpio_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    device_class_set_legacy_reset(dc, sstar_gpio_reset);
    dc->vmsd = &vmstate_sstar_gpio;
    dc->desc = "SigmaStar Ifado GPIO pads and interrupts";
}

static const TypeInfo sstar_gpio_info = {
    .name = TYPE_SSTAR_GPIO,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SstarGpioState),
    .instance_init = sstar_gpio_init,
    .class_init = sstar_gpio_class_init,
};

static void sstar_gpio_register_types(void)
{
    type_register_static(&sstar_gpio_info);
}
type_init(sstar_gpio_register_types)
