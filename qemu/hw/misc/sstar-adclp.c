/*
 * SigmaStar Ifado SAR ADC, bank 0x0014 (0x1F002800, DTS "sstar,adclp").
 *
 * From the SDK's drivers/sstar/sar/ifado/hal_adclp.h, by register number:
 *
 *   0x00     bit 14 loads the conversion results, and clears itself here
 *            [assumed: the drivers set it before every read]
 *   0x11     pad mode: [7:0] GPIO, [15:8] output disabled
 *   0x12     the pads as GPIO: [7:0] the level driven, [15:8] the level
 *   0x14-17  interrupt mask, clear, force, status, a bit for each channel
 *   0x20-27  each channel's upper bound, 0x30-37 its lower one, 10 bits
 *   0x40-47  each channel's value
 *
 * Channels 0 to 3 are the pads SAR_GPIO0 to 3.  The inputs are the QOM
 * properties adc0 to adc7, 0 to 1023.  A pad reads full scale unless set: a
 * camera's reset button sits on SAR_GPIO0 with a pull-up, and a low there is
 * a held button.  Channel 6 (the driver's CH7, register 0x46) is the die's
 * sensor, by default at the 46 C that cpufreq's ms_get_temp works out of 381.
 *
 * A channel interrupts when it goes beyond a bound; one that stays there does
 * not repeat [assumed].  The pads' levels as GPIO go out on "sar-pad", for
 * the GPI interrupts.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "qemu/module.h"
#include "hw/irq.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"

#define TYPE_SSTAR_ADCLP "sstar-adclp"
OBJECT_DECLARE_SIMPLE_TYPE(SstarAdclpState, SSTAR_ADCLP)

#define ADC_REGS        0x80
#define ADC_CHANNELS    8
#define ADC_PADS        4
#define ADC_MAX         0x3FF
#define ADC_TEMP        381
#define ADC_TEMP_CH     6

#define R_CTRL          0x00
#define   CTRL_LOAD     BIT(14)
#define R_PAD_MODE      0x11
#define R_PAD_GPIO      0x12
#define R_INT_MASK      0x14
#define R_INT_CLEAR     0x15
#define R_INT_FORCE     0x16
#define R_INT_STATUS    0x17
#define R_UPPER         0x20
#define R_LOWER         0x30
#define R_DATA          0x40

struct SstarAdclpState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    qemu_irq pad[ADC_PADS];
    uint16_t regs[ADC_REGS];
    uint16_t input[ADC_CHANNELS];
    uint8_t beyond;
};

static uint16_t adclp_pads(SstarAdclpState *s)
{
    uint16_t v = s->regs[R_PAD_GPIO];
    uint8_t off = s->regs[R_PAD_MODE] >> 8, level = 0;
    int i;

    for (i = 0; i < ADC_CHANNELS; i++) {
        if (off & (1 << i) ? s->input[i] > ADC_MAX / 2 : v & (1 << i)) {
            level |= 1 << i;
        }
    }
    return level << 8 | (v & 0xFF);
}

static void adclp_update(SstarAdclpState *s)
{
    uint8_t beyond = 0;
    int i;

    for (i = 0; i < ADC_CHANNELS; i++) {
        if (s->input[i] > (s->regs[R_UPPER + i] & ADC_MAX) ||
            s->input[i] < (s->regs[R_LOWER + i] & ADC_MAX)) {
            beyond |= 1 << i;
        }
    }
    s->regs[R_INT_STATUS] |= (beyond & ~s->beyond) |
                             (s->regs[R_INT_FORCE] & 0xFF);
    s->beyond = beyond;
    for (i = 0; i < ADC_PADS; i++) {
        qemu_set_irq(s->pad[i], adclp_pads(s) >> (8 + i) & 1);
    }
    qemu_set_irq(s->irq, s->regs[R_INT_STATUS] & ~s->regs[R_INT_MASK] & 0xFF);
}

static uint64_t adclp_read(void *opaque, hwaddr off, unsigned size)
{
    SstarAdclpState *s = opaque;
    int r = off >> 2;
    uint16_t v = s->regs[r];

    if (off & 2) {
        return 0;
    }
    if (r == R_PAD_GPIO) {
        v = adclp_pads(s);
    } else if (r >= R_DATA && r < R_DATA + ADC_CHANNELS) {
        v = s->input[r - R_DATA];
    }
    return off & 1 ? v >> 8 : (size == 1 ? v & 0xFF : v);
}

static void adclp_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    SstarAdclpState *s = opaque;
    int r = off >> 2;
    uint16_t v = val;

    if (off & 2) {
        return;
    }
    if (size == 1) {
        v = off & 1 ? (s->regs[r] & 0xFF) | (val & 0xFF) << 8 :
                      (s->regs[r] & 0xFF00) | (val & 0xFF);
    }
    switch (r) {
    case R_CTRL:
        s->regs[r] = v & ~CTRL_LOAD;
        break;
    case R_INT_CLEAR:
        s->regs[R_INT_STATUS] &= ~v;
        break;
    case R_INT_STATUS:
    case R_DATA ... R_DATA + ADC_CHANNELS - 1:
        return;
    default:
        s->regs[r] = v;
        break;
    }
    adclp_update(s);
}

static const MemoryRegionOps adclp_ops = {
    .read = adclp_read,
    .write = adclp_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 1,
    .impl.max_access_size = 2,
};

static void adclp_get_input(Object *obj, Visitor *v, const char *name,
                            void *opaque, Error **errp)
{
    visit_type_uint16(v, name, opaque, errp);
}

static void adclp_set_input(Object *obj, Visitor *v, const char *name,
                            void *opaque, Error **errp)
{
    uint16_t value;

    if (!visit_type_uint16(v, name, &value, errp)) {
        return;
    }
    if (value > ADC_MAX) {
        error_setg(errp, "%s: %u is over 10 bits", name, value);
        return;
    }
    *(uint16_t *)opaque = value;
    if (DEVICE(obj)->realized) {
        adclp_update(SSTAR_ADCLP(obj));
    }
}

static void adclp_reset(DeviceState *dev)
{
    SstarAdclpState *s = SSTAR_ADCLP(dev);
    int i;

    memset(s->regs, 0, sizeof(s->regs));
    s->regs[R_INT_MASK] = 0xFF;
    for (i = 0; i < ADC_CHANNELS; i++) {
        s->regs[R_UPPER + i] = ADC_MAX;
    }
    s->regs[R_PAD_MODE] = 0xFF00;
    s->beyond = 0;
    adclp_update(s);
}

static void adclp_init(Object *obj)
{
    SstarAdclpState *s = SSTAR_ADCLP(obj);
    int i;

    memory_region_init_io(&s->iomem, obj, &adclp_ops, s, TYPE_SSTAR_ADCLP,
                          ADC_REGS * 4);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    qdev_init_gpio_out_named(DEVICE(obj), s->pad, "sar-pad", ADC_PADS);
    for (i = 0; i < ADC_CHANNELS; i++) {
        g_autofree char *name = g_strdup_printf("adc%d", i);

        s->input[i] = i == ADC_TEMP_CH ? ADC_TEMP : ADC_MAX;
        object_property_add(obj, name, "uint16", adclp_get_input,
                            adclp_set_input, NULL, &s->input[i]);
    }
}

static const VMStateDescription vmstate_adclp = {
    .name = TYPE_SSTAR_ADCLP,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_ARRAY(regs, SstarAdclpState, ADC_REGS),
        VMSTATE_UINT16_ARRAY(input, SstarAdclpState, ADC_CHANNELS),
        VMSTATE_UINT8(beyond, SstarAdclpState),
        VMSTATE_END_OF_LIST()
    }
};

static void adclp_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    device_class_set_legacy_reset(dc, adclp_reset);
    dc->vmsd = &vmstate_adclp;
    dc->desc = "SigmaStar Ifado SAR ADC";
}

static const TypeInfo adclp_info = {
    .name = TYPE_SSTAR_ADCLP,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SstarAdclpState),
    .instance_init = adclp_init,
    .class_init = adclp_class_init,
};

static void adclp_register_types(void)
{
    type_register_static(&adclp_info);
}
type_init(adclp_register_types)
