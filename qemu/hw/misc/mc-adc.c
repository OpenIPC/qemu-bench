/*
 * Molchip FY10P ADC (0x28400000), shared by the kernel's "molchip,saradc"
 * and "molchip-lradc-keys" drivers.  Registers read off those two.
 *
 * 0x00 enable, 0x04 start, 0x10 the channels a start converts, 0x14 the
 * channels watched for keys, 0x18 channels on, 0x2C the level a watched
 * channel is pressed below, 0x40 interrupt enable, 0x44 status (write 0 to
 * clear), 0x50..0x5C the results, two channels a word.  In 0x40 and 0x44,
 * bit n is channel n converted, 8 + n pressed, 16 + n released.
 *
 * The inputs are the properties "ch0" to "ch7", 0 to 4095; they start at
 * 4095, a key pad at rest.  0x1C, 0x20 and 0x24 (the key driver's
 * debouncing, by the look of them) are storage.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "hw/irq.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_MC_ADC "mc-adc"
OBJECT_DECLARE_SIMPLE_TYPE(McAdcState, MC_ADC)

#define ADC_SIZE            0x400
#define ADC_CHANNELS        8
#define ADC_MAX             0xFFF

#define R_ENABLE            0x00
#define R_START             0x04
#define R_ONCE              0x10
#define R_WATCH             0x14
#define R_CHANNELS          0x18
#define R_LEVEL             0x2C
#define R_INTEN             0x40
#define R_STATUS            0x44
#define R_DATA              0x50
#define R_DATA_END          0x60

#define ST_PRESSED(n)       (1u << (8 + (n)))
#define ST_RELEASED(n)      (1u << (16 + (n)))

struct McAdcState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    uint32_t in[ADC_CHANNELS];
    uint32_t data[ADC_CHANNELS];
    uint32_t pressed;
    uint32_t regs[ADC_SIZE / 4];
};

static void mc_adc_update(McAdcState *s)
{
    qemu_set_irq(s->irq, !!(s->regs[R_STATUS / 4] & s->regs[R_INTEN / 4]));
}

/* the watched channels' levels against the threshold */
static void mc_adc_watch(McAdcState *s)
{
    uint32_t on = s->regs[R_WATCH / 4] & s->regs[R_CHANNELS / 4];

    for (int n = 0; n < ADC_CHANNELS; n++) {
        bool now = s->in[n] < s->regs[R_LEVEL / 4];

        if (!(s->regs[R_ENABLE / 4] & 1) || !(on >> n & 1)) {
            continue;
        }
        s->data[n] = s->in[n];
        if (now != (s->pressed >> n & 1)) {
            s->pressed = deposit32(s->pressed, n, 1, now);
            s->regs[R_STATUS / 4] |= now ? ST_PRESSED(n) : ST_RELEASED(n);
        }
    }
    mc_adc_update(s);
}

static void mc_adc_get(Object *obj, Visitor *v, const char *name,
                       void *opaque, Error **errp)
{
    visit_type_uint32(v, name, opaque, errp);
}

static void mc_adc_set(Object *obj, Visitor *v, const char *name,
                       void *opaque, Error **errp)
{
    uint32_t val;

    if (!visit_type_uint32(v, name, &val, errp)) {
        return;
    }
    if (val > ADC_MAX) {
        error_setg(errp, "%s: 0 to %d", name, ADC_MAX);
        return;
    }
    *(uint32_t *)opaque = val;
    mc_adc_watch(MC_ADC(obj));
}

static uint64_t mc_adc_read(void *opaque, hwaddr off, unsigned size)
{
    McAdcState *s = opaque;

    if (off >= R_DATA && off < R_DATA_END) {
        unsigned n = (off - R_DATA) / 4 * 2;

        return s->data[n] | s->data[n + 1] << 16;
    }
    return s->regs[off / 4];
}

static void mc_adc_write(void *opaque, hwaddr off, uint64_t val,
                         unsigned size)
{
    McAdcState *s = opaque;

    if (off == R_STATUS) {
        s->regs[off / 4] &= val;
        mc_adc_update(s);
        return;
    }
    s->regs[off / 4] = val;
    if (off == R_START && (val & 1)) {
        for (int n = 0; n < ADC_CHANNELS; n++) {
            if (s->regs[R_ONCE / 4] >> n & 1) {
                s->data[n] = s->in[n];
                s->regs[R_STATUS / 4] |= 1u << n;
            }
        }
        s->regs[R_START / 4] = 0;
    }
    mc_adc_watch(s);
}

static const MemoryRegionOps mc_adc_ops = {
    .read = mc_adc_read,
    .write = mc_adc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void mc_adc_reset(DeviceState *dev)
{
    McAdcState *s = MC_ADC(dev);

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->data, 0, sizeof(s->data));
    s->pressed = 0;
    mc_adc_update(s);
}

static void mc_adc_init(Object *obj)
{
    McAdcState *s = MC_ADC(obj);

    memory_region_init_io(&s->iomem, obj, &mc_adc_ops, s, TYPE_MC_ADC,
                          ADC_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    for (int n = 0; n < ADC_CHANNELS; n++) {
        g_autofree char *name = g_strdup_printf("ch%d", n);

        s->in[n] = ADC_MAX;
        object_property_add(obj, name, "uint32", mc_adc_get, mc_adc_set, NULL,
                            &s->in[n]);
    }
}

static const VMStateDescription vmstate_mc_adc = {
    .name = TYPE_MC_ADC,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(in, McAdcState, ADC_CHANNELS),
        VMSTATE_UINT32_ARRAY(data, McAdcState, ADC_CHANNELS),
        VMSTATE_UINT32(pressed, McAdcState),
        VMSTATE_UINT32_ARRAY(regs, McAdcState, ADC_SIZE / 4),
        VMSTATE_END_OF_LIST()
    }
};

static void mc_adc_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->vmsd = &vmstate_mc_adc;
    device_class_set_legacy_reset(dc, mc_adc_reset);
}

static const TypeInfo mc_adc_info = {
    .name           = TYPE_MC_ADC,
    .parent         = TYPE_SYS_BUS_DEVICE,
    .instance_size  = sizeof(McAdcState),
    .instance_init  = mc_adc_init,
    .class_init     = mc_adc_class_init,
};

static void mc_adc_register_types(void)
{
    type_register_static(&mc_adc_info);
}

type_init(mc_adc_register_types)
