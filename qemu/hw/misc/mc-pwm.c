/*
 * Molchip PWM (drivers/pwm/pwm-molchip.c): 4 channels on FY01, 8 on FY10P
 *
 * 0x00 bit n takes channel n's settings, 0x04 bit 8 + n stops it at once,
 * 0x08 bit n enables its output.  Channel n at 0x100 * (n + 1): 0x00
 * control, 0x04 period, 0x08 duty, 0x0C phase (in clocks), 0x28 status
 * (bit 0 phase and 1 duty longer than the period, 4 running).
 *
 * Nothing hangs on the pins.  What a channel puts out can be read back:
 * "period[n]" and "duty[n]", 0 while it is off.  Pulse counts (0x14) and
 * their interrupts, which no driver uses, are not modelled.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_MC_PWM "mc-pwm"
OBJECT_DECLARE_SIMPLE_TYPE(McPwmState, MC_PWM)

#define PWM_SIZE            0x1000
#define PWM_MAX             8

#define R_UPDATE            0x00
#define R_STOP              0x04
#define R_OUTPUT            0x08
#define R_CHAN              0x100
#define CH_PERIOD           0x04
#define CH_DUTY             0x08
#define CH_PHASE            0x0C
#define CH_STATUS           0x28

struct McPwmState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    uint32_t channels;
    uint32_t regs[(PWM_MAX + 1) * R_CHAN / 4];
    uint32_t period[PWM_MAX], duty[PWM_MAX], phase[PWM_MAX];
};

static bool mc_pwm_on(McPwmState *s, int n)
{
    return s->regs[R_OUTPUT / 4] >> n & 1 && s->period[n];
}

static void mc_pwm_get(Object *obj, Visitor *v, const char *name,
                       void *opaque, Error **errp)
{
    McPwmState *s = MC_PWM(obj);
    uint32_t *what = opaque;
    int n = (what - s->period) % PWM_MAX;
    uint32_t val = mc_pwm_on(s, n) ? *what : 0;

    visit_type_uint32(v, name, &val, errp);
}

static uint64_t mc_pwm_read(void *opaque, hwaddr off, unsigned size)
{
    McPwmState *s = opaque;
    int n = (int)(off / R_CHAN) - 1;

    if (off >= R_CHAN * (s->channels + 1)) {
        return 0;
    }
    if (n >= 0 && off % R_CHAN == CH_STATUS) {
        return (s->phase[n] > s->period[n]) | (s->duty[n] > s->period[n]) << 1 |
               mc_pwm_on(s, n) << 4;
    }
    return s->regs[off / 4];
}

static void mc_pwm_write(void *opaque, hwaddr off, uint64_t val,
                         unsigned size)
{
    McPwmState *s = opaque;

    if (off >= R_CHAN * (s->channels + 1)) {
        return;
    }
    s->regs[off / 4] = val;
    for (int n = 0; n < s->channels; n++) {
        const uint32_t *ch = &s->regs[(n + 1) * R_CHAN / 4];

        if (off == R_UPDATE && val >> n & 1) {
            s->period[n] = ch[CH_PERIOD / 4];
            s->duty[n] = ch[CH_DUTY / 4];
            s->phase[n] = ch[CH_PHASE / 4];
        } else if (off == R_STOP && val >> (8 + n) & 1) {
            s->period[n] = 0;
        }
    }
    if (off == R_STOP) {
        s->regs[off / 4] &= 0xFF;
    }
}

static const MemoryRegionOps mc_pwm_ops = {
    .read = mc_pwm_read,
    .write = mc_pwm_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void mc_pwm_reset(DeviceState *dev)
{
    McPwmState *s = MC_PWM(dev);

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->period, 0, sizeof(s->period));
    memset(s->duty, 0, sizeof(s->duty));
    memset(s->phase, 0, sizeof(s->phase));
}

static void mc_pwm_realize(DeviceState *dev, Error **errp)
{
    if (MC_PWM(dev)->channels > PWM_MAX) {
        error_setg(errp, "mc-pwm: at most %d channels", PWM_MAX);
    }
}

static void mc_pwm_init(Object *obj)
{
    McPwmState *s = MC_PWM(obj);

    memory_region_init_io(&s->iomem, obj, &mc_pwm_ops, s, TYPE_MC_PWM,
                          PWM_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    for (int n = 0; n < PWM_MAX; n++) {
        g_autofree char *period = g_strdup_printf("period[%d]", n);
        g_autofree char *duty = g_strdup_printf("duty[%d]", n);

        object_property_add(obj, period, "uint32", mc_pwm_get, NULL, NULL,
                            &s->period[n]);
        object_property_add(obj, duty, "uint32", mc_pwm_get, NULL, NULL,
                            &s->duty[n]);
    }
}

static const Property mc_pwm_properties[] = {
    DEFINE_PROP_UINT32("channels", McPwmState, channels, 4),
};

static const VMStateDescription vmstate_mc_pwm = {
    .name = TYPE_MC_PWM,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, McPwmState, (PWM_MAX + 1) * R_CHAN / 4),
        VMSTATE_UINT32_ARRAY(period, McPwmState, PWM_MAX),
        VMSTATE_UINT32_ARRAY(duty, McPwmState, PWM_MAX),
        VMSTATE_UINT32_ARRAY(phase, McPwmState, PWM_MAX),
        VMSTATE_END_OF_LIST()
    }
};

static void mc_pwm_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->vmsd = &vmstate_mc_pwm;
    dc->realize = mc_pwm_realize;
    device_class_set_legacy_reset(dc, mc_pwm_reset);
    device_class_set_props(dc, mc_pwm_properties);
}

static const TypeInfo mc_pwm_info = {
    .name           = TYPE_MC_PWM,
    .parent         = TYPE_SYS_BUS_DEVICE,
    .instance_size  = sizeof(McPwmState),
    .instance_init  = mc_pwm_init,
    .class_init     = mc_pwm_class_init,
};

static void mc_pwm_register_types(void)
{
    type_register_static(&mc_pwm_info);
}

type_init(mc_pwm_register_types)
