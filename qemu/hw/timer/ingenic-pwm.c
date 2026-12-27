/*
 * Ingenic PWM: T41's eight-channel PWM controller at 0x13460000.
 *
 * T41 drives PWM from this block instead of the TCU channels of the
 * other parts (drivers/pwm/pwm-ingenic.c of the 4.4 kernel, "ingenic,
 * t41-pwm" in t41.dtsi, core INTC source 63):
 *
 *   0x000 CCFG0  0x004 CCFG1   per-channel clock dividers, 4 bits each
 *   0x010 ENS    0x014 ENC     set / clear channel enables, write only
 *   0x018 EN     the channel enables
 *   0x020 UPDATE write 1 << n: channel n takes its new WCFG
 *   0x024 BUSYR  bit n while channel n is still taking an update
 *   0x030 LVL    the idle level of each channel
 *   0x0B0 + 4 n  WCFG n: high cycles << 16 | low cycles
 *   0x100 DES    0x104 DEC     0x108 DE    DMA-mode enables, as ENS/ENC/EN
 *   0x110.. DCR0/1, DTRIG, DFER, DFSM, DSR (0x134 DSCR clears it), DINTC,
 *           DAR/DTLR n        DMA mode, storage: the driver does not
 *           use DMA mode, and no DMA is done here
 *   0x300 OEN    output enables
 *
 * An update completes at once (BUSYR reads 0; the driver spins on it
 * only while the channel is enabled).  While a channel and its output
 * are enabled, the WCFG it last took gives the waveform; otherwise its
 * pin sits at LVL.  The read-only "chanN" properties report the pin as
 * "high/period" in cycles, or "0" / "1" for a fixed level.
 *
 * The A1 ("a1" property; pwm-ingenic-v2.c of its 4.4 kernel, INTC 31) has
 * sixteen channels, CCFG1 for the upper eight, and in place of LVL
 *
 *   0x030 INITR  bits 15:0 the level before the waveform, 31:16 the one
 *                after it
 *
 * Its driver writes WCFG and then ENS, with no UPDATE, and writes UPDATE
 * and spins on BUSYR for a channel that runs.  Assumed from that: enabling
 * takes the WCFG, and an update of a running channel is taken, and leaves
 * BUSYR, when the period it is in ends.  CCFG divides by 2^n (the driver
 * writes 2 for a quarter); the input clock is taken to be the driver's
 * 50 MHz.  With DCR0's bit set a channel waits for DMA words and its pin
 * stays at the first level.  "chanN" there is "high/period xDIV", or "z"
 * for a pin whose output is off.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_INGENIC_PWM "ingenic-pwm"
OBJECT_DECLARE_SIMPLE_TYPE(IngenicPwmState, INGENIC_PWM)

#define PWM_REGS        0x400
#define NCHAN           16      /* the A1's; T41 has the first eight */
#define CYCLE_NS        20      /* 50 MHz */

#define R_ENS           0x010
#define R_ENC           0x014
#define R_EN            0x018
#define R_UPDATE        0x020
#define R_BUSYR         0x024
#define R_LVL           0x030
#define R_WCFG          0x0B0
#define R_DCR0          0x110
#define R_DES           0x100
#define R_DEC           0x104
#define R_DE            0x108
#define R_DSR           0x130
#define R_DSCR          0x134
#define R_OEN           0x300

struct IngenicPwmState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    uint32_t regs[PWM_REGS / 4];
    uint32_t wcfg[NCHAN];           /* the WCFG each channel has taken */
    uint32_t busy;                  /* A1: updates not taken yet */
    uint32_t ran;                   /* A1: channels that ran and stopped */
    int64_t start[NCHAN];           /* A1: when each was enabled */
    QEMUTimer *timer[NCHAN];
    bool a1;
};

static uint32_t *pwm_reg(IngenicPwmState *s, hwaddr off)
{
    return &s->regs[off >> 2];
}

static uint32_t pwm_chan_mask(IngenicPwmState *s)
{
    return s->a1 ? 0xffff : 0xff;
}

static uint32_t pwm_div(IngenicPwmState *s, int n)
{
    return 1u << extract32(s->regs[n / 8], n % 8 * 4, 4);
}

static void pwm_take(IngenicPwmState *s, int n)
{
    s->wcfg[n] = *pwm_reg(s, R_WCFG + 4 * n);
    s->busy &= ~(1u << n);
}

typedef struct PwmTimerArg {
    IngenicPwmState *s;
    int n;
} PwmTimerArg;

static void pwm_period_end(void *opaque)
{
    PwmTimerArg *arg = opaque;

    pwm_take(arg->s, arg->n);
}

static void pwm_a1_enable(IngenicPwmState *s, uint32_t bits)
{
    int n;

    bits &= 0xffff & ~*pwm_reg(s, R_EN);
    *pwm_reg(s, R_EN) |= bits;
    for (n = 0; n < NCHAN; n++) {
        if (bits & (1u << n)) {
            pwm_take(s, n);
            s->start[n] = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        }
    }
}

static void pwm_a1_disable(IngenicPwmState *s, uint32_t bits)
{
    int n;

    bits &= *pwm_reg(s, R_EN);
    *pwm_reg(s, R_EN) &= ~bits;
    s->ran |= bits;
    s->busy &= ~bits;
    for (n = 0; n < NCHAN; n++) {
        if (bits & (1u << n)) {
            timer_del(s->timer[n]);
        }
    }
}

static void pwm_a1_update(IngenicPwmState *s, uint32_t bits)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int n;

    bits &= *pwm_reg(s, R_EN);
    for (n = 0; n < NCHAN; n++) {
        int64_t period = ((s->wcfg[n] >> 16) + (s->wcfg[n] & 0xffff)) *
                         (int64_t)CYCLE_NS * pwm_div(s, n);

        if (!(bits & (1u << n))) {
            continue;
        }
        if (!period) {
            pwm_take(s, n);
            continue;
        }
        s->busy |= 1u << n;
        timer_mod(s->timer[n],
                  now + period - (now - s->start[n]) % period);
    }
}

static uint64_t ingenic_pwm_read(void *opaque, hwaddr off, unsigned size)
{
    IngenicPwmState *s = opaque;

    switch (off) {
    case R_BUSYR:
        return s->busy;
    case R_ENS: case R_ENC: case R_UPDATE:
    case R_DES: case R_DEC: case R_DSCR:
        return 0;
    }
    return off < PWM_REGS ? *pwm_reg(s, off) : 0;
}

static void ingenic_pwm_write(void *opaque, hwaddr off, uint64_t val,
                              unsigned size)
{
    IngenicPwmState *s = opaque;
    int n;

    if (off >= PWM_REGS) {
        return;
    }
    switch (off) {
    case R_ENS:
        if (s->a1) {
            pwm_a1_enable(s, val);
            break;
        }
        *pwm_reg(s, R_EN) |= val & 0xff;
        break;
    case R_ENC:
        if (s->a1) {
            pwm_a1_disable(s, val);
            break;
        }
        *pwm_reg(s, R_EN) &= ~val;
        break;
    case R_DES:
        *pwm_reg(s, R_DE) |= val & pwm_chan_mask(s);
        break;
    case R_DEC:
        *pwm_reg(s, R_DE) &= ~val;
        break;
    case R_DSCR:
        *pwm_reg(s, R_DSR) &= ~val;
        break;
    case R_UPDATE:
        if (s->a1) {
            pwm_a1_update(s, val);
            break;
        }
        for (n = 0; n < 8; n++) {
            if (val & (1u << n)) {
                s->wcfg[n] = *pwm_reg(s, R_WCFG + 4 * n);
            }
        }
        break;
    case R_EN: case R_BUSYR: case R_DE: case R_DSR:
        break;                          /* read only */
    default:
        *pwm_reg(s, off) = val;
        break;
    }
}

static const MemoryRegionOps ingenic_pwm_ops = {
    .read = ingenic_pwm_read,
    .write = ingenic_pwm_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static void ingenic_pwm_get_chan(Object *obj, Visitor *v, const char *name,
                                 void *opaque, Error **errp)
{
    IngenicPwmState *s = INGENIC_PWM(obj);
    int n = (uintptr_t)opaque;
    uint32_t on = *pwm_reg(s, R_EN) & *pwm_reg(s, R_OEN);
    uint32_t high = s->wcfg[n] >> 16, low = s->wcfg[n] & 0xffff;
    g_autofree char *str = NULL;

    if (s->a1) {
        uint32_t bit = 1u << n, lvl = *pwm_reg(s, R_LVL);

        if (!(*pwm_reg(s, R_OEN) & bit)) {
            str = g_strdup("z");
        } else if (!(on & bit)) {
            str = g_strdup((s->ran & bit ? lvl >> 16 : lvl) & bit ? "1" : "0");
        } else if (*pwm_reg(s, R_DCR0) & bit) {
            str = g_strdup(lvl & bit ? "1" : "0");
        } else if (!high || !low) {
            str = g_strdup(high ? "1" : "0");
        } else {
            str = g_strdup_printf("%u/%u x%u", high, high + low,
                                  pwm_div(s, n));
        }
    } else if (!(on & (1u << n))) {
        str = g_strdup(extract32(*pwm_reg(s, R_LVL), n, 1) ? "1" : "0");
    } else if (!high || !low) {
        str = g_strdup(high ? "1" : "0");   /* a duty of 100 % or 0 % */
    } else {
        str = g_strdup_printf("%u/%u", high, high + low);
    }
    visit_type_str(v, name, &str, errp);
}

static void ingenic_pwm_reset(DeviceState *dev)
{
    IngenicPwmState *s = INGENIC_PWM(dev);
    int n;

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->wcfg, 0, sizeof(s->wcfg));
    s->busy = s->ran = 0;
    for (n = 0; n < NCHAN; n++) {
        timer_del(s->timer[n]);
    }
}

static void ingenic_pwm_realize(DeviceState *dev, Error **errp)
{
    Object *obj = OBJECT(dev);
    uintptr_t n;

    for (n = 0; n < (INGENIC_PWM(dev)->a1 ? NCHAN : 8); n++) {
        g_autofree char *name = g_strdup_printf("chan%u", (unsigned)n);

        object_property_add(obj, name, "str", ingenic_pwm_get_chan,
                            NULL, NULL, (void *)n);
    }
}

static void ingenic_pwm_init(Object *obj)
{
    IngenicPwmState *s = INGENIC_PWM(obj);
    int n;

    memory_region_init_io(&s->iomem, obj, &ingenic_pwm_ops, s,
                          TYPE_INGENIC_PWM, 0x1000);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    for (n = 0; n < NCHAN; n++) {
        PwmTimerArg *arg = g_new(PwmTimerArg, 1);

        arg->s = s;
        arg->n = n;
        s->timer[n] = timer_new_ns(QEMU_CLOCK_VIRTUAL, pwm_period_end, arg);
    }
}

static const Property ingenic_pwm_props[] = {
    DEFINE_PROP_BOOL("a1", IngenicPwmState, a1, false),
};

static const VMStateDescription vmstate_ingenic_pwm = {
    .name = TYPE_INGENIC_PWM,
    .version_id = 2,
    .minimum_version_id = 2,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, IngenicPwmState, PWM_REGS / 4),
        VMSTATE_UINT32_ARRAY(wcfg, IngenicPwmState, NCHAN),
        VMSTATE_UINT32(busy, IngenicPwmState),
        VMSTATE_UINT32(ran, IngenicPwmState),
        VMSTATE_INT64_ARRAY(start, IngenicPwmState, NCHAN),
        VMSTATE_TIMER_PTR_ARRAY(timer, IngenicPwmState, NCHAN),
        VMSTATE_END_OF_LIST()
    }
};

static void ingenic_pwm_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = ingenic_pwm_realize;
    device_class_set_legacy_reset(dc, ingenic_pwm_reset);
    device_class_set_props(dc, ingenic_pwm_props);
    dc->vmsd = &vmstate_ingenic_pwm;
}

static const TypeInfo ingenic_pwm_info = {
    .name = TYPE_INGENIC_PWM,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(IngenicPwmState),
    .instance_init = ingenic_pwm_init,
    .class_init = ingenic_pwm_class_init,
};

static void ingenic_pwm_register_types(void)
{
    type_register_static(&ingenic_pwm_info);
}

type_init(ingenic_pwm_register_types)
