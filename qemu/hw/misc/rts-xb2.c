/*
 * Realtek RTS3903 "XB2" slow peripherals: the interrupt collector
 * (0x18870000), the PWMs (0x18820000), the SAR ADC (0x18840000) and the
 * RTC (0x18850000).
 *
 * The collector latches PWM done (bits 3:0), RTC alarms (7:4) and ADC done
 * (24) in FLAG and drives one CPU interrupt.  From the vendor kernel's
 * arch/rlx/bsp/xb2.c, drivers/rtc/rtc-rts.c, drivers/pwm/pwm-rts.c and
 * drivers/hwmon/rts_saradc.c.  The PWMs only keep their registers.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/cutils.h"
#include "qemu/timer.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "system/rtc.h"
#include "system/system.h"

#define TYPE_RTS_XB2 "rts-xb2"
OBJECT_DECLARE_SIMPLE_TYPE(RtsXb2State, RTS_XB2)

#define XB2_SIZE        0x100
#define R_INT_EN        0x10
#define R_INT_FLAG      0x14
#define R_INT_GLOBAL    0x18
#define   INT_RTC_SHIFT 4

#define ADC_CFG         0x00
#define   ADC_EN        (1u << 21)
#define ADC_STABLE      0x04
#define ADC_DAT0        0x08
#define ADC_DIV_CNT     0x18

#define RTC_CNT_RST     0x04
#define RTC_CNT_SET     0x08
#define RTC_XTAL_STATE  0x14
#define RTC_C_CNT       0x18
#define RTC_C_CNT_SYNC  0x1c
#define RTC_ALARM_EN    0x40
#define RTC_ALARM0      0x44

struct RtsXb2State {
    SysBusDevice parent_obj;

    MemoryRegion iomem, pwm_mem, adc_mem, rtc_mem;
    qemu_irq irq;
    QEMUTimer *alarm;

    uint32_t regs[XB2_SIZE / 4];
    uint32_t pwm[XB2_SIZE / 4];
    uint32_t adc[XB2_SIZE / 4];
    uint32_t rtc[XB2_SIZE / 4];
    int64_t rtc_offset;         /* guest seconds - host seconds */
    uint32_t rtc_seen;          /* alarms up to this second were looked at */
    uint16_t adc_in[4];
};

static void xb2_update(RtsXb2State *s)
{
    qemu_set_irq(s->irq, (s->regs[R_INT_GLOBAL / 4] & 1) &&
                 (s->regs[R_INT_FLAG / 4] & s->regs[R_INT_EN / 4]));
}

static uint64_t xb2_read(void *opaque, hwaddr addr, unsigned size)
{
    RtsXb2State *s = opaque;

    return s->regs[addr / 4];
}

static void xb2_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    RtsXb2State *s = opaque;

    if (addr == R_INT_FLAG) {
        s->regs[addr / 4] &= ~val;
    } else {
        s->regs[addr / 4] = val;
    }
    xb2_update(s);
}

static uint64_t pwm_read(void *opaque, hwaddr addr, unsigned size)
{
    RtsXb2State *s = opaque;

    return s->pwm[addr / 4];
}

static void pwm_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    RtsXb2State *s = opaque;

    s->pwm[addr / 4] = val;
}

static uint64_t adc_read(void *opaque, hwaddr addr, unsigned size)
{
    RtsXb2State *s = opaque;

    switch (addr) {
    case ADC_STABLE:
        return !!(s->adc[ADC_CFG / 4] & ADC_EN);
    case ADC_DAT0 ... ADC_DAT0 + 0xc:
        return s->adc_in[(addr - ADC_DAT0) / 4] & 0x3ff;
    default:
        return s->adc[addr / 4];
    }
}

static void adc_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    RtsXb2State *s = opaque;

    s->adc[addr / 4] = val;
}

static int64_t rtc_host_seconds(void)
{
    return qemu_clock_get_ns(rtc_clock) / NANOSECONDS_PER_SECOND;
}

static void rtc_arm(RtsXb2State *s)
{
    uint32_t now = rtc_host_seconds() + s->rtc_offset;
    uint32_t best = UINT32_MAX;

    s->rtc_seen = now;
    for (int i = 0; i < 4; i++) {
        uint32_t left = s->rtc[RTC_ALARM0 / 4 + i] - now;

        if ((s->rtc[RTC_ALARM_EN / 4] & (1 << i)) && left &&
            left <= INT32_MAX) {
            best = MIN(best, left);
        }
    }
    if (best == UINT32_MAX) {
        timer_del(s->alarm);
    } else {
        timer_mod(s->alarm, (rtc_host_seconds() + best) *
                  NANOSECONDS_PER_SECOND);
    }
}

/*
 * Raise the alarms whose second has come since the last look.  The clock is
 * the host's by default and does not wait for QEMU, so the timer may run
 * seconds after the one it was set for.
 */
static void rtc_check(RtsXb2State *s)
{
    uint32_t now = rtc_host_seconds() + s->rtc_offset;
    uint32_t passed = now - s->rtc_seen;

    if (passed > INT32_MAX) {
        return;                 /* the host's clock was set back */
    }
    for (int i = 0; i < 4; i++) {
        uint32_t left = s->rtc[RTC_ALARM0 / 4 + i] - s->rtc_seen;

        if ((s->rtc[RTC_ALARM_EN / 4] & (1 << i)) && left &&
            left <= passed) {
            s->regs[R_INT_FLAG / 4] |= 1 << (INT_RTC_SHIFT + i);
        }
    }
    xb2_update(s);
}

static void rtc_alarm(void *opaque)
{
    RtsXb2State *s = opaque;

    rtc_check(s);
    rtc_arm(s);
}

static uint64_t rtc_read(void *opaque, hwaddr addr, unsigned size)
{
    RtsXb2State *s = opaque;

    switch (addr) {
    case RTC_C_CNT:
    case RTC_C_CNT_SYNC:
        return (uint32_t)(rtc_host_seconds() + s->rtc_offset);
    case RTC_XTAL_STATE:
        return 1;
    default:
        return s->rtc[addr / 4];
    }
}

static void rtc_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    RtsXb2State *s = opaque;

    rtc_check(s);               /* against the registers as they were */
    s->rtc[addr / 4] = val;
    switch (addr) {
    case RTC_CNT_RST:
        if (val & 1) {
            s->rtc_offset = -rtc_host_seconds();
        }
        break;
    case RTC_CNT_SET:
        /* the driver writes the time, then 0 to end the load */
        if (val) {
            s->rtc_offset = (int64_t)val - rtc_host_seconds();
        }
        break;
    }
    rtc_arm(s);
}

#define XB2_OPS(n)                                                      \
    static const MemoryRegionOps n##_ops = {                            \
        .read = n##_read,                                               \
        .write = n##_write,                                             \
        .endianness = DEVICE_LITTLE_ENDIAN,                             \
        .impl = { .min_access_size = 4, .max_access_size = 4 },         \
        .valid = { .min_access_size = 1, .max_access_size = 4 },        \
    }

XB2_OPS(xb2);
XB2_OPS(pwm);
XB2_OPS(adc);
XB2_OPS(rtc);

static void rts_xb2_reset(DeviceState *dev)
{
    RtsXb2State *s = RTS_XB2(dev);

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->pwm, 0, sizeof(s->pwm));
    memset(s->adc, 0, sizeof(s->adc));
    memset(s->rtc, 0, sizeof(s->rtc));
    /* the ADC driver divides by it; the reset value is not documented */
    s->adc[ADC_DIV_CNT / 4] = 5;
    timer_del(s->alarm);
    xb2_update(s);
}

static void rts_xb2_realize(DeviceState *dev, Error **errp)
{
    RtsXb2State *s = RTS_XB2(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);
    struct tm tm;

    memory_region_init_io(&s->iomem, OBJECT(s), &xb2_ops, s,
                          TYPE_RTS_XB2, XB2_SIZE);
    memory_region_init_io(&s->pwm_mem, OBJECT(s), &pwm_ops, s,
                          "rts-pwm", XB2_SIZE);
    memory_region_init_io(&s->adc_mem, OBJECT(s), &adc_ops, s,
                          "rts-saradc", XB2_SIZE);
    memory_region_init_io(&s->rtc_mem, OBJECT(s), &rtc_ops, s,
                          "rts-rtc", XB2_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_mmio(sbd, &s->pwm_mem);
    sysbus_init_mmio(sbd, &s->adc_mem);
    sysbus_init_mmio(sbd, &s->rtc_mem);
    sysbus_init_irq(sbd, &s->irq);

    s->alarm = timer_new_ns(rtc_clock, rtc_alarm, s);
    qemu_get_timedate(&tm, 0);
    s->rtc_offset = mktimegm(&tm) - rtc_host_seconds();
}

static const Property rts_xb2_props[] = {
    /* 10 bits over 3.3 V */
    DEFINE_PROP_UINT16("adc0", RtsXb2State, adc_in[0], 512),
    DEFINE_PROP_UINT16("adc1", RtsXb2State, adc_in[1], 512),
    DEFINE_PROP_UINT16("adc2", RtsXb2State, adc_in[2], 512),
    DEFINE_PROP_UINT16("adc3", RtsXb2State, adc_in[3], 512),
};

static void rts_xb2_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = rts_xb2_realize;
    device_class_set_legacy_reset(dc, rts_xb2_reset);
    device_class_set_props(dc, rts_xb2_props);
}

static const TypeInfo rts_xb2_info = {
    .name = TYPE_RTS_XB2,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RtsXb2State),
    .class_init = rts_xb2_class_init,
};

static void rts_xb2_register(void)
{
    type_register_static(&rts_xb2_info);
}

type_init(rts_xb2_register)
