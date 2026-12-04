/*
 * RSM4337 I2C real-time clock, the external RTC Xiongmai's NA51103 /
 * NA51068 boards may fit (XmRtc.ko, OpenIPC/opennovatek drivers/na51103
 * docs/board-peripherals.md).  The part is a Maxim DS1337 compatible at
 * 7-bit address 0x68; this follows the DS1337 data sheet (19-4652):
 *
 *   0x00..0x06  seconds, minutes, hours (bit 6: 12-hour mode, bit 5 PM or
 *               the second 10-hour digit), day of week (1..7, user
 *               defined, advances at midnight), date, month (bit 7:
 *               century, toggled when the year passes 99), year; BCD
 *   0x07..0x0A  alarm 1: seconds, minutes, hours, day / date; bit 7 of
 *               each a mask bit (A1M1..4), bit 6 of 0x0A DY/DT
 *   0x0B..0x0D  alarm 2: minutes, hours, day / date (A2M2..4, DY/DT);
 *               it matches at second 00
 *   0x0E        control: EOSC (7, 1 stops the oscillator), RS2 / RS1
 *               (4, 3), INTCN (2), A2IE (1), A1IE (0); power-on 0x18
 *   0x0F        status: OSF (7, the oscillator stopped since it was last
 *               cleared), A2F (1), A1F (0); write 0 to clear, 1 leaves a
 *               bit as it is
 *
 * The register pointer wraps from 0x0F to 0x00.  Reads of the time come
 * from a buffer latched at every START and STOP and when the pointer
 * wraps; a write sets the clock at once (writing the seconds restarts the
 * second), so the bytes of one transfer build on each other.  While EOSC
 * is set the time stands still and OSF is set.
 *
 * An alarm sets its flag on the once-a-second update when the time
 * matches the unmasked fields; with its enable bit the flag drives an
 * interrupt pin: GPIO output 0 is INTA (alarm 1; alarm 2 too while INTCN
 * is 0), output 1 SQW/INTB (alarm 2 while INTCN is 1); high means
 * asserted (the pin pulled low).  The square wave is not modelled.
 *
 * "battery" (default on): the clock kept time while QEMU was off -- the
 * host's (or -rtc base=) time, OSF clear.  Off: the first power-up, OSF
 * set and the time 2000-01-01 00:00:00, day 1.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bcd.h"
#include "qemu/cutils.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/i2c/i2c.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include "system/rtc.h"
#include "system/system.h"

#define TYPE_RSM4337 "rsm4337"
OBJECT_DECLARE_SIMPLE_TYPE(Rsm4337State, RSM4337)

#define RSM_NREGS       16
#define RSM_CONTROL     0x0E
#define RSM_STATUS      0x0F
#define RSM_EOSC        0x80
#define RSM_INTCN       0x04
#define RSM_A2IE        0x02
#define RSM_A1IE        0x01
#define RSM_OSF         0x80
#define RSM_A2F         0x02
#define RSM_A1F         0x01
#define RSM_HOUR12      0x40
#define RSM_PM          0x20

struct Rsm4337State {
    I2CSlave parent_obj;

    QEMUTimer *timer;           /* the once-a-second update */
    qemu_irq irq[2];            /* INTA, SQW/INTB */
    uint8_t regs[RSM_NREGS];    /* 0x07..0x0F; 0x00..0x06 is buf */
    uint8_t buf[7];             /* the time as last latched */
    int64_t offset;             /* chip time - RTC time, seconds */
    int64_t frozen;             /* the time while stopped (EOSC) */
    int64_t last_tick;          /* the last second checked for alarms */
    uint8_t wday_offset;        /* day register - tm_wday - 1, mod 7 */
    bool hour12;                /* the hours register in 12-hour mode */
    uint8_t ptr;
    bool addr_phase;
    bool battery;
};

/*
 * The RTC's time (-rtc base / clock), seconds.  Not qemu_timedate_diff():
 * that is relative to the host clock, also with -rtc clock=vm.
 */
static int64_t rsm_rtc_time(void)
{
    struct tm tm;

    qemu_get_timedate(&tm, 0);
    return mktimegm(&tm);
}

/* the chip's time, seconds since the epoch */
static int64_t rsm_now(Rsm4337State *s)
{
    if (s->regs[RSM_CONTROL] & RSM_EOSC) {
        return s->frozen;
    }
    return rsm_rtc_time() + s->offset;
}

static void rsm_gmtime(int64_t t, struct tm *tm)
{
    time_t tt = t;

    gmtime_r(&tt, tm);
}

static void rsm_set(Rsm4337State *s, int64_t t)
{
    if (s->regs[RSM_CONTROL] & RSM_EOSC) {
        s->frozen = t;
        return;
    }
    s->offset = t - rsm_rtc_time();
}

static uint8_t rsm_hour_reg(int hour, bool h12)
{
    if (!h12) {
        return to_bcd(hour);
    }
    return RSM_HOUR12 | (hour >= 12 ? RSM_PM : 0) |
           to_bcd(hour % 12 ? hour % 12 : 12);
}

/* an hours register (time or alarm), 0..23 */
static int rsm_hour(uint8_t v)
{
    if (v & RSM_HOUR12) {
        return from_bcd(v & 0x1F) % 12 + (v & RSM_PM ? 12 : 0);
    }
    return from_bcd(v & 0x3F);
}

/* the time registers from a time */
static void rsm_fields(Rsm4337State *s, int64_t t, uint8_t *b)
{
    struct tm tm;
    int y;

    rsm_gmtime(t, &tm);
    y = tm.tm_year - 100;               /* 2000: year 00, century 0 */
    if (y < 0) {
        y = 0;
    }
    b[0] = to_bcd(tm.tm_sec);
    b[1] = to_bcd(tm.tm_min);
    b[2] = rsm_hour_reg(tm.tm_hour, s->hour12);
    b[3] = (tm.tm_wday + s->wday_offset) % 7 + 1;
    b[4] = to_bcd(tm.tm_mday);
    b[5] = to_bcd(tm.tm_mon + 1) | ((y / 100) & 1 ? 0x80 : 0);
    b[6] = to_bcd(y % 100);
}

static void rsm_latch(Rsm4337State *s)
{
    rsm_fields(s, rsm_now(s), s->buf);
}

/* set the clock from buf (the day of week kept apart) */
static void rsm_apply(Rsm4337State *s)
{
    struct tm tm = {
        .tm_sec = from_bcd(s->buf[0] & 0x7F),
        .tm_min = from_bcd(s->buf[1] & 0x7F),
        .tm_hour = rsm_hour(s->buf[2]),
        .tm_mday = from_bcd(s->buf[4] & 0x3F),
        .tm_mon = from_bcd(s->buf[5] & 0x1F) - 1,
        .tm_year = 100 + from_bcd(s->buf[6]) + (s->buf[5] & 0x80 ? 100 : 0),
    };
    int64_t t = mktimegm(&tm);
    struct tm now;

    rsm_set(s, t);
    s->last_tick = t;
    /* the day register is the chip's own: it does not follow the date */
    rsm_gmtime(t, &now);
    s->wday_offset = (s->buf[3] + 6 - now.tm_wday) % 7;
}

static void rsm_update_irq(Rsm4337State *s)
{
    uint8_t c = s->regs[RSM_CONTROL], f = s->regs[RSM_STATUS];
    bool a1 = (c & RSM_A1IE) && (f & RSM_A1F);
    bool a2 = (c & RSM_A2IE) && (f & RSM_A2F);

    qemu_set_irq(s->irq[0], a1 || (a2 && !(c & RSM_INTCN)));
    qemu_set_irq(s->irq[1], a2 && (c & RSM_INTCN));
}

/* does the alarm at regs[first] match time b (alarm 2: no seconds) */
static bool rsm_alarm_match(Rsm4337State *s, int first, bool secs,
                            const uint8_t *b)
{
    const uint8_t *a = &s->regs[first];
    uint8_t dd;

    if (secs) {
        if (!(a[0] & 0x80) && from_bcd(a[0] & 0x7F) != from_bcd(b[0])) {
            return false;
        }
        a++;
    } else if (b[0] != 0) {
        return false;                   /* alarm 2: at second 00 */
    }
    if (!(a[0] & 0x80) && from_bcd(a[0] & 0x7F) != from_bcd(b[1])) {
        return false;
    }
    if (!(a[1] & 0x80) && rsm_hour(a[1]) != rsm_hour(b[2])) {
        return false;
    }
    dd = a[2];
    if (!(dd & 0x80)) {
        if (dd & 0x40) {
            return (dd & 0x0F) == b[3];
        }
        return from_bcd(dd & 0x3F) == from_bcd(b[4]);
    }
    return true;
}

static void rsm_tick(void *opaque)
{
    Rsm4337State *s = opaque;
    int64_t now = rsm_now(s), t;
    uint8_t b[7];

    if (!(s->regs[RSM_CONTROL] & RSM_EOSC)) {
        /* each second since the last update (a late timer: two at most) */
        for (t = MAX(s->last_tick + 1, now - 1); t <= now; t++) {
            rsm_fields(s, t, b);
            if (rsm_alarm_match(s, 0x07, true, b)) {
                s->regs[RSM_STATUS] |= RSM_A1F;
            }
            if (rsm_alarm_match(s, 0x0B, false, b)) {
                s->regs[RSM_STATUS] |= RSM_A2F;
            }
        }
        s->last_tick = now;
        rsm_update_irq(s);
    }
    timer_mod(s->timer, qemu_clock_get_ms(rtc_clock) + 1000);
}

static void rsm_write(Rsm4337State *s, uint8_t reg, uint8_t v)
{
    uint8_t old;

    reg &= RSM_NREGS - 1;
    switch (reg) {
    case 0x00 ... 0x06:
        if (reg == 3) {
            int64_t t = rsm_now(s);
            struct tm tm;

            rsm_gmtime(t, &tm);
            s->wday_offset = ((v & 7) + 6 - tm.tm_wday) % 7;
            s->buf[3] = v & 7;
            break;
        }
        if (reg == 2) {
            s->hour12 = v & RSM_HOUR12;
        }
        s->buf[reg] = v;
        rsm_apply(s);
        break;
    case RSM_CONTROL:
        old = s->regs[reg];
        s->regs[reg] = v & 0x9F;
        if ((v & RSM_EOSC) && !(old & RSM_EOSC)) {
            s->frozen = rsm_rtc_time() + s->offset;
            s->regs[RSM_STATUS] |= RSM_OSF;     /* the oscillator stopped */
        } else if (!(v & RSM_EOSC) && (old & RSM_EOSC)) {
            rsm_set(s, s->frozen);
            s->last_tick = s->frozen;
        }
        rsm_update_irq(s);
        break;
    case RSM_STATUS:
        s->regs[reg] &= v | ~(RSM_OSF | RSM_A2F | RSM_A1F);
        rsm_update_irq(s);
        break;
    default:
        s->regs[reg] = v;
        break;
    }
}

static uint8_t rsm_read(Rsm4337State *s, uint8_t reg)
{
    reg &= RSM_NREGS - 1;
    return reg < 7 ? s->buf[reg] : s->regs[reg];
}

static void rsm_next(Rsm4337State *s)
{
    s->ptr = (s->ptr + 1) % RSM_NREGS;
    if (!s->ptr) {
        rsm_latch(s);
    }
}

static int rsm4337_event(I2CSlave *i2c, enum i2c_event event)
{
    Rsm4337State *s = RSM4337(i2c);

    switch (event) {
    case I2C_START_SEND:
        s->addr_phase = true;
        /* fall through */
    case I2C_START_RECV:
    case I2C_FINISH:
        rsm_latch(s);
        break;
    default:
        break;
    }
    return 0;
}

static uint8_t rsm4337_recv(I2CSlave *i2c)
{
    Rsm4337State *s = RSM4337(i2c);
    uint8_t v = rsm_read(s, s->ptr);

    rsm_next(s);
    return v;
}

static int rsm4337_send(I2CSlave *i2c, uint8_t data)
{
    Rsm4337State *s = RSM4337(i2c);

    if (s->addr_phase) {
        s->ptr = data % RSM_NREGS;
        s->addr_phase = false;
        return 0;
    }
    rsm_write(s, s->ptr, data);
    rsm_next(s);
    return 0;
}

static void rsm4337_reset(DeviceState *dev)
{
    Rsm4337State *s = RSM4337(dev);

    /* the clock has its own supply: only the bus side resets */
    s->ptr = 0;
    s->addr_phase = false;
}

static void rsm4337_realize(DeviceState *dev, Error **errp)
{
    Rsm4337State *s = RSM4337(dev);
    struct tm tm = { .tm_mday = 1, .tm_year = 100 };
    int64_t now;

    s->timer = timer_new_ms(rtc_clock, rsm_tick, s);
    memset(s->regs, 0, sizeof(s->regs));
    s->regs[RSM_CONTROL] = 0x18;        /* RS2 RS1: 32 kHz, INTCN 0 */
    if (s->battery) {
        s->offset = 0;
    } else {
        s->regs[RSM_STATUS] = RSM_OSF;  /* the first power-up */
        s->offset = mktimegm(&tm) - rsm_rtc_time();
        s->wday_offset = 1;             /* 2000-01-01 (Saturday): day 1 */
    }
    now = rsm_now(s);
    s->last_tick = now;
    rsm_latch(s);
    timer_mod(s->timer, qemu_clock_get_ms(rtc_clock) + 1000);
}

static void rsm4337_init(Object *obj)
{
    Rsm4337State *s = RSM4337(obj);

    qdev_init_gpio_out(DEVICE(obj), s->irq, 2);
}

static void rsm4337_unrealize(DeviceState *dev)
{
    timer_free(RSM4337(dev)->timer);
}

static const Property rsm4337_properties[] = {
    DEFINE_PROP_BOOL("battery", Rsm4337State, battery, true),
};

static const VMStateDescription rsm4337_vmstate = {
    .name = TYPE_RSM4337,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, Rsm4337State),
        VMSTATE_TIMER_PTR(timer, Rsm4337State),
        VMSTATE_UINT8_ARRAY(regs, Rsm4337State, RSM_NREGS),
        VMSTATE_UINT8_ARRAY(buf, Rsm4337State, 7),
        VMSTATE_INT64(offset, Rsm4337State),
        VMSTATE_INT64(frozen, Rsm4337State),
        VMSTATE_INT64(last_tick, Rsm4337State),
        VMSTATE_UINT8(wday_offset, Rsm4337State),
        VMSTATE_BOOL(hour12, Rsm4337State),
        VMSTATE_UINT8(ptr, Rsm4337State),
        VMSTATE_BOOL(addr_phase, Rsm4337State),
        VMSTATE_END_OF_LIST()
    }
};

static void rsm4337_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(oc);

    k->event = rsm4337_event;
    k->recv = rsm4337_recv;
    k->send = rsm4337_send;
    dc->realize = rsm4337_realize;
    dc->unrealize = rsm4337_unrealize;
    device_class_set_legacy_reset(dc, rsm4337_reset);
    device_class_set_props(dc, rsm4337_properties);
    dc->vmsd = &rsm4337_vmstate;
    dc->desc = "RSM4337 (DS1337 compatible) I2C RTC";
}

static const TypeInfo rsm4337_info = {
    .name = TYPE_RSM4337,
    .parent = TYPE_I2C_SLAVE,
    .instance_size = sizeof(Rsm4337State),
    .instance_init = rsm4337_init,
    .class_init = rsm4337_class_init,
};

static void rsm4337_register(void)
{
    type_register_static(&rsm4337_info);
}

type_init(rsm4337_register)
