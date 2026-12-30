/*
 * Molchip RTC ("mc,rtc", drivers/rtc/rtc-mc.c): a core behind a wrapper
 *
 * Wrapper: 0x00 INT_STATUS (bit 6 core interrupt, 8 wrapper busy, 16 core
 * busy), 0x04 INT_EN (bit 6 core, 22 masks it), 0x14 CMD (3:0 1 = read,
 * 2 = write; 8:4 the core register), 0x18 RD_DATA, 0x1C WR_DATA.
 *
 * Core: 0 COUNTER and 2 ALARM, days since 1970 << 17 | hour << 12 |
 * minute << 6 | second; 3 TEMP_INFO; 6 INT_STATUS and 7 INT_EN, alarm in
 * bit 4.  Commands finish at once.  The driver clears both status
 * registers by writing 0.
 *
 * The counter starts from -rtc.  A set time lasts as long as QEMU does.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/cutils.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/irq.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "system/rtc.h"
#include "system/system.h"
#include "qom/object.h"

#define TYPE_MC_RTC "mc-rtc"
OBJECT_DECLARE_SIMPLE_TYPE(McRtcState, MC_RTC)

#define MC_RTC_SIZE         0x400

#define R_INT_STATUS        0x00
#define R_INT_EN            0x04
#define R_CMD               0x14
#define R_RD_DATA           0x18
#define R_WR_DATA           0x1C
#define CORE_INT            (1u << 6)
#define CORE_INT_MASK       (1u << 22)

#define CORE_COUNTER        0
#define CORE_ALARM          2
#define CORE_TEMP_INFO      3
#define CORE_INT_STATUS     6
#define CORE_INT_EN         7
#define CORE_NREGS          32
#define ALARM_INT           (1u << 4)

/* The driver's uncalibrated sum: degrees = raw * 5 / 100 - 109. */
#define TEMP_45C            3080

struct McRtcState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *alarm;
    int64_t offset;             /* seconds the guest's clock is ahead */
    uint32_t status, en, rd, wr;
    uint32_t core[CORE_NREGS];
};

static int64_t mc_rtc_host(void)
{
    return qemu_clock_get_ms(rtc_clock) / 1000;
}

static uint32_t mc_rtc_pack(int64_t t)
{
    uint32_t sod = t % 86400;

    return (uint32_t)(t / 86400) << 17 | sod / 3600 << 12 |
           sod / 60 % 60 << 6 | sod % 60;
}

static int64_t mc_rtc_unpack(uint32_t v)
{
    return (int64_t)(v >> 17) * 86400 + extract32(v, 12, 5) * 3600 +
           extract32(v, 6, 6) * 60 + extract32(v, 0, 6);
}

static void mc_rtc_update(McRtcState *s)
{
    if (s->core[CORE_INT_STATUS] & s->core[CORE_INT_EN]) {
        s->status |= CORE_INT;
    }
    qemu_set_irq(s->irq, (s->status & s->en & CORE_INT) &&
                         !(s->en & CORE_INT_MASK));
}

static void mc_rtc_set_alarm(McRtcState *s)
{
    int64_t at = mc_rtc_unpack(s->core[CORE_ALARM]) - s->offset;

    if (s->core[CORE_ALARM] && at > mc_rtc_host()) {
        timer_mod(s->alarm, at * 1000);
    } else {
        timer_del(s->alarm);
    }
}

static void mc_rtc_alarm(void *opaque)
{
    McRtcState *s = opaque;

    s->core[CORE_INT_STATUS] |= ALARM_INT;
    mc_rtc_update(s);
}

static void mc_rtc_cmd(McRtcState *s, uint32_t cmd)
{
    unsigned r = extract32(cmd, 4, 5);

    switch (cmd & 0xF) {
    case 1:
        s->rd = r == CORE_COUNTER ? mc_rtc_pack(mc_rtc_host() + s->offset)
                                  : s->core[r];
        break;
    case 2:
        if (r == CORE_COUNTER) {
            s->offset = mc_rtc_unpack(s->wr) - mc_rtc_host();
            mc_rtc_set_alarm(s);
        } else if (r != CORE_TEMP_INFO) {
            s->core[r] = s->wr;
            if (r == CORE_ALARM) {
                mc_rtc_set_alarm(s);
            }
        }
        break;
    }
    mc_rtc_update(s);
}

static uint64_t mc_rtc_read(void *opaque, hwaddr off, unsigned size)
{
    McRtcState *s = opaque;

    switch (off) {
    case R_INT_STATUS:
        return s->status;
    case R_INT_EN:
        return s->en;
    case R_RD_DATA:
        return s->rd;
    case R_WR_DATA:
        return s->wr;
    default:
        return 0;
    }
}

static void mc_rtc_write(void *opaque, hwaddr off, uint64_t val,
                         unsigned size)
{
    McRtcState *s = opaque;

    switch (off) {
    case R_INT_STATUS:
        s->status = val & s->status;
        break;
    case R_INT_EN:
        s->en = val;
        break;
    case R_CMD:
        mc_rtc_cmd(s, val);
        return;
    case R_WR_DATA:
        s->wr = val;
        break;
    }
    mc_rtc_update(s);
}

static const MemoryRegionOps mc_rtc_ops = {
    .read = mc_rtc_read,
    .write = mc_rtc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

/* The core is on the battery: only the wrapper resets. */
static void mc_rtc_reset(DeviceState *dev)
{
    McRtcState *s = MC_RTC(dev);

    s->status = s->en = s->rd = s->wr = 0;
    s->core[CORE_INT_EN] = 0;
    mc_rtc_update(s);
}

static void mc_rtc_realize(DeviceState *dev, Error **errp)
{
    McRtcState *s = MC_RTC(dev);
    struct tm tm;

    qemu_get_timedate(&tm, 0);
    s->offset = mktimegm(&tm) - mc_rtc_host();
    s->core[CORE_TEMP_INFO] = TEMP_45C;
    s->alarm = timer_new_ms(rtc_clock, mc_rtc_alarm, s);
}

static void mc_rtc_init(Object *obj)
{
    McRtcState *s = MC_RTC(obj);

    memory_region_init_io(&s->iomem, obj, &mc_rtc_ops, s, TYPE_MC_RTC,
                          MC_RTC_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static const VMStateDescription vmstate_mc_rtc = {
    .name = TYPE_MC_RTC,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_TIMER_PTR(alarm, McRtcState),
        VMSTATE_INT64(offset, McRtcState),
        VMSTATE_UINT32(status, McRtcState),
        VMSTATE_UINT32(en, McRtcState),
        VMSTATE_UINT32(rd, McRtcState),
        VMSTATE_UINT32(wr, McRtcState),
        VMSTATE_UINT32_ARRAY(core, McRtcState, CORE_NREGS),
        VMSTATE_END_OF_LIST()
    }
};

static void mc_rtc_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = mc_rtc_realize;
    dc->vmsd = &vmstate_mc_rtc;
    device_class_set_legacy_reset(dc, mc_rtc_reset);
}

static const TypeInfo mc_rtc_info = {
    .name          = TYPE_MC_RTC,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(McRtcState),
    .instance_init = mc_rtc_init,
    .class_init    = mc_rtc_class_init,
};

static void mc_rtc_register_types(void)
{
    type_register_static(&mc_rtc_info);
}

type_init(mc_rtc_register_types)
