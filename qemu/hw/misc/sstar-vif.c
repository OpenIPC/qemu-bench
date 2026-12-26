/*
 * SigmaStar Ifado VIF: its channels' frame interrupts and frame clock.
 *
 * RIU bank 0x1308 (0x1F261000) holds VIF channels 0-3 (sstar_mi.ko
 * HAL_VIF_GetChnBaseAddr, HAL_VIF_IspVif*): four interrupt bits per
 * channel, channel n in bits [4n+3:4n], with the mask at reg 0x60
 * (+0x180), the clear at reg 0x6A (+0x1A8; bits written as 1 clear) and
 * the status at reg 0x70 (+0x1C0).  DRV_VIF_EventIspVifIsr runs one
 * event callback per bit.
 *
 * infinity6e keeps them per channel in banks 0x1304/0x1305, the odd
 * channel at +0x100: mask at reg 0x0B, clear at 0x0D, status at 0x0E
 * (mhal.ko HalVif_IrqMask, HalVif_IrqClr, HalVif_IrqFinalStatus), and
 * DrvVif_ISR takes bit 0 for the frame start.  The "i6e" property picks
 * that layout, one device a channel.  Mercury6 is back on the
 * Ifado layout, channels 0-15 in banks 0x1304-0x1307 (DrvVif_ITU_TDM_ISR).
 *
 * infinity6e, bank 0x1308: with bit 0 of a channel's reg 0x00 set the raw
 * frame goes to memory (reg 0x08/0x09 the buffer, MIU >> 4; 0x01 the pitch,
 * 0x04/0x05 the size), for an ISP that works from memory.  The driver sets
 * the next frame's buffer during this one.  At the end of a frame that began
 * with the bit set "stored" is pulsed; the ISP has the interrupt
 * (sstar-isp).  The pixels are not written: the picture is painted downstream (sstar-m6-media).
 *
 * infinity6e, a channel's reg 0x08: bit 0 masks the sensor's frames.  With
 * "mask-latch" it reads as the mask in force, which takes a written one at a
 * frame start: MHal_VIF_InputMask polls it for up to a second after writing
 * (DrvVif_CheckInputMask), and on a camera with one sensor channel 1, which
 * MHal_VIF_Init masks too, still reads 0.  That the frame start is the moment
 * is inferred.
 *
 * There is no sensor, so this is the frame clock: while any bit of
 * "events" is unmasked, a timer at "fps" raises those bits each frame
 * and pulses the "frame" output.  "sync" puts frames on a common grid of
 * virtual time, so the channel groups of synced sensors tick together.
 * "end-events" are raised at the end of each frame's active lines instead.
 * Everything else in the bank is storage.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/i2c/image-sensor.h"
#include "hw/irq.h"
#include "hw/misc/sstar-riu.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_SSTAR_VIF "sstar-vif"
OBJECT_DECLARE_SIMPLE_TYPE(SstarVifState, SSTAR_VIF)

#define ISP_REGS            0x80
#define I6E_CH_REGS         0x40        /* infinity6e: one channel */
#define R_CTL               0x00
#define CTL_ENABLE          0x8000      /* HalVif_SensorChannelEnable */
#define R_SENSOR_MASK       0x08        /* HalVif_SensorMask */
/* infinity6e's raw frame store: mhal.ko VifIsp_WdmaEnable, a channel each */
#define BANK_STORE          0x1308
#define R_STORE_CTL(ch)     ((ch) * 0x20)
#define STORE_EN            0x0001

#define INT_GROUPS          1
#define INT_MASK(g)         (s->i6e ? 0x0B : 0x60)
#define INT_CLEAR(g)        (s->i6e ? 0x0D : 0x6A)
#define INT_STATUS(g)       (s->i6e ? 0x0E : 0x70)

struct SstarVifState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    qemu_irq frame_out;
    QEMUTimer *frame;
    QEMUTimer *end;
    uint16_t regs[ISP_REGS];
    uint32_t frames;
    uint16_t mask_pending;  /* mask-latch: R_SENSOR_MASK bits not in force */

    uint32_t fps;
    uint32_t events[INT_GROUPS];    /* bits raised each frame, per group */
    uint32_t end_events;
    bool trace;
    bool i6e;
    bool sync;
    bool mask_latch;

    SstarRiuState *riu;
    Object *sensor;         /* whose frame length to keep, or fps */
    uint32_t channel;
    qemu_irq stored;
    qemu_irq store;         /* a level: frames go to memory */
    uint32_t line_hz;       /* rows a second, for a sensor without a clock */
    bool storing;           /* this frame goes to memory */
};

static int isp_group(SstarVifState *s, int reg)
{
    return reg == INT_MASK(0) || reg == INT_CLEAR(0) ||
           reg == INT_STATUS(0) ? 0 : -1;
}

static void sstar_vif_update_irq(SstarVifState *s)
{
    int g;
    bool level = false;

    for (g = 0; g < INT_GROUPS; g++) {
        level |= !!(s->regs[INT_STATUS(g)] & ~s->regs[INT_MASK(g)]);
    }
    qemu_set_irq(s->irq, level);
}

static bool sstar_vif_streaming(SstarVifState *s)
{
    int g;

    if (s->i6e && !(s->regs[R_CTL] & CTL_ENABLE)) {
        return false;
    }

    for (g = 0; g < INT_GROUPS; g++) {
        if ((s->events[g] | s->end_events) & ~s->regs[INT_MASK(g)]) {
            return true;
        }
    }
    return false;
}

static int64_t sstar_vif_period(SstarVifState *s)
{
    int64_t ns = s->sensor ? image_sensor_frame_ns(s->sensor) : 0;
    ImageSensorExposure e = { 0 };

    if (!ns && s->sensor && s->line_hz &&
        image_sensor_exposure(s->sensor, &e)) {
        ns = (int64_t)e.vts * NANOSECONDS_PER_SECOND / s->line_hz;
    }

    return ns > 0 ? ns : NANOSECONDS_PER_SECOND / MAX(s->fps, 1);
}

static void sstar_vif_schedule(SstarVifState *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int64_t period = sstar_vif_period(s);

    if (sstar_vif_streaming(s) && !timer_pending(s->frame)) {
        timer_mod(s->frame, s->sync ? (now / period + 1) * period
                                    : now + period);
    }
}

static void sstar_vif_frame(void *opaque)
{
    SstarVifState *s = opaque;

    int g;

    s->frames++;
    s->mask_pending = 0;
    s->storing = s->riu &&
        (sstar_riu_get(s->riu, BANK_STORE, R_STORE_CTL(s->channel)) & STORE_EN);
    qemu_set_irq(s->store, s->storing);
    for (g = 0; g < INT_GROUPS; g++) {
        s->regs[INT_STATUS(g)] |= s->events[g];
    }
    if (s->trace) {
        qemu_log("sstar-vif: %" PRId64 " ms frame %u, status 0x%04x "
                 "mask 0x%04x\n",
                 qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL),
                 s->frames, s->regs[INT_STATUS(0)], s->regs[INT_MASK(0)]);
    }
    sstar_vif_update_irq(s);
    qemu_irq_pulse(s->frame_out);
    if (s->end_events || s->storing) {
        int64_t period = sstar_vif_period(s);

        timer_mod(s->end, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                          period - period / 16);
    }
    sstar_vif_schedule(s);
}

static void sstar_vif_frame_end(void *opaque)
{
    SstarVifState *s = opaque;

    if (s->storing) {
        s->storing = false;
        qemu_irq_pulse(s->stored);
    }
    s->regs[INT_STATUS(0)] |= s->end_events;
    sstar_vif_update_irq(s);
}

static uint64_t sstar_vif_read(void *opaque, hwaddr off, unsigned size)
{
    SstarVifState *s = opaque;
    int reg = (off >> 2) & (ISP_REGS - 1);
    uint16_t v;

    if ((off & 3) >= 2) {
        return 0;
    }
    v = s->regs[reg];
    if (reg == R_SENSOR_MASK) {
        v ^= s->mask_pending;
    }
    if (off & 1) {
        return v >> 8;
    }
    return size == 1 ? (v & 0xFF) : v;
}

static void sstar_vif_write(void *opaque, hwaddr off, uint64_t val,
                            unsigned size)
{
    SstarVifState *s = opaque;
    int reg = (off >> 2) & (ISP_REGS - 1);
    int g = isp_group(s, reg);
    uint16_t mask, v;

    if ((off & 3) >= 2) {
        return;
    }
    if (size == 1) {
        mask = off & 1 ? 0xFF00 : 0x00FF;
        v = off & 1 ? (val & 0xFF) << 8 : val & 0xFF;
    } else {
        mask = 0xFFFF;
        v = val;
    }
    if (s->trace && g >= 0) {
        qemu_log("sstar-vif: W reg 0x%02x = 0x%04x/0x%04x\n", reg, v, mask);
    }
    if (g >= 0 && reg == INT_STATUS(g)) {
        return;
    }
    v = (s->regs[reg] & ~mask) | (v & mask);
    if (s->mask_latch && reg == R_SENSOR_MASK) {
        s->mask_pending ^= s->regs[reg] ^ v;
    }
    s->regs[reg] = v;
    if (g >= 0) {
        if (reg == INT_CLEAR(g)) {
            s->regs[INT_STATUS(g)] &= ~(v & mask);
        }
        sstar_vif_update_irq(s);
    }
    /* a disabled channel starts no more frames, not even the one due */
    if (s->i6e && !(s->regs[R_CTL] & CTL_ENABLE)) {
        timer_del(s->frame);
    }
    /* enabled with its interrupts masked: frames, but no clock here for them */
    if ((s->regs[R_CTL] & CTL_ENABLE) && !sstar_vif_streaming(s)) {
        s->mask_pending = 0;
    }
    sstar_vif_schedule(s);
}

static const MemoryRegionOps sstar_vif_ops = {
    .read = sstar_vif_read,
    .write = sstar_vif_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 1,
    .impl.max_access_size = 2,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static void sstar_vif_reset(DeviceState *dev)
{
    SstarVifState *s = SSTAR_VIF(dev);
    int g;

    memset(s->regs, 0, sizeof(s->regs));
    for (g = 0; g < INT_GROUPS; g++) {
        s->regs[INT_MASK(g)] = 0xFFFF;
    }
    s->frames = 0;
    s->mask_pending = 0;
    s->storing = false;
    timer_del(s->frame);
    timer_del(s->end);
    qemu_set_irq(s->irq, 0);
}

static void sstar_vif_realize(DeviceState *dev, Error **errp)
{
    SstarVifState *s = SSTAR_VIF(dev);

    memory_region_init_io(&s->iomem, OBJECT(dev), &sstar_vif_ops, s,
                          TYPE_SSTAR_VIF,
                          (s->i6e ? I6E_CH_REGS : ISP_REGS) * 4);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    s->frame = timer_new_ns(QEMU_CLOCK_VIRTUAL, sstar_vif_frame, s);
    s->end = timer_new_ns(QEMU_CLOCK_VIRTUAL, sstar_vif_frame_end, s);
}

static void sstar_vif_init(Object *obj)
{
    SstarVifState *s = SSTAR_VIF(obj);

    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    qdev_init_gpio_out_named(DEVICE(obj), &s->frame_out, "frame", 1);
    qdev_init_gpio_out_named(DEVICE(obj), &s->stored, "stored", 1);
    qdev_init_gpio_out_named(DEVICE(obj), &s->store, "store", 1);
    /* the machine has its sensors after its VIF */
    object_property_add_link(obj, "sensor", TYPE_IMAGE_SENSOR, &s->sensor,
                             object_property_allow_set_link,
                             OBJ_PROP_LINK_STRONG);
}

static const Property sstar_vif_props[] = {
    DEFINE_PROP_UINT32("fps", SstarVifState, fps, 25),
    /* channel 0's bits 0, 1 and 3: the ones the driver unmasks */
    DEFINE_PROP_UINT32("events", SstarVifState, events[0], 0xB),
    DEFINE_PROP_UINT32("end-events", SstarVifState, end_events, 0),
    DEFINE_PROP_BOOL("trace", SstarVifState, trace, false),
    DEFINE_PROP_BOOL("i6e", SstarVifState, i6e, false),
    DEFINE_PROP_BOOL("sync", SstarVifState, sync, false),
    DEFINE_PROP_BOOL("mask-latch", SstarVifState, mask_latch, false),
    /* infinity6e: whose store registers to follow, and the channel */
    DEFINE_PROP_LINK("riu", SstarVifState, riu, TYPE_SSTAR_RIU,
                     SstarRiuState *),
    DEFINE_PROP_UINT32("channel", SstarVifState, channel, 0),
    DEFINE_PROP_UINT32("line-hz", SstarVifState, line_hz, 0),
};

static bool sstar_vif_mask_needed(void *opaque)
{
    SstarVifState *s = opaque;

    return s->mask_pending;
}

static const VMStateDescription vmstate_sstar_vif_mask = {
    .name = TYPE_SSTAR_VIF "/sensor-mask",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = sstar_vif_mask_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16(mask_pending, SstarVifState),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_sstar_isp = {
    .name = TYPE_SSTAR_VIF,
    .version_id = 3,
    .minimum_version_id = 3,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_ARRAY(regs, SstarVifState, ISP_REGS),
        VMSTATE_UINT32(frames, SstarVifState),
        VMSTATE_BOOL(storing, SstarVifState),
        VMSTATE_TIMER_PTR(frame, SstarVifState),
        VMSTATE_TIMER_PTR(end, SstarVifState),
        VMSTATE_END_OF_LIST()
    },
    .subsections = (const VMStateDescription * const []) {
        &vmstate_sstar_vif_mask,
        NULL
    }
};

static void sstar_vif_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = sstar_vif_realize;
    device_class_set_legacy_reset(dc, sstar_vif_reset);
    device_class_set_props(dc, sstar_vif_props);
    dc->vmsd = &vmstate_sstar_isp;
}

static const TypeInfo sstar_vif_info = {
    .name           = TYPE_SSTAR_VIF,
    .parent         = TYPE_SYS_BUS_DEVICE,
    .instance_size  = sizeof(SstarVifState),
    .instance_init  = sstar_vif_init,
    .class_init     = sstar_vif_class_init,
};

static void sstar_vif_register_types(void)
{
    type_register_static(&sstar_vif_info);
}

type_init(sstar_vif_register_types)
