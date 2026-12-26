/*
 * SigmaStar Ifado ISP top: interrupts and the frame clock.
 *
 * RIU bank 0x1302 (0x1F260400), 16-bit registers on a 4-byte stride, is
 * the ISP0 top (sstar_mi.ko HalIsp*).  Seven interrupt groups of four
 * registers each from byte offset 0xA0 (HalIspGetIntStatus1..7,
 * HalIspEnableIrq, HalIspMaskClear1..7):
 *
 *   +0x0  mask (1 = masked)
 *   +0x4  force
 *   +0x8  clear: bits written as 1 clear the status
 *   +0xC  status; the driver takes status & ~mask
 *
 * There is no sensor here, so the model is the frame clock: while any
 * bit of "events0".."events6" is unmasked, a timer at "fps" raises them
 * each frame (group 0 bit 12 is the sensor frame the ISR counts,
 * HalIspSetSensorFrameCount).  The line is the OR of status & ~mask over
 * the groups.  Everything else in the bank is storage.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/irq.h"
#include "hw/misc/sstar-riu.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_SSTAR_ISP "sstar-isp"
OBJECT_DECLARE_SIMPLE_TYPE(SstarIspState, SSTAR_ISP)

#define ISP_REGS            0x80
#define INT_BASE            0x28        /* reg index of group 0's mask */
#define INT_GROUPS          7
/*
 * Three bits a VIF channel: 0 its raw frame is in memory (DrvVifWdmaDoneCb),
 * 1 the sensor's frame ended (SensorFrameDoneISR, which has the exposure and
 * frame length written to the sensor).
 */
#define G_STORED            4
/*
 * infinity6e, for an ISP that works from memory (mhal.ko
 * CameraRawFetchTrigger): the fetch engine is bank 0x130A, reg 0x10 bit 0
 * its software trigger, and two more groups at 0x50 and 0x54 with the same
 * four registers (HalIsp_ClrCmdqIrq) go to the CMDQ as its event 0x0001.
 */
#define TRIG_GROUPS         2
#define TRIG_BASE(g)        (0x50 + 4 * (g))
#define TRIG_EV             0x0001
#define TRIG_FRAME_DONE     0x0002      /* group 1 */
/*
 * [assumed] no frame in the pipe.  CameraContextSwitchIspPipeActive waits
 * for it between a channel's registers and its fetch, and starts nothing
 * that could raise it.
 */
#define TRIG_IDLE           0x8000      /* group 1 */
#define FETCH_SWTRIG        0x0001
#define FETCH_NS            (8 * SCALE_MS)  /* [assumed] a 1080p frame */
#define INT_BASE_OF(s, g)   ((s)->i6_layout ? i6_group_base[g] : \
                             INT_BASE + 4 * (g))
#define INT_MASK(g)         INT_BASE_OF(s, g)
#define INT_FORCE(g)        (INT_BASE_OF(s, g) + 1)
#define INT_CLEAR(g)        (INT_BASE_OF(s, g) + 2)
#define INT_STATUS(g)       (INT_BASE_OF(s, g) + 3)

/* infinity6's groups are not contiguous: its HalIspGetIntStatus1..5 */
static const uint8_t i6_group_base[5] = { 0x28, 0x56, 0x4A, 0x5B, 0x2D };

struct SstarIspState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    qemu_irq frame_out;         /* pulsed just before a frame's events */
    QEMUTimer *frame;
    QEMUTimer *frame_end;
    uint32_t end_events0;
    uint16_t regs[ISP_REGS];
    uint32_t frames;

    uint32_t fps;
    uint32_t events[INT_GROUPS];    /* bits raised each frame, per group */
    bool trace;
    bool gated;
    uint32_t groups;            /* infinity6e has 5, HalIspGetIntStatus1-5 */
    bool i6_layout;
    uint8_t storing;            /* VIF channels whose frames go to memory */

    MemoryRegion fetch_mmio;
    QEMUTimer *fetch;
    uint16_t fetch_trig;
    qemu_irq fetched;           /* pulsed: a frame from memory is processed */
    bool trig_line;
};

/* infinity6e, the die of five groups in one run */
static bool isp_has_fetch(SstarIspState *s)
{
    return s->groups == 5 && !s->i6_layout;
}

static int isp_group(SstarIspState *s, int reg)
{
    int g;

    for (g = 0; g < s->groups; g++) {
        if (reg >= INT_MASK(g) && reg <= INT_STATUS(g)) {
            return g;
        }
    }
    return -1;
}

static void sstar_isp_update_irq(SstarIspState *s)
{
    int g;
    bool level = false;

    for (g = 0; g < s->groups; g++) {
        level |= !!(s->regs[INT_STATUS(g)] & ~s->regs[INT_MASK(g)]);
    }
    qemu_set_irq(s->irq, level);
}

/* The line to the CMDQ; a rise is one event */
static void sstar_isp_update_trig(SstarIspState *s)
{
    bool line = false, rise;
    int g;

    if (!timer_pending(s->fetch)) {
        s->regs[TRIG_BASE(1) + 3] |= TRIG_IDLE;
    }
    for (g = 0; g < TRIG_GROUPS; g++) {
        line |= !!(s->regs[TRIG_BASE(g) + 3] & ~s->regs[TRIG_BASE(g)]);
    }
    rise = line && !s->trig_line;
    s->trig_line = line;
    if (rise) {
        sstar_cmdq_trigger(TRIG_EV);    /* runs the queue, back into here */
    }
}

static bool sstar_isp_streaming(SstarIspState *s)
{
    int g;

    if (s->storing) {
        return false;           /* its frames are the fetches */
    }

    /* infinity6e: ISP_EnableISP, reg 0x00 bits 1:0 */
    if (s->gated && !(s->regs[0] & 3)) {
        return false;
    }

    for (g = 0; g < s->groups; g++) {
        if (s->events[g] & ~s->regs[INT_MASK(g)]) {
            return true;
        }
    }
    return false;
}

static void sstar_isp_schedule(SstarIspState *s)
{
    if (sstar_isp_streaming(s) && !timer_pending(s->frame)) {
        timer_mod(s->frame, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  NANOSECONDS_PER_SECOND / MAX(s->fps, 1));
    }
}

static void sstar_isp_frame(void *opaque)
{
    SstarIspState *s = opaque;

    int g;

    if (s->storing) {
        return;
    }
    s->frames++;
    qemu_irq_pulse(s->frame_out);
    for (g = 0; g < s->groups; g++) {
        s->regs[INT_STATUS(g)] |= s->events[g];
    }
    if (s->trace) {
        qemu_log("sstar-isp: frame %u, status 0x%04x mask 0x%04x\n",
                 s->frames, s->regs[INT_STATUS(0)], s->regs[INT_MASK(0)]);
    }
    sstar_isp_update_irq(s);
    if (s->end_events0) {
        timer_mod(s->frame_end, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  NANOSECONDS_PER_SECOND / MAX(s->fps, 1) / 2);
    }
    sstar_isp_schedule(s);
}

static void sstar_isp_frame_end(void *opaque)
{
    SstarIspState *s = opaque;

    s->regs[INT_STATUS(0)] |= s->end_events0;
    sstar_isp_update_irq(s);
}

/* infinity6e, HalIspIsr: VIF channel n's raw frame is in memory */
static void sstar_isp_stored(void *opaque, int n, int level)
{
    SstarIspState *s = opaque;

    if (level) {
        s->regs[INT_STATUS(G_STORED)] |= 3u << (n * 3);
        sstar_isp_update_irq(s);
    }
}

static void sstar_isp_storing(void *opaque, int n, int level)
{
    SstarIspState *s = opaque;

    s->storing = deposit32(s->storing, n, 1, !!level);
    sstar_isp_schedule(s);
}

/* The frame a fetch started is through the ISP */
static void sstar_isp_fetch_done(void *opaque)
{
    SstarIspState *s = opaque;

    qemu_irq_pulse(s->fetched);
    s->regs[INT_STATUS(1)] |= s->events[1];
    sstar_isp_update_irq(s);
    s->regs[TRIG_BASE(1) + 3] |= TRIG_FRAME_DONE;
    sstar_isp_update_trig(s);
}

static uint64_t sstar_isp_fetch_read(void *opaque, hwaddr off, unsigned size)
{
    SstarIspState *s = opaque;

    return off ? 0 : s->fetch_trig;
}

static void sstar_isp_fetch_write(void *opaque, hwaddr off, uint64_t val,
                                  unsigned size)
{
    SstarIspState *s = opaque;

    if (off) {
        return;
    }
    s->fetch_trig = val & ~FETCH_SWTRIG;
    if (val & FETCH_SWTRIG) {
        s->frames++;
        s->regs[INT_STATUS(0)] |= s->events[0];
        sstar_isp_update_irq(s);
        timer_mod(s->fetch, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + FETCH_NS);
    }
}

static const MemoryRegionOps sstar_isp_fetch_ops = {
    .read = sstar_isp_fetch_read,
    .write = sstar_isp_fetch_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static uint64_t sstar_isp_read(void *opaque, hwaddr off, unsigned size)
{
    SstarIspState *s = opaque;
    uint16_t v;

    if ((off & 3) >= 2) {
        return 0;
    }
    v = s->regs[(off >> 2) & (ISP_REGS - 1)];
    if (off & 1) {
        return v >> 8;
    }
    return size == 1 ? (v & 0xFF) : v;
}

static void sstar_isp_write(void *opaque, hwaddr off, uint64_t val,
                            unsigned size)
{
    SstarIspState *s = opaque;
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
        qemu_log("sstar-isp: W reg 0x%02x (group %d +%d) = 0x%04x/0x%04x\n",
                 reg, g, (reg - INT_BASE) % 4, v, mask);
    }
    if (g >= 0 && reg == INT_STATUS(g)) {
        return;
    }
    s->regs[reg] = (s->regs[reg] & ~mask) | (v & mask);
    if (g >= 0) {
        if (reg == INT_CLEAR(g)) {
            s->regs[INT_STATUS(g)] &= ~(v & mask);
        } else if (reg == INT_FORCE(g)) {
            s->regs[INT_STATUS(g)] |= v & mask;
        }
        sstar_isp_update_irq(s);
    }
    if (isp_has_fetch(s) &&
        reg >= TRIG_BASE(0) && reg < TRIG_BASE(TRIG_GROUPS)) {
        int base = reg & ~3;

        if ((reg & 3) == 2) {
            s->regs[base + 3] &= ~(v & mask);
        } else if ((reg & 3) == 1) {
            s->regs[base + 3] |= v & mask;
        }
        sstar_isp_update_trig(s);
    }
    sstar_isp_schedule(s);
}

static const MemoryRegionOps sstar_isp_ops = {
    .read = sstar_isp_read,
    .write = sstar_isp_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 1,
    .impl.max_access_size = 2,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static void sstar_isp_reset(DeviceState *dev)
{
    SstarIspState *s = SSTAR_ISP(dev);
    int g;

    memset(s->regs, 0, sizeof(s->regs));
    for (g = 0; g < s->groups; g++) {
        s->regs[INT_MASK(g)] = 0xFFFF;
    }
    s->frames = 0;
    for (g = 0; isp_has_fetch(s) && g < TRIG_GROUPS; g++) {
        s->regs[TRIG_BASE(g)] = 0xFFFF;
    }
    s->storing = 0;
    s->fetch_trig = 0;
    s->trig_line = false;
    timer_del(s->fetch);
    timer_del(s->frame);
    timer_del(s->frame_end);
    qemu_set_irq(s->irq, 0);
}

static void sstar_isp_realize(DeviceState *dev, Error **errp)
{
    SstarIspState *s = SSTAR_ISP(dev);

    s->frame = timer_new_ns(QEMU_CLOCK_VIRTUAL, sstar_isp_frame, s);
    s->frame_end = timer_new_ns(QEMU_CLOCK_VIRTUAL, sstar_isp_frame_end, s);
    s->fetch = timer_new_ns(QEMU_CLOCK_VIRTUAL, sstar_isp_fetch_done, s);
}

static void sstar_isp_init(Object *obj)
{
    SstarIspState *s = SSTAR_ISP(obj);

    memory_region_init_io(&s->iomem, obj, &sstar_isp_ops, s,
                          TYPE_SSTAR_ISP, ISP_REGS * 4);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    memory_region_init_io(&s->fetch_mmio, obj, &sstar_isp_fetch_ops, s,
                          "sstar-isp-fetch", 4);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->fetch_mmio);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    qdev_init_gpio_out_named(DEVICE(obj), &s->frame_out, "frame", 1);
    qdev_init_gpio_in_named(DEVICE(obj), sstar_isp_stored, "stored", 2);
    qdev_init_gpio_in_named(DEVICE(obj), sstar_isp_storing, "storing", 2);
    qdev_init_gpio_out_named(DEVICE(obj), &s->fetched, "fetched", 1);
}

static const Property sstar_isp_props[] = {
    DEFINE_PROP_UINT32("fps", SstarIspState, fps, 25),
    DEFINE_PROP_UINT32("end-events0", SstarIspState, end_events0, 0),
    /*
     * Per frame, as HalIspIsr maps them: group 0 bit 12 (frame start,
     * event 0), group 1 bit 14 (event 1), group 4 bits 0 and 3 (events 2
     * and 3).  Group 0 bit 6 is the overflow/IP-reset path.
     */
    DEFINE_PROP_UINT32("events0", SstarIspState, events[0], 1u << 12),
    DEFINE_PROP_UINT32("events1", SstarIspState, events[1], 1u << 14),
    DEFINE_PROP_UINT32("events2", SstarIspState, events[2], 0),
    DEFINE_PROP_UINT32("events3", SstarIspState, events[3], 0),
    DEFINE_PROP_UINT32("events4", SstarIspState, events[4], 0x9),
    DEFINE_PROP_UINT32("events5", SstarIspState, events[5], 0),
    DEFINE_PROP_UINT32("events6", SstarIspState, events[6], 0),
    DEFINE_PROP_BOOL("trace", SstarIspState, trace, false),
    DEFINE_PROP_BOOL("gated", SstarIspState, gated, false),
    DEFINE_PROP_BOOL("i6-layout", SstarIspState, i6_layout, false),
    DEFINE_PROP_UINT32("groups", SstarIspState, groups, INT_GROUPS),
};

static const VMStateDescription vmstate_sstar_isp = {
    .name = TYPE_SSTAR_ISP,
    .version_id = 3,
    .minimum_version_id = 3,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_ARRAY(regs, SstarIspState, ISP_REGS),
        VMSTATE_UINT32(frames, SstarIspState),
        VMSTATE_UINT8(storing, SstarIspState),
        VMSTATE_UINT16(fetch_trig, SstarIspState),
        VMSTATE_BOOL(trig_line, SstarIspState),
        VMSTATE_TIMER_PTR(fetch, SstarIspState),
        VMSTATE_TIMER_PTR(frame, SstarIspState),
        VMSTATE_TIMER_PTR(frame_end, SstarIspState),
        VMSTATE_END_OF_LIST()
    }
};

static void sstar_isp_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = sstar_isp_realize;
    device_class_set_legacy_reset(dc, sstar_isp_reset);
    device_class_set_props(dc, sstar_isp_props);
    dc->vmsd = &vmstate_sstar_isp;
}

static const TypeInfo sstar_isp_info = {
    .name           = TYPE_SSTAR_ISP,
    .parent         = TYPE_SYS_BUS_DEVICE,
    .instance_size  = sizeof(SstarIspState),
    .instance_init  = sstar_isp_init,
    .class_init     = sstar_isp_class_init,
};

static void sstar_isp_register_types(void)
{
    type_register_static(&sstar_isp_info);
}

type_init(sstar_isp_register_types)
