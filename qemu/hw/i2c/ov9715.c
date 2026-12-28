/*
 * OmniVision OV9715 image sensor (1280x800, 8-bit register addresses, chip
 * ID 0x97 0x11 at 0x0A / 0x0B, OmniVision's 0x7F 0xA2 at 0x1C / 0x1D).
 *
 * Modelled from what the Grain Media driver does with it (OpenIPC's
 * gm8135 release, fisp_ov9715.ko, which keeps its symbols):
 *
 *   exposure  0x16:0x10, rows, kept VTS - 7 or less, and dummy rows in
 *             0x2E:0x2D that stretch the frame for the rest (set_exp)
 *   gain      0x00: each of bits 7:4 doubles, 3:0 adds sixteenths; with
 *             0x96 bit 5 also a digital gain, 0x05 / 64 (get_gain; the
 *             driver writes the same to 0x01 and 0x02)
 *   HTS       0x2B:0x2A, VTS 0x3E:0x3D
 *   clock     XCLK through 0x5C, 0x5D and 0x11 (ov_pclk()); the driver's
 *             three settings, for 12, 24 and 27 MHz, all give 42 MHz
 *   window    0x59:0x57[4:2] x 0x58:0x57[1:0]
 *   control   0x12 bit 7 software reset
 *
 * The driver reads VTS back and divides by it: 0 there is "Division by
 * zero in kernel" from gm_ae_deconstruct, over and over.  It sets the
 * frame rate with HTS, and the frame is HTS x (VTS + dummy rows).
 *
 * The timing registers' reset values are not known; they read 0, and the
 * frame has no length, until the driver's table has written them.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/i2c/i2c.h"
#include "hw/i2c/image-sensor.h"
#include "hw/i2c/sensor-sync.h"
#include "hw/qdev-properties.h"
#include "migration/vmstate.h"
#include "qapi/visitor.h"
#include "qemu/module.h"
#include "qemu/timer.h"

#define TYPE_OV9715_SENSOR "ov9715-sensor"
OBJECT_DECLARE_SIMPLE_TYPE(Ov9715State, OV9715_SENSOR)

#define OV_REGS             0x100

#define OV_COM7             0x12
#define OV_COM7_RESET       0x80

/* the driver's margin: set_exp keeps the exposure VTS - 7 rows */
#define OV_EXP_MARGIN       7

struct Ov9715State {
    I2CSlave parent_obj;

    uint32_t xclk;

    uint8_t ptr;
    bool have_ptr;
    uint8_t regs[OV_REGS];      /* as written */
    uint8_t applied[OV_REGS];   /* what the frame in progress uses */
    SensorSync sync;
};

/* registers a frame takes at its start */
static const uint8_t ov_latched[] = {
    0x00, 0x01, 0x02, 0x05, 0x10, 0x16, 0x2A, 0x2B, 0x2D, 0x2E, 0x3D, 0x3E,
};

static bool ov_is_latched(uint8_t a)
{
    int i;

    for (i = 0; i < ARRAY_SIZE(ov_latched); i++) {
        if (ov_latched[i] == a) {
            return true;
        }
    }
    return false;
}

static void ov_registers_reset(Ov9715State *s)
{
    memset(s->regs, 0, sizeof(s->regs));
    s->regs[0x0A] = 0x97;
    s->regs[0x0B] = 0x11;
    s->regs[0x1C] = 0x7F;
    s->regs[0x1D] = 0xA2;
    memcpy(s->applied, s->regs, sizeof(s->applied));
}

static int ov_event(I2CSlave *i2c, enum i2c_event event)
{
    Ov9715State *s = OV9715_SENSOR(i2c);

    if (event == I2C_START_SEND) {
        s->have_ptr = false;
    }
    return 0;
}

static int ov_send(I2CSlave *i2c, uint8_t data)
{
    Ov9715State *s = OV9715_SENSOR(i2c);
    uint8_t a;

    if (!s->have_ptr) {
        s->ptr = data;
        s->have_ptr = true;
        return 0;
    }
    a = s->ptr++;
    sensor_sync_write(&s->sync, a, data);
    if (a == OV_COM7 && (data & OV_COM7_RESET)) {
        ov_registers_reset(s);
        return 0;
    }
    if (a == 0x0A || a == 0x0B || a == 0x1C || a == 0x1D) {
        return 0;       /* the IDs are read-only */
    }
    s->regs[a] = data;
    if (!s->sync.latching || !ov_is_latched(a)) {
        s->applied[a] = data;
    }
    return 0;
}

static uint8_t ov_recv(I2CSlave *i2c)
{
    Ov9715State *s = OV9715_SENSOR(i2c);

    return s->regs[s->ptr++];
}

/* the driver's own arithmetic, which it prints and derives the HTS from */
static uint32_t ov_pclk(Ov9715State *s)
{
    static const uint8_t prediv[] = { 1, 1, 2, 4 };
    const uint8_t *r = s->regs;
    uint32_t clk = s->xclk / prediv[(r[0x5C] >> 5) & 3];

    if (r[0x5D] & 0x40) {
        return clk;     /* the PLL bypassed */
    }
    clk = clk * (32 - (r[0x5C] & 0x1F)) / (((r[0x5D] >> 2) & 3) + 1);
    return clk / (((r[0x11] & 0x3F) + 1) * 2);
}

static uint32_t ov_gain(const uint8_t *a)
{
    uint32_t g = (1024 << ctpop8(a[0x00] >> 4)) * (16 + (a[0x00] & 0x0F)) / 16;

    if ((a[0x96] & 0x20) && a[0x05]) {
        g = g * a[0x05] / 64;
    }
    return g;
}

static void ov_exposure(Object *obj, ImageSensorExposure *e)
{
    Ov9715State *s = OV9715_SENSOR(obj);
    const uint8_t *a = s->applied;
    uint32_t dummy = a[0x2E] << 8 | a[0x2D];

    e->lines = (a[0x16] << 8 | a[0x10]) + dummy;
    e->gain = ov_gain(a);
    e->vts = (a[0x3E] << 8 | a[0x3D]) + dummy;
    e->width = s->regs[0x59] << 3 | ((s->regs[0x57] >> 2) & 7);
    e->height = s->regs[0x58] << 2 | (s->regs[0x57] & 3);
}

static int64_t ov_frame_ns(Object *obj)
{
    Ov9715State *s = OV9715_SENSOR(obj);
    ImageSensorExposure e = { 0 };
    uint32_t hts = s->applied[0x2B] << 8 | s->applied[0x2A];
    uint32_t pclk = ov_pclk(s);

    ov_exposure(obj, &e);
    if (!pclk || !hts || !e.vts) {
        return 0;
    }
    return muldiv64((uint64_t)hts * e.vts, NANOSECONDS_PER_SECOND, pclk);
}

static bool ov_frame_start(Object *obj)
{
    Ov9715State *s = OV9715_SENSOR(obj);
    ImageSensorExposure e = { 0 };
    bool pending = false;
    int i;

    for (i = 0; i < ARRAY_SIZE(ov_latched); i++) {
        if (s->applied[ov_latched[i]] != s->regs[ov_latched[i]]) {
            pending = true;
        }
    }
    if (sensor_sync_frame_start(&s->sync, ov_frame_ns(obj), 0, pending)) {
        for (i = 0; i < ARRAY_SIZE(ov_latched); i++) {
            s->applied[ov_latched[i]] = s->regs[ov_latched[i]];
        }
    }
    ov_exposure(obj, &e);
    s->sync.vts = e.vts;
    if (e.vts && e.lines + OV_EXP_MARGIN > e.vts) {
        sensor_sync_violation(&s->sync, "exposure %u rows beyond the frame "
                              "(VTS %u - %u)", e.lines, e.vts,
                              OV_EXP_MARGIN);
    }
    return true;
}

/* "lines" / "vts" / "gain": what the frame in progress uses (qom-get) */
static void ov_get_applied(Object *obj, Visitor *v, const char *name,
                           void *opaque, Error **errp)
{
    ImageSensorExposure e = { 0 };
    uint32_t value;

    ov_exposure(obj, &e);
    value = !strcmp(name, "lines") ? e.lines :
            !strcmp(name, "vts") ? e.vts : e.gain;
    visit_type_uint32(v, name, &value, errp);
}

static void ov_init(Object *obj)
{
    Ov9715State *s = OV9715_SENSOR(obj);

    s->sync.name = "ov9715";
    sensor_sync_add_properties(obj, &s->sync);
    object_property_add(obj, "lines", "uint32", ov_get_applied, NULL, NULL,
                        NULL);
    object_property_add(obj, "vts", "uint32", ov_get_applied, NULL, NULL,
                        NULL);
    object_property_add(obj, "gain", "uint32", ov_get_applied, NULL, NULL,
                        NULL);
}

static void ov_reset(DeviceState *dev)
{
    Ov9715State *s = OV9715_SENSOR(dev);

    ov_registers_reset(s);
    s->ptr = 0;
    s->have_ptr = false;
    sensor_sync_reset(&s->sync);
}

static const VMStateDescription vmstate_ov9715 = {
    .name = TYPE_OV9715_SENSOR,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, Ov9715State),
        VMSTATE_UINT8(ptr, Ov9715State),
        VMSTATE_BOOL(have_ptr, Ov9715State),
        VMSTATE_UINT8_ARRAY(regs, Ov9715State, OV_REGS),
        VMSTATE_UINT8_ARRAY(applied, Ov9715State, OV_REGS),
        VMSTATE_BOOL(sync.latching, Ov9715State),
        VMSTATE_BOOL(sync.hold, Ov9715State),
        VMSTATE_UINT32(sync.frame, Ov9715State),
        VMSTATE_UINT32(sync.violations, Ov9715State),
        VMSTATE_UINT32(sync.latches, Ov9715State),
        VMSTATE_UINT32(sync.late_latch, Ov9715State),
        VMSTATE_END_OF_LIST()
    },
};

static const Property ov_properties[] = {
    /* what fisp_ov9715.ko asks the board for by default */
    DEFINE_PROP_UINT32("xclk", Ov9715State, xclk, 27000000),
};

static void ov_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(klass);
    ImageSensorClass *ik = IMAGE_SENSOR_CLASS(klass);

    device_class_set_legacy_reset(dc, ov_reset);
    device_class_set_props(dc, ov_properties);
    dc->vmsd = &vmstate_ov9715;
    k->event = ov_event;
    k->send = ov_send;
    k->recv = ov_recv;
    ik->exposure = ov_exposure;
    ik->frame_start = ov_frame_start;
    ik->frame_ns = ov_frame_ns;
}

static const TypeInfo ov9715_info = {
    .name          = TYPE_OV9715_SENSOR,
    .parent        = TYPE_I2C_SLAVE,
    .instance_size = sizeof(Ov9715State),
    .instance_init = ov_init,
    .class_init    = ov_class_init,
    .interfaces    = (const InterfaceInfo[]) {
        { TYPE_IMAGE_SENSOR },
        { }
    },
};

static void ov9715_register_types(void)
{
    type_register_static(&ov9715_info);
}

type_init(ov9715_register_types)
