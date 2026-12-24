/*
 * Sony IMX577 image sensor (12.3 Mpixel, 16-bit register addresses, chip ID
 * 0x05 0x77 at 0x0016 / 0x0017, as Linux's imx412 driver, which serves the
 * IMX577 too, reads it).
 *
 * Modelled from the driver of a stock Anjoy MC-H12S (SSC359G,
 * imx577_MIPI.ko, which keeps its symbols; it reads no ID):
 *
 *   exposure  0x0202:0x0203, rows; the driver keeps it VTS - 22
 *   gain      0x0204:0x0205, analog: 1024 / (1024 - x) (pCus_SetAEGain);
 *             0x020E:0x020F, digital: 256 = 1x
 *   VTS       0x0340:0x0341, HTS 0x0342:0x0343
 *   window    0x034C:0x034D x 0x034E:0x034F
 *   control   0x0100 bit 0 streams, 0x0103 bit 0 resets, 0x0104 bit 0
 *             holds the registers of a group
 *
 * The pixel rate comes from the PLL as programmed: INCK (0x0136, MHz) /
 * 0x0305 x 0x0306:0x0307 / (0x0303 x 0x0301), four pixels a clock.  With
 * that the driver's three modes, 4000x3000, 4056x2288 and 2560x1440, come
 * out at the 30, 30 and 60 frames/s their names give, and at the 25 the
 * camera runs with the VTS its application writes, 0x13F2.
 *
 * Exposure, gain and frame length take effect at a frame start
 * (sensor-sync.h) once an ISP model clocks the frames.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/i2c/i2c.h"
#include "hw/i2c/image-sensor.h"
#include "hw/i2c/sensor-sync.h"
#include "migration/vmstate.h"
#include "qapi/visitor.h"
#include "qemu/module.h"
#include "qemu/timer.h"

#define TYPE_IMX577_SENSOR "imx577-sensor"
OBJECT_DECLARE_SIMPLE_TYPE(Imx577State, IMX577_SENSOR)

#define IMX_REGS            0x10000

#define IMX_ID              0x0016
#define IMX_STREAM          0x0100
#define IMX_RESET           0x0103
#define IMX_HOLD            0x0104

/* the driver's margin: pCus_SetAEUSecs keeps the exposure VTS - 22 rows */
#define IMX_EXP_MARGIN      22

struct Imx577State {
    I2CSlave parent_obj;

    uint16_t ptr;
    uint8_t naddr;
    uint8_t regs[IMX_REGS];     /* as written */
    uint8_t applied[IMX_REGS];  /* what the frame in progress uses */
    SensorSync sync;
};

/* registers a frame takes at its start */
static const uint16_t imx_latched[] = {
    0x0202, 0x0203, 0x0204, 0x0205, 0x020E, 0x020F,
    0x0340, 0x0341, 0x0342, 0x0343,
};

/* what the model reads before a driver writes it: the 12M mode's timing */
static const struct {
    uint16_t reg;
    uint8_t val;
} imx_defaults[] = {
    { IMX_ID, 0x05 }, { IMX_ID + 1, 0x77 },
    { 0x0136, 24 },
    { 0x0202, 0x03 }, { 0x0203, 0xE8 },
    { 0x020E, 0x01 },
    { 0x0301, 5 }, { 0x0303, 2 }, { 0x0305, 4 }, { 0x0307, 0xF0 },
    { 0x0340, 0x10 }, { 0x0341, 0x9F },     /* VTS 4255 */
    { 0x0342, 0x11 }, { 0x0343, 0xA0 },     /* HTS 4512 */
    { 0x034C, 0x0F }, { 0x034D, 0xD8 },     /* 4056 */
    { 0x034E, 0x0B }, { 0x034F, 0xE0 },     /* x 3040 */
};

static bool imx_is_latched(uint16_t a)
{
    int i;

    for (i = 0; i < ARRAY_SIZE(imx_latched); i++) {
        if (imx_latched[i] == a) {
            return true;
        }
    }
    return false;
}

static void imx_registers_reset(Imx577State *s)
{
    int i;

    memset(s->regs, 0, sizeof(s->regs));
    for (i = 0; i < ARRAY_SIZE(imx_defaults); i++) {
        s->regs[imx_defaults[i].reg] = imx_defaults[i].val;
    }
    memcpy(s->applied, s->regs, sizeof(s->applied));
}

static int imx_event(I2CSlave *i2c, enum i2c_event event)
{
    Imx577State *s = IMX577_SENSOR(i2c);

    if (event == I2C_START_SEND) {
        s->naddr = 0;
    }
    return 0;
}

static void imx_write(Imx577State *s, uint16_t a, uint8_t v)
{
    sensor_sync_write(&s->sync, a, v);
    if (a == IMX_ID || a == IMX_ID + 1) {
        return;
    }
    if (a == IMX_RESET && (v & 1)) {
        /* the registers' defaults, and no group left open */
        imx_registers_reset(s);
        sensor_sync_hold(&s->sync, false);
        return;
    }
    if (a == IMX_HOLD) {
        sensor_sync_hold(&s->sync, v & 1);
    }
    s->regs[a] = v;
    if (!s->sync.latching || !imx_is_latched(a)) {
        s->applied[a] = v;
    }
}

static int imx_send(I2CSlave *i2c, uint8_t data)
{
    Imx577State *s = IMX577_SENSOR(i2c);

    if (s->naddr < 2) {
        s->ptr = s->ptr << 8 | data;
        s->naddr++;
        return 0;
    }
    imx_write(s, s->ptr, data);
    s->ptr++;
    return 0;
}

static uint8_t imx_recv(I2CSlave *i2c)
{
    Imx577State *s = IMX577_SENSOR(i2c);

    if (s->naddr == 1) {
        return 0;       /* an 8-bit probe */
    }
    return s->regs[s->ptr++];
}

static uint32_t imx_reg16(const uint8_t *r, uint16_t a)
{
    return r[a] << 8 | r[a + 1];
}

static void imx_exposure(Object *obj, ImageSensorExposure *e)
{
    Imx577State *s = IMX577_SENSOR(obj);
    const uint8_t *a = s->applied;
    uint32_t again = MIN(imx_reg16(a, 0x0204) & 0x3FF, 1023);

    e->lines = imx_reg16(a, 0x0202);
    e->gain = 1024 * 1024 / (1024 - again) * imx_reg16(a, 0x020E) / 256;
    e->vts = imx_reg16(a, 0x0340);
    e->width = imx_reg16(s->regs, 0x034C) & 0x1FFF;
    e->height = imx_reg16(s->regs, 0x034E) & 0x1FFF;
}

static bool imx_streaming(Object *obj)
{
    return IMX577_SENSOR(obj)->regs[IMX_STREAM] & 1;
}

static int64_t imx_frame_ns(Object *obj)
{
    Imx577State *s = IMX577_SENSOR(obj);
    const uint8_t *r = s->regs;
    uint64_t div = (uint64_t)r[0x0305] * r[0x0303] * r[0x0301];
    uint64_t pclk;
    uint32_t hts = imx_reg16(s->applied, 0x0342);
    uint32_t vts = imx_reg16(s->applied, 0x0340);

    if (!imx_streaming(obj) || !div || !hts || !vts) {
        return 0;
    }
    pclk = (uint64_t)r[0x0136] * 1000000 * imx_reg16(r, 0x0306) * 4 / div;
    if (!pclk) {
        return 0;
    }
    return muldiv64((uint64_t)hts * vts, NANOSECONDS_PER_SECOND, pclk);
}

static bool imx_frame_start(Object *obj)
{
    Imx577State *s = IMX577_SENSOR(obj);
    ImageSensorExposure e = { 0 };
    bool pending = false;
    int i;

    for (i = 0; i < ARRAY_SIZE(imx_latched); i++) {
        if (s->applied[imx_latched[i]] != s->regs[imx_latched[i]]) {
            pending = true;
        }
    }
    if (sensor_sync_frame_start(&s->sync, imx_frame_ns(obj), 0, pending)) {
        for (i = 0; i < ARRAY_SIZE(imx_latched); i++) {
            s->applied[imx_latched[i]] = s->regs[imx_latched[i]];
        }
    }
    imx_exposure(obj, &e);
    s->sync.vts = e.vts;
    if (e.vts && e.lines + IMX_EXP_MARGIN > e.vts) {
        sensor_sync_violation(&s->sync, "exposure %u rows beyond the frame "
                              "(VTS %u - %u)", e.lines, e.vts,
                              IMX_EXP_MARGIN);
    }
    return true;
}

/* "lines" / "vts" / "gain": what the frame in progress uses (qom-get) */
static void imx_get_applied(Object *obj, Visitor *v, const char *name,
                           void *opaque, Error **errp)
{
    ImageSensorExposure e = { 0 };
    uint32_t value;

    imx_exposure(obj, &e);
    value = !strcmp(name, "lines") ? e.lines :
            !strcmp(name, "vts") ? e.vts : e.gain;
    visit_type_uint32(v, name, &value, errp);
}

static void imx_init(Object *obj)
{
    Imx577State *s = IMX577_SENSOR(obj);

    sensor_sync_add_properties(obj, &s->sync);
    object_property_add(obj, "lines", "uint32", imx_get_applied, NULL, NULL,
                        NULL);
    object_property_add(obj, "vts", "uint32", imx_get_applied, NULL, NULL,
                        NULL);
    object_property_add(obj, "gain", "uint32", imx_get_applied, NULL, NULL,
                        NULL);
}

static void imx_realize(DeviceState *dev, Error **errp)
{
    IMX577_SENSOR(dev)->sync.name = "imx577";
}

static void imx_reset(DeviceState *dev)
{
    Imx577State *s = IMX577_SENSOR(dev);

    imx_registers_reset(s);
    s->ptr = 0;
    s->naddr = 0;
    sensor_sync_reset(&s->sync);
}

static const VMStateDescription vmstate_imx577 = {
    .name = TYPE_IMX577_SENSOR,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, Imx577State),
        VMSTATE_UINT16(ptr, Imx577State),
        VMSTATE_UINT8(naddr, Imx577State),
        VMSTATE_UINT8_ARRAY(regs, Imx577State, IMX_REGS),
        VMSTATE_UINT8_ARRAY(applied, Imx577State, IMX_REGS),
        VMSTATE_BOOL(sync.latching, Imx577State),
        VMSTATE_BOOL(sync.hold, Imx577State),
        VMSTATE_UINT32(sync.frame, Imx577State),
        VMSTATE_UINT32(sync.violations, Imx577State),
        VMSTATE_UINT32(sync.latches, Imx577State),
        VMSTATE_UINT32(sync.late_latch, Imx577State),
        VMSTATE_END_OF_LIST()
    },
};

static void imx_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(klass);
    ImageSensorClass *ik = IMAGE_SENSOR_CLASS(klass);

    device_class_set_legacy_reset(dc, imx_reset);
    dc->vmsd = &vmstate_imx577;
    dc->realize = imx_realize;
    k->event = imx_event;
    k->send = imx_send;
    k->recv = imx_recv;
    ik->exposure = imx_exposure;
    ik->frame_start = imx_frame_start;
    ik->frame_ns = imx_frame_ns;
    ik->streaming = imx_streaming;
}

static const TypeInfo imx577_info = {
    .name          = TYPE_IMX577_SENSOR,
    .parent        = TYPE_I2C_SLAVE,
    .instance_size = sizeof(Imx577State),
    .instance_init = imx_init,
    .class_init    = imx_class_init,
    .interfaces    = (const InterfaceInfo[]) {
        { TYPE_IMAGE_SENSOR },
        { }
    },
};

static void imx577_register_types(void)
{
    type_register_static(&imx577_info);
}

type_init(imx577_register_types)
