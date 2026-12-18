/*
 * SOI (JX-*) image sensor I2C stubs: 8-bit register, 8-bit data, product ID
 * in registers 0x0A (high) and 0x0B (low).
 *
 *   hisi-f37    JX-F37, ID 0x0F37.  Sofia (XiongMai) probes it at 0x80
 *               (8-bit) = 0x40 (7-bit) and checks (0x0A << 8) | 0x0B.
 *   hisi-jxh62  JX-H62, ID 0xA062, at 0x60 (8-bit) = 0x30 (7-bit): the
 *               sensor on XM510 boards.  ipcinfo identifies it the same way.
 *   hisi-jxh42  JX-H42, ID 0xA042, at 0x30 as well: Goke GK7102 boards
 *               ("rb jxh42" U-Boot and kernel builds).
 *   hisi-jxf23  JX-F23, ID 0x0F23, at 0x40: the T20/T31 drivers' jxf23,
 *               which read 0x0A/0x0B as the JX-F22's do
 *   hisi-jxq03  JX-Q03, ID 0x0507, at 0x40: the T31 jxq03 driver (MIPI,
 *               2304x1296)
 *   hisi-jxk05  JX-K05, ID 0x0505, at 0x40: openingenic's t31 jxk05 and
 *               sinfo entry, ipctool's "JXK05"; the Ginzzu HK-4xxW
 *               FH8856V100 cameras (OpenIPC/firmware#3269)
 *   hisi-jxf22  JX-F22, ID 0x0F22, at 0x80 (8-bit) = 0x40: MStar MSC313E
 *               cameras, whose libdrv_ms_cus_JXF22.so checks Sensor_id_table
 *               {0x0A, 0x0F}, {0x0B, 0x22}.
 *
 * Everything else is RAM: the sensor tables the ISP writes read back.
 *
 * The "reset-n" input is the part's RESETB pin, active low: while a board
 * holds it low the sensor answers nothing on I2C (a read sees the bus's
 * 0xFF), and releasing it brings the registers back to their defaults.  A
 * board that does not wire it leaves the sensor running.  The PE3020-W
 * (AK3918EV300) has it on GPIO 79; with the EVB's 49 in its device tree the
 * F37's ID read 0xFF / 0xFF once the ISP started (OpenIPC/builder#234).
 * hisi_soi_exposure() decodes the registers an ISP model renders the
 * picture from (the SOI map the JX-F22 driver, libdrv_ms_cus_JXF22.so,
 * programs; the other JX parts share it):
 *
 *   0x00     gain: 2^[6:4] x (1 + [3:0] / 16), 1x to 15.5x (pCus_SetAEGain)
 *   0x01/02  exposure in rows, low / high (pCus_SetAEUSecs: one row is
 *            29.63 us at 1125 rows a frame, capped at the frame - 4)
 *   0x22/23  frame length in rows (VTS), low / high (pCus_SetFPS)
 *   0x24-26  output window: width / 2 in 0x26[3:0]:0x24, height in
 *            0x26[7:4]:0x25 (0x3C0 and 0x438: 1920x1080)
 *
 * Copyright (c) 2026 OpenIPC.
 * Written by Dmitry Ilyin
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/i2c/i2c.h"
#include "hw/i2c/image-sensor.h"
#include "hw/i2c/hisi-soi.h"
#include "qemu/log.h"
#include "qemu/module.h"

#define TYPE_HISI_JXH62 "hisi-jxh62"
#define TYPE_HISI_JXH42 "hisi-jxh42"
OBJECT_DECLARE_TYPE(HisiF37State, HisiSoiClass, HISI_F37)

struct HisiSoiClass {
    I2CSlaveClass parent_class;
    uint16_t id;
};

#define F37_REG_COUNT 0x100

struct HisiF37State {
    I2CSlave parent_obj;
    uint8_t  cur_reg;
    bool     have_reg;
    uint8_t  regs[F37_REG_COUNT];
    bool     held;          /* RESETB low */
};

static void hisi_f37_reset_regs(HisiF37State *s)
{
    const uint16_t id = HISI_F37_GET_CLASS(s)->id;

    memset(s->regs, 0, sizeof(s->regs));
    s->regs[0x0A] = id >> 8;
    s->regs[0x0B] = id & 0xff;
}

static int hisi_f37_event(I2CSlave *i2c, enum i2c_event event)
{
    HisiF37State *s = HISI_F37(i2c);

    if (s->held && (event == I2C_START_SEND || event == I2C_START_RECV)) {
        return -1;              /* in reset: no acknowledge */
    }
    if (event == I2C_START_SEND) {
        s->have_reg = false;
    }
    return 0;
}

static int hisi_f37_send(I2CSlave *i2c, uint8_t data)
{
    HisiF37State *s = HISI_F37(i2c);

    if (!s->have_reg) {
        s->cur_reg = data;
        s->have_reg = true;
    } else {
        s->regs[s->cur_reg] = data;
        s->cur_reg++;
    }
    return 0;
}

static uint8_t hisi_f37_recv(I2CSlave *i2c)
{
    HisiF37State *s = HISI_F37(i2c);
    uint8_t val = s->regs[s->cur_reg];
    s->cur_reg++;
    return val;
}

bool hisi_soi_exposure(Object *sensor, HisiSoiExposure *e)
{
    HisiF37State *s = (HisiF37State *)object_dynamic_cast(sensor,
                                                          TYPE_HISI_F37);
    uint8_t g;

    if (!s) {
        return false;
    }
    g = s->regs[0x00];
    e->lines = s->regs[0x02] << 8 | s->regs[0x01];
    e->vts = s->regs[0x23] << 8 | s->regs[0x22];
    e->gain = (16 + (g & 0xF)) << (6 + ((g >> 4) & 7));
    e->width = ((s->regs[0x26] & 0xF) << 8 | s->regs[0x24]) * 2;
    e->height = (s->regs[0x26] >> 4) << 8 | s->regs[0x25];
    return true;
}

static void hisi_f37_sensor_exposure(Object *sensor, ImageSensorExposure *e)
{
    HisiSoiExposure soi;

    hisi_soi_exposure(sensor, &soi);
    e->lines = soi.lines;
    e->vts = soi.vts;
    e->gain = soi.gain;
    e->width = soi.width;
    e->height = soi.height;
}

static void hisi_f37_set_reset_n(void *opaque, int n, int level)
{
    HisiF37State *s = opaque;

    if (!level && !s->held) {
        s->cur_reg = 0;
        s->have_reg = false;
        hisi_f37_reset_regs(s);
    }
    s->held = !level;
}

static void hisi_f37_init(Object *obj)
{
    qdev_init_gpio_in_named(DEVICE(obj), hisi_f37_set_reset_n, "reset-n", 1);
}

static void hisi_f37_reset(DeviceState *dev)
{
    HisiF37State *s = HISI_F37(dev);

    s->cur_reg = 0;
    s->have_reg = false;
    hisi_f37_reset_regs(s);
}

static void hisi_f37_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(klass);

    device_class_set_legacy_reset(dc, hisi_f37_reset);
    k->event = hisi_f37_event;
    k->recv  = hisi_f37_recv;
    k->send  = hisi_f37_send;
    HISI_F37_CLASS(klass)->id = 0x0F37;
    IMAGE_SENSOR_CLASS(klass)->exposure = hisi_f37_sensor_exposure;
}

static void hisi_jxh62_class_init(ObjectClass *klass, const void *data)
{
    HISI_F37_CLASS(klass)->id = 0xA062;
}

static void hisi_jxh42_class_init(ObjectClass *klass, const void *data)
{
    HISI_F37_CLASS(klass)->id = 0xA042;
}

static void hisi_jxf22_class_init(ObjectClass *klass, const void *data)
{
    HISI_F37_CLASS(klass)->id = 0x0F22;
}

static void hisi_jxf23_class_init(ObjectClass *klass, const void *data)
{
    HISI_F37_CLASS(klass)->id = 0x0F23;
}

static void hisi_jxq03_class_init(ObjectClass *klass, const void *data)
{
    HISI_F37_CLASS(klass)->id = 0x0507;
}

static void hisi_jxk05_class_init(ObjectClass *klass, const void *data)
{
    HISI_F37_CLASS(klass)->id = 0x0505;
}

static const InterfaceInfo hisi_f37_interfaces[] = {
    { TYPE_IMAGE_SENSOR },
    { }
};

static void hisi_f37_register_types(void)
{
    static const TypeInfo types[] = {
        {
            .name          = TYPE_HISI_F37,
            .parent        = TYPE_I2C_SLAVE,
            .instance_size = sizeof(HisiF37State),
            .instance_init = hisi_f37_init,
            .class_size    = sizeof(HisiSoiClass),
            .class_init    = hisi_f37_class_init,
            .interfaces    = hisi_f37_interfaces,
        }, {
            .name          = TYPE_HISI_JXH62,
            .parent        = TYPE_HISI_F37,
            .class_init    = hisi_jxh62_class_init,
        }, {
            .name          = TYPE_HISI_JXH42,
            .parent        = TYPE_HISI_F37,
            .class_init    = hisi_jxh42_class_init,
        }, {
            .name          = TYPE_HISI_JXF22,
            .parent        = TYPE_HISI_F37,
            .class_init    = hisi_jxf22_class_init,
        }, {
            .name          = TYPE_HISI_JXF23,
            .parent        = TYPE_HISI_F37,
            .class_init    = hisi_jxf23_class_init,
        }, {
            .name          = TYPE_HISI_JXQ03,
            .parent        = TYPE_HISI_F37,
            .class_init    = hisi_jxq03_class_init,
        }, {
            .name          = TYPE_HISI_JXK05,
            .parent        = TYPE_HISI_F37,
            .class_init    = hisi_jxk05_class_init,
        },
    };
    int i;

    for (i = 0; i < ARRAY_SIZE(types); i++) {
        type_register_static(&types[i]);
    }
}

type_init(hisi_f37_register_types)
