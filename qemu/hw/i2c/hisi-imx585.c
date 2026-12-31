/*
 * Sony IMX585, master timing and window geometry. See OpenIPC/openhisilicon
 * libraries/sensor/hi3519dv500/sony_imx585 (imx585_cfg.h and
 * imx585_update_regs).
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "hw/i2c/image-sensor.h"
#include "migration/vmstate.h"
#include "qemu/module.h"
#include <math.h>

#define TYPE_IMX585 "hisi-imx585"
OBJECT_DECLARE_SIMPLE_TYPE(Imx585State, IMX585)

#define BASE 0x3000
#define REG_COUNT 0x3000
#define WDMODE 0x301a
#define FDG_SEL0 0x3030
#define IMX585_HCG_STEPS 51 /* 15.3 dB at 0.3 dB per step */
#define REG(s, a) ((s)->regs[(a) - BASE])

struct Imx585State {
    I2CSlave parent_obj;
    uint16_t addr;
    uint8_t phase;
    uint8_t regs[REG_COUNT];
    bool trace;
};

static uint32_t word(Imx585State *s, unsigned reg)
{
    return REG(s, reg) | REG(s, reg + 1) << 8;
}

static uint32_t rows(Imx585State *s, unsigned reg)
{
    return word(s, reg) | (REG(s, reg + 2) & 15) << 16;
}

static bool imx585_streaming(Object *obj)
{
    Imx585State *s = IMX585(obj);

    unsigned link = REG(s, 0x3015);
    unsigned hmax = word(s, 0x302c);
    unsigned vmax = rows(s, 0x3028);
    bool raw12 = REG(s, 0x3022) == 2 && REG(s, 0x3023) == 1;

    if ((REG(s, 0x3000) & 1) || (REG(s, 0x3002) & 1) ||
        REG(s, 0x3014) != 1 || REG(s, 0x3040) != 3 || vmax < 2250) {
        return false;
    }
    if (REG(s, WDMODE) == 1) {
        unsigned rhs = rows(s, 0x3060);
        unsigned shr0 = rows(s, 0x3050);
        unsigned shr1 = rows(s, 0x3054);

        /* DOL2: full scan, two RAW12 VCs, short readout before SHR0. */
        return link == 2 && hmax == 550 && vmax == 4500 && raw12 &&
               REG(s, 0x3018) == 0x10 && !REG(s, 0x301b) &&
               !REG(s, 0x301c) && REG(s, 0x301e) == 1 &&
               !REG(s, 0x3024) && !REG(s, FDG_SEL0) &&
               !REG(s, 0x3069) && !REG(s, 0x36ef) &&
               rhs % 4 == 2 && shr1 % 4 == 2 && shr1 < rhs &&
               rhs < shr0 && shr0 < vmax && !(shr0 % 4);
    }
    if (REG(s, WDMODE) == 0x10) {
        /*
         * COMBI_EN combines the two gains onto VC0 in both modes.
         * Only the RAW12 profile also enables compression (CCMP_EN).
         */
        return link == 2 && hmax == 550 && vmax >= 4500 && !(vmax % 4) &&
               REG(s, 0x3022) == 2 && !REG(s, FDG_SEL0) &&
               REG(s, 0x3024) == 2 &&
               ((raw12 && REG(s, 0x36ef) == 1) ||
                (REG(s, 0x3023) == 3 && !REG(s, 0x36ef)));
    }
    if (REG(s, WDMODE) || REG(s, 0x3024) || REG(s, 0x36ef)) {
        return false;
    }
    if (link == 3) {
        return (hmax == 550 || hmax == 1100) &&
               !REG(s, 0x3022) && !REG(s, 0x3023);
    }
    return raw12 && ((link == 4 && hmax == 1100) ||
                     (link == 2 && hmax == 550));
}

/* HMAX counts 74.25 MHz ticks. Divide in MHz to keep 20x16 bits safe. */
static int64_t imx585_rows_ns(Imx585State *s, unsigned count)
{
    return (int64_t)word(s, 0x302c) * count * 4000 / 297;
}

static int64_t imx585_frame_ns(Object *obj)
{
    Imx585State *s = IMX585(obj);

    return imx585_rows_ns(s, rows(s, 0x3028));
}

static void imx585_exposure(Object *obj, ImageSensorExposure *e)
{
    Imx585State *s = IMX585(obj);
    unsigned shr = rows(s, 0x3050);
    unsigned gain = MIN(word(s, 0x306c), 240);

    unsigned divisor = (REG(s, 0x301b) & 1) ? 2 : 1;
    bool crop = REG(s, 0x3018) == 0x14;

    e->width = (crop ? word(s, 0x303e) : 3840) / divisor;
    e->height = (crop ? word(s, 0x3046) : 2160) / divisor;
    e->raw_bits = REG(s, 0x3023) == 3 ? 16 : REG(s, 0x3023) ? 12 : 10;
    /* In window mode the sensor sends optical black as separate packets. */
    e->ob_lines = crop ? 20 / divisor : 0;
    e->vts = rows(s, 0x3028);
    e->lines = e->vts > shr ? e->vts - shr : 1;
    if (REG(s, WDMODE) == 1) {
        unsigned rhs = rows(s, 0x3060);
        unsigned shr1 = rows(s, 0x3054);

        if (rhs > shr1 && rhs < shr && shr < e->vts) {
            e->short_lines = rhs - shr1;
            e->short_delay_ns = imx585_rows_ns(s, rhs - 1);
        }
    }
    /*
     * WDMODE 0 is linear. FDG_SEL0 adds conversion gain after the
     * register limit (measured on SIP-K585K5 in OpenIPC/openhisilicon#343).
     */
    if (REG(s, WDMODE) == 0 && (REG(s, FDG_SEL0) & 1)) {
        gain += IMX585_HCG_STEPS;
    }
    e->gain = lrint(1024 * pow(10, gain * 0.3 / 20));
}

static int imx585_event(I2CSlave *dev, enum i2c_event event)
{
    if (event == I2C_START_SEND) {
        IMX585(dev)->phase = 0;
    }
    return 0;
}

static int imx585_send(I2CSlave *dev, uint8_t byte)
{
    Imx585State *s = IMX585(dev);

    if (s->phase < 2) {
        s->addr = s->phase++ ? s->addr | byte : byte << 8;
    } else {
        unsigned addr = s->addr++;

        if (addr >= BASE && addr < BASE + REG_COUNT &&
            addr != 0x5a1d && addr != 0x5a1e) {
            REG(s, addr) = byte;
            if (s->trace) {
                fprintf(stderr, "imx585: W %04x %02x\n", addr, byte);
            }
        }
    }
    return 0;
}

static uint8_t imx585_recv(I2CSlave *dev)
{
    Imx585State *s = IMX585(dev);
    unsigned addr = s->addr++;
    uint8_t byte = addr >= BASE && addr < BASE + REG_COUNT ?
                   REG(s, addr) : 0xff;

    if (s->trace) {
        fprintf(stderr, "imx585: R %04x %02x\n", addr, byte);
    }
    return byte;
}

static void imx585_reset(DeviceState *dev)
{
    Imx585State *s = IMX585(dev);

    s->trace = getenv("HISI_DV500_TRACE") != NULL;
    s->phase = 0;
    s->addr = 0;
    memset(s->regs, 0, sizeof(s->regs));
    REG(s, 0x3000) = REG(s, 0x3002) = 1;
    /* The original V39 full-scan table depends on these reset values. */
    REG(s, 0x3018) = 0x10;
    REG(s, 0x3022) = 2;
    REG(s, 0x3023) = 1;
    REG(s, 0x5a1d) = 0x59;
    REG(s, 0x5a1e) = 0x02;
}

static const VMStateDescription imx585_vmstate = {
    .name = TYPE_IMX585,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, Imx585State),
        VMSTATE_UINT16(addr, Imx585State),
        VMSTATE_UINT8(phase, Imx585State),
        VMSTATE_UINT8_ARRAY(regs, Imx585State, REG_COUNT),
        VMSTATE_END_OF_LIST()
    }
};

static void imx585_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    I2CSlaveClass *i2c = I2C_SLAVE_CLASS(oc);
    ImageSensorClass *sensor = IMAGE_SENSOR_CLASS(oc);

    device_class_set_legacy_reset(dc, imx585_reset);
    dc->vmsd = &imx585_vmstate;
    i2c->event = imx585_event;
    i2c->send = imx585_send;
    i2c->recv = imx585_recv;
    sensor->exposure = imx585_exposure;
    sensor->frame_ns = imx585_frame_ns;
    sensor->streaming = imx585_streaming;
}

static const TypeInfo imx585_types[] = {
    {
        .name = TYPE_IMX585,
        .parent = TYPE_I2C_SLAVE,
        .instance_size = sizeof(Imx585State),
        .class_init = imx585_class_init,
        .interfaces = (const InterfaceInfo[]) {
            { TYPE_IMAGE_SENSOR },
            { }
        },
    }
};
DEFINE_TYPES(imx585_types)
