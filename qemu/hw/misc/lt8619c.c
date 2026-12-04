/*
 * The HDMI input of Xiongmai's NA51103 NVR/DVR boards, as XmLT8612C.ko
 * drives it (OpenIPC/opennovatek drivers/na51103/docs/board-peripherals.md,
 * "LT8619C HDMI receiver and NVP6201"): a Lontium LT8619C HDMI receiver
 * (7-bit 0x32) whose BT.1120 output goes to a Nextchip NVP6201 (7-bit
 * 0x33), both on one GPIO-I2C bus.
 *
 * Both are banked register files: register 0xFF selects the bank, the
 * register pointer advances after each byte, and every register reads
 * back what was written except these, on the LT8619C:
 *
 *   bank 0x60  0x00, 0x01  chip ID 0x16 0x04
 *              0x10..0x24  the measured input timing (frame counter,
 *                          syncs, back porches, totals, actives,
 *                          polarity), when there is an input
 *   bank 0x80  0x90        EDID port: with 0x8E = 0x07 (shadow write)
 *                          bytes go to the 256-byte EDID RAM, the pointer
 *                          stays
 *              0xA3        0x77 starts the HDCP key load, which ends at
 *                          once: 0xC0 bit 3
 *              0x11, 0x12  audio sample rate, kHz
 *              0x13        bit 0 H-sync stable, bit 1 HDMI (not DVI)
 *              0x16, 0x71..0x75  AVI: depth, colour space, colorimetry,
 *                          range, VIC, pixel repetition
 *              0x44..0x46  bit 3 TMDS clock present, clock in kHz
 *              0x87        bit 4 PLL locked, bit 5 video PLL locked
 *
 * "input" (default off) is a source on the HDMI connector: 1080p60 RGB
 * full range over HDMI (VIC 16, 148.5 MHz), 48 kHz audio.  Without it the
 * status registers read 0: no clock.  The NVP6201 is plain storage.
 *
 * GPIO input "reset" is each chip's active-low reset pin (XmLT8612C:
 * the LT8619C's on P_GPIO2, pulsed low 5 ms at load; the NVP6201's on
 * E_GPIO12, held low until ioctl 1): while it is low the chip does not
 * answer on the bus and its registers return to their power-on values.
 * Unconnected, the chip runs.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "hw/i2c/i2c.h"
#include "hw/qdev-properties.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_LT8619C    "lt8619c"
#define TYPE_NVP6201    "nvp6201"
OBJECT_DECLARE_SIMPLE_TYPE(Lt8619cState, LT8619C)

#define LT_BANK_TOP     0x60
#define LT_BANK_RX      0x80

struct Lt8619cState {
    I2CSlave parent_obj;

    uint8_t regs[256][256];
    uint8_t edid[256];
    uint8_t edid_ptr;
    uint8_t ptr;
    bool addr_phase;
    bool held;                  /* the reset pin low */
    bool lt;                    /* the LT8619C, not the NVP6201 */
    bool input;
};

/* 1080p60 (CEA-861 VIC 16), as the receiver measures it */
static const struct {
    uint8_t bank, reg, val;
} lt_input_regs[] = {
    { LT_BANK_TOP, 0x10, 0x00 }, { LT_BANK_TOP, 0x11, 0x00 },
    { LT_BANK_TOP, 0x12, 0x3C },                    /* frame counter */
    { LT_BANK_TOP, 0x13, 5 },                       /* v sync */
    { LT_BANK_TOP, 0x14, 0 }, { LT_BANK_TOP, 0x15, 44 },   /* h sync */
    { LT_BANK_TOP, 0x16, 36 },                      /* v back porch */
    { LT_BANK_TOP, 0x18, 0 }, { LT_BANK_TOP, 0x19, 148 },  /* h bp */
    { LT_BANK_TOP, 0x1C, 1125 >> 8 }, { LT_BANK_TOP, 0x1D, 1125 & 0xFF },
    { LT_BANK_TOP, 0x1E, 2200 >> 8 }, { LT_BANK_TOP, 0x1F, 2200 & 0xFF },
    { LT_BANK_TOP, 0x20, 1080 >> 8 }, { LT_BANK_TOP, 0x21, 1080 & 0xFF },
    { LT_BANK_TOP, 0x22, 1920 >> 8 }, { LT_BANK_TOP, 0x23, 1920 & 0xFF },
    { LT_BANK_TOP, 0x24, 0x03 },                    /* +H +V */
    { LT_BANK_RX, 0x11, 0 }, { LT_BANK_RX, 0x12, 48 },     /* audio kHz */
    { LT_BANK_RX, 0x13, 0x03 },                     /* stable, HDMI */
    { LT_BANK_RX, 0x16, 0x00 },                     /* 8 bits */
    { LT_BANK_RX, 0x44, 0x08 | (148500 >> 16) },    /* TMDS clock */
    { LT_BANK_RX, 0x45, (148500 >> 8) & 0xFF },
    { LT_BANK_RX, 0x46, 148500 & 0xFF },
    { LT_BANK_RX, 0x71, 0x00 },                     /* RGB */
    { LT_BANK_RX, 0x72, 0x80 },                     /* BT.709 */
    { LT_BANK_RX, 0x73, 0x08 },                     /* full range */
    { LT_BANK_RX, 0x74, 16 },                       /* VIC */
    { LT_BANK_RX, 0x75, 0 },                        /* no repetition */
    { LT_BANK_RX, 0x87, 0x30 },                     /* PLLs locked */
};

/* a status register: the input (or 0 without one), never the stored value */
static int lt_status(Lt8619cState *s, uint8_t bank, uint8_t reg)
{
    int n;

    if (bank == LT_BANK_TOP && reg >= 0x10 && reg <= 0x24) {
        n = 0;                  /* the whole measurement block */
    } else if (bank == LT_BANK_RX &&
               (reg == 0x11 || reg == 0x12 || reg == 0x13 || reg == 0x16 ||
                (reg >= 0x44 && reg <= 0x46) || (reg >= 0x71 && reg <= 0x75) ||
                reg == 0x87)) {
        n = 0;
    } else {
        return -1;
    }
    if (!s->input) {
        return n;
    }
    for (n = 0; n < ARRAY_SIZE(lt_input_regs); n++) {
        if (lt_input_regs[n].bank == bank && lt_input_regs[n].reg == reg) {
            return lt_input_regs[n].val;
        }
    }
    return 0;
}

static uint8_t lt_read(Lt8619cState *s, uint8_t reg)
{
    uint8_t bank = s->regs[0][0xFF];
    int v;

    if (reg == 0xFF || !s->lt) {
        return s->regs[reg == 0xFF ? 0 : bank][reg];
    }
    if (bank == LT_BANK_TOP && reg <= 1) {
        return reg ? 0x04 : 0x16;
    }
    v = lt_status(s, bank, reg);
    return v >= 0 ? v : s->regs[bank][reg];
}

static void lt_write(Lt8619cState *s, uint8_t reg, uint8_t v)
{
    uint8_t bank = s->regs[0][0xFF];

    if (reg == 0xFF) {
        s->regs[0][0xFF] = v;
        return;
    }
    if (s->lt && bank == LT_BANK_RX) {
        if (reg == 0x8E) {
            s->edid_ptr = 0;
        } else if (reg == 0x90 && s->regs[bank][0x8E] == 0x07) {
            s->edid[s->edid_ptr++] = v;
            return;
        } else if (reg == 0xA3 && v == 0x77) {
            s->regs[bank][0xC0] |= 0x08;    /* HDCP keys loaded */
        }
    }
    s->regs[bank][reg] = v;
}

static int lt8619c_event(I2CSlave *i2c, enum i2c_event event)
{
    Lt8619cState *s = LT8619C(i2c);

    if (s->held && (event == I2C_START_SEND || event == I2C_START_RECV)) {
        return -1;              /* in reset: no acknowledge */
    }
    if (event == I2C_START_SEND) {
        s->addr_phase = true;
    }
    return 0;
}

static uint8_t lt8619c_recv(I2CSlave *i2c)
{
    Lt8619cState *s = LT8619C(i2c);
    uint8_t v = lt_read(s, s->ptr);

    if (!(s->lt && s->ptr == 0x90 && s->regs[0][0xFF] == LT_BANK_RX)) {
        s->ptr++;
    }
    return v;
}

static int lt8619c_send(I2CSlave *i2c, uint8_t data)
{
    Lt8619cState *s = LT8619C(i2c);

    if (s->addr_phase) {
        s->ptr = data;
        s->addr_phase = false;
        return 0;
    }
    lt_write(s, s->ptr, data);
    /* the EDID port does not advance */
    if (!(s->lt && s->ptr == 0x90 && s->regs[0][0xFF] == LT_BANK_RX)) {
        s->ptr++;
    }
    return 0;
}

static void lt8619c_reset(DeviceState *dev)
{
    Lt8619cState *s = LT8619C(dev);

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->edid, 0, sizeof(s->edid));
    s->edid_ptr = 0;
    s->ptr = 0;
    s->addr_phase = false;
}

/* the reset pin: low holds the chip in reset */
static void lt8619c_set_reset(void *opaque, int n, int level)
{
    Lt8619cState *s = opaque;

    s->held = !level;
    if (s->held) {
        lt8619c_reset(DEVICE(s));
    }
}

static void lt8619c_init(Object *obj)
{
    LT8619C(obj)->lt = true;
    qdev_init_gpio_in_named(DEVICE(obj), lt8619c_set_reset, "reset", 1);
}

static void nvp6201_init(Object *obj)
{
    LT8619C(obj)->lt = false;
}

static const Property lt8619c_properties[] = {
    DEFINE_PROP_BOOL("input", Lt8619cState, input, false),
};

static const VMStateDescription lt8619c_vmstate = {
    .name = TYPE_LT8619C,
    .version_id = 2,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, Lt8619cState),
        VMSTATE_UINT8_2DARRAY(regs, Lt8619cState, 256, 256),
        VMSTATE_UINT8_ARRAY(edid, Lt8619cState, 256),
        VMSTATE_UINT8(edid_ptr, Lt8619cState),
        VMSTATE_UINT8(ptr, Lt8619cState),
        VMSTATE_BOOL(addr_phase, Lt8619cState),
        VMSTATE_BOOL_V(held, Lt8619cState, 2),
        VMSTATE_END_OF_LIST()
    }
};

static void lt8619c_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(oc);

    k->event = lt8619c_event;
    k->recv = lt8619c_recv;
    k->send = lt8619c_send;
    device_class_set_legacy_reset(dc, lt8619c_reset);
    dc->vmsd = &lt8619c_vmstate;
    dc->desc = "Lontium LT8619C HDMI receiver";
    device_class_set_props(dc, lt8619c_properties);
}

static void nvp6201_class_init(ObjectClass *oc, const void *data)
{
    DEVICE_CLASS(oc)->desc = "Nextchip NVP6201 (register storage)";
}

static const TypeInfo lt8619c_types[] = {
    {
        .name = TYPE_LT8619C,
        .parent = TYPE_I2C_SLAVE,
        .instance_size = sizeof(Lt8619cState),
        .instance_init = lt8619c_init,
        .class_init = lt8619c_class_init,
    }, {
        .name = TYPE_NVP6201,
        .parent = TYPE_LT8619C,
        .instance_init = nvp6201_init,
        .class_init = nvp6201_class_init,
    },
};

DEFINE_TYPES(lt8619c_types)
