/*
 * Nuvoton NAU88C10 mono audio codec, its I2C control port.  QOM type
 * "nau88c10"; the chip answers at 7-bit address 0x1a (0x34 in the 8-bit
 * form Dahua's libadda uses).
 *
 * Dahua's Hi3536C NVRs (NVR2XXX-W-4KS2 V3.216, board NVR2X-4KS3) carry one
 * on I2C 0 for the talk-back input and the line output; the application's
 * libadda ("Nau88c10 device", ADDA chip type 45) resets it, writes its
 * clock, interface, ADC, DAC and mixer registers and reads some back.
 * Without it every transfer is a NACK and the I2C driver aborts.
 *
 * The register map is the NAU8810's (Linux sound/soc/codecs/nau8810.c):
 * 7-bit register addresses, 9-bit values.  A write is two bytes, the
 * register address shifted left with value bit 8 in bit 0, then value bits
 * 7..0.  A read writes that first byte, then reads value bit 8 (in bit 0)
 * and bits 7..0.  Writing register 0 is the software reset.  Reset values
 * are nau8810_reg_defaults[]; registers 0x3e..0x40 are the read-only
 * revision and ID (0x1a, 0xca).
 *
 * The sound itself does not pass through here: the I2S data is the SoC's
 * AIAO model's (hisi-aiao "in-wav", "tone" or an audiodev).
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/i2c/i2c.h"
#include "hw/qdev-properties.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_NAU88C10 "nau88c10"
OBJECT_DECLARE_SIMPLE_TYPE(Nau88c10State, NAU88C10)

#define NAU_REGS            0x50
#define NAU_RESET           0x00
#define NAU_REVID           0x3e
#define NAU_DEVICEID        0x3f
#define NAU_ADDITIONID      0x40

struct Nau88c10State {
    I2CSlave parent_obj;

    uint16_t regs[NAU_REGS];
    uint8_t first;          /* the transfer's first byte, address + D8 */
    uint8_t ptr;            /* the register a read returns */
    uint8_t nbytes;         /* bytes of this transfer so far */
    bool trace;
};

static const struct {
    uint8_t reg;
    uint16_t val;
} nau_defaults[] = {
    { 0x04, 0x050 }, { 0x06, 0x140 }, { 0x0b, 0x0ff }, { 0x0e, 0x100 },
    { 0x0f, 0x0ff }, { 0x12, 0x12c }, { 0x13, 0x02c }, { 0x14, 0x02c },
    { 0x15, 0x02c }, { 0x16, 0x02c }, { 0x18, 0x032 }, { 0x20, 0x038 },
    { 0x21, 0x00b }, { 0x22, 0x032 }, { 0x24, 0x008 }, { 0x25, 0x00c },
    { 0x26, 0x093 }, { 0x27, 0x0e9 }, { 0x2c, 0x003 }, { 0x2d, 0x010 },
    { 0x2f, 0x100 }, { 0x31, 0x002 }, { 0x32, 0x001 }, { 0x36, 0x039 },
    { 0x38, 0x001 }, { 0x3c, 0x020 }, { 0x3f, 0x01a }, { 0x40, 0x0ca },
    { 0x41, 0x124 }, { 0x45, 0x001 }, { 0x46, 0x010 },
};

static void nau_reset_regs(Nau88c10State *s)
{
    memset(s->regs, 0, sizeof(s->regs));
    for (int i = 0; i < ARRAY_SIZE(nau_defaults); i++) {
        s->regs[nau_defaults[i].reg] = nau_defaults[i].val;
    }
}

static int nau_event(I2CSlave *i2c, enum i2c_event event)
{
    Nau88c10State *s = NAU88C10(i2c);

    if (event == I2C_START_SEND || event == I2C_START_RECV) {
        s->nbytes = 0;
    }
    return 0;
}

static uint8_t nau_recv(I2CSlave *i2c)
{
    Nau88c10State *s = NAU88C10(i2c);
    uint16_t v = s->ptr < NAU_REGS ? s->regs[s->ptr] : 0;
    uint8_t b = s->nbytes++ & 1 ? v & 0xff : (v >> 8) & 1;

    if (s->trace && (s->nbytes & 1) == 0) {
        qemu_log("nau88c10: read  0x%02x = 0x%03x\n", s->ptr, v);
    }
    return b;
}

static int nau_send(I2CSlave *i2c, uint8_t data)
{
    Nau88c10State *s = NAU88C10(i2c);
    uint8_t reg;
    uint16_t val;

    if (s->nbytes++ == 0) {
        s->first = data;
        s->ptr = data >> 1;
        return 0;
    }
    if (s->nbytes != 2) {
        return 0;                   /* no auto-increment */
    }
    reg = s->first >> 1;
    val = (s->first & 1) << 8 | data;
    if (s->trace) {
        qemu_log("nau88c10: write 0x%02x = 0x%03x\n", reg, val);
    }
    if (reg >= NAU_REGS) {
        qemu_log_mask(LOG_GUEST_ERROR, "nau88c10: register 0x%02x does not "
                      "exist\n", reg);
    } else if (reg == NAU_RESET) {
        nau_reset_regs(s);
    } else if (reg < NAU_REVID || reg > NAU_ADDITIONID) {
        s->regs[reg] = val;
    }
    return 0;
}

static void nau_reset(DeviceState *dev)
{
    Nau88c10State *s = NAU88C10(dev);

    nau_reset_regs(s);
    s->first = s->ptr = s->nbytes = 0;
}

static const Property nau_props[] = {
    DEFINE_PROP_BOOL("trace", Nau88c10State, trace, false),
};

static const VMStateDescription nau_vmstate = {
    .name = TYPE_NAU88C10,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, Nau88c10State),
        VMSTATE_UINT16_ARRAY(regs, Nau88c10State, NAU_REGS),
        VMSTATE_UINT8(first, Nau88c10State),
        VMSTATE_UINT8(ptr, Nau88c10State),
        VMSTATE_UINT8(nbytes, Nau88c10State),
        VMSTATE_END_OF_LIST()
    }
};

static void nau_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(oc);

    k->event = nau_event;
    k->recv = nau_recv;
    k->send = nau_send;
    device_class_set_legacy_reset(dc, nau_reset);
    device_class_set_props(dc, nau_props);
    dc->vmsd = &nau_vmstate;
    dc->desc = "Nuvoton NAU88C10 audio codec (I2C control port)";
}

static const TypeInfo nau_info = {
    .name = TYPE_NAU88C10,
    .parent = TYPE_I2C_SLAVE,
    .instance_size = sizeof(Nau88c10State),
    .class_init = nau_class_init,
};

static void nau_register_types(void)
{
    type_register_static(&nau_info);
}

type_init(nau_register_types)
