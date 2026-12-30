/*
 * The audio codecs Molchip's acw.ko sets up over I2C, as register files
 *
 * "value-bits" is the size of a register: 8 (ES8388, the boards' default,
 * and ES8311: an address byte, then data with the address counting up), 9
 * (NAU88C10 / NAU88C22 / WM8974: 7 bits of address and the value's top bit
 * in the first byte) or 16 (ALC5616: big endian).  They take what is
 * written and give it back; the sound itself goes past them, by I2S.
 * Registers are 0 at reset, not the parts' own defaults.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/i2c/i2c.h"
#include "hw/qdev-properties.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_MC_CODEC "mc-codec"
OBJECT_DECLARE_SIMPLE_TYPE(McCodecState, MC_CODEC)

struct McCodecState {
    I2CSlave parent_obj;

    uint8_t bits;
    uint8_t reg;
    uint8_t count;              /* bytes since the start */
    uint8_t high;
    uint16_t regs[256];
};

static int mc_codec_event(I2CSlave *i2c, enum i2c_event event)
{
    MC_CODEC(i2c)->count = 0;
    return 0;
}

static int mc_codec_send(I2CSlave *i2c, uint8_t data)
{
    McCodecState *s = MC_CODEC(i2c);
    unsigned n = s->count;

    s->count = MIN(n + 1, 0x7F);
    if (n == 0) {
        s->reg = s->bits == 9 ? data >> 1 : data;
        s->high = data & 1;
    } else if (s->bits == 8) {
        s->regs[s->reg++] = data;
    } else if (s->bits == 9) {
        s->regs[s->reg] = s->high << 8 | data;
    } else if (n == 1) {
        s->high = data;
    } else {
        s->regs[s->reg] = s->high << 8 | data;
    }
    return 0;
}

static uint8_t mc_codec_recv(I2CSlave *i2c)
{
    McCodecState *s = MC_CODEC(i2c);
    bool first = !(s->count & 1);

    if (s->bits == 8) {
        return s->regs[s->reg++];
    }
    s->count ^= 1;
    return first ? s->regs[s->reg] >> 8 : s->regs[s->reg];
}

static void mc_codec_reset(DeviceState *dev)
{
    McCodecState *s = MC_CODEC(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->reg = s->count = s->high = 0;
}

static void mc_codec_realize(DeviceState *dev, Error **errp)
{
    McCodecState *s = MC_CODEC(dev);

    if (s->bits != 8 && s->bits != 9 && s->bits != 16) {
        error_setg(errp, "mc-codec: value-bits is 8, 9 or 16");
    }
}

static const Property mc_codec_properties[] = {
    DEFINE_PROP_UINT8("value-bits", McCodecState, bits, 8),
};

static const VMStateDescription vmstate_mc_codec = {
    .name = TYPE_MC_CODEC,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, McCodecState),
        VMSTATE_UINT8(reg, McCodecState),
        VMSTATE_UINT8(count, McCodecState),
        VMSTATE_UINT8(high, McCodecState),
        VMSTATE_UINT16_ARRAY(regs, McCodecState, 256),
        VMSTATE_END_OF_LIST()
    }
};

static void mc_codec_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(oc);

    k->event = mc_codec_event;
    k->send = mc_codec_send;
    k->recv = mc_codec_recv;
    dc->realize = mc_codec_realize;
    dc->vmsd = &vmstate_mc_codec;
    dc->desc = "Audio codec's registers (ES8388 and others)";
    device_class_set_legacy_reset(dc, mc_codec_reset);
    device_class_set_props(dc, mc_codec_properties);
}

static const TypeInfo mc_codec_info = {
    .name           = TYPE_MC_CODEC,
    .parent         = TYPE_I2C_SLAVE,
    .instance_size  = sizeof(McCodecState),
    .class_init     = mc_codec_class_init,
};

static void mc_codec_register_types(void)
{
    type_register_static(&mc_codec_info);
}

type_init(mc_codec_register_types)
