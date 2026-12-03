/*
 * Nextchip NVP1104(A): a 4-channel analog (CVBS) video decoder, as the
 * Hi3520 V100 DVR firmware probes it.  An I2C slave on the board's
 * bit-banged bus (one instance per channel address 0x38..0x3b).
 *
 * The vendor driver nvp1104a.ko detects the chip by reading register
 * 0x1b and checking for 0x73; the board init script then refuses to run
 * ("Unknow Vio Mode") if no video decoder answers.  This models enough
 * for detection and the driver's register setup to succeed: register
 * 0x1b reads back the ID, other registers read back what was written
 * (0 at reset).  The analog capture path itself (VIU/VOU) is not
 * modelled, so no video flows.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/i2c/i2c.h"
#include "hw/qdev-properties.h"
#include "migration/vmstate.h"

#define TYPE_NEXTCHIP_NVP1104 "nextchip-nvp1104"
OBJECT_DECLARE_SIMPLE_TYPE(Nvp1104State, NEXTCHIP_NVP1104)

#define NVP1104_ID_REG  0x1b

struct Nvp1104State {
    I2CSlave parent_obj;
    uint8_t id;                 /* value at the ID register (0x73) */
    bool got_reg;
    uint8_t reg;
    uint8_t regs[256];
};

static int nvp1104_event(I2CSlave *i2c, enum i2c_event event)
{
    Nvp1104State *s = NEXTCHIP_NVP1104(i2c);

    if (event == I2C_START_SEND) {
        s->got_reg = false;
    }
    return 0;
}

static int nvp1104_send(I2CSlave *i2c, uint8_t data)
{
    Nvp1104State *s = NEXTCHIP_NVP1104(i2c);

    if (!s->got_reg) {
        s->reg = data;
        s->got_reg = true;
    } else {
        s->regs[s->reg++] = data;
    }
    return 0;
}

static uint8_t nvp1104_recv(I2CSlave *i2c)
{
    Nvp1104State *s = NEXTCHIP_NVP1104(i2c);
    uint8_t reg = s->reg++;

    return reg == NVP1104_ID_REG ? s->id : s->regs[reg];
}

static void nvp1104_reset(DeviceState *dev)
{
    Nvp1104State *s = NEXTCHIP_NVP1104(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->reg = 0;
    s->got_reg = false;
}

static const Property nvp1104_properties[] = {
    DEFINE_PROP_UINT8("id", Nvp1104State, id, 0x73),
};

static const VMStateDescription vmstate_nvp1104 = {
    .name = TYPE_NEXTCHIP_NVP1104,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, Nvp1104State),
        VMSTATE_BOOL(got_reg, Nvp1104State),
        VMSTATE_UINT8(reg, Nvp1104State),
        VMSTATE_UINT8_ARRAY(regs, Nvp1104State, 256),
        VMSTATE_END_OF_LIST()
    }
};

static void nvp1104_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(klass);

    k->event = nvp1104_event;
    k->send = nvp1104_send;
    k->recv = nvp1104_recv;
    device_class_set_props(dc, nvp1104_properties);
    device_class_set_legacy_reset(dc, nvp1104_reset);
    dc->vmsd = &vmstate_nvp1104;
}

static const TypeInfo nvp1104_info = {
    .name          = TYPE_NEXTCHIP_NVP1104,
    .parent        = TYPE_I2C_SLAVE,
    .instance_size = sizeof(Nvp1104State),
    .class_init    = nvp1104_class_init,
};

static void nvp1104_register_types(void)
{
    type_register_static(&nvp1104_info);
}

type_init(nvp1104_register_types)
