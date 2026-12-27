/*
 * DesignWare HDMI transmitter as Molchip's vou.ko uses it: byte registers
 *
 * A monitor is always there: hot plug detected, the PHY locked, and its EDID
 * behind the I2C master (0x7E00), eight bytes a read (0x7E04 bit 2 into
 * 0x7E20..27) as the driver takes them, or one (bit 0, into 0x7E03).
 * The other registers are storage.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "hw/display/edid.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_MC_HDMI "mc-hdmi"
OBJECT_DECLARE_SIMPLE_TYPE(McHdmiState, MC_HDMI)

#define HDMI_SIZE           0x10000

#define HDMI_DESIGN_ID      0x0000
#define HDMI_IH_FIRST       0x0100      /* interrupt status, write 1 clears */
#define HDMI_IH_I2CM        0x0105
#define HDMI_IH_PHY_I2CM    0x0108
#define HDMI_IH_LAST        0x0109
#define HDMI_PHY_STAT0      0x3004
#define HDMI_PHY_I2CM_OP    0x3026
#define HDMI_I2CM_SLAVE     0x7E00
#define HDMI_I2CM_ADDRESS   0x7E01
#define HDMI_I2CM_DATAI     0x7E03
#define HDMI_I2CM_OPERATION 0x7E04
#define HDMI_I2CM_BUF0      0x7E20

struct McHdmiState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    uint8_t regs[HDMI_SIZE];
    uint8_t edid[256];
    qemu_edid_info info;
};

static uint64_t mc_hdmi_read(void *opaque, hwaddr off, unsigned size)
{
    McHdmiState *s = opaque;

    /* receiver sense, hot plug, PLL lock */
    return off == HDMI_PHY_STAT0 ? 0xF3 : s->regs[off];
}

static void mc_hdmi_i2c(McHdmiState *s, uint8_t op)
{
    unsigned n = op & 0x0C ? 8 : 1, at = s->regs[HDMI_I2CM_ADDRESS];
    uint8_t *to = &s->regs[n == 8 ? HDMI_I2CM_BUF0 : HDMI_I2CM_DATAI];

    if (!(op & 0x0F)) {
        return;
    }
    if (s->regs[HDMI_I2CM_SLAVE] != 0x50) {
        s->regs[HDMI_IH_I2CM] |= 1;     /* no answer */
        return;
    }
    for (unsigned i = 0; i < n; i++) {
        to[i] = s->edid[(at + i) & 0xFF];
    }
    s->regs[HDMI_IH_I2CM] |= 2;
}

static void mc_hdmi_write(void *opaque, hwaddr off, uint64_t val,
                          unsigned size)
{
    McHdmiState *s = opaque;

    if (off < 4) {
        return;                         /* the design's IDs */
    }
    if (off >= HDMI_IH_FIRST && off <= HDMI_IH_LAST) {
        s->regs[off] &= ~val;
        return;
    }
    s->regs[off] = val;
    if (off == HDMI_I2CM_OPERATION) {
        mc_hdmi_i2c(s, val);
    } else if (off == HDMI_PHY_I2CM_OP) {
        s->regs[HDMI_IH_PHY_I2CM] |= 2;
    }
}

static const MemoryRegionOps mc_hdmi_ops = {
    .read = mc_hdmi_read,
    .write = mc_hdmi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

static void mc_hdmi_reset(DeviceState *dev)
{
    McHdmiState *s = MC_HDMI(dev);
    static const uint8_t id[4] = { 0x20, 0x1A, 0xA0, 0xC1 };

    memset(s->regs, 0, sizeof(s->regs));
    memcpy(&s->regs[HDMI_DESIGN_ID], id, sizeof(id));
}

static void mc_hdmi_realize(DeviceState *dev, Error **errp)
{
    McHdmiState *s = MC_HDMI(dev);

    qemu_edid_generate(s->edid, sizeof(s->edid), &s->info);
}

static void mc_hdmi_init(Object *obj)
{
    McHdmiState *s = MC_HDMI(obj);

    memory_region_init_io(&s->iomem, obj, &mc_hdmi_ops, s, TYPE_MC_HDMI,
                          HDMI_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
}

static const Property mc_hdmi_properties[] = {
    DEFINE_EDID_PROPERTIES(McHdmiState, info),
};

static const VMStateDescription vmstate_mc_hdmi = {
    .name = TYPE_MC_HDMI,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_ARRAY(regs, McHdmiState, HDMI_SIZE),
        VMSTATE_END_OF_LIST()
    },
};

static void mc_hdmi_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = mc_hdmi_realize;
    dc->vmsd = &vmstate_mc_hdmi;
    device_class_set_legacy_reset(dc, mc_hdmi_reset);
    device_class_set_props(dc, mc_hdmi_properties);
}

static const TypeInfo mc_hdmi_info = {
    .name = TYPE_MC_HDMI,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(McHdmiState),
    .instance_init = mc_hdmi_init,
    .class_init = mc_hdmi_class_init,
};

static void mc_hdmi_register_types(void)
{
    type_register_static(&mc_hdmi_info);
}

type_init(mc_hdmi_register_types)
