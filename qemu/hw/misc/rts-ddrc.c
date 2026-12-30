/*
 * Realtek RTS3903 DDR controller (0x18010000) and PHY (0x18080000), as far
 * as U-Boot's DDR initialisation sees them: registers that read back what
 * was written, with every calibration done at once.
 *
 * The waits are those of board/realtek/rts3903/bsp_init.S in the vendor's
 * U-Boot: PCTL_CCR bit 0 (training done), PCTL_CSR (the state asked for),
 * the PHY's ZCTRL_STATUS bit 31 and RZCTRL_STATUS bit 0.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/sysbus.h"

#define TYPE_RTS_DDRC "rts-ddrc"
OBJECT_DECLARE_SIMPLE_TYPE(RtsDdrcState, RTS_DDRC)

#define PCTL_CCR            0x000
#define PHY_ZCTRL_STATUS    0x220
#define PHY_RZCTRL_STATUS   0x388

struct RtsDdrcState {
    SysBusDevice parent_obj;

    MemoryRegion pctl_iomem, phy_iomem;
    uint32_t pctl[0x100 / 4];
    uint32_t phy[0x1000 / 4];
};

static uint64_t pctl_read(void *opaque, hwaddr addr, unsigned size)
{
    RtsDdrcState *s = opaque;

    return s->pctl[addr / 4] | (addr == PCTL_CCR ? 1 : 0);
}

static void pctl_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    RtsDdrcState *s = opaque;

    s->pctl[addr / 4] = val;
}

static uint64_t phy_read(void *opaque, hwaddr addr, unsigned size)
{
    RtsDdrcState *s = opaque;

    switch (addr) {
    case PHY_ZCTRL_STATUS:
        return 0x80000000;
    case PHY_RZCTRL_STATUS:
        return 1;
    default:
        return s->phy[addr / 4];
    }
}

static void phy_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    RtsDdrcState *s = opaque;

    s->phy[addr / 4] = val;
}

static const MemoryRegionOps pctl_ops = {
    .read = pctl_read,
    .write = pctl_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static const MemoryRegionOps phy_ops = {
    .read = phy_read,
    .write = phy_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void rts_ddrc_reset(DeviceState *dev)
{
    RtsDdrcState *s = RTS_DDRC(dev);

    memset(s->pctl, 0, sizeof(s->pctl));
    memset(s->phy, 0, sizeof(s->phy));
}

static void rts_ddrc_realize(DeviceState *dev, Error **errp)
{
    RtsDdrcState *s = RTS_DDRC(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

    memory_region_init_io(&s->pctl_iomem, OBJECT(s), &pctl_ops, s,
                          "rts-ddrc", sizeof(s->pctl));
    memory_region_init_io(&s->phy_iomem, OBJECT(s), &phy_ops, s,
                          "rts-ddrphy", sizeof(s->phy));
    sysbus_init_mmio(sbd, &s->pctl_iomem);
    sysbus_init_mmio(sbd, &s->phy_iomem);
}

static void rts_ddrc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = rts_ddrc_realize;
    device_class_set_legacy_reset(dc, rts_ddrc_reset);
}

static const TypeInfo rts_ddrc_info = {
    .name = TYPE_RTS_DDRC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RtsDdrcState),
    .class_init = rts_ddrc_class_init,
};

static void rts_ddrc_register(void)
{
    type_register_static(&rts_ddrc_info);
}

type_init(rts_ddrc_register)
