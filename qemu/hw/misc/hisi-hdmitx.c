/*
 * HiSilicon HDMI TX ("hisiv100" controller + PHY) of the Hi3536CV100 /
 * Hi3536DV100 (and Hi3521DV100 / Hi3531DV100) NVR SoCs
 *
 * Enough of the transmitter that the vendor HDMI v2 driver (U-Boot's
 * product/hiosd/hdmi/hdmi_v2, the SDK's hi_hdmi.ko) brings it up as on a
 * board with a monitor attached: the registers keep what is written, a
 * sink is plugged in (hot plug and receiver sense), the PHY reports its
 * PLL locked, and both DDC masters answer with the sink's EDID (a 1080p60
 * monitor that also lists 720p60) and SCDC registers. Nothing is
 * transmitted: what the monitor would show is hisi-vou's console.
 *
 * Controller, at 0x13000000 (hdmi_product_define.h):
 *   0x00000 tx_ctrl    TX_PWD_RST_CTRL ... the "PWD" DDC master:
 *           0x38 FIFO_RDATA, 0x3c FIFO_WDATA, 0x40 DATA_CNT (fifo count
 *           [4:0], bytes to transfer [17:8]), 0x44 SLAVE_CFG (address
 *           [7:0], offset [15:8], segment [23:16]), 0x48 MST_STATE (no_ack
 *           [0], in_prog [2], fifo empty [5], half [6], full [7]),
 *           0x4c MST_CMD (0..5 reads, 6/7 writes, 9 FIFO clear, 0xf
 *           abort), 0x50 MST_CLR; 0x68 DDC_MST_ARB_REQ, 0x6c ..._ACK
 *           (the CPU's grant follows its request); 0x100.. interrupt
 *           states, write 1 to clear
 *   0x00800 video path, 0x01000 audio path, 0x01800 TX, 0x02000 HDCP
 *   0x04000 tx_aon     0x4028 TX_AON_STATE (hotplug [0], rx sense [1]),
 *           0x4034 interrupt state; the AON DDC master at 0x4040..0x4060
 *           (the PWD one's registers 0x400c up, DDC_MAN_CTRL 0x405c with
 *           the SCL/SDA levels in [1:0])
 *   0x04800 CEC, 0x10000.. the MCU (storage)
 * PHY, at 0x13030000 (hdmi_platform.h BASE_ADDR_tx_dphy):
 *   0x60 APHY_STATUS0 rx sense [0], TX PLL lock [2]
 *   0x98 PLL_LOCK_STATUS clk_fb_exist [0], lock one-shot [19], lock [20]
 * Reset values are the register headers' INIT values.
 *
 * Every wait in the driver has a timeout, so a bare register file would
 * finish too -- after several seconds of DDC timeouts and with no EDID.
 *
 * Copyright (c) 2026 OpenIPC
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_HISI_HDMITX "hisi-hdmitx"
OBJECT_DECLARE_SIMPLE_TYPE(HisiHdmiTxState, HISI_HDMITX)

#define HDMI_CTRL_SIZE      0x20000
#define HDMI_PHY_SIZE       0x1000

/* the two DDC masters: register offsets from their FIFO_RDATA */
#define DDC_PWD             0x0038
#define DDC_AON             0x4044
#define DDC_RDATA           0x00
#define DDC_WDATA           0x04
#define DDC_CNT             0x08
#define DDC_SLAVE           0x0c
#define DDC_STATE           0x10
#define DDC_CMD             0x14
#define PWD_MST_CLR         0x0050
#define AON_DDC_MAN_CTRL    0x405c
#define AON_DDC_STATE_CLR   0x4060

#define DDC_ARB_REQ         0x0068
#define DDC_ARB_ACK         0x006c
#define AON_STATE           0x4028
#define AON_INTR_STATE      0x4034

#define PHY_APHY_STATUS0    0x60
#define PHY_PLL_LOCK_STATUS 0x98

#define DDC_FIFO_DEPTH      16
#define DDC_BUF             1024

#define EDID_ADDR           0xa0
#define SCDC_ADDR           0xa8

typedef struct HisiDdcMaster {
    uint8_t buf[DDC_BUF];
    uint32_t head, len;
    bool writing;
    uint8_t slave, offset;
    bool no_ack;
} HisiDdcMaster;

struct HisiHdmiTxState {
    SysBusDevice parent_obj;

    MemoryRegion ctrl;
    MemoryRegion phy;
    bool hotplug;

    HisiDdcMaster ddc[2];
    uint8_t edid[256];
    uint8_t scdc[256];
    uint32_t regs[HDMI_CTRL_SIZE / 4];
    uint32_t phyregs[HDMI_PHY_SIZE / 4];
};

static const struct { uint32_t off, val; } hdmi_ctrl_init[] = {
    { 0x10, 0x00000400 }, { 0x14, 0x00000020 }, { 0x18, 0x00249F00 },
    { 0x44, 0x000000A0 }, { 0x48, 0x00000020 }, { 0x64, 0x00000002 },
    { 0x804, 0x00638359 }, { 0x808, 0x000202E0 }, { 0x810, 0x0000620C },
    { 0x814, 0x0000F1EF }, { 0x844, 0x1F8DC1F8 }, { 0x848, 0x3FFFFFFF },
    { 0x84C, 0x0007805A }, { 0x850, 0x3C3FC3FC }, { 0x854, 0x21C87000 },
    { 0x858, 0x0008721C }, { 0x85C, 0x00087000 }, { 0x860, 0x21C0021C },
    { 0x864, 0x21C00000 }, { 0x868, 0x0000021C }, { 0x874, 0x0000021C },
    { 0x878, 0x21C00000 }, { 0x87C, 0x21C0021C }, { 0x880, 0x00087000 },
    { 0x884, 0x0008721C }, { 0x888, 0x21C87000 }, { 0x88C, 0x3C3FC3FC },
    { 0x8B8, 0x000000F0 }, { 0x8EC, 0x00000001 }, { 0x8F8, 0x00000001 },
    { 0x8FC, 0x00FFF000 }, { 0x900, 0x00FFF000 }, { 0x980, 0x00000008 },
    { 0x9A8, 0x00000088 },
    { 0x1000, 0x000E4001 }, { 0x1004, 0x00000B00 }, { 0x1008, 0x00904084 },
    { 0x1010, 0x0000000B }, { 0x1018, 0x00000001 }, { 0x1040, 0x00000005 },
    { 0x1044, 0x00001040 },
    { 0x1800, 0x00000004 }, { 0x1808, 0x000003FF }, { 0x180C, 0x000003F8 },
    { 0x1810, 0x00000408 }, { 0x1A64, 0x000FFFE0 },
    { 0x2014, 0x00000001 }, { 0x2020, 0x00000FE1 }, { 0x2080, 0x00000012 },
    { 0x2084, 0x107E007F }, { 0x20A0, 0x00000001 },
    { 0x4000, 0x07DF0912 }, { 0x4004, 0x00101010 }, { 0x4020, 0x00007CF1 },
    { 0x4024, 0x00090063 }, { 0x4040, 0x000004A0 }, { 0x4054, 0x00000020 },
    { 0x405C, 0x0000000C },
    { 0x4800, 0xA08014CC }, { 0x4808, 0x10060000 }, { 0x4814, 0x0000F823 },
};

static const struct { uint32_t off, val; } hdmi_phy_init[] = {
    { 0x00, 0xC0000000 }, { 0x04, 0x01C01001 }, { 0x50, 0x00003E00 },
    { 0x54, 0x01F07C1F }, { 0x5C, 0x00003440 }, { 0x64, 0x0017FFFF },
    { 0x68, 0x00C71C60 }, { 0x6C, 0x18180000 }, { 0x70, 0x00000618 },
    { 0x74, 0x0001B780 }, { 0x78, 0x60606060 }, { 0x8C, 0x0000C400 },
    { 0x94, 0x0288080F }, { 0xB0, 0x01640000 }, { 0xB4, 0x01C01001 },
    { 0xB8, 0x00074046 },
};

/* interrupt state registers: write 1 to clear */
static const uint32_t hdmi_w1c[] = {
    0x100, 0x104, 0x10c, 0x114, 0x11c, 0x124, 0x12c, AON_INTR_STATE,
};

/*
 * The sink: EDID 1.3, base block plus a CEA-861 extension. Preferred
 * 1920x1080p60, then 1280x720p60; the CEA block lists VICs 16, 4, 31,
 * 19, 2, 1 and carries the HDMI vendor block (physical address 1.0.0.0),
 * so the driver takes the sink for HDMI, not DVI. Checksums at realize.
 */
static const uint8_t hdmi_edid_base[128] = {
    0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00,
    0x44, 0xad, 0x36, 0x35, 0x00, 0x00, 0x00, 0x00,   /* "QEM", 0x3536 */
    0x01, 0x24, 0x01, 0x03,                           /* 2026, EDID 1.3 */
    0x80, 0x35, 0x1e, 0x78, 0x0a,                     /* digital, 53x30cm */
    0xee, 0x91, 0xa3, 0x54, 0x4c, 0x99, 0x26, 0x0f, 0x50, 0x54,
    0x21, 0x08, 0x00,                                 /* 640x480, 800x600,
                                                         1024x768 @60 */
    0x81, 0xc0, 0xd1, 0xc0, 0x01, 0x01, 0x01, 0x01,   /* 1280x720, 1920x1080 */
    0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
    /* 1920x1080p60, 148.5 MHz */
    0x02, 0x3a, 0x80, 0x18, 0x71, 0x38, 0x2d, 0x40, 0x58, 0x2c,
    0x45, 0x00, 0x13, 0x2b, 0x21, 0x00, 0x00, 0x1e,
    /* 1280x720p60, 74.25 MHz */
    0x01, 0x1d, 0x00, 0x72, 0x51, 0xd0, 0x1e, 0x20, 0x6e, 0x28,
    0x55, 0x00, 0x13, 0x2b, 0x21, 0x00, 0x00, 0x1e,
    /* range limits: 50-75 Hz, 30-80 kHz, 170 MHz */
    0x00, 0x00, 0x00, 0xfd, 0x00, 0x32, 0x4b, 0x1e, 0x50, 0x11,
    0x00, 0x0a, 0x20, 0x20, 0x20, 0x20, 0x20, 0x20,
    /* name */
    0x00, 0x00, 0x00, 0xfc, 0x00, 'Q', 'E', 'M', 'U', ' ', 'H', 'D', 'M',
    'I', 0x0a, 0x20, 0x20, 0x20,
    0x01, 0x00,                                       /* 1 extension, sum */
};

static const uint8_t hdmi_edid_cea[] = {
    0x02, 0x03, 0x19, 0x71,
    0x46, 0x90, 0x04, 0x1f, 0x13, 0x02, 0x01,         /* video: VIC 16* ... */
    0x23, 0x09, 0x07, 0x07,                           /* audio: LPCM 2ch */
    0x83, 0x01, 0x00, 0x00,                           /* speakers: FL/FR */
    0x65, 0x03, 0x0c, 0x00, 0x10, 0x00,               /* HDMI VSDB, 1.0.0.0 */
    /* 1280x720p60 */
    0x01, 0x1d, 0x00, 0x72, 0x51, 0xd0, 0x1e, 0x20, 0x6e, 0x28,
    0x55, 0x00, 0x13, 0x2b, 0x21, 0x00, 0x00, 0x1e,
};

static void hdmi_build_edid(HisiHdmiTxState *s)
{
    int i, b;

    memset(s->edid, 0, sizeof(s->edid));
    memcpy(s->edid, hdmi_edid_base, sizeof(hdmi_edid_base));
    memcpy(s->edid + 128, hdmi_edid_cea, sizeof(hdmi_edid_cea));
    for (b = 0; b < 2; b++) {
        uint8_t sum = 0;

        for (i = 0; i < 127; i++) {
            sum += s->edid[b * 128 + i];
        }
        s->edid[b * 128 + 127] = -sum;
    }
}

static uint8_t hdmi_sink_read(HisiHdmiTxState *s, uint8_t slave,
                              uint32_t addr)
{
    if (slave == EDID_ADDR) {
        return addr < sizeof(s->edid) ? s->edid[addr] : 0xff;
    }
    return s->scdc[addr & 0xff];
}

static void hdmi_sink_write(HisiHdmiTxState *s, uint8_t slave, uint8_t addr,
                            uint8_t v)
{
    if (slave != SCDC_ADDR) {
        return;                             /* the EDID is ROM */
    }
    switch (addr) {
    case 0x01:                              /* sink version: read only */
    case 0x21:
    case 0x40 ... 0x5f:                     /* status */
        return;
    case 0x20:                              /* TMDS config: scrambling */
        s->scdc[0x21] = v & 1;
        break;
    }
    s->scdc[addr] = v;
}

static uint32_t ddc_base(int m)
{
    return m ? DDC_AON : DDC_PWD;
}

static void ddc_cmd(HisiHdmiTxState *s, int m, uint32_t cmd)
{
    HisiDdcMaster *d = &s->ddc[m];
    uint32_t b = ddc_base(m);
    uint32_t cfg = s->regs[(b + DDC_SLAVE) / 4];
    uint32_t count = (s->regs[(b + DDC_CNT) / 4] >> 8) & 0x3ff;
    uint8_t slave = cfg & 0xfe, offset = cfg >> 8, seg = cfg >> 16;
    uint32_t start, i;

    d->head = d->len = 0;
    d->writing = false;
    cmd &= 0xf;
    if (cmd > 7) {                          /* FIFO clear, abort, SCL drive */
        return;
    }
    if (slave != EDID_ADDR && slave != SCDC_ADDR) {
        d->no_ack = true;                   /* HDCP and others: no one */
        return;
    }
    d->slave = slave;
    d->offset = offset;
    if (cmd >= 6) {
        d->writing = true;
        return;
    }
    start = offset + ((cmd == 4 || cmd == 5) ? seg * 256 : 0);
    for (i = 0; i < count && i < DDC_BUF; i++) {
        d->buf[i] = hdmi_sink_read(s, slave, start + i);
    }
    d->len = i;
}

static uint32_t ddc_state(HisiHdmiTxState *s, int m)
{
    HisiDdcMaster *d = &s->ddc[m];
    uint32_t st = d->no_ack ? 1 : 0;

    if (!d->len) {
        st |= 1 << 5;
    }
    if (d->len >= DDC_FIFO_DEPTH / 2) {
        st |= 1 << 6;
    }
    if (d->len >= DDC_FIFO_DEPTH) {
        st |= 1 << 7;
    }
    return st;
}

/* a DDC master's register, or -1 when the offset is not one */
static int ddc_reg(hwaddr addr, int *m)
{
    for (*m = 0; *m < 2; (*m)++) {
        uint32_t b = ddc_base(*m);

        if (addr >= b && addr <= b + DDC_CMD) {
            return addr - b;
        }
    }
    return -1;
}

static uint64_t hdmi_ctrl_read(void *opaque, hwaddr addr, unsigned size)
{
    HisiHdmiTxState *s = HISI_HDMITX(opaque);
    int m, r;

    addr &= ~3;
    r = ddc_reg(addr, &m);
    if (r >= 0) {
        HisiDdcMaster *d = &s->ddc[m];

        switch (r) {
        case DDC_RDATA:
            if (d->len) {
                uint8_t v = d->buf[d->head++];

                d->len--;
                return v;
            }
            return 0;
        case DDC_CNT:
            return (s->regs[addr / 4] & ~0x1f) |
                   MIN(d->len, DDC_FIFO_DEPTH);
        case DDC_STATE:
            return ddc_state(s, m);
        }
    }
    switch (addr) {
    case DDC_ARB_ACK:
        return s->regs[DDC_ARB_REQ / 4] & 1;
    case AON_STATE:
        return s->hotplug ? 3 : 0;
    case AON_DDC_MAN_CTRL:
        return (s->regs[addr / 4] & 0xc) | 3;   /* SCL, SDA high */
    }
    return s->regs[addr / 4];
}

static void hdmi_ctrl_write(void *opaque, hwaddr addr, uint64_t val,
                            unsigned size)
{
    HisiHdmiTxState *s = HISI_HDMITX(opaque);
    int m, r, i;

    addr &= ~3;
    for (i = 0; i < ARRAY_SIZE(hdmi_w1c); i++) {
        if (addr == hdmi_w1c[i]) {
            s->regs[addr / 4] &= ~val;
            return;
        }
    }
    if (addr == PWD_MST_CLR || addr == AON_DDC_STATE_CLR) {
        if (val & 2) {
            s->ddc[addr == AON_DDC_STATE_CLR].no_ack = false;
        }
        return;
    }
    r = ddc_reg(addr, &m);
    if (r == DDC_WDATA) {
        HisiDdcMaster *d = &s->ddc[m];

        if (d->writing) {
            hdmi_sink_write(s, d->slave, d->offset++, val);
        }
        return;
    }
    s->regs[addr / 4] = val;
    if (r == DDC_CMD) {
        ddc_cmd(s, m, val);
    }
}

static uint64_t hdmi_phy_read(void *opaque, hwaddr addr, unsigned size)
{
    HisiHdmiTxState *s = HISI_HDMITX(opaque);

    addr &= ~3;
    switch (addr) {
    case PHY_APHY_STATUS0:
        return (s->hotplug ? 1 : 0) | 4;    /* rx sense, PLL lock */
    case PHY_PLL_LOCK_STATUS:
        return s->phyregs[addr / 4] | (1 << 20) | (1 << 19) | 1;
    }
    return s->phyregs[addr / 4];
}

static void hdmi_phy_write(void *opaque, hwaddr addr, uint64_t val,
                           unsigned size)
{
    HisiHdmiTxState *s = HISI_HDMITX(opaque);

    s->phyregs[(addr & ~3) / 4] = val;
}

static const MemoryRegionOps hdmi_ctrl_ops = {
    .read = hdmi_ctrl_read,
    .write = hdmi_ctrl_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static const MemoryRegionOps hdmi_phy_ops = {
    .read = hdmi_phy_read,
    .write = hdmi_phy_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void hdmi_reset(DeviceState *dev)
{
    HisiHdmiTxState *s = HISI_HDMITX(dev);
    int i;

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->phyregs, 0, sizeof(s->phyregs));
    memset(s->ddc, 0, sizeof(s->ddc));
    for (i = 0; i < ARRAY_SIZE(hdmi_ctrl_init); i++) {
        s->regs[hdmi_ctrl_init[i].off / 4] = hdmi_ctrl_init[i].val;
    }
    for (i = 0; i < ARRAY_SIZE(hdmi_phy_init); i++) {
        s->phyregs[hdmi_phy_init[i].off / 4] = hdmi_phy_init[i].val;
    }
    if (s->hotplug) {
        s->regs[AON_INTR_STATE / 4] = 1;    /* the plug-in event */
    }
    memset(s->scdc, 0, sizeof(s->scdc));
    s->scdc[0x01] = 1;                      /* sink version */
    s->scdc[0x40] = 0x0f;                   /* clock detected, ch0-2 locked */
}

static void hdmi_realize(DeviceState *dev, Error **errp)
{
    hdmi_build_edid(HISI_HDMITX(dev));
}

static void hdmi_init(Object *obj)
{
    HisiHdmiTxState *s = HISI_HDMITX(obj);

    memory_region_init_io(&s->ctrl, obj, &hdmi_ctrl_ops, s,
                          "hisi-hdmitx.ctrl", HDMI_CTRL_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->ctrl);
    memory_region_init_io(&s->phy, obj, &hdmi_phy_ops, s,
                          "hisi-hdmitx.phy", HDMI_PHY_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->phy);
}

static const Property hdmi_properties[] = {
    DEFINE_PROP_BOOL("hotplug", HisiHdmiTxState, hotplug, true),
};

static const VMStateDescription vmstate_ddc = {
    .name = "hisi-hdmitx-ddc",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_ARRAY(buf, HisiDdcMaster, DDC_BUF),
        VMSTATE_UINT32(head, HisiDdcMaster),
        VMSTATE_UINT32(len, HisiDdcMaster),
        VMSTATE_BOOL(writing, HisiDdcMaster),
        VMSTATE_UINT8(slave, HisiDdcMaster),
        VMSTATE_UINT8(offset, HisiDdcMaster),
        VMSTATE_BOOL(no_ack, HisiDdcMaster),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_hdmi = {
    .name = TYPE_HISI_HDMITX,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, HisiHdmiTxState, HDMI_CTRL_SIZE / 4),
        VMSTATE_UINT32_ARRAY(phyregs, HisiHdmiTxState, HDMI_PHY_SIZE / 4),
        VMSTATE_UINT8_ARRAY(scdc, HisiHdmiTxState, 256),
        VMSTATE_STRUCT_ARRAY(ddc, HisiHdmiTxState, 2, 1, vmstate_ddc,
                             HisiDdcMaster),
        VMSTATE_END_OF_LIST()
    }
};

static void hdmi_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = hdmi_realize;
    device_class_set_legacy_reset(dc, hdmi_reset);
    device_class_set_props(dc, hdmi_properties);
    dc->vmsd = &vmstate_hdmi;
}

static const TypeInfo hdmi_types[] = {
    {
        .name           = TYPE_HISI_HDMITX,
        .parent         = TYPE_SYS_BUS_DEVICE,
        .instance_size  = sizeof(HisiHdmiTxState),
        .instance_init  = hdmi_init,
        .class_init     = hdmi_class_init,
    },
};

DEFINE_TYPES(hdmi_types)
