/*
 * Ingenic A1 Ethernet: Synopsys DWC XGMAC 2.x.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "hw/net/mii.h"
#include "migration/vmstate.h"
#include "net/net.h"
#include "net/eth.h"
#include "qom/object.h"
#include "system/dma.h"
#include "system/address-spaces.h"
#include <zlib.h>

#define TYPE_INGENIC_XGMAC "ingenic-xgmac"
OBJECT_DECLARE_SIMPLE_TYPE(IngenicXgmacState, INGENIC_XGMAC)

#define XGMAC_SIZE          0x4000

#define MAC_TX_CONFIG       0x0000
#define TX_CONFIG_TE        (1u << 0)
#define MAC_RX_CONFIG       0x0004
#define RX_CONFIG_RE        (1u << 0)
#define RX_CONFIG_ACS       (1u << 1)
#define RX_CONFIG_CST       (1u << 2)
#define MAC_PACKET_FILTER   0x0008
#define PF_PR               (1u << 0)
#define PF_PM               (1u << 4)
#define PF_RA               (1u << 31)
#define MAC_INT_STATUS      0x00B0
#define MAC_VERSION         0x0110
#define MAC_HW_FEATURE0     0x011C
#define MAC_HW_FEATURE1     0x0120
#define MAC_HW_FEATURE2     0x0124
#define MAC_HW_FEATURE3     0x0128
#define MAC_MDIO_ADDR       0x0200
#define MAC_MDIO_DATA       0x0204
#define MDIO_BUSY           (1u << 22)
#define MDIO_CMD_WRITE      1
#define MDIO_CMD_READ       3
#define MAC_ADDR0_HIGH      0x0300
#define MAC_ADDR0_LOW       0x0304

#define MTL_QINT_STATUS     0x1174

#define DMA_MODE            0x3000
#define DMA_MODE_SWR        (1u << 0)
#define DMA_CH_TX_CONTROL   0x3104
#define DMA_CH_RX_CONTROL   0x3108
#define DMA_TXST            (1u << 0)
#define DMA_RXST            (1u << 0)
#define DMA_CH_TXDESC_HI    0x3110
#define DMA_CH_TXDESC_LO    0x3114
#define DMA_CH_RXDESC_HI    0x3118
#define DMA_CH_RXDESC_LO    0x311C
#define DMA_CH_TX_TAIL      0x3124
#define DMA_CH_RX_TAIL      0x312C
#define DMA_CH_TX_RING_LEN  0x3130
#define DMA_CH_RX_RING_LEN  0x3134
#define DMA_CH_INT_EN       0x3138
#define DMA_CH_STATUS       0x3160
#define CH_TI               (1u << 0)
#define CH_TBU              (1u << 2)
#define CH_RI               (1u << 6)
#define CH_RBU              (1u << 7)
#define CH_AIS              (1u << 14)
#define CH_NIS              (1u << 15)

#define TDES2_B1L           0x3fffu
#define TDES2_IOC           (1u << 31)
#define TDES3_OWN           (1u << 31)
#define TDES3_FD            (1u << 29)
#define TDES3_LD            (1u << 28)
#define RDES3_OWN           (1u << 31)
#define RDES3_FD            (1u << 29)
#define RDES3_LD            (1u << 28)
#define RDES3_PL            0x3fffu

#define FRAME_MAX           9018

struct IngenicXgmacState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    NICState *nic;
    NICConf conf;

    uint32_t regs[XGMAC_SIZE / 4];
    uint32_t tx_cur, rx_cur;            /* descriptor indices */
    uint16_t phy[32];
    uint8_t txbuf[FRAME_MAX];
    uint32_t txlen;

    uint32_t version;
    uint32_t phy_addr;
    uint32_t phy_id;
};

static uint32_t *xgmac_reg(IngenicXgmacState *s, hwaddr off)
{
    return &s->regs[off >> 2];
}

static void xgmac_update_irq(IngenicXgmacState *s)
{
    uint32_t st = *xgmac_reg(s, DMA_CH_STATUS);
    uint32_t en = *xgmac_reg(s, DMA_CH_INT_EN);

    qemu_set_irq(s->irq, !!(st & en & (CH_TI | CH_TBU | CH_RI | CH_RBU)));
}

static void xgmac_raise(IngenicXgmacState *s, uint32_t bits)
{
    uint32_t *st = xgmac_reg(s, DMA_CH_STATUS);

    *st |= bits;
    if (bits & (CH_TBU | CH_RBU)) {
        *st |= CH_AIS;
    }
    if (bits & (CH_TI | CH_RI)) {
        *st |= CH_NIS;
    }
    xgmac_update_irq(s);
}

/* --- the PHY ------------------------------------------------------------ */

static void xgmac_phy_reset(IngenicXgmacState *s)
{
    memset(s->phy, 0, sizeof(s->phy));
    s->phy[MII_BMCR] = MII_BMCR_AUTOEN | MII_BMCR_SPEED100 | MII_BMCR_FD;
    s->phy[MII_BMSR] = MII_BMSR_100TX_FD | MII_BMSR_100TX_HD |
                       MII_BMSR_10T_FD | MII_BMSR_10T_HD | MII_BMSR_MFPS |
                       MII_BMSR_AN_COMP | MII_BMSR_AUTONEG |
                       MII_BMSR_LINK_ST | MII_BMSR_EXTCAP;
    s->phy[MII_PHYID1] = s->phy_id >> 16;
    s->phy[MII_PHYID2] = s->phy_id & 0xffff;
    s->phy[MII_ANAR] = MII_ANAR_TXFD | MII_ANAR_TX | MII_ANAR_10FD |
                       MII_ANAR_10 | MII_ANAR_CSMACD;
    s->phy[MII_ANLPAR] = MII_ANLPAR_ACK | MII_ANLPAR_TXFD | MII_ANLPAR_TX |
                         MII_ANLPAR_10FD | MII_ANLPAR_10 | MII_ANLPAR_CSMACD;
}

static void xgmac_mdio(IngenicXgmacState *s, uint32_t data)
{
    uint32_t addr = *xgmac_reg(s, MAC_MDIO_ADDR);
    int pa = extract32(addr, 16, 5), ra = extract32(addr, 0, 5);
    int cmd = extract32(data, 16, 2);
    uint32_t *d = xgmac_reg(s, MAC_MDIO_DATA);

    *d = data & ~MDIO_BUSY;
    if (!(data & MDIO_BUSY)) {
        return;
    }
    if (pa != s->phy_addr) {
        if (cmd == MDIO_CMD_READ) {
            *d = (*d & ~0xffffu) | 0xffff;
        }
        return;
    }
    if (cmd == MDIO_CMD_READ) {
        *d = (*d & ~0xffffu) | s->phy[ra];
        return;
    }
    if (cmd != MDIO_CMD_WRITE) {
        return;
    }
    switch (ra) {
    case MII_BMCR:
        if (data & MII_BMCR_RESET) {
            xgmac_phy_reset(s);
        } else {
            s->phy[MII_BMCR] = data & ~(MII_BMCR_RESET | MII_BMCR_ANRESTART);
        }
        break;
    case MII_BMSR:
    case MII_PHYID1:
    case MII_PHYID2:
    case MII_ANLPAR:
        break;
    default:
        s->phy[ra] = data & 0xffff;
        break;
    }
}

/* --- DMA ---------------------------------------------------------------- */

static hwaddr xgmac_desc(IngenicXgmacState *s, bool rx, uint32_t i)
{
    hwaddr base = *xgmac_reg(s, rx ? DMA_CH_RXDESC_LO : DMA_CH_TXDESC_LO);

    return base + (hwaddr)i * 16;
}

static uint32_t xgmac_ring_len(IngenicXgmacState *s, bool rx)
{
    return (*xgmac_reg(s, rx ? DMA_CH_RX_RING_LEN : DMA_CH_TX_RING_LEN) &
            0x3ff) + 1;
}

static void xgmac_tx(IngenicXgmacState *s)
{
    uint32_t n = xgmac_ring_len(s, false), budget = n;
    uint32_t d[4];

    if (!(*xgmac_reg(s, DMA_CH_TX_CONTROL) & DMA_TXST) ||
        !(*xgmac_reg(s, MAC_TX_CONFIG) & TX_CONFIG_TE)) {
        return;
    }
    while (budget--) {
        hwaddr a = xgmac_desc(s, false, s->tx_cur);
        uint32_t len;

        dma_memory_read(&address_space_memory, a, d, sizeof(d),
                        MEMTXATTRS_UNSPECIFIED);
        if (!(le32_to_cpu(d[3]) & TDES3_OWN)) {
            xgmac_raise(s, CH_TBU);
            return;
        }
        if (le32_to_cpu(d[3]) & TDES3_FD) {
            s->txlen = 0;
        }
        len = le32_to_cpu(d[2]) & TDES2_B1L;
        len = MIN(len, FRAME_MAX - s->txlen);
        dma_memory_read(&address_space_memory, le32_to_cpu(d[0]),
                        s->txbuf + s->txlen, len, MEMTXATTRS_UNSPECIFIED);
        s->txlen += len;
        if (le32_to_cpu(d[3]) & TDES3_LD) {
            qemu_send_packet(qemu_get_queue(s->nic), s->txbuf, s->txlen);
            s->txlen = 0;
        }
        d[3] = cpu_to_le32(le32_to_cpu(d[3]) & ~TDES3_OWN);
        dma_memory_write(&address_space_memory, a + 12, &d[3], 4,
                         MEMTXATTRS_UNSPECIFIED);
        if (le32_to_cpu(d[2]) & TDES2_IOC) {
            xgmac_raise(s, CH_TI);
        }
        s->tx_cur = (s->tx_cur + 1) % n;
    }
}

static bool xgmac_rx_ready(IngenicXgmacState *s)
{
    return (*xgmac_reg(s, DMA_CH_RX_CONTROL) & DMA_RXST) &&
           (*xgmac_reg(s, MAC_RX_CONFIG) & RX_CONFIG_RE);
}

static bool xgmac_can_receive(NetClientState *nc)
{
    IngenicXgmacState *s = qemu_get_nic_opaque(nc);
    uint32_t d3;

    if (!xgmac_rx_ready(s)) {
        return false;
    }
    dma_memory_read(&address_space_memory,
                    xgmac_desc(s, true, s->rx_cur) + 12, &d3, 4,
                    MEMTXATTRS_UNSPECIFIED);
    return le32_to_cpu(d3) & RDES3_OWN;
}

static bool xgmac_filter(IngenicXgmacState *s, const uint8_t *da)
{
    uint32_t pf = *xgmac_reg(s, MAC_PACKET_FILTER);
    uint32_t hi = *xgmac_reg(s, MAC_ADDR0_HIGH);
    uint32_t lo = *xgmac_reg(s, MAC_ADDR0_LOW);
    uint8_t mac[6] = { lo, lo >> 8, lo >> 16, lo >> 24, hi, hi >> 8 };

    if (pf & (PF_PR | PF_RA)) {
        return true;
    }
    if (da[0] & 1) {
        return true;        /* broadcast, and multicast (hash or PM) */
    }
    return !memcmp(da, mac, 6);
}

static ssize_t xgmac_receive(NetClientState *nc, const uint8_t *buf,
                             size_t size)
{
    IngenicXgmacState *s = qemu_get_nic_opaque(nc);
    uint32_t rbsz = extract32(*xgmac_reg(s, DMA_CH_RX_CONTROL), 1, 14);
    uint32_t n = xgmac_ring_len(s, true);
    uint8_t frame[FRAME_MAX + 4];
    size_t len, done = 0;
    bool strip;

    if (!xgmac_rx_ready(s)) {
        return -1;
    }
    if (size < 6 || !xgmac_filter(s, buf)) {
        return size;
    }
    len = MIN(size, FRAME_MAX);
    memcpy(frame, buf, len);
    if (len < 60) {
        memset(frame + len, 0, 60 - len);
        len = 60;
    }
    strip = *xgmac_reg(s, MAC_RX_CONFIG) & (RX_CONFIG_ACS | RX_CONFIG_CST);
    if (!strip) {
        stl_le_p(frame + len, crc32(0, frame, len));
        len += 4;
    }
    if (!rbsz) {
        rbsz = 1536;
    }
    while (done < len) {
        hwaddr a = xgmac_desc(s, true, s->rx_cur);
        uint32_t d[4], chunk = MIN(rbsz, len - done), d3;

        dma_memory_read(&address_space_memory, a, d, sizeof(d),
                        MEMTXATTRS_UNSPECIFIED);
        if (!(le32_to_cpu(d[3]) & RDES3_OWN)) {
            xgmac_raise(s, CH_RBU);
            return done ? size : 0;
        }
        dma_memory_write(&address_space_memory, le32_to_cpu(d[0]),
                         frame + done, chunk, MEMTXATTRS_UNSPECIFIED);
        d3 = done == 0 ? RDES3_FD : 0;
        done += chunk;
        if (done == len) {
            d3 |= RDES3_LD | (len & RDES3_PL);
        }
        d[3] = cpu_to_le32(d3);
        dma_memory_write(&address_space_memory, a + 12, &d[3], 4,
                         MEMTXATTRS_UNSPECIFIED);
        s->rx_cur = (s->rx_cur + 1) % n;
    }
    xgmac_raise(s, CH_RI);
    return size;
}

/* --- registers ---------------------------------------------------------- */

static void xgmac_dma_reset(IngenicXgmacState *s)
{
    hwaddr off;

    for (off = DMA_MODE; off < XGMAC_SIZE; off += 4) {
        *xgmac_reg(s, off) = 0;
    }
    s->tx_cur = s->rx_cur = 0;
    s->txlen = 0;
    xgmac_update_irq(s);
}

static uint64_t xgmac_read(void *opaque, hwaddr off, unsigned size)
{
    IngenicXgmacState *s = opaque;

    if (off >= XGMAC_SIZE) {
        return 0;
    }
    switch (off) {
    case MAC_VERSION:
        return s->version;
    case MAC_HW_FEATURE0:
        return 1u << 1;                         /* GMIISEL, nothing else */
    case MAC_HW_FEATURE1:
        return (3u << 6) | 3u;                  /* 1 KiB FIFOs, 32-bit */
    case MAC_HW_FEATURE2:
        return 0;                               /* one channel, one queue */
    case MAC_HW_FEATURE3:
    case MAC_INT_STATUS:
    case MTL_QINT_STATUS:
        return 0;
    default:
        return *xgmac_reg(s, off);
    }
}

static void xgmac_write(void *opaque, hwaddr off, uint64_t val,
                        unsigned size)
{
    IngenicXgmacState *s = opaque;
    uint32_t *r;

    if (off >= XGMAC_SIZE) {
        return;
    }
    r = xgmac_reg(s, off);
    switch (off) {
    case MAC_VERSION:
    case MAC_HW_FEATURE0 ... MAC_HW_FEATURE3:
        break;
    case MAC_MDIO_DATA:
        xgmac_mdio(s, val);
        break;
    case DMA_MODE:
        if (val & DMA_MODE_SWR) {
            xgmac_dma_reset(s);
            *r = val & ~DMA_MODE_SWR;
        } else {
            *r = val;
        }
        break;
    case DMA_CH_TXDESC_LO:
        *r = val;
        s->tx_cur = 0;
        break;
    case DMA_CH_RXDESC_LO:
        *r = val;
        s->rx_cur = 0;
        break;
    case DMA_CH_STATUS:
        *r &= ~val;
        if (!(*r & (CH_TBU | CH_RBU))) {
            *r &= ~CH_AIS;
        }
        if (!(*r & (CH_TI | CH_RI))) {
            *r &= ~CH_NIS;
        }
        xgmac_update_irq(s);
        break;
    case DMA_CH_INT_EN:
        *r = val;
        xgmac_update_irq(s);
        break;
    case DMA_CH_TX_TAIL:
    case DMA_CH_TX_CONTROL:
    case MAC_TX_CONFIG:
        *r = val;
        xgmac_tx(s);
        break;
    case DMA_CH_RX_TAIL:
    case DMA_CH_RX_CONTROL:
    case MAC_RX_CONFIG:
        *r = val;
        if (xgmac_rx_ready(s)) {
            qemu_flush_queued_packets(qemu_get_queue(s->nic));
        }
        break;
    default:
        *r = val;
        break;
    }
}

static const MemoryRegionOps xgmac_ops = {
    .read = xgmac_read,
    .write = xgmac_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static NetClientInfo xgmac_net_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .can_receive = xgmac_can_receive,
    .receive = xgmac_receive,
};

static void xgmac_reset(DeviceState *dev)
{
    IngenicXgmacState *s = INGENIC_XGMAC(dev);
    const uint8_t *m = s->conf.macaddr.a;

    memset(s->regs, 0, sizeof(s->regs));
    *xgmac_reg(s, MAC_ADDR0_HIGH) = m[4] | (m[5] << 8) | (1u << 31);
    *xgmac_reg(s, MAC_ADDR0_LOW) = m[0] | (m[1] << 8) | (m[2] << 16) |
                                   ((uint32_t)m[3] << 24);
    s->tx_cur = s->rx_cur = 0;
    s->txlen = 0;
    xgmac_phy_reset(s);
    xgmac_update_irq(s);
}

static void xgmac_realize(DeviceState *dev, Error **errp)
{
    IngenicXgmacState *s = INGENIC_XGMAC(dev);

    memory_region_init_io(&s->iomem, OBJECT(s), &xgmac_ops, s,
                          TYPE_INGENIC_XGMAC, 0x10000);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->irq);
    qemu_macaddr_default_if_unset(&s->conf.macaddr);
    s->nic = qemu_new_nic(&xgmac_net_info, &s->conf,
                          object_get_typename(OBJECT(dev)), dev->id,
                          &dev->mem_reentrancy_guard, s);
    qemu_format_nic_info_str(qemu_get_queue(s->nic), s->conf.macaddr.a);
}

static const Property xgmac_props[] = {
    DEFINE_NIC_PROPERTIES(IngenicXgmacState, conf),
    DEFINE_PROP_UINT32("version", IngenicXgmacState, version, 0x7621),
    DEFINE_PROP_UINT32("phy-addr", IngenicXgmacState, phy_addr, 0),
    DEFINE_PROP_UINT32("phy-id", IngenicXgmacState, phy_id, 0x02430c54),
};

static const VMStateDescription vmstate_xgmac = {
    .name = TYPE_INGENIC_XGMAC,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, IngenicXgmacState, XGMAC_SIZE / 4),
        VMSTATE_UINT32(tx_cur, IngenicXgmacState),
        VMSTATE_UINT32(rx_cur, IngenicXgmacState),
        VMSTATE_UINT16_ARRAY(phy, IngenicXgmacState, 32),
        VMSTATE_UINT32(txlen, IngenicXgmacState),
        VMSTATE_UINT8_ARRAY(txbuf, IngenicXgmacState, FRAME_MAX),
        VMSTATE_END_OF_LIST()
    }
};

static void xgmac_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = xgmac_realize;
    device_class_set_legacy_reset(dc, xgmac_reset);
    device_class_set_props(dc, xgmac_props);
    dc->vmsd = &vmstate_xgmac;
    set_bit(DEVICE_CATEGORY_NETWORK, dc->categories);
}

static const TypeInfo xgmac_info = {
    .name = TYPE_INGENIC_XGMAC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(IngenicXgmacState),
    .class_init = xgmac_class_init,
};

static void xgmac_register_types(void)
{
    type_register_static(&xgmac_info);
}

type_init(xgmac_register_types)
