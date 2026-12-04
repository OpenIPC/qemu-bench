/*
 * HiSilicon Hi3520 V100 Ethernet MAC ("H2GMAC", 0x10090000, VIC source
 * 14), as the master's h2gether.ko drives it (h2gmac_net_xmit,
 * h2gmac_hw_tryup, h2gmac_skb_feed_hw, h2gmac_net_isr, h2gmac_mdio_*).
 * Register map from the Hi3520 datasheet, chapter 5; the MAC core and
 * the MDIO block are those of the later hisi-gmac.c.
 *
 * No descriptors: two address FIFOs and a length header in memory.
 *   0x480  RX: push a buffer address.  Each frame received takes the
 *          oldest one: the frame (no FCS) goes at address + 2, then the
 *          u16 at address + 0 becomes 0x8000 | length; that bit is the
 *          driver's only sign the buffer is done (it zeroes the u16 before
 *          posting and walks its buffers in posting order).
 *   0x400  TX: the frame's length; 0x580 its address, which sends it.
 *   0x2a8  [25:16] RX addresses posted and not used, [9:0] TX frames not
 *          sent (always 0: frames go out on the 0x580 write)
 *   0x26c  [8:0] the RX FIFO's capacity (the driver gives it 496)
 *   0x270  [29] RX, [28] TX, [27] TX FIFO empty interrupt enables;
 *          [26] / [16] RX coalescing by count / by time
 *   0x274  [2] empty the FIFOs
 *   0x27c  [18] RX, [17] TX, [16] TX FIFO empty, write 1 to clear; [2] /
 *          [1] / [0] the same as status: [2] whatever the enables (the
 *          handler masks RX before it reads), [1] / [0] only when enabled
 *   0x044  PORT_EN: [1] receive, [2] send
 *   0x064  receive filter: [0] unicast to the station address only, [1]
 *          multicast to 0x068 / 0x06c only, [2] no broadcast
 *   0x000 / 0x004  station address (mirrored at 0x200 / 0x204)
 *   0x3c0 / 0x3c4 / 0x3d0  MDIO: [20] start (reads 0: done at once),
 *          [17] read, [16] write, PHY address [9:8], register [4:0]; data
 *          [15:0] to write, [31:16] read; 0x3d0 [0] 0 = data valid
 * The interrupt is RX (with its enable and coalescing on) or TX or TX
 * FIFO empty, each with its enable.  Frames are delivered only while the
 * RX enable is set: the handler clears it, harvests, clears the status
 * and sets it again, so a frame either lands before the harvest or
 * raises a new interrupt.  Short frames are padded to 60 bytes (the
 * driver drops less than 56); longer than CONTROL_WORD [13:0] (the MTU's
 * frame), or than the driver's 2 KiB buffers, are dropped.
 *
 * The PHY (MDIO address 1; the address field has two bits, so 5, 9, ..
 * alias it, as on the chip) is 100 Mb/s full duplex with no gigabit
 * ability: the driver runs the MAC in MII mode unless the kernel command
 * line says RGMII, and stops dead on a 1000 Mb/s link in MII.
 *
 * Not modelled: the MIB counters, pause frames, the multicast filter
 * list, interrupt coalescing (one interrupt a frame, which the driver
 * takes).
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "hw/net/mii.h"
#include "net/eth.h"
#include "net/net.h"
#include "qom/object.h"
#include "system/address-spaces.h"
#include "system/dma.h"

#define TYPE_HISI_H2GMAC "hisi-h2gmac"
OBJECT_DECLARE_SIMPLE_TYPE(HisiH2gmacState, HISI_H2GMAC)

#define H2_SIZE             0x10000
#define H2_NREGS            (0x400 / 4)
#define H2_RX_FIFO_MAX      511
#define H2_FRAME_MAX        2000

#define STATION_ADDR_LOW    0x000
#define STATION_ADDR_HIGH   0x004
#define PORT_EN             0x044
#define REC_FILT_CONTROL    0x064
#define PORT_MC_ADDR_LOW    0x068
#define PORT_MC_ADDR_HIGH   0x06c
#define CONTROL_WORD        0x214
#define CRF_RX_BASE_ADDR    0x26c
#define CRF_INTRPT_THRSLD   0x270
#define CRF_FIFO_CLR        0x274
#define CRF_INTRPT_CLR      0x27c
#define CRF_CFF_DATA_NUM    0x2a8
#define RX_ADDR_OVERFLOW    0x2d8
#define MDIO_SINGLE_CMD     0x3c0
#define MDIO_SINGLE_DATA    0x3c4
#define MDIO_RDATA_STATUS   0x3d0
#define TX_CFF_LEN          0x400
#define RX_CFF_ADDR         0x480
#define TX_CFF_ADDR         0x580

#define PORT_RX_EN          (1u << 1)
#define PORT_TX_EN          (1u << 2)

#define EN_RX               (1u << 29)
#define EN_TX               (1u << 28)
#define EN_FIFO_EMPTY       (1u << 27)
#define EN_PKT              (1u << 26)
#define EN_TIME             (1u << 16)

#define RAW_RX              (1u << 18)
#define RAW_TX              (1u << 17)
#define RAW_FIFO_EMPTY      (1u << 16)

#define MDIO_START          (1u << 20)
#define MDIO_READ           (1u << 17)
#define MDIO_WRITE          (1u << 16)

struct HisiH2gmacState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    NICState *nic;
    NICConf conf;
    uint8_t phy_addr;

    uint32_t r[H2_NREGS];
    uint32_t raw;                   /* RAW_* */
    uint32_t tx_len;
    uint32_t rx_fifo[H2_RX_FIFO_MAX];
    uint32_t rx_head, rx_count;
    uint16_t phy[32];
};

static void h2_update_irq(HisiH2gmacState *s)
{
    uint32_t en = s->r[CRF_INTRPT_THRSLD / 4];

    qemu_set_irq(s->irq,
                 ((s->raw & RAW_RX) && (en & EN_RX) &&
                  (en & (EN_PKT | EN_TIME))) ||
                 ((s->raw & RAW_TX) && (en & EN_TX)) ||
                 ((s->raw & RAW_FIFO_EMPTY) && (en & EN_FIFO_EMPTY)));
}

static uint32_t h2_rx_capacity(HisiH2gmacState *s)
{
    return MIN(s->r[CRF_RX_BASE_ADDR / 4] & 0x1ff, H2_RX_FIFO_MAX);
}

/* the PHY: 100 Mb/s full duplex, link as the backend says */

static void h2_phy_reset(HisiH2gmacState *s)
{
    memset(s->phy, 0, sizeof(s->phy));
    s->phy[MII_BMCR] = MII_BMCR_AUTOEN | MII_BMCR_SPEED100 | MII_BMCR_FD;
    s->phy[MII_BMSR] = 0x786d;      /* 10/100, autonegotiated, link */
    s->phy[MII_PHYID1] = 0x0044;
    s->phy[MII_PHYID2] = 0x6161;
    s->phy[MII_ANAR] = 0x01e1;
    s->phy[MII_ANLPAR] = 0x45e1;
    s->phy[MII_ANER] = 0x0001;
}

static void h2_phy_link(HisiH2gmacState *s, bool up)
{
    if (up) {
        s->phy[MII_BMSR] |= MII_BMSR_LINK_ST | MII_BMSR_AN_COMP;
    } else {
        s->phy[MII_BMSR] &= ~(MII_BMSR_LINK_ST | MII_BMSR_AN_COMP);
    }
}

static void h2_mdio(HisiH2gmacState *s, uint32_t cmd)
{
    int addr = (cmd >> 8) & 3, reg = cmd & 0x1f;
    uint32_t *data = &s->r[MDIO_SINGLE_DATA / 4];

    if (addr != (s->phy_addr & 3)) {
        if (cmd & MDIO_READ) {
            *data = (*data & 0xffff) | 0xffff0000;      /* nothing there */
        }
        return;
    }
    if (cmd & MDIO_WRITE) {
        uint16_t v = *data & 0xffff;

        if (reg == MII_BMCR) {
            /* reset and restart-autonegotiation clear themselves */
            if (v & MII_BMCR_RESET) {
                h2_phy_reset(s);
                h2_phy_link(s, !qemu_get_queue(s->nic)->link_down);
            }
            s->phy[MII_BMCR] = v & ~(MII_BMCR_RESET | MII_BMCR_ANRESTART);
        } else if (reg != MII_BMSR && reg != MII_PHYID1 &&
                   reg != MII_PHYID2) {
            s->phy[reg] = v;
        }
    } else if (cmd & MDIO_READ) {
        *data = (*data & 0xffff) | (uint32_t)s->phy[reg] << 16;
    }
}

/* receive */

static bool h2_can_receive(NetClientState *nc)
{
    HisiH2gmacState *s = qemu_get_nic_opaque(nc);

    return (s->r[PORT_EN / 4] & PORT_RX_EN) &&
           (s->r[CRF_INTRPT_THRSLD / 4] & EN_RX) && s->rx_count;
}

static void h2_addr(uint32_t lo, uint32_t hi, uint8_t *mac)
{
    mac[0] = hi >> 8;
    mac[1] = hi;
    mac[2] = lo >> 24;
    mac[3] = lo >> 16;
    mac[4] = lo >> 8;
    mac[5] = lo;
}

/* REC_FILT_CONTROL: is a frame to this destination taken */
static bool h2_filter(HisiH2gmacState *s, const uint8_t *da)
{
    uint32_t f = s->r[REC_FILT_CONTROL / 4];
    uint8_t mac[6];

    if (is_broadcast_ether_addr(da)) {
        return !(f & 4);
    }
    if (is_multicast_ether_addr(da)) {
        h2_addr(s->r[PORT_MC_ADDR_LOW / 4], s->r[PORT_MC_ADDR_HIGH / 4], mac);
        return !(f & 2) || !memcmp(da, mac, 6);
    }
    h2_addr(s->r[STATION_ADDR_LOW / 4], s->r[STATION_ADDR_HIGH / 4], mac);
    return !(f & 1) || !memcmp(da, mac, 6);
}

static ssize_t h2_receive(NetClientState *nc, const uint8_t *buf,
                          size_t size)
{
    HisiH2gmacState *s = qemu_get_nic_opaque(nc);
    uint32_t max = MIN(s->r[CONTROL_WORD / 4] & 0x3fff, H2_FRAME_MAX);
    uint8_t frame[H2_FRAME_MAX];
    uint16_t hdr;
    uint32_t addr;
    size_t len = MAX(size, (size_t)ETH_ZLEN);

    if (!h2_can_receive(nc)) {
        return 0;
    }
    if (size < ETH_HLEN || len > max || !h2_filter(s, buf)) {
        return size;                        /* dropped */
    }
    memcpy(frame, buf, size);
    memset(frame + size, 0, len - size);
    addr = s->rx_fifo[s->rx_head];
    s->rx_head = (s->rx_head + 1) % H2_RX_FIFO_MAX;
    s->rx_count--;
    dma_memory_write(&address_space_memory, addr + 2, frame, len,
                     MEMTXATTRS_UNSPECIFIED);
    hdr = cpu_to_le16(0x8000 | len);        /* after the frame */
    dma_memory_write(&address_space_memory, addr, &hdr, 2,
                     MEMTXATTRS_UNSPECIFIED);
    s->raw |= RAW_RX;
    h2_update_irq(s);
    return size;
}

static void h2_set_link(NetClientState *nc)
{
    HisiH2gmacState *s = qemu_get_nic_opaque(nc);

    h2_phy_link(s, !nc->link_down);
}

static NetClientInfo h2_net_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .can_receive = h2_can_receive,
    .receive = h2_receive,
    .link_status_changed = h2_set_link,
};

/* send */

static void h2_send(HisiH2gmacState *s, uint32_t addr)
{
    uint32_t len = s->tx_len & 0x7ff;
    uint8_t frame[0x800];

    if ((s->r[PORT_EN / 4] & PORT_TX_EN) && len >= ETH_HLEN) {
        dma_memory_read(&address_space_memory, addr, frame, len,
                        MEMTXATTRS_UNSPECIFIED);
        qemu_send_packet(qemu_get_queue(s->nic), frame, len);
    }
    s->raw |= RAW_TX | RAW_FIFO_EMPTY;
    h2_update_irq(s);
}

static uint64_t h2_read(void *opaque, hwaddr addr, unsigned size)
{
    HisiH2gmacState *s = opaque;
    uint32_t en = s->r[CRF_INTRPT_THRSLD / 4];

    switch (addr) {
    case CRF_INTRPT_CLR:
        return s->raw | ((s->raw & RAW_RX) ? 4 : 0) |
               ((s->raw & RAW_TX) && (en & EN_TX) ? 2 : 0) |
               ((s->raw & RAW_FIFO_EMPTY) && (en & EN_FIFO_EMPTY) ? 1 : 0);
    case CRF_CFF_DATA_NUM:
        return s->rx_count << 16;           /* TX: every frame went out */
    case MDIO_RDATA_STATUS:
        return 0;                           /* read data valid */
    case MDIO_SINGLE_CMD:
        return s->r[addr / 4] & ~MDIO_START;
    }
    return addr < H2_NREGS * 4 ? s->r[addr / 4] : 0;
}

static void h2_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    HisiH2gmacState *s = opaque;
    uint32_t old;

    if (addr >= RX_CFF_ADDR && addr < RX_CFF_ADDR + 0x80) {
        if (s->rx_count < h2_rx_capacity(s)) {
            s->rx_fifo[(s->rx_head + s->rx_count) % H2_RX_FIFO_MAX] = val;
            s->rx_count++;
            qemu_flush_queued_packets(qemu_get_queue(s->nic));
        } else {
            s->r[RX_ADDR_OVERFLOW / 4]++;   /* the FIFO was full */
        }
        return;
    }
    if (addr >= TX_CFF_LEN && addr < TX_CFF_LEN + 0x80) {
        s->tx_len = val;
        return;
    }
    if (addr >= TX_CFF_ADDR && addr < TX_CFF_ADDR + 0x80) {
        h2_send(s, val);
        return;
    }
    if (addr >= H2_NREGS * 4) {
        return;
    }
    switch (addr) {
    case CRF_INTRPT_CLR:
        s->raw &= ~(val & (RAW_RX | RAW_TX | RAW_FIFO_EMPTY));
        h2_update_irq(s);
        return;
    case CRF_CFF_DATA_NUM:
    case MDIO_RDATA_STATUS:
        return;
    case CRF_FIFO_CLR:
        s->r[addr / 4] = val;
        if (val & 7) {
            s->rx_head = 0;
            s->rx_count = 0;
            s->tx_len = 0;
        }
        return;
    case CRF_INTRPT_THRSLD:
        old = s->r[addr / 4];
        s->r[addr / 4] = val;
        h2_update_irq(s);
        if ((val & EN_RX) && !(old & EN_RX)) {
            qemu_flush_queued_packets(qemu_get_queue(s->nic));
        }
        return;
    case PORT_EN:
        s->r[addr / 4] = val;
        qemu_flush_queued_packets(qemu_get_queue(s->nic));
        return;
    case MDIO_SINGLE_CMD:
        s->r[addr / 4] = val & ~MDIO_START;
        if (val & MDIO_START) {
            h2_mdio(s, val);
        }
        return;
    }
    s->r[addr / 4] = val;
}

static const MemoryRegionOps h2_ops = {
    .read = h2_read,
    .write = h2_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void h2_reset(DeviceState *dev)
{
    HisiH2gmacState *s = HISI_H2GMAC(dev);

    memset(s->r, 0, sizeof(s->r));
    s->r[0x03c / 4] = 0x5ee;
    s->r[0x040 / 4] = 1;
    s->r[PORT_EN / 4] = 6;
    s->r[0x048 / 4] = 7;
    s->r[0x050 / 4] = 0xc;
    s->r[0x1b0 / 4] = 1;
    s->r[CONTROL_WORD / 4] = 0x0c000640;
    s->r[CRF_RX_BASE_ADDR / 4] = 0x100;
    s->r[CRF_INTRPT_THRSLD / 4] = 0x001e000f;
    s->r[0x344 / 4] = 0xa;
    s->raw = 0;
    s->tx_len = 0;
    s->rx_head = 0;
    s->rx_count = 0;
    h2_phy_reset(s);
    h2_phy_link(s, !qemu_get_queue(s->nic)->link_down);
    h2_update_irq(s);
}

static void h2_realize(DeviceState *dev, Error **errp)
{
    HisiH2gmacState *s = HISI_H2GMAC(dev);

    qemu_macaddr_default_if_unset(&s->conf.macaddr);
    s->nic = qemu_new_nic(&h2_net_info, &s->conf,
                          object_get_typename(OBJECT(dev)), dev->id,
                          &dev->mem_reentrancy_guard, s);
    qemu_format_nic_info_str(qemu_get_queue(s->nic), s->conf.macaddr.a);
}

static void h2_init(Object *obj)
{
    HisiH2gmacState *s = HISI_H2GMAC(obj);

    memory_region_init_io(&s->iomem, obj, &h2_ops, s, TYPE_HISI_H2GMAC,
                          H2_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static const Property h2_properties[] = {
    DEFINE_NIC_PROPERTIES(HisiH2gmacState, conf),
    DEFINE_PROP_UINT8("phy-addr", HisiH2gmacState, phy_addr, 1),
};

static int h2_post_load(void *opaque, int version_id)
{
    HisiH2gmacState *s = opaque;

    if (s->rx_head >= H2_RX_FIFO_MAX || s->rx_count > H2_RX_FIFO_MAX) {
        return -EINVAL;
    }
    h2_update_irq(s);
    return 0;
}

static const VMStateDescription vmstate_h2 = {
    .name = TYPE_HISI_H2GMAC,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = h2_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(r, HisiH2gmacState, H2_NREGS),
        VMSTATE_UINT32(raw, HisiH2gmacState),
        VMSTATE_UINT32(tx_len, HisiH2gmacState),
        VMSTATE_UINT32_ARRAY(rx_fifo, HisiH2gmacState, H2_RX_FIFO_MAX),
        VMSTATE_UINT32(rx_head, HisiH2gmacState),
        VMSTATE_UINT32(rx_count, HisiH2gmacState),
        VMSTATE_UINT16_ARRAY(phy, HisiH2gmacState, 32),
        VMSTATE_END_OF_LIST()
    }
};

static void h2_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = h2_realize;
    device_class_set_legacy_reset(dc, h2_reset);
    device_class_set_props(dc, h2_properties);
    dc->vmsd = &vmstate_h2;
    set_bit(DEVICE_CATEGORY_NETWORK, dc->categories);
}

static const TypeInfo h2_types[] = {
    {
        .name           = TYPE_HISI_H2GMAC,
        .parent         = TYPE_SYS_BUS_DEVICE,
        .instance_size  = sizeof(HisiH2gmacState),
        .instance_init  = h2_init,
        .class_init     = h2_class_init,
    },
};

DEFINE_TYPES(h2_types)
