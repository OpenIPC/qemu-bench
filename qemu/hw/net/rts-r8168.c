/*
 * Realtek RTS3903 Ethernet: an RTL8168 core on the SoC bus (0x18400000)
 * with its PHY behind PHYAR.
 *
 * Descriptor rings (16 bytes: opts1, opts2, 64-bit address), receive
 * filter, transmit checksums and VLAN tags, the interval timer the driver
 * polls from under load, and the tally counter dump.  TCP segmentation is
 * not modelled (the driver leaves it off).  From the vendor kernel's
 * drivers/net/ethernet/realtek/rtl8168g.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "hw/irq.h"
#include "hw/net/mii.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "net/checksum.h"
#include "net/eth.h"
#include "net/net.h"
#include "system/dma.h"
#include <zlib.h>

#define TYPE_RTS_R8168 "rts-r8168"
OBJECT_DECLARE_SIMPLE_TYPE(RtsEthState, RTS_R8168)

#define ETH_SIZE        0x100
#define R_MAC0          0x00
#define R_MAR0          0x08
#define R_COUNTER       0x10
#define   COUNTER_DUMP  0x8
#define R_TX_DESC       0x20
#define R_CHIP_CMD      0x37
#define   CMD_RESET     0x10
#define   CMD_RX_EN     0x08
#define   CMD_TX_EN     0x04
#define R_TX_POLL       0x38
#define   POLL_NPQ      0x40
#define R_INTR_MASK     0x3c
#define R_INTR_STATUS   0x3e
#define   INT_TIMER     0x4000
#define   INT_RX_FULL   0x0040
#define   INT_LINK      0x0020
#define   INT_RX_NODESC 0x0010
#define   INT_TX_OK     0x0004
#define   INT_RX_OK     0x0001
#define R_TX_CONFIG     0x40
#define   TXCFG_VER     0x7cf00000
/*
 * CFG_METHOD_25, the one the driver has code of its own for that waits on
 * an SoC-only bit (OOBCTL 25).
 */
#define   TXCFG_RTS3903 0x50900000
#define R_RX_CONFIG     0x44
#define   RX_ALL        0x01
#define   RX_MINE       0x02
#define   RX_MULTICAST  0x04
#define   RX_BROADCAST  0x08
#define R_TCTR          0x48
#define R_TIME_INTR     0x58
#define R_PHYAR         0x60
#define R_CSIAR         0x68
#define R_PHY_STATUS    0x6c
#define   PHY_100FD     0x0b    /* 100 Mbit/s, link, full duplex */
#define R_ERIDR         0x70
#define R_ERIAR         0x74
#define R_EPHYAR        0x80
#define R_OCPAR         0xb4
#define R_MCU_CMD       0xd3
#define   MCU_READY     0x32    /* FIFOs empty, link list ready */
#define R_RX_MAX        0xda
#define R_EFUSEAR       0xdc
#define R_RX_DESC       0xe4
#define R_MISC          0xf2
#define   RXDV_GATED    0x08
#define AR_FLAG         0x80000000u

#define DESC_OWN        0x80000000u
#define DESC_END        0x40000000u
#define DESC_FIRST      0x20000000u
#define DESC_LAST       0x10000000u
#define TX_LSO          0x08000000u
#define TX2_CSUM_UDP    0x80000000u
#define TX2_CSUM_TCP    0x40000000u
#define TX2_CSUM_IP     0x20000000u
#define TX2_VLAN        0x00020000u
#define RX_MCAST        0x08000000u
#define RX_UNICAST      0x04000000u
#define RX_BCAST        0x02000000u

#define TIMER_HZ        125000000
#define FRAME_MAX       (16 * 1024)

struct RtsEthState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    NICState *nic;
    NICConf conf;
    QEMUTimer *timer;

    uint8_t regs[ETH_SIZE];
    uint8_t eri[0x1000];
    uint16_t phy[32];
    int64_t tctr_base;
    uint32_t tx_cur, rx_cur;
    uint64_t tx_packets, rx_packets;
    uint8_t frame[FRAME_MAX + 4];
};

static uint16_t reg16(RtsEthState *s, int r)
{
    return lduw_le_p(s->regs + r);
}

static uint32_t reg32(RtsEthState *s, int r)
{
    return ldl_le_p(s->regs + r);
}

static void eth_irq(RtsEthState *s, uint16_t set)
{
    stw_le_p(s->regs + R_INTR_STATUS, reg16(s, R_INTR_STATUS) | set);
    qemu_set_irq(s->irq, !!(reg16(s, R_INTR_STATUS) & reg16(s, R_INTR_MASK)));
}

/* --- PHY ---------------------------------------------------------------- */

static void phy_reset(RtsEthState *s)
{
    memset(s->phy, 0, sizeof(s->phy));
    s->phy[MII_BMCR] = MII_BMCR_AUTOEN | MII_BMCR_SPEED100 | MII_BMCR_FD;
    s->phy[MII_PHYID1] = 0x001c;        /* Realtek */
    s->phy[MII_PHYID2] = 0xc816;
    s->phy[MII_ANAR] = MII_ANAR_TXFD | MII_ANAR_TX | MII_ANAR_10FD |
                       MII_ANAR_10 | MII_ANAR_CSMACD;
    s->phy[MII_ANLPAR] = s->phy[MII_ANAR] | MII_ANLPAR_ACK;
}

static bool link_up(RtsEthState *s)
{
    return !qemu_get_queue(s->nic)->link_down &&
           !(s->phy[MII_BMCR] & MII_BMCR_PDOWN);
}

static uint16_t phy_read(RtsEthState *s, int reg)
{
    /* Register 31 selects a page; only the standard one is modelled */
    if (reg != 31 && s->phy[31]) {
        return 0;
    }
    if (reg == MII_BMSR) {
        return MII_BMSR_100TX_FD | MII_BMSR_100TX_HD | MII_BMSR_10T_FD |
               MII_BMSR_10T_HD | MII_BMSR_AUTONEG | MII_BMSR_EXTCAP |
               (link_up(s) ? MII_BMSR_LINK_ST | MII_BMSR_AN_COMP : 0);
    }
    return s->phy[reg];
}

static void phy_write(RtsEthState *s, int reg, uint16_t val)
{
    if (reg != 31 && s->phy[31]) {
        return;
    }
    switch (reg) {
    case MII_BMCR:
        if (val & MII_BMCR_RESET) {
            phy_reset(s);
        }
        s->phy[reg] = val & ~(MII_BMCR_RESET | MII_BMCR_ANRESTART);
        break;
    case MII_BMSR:
    case MII_PHYID1:
    case MII_PHYID2:
    case MII_ANLPAR:
        break;
    default:
        s->phy[reg] = val;
        break;
    }
}

/* --- interval timer ----------------------------------------------------- */

static uint32_t eth_tctr(RtsEthState *s)
{
    return muldiv64(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->tctr_base,
                    TIMER_HZ, NANOSECONDS_PER_SECOND);
}

static void eth_timer_arm(RtsEthState *s)
{
    uint32_t at = reg32(s, R_TIME_INTR);

    if (at) {
        uint32_t left = at - eth_tctr(s);

        timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  muldiv64(MAX(left, 1), NANOSECONDS_PER_SECOND, TIMER_HZ));
    } else {
        timer_del(s->timer);
    }
}

static void eth_timer(void *opaque)
{
    eth_irq(opaque, INT_TIMER);
}

/* --- transmit ----------------------------------------------------------- */

static void eth_transmit(RtsEthState *s)
{
    uint32_t len = 0, opts2 = 0;
    bool sent = false;

    if (!(s->regs[R_CHIP_CMD] & CMD_TX_EN)) {
        return;
    }
    /* A guest's ring holds 1024 descriptors: never walk it twice */
    for (int n = 0; n < 1024; n++) {
        dma_addr_t at = ldq_le_p(s->regs + R_TX_DESC) + s->tx_cur * 16;
        uint8_t d[16];
        uint32_t opts1, size;

        if (dma_memory_read(&address_space_memory, at, d, 16,
                            MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
            break;
        }
        opts1 = ldl_le_p(d);
        if (!(opts1 & DESC_OWN)) {
            break;
        }
        if (opts1 & DESC_FIRST) {
            len = 0;
            opts2 = ldl_le_p(d + 4);
        }
        size = opts1 & 0xffff;
        if (len + size <= FRAME_MAX &&
            dma_memory_read(&address_space_memory, ldq_le_p(d + 8),
                            s->frame + len, size,
                            MEMTXATTRS_UNSPECIFIED) == MEMTX_OK) {
            len += size;
        }
        if ((opts1 & DESC_LAST) && len >= ETH_HLEN) {
            int csum = (opts2 & TX2_CSUM_IP ? CSUM_IP : 0) |
                       (opts2 & TX2_CSUM_TCP ? CSUM_TCP : 0) |
                       (opts2 & TX2_CSUM_UDP ? CSUM_UDP : 0);

            if (opts1 & TX_LSO) {
                qemu_log_mask(LOG_UNIMP, "rts-r8168: TCP segmentation\n");
            }
            if (csum) {
                net_checksum_calculate(s->frame, len, csum);
            }
            if (opts2 & TX2_VLAN) {
                memmove(s->frame + 16, s->frame + 12, len - 12);
                stw_be_p(s->frame + 12, ETH_P_VLAN);
                stw_le_p(s->frame + 14, opts2);
                len += 4;
            }
            qemu_send_packet(qemu_get_queue(s->nic), s->frame, len);
            s->tx_packets++;
            sent = true;
            len = 0;
        }
        stl_le_dma(&address_space_memory, at, opts1 & ~DESC_OWN,
                   MEMTXATTRS_UNSPECIFIED);
        s->tx_cur = opts1 & DESC_END ? 0 : s->tx_cur + 1;
    }
    if (sent) {
        eth_irq(s, INT_TX_OK);
    }
}

/* --- receive ------------------------------------------------------------ */

static uint32_t eth_filter(RtsEthState *s, const uint8_t *buf)
{
    uint32_t cfg = reg32(s, R_RX_CONFIG);

    if (is_broadcast_ether_addr(buf)) {
        return cfg & (RX_BROADCAST | RX_ALL) ? RX_BCAST : 0;
    }
    if (is_multicast_ether_addr(buf)) {
        uint32_t h = net_crc32(buf, ETH_ALEN) >> 26;

        /* the two hash words are stored byte-reversed, high word first */
        return (cfg & RX_ALL) ||
               ((cfg & RX_MULTICAST) &&
                (s->regs[R_MAR0 + 7 - h / 8] & (1 << (h % 8)))) ?
               RX_MCAST : 0;
    }
    return (cfg & RX_ALL) ||
           ((cfg & RX_MINE) && !memcmp(buf, s->regs + R_MAC0, ETH_ALEN)) ?
           RX_UNICAST : 0;
}

static ssize_t eth_receive(NetClientState *nc, const uint8_t *buf,
                           size_t size)
{
    RtsEthState *s = qemu_get_nic_opaque(nc);
    dma_addr_t at = ldq_le_p(s->regs + R_RX_DESC) + s->rx_cur * 16;
    uint8_t d[16], crc[4], pad[ETH_ZLEN] = { 0 };
    uint32_t opts1, how;

    if (!(s->regs[R_CHIP_CMD] & CMD_RX_EN) ||
        (s->regs[R_MISC] & RXDV_GATED) || size < ETH_HLEN) {
        return size;
    }
    how = eth_filter(s, buf);
    if (!how) {
        return size;
    }
    if (size < ETH_ZLEN) {
        memcpy(pad, buf, size);
        buf = pad;
        size = ETH_ZLEN;
    }
    if (dma_memory_read(&address_space_memory, at, d, 16,
                        MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
        return size;
    }
    opts1 = ldl_le_p(d);
    if (!(opts1 & DESC_OWN)) {
        eth_irq(s, INT_RX_NODESC | INT_RX_FULL);
        return size;
    }
    if (size + 4 > (opts1 & 0x3fff) || size + 4 > reg16(s, R_RX_MAX)) {
        return size;
    }
    stl_le_p(crc, crc32(~0, buf, size));
    dma_memory_write(&address_space_memory, ldq_le_p(d + 8), buf, size,
                     MEMTXATTRS_UNSPECIFIED);
    dma_memory_write(&address_space_memory, ldq_le_p(d + 8) + size, crc, 4,
                     MEMTXATTRS_UNSPECIFIED);
    /* no protocol bits: the driver then checks the checksums itself */
    stl_le_dma(&address_space_memory, at + 4, 0, MEMTXATTRS_UNSPECIFIED);
    stl_le_dma(&address_space_memory, at, (opts1 & DESC_END) | DESC_FIRST |
               DESC_LAST | how | (size + 4), MEMTXATTRS_UNSPECIFIED);
    s->rx_cur = opts1 & DESC_END ? 0 : s->rx_cur + 1;
    s->rx_packets++;
    eth_irq(s, INT_RX_OK);
    return size;
}

static void eth_link_status(NetClientState *nc)
{
    eth_irq(qemu_get_nic_opaque(nc), INT_LINK);
}

/* --- registers ---------------------------------------------------------- */

static void eth_counters(RtsEthState *s)
{
    uint8_t c[64] = { 0 };

    stq_le_p(c, s->tx_packets);
    stq_le_p(c + 8, s->rx_packets);
    dma_memory_write(&address_space_memory,
                     ldq_le_p(s->regs + R_COUNTER) & ~0x3fULL, c, sizeof(c),
                     MEMTXATTRS_UNSPECIFIED);
}

static uint64_t eth_read(void *opaque, hwaddr addr, unsigned size)
{
    RtsEthState *s = opaque;

    stl_le_p(s->regs + R_TCTR, eth_tctr(s));
    s->regs[R_PHY_STATUS] = link_up(s) ? PHY_100FD : 0;
    return ldn_le_p(s->regs + addr, size);
}

/* An indirect access: the flag reads back inverted when it is done */
static void eth_indirect(RtsEthState *s, int reg)
{
    uint32_t val = reg32(s, reg);
    bool wr = val & AR_FLAG;

    switch (reg) {
    case R_PHYAR:
        if (wr) {
            phy_write(s, extract32(val, 16, 5), val);
        } else {
            val = deposit32(val, 0, 16, phy_read(s, extract32(val, 16, 5)));
        }
        break;
    case R_ERIAR:
    {
        uint32_t off = val & 0xffc;

        for (int i = 0; i < 4; i++) {
            if (!wr) {
                s->regs[R_ERIDR + i] = s->eri[off + i];
            } else if (val & (0x1000 << i)) {
                s->eri[off + i] = s->regs[R_ERIDR + i];
            }
        }
        break;
    }
    case R_EFUSEAR:
        val |= 0xff;
        break;
    }
    stl_le_p(s->regs + reg, val ^ AR_FLAG);
}

static void eth_soft_reset(RtsEthState *s)
{
    s->regs[R_CHIP_CMD] = 0;
    stw_le_p(s->regs + R_INTR_MASK, 0);
    stw_le_p(s->regs + R_INTR_STATUS, 0);
    stl_le_p(s->regs + R_TIME_INTR, 0);
    s->tx_cur = 0;
    s->rx_cur = 0;
    timer_del(s->timer);
    eth_irq(s, 0);
}

static void eth_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    static const uint8_t indirect[] = {
        R_PHYAR, R_CSIAR, R_ERIAR, R_EPHYAR, R_OCPAR, R_EFUSEAR,
    };
    RtsEthState *s = opaque;
    uint16_t status = reg16(s, R_INTR_STATUS), ack = 0;

#define HIT(r) ((r) >= addr && (r) < addr + size)
    stn_le_p(s->regs + addr, size, val);

    /* write 1 to clear, a byte at a time if need be */
    for (int i = 0; i < 2; i++) {
        if (HIT(R_INTR_STATUS + i)) {
            ack |= s->regs[R_INTR_STATUS + i] << (8 * i);
        }
    }
    stw_le_p(s->regs + R_INTR_STATUS, status & ~ack);

    stl_le_p(s->regs + R_TX_CONFIG, (reg32(s, R_TX_CONFIG) & ~TXCFG_VER) |
             TXCFG_RTS3903);
    s->regs[R_MCU_CMD] |= MCU_READY;

    if (HIT(R_CHIP_CMD) && (s->regs[R_CHIP_CMD] & CMD_RESET)) {
        eth_soft_reset(s);
    }
    if (HIT(R_TX_DESC)) {
        s->tx_cur = 0;
    }
    if (HIT(R_RX_DESC)) {
        s->rx_cur = 0;
    }
    if (HIT(R_COUNTER) && (s->regs[R_COUNTER] & COUNTER_DUMP)) {
        eth_counters(s);
        s->regs[R_COUNTER] &= ~COUNTER_DUMP;
    }
    if (HIT(R_TCTR)) {
        /* any write restarts it */
        s->tctr_base = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    }
    if (HIT(R_TCTR) || HIT(R_TIME_INTR)) {
        eth_timer_arm(s);
    }
    for (int i = 0; i < ARRAY_SIZE(indirect); i++) {
        if (HIT(indirect[i] + 3)) {
            eth_indirect(s, indirect[i]);
        }
    }
    if (HIT(R_TX_POLL) && (s->regs[R_TX_POLL] & POLL_NPQ)) {
        s->regs[R_TX_POLL] = 0;
        eth_transmit(s);
    }
#undef HIT
    eth_irq(s, 0);
}

static const MemoryRegionOps eth_ops = {
    .read = eth_read,
    .write = eth_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 4 },
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

static NetClientInfo eth_net_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .receive = eth_receive,
    .link_status_changed = eth_link_status,
};

static void rts_r8168_reset(DeviceState *dev)
{
    RtsEthState *s = RTS_R8168(dev);

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->eri, 0, sizeof(s->eri));
    /* U-Boot leaves the address here for the kernel */
    memcpy(s->regs + R_MAC0, s->conf.macaddr.a, ETH_ALEN);
    stl_le_p(s->regs + R_TX_CONFIG, TXCFG_RTS3903);
    s->regs[R_MCU_CMD] = MCU_READY;
    s->tctr_base = 0;
    s->tx_packets = s->rx_packets = 0;
    phy_reset(s);
    eth_soft_reset(s);
}

static void rts_r8168_realize(DeviceState *dev, Error **errp)
{
    RtsEthState *s = RTS_R8168(dev);

    memory_region_init_io(&s->iomem, OBJECT(s), &eth_ops, s,
                          TYPE_RTS_R8168, ETH_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->irq);
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, eth_timer, s);
    qemu_macaddr_default_if_unset(&s->conf.macaddr);
    s->nic = qemu_new_nic(&eth_net_info, &s->conf, TYPE_RTS_R8168, dev->id,
                          &dev->mem_reentrancy_guard, s);
    qemu_format_nic_info_str(qemu_get_queue(s->nic), s->conf.macaddr.a);
}

static const Property rts_r8168_props[] = {
    DEFINE_NIC_PROPERTIES(RtsEthState, conf),
};

static void rts_r8168_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = rts_r8168_realize;
    device_class_set_legacy_reset(dc, rts_r8168_reset);
    device_class_set_props(dc, rts_r8168_props);
}

static const TypeInfo rts_r8168_info = {
    .name = TYPE_RTS_R8168,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RtsEthState),
    .class_init = rts_r8168_class_init,
};

static void rts_r8168_register(void)
{
    type_register_static(&rts_r8168_info);
}

type_init(rts_r8168_register)
