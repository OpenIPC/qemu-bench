/*
 * Realtek RTS3903 SD host (0x18300000), the core of Realtek's RTS52xx PCIe
 * card readers on the SoC bus.
 *
 * Card registers are bytes in a space of their own, reached one at a time
 * through HAIMR or by a command list in DRAM: words of type (read, write,
 * check) << 30 | register << 16 | mask << 8 | data, each read and check
 * storing the register's byte back at the start of the list.  Data goes
 * through a 512-byte buffer in that space or a scatter list.  From the
 * vendor kernel's drivers/mmc/host/rtsx-icr.c.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sd/sd.h"
#include "hw/sysbus.h"
#include "system/dma.h"

#define TYPE_RTS_SDHC "rts-sdhc"
OBJECT_DECLARE_SIMPLE_TYPE(RtsSdhcState, RTS_SDHC)

#define SDHC_SIZE       0x100
#define HCBAR           0x00
#define HCBCTLR         0x04
#define HDBAR           0x08
#define HDBCTLR         0x0c
#define   HDB_READ      (1u << 29)
#define   HOST_START    (1u << 31)
#define   HOST_STOP     (1u << 28)
#define HAIMR           0x10
#define   HAIMR_WRITE   (1u << 30)
#define BIPR            0x14
#define BIER            0x18
#define   INT_CMD_DONE  (1u << 31)
#define   INT_DATA_DONE (1u << 30)
#define   INT_OK        (1u << 29)
#define   INT_FAIL      (1u << 28)
#define   INT_SD_END    (1u << 27)
#define   INT_SD        (1u << 25)
#define   SD_WP         (1u << 19)
#define   SD_EXIST      (1u << 16)

/* Card registers, less the 0xc000 both access paths drop */
#define CARD_REGS       0x4000
#define PINGPONG        0x3800
#define CARD_DATA_SRC   0x3d5b  /* bit 0: the ping-pong buffer */
#define SD_CFG2         0x3f01
#define SD_STAT1        0x3f03
#define SD_STAT2        0x3f04
#define SD_BUS_STAT     0x3f05
#define SD_CMD0         0x3f09
#define SD_BYTE_CNT_L   0x3f0f
#define SD_BLOCK_CNT_L  0x3f11
#define SD_TRANSFER     0x3f13
#define   XFER_START    0x80
#define   XFER_END      0x40
#define   XFER_IDLE     0x20
#define   XFER_ERR      0x10
#define   TM_CMD_RSP    0x8     /* command alone */
#define   TM_CMD        0x8     /* or a command before the data */
#define   TM_READ       0x4
#define SD_CMD_STATE    0x3f15
#define SD_DATA_STATE   0x3f16
#define SD_CKUSABLE     0x3f55

#define SG_VALID        0x01
#define SG_END          0x02
#define SG_ACT(o)       extract32(o, 4, 2)
#define SG_ACT_DATA     2
#define SG_ACT_LINK     3

struct RtsSdhcState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    SDBus sdbus;
    qemu_irq irq;

    uint32_t regs[SDHC_SIZE / 4];
    uint8_t card[CARD_REGS];
    bool present;
    bool pending;       /* a transfer waits for its scatter list */
};

static void sdhc_irq(RtsSdhcState *s, uint32_t set)
{
    s->regs[BIPR / 4] |= set;
    qemu_set_irq(s->irq, !!(s->regs[BIPR / 4] & s->regs[BIER / 4] &
                            ~(SD_EXIST | SD_WP)));
}

static void sdhc_end(RtsSdhcState *s, bool ok)
{
    s->card[SD_TRANSFER] = (s->card[SD_TRANSFER] & 0xf) | XFER_END |
                           XFER_IDLE | (ok ? 0 : XFER_ERR);
}

/* Send SD_CMD0-4; false when a response was due and none came */
static bool sdhc_command(RtsSdhcState *s)
{
    SDRequest req = {
        .cmd = s->card[SD_CMD0] & 0x3f,
        .arg = ldl_be_p(s->card + SD_CMD0 + 1),
    };
    uint8_t rsp[16];
    size_t len = sdbus_do_command(&s->sdbus, &req, rsp, sizeof(rsp));

    s->card[SD_STAT1] = 0;
    s->card[SD_STAT2] = 0;
    switch (s->card[SD_CFG2] & 3) {
    case 1:     /* six bytes */
        if (len != 4) {
            break;
        }
        /* R3 and R4 carry no command index, but only its top bits count */
        s->card[SD_CMD0] = req.cmd;
        memcpy(s->card + SD_CMD0 + 1, rsp, 4);
        return true;
    case 2:     /* seventeen: 0x3f, then the register */
        if (len != 16) {
            break;
        }
        s->card[PINGPONG] = 0x3f;
        memcpy(s->card + PINGPONG + 1, rsp, 16);
        return true;
    default:
        return true;
    }
    s->card[SD_STAT2] = 1;      /* response timeout */
    return false;
}

static void sdhc_transfer(RtsSdhcState *s)
{
    uint8_t mode = s->card[SD_TRANSFER] & 0xf;
    uint32_t len = MIN(lduw_le_p(s->card + SD_BYTE_CNT_L), 512);

    s->pending = false;
    if (mode != TM_CMD_RSP && !(s->card[CARD_DATA_SRC] & 1)) {
        s->pending = true;
        return;
    }
    if ((mode & TM_CMD) && !sdhc_command(s)) {
        sdhc_end(s, false);
        return;
    }
    if (mode != TM_CMD_RSP) {
        if (mode & TM_READ) {
            if (sdbus_data_ready(&s->sdbus)) {
                sdbus_read_data(&s->sdbus, s->card + PINGPONG, len);
            }
        } else {
            sdbus_write_data(&s->sdbus, s->card + PINGPONG, len);
        }
    }
    sdhc_end(s, true);
}

/* The scatter list: address << 32 | length << 16 | options */
static bool sdhc_scatter(RtsSdhcState *s, bool read)
{
    uint64_t left = (uint64_t)lduw_le_p(s->card + SD_BYTE_CNT_L) *
                    lduw_le_p(s->card + SD_BLOCK_CNT_L);
    dma_addr_t at = s->regs[HDBAR / 4];
    uint8_t buf[512];

    if ((s->card[SD_TRANSFER] & TM_CMD) && !sdhc_command(s)) {
        return false;
    }
    for (int n = 0; n < 4096 && left; n++) {
        uint32_t opts = 0, addr = 0;
        uint32_t len;

        ldl_le_dma(&address_space_memory, at, &opts, MEMTXATTRS_UNSPECIFIED);
        ldl_le_dma(&address_space_memory, at + 4, &addr,
                   MEMTXATTRS_UNSPECIFIED);
        len = opts >> 16 ? opts >> 16 : 0x10000;
        if (!(opts & SG_VALID)) {
            return false;
        }
        at += 8;
        if (SG_ACT(opts) == SG_ACT_LINK) {
            at = addr;
            continue;
        }
        while (SG_ACT(opts) == SG_ACT_DATA && len && left) {
            uint32_t part = MIN(MIN(len, sizeof(buf)), left);

            if (read) {
                if (!sdbus_data_ready(&s->sdbus)) {
                    return false;
                }
                sdbus_read_data(&s->sdbus, buf, part);
                dma_memory_write(&address_space_memory, addr, buf, part,
                                 MEMTXATTRS_UNSPECIFIED);
            } else {
                dma_memory_read(&address_space_memory, addr, buf, part,
                                MEMTXATTRS_UNSPECIFIED);
                sdbus_write_data(&s->sdbus, buf, part);
            }
            addr += part;
            len -= part;
            left -= part;
        }
        if (opts & SG_END) {
            break;
        }
    }
    return left == 0;
}

static uint8_t card_read(RtsSdhcState *s, uint32_t reg)
{
    switch (reg) {
    case SD_BUS_STAT:
        /* CMD and DAT[3:0] idle high */
        return s->card[reg] | 0x1f;
    case SD_CMD_STATE:
    case SD_DATA_STATE:
        return 0x80;
    case SD_CKUSABLE:
        return 1;
    default:
        return s->card[reg];
    }
}

static void card_write(RtsSdhcState *s, uint32_t reg, uint8_t mask,
                       uint8_t val)
{
    s->card[reg] = (s->card[reg] & ~mask) | (val & mask);
    if (reg == SD_TRANSFER && (s->card[reg] & XFER_START)) {
        sdhc_transfer(s);
    }
}

static void sdhc_command_list(RtsSdhcState *s, uint32_t bytes)
{
    dma_addr_t base = s->regs[HCBAR / 4], out = base;
    uint32_t n = MIN(bytes / 4, 1024);
    g_autofree uint32_t *list = g_new0(uint32_t, n + 1);
    bool ok = true;

    dma_memory_read(&address_space_memory, base, list, n * 4,
                    MEMTXATTRS_UNSPECIFIED);
    for (int i = 0; i < n && ok; i++) {
        uint32_t w = le32_to_cpu(list[i]);
        uint32_t reg = extract32(w, 16, 14);
        uint8_t mask = w >> 8, val;

        if (w >> 30 == 1) {
            card_write(s, reg, mask, w);
            continue;
        }
        val = card_read(s, reg);
        dma_memory_write(&address_space_memory, out++, &val, 1,
                         MEMTXATTRS_UNSPECIFIED);
        if (w >> 30 == 2) {
            ok = (val & mask) == (w & 0xff) &&
                 !(reg == SD_TRANSFER && (val & XFER_ERR));
        }
    }
    sdhc_irq(s, INT_CMD_DONE | (ok ? INT_OK : INT_FAIL));
}

static uint64_t sdhc_read(void *opaque, hwaddr addr, unsigned size)
{
    RtsSdhcState *s = opaque;

    if (addr == BIPR) {
        return s->regs[BIPR / 4] | (s->present ? SD_EXIST : 0) |
               (s->present && sdbus_get_readonly(&s->sdbus) ? SD_WP : 0);
    }
    return s->regs[addr / 4];
}

static void sdhc_write(void *opaque, hwaddr addr, uint64_t val,
                       unsigned size)
{
    RtsSdhcState *s = opaque;

    switch (addr) {
    case HCBCTLR:
        s->regs[addr / 4] = val & ~(HOST_START | HOST_STOP);
        if (val & HOST_START) {
            sdhc_command_list(s, val & 0xffffff);
        }
        break;
    case HDBCTLR:
        s->regs[addr / 4] = val & ~(HOST_START | HOST_STOP);
        if (val & HOST_STOP) {
            s->pending = false;
        } else if ((val & HOST_START) && s->pending) {
            bool ok = sdhc_scatter(s, val & HDB_READ);

            s->pending = false;
            sdhc_end(s, ok);
            sdhc_irq(s, INT_DATA_DONE | INT_SD_END |
                     (ok ? INT_OK : INT_FAIL));
        }
        break;
    case HAIMR:
    {
        uint32_t reg = extract32(val, 16, 14);

        if (!(val & HOST_START)) {
            break;
        }
        if (val & HAIMR_WRITE) {
            card_write(s, reg, val >> 8, val);
            /* the driver compares the byte it wrote */
            s->regs[addr / 4] = val & 0xff;
        } else {
            s->regs[addr / 4] = card_read(s, reg);
        }
        break;
    }
    case BIPR:
        s->regs[addr / 4] &= ~val;
        sdhc_irq(s, 0);
        break;
    default:
        s->regs[addr / 4] = val;
        sdhc_irq(s, 0);
        break;
    }
}

static const MemoryRegionOps sdhc_ops = {
    .read = sdhc_read,
    .write = sdhc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

static void sdhc_set_inserted(DeviceState *dev, bool level)
{
    RtsSdhcState *s = RTS_SDHC(dev);

    if (s->present != level) {
        s->present = level;
        sdhc_irq(s, INT_SD);
    }
}

static void rts_sdhc_reset(DeviceState *dev)
{
    RtsSdhcState *s = RTS_SDHC(dev);

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->card, 0, sizeof(s->card));
    s->card[SD_TRANSFER] = XFER_IDLE;
    s->pending = false;
    s->present = sdbus_get_inserted(&s->sdbus);
    sdhc_irq(s, 0);
}

static void rts_sdhc_realize(DeviceState *dev, Error **errp)
{
    RtsSdhcState *s = RTS_SDHC(dev);

    memory_region_init_io(&s->iomem, OBJECT(s), &sdhc_ops, s,
                          TYPE_RTS_SDHC, SDHC_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->irq);
    qbus_init(&s->sdbus, sizeof(s->sdbus), "rts-sd-bus", dev, "sd-bus");
}

static void rts_sdhc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = rts_sdhc_realize;
    device_class_set_legacy_reset(dc, rts_sdhc_reset);
}

static void rts_sd_bus_class_init(ObjectClass *klass, const void *data)
{
    SD_BUS_CLASS(klass)->set_inserted = sdhc_set_inserted;
}

static const TypeInfo rts_sdhc_types[] = {
    {
        .name = TYPE_RTS_SDHC,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(RtsSdhcState),
        .class_init = rts_sdhc_class_init,
    }, {
        .name = "rts-sd-bus",
        .parent = TYPE_SD_BUS,
        .instance_size = sizeof(SDBus),
        .class_init = rts_sd_bus_class_init,
    },
};

DEFINE_TYPES(rts_sdhc_types)
