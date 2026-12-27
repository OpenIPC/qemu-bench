/*
 * Molchip dma64 controller ("molchip,dma64"): 32 channels
 *
 * Global registers at 0, channel n's sixteen at 0x1000 + 0x40 * n, and at
 * 0x2000 + 4 * r the channel (plus one) that request line r drives.  An
 * enabled channel runs when software requests it or its "req" GPIO input is
 * up.  A whole transaction, or link list, runs at once -- except that in
 * fragment mode a line gets one fragment at a time for as long as it is up:
 * a byte to or from a UART, 128 to or from an I2S.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/irq.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include "qom/object.h"

#define TYPE_MC_DMA64 "mc-dma64"
OBJECT_DECLARE_SIMPLE_TYPE(McDma64State, MC_DMA64)

#define DMA_SIZE            0x3000
#define DMA_CHAN_BASE       0x1000
#define DMA_CID_BASE        0x2000
#define DMA_CHANS           32
#define DMA_REQS            64
#define DMA_MAX_NODES       4096

#define R_INT_RAW           (0x10 / 4)
#define R_INT_MASKED        (0x14 / 4)
#define R_EN_STATUS         (0x1C / 4)
#define DMA_NCOMMON         24

enum {
    C_PAUSE, C_REQ, C_CFG, C_INT, C_SRC, C_DST, C_FRAG, C_BLK,
    C_TRSC, C_STEP, C_WRAP_PTR, C_WRAP_TO, C_LLIST, C_FRAG_STEP,
    C_SRC_BLK_STEP, C_DST_BLK_STEP, C_NREGS
};

#define CFG_EN              (1u << 0)
#define CFG_LLIST           (1u << 4)
#define PAUSE_EN            (1u << 0)
#define PAUSE_STATE         (1u << 2)
#define INT_BITS            0x1F
#define INT_DONE            0x0F
#define INT_LLIST           (1u << 3)
#define FRAG_LLIST_END      (1u << 19)
#define FRAG_FIX_EN         (1u << 20)
#define FRAG_FIX_DST        (1u << 21)
#define FRAG_MODE(v)        (((v) >> 24) & 3)       /* 0: fragment */
#define INT_FRAG            (1u << 0)
#define LEN_MASK            0x1FFFF
#define TRSC_MASK           0x0FFFFFFF

struct McDma64State {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    uint64_t lines;

    uint32_t common[DMA_NCOMMON];
    uint32_t cid[DMA_REQS];
    uint32_t ch[DMA_CHANS][C_NREGS];
    uint32_t raw[DMA_CHANS];
    bool loaded[DMA_CHANS];     /* on a node, fragment by fragment */
    bool busy[DMA_CHANS];       /* in mc_dma64_fragments() */
};

static void mc_dma64_update_irq(McDma64State *s)
{
    uint32_t raw = 0, masked = 0;

    for (int i = 0; i < DMA_CHANS; i++) {
        raw |= (uint32_t)!!s->raw[i] << i;
        masked |= (uint32_t)!!(s->raw[i] & s->ch[i][C_INT] & INT_BITS) << i;
    }
    s->common[R_INT_RAW] = raw;
    s->common[R_INT_MASKED] = masked;
    qemu_set_irq(s->irq, masked != 0);
}

static void mc_dma64_node(uint32_t *c)
{
    AddressSpace *as = &address_space_memory;
    uint32_t len = c[C_TRSC] & TRSC_MASK, blk = c[C_BLK] & LEN_MASK;
    unsigned ssz = 1u << (c[C_FRAG] >> 30), dsz = 1u << ((c[C_FRAG] >> 28) & 3);
    bool fix = c[C_FRAG] & FRAG_FIX_EN, fix_dst = c[C_FRAG] & FRAG_FIX_DST;
    int sstep = (int16_t)c[C_STEP], dstep = (int16_t)(c[C_STEP] >> 16);
    hwaddr src = c[C_SRC], dst = c[C_DST];
    uint32_t done = 0, spos = 0, dpos = 0;
    uint8_t buf[4096], unit[8];

    if (!len) {
        len = blk ? blk : c[C_FRAG] & LEN_MASK;
    }
    if (!fix && sstep == ssz && dstep == dsz && !c[C_SRC_BLK_STEP] &&
        !c[C_DST_BLK_STEP] && !c[C_FRAG_STEP]) {
        while (done < len) {
            uint32_t n = MIN(len - done, sizeof(buf));

            dma_memory_read(as, src + done, buf, n, MEMTXATTRS_UNSPECIFIED);
            dma_memory_write(as, dst + done, buf, n, MEMTXATTRS_UNSPECIFIED);
            done += n;
        }
        c[C_SRC] += len;
        c[C_DST] += len;
        return;
    }
    if (fix && fix_dst) {
        dstep = 0;
    } else if (fix) {
        sstep = 0;
    }
    ssz = MIN(ssz, dsz);
    while (done < len) {
        uint32_t n = MIN(ssz, len - done);

        dma_memory_read(as, src + spos, unit, n, MEMTXATTRS_UNSPECIFIED);
        dma_memory_write(as, dst + dpos, unit, n, MEMTXATTRS_UNSPECIFIED);
        done += n;
        spos += sstep;
        dpos += dstep;
        if (blk && done % blk == 0) {
            spos += c[C_SRC_BLK_STEP];
            dpos += c[C_DST_BLK_STEP];
        }
    }
    c[C_SRC] = src + spos;
    c[C_DST] = dst + dpos;
}

static bool mc_dma64_line(McDma64State *s, int chan)
{
    for (int i = 0; i < DMA_REQS; i++) {
        if (s->cid[i] == chan + 1 && (s->lines >> i & 1)) {
            return true;
        }
    }
    return false;
}

/* Load the node C_LLIST points at. */
static void mc_dma64_load(uint32_t *c)
{
    uint32_t lli[12];

    dma_memory_read(&address_space_memory, c[C_LLIST], lli, sizeof(lli),
                    MEMTXATTRS_UNSPECIFIED);
    for (int i = 0; i < ARRAY_SIZE(lli); i++) {
        c[C_SRC + i] = le32_to_cpu(lli[i]);
    }
}

/*
 * Fragment mode on a "req" line: the peripheral lowers the line, from
 * within the access, once it has nothing more to give.  C_TRSC counts down
 * and C_DST up as it goes: mc_dma64_uart.c reads the first to learn how
 * much has come in, and writes both to keep its ring going.
 */
static void mc_dma64_fragments(McDma64State *s, int chan)
{
    uint32_t *c = s->ch[chan];

    if (s->busy[chan]) {
        return;
    }
    s->busy[chan] = true;
    while ((c[C_CFG] & CFG_EN) && !(c[C_PAUSE] & PAUSE_EN) &&
           mc_dma64_line(s, chan)) {
        uint32_t node[C_NREGS], n = MAX(c[C_FRAG] & LEN_MASK, 1);

        if ((c[C_CFG] & CFG_LLIST) && !s->loaded[chan]) {
            mc_dma64_load(c);
            s->loaded[chan] = true;
            continue;
        }
        n = MIN(n, MAX(c[C_TRSC] & TRSC_MASK, 1));
        memcpy(node, c, sizeof(node));
        node[C_TRSC] = n;
        mc_dma64_node(node);
        c[C_SRC] = node[C_SRC];
        c[C_DST] = node[C_DST];
        s->raw[chan] |= INT_FRAG;
        c[C_TRSC] -= MIN(n, c[C_TRSC]);
        if (c[C_TRSC] & TRSC_MASK) {
            continue;
        }
        s->loaded[chan] = false;
        if ((c[C_CFG] & CFG_LLIST) && !(c[C_FRAG] & FRAG_LLIST_END) &&
            c[C_LLIST]) {
            /* sound: a ring of nodes, an interrupt for each */
            s->raw[chan] |= INT_DONE & ~INT_LLIST;
            continue;
        }
        c[C_CFG] &= ~CFG_EN;
        s->raw[chan] |= c[C_CFG] & CFG_LLIST ? INT_DONE
                                             : INT_DONE & ~INT_LLIST;
    }
    s->busy[chan] = false;
}

static void mc_dma64_run(McDma64State *s, int chan)
{
    uint32_t *c = s->ch[chan];
    uint32_t ints = INT_DONE & ~INT_LLIST;

    if (!(c[C_CFG] & CFG_EN) || (c[C_PAUSE] & PAUSE_EN) ||
        s->busy[chan]) {
        return;
    }
    if (!(c[C_REQ] & 1)) {
        uint32_t frag = c[C_FRAG];

        if (!mc_dma64_line(s, chan)) {
            return;
        }
        if ((c[C_CFG] & CFG_LLIST) && !s->loaded[chan]) {
            dma_memory_read(&address_space_memory, c[C_LLIST] + 8, &frag,
                            sizeof(frag), MEMTXATTRS_UNSPECIFIED);
            frag = le32_to_cpu(frag);
        }
        if (FRAG_MODE(frag) == 0) {
            mc_dma64_fragments(s, chan);
            return;
        }
    }
    if (c[C_CFG] & CFG_LLIST) {
        bool end = false;
        int n;

        for (n = 0; !end && c[C_LLIST] && n < DMA_MAX_NODES; n++) {
            mc_dma64_load(c);
            end = c[C_FRAG] & FRAG_LLIST_END;
            mc_dma64_node(c);
        }
        if (n == DMA_MAX_NODES) {
            qemu_log_mask(LOG_UNIMP, "mc-dma64: channel %d: list without an "
                          "end\n", chan);
        }
        ints |= INT_LLIST;
    } else {
        mc_dma64_node(c);
    }
    c[C_REQ] &= ~1;
    c[C_CFG] &= ~CFG_EN;
    s->raw[chan] |= ints;
}

static void mc_dma64_set_req(void *opaque, int n, int level)
{
    McDma64State *s = opaque;

    s->lines = deposit64(s->lines, n, 1, !!level);
    if (level && s->cid[n] && s->cid[n] <= DMA_CHANS) {
        mc_dma64_run(s, s->cid[n] - 1);
        mc_dma64_update_irq(s);
    }
}

static uint64_t mc_dma64_read(void *opaque, hwaddr off, unsigned size)
{
    McDma64State *s = opaque;
    uint32_t en = 0;

    if (off >= DMA_CID_BASE) {
        off = (off - DMA_CID_BASE) / 4;
        return off < DMA_REQS ? s->cid[off] : 0;
    }
    if (off >= DMA_CHAN_BASE) {
        int chan = (off - DMA_CHAN_BASE) / 0x40, r = (off % 0x40) / 4;
        uint32_t *c;

        if (chan >= DMA_CHANS) {
            return 0;
        }
        c = s->ch[chan];
        switch (r) {
        case C_PAUSE:
            return c[r] | (c[r] & PAUSE_EN ? PAUSE_STATE : 0);
        case C_INT:
            return (c[r] & INT_BITS) | s->raw[chan] << 8 |
                   (s->raw[chan] & c[r] & INT_BITS) << 16;
        default:
            return c[r];
        }
    }
    off /= 4;
    if (off == R_EN_STATUS) {
        for (int i = 0; i < DMA_CHANS; i++) {
            en |= (s->ch[i][C_CFG] & CFG_EN) << i;
        }
        return en;
    }
    return off < DMA_NCOMMON ? s->common[off] : 0;
}

static void mc_dma64_write(void *opaque, hwaddr off, uint64_t val,
                           unsigned size)
{
    McDma64State *s = opaque;

    if (off >= DMA_CID_BASE) {
        off = (off - DMA_CID_BASE) / 4;
        if (off < DMA_REQS) {
            s->cid[off] = val;
            /* the driver maps the request after it enables the channel */
            if (val && val <= DMA_CHANS) {
                mc_dma64_run(s, val - 1);
                mc_dma64_update_irq(s);
            }
        }
        return;
    }
    if (off >= DMA_CHAN_BASE) {
        int chan = (off - DMA_CHAN_BASE) / 0x40, r = (off % 0x40) / 4;

        if (chan >= DMA_CHANS) {
            return;
        }
        if (r == C_INT) {
            s->ch[chan][r] = val & INT_BITS;
            s->raw[chan] &= ~(val >> 24 & INT_BITS);
        } else {
            s->ch[chan][r] = val;
        }
        if (r == C_CFG && !(val & CFG_EN)) {
            s->loaded[chan] = false;
        }
        if (r == C_REQ || r == C_CFG || r == C_LLIST || r == C_PAUSE) {
            mc_dma64_run(s, chan);
        }
        mc_dma64_update_irq(s);
        return;
    }
    off /= 4;
    if (off < DMA_NCOMMON && off != R_INT_RAW && off != R_INT_MASKED) {
        s->common[off] = val;
    }
}

static const MemoryRegionOps mc_dma64_ops = {
    .read = mc_dma64_read,
    .write = mc_dma64_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void mc_dma64_reset(DeviceState *dev)
{
    McDma64State *s = MC_DMA64(dev);

    memset(s->common, 0, sizeof(s->common));
    memset(s->cid, 0, sizeof(s->cid));
    memset(s->ch, 0, sizeof(s->ch));
    memset(s->raw, 0, sizeof(s->raw));
    memset(s->loaded, 0, sizeof(s->loaded));
}

static void mc_dma64_init(Object *obj)
{
    McDma64State *s = MC_DMA64(obj);

    memory_region_init_io(&s->iomem, obj, &mc_dma64_ops, s, TYPE_MC_DMA64,
                          DMA_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    qdev_init_gpio_in_named(DEVICE(obj), mc_dma64_set_req, "req", DMA_REQS);
}

static const VMStateDescription vmstate_mc_dma64 = {
    .name = TYPE_MC_DMA64,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(common, McDma64State, DMA_NCOMMON),
        VMSTATE_UINT32_ARRAY(cid, McDma64State, DMA_REQS),
        VMSTATE_UINT32_2DARRAY(ch, McDma64State, DMA_CHANS, C_NREGS),
        VMSTATE_UINT32_ARRAY(raw, McDma64State, DMA_CHANS),
        VMSTATE_UINT64(lines, McDma64State),
        VMSTATE_BOOL_ARRAY(loaded, McDma64State, DMA_CHANS),
        VMSTATE_END_OF_LIST()
    }
};

static void mc_dma64_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->vmsd = &vmstate_mc_dma64;
    device_class_set_legacy_reset(dc, mc_dma64_reset);
}

static const TypeInfo mc_dma64_info = {
    .name          = TYPE_MC_DMA64,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(McDma64State),
    .instance_init = mc_dma64_init,
    .class_init    = mc_dma64_class_init,
};

static void mc_dma64_register_types(void)
{
    type_register_static(&mc_dma64_info);
}

type_init(mc_dma64_register_types)
