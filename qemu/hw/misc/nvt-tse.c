/*
 * Novatek NA51068 TSE ("TS MUXER/TS DEMUXER/HWCOPY Engine Integration",
 * "nvt,nvt_tse", 0xFE6E0000, SPI 13): on this chip only its MPEG-2
 * transport-stream demuxer.  Registers from the NT9832x SDK's tse_reg.h;
 * what the engine does with them from the vendor nvt_tse.ko (hdal/comm/tse,
 * the SDK's tse.o: tse_demux_start, tsde_isr, tse_demux_end) and the open
 * driver (opennovatek drivers/na51068/nvt_tse):
 *
 *   0x000 OP_CTRL    bit 0 START, 1 LAST_BLOCK (the input block is the
 *                    list's last), 4 INPUT_RELOAD (IN_ADDR / IN_SIZE hold
 *                    the next input block); reads START while running
 *   0x014 OUTRELOAD  bit n: output n has its next block in OUT_ADDR(n) /
 *                    OUT_SIZE(n)
 *   0x018 CFG        [7:0] the sync byte, [15:8] the adaptation flag
 *   0x040 IN_ADDR    0x050 IN_SIZE [25:0]: the input block (physical)
 *   0x080 INTEN0     0x088 INTSTS0: bit 0 complete, 1 input end
 *   0x084 INTEN1     0x08C INTSTS1: bit n output n full
 *   0x0A0..0x0AC INTEN2..5, 0x0C0 INTEN6; 0x0B0..0x0BC INTSTS2..5, 0x0D0
 *                    INTSTS6: per filter, continuity errors (2), transport
 *                    errors (3), sync byte errors (4), adaptation field
 *                    control errors (5), adaptation field length errors (6)
 *   0x100 + 4n       FILTER n: [12:0] PID, 16 enable, 17 continuity mode
 *                    (check the first packet against [27:24]), [31:28] the
 *                    last continuity counter seen
 *   0x180 + 4n       OUT_ADDR n      0x200 + 4n OUT_SIZE n (the block's
 *                    limit)      0x280 + 4n OUT_TOTAL n (bytes in the block)
 *   (status bits are write-1-to-clear)
 *
 * START takes the input block and every enabled filter's output block and
 * runs the packets through: a packet's PID picks the enabled filters with
 * that PID, and each gets the packet's payload (after the adaptation field)
 * appended to its output.  The input is a stream of 188-byte packets, split
 * anywhere between word-aligned blocks: at the end of a block that is not
 * the last the engine raises "input end" and waits for INPUT_RELOAD.  An
 * output that has no room for the next byte raises "full" and the engine
 * waits for its OUTRELOAD (OUT_TOTAL then starts again from 0), so a block
 * is filled to its limit; at the end of the last input block it raises
 * "complete".  A packet with a bad sync byte, its transport error bit,
 * adaptation_field_control 0 or an adaptation field longer than the packet
 * is dropped and flagged for its filters; a continuity counter out of
 * sequence is flagged, the payload kept.  The adaptation flag in CFG is
 * stored only (what the engine checks it against is not known).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/irq.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include "system/address-spaces.h"
#include "system/dma.h"

#define TYPE_NVT_TSE "nvt-tse"
OBJECT_DECLARE_SIMPLE_TYPE(NvtTseState, NVT_TSE)

#define TSE_SIZE        0x300
#define TSE_OP_CTRL     0x000
#define TSE_OP_START    (1u << 0)
#define TSE_OP_LAST     (1u << 1)
#define TSE_OP_RELOAD   (1u << 4)
#define TSE_OUTRELOAD   0x014
#define TSE_CFG         0x018
#define TSE_IN_ADDR     0x040
#define TSE_IN_SIZE     0x050
#define TSE_INTEN0      0x080
#define TSE_INTEN1      0x084
#define TSE_INTSTS0     0x088
#define TSE_INTSTS1     0x08C
#define TSE_INT_CMPL    (1u << 0)
#define TSE_INT_IN_END  (1u << 1)
#define TSE_FILTER(n)   (0x100 + 4 * (n))
#define TSE_OUT_ADDR(n) (0x180 + 4 * (n))
#define TSE_OUT_SIZE(n) (0x200 + 4 * (n))
#define TSE_OUT_TOTAL(n) (0x280 + 4 * (n))

#define TSE_FILT_EN     (1u << 16)
#define TSE_FILT_MODE   (1u << 17)

#define TSE_PIDS        32
#define TSE_PKT         188
#define TSE_RUN_NS      2000    /* the engine's work shows a little later */

/* the error status / enable pairs, in INTSTS2..6 order */
enum { ERR_CONT, ERR_TEI, ERR_SYNC, ERR_ADAP, ERR_ADAP_LEN, ERR_N };
static const hwaddr tse_err_en[ERR_N] = { 0x0A0, 0x0A4, 0x0A8, 0x0AC, 0x0C0 };
static const hwaddr tse_err_sts[ERR_N] = { 0x0B0, 0x0B4, 0x0B8, 0x0BC, 0x0D0 };

struct NvtTseState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *run;
    uint32_t regs[TSE_SIZE / 4];

    /* the job */
    bool running;
    bool last;                  /* the input block is the last */
    bool wait_input;            /* "input end" raised: wait for a reload */
    uint32_t in_addr, in_left;
    uint32_t full;              /* outputs waiting for their OUTRELOAD */
    uint32_t cc_seen;           /* filters that have seen a counter */
    uint8_t pkt[TSE_PKT];
    uint32_t pkt_fill;          /* bytes of the packet read so far */
    uint32_t deliver;           /* filters still to get its payload */
    uint32_t pay_off, pay_len;  /* the payload within pkt */
    uint32_t done[TSE_PIDS];    /* payload bytes each filter has taken */
};

static uint32_t *reg(NvtTseState *s, hwaddr off)
{
    return &s->regs[off / 4];
}

static void tse_update_irq(NvtTseState *s)
{
    bool level = (*reg(s, TSE_INTSTS0) & *reg(s, TSE_INTEN0)) ||
                 (*reg(s, TSE_INTSTS1) & *reg(s, TSE_INTEN1));
    int i;

    for (i = 0; i < ERR_N; i++) {
        level |= !!(*reg(s, tse_err_sts[i]) & *reg(s, tse_err_en[i]));
    }
    qemu_set_irq(s->irq, level);
}

static void tse_error(NvtTseState *s, int kind, uint32_t filters)
{
    *reg(s, tse_err_sts[kind]) |= filters;
}

/*
 * Check one packet (s->pkt): the filters it is for, its errors, its
 * payload.  Leaves s->deliver the filters that take the payload.
 */
static void tse_packet(NvtTseState *s)
{
    const uint8_t *p = s->pkt;
    uint32_t pid = (p[1] & 0x1F) << 8 | p[2];
    uint32_t afc = (p[3] >> 4) & 3, cc = p[3] & 0xF;
    uint32_t match = 0, off = 4;
    int i;

    s->deliver = 0;
    for (i = 0; i < TSE_PIDS; i++) {
        uint32_t f = *reg(s, TSE_FILTER(i));

        if ((f & TSE_FILT_EN) && (f & 0x1FFF) == pid) {
            match |= 1u << i;
        }
    }
    if (!match) {
        return;
    }
    if (p[0] != (*reg(s, TSE_CFG) & 0xFF)) {
        tse_error(s, ERR_SYNC, match);
        return;
    }
    if (p[1] & 0x80) {
        tse_error(s, ERR_TEI, match);
        return;
    }
    if (afc == 0) {
        tse_error(s, ERR_ADAP, match);
        return;
    }
    if (afc & 2) {
        /* only an adaptation field: 183 bytes; with a payload: up to 182 */
        if (afc == 2 ? p[4] != 183 : p[4] > 182) {
            tse_error(s, ERR_ADAP_LEN, match);
            return;
        }
        off = 5 + p[4];
    }

    for (i = 0; i < TSE_PIDS; i++) {
        uint32_t *f = reg(s, TSE_FILTER(i)), want;

        if (!(match & (1u << i))) {
            continue;
        }
        if (!(afc & 1)) {
            /* no payload: the counter does not move */
            if ((s->cc_seen & (1u << i)) && cc != *f >> 28) {
                tse_error(s, ERR_CONT, 1u << i);
            }
            continue;
        }
        if (s->cc_seen & (1u << i)) {
            want = ((*f >> 28) + 1) & 0xF;
        } else {
            want = *f & TSE_FILT_MODE ? (*f >> 24) & 0xF : cc;
        }
        if (cc != want) {
            tse_error(s, ERR_CONT, 1u << i);
        }
        s->cc_seen |= 1u << i;
        *f = (*f & 0x0FFFFFFF) | cc << 28;
    }
    if (afc & 1) {
        s->deliver = match;
        s->pay_off = off;
        s->pay_len = TSE_PKT - off;
        memset(s->done, 0, sizeof(s->done));
    }
}

/*
 * Give the current packet's payload to filter i, as far as its block
 * allows.  Returns false if the block filled up first.
 */
static bool tse_deliver(NvtTseState *s, int i)
{
    uint32_t total = *reg(s, TSE_OUT_TOTAL(i));
    uint32_t limit = *reg(s, TSE_OUT_SIZE(i));
    uint32_t n = MIN(limit > total ? limit - total : 0,
                     s->pay_len - s->done[i]);

    if (n) {
        dma_memory_write(&address_space_memory,
                         (hwaddr)*reg(s, TSE_OUT_ADDR(i)) + total,
                         s->pkt + s->pay_off + s->done[i], n,
                         MEMTXATTRS_UNSPECIFIED);
        s->done[i] += n;
        *reg(s, TSE_OUT_TOTAL(i)) = total + n;
    }
    if (s->done[i] < s->pay_len) {
        s->full |= 1u << i;
        *reg(s, TSE_INTSTS1) |= 1u << i;
        return false;
    }
    return true;
}

/* Run the job until it ends or waits for the driver */
static void tse_run(void *opaque)
{
    NvtTseState *s = opaque;
    int i;

    while (s->running && !s->full && !s->wait_input) {
        if (s->deliver) {
            for (i = 0; i < TSE_PIDS; i++) {
                if (!(s->deliver & (1u << i))) {
                    continue;
                }
                if (!tse_deliver(s, i)) {
                    break;
                }
                s->deliver &= ~(1u << i);
            }
            continue;
        }
        if (s->pkt_fill == TSE_PKT) {
            s->pkt_fill = 0;
            tse_packet(s);
            continue;
        }
        if (s->in_left) {
            uint32_t n = MIN(s->in_left, TSE_PKT - s->pkt_fill);

            dma_memory_read(&address_space_memory, s->in_addr,
                            s->pkt + s->pkt_fill, n, MEMTXATTRS_UNSPECIFIED);
            s->in_addr += n;
            s->in_left -= n;
            s->pkt_fill += n;
            continue;
        }
        if (!s->last) {
            s->wait_input = true;
            *reg(s, TSE_INTSTS0) |= TSE_INT_IN_END;
            break;
        }
        if (s->pkt_fill) {
            qemu_log_mask(LOG_GUEST_ERROR, "nvt-tse: the input ends %u bytes "
                          "into a packet\n", s->pkt_fill);
        }
        s->running = false;
        *reg(s, TSE_INTSTS0) |= TSE_INT_CMPL;
    }
    tse_update_irq(s);
}

static void tse_kick(NvtTseState *s)
{
    timer_mod(s->run, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + TSE_RUN_NS);
}

static void tse_take_input(NvtTseState *s, uint32_t op)
{
    s->in_addr = *reg(s, TSE_IN_ADDR);
    s->in_left = *reg(s, TSE_IN_SIZE) & 0x3FFFFFF;
    s->last = op & TSE_OP_LAST;
    s->wait_input = false;
}

static void tse_op(NvtTseState *s, uint32_t op)
{
    int i;

    if (op & TSE_OP_RELOAD) {
        if (!s->running || !s->wait_input) {
            qemu_log_mask(LOG_GUEST_ERROR, "nvt-tse: INPUT_RELOAD while "
                          "not waiting for input\n");
            return;
        }
        tse_take_input(s, op);
        tse_kick(s);
        return;
    }
    if (!(op & TSE_OP_START)) {
        return;
    }
    if (s->running) {
        qemu_log_mask(LOG_GUEST_ERROR, "nvt-tse: START while running\n");
        return;
    }
    tse_take_input(s, op);
    s->running = true;
    s->full = s->cc_seen = s->deliver = 0;
    s->pkt_fill = 0;
    for (i = 0; i < TSE_PIDS; i++) {
        *reg(s, TSE_OUT_TOTAL(i)) = 0;
    }
    tse_kick(s);
}

static uint64_t nvt_tse_read(void *opaque, hwaddr off, unsigned size)
{
    NvtTseState *s = opaque;

    switch (off) {
    case TSE_OP_CTRL:
        return (s->running ? TSE_OP_START : 0) |
               (*reg(s, off) & TSE_OP_LAST);
    case TSE_OUTRELOAD:
        return 0;
    default:
        return *reg(s, off);
    }
}

static void nvt_tse_write(void *opaque, hwaddr off, uint64_t val,
                          unsigned size)
{
    NvtTseState *s = opaque;
    uint32_t reload;
    int i;

    if (off >= TSE_OUT_TOTAL(0)) {
        return;                         /* the engine's counts */
    }
    switch (off) {
    case TSE_OP_CTRL:
        *reg(s, off) = val;
        tse_op(s, val);
        return;
    case TSE_OUTRELOAD:
        reload = val & s->full;
        for (i = 0; i < TSE_PIDS; i++) {
            if (reload & (1u << i)) {
                *reg(s, TSE_OUT_TOTAL(i)) = 0;
            }
        }
        s->full &= ~reload;
        if (reload) {
            tse_kick(s);
        }
        return;
    case TSE_INTSTS0:
    case TSE_INTSTS1:
    case 0x0B0 ... 0x0BC:
    case 0x0D0:
        *reg(s, off) &= ~val;
        break;
    default:
        if (off >= TSE_FILTER(0) && off < TSE_FILTER(TSE_PIDS)) {
            /* the last counter is the engine's while it runs */
            val = s->running ? (val & 0x0FFFFFFF) | (*reg(s, off) & ~0x0FFFFFFFu)
                             : val;
        }
        *reg(s, off) = val;
        break;
    }
    tse_update_irq(s);
}

static const MemoryRegionOps nvt_tse_ops = {
    .read = nvt_tse_read,
    .write = nvt_tse_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void nvt_tse_reset(DeviceState *dev)
{
    NvtTseState *s = NVT_TSE(dev);

    timer_del(s->run);
    memset(s->regs, 0, sizeof(s->regs));
    *reg(s, TSE_CFG) = 0x47;
    s->running = s->last = s->wait_input = false;
    s->in_addr = s->in_left = 0;
    s->full = s->cc_seen = s->deliver = 0;
    s->pkt_fill = s->pay_off = s->pay_len = 0;
    memset(s->done, 0, sizeof(s->done));
    qemu_irq_lower(s->irq);
}

static void nvt_tse_init(Object *obj)
{
    NvtTseState *s = NVT_TSE(obj);

    memory_region_init_io(&s->iomem, obj, &nvt_tse_ops, s, TYPE_NVT_TSE,
                          TSE_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    s->run = timer_new_ns(QEMU_CLOCK_VIRTUAL, tse_run, s);
}

static const VMStateDescription vmstate_nvt_tse = {
    .name = TYPE_NVT_TSE,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, NvtTseState, TSE_SIZE / 4),
        VMSTATE_TIMER_PTR(run, NvtTseState),
        VMSTATE_BOOL(running, NvtTseState),
        VMSTATE_BOOL(last, NvtTseState),
        VMSTATE_BOOL(wait_input, NvtTseState),
        VMSTATE_UINT32(in_addr, NvtTseState),
        VMSTATE_UINT32(in_left, NvtTseState),
        VMSTATE_UINT32(full, NvtTseState),
        VMSTATE_UINT32(cc_seen, NvtTseState),
        VMSTATE_UINT8_ARRAY(pkt, NvtTseState, TSE_PKT),
        VMSTATE_UINT32(pkt_fill, NvtTseState),
        VMSTATE_UINT32(deliver, NvtTseState),
        VMSTATE_UINT32(pay_off, NvtTseState),
        VMSTATE_UINT32(pay_len, NvtTseState),
        VMSTATE_UINT32_ARRAY(done, NvtTseState, TSE_PIDS),
        VMSTATE_END_OF_LIST()
    }
};

static void nvt_tse_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Novatek NA51068 TS demuxer engine";
    device_class_set_legacy_reset(dc, nvt_tse_reset);
    dc->vmsd = &vmstate_nvt_tse;
}

static const TypeInfo nvt_tse_info = {
    .name = TYPE_NVT_TSE,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(NvtTseState),
    .instance_init = nvt_tse_init,
    .class_init = nvt_tse_class_init,
};

static void nvt_tse_register_types(void)
{
    type_register_static(&nvt_tse_info);
}

type_init(nvt_tse_register_types)
