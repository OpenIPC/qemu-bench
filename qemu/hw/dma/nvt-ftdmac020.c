/*
 * Faraday FTDMAC020 AHB DMA controller, as on Novatek's NA51068
 * (NT98321 / NT98323) at 0xFA100000 and 0xFA200000 ("dma200", "dma201").
 * The HDAL's kdrv_audioio/nvt_audio.ko records the SSPs' TDM channels
 * through them, one channel per audio channel, each paced by the SSP's
 * request line and cycling through a linked list of buffers.
 *
 *   0x00 INT       TC | error, per channel
 *   0x04 INT_TC    0x08 INT_TC_CLR   0x0C INT_ERR (+ abort << 16)
 *   0x10 INT_ERR_CLR   0x14 TC raw   0x18 ERR raw
 *   0x1C CH_EN     the channels running      0x20 CH_BUSY
 *   0x24 CSR       bit 0 controller enable   0x28 SYNC
 *   0x100 + 0x20 n channel n (8): CSR, CFG, SRC, DST, LLP, SIZE
 *
 * Channel CSR: bit 0 enable, [4:3] / [6:5] destination / source address
 * control (0 increment, 1 decrement, 2 fixed), bit 7 handshake mode,
 * [10:8] / [13:11] destination / source width (1 << n bytes), bit 15
 * abort, [18:16] burst, bit 31 TC mask.  CFG: bits 0..2 TC / error /
 * abort interrupt masks, bit 7 source handshake on request [6:3], bit 13
 * destination handshake on request [12:9], [19:16] the count of linked
 * descriptors loaded (wraps at 16; the vendor polls it for progress).
 * SIZE: source-width units.  A descriptor (LLP, 8-byte aligned): SRC,
 * DST, LLP, CTRL (bit 28 TC mask, [27:25] / [24:22] source / destination
 * width, [21:20] / [19:18] source / destination address control), SIZE.
 *
 * Without a handshake a started channel runs its whole chain at once.
 * With one it moves a unit (one source-width read, the same bytes
 * written) at a time while its "drq" input is up, so a peripheral that
 * lowers its request when its FIFO runs dry paces it; SRC, DST and SIZE
 * follow the transfer.  A chain whose last LLP points back runs for ever:
 * past D20_MAX_UNITS units and descriptor loads in one go the rest waits
 * for a timer, so the guest keeps running.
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

#define TYPE_NVT_FTDMAC020 "nvt-ftdmac020"
OBJECT_DECLARE_SIMPLE_TYPE(NvtDmac020State, NVT_FTDMAC020)

#define D20_INT         0x00
#define D20_INT_TC      0x04
#define D20_INT_TC_CLR  0x08
#define D20_INT_ERR     0x0C
#define D20_INT_ERR_CLR 0x10
#define D20_TC_RAW      0x14
#define D20_ERR_RAW     0x18
#define D20_CH_EN       0x1C
#define D20_CH_BUSY     0x20
#define D20_CSR         0x24
#define D20_REVISION    0x30
#define D20_FEATURE     0x34
#define D20_GLOBAL      (0x100 / 4)
#define D20_CH_BASE     0x100
#define D20_CH_STRIDE   0x20
#define D20_CHANNELS    8
#define D20_DRQS        16
#define D20_MAX_UNITS   (1u << 20)     /* units + descriptors in one go */
#define D20_PAUSE_NS    100000         /* before the rest of it */

enum { C_CSR, C_CFG, C_SRC, C_DST, C_LLP, C_SIZE, C_REGS };

#define CSR_EN          (1u << 0)
#define CSR_ABT         (1u << 15)
#define CSR_TC_MSK      (1u << 31)
#define CSR_DSTAD(c)    (((c) >> 3) & 3)
#define CSR_SRCAD(c)    (((c) >> 5) & 3)
#define CSR_DSTW(c)     (1u << MIN(((c) >> 8) & 7, 2))
#define CSR_SRCW(c)     (1u << MIN(((c) >> 11) & 7, 2))
#define CFG_TC_MSK      (1u << 0)
#define CFG_ERR_MSK     (1u << 1)
#define CFG_SRC_HE      (1u << 7)
#define CFG_DST_HE      (1u << 13)
#define CFG_LLP_CNT     (0xFu << 16)

struct NvtDmac020State {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    AddressSpace *as;
    uint32_t regs[D20_GLOBAL];
    uint32_t ch[D20_CHANNELS][C_REGS];
    uint32_t tc_raw, err_raw;
    uint32_t drq;               /* request lines up */
    bool busy;                  /* moving data (requests may change) */
    uint32_t steps;             /* units and descriptors in this go */
    QEMUTimer *timer;           /* the rest of a go that ran out of steps */
};

static void d20_update(NvtDmac020State *s)
{
    uint32_t tc = 0, err = 0;
    int n;

    for (n = 0; n < D20_CHANNELS; n++) {
        if ((s->tc_raw & (1u << n)) && !(s->ch[n][C_CFG] & CFG_TC_MSK)) {
            tc |= 1u << n;
        }
        if ((s->err_raw & (0x10001u << n)) && !(s->ch[n][C_CFG] & CFG_ERR_MSK)) {
            err |= s->err_raw & (0x10001u << n);
        }
    }
    s->regs[D20_INT_TC / 4] = tc;
    s->regs[D20_INT_ERR / 4] = err;
    qemu_set_irq(s->irq, tc || err);
}

static int d20_drq_of(NvtDmac020State *s, int n)
{
    uint32_t cfg = s->ch[n][C_CFG];

    if (cfg & CFG_SRC_HE) {
        return (cfg >> 3) & 0xF;
    }
    if (cfg & CFG_DST_HE) {
        return (cfg >> 9) & 0xF;
    }
    return -1;
}

static void d20_advance(uint32_t *a, unsigned ctl, unsigned w)
{
    if (ctl == 0) {
        *a += w;
    } else if (ctl == 1) {
        *a -= w;
    }
}

/* The next descriptor, or the end: false when the channel stops. */
static bool d20_next(NvtDmac020State *s, int n)
{
    uint32_t *c = s->ch[n];
    uint32_t lld[5], ctrl, csr;

    s->steps++;
    if (!(c[C_CSR] & CSR_TC_MSK)) {
        s->tc_raw |= 1u << n;
    }
    if (!c[C_LLP]) {
        c[C_CSR] &= ~CSR_EN;
        return false;
    }
    if (dma_memory_read(s->as, c[C_LLP] & ~3u, lld, sizeof(lld),
                        MEMTXATTRS_UNSPECIFIED)) {
        s->err_raw |= 1u << n;
        c[C_CSR] &= ~CSR_EN;
        return false;
    }
    ctrl = le32_to_cpu(lld[3]);
    c[C_SRC] = le32_to_cpu(lld[0]);
    c[C_DST] = le32_to_cpu(lld[1]);
    c[C_LLP] = le32_to_cpu(lld[2]);
    c[C_SIZE] = le32_to_cpu(lld[4]) & 0x3FFFFF;
    /* the descriptor's widths and address controls replace the CSR's */
    csr = c[C_CSR] & ~(0x3Fu << 8 | 0xFu << 3 | 3u << 1 | CSR_TC_MSK);
    csr |= ((ctrl >> 25) & 7) << 11 | ((ctrl >> 22) & 7) << 8;
    csr |= ((ctrl >> 20) & 3) << 5 | ((ctrl >> 18) & 3) << 3;
    csr |= ((ctrl >> 17) & 1) << 2 | ((ctrl >> 16) & 1) << 1;
    if (ctrl & (1u << 28)) {
        csr |= CSR_TC_MSK;
    }
    c[C_CSR] = csr;
    c[C_CFG] = (c[C_CFG] & ~CFG_LLP_CNT) |
               ((c[C_CFG] + (1u << 16)) & CFG_LLP_CNT);
    return true;
}

/* One unit of channel n: false when it stopped. */
static bool d20_unit(NvtDmac020State *s, int n)
{
    uint32_t *c = s->ch[n];
    uint32_t csr = c[C_CSR];
    unsigned sw = CSR_SRCW(csr);
    uint8_t buf[4];

    while (!c[C_SIZE]) {
        if (s->steps >= D20_MAX_UNITS) {
            return true;            /* empty descriptors: the rest later */
        }
        if (!d20_next(s, n)) {
            return false;
        }
        csr = c[C_CSR];
        sw = CSR_SRCW(csr);
    }
    s->steps++;
    if (dma_memory_read(s->as, c[C_SRC], buf, sw, MEMTXATTRS_UNSPECIFIED) ||
        dma_memory_write(s->as, c[C_DST], buf, sw, MEMTXATTRS_UNSPECIFIED)) {
        qemu_log_mask(LOG_GUEST_ERROR, "nvt-ftdmac020: channel %d bus error "
                      "(src 0x%x dst 0x%x)\n", n, c[C_SRC], c[C_DST]);
        s->err_raw |= 1u << n;
        c[C_CSR] &= ~CSR_EN;
        return false;
    }
    d20_advance(&c[C_SRC], CSR_SRCAD(csr), sw);
    d20_advance(&c[C_DST], CSR_DSTAD(csr), sw);
    c[C_SIZE]--;
    if (!c[C_SIZE]) {
        return d20_next(s, n);
    }
    return true;
}

/* Move what the requests allow; a peripheral may lower one meanwhile. */
static void d20_run(NvtDmac020State *s)
{
    bool more = true;
    int n;

    if (s->busy || !(s->regs[D20_CSR / 4] & 1)) {
        return;
    }
    s->busy = true;
    s->steps = 0;
    while (more) {
        if (s->steps >= D20_MAX_UNITS) {
            timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      D20_PAUSE_NS);
            break;
        }
        more = false;
        for (n = 0; n < D20_CHANNELS; n++) {
            int line;

            if (!(s->ch[n][C_CSR] & CSR_EN)) {
                continue;
            }
            line = d20_drq_of(s, n);
            if (line < 0) {
                bool on = true;

                while (on && s->steps < D20_MAX_UNITS) {
                    on = d20_unit(s, n);
                }
                more |= on;
                continue;
            }
            if ((s->drq >> line) & 1) {
                d20_unit(s, n);
                more = true;
            }
        }
    }
    s->busy = false;
    d20_update(s);
}

static void d20_timer(void *opaque)
{
    d20_run(opaque);
}

static void d20_drq(void *opaque, int line, int level)
{
    NvtDmac020State *s = opaque;

    if (level) {
        s->drq |= 1u << line;
        d20_run(s);
    } else {
        s->drq &= ~(1u << line);
    }
}

static uint64_t d20_read(void *opaque, hwaddr offset, unsigned size)
{
    NvtDmac020State *s = opaque;
    uint32_t v = 0;
    int n;

    if (offset >= D20_CH_BASE &&
        offset < D20_CH_BASE + D20_CHANNELS * D20_CH_STRIDE) {
        hwaddr o = offset - D20_CH_BASE;
        unsigned r = (o % D20_CH_STRIDE) / 4;

        return r < C_REGS ? s->ch[o / D20_CH_STRIDE][r] : 0;
    }
    switch (offset) {
    case D20_INT:
        return s->regs[D20_INT_TC / 4] | (s->regs[D20_INT_ERR / 4] & 0xFF) |
               ((s->regs[D20_INT_ERR / 4] >> 16) & 0xFF);
    case D20_TC_RAW:
        return s->tc_raw;
    case D20_ERR_RAW:
        return s->err_raw;
    case D20_CH_EN:
    case D20_CH_BUSY:
        for (n = 0; n < D20_CHANNELS; n++) {
            if (s->ch[n][C_CSR] & CSR_EN) {
                v |= 1u << n;
            }
        }
        return v;
    case D20_REVISION:
        return 0x00011104;
    case D20_FEATURE:
        return 0x00008108;
    case D20_INT_TC_CLR:
    case D20_INT_ERR_CLR:
        return 0;
    default:
        return offset < D20_CH_BASE ? s->regs[offset / 4] : 0;
    }
}

static void d20_write(void *opaque, hwaddr offset, uint64_t val,
                      unsigned size)
{
    NvtDmac020State *s = opaque;

    if (offset >= D20_CH_BASE &&
        offset < D20_CH_BASE + D20_CHANNELS * D20_CH_STRIDE) {
        hwaddr o = offset - D20_CH_BASE;
        int n = o / D20_CH_STRIDE;
        unsigned r = (o % D20_CH_STRIDE) / 4;

        if (r >= C_REGS) {
            return;
        }
        if (r == C_CSR && (val & CSR_ABT)) {
            if (s->ch[n][C_CSR] & CSR_EN) {
                s->err_raw |= 1u << (n + 16);
            }
            val &= ~(CSR_ABT | CSR_EN);
        }
        if (r == C_CFG) {   /* the descriptor count is the controller's */
            val = (val & ~CFG_LLP_CNT) | (s->ch[n][C_CFG] & CFG_LLP_CNT);
        }
        s->ch[n][r] = val;
        if (r == C_CSR && (val & CSR_EN)) {
            d20_run(s);
        }
        d20_update(s);
        return;
    }
    switch (offset) {
    case D20_INT_TC_CLR:
        s->tc_raw &= ~val;
        break;
    case D20_INT_ERR_CLR:
        s->err_raw &= ~val;
        break;
    case D20_INT:
    case D20_INT_TC:
    case D20_INT_ERR:
    case D20_TC_RAW:
    case D20_ERR_RAW:
    case D20_CH_EN:
    case D20_CH_BUSY:
    case D20_REVISION:
    case D20_FEATURE:
        return;
    default:
        if (offset < D20_CH_BASE) {
            s->regs[offset / 4] = val;
        }
        break;
    }
    d20_run(s);
    d20_update(s);
}

static const MemoryRegionOps d20_ops = {
    .read = d20_read,
    .write = d20_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void d20_reset(DeviceState *dev)
{
    NvtDmac020State *s = NVT_FTDMAC020(dev);

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->ch, 0, sizeof(s->ch));
    s->tc_raw = s->err_raw = 0;
    s->drq = 0;                 /* the peripherals' requests fall with them */
    s->busy = false;
    timer_del(s->timer);
    qemu_irq_lower(s->irq);
}

static void d20_init(Object *obj)
{
    NvtDmac020State *s = NVT_FTDMAC020(obj);

    memory_region_init_io(&s->iomem, obj, &d20_ops, s, TYPE_NVT_FTDMAC020,
                          0x1000);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    s->as = &address_space_memory;
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, d20_timer, s);
    qdev_init_gpio_in_named(DEVICE(obj), d20_drq, "drq", D20_DRQS);
}

static void d20_finalize(Object *obj)
{
    timer_free(NVT_FTDMAC020(obj)->timer);
}

static const VMStateDescription vmstate_d20 = {
    .name = TYPE_NVT_FTDMAC020,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, NvtDmac020State, D20_GLOBAL),
        VMSTATE_UINT32_2DARRAY(ch, NvtDmac020State, D20_CHANNELS, C_REGS),
        VMSTATE_UINT32(tc_raw, NvtDmac020State),
        VMSTATE_UINT32(err_raw, NvtDmac020State),
        VMSTATE_UINT32(drq, NvtDmac020State),
        VMSTATE_TIMER_PTR(timer, NvtDmac020State),
        VMSTATE_END_OF_LIST()
    }
};

static void d20_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, d20_reset);
    dc->vmsd = &vmstate_d20;
}

static const TypeInfo d20_info = {
    .name          = TYPE_NVT_FTDMAC020,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(NvtDmac020State),
    .instance_init = d20_init,
    .instance_finalize = d20_finalize,
    .class_init    = d20_class_init,
};

static void d20_register_types(void)
{
    type_register_static(&d20_info);
}

type_init(d20_register_types)
