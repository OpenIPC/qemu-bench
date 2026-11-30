/*
 * HiSilicon JPGD, the hardware JPEG decoder of the Hi3536CV100 /
 * Hi3536DV100 (and of the HiSTB parts)
 *
 * The driver parses the JPEG headers itself and programs the block with
 * the picture's geometry, the quantisers and the Huffman tables in the
 * block's own packed forms, then points it at the entropy-coded data. The
 * model rebuilds the tables from those registers, decodes the scan
 * (jpeg-dec.c) and writes the picture as the block does: 4:2:0 semi-planar
 * with Cr first (NV21), whatever the stream's chroma subsampling.
 *
 * Registers, from the vendor U-Boot (product/hiosd/dec: hi_drv_jpeg_reg.h,
 * hi_JpegDecode.c, jpeg_hdec_table.c) and the HiSTB driver of the same
 * block (histb-jpgd.c, whose comments record what the silicon did):
 *   0x000 START       [0] run, [1] busy (reads 1 while decoding)
 *   0x004 RESUME      2 = a new stream (the continue path is not modelled)
 *   0x00c STRIDE      luma [15:0], chroma [31:16], bytes
 *   0x010 PICSIZE     the picture in MCUs: x [15:0], y [31:16]
 *   0x014 PICTYPE     0 4:0:0, 3 4:2:0, 4 4:2:2 (2x1), 5 4:2:2 (1x2), 6 4:4:4
 *   0x018 TIME        the decode's cycles (a count, nothing more)
 *   0x020 STADDR / 0x024 ENDADDR   the stream buffer the block may read
 *   0x028 STADD  / 0x02c ENDADD    the entropy-coded data in it
 *   0x030 YSTADDR / 0x034 UVSTADDR the output planes
 *   0x040 SCALE (0x3c: 1:1), 0x044 OUTTYPE (4: YUV 4:2:0 semi-planar)
 *   0x100 INT         [0] finish, [1] error, [2] stream used up ("continue");
 *                     write 1 to clear
 *   0x104 INTMASK     1 = masked from the interrupt line (INT still latches)
 *   0x124 SAMPLINGFACTOR  per component (H << 4 | V): Y [23:16], Cb [15:8],
 *                     Cr [7:0]; the MCU's block layout
 *   0x128 DRI         the restart interval, in MCUs
 *   0x200 QUANT       64 words in raster order: Y [7:0], Cb [15:8], Cr [23:16]
 *   0x300 HDCTABLE    12 words, one per DC symbol: luma length [11:8] and
 *                     code [7:0], chroma length [23:20] and code [19:12]
 *   0x340 HACMINTABLE 8 words: per code length the first canonical code's
 *                     low byte, luma (lengths 2i+1, 2i+2) in [15:0], chroma
 *                     above; 0xff from the first unused length on
 *   0x360 HACBASETABLE 8 words: symbol index - first code, low byte, same
 *                     packing
 *   0x400 HACSYMTABLE 176 words: the AC symbols, luma [7:0], chroma [15:8]
 * The tables keep only a code's low byte. Canonical codes of one length are
 * consecutive, so the full ones follow from the counts, which the model
 * recovers from the per-length first codes (two consecutive ones differ by
 * twice the count). The base table must agree with what that gives, or the
 * driver has programmed something the block cannot decode: error.
 *
 * What the block refuses (HiSTB measurements): 4:4:4 sets the error bit.
 * 4:0:0 writes luma alone. A 4:2:2 stream is stored 4:2:0: the chroma
 * plane's second half stays untouched. A table the driver could not pack
 * (no code of a length the stream uses), a broken stream or one that ends
 * inside the picture end in error (the last as "continue", bit 2).
 *
 * START latches the registers and sets busy; 2 ms of virtual time later the
 * picture is decoded from them and written, and finish (or error) is
 * raised as the busy bit drops. The CRG's reset bit for the block ("reset"
 * input, from hisi-crg) clears the registers and, while busy, aborts the
 * decode before it has written anything.
 *
 * Copyright (c) 2026 OpenIPC
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/units.h"
#include "qemu/timer.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include "jpeg-dec.h"

#define TYPE_HISI_JPGD "hisi-jpgd"
OBJECT_DECLARE_SIMPLE_TYPE(HisiJpgdState, HISI_JPGD)

#define JPGD_SIZE           0x10000
#define JPGD_NREGS          (0x800 / 4)     /* the register file */

#define JPGD_START          0x000
#define JPGD_START_RUN      (1 << 0)
#define JPGD_START_BUSY     (1 << 1)
#define JPGD_STRIDE         0x00c
#define JPGD_PICSIZE        0x010
#define JPGD_PICTYPE        0x014
#define JPGD_TIME           0x018
#define JPGD_STADDR         0x020
#define JPGD_ENDADDR        0x024
#define JPGD_STADD          0x028
#define JPGD_ENDADD         0x02c
#define JPGD_YSTADDR        0x030
#define JPGD_UVSTADDR       0x034
#define JPGD_INT            0x100
#define JPGD_INTMASK        0x104
#define JPGD_INT_FINISH     (1 << 0)
#define JPGD_INT_ERROR      (1 << 1)
#define JPGD_INT_CONTINUE   (1 << 2)
#define JPGD_SAMPLING       0x124
#define JPGD_DRI            0x128
#define JPGD_QUANT          0x200
#define JPGD_HDC            0x300
#define JPGD_HACMIN         0x340
#define JPGD_HACBASE        0x360
#define JPGD_HACSYM         0x400
#define JPGD_HACSYM_WORDS   176

#define JPGD_PIC_400        0
#define JPGD_PIC_420        3
#define JPGD_PIC_422_21     4
#define JPGD_PIC_422_12     5
#define JPGD_PIC_444        6

#define JPGD_MAX_STREAM     (64 * MiB)
#define JPGD_DECODE_NS      (2 * SCALE_MS)

struct HisiJpgdState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    QEMUTimer *done;
    qemu_irq irq;
    bool in_reset;
    uint32_t result;            /* INT bits the running decode ends with */
    bool trace;

    uint32_t regs[JPGD_NREGS];
    uint32_t job[JPGD_NREGS];   /* the registers as START latched them */
};

static inline uint32_t jr(HisiJpgdState *s, uint32_t off)
{
    return s->regs[off / 4];
}

/* the running job's registers */
static inline uint32_t jj(HisiJpgdState *s, uint32_t off)
{
    return s->job[off / 4];
}

static void jpgd_update_irq(HisiJpgdState *s)
{
    qemu_set_irq(s->irq, !!(jr(s, JPGD_INT) & ~jr(s, JPGD_INTMASK) & 0x3f));
}

/*
 * The DC table of one class (0 luma, 1 chroma) from HDCTABLE. Symbols are
 * slots; a slot's length and the low byte of its code place it among the
 * canonical codes.
 */
static bool jpgd_dc_table(HisiJpgdState *s, int cls, JpegDecTable *t,
                          const char **err)
{
    int len[12], code8[12], count[17] = { 0 }, first[17], pos[17];
    int sym, l, code = 0, n = 0;

    memset(t, 0, sizeof(*t));
    for (sym = 0; sym < 12; sym++) {
        uint32_t w = jj(s, JPGD_HDC + 4 * sym);

        len[sym] = cls ? (w >> 20) & 0xf : (w >> 8) & 0xf;
        code8[sym] = cls ? (w >> 12) & 0xff : w & 0xff;
        count[len[sym]]++;
    }
    for (l = 1; l <= 16; l++) {
        first[l] = code;
        pos[l] = n;
        n += count[l];
        code = (code + count[l]) << 1;
        t->bits[l] = count[l];
    }
    for (sym = 0; sym < 12; sym++) {
        int k;

        if (!len[sym]) {
            continue;
        }
        k = (code8[sym] - first[len[sym]]) & 0xff;
        if (k >= count[len[sym]]) {
            *err = "DC code outside its length's run";
            return false;
        }
        t->val[pos[len[sym]] + k] = sym;
    }
    if (!n) {
        *err = "empty DC table";
        return false;
    }
    return true;
}

/*
 * The AC table of one class from HACMINTABLE / HACBASETABLE / HACSYMTABLE.
 * min(L + 1) = (min(L) + count(L)) << 1 gives each length's count (mod 128,
 * more than any baseline table holds at one length); the longest length
 * takes the rest of the symbol table.
 */
static bool jpgd_ac_table(HisiJpgdState *s, int cls, JpegDecTable *t,
                          const char **err)
{
    int min8[16], base8[16], maxlen = 0, l, n = 0;
    uint32_t minfull = 0;

    memset(t, 0, sizeof(*t));
    for (l = 0; l < 16; l++) {
        int sh = 8 * (l & 1) + 16 * cls;

        min8[l] = (jj(s, JPGD_HACMIN + 4 * (l / 2)) >> sh) & 0xff;
        base8[l] = (jj(s, JPGD_HACBASE + 4 * (l / 2)) >> sh) & 0xff;
    }
    while (maxlen < 16 && min8[maxlen] != 0xff) {
        maxlen++;
    }
    if (!maxlen || min8[0] != 0) {
        *err = "empty AC table";
        return false;
    }
    for (l = 0; l < maxlen; l++) {          /* code length l + 1 */
        uint32_t count;

        if (l + 1 < maxlen) {
            count = ((min8[l + 1] >> 1) - minfull) & 0x7f;
        } else {
            uint32_t room = (1u << (l + 1)) - minfull;

            count = MIN(JPGD_HACSYM_WORDS - n, room);
        }
        if (count && ((n - minfull) & 0xff) != base8[l]) {
            *err = "AC base table disagrees with its first codes";
            return false;
        }
        if (n + count > JPGD_HACSYM_WORDS) {
            *err = "AC table longer than the symbol table";
            return false;
        }
        t->bits[l + 1] = count;
        n += count;
        minfull = (minfull + count) << 1;
    }
    for (l = 0; l < n; l++) {
        t->val[l] = jj(s, JPGD_HACSYM + 4 * l) >> (8 * cls);
    }
    return true;
}

/* Copy a w x h plane into guest memory at @addr, @stride apart */
static void jpgd_put_plane(const uint8_t *src, int sstride, int w, int h,
                           hwaddr addr, uint32_t stride)
{
    int y;

    for (y = 0; y < h; y++) {
        address_space_write(&address_space_memory, addr + (hwaddr)y * stride,
                            MEMTXATTRS_UNSPECIFIED, src + (size_t)y * sstride,
                            w);
    }
}

/* Decode and store the picture; the INT bits it ends with */
static uint32_t jpgd_decode(HisiJpgdState *s)
{
    uint32_t pictype = jj(s, JPGD_PICTYPE);
    uint32_t size = jj(s, JPGD_PICSIZE), samp = jj(s, JPGD_SAMPLING);
    uint32_t stride = jj(s, JPGD_STRIDE);
    uint32_t ys = stride & 0xffff, cs = stride >> 16;
    hwaddr st = jj(s, JPGD_STADD), en = jj(s, JPGD_ENDADD);
    hwaddr bst = jj(s, JPGD_STADDR), ben = jj(s, JPGD_ENDADDR);
    uint16_t qt[3][64];
    const uint16_t *qp[3] = { qt[0], qt[1], qt[2] };
    JpegDecTable dct[2], act[2];
    const JpegDecTable *dc[3], *ac[3];
    JpegDecImage img = { 0 };
    g_autofree uint8_t *ecs = NULL;
    const char *err = NULL;
    bool short_stream = false;
    int i, c, mcux = size & 0xffff, mcuy = size >> 16;
    int w, h, cw, ch, x, y;

    switch (pictype) {
    case JPGD_PIC_400:
        img.ncomp = 1;
        break;
    case JPGD_PIC_420:
    case JPGD_PIC_422_21:
    case JPGD_PIC_422_12:
        img.ncomp = 3;
        break;
    default:                    /* 4:4:4: the block's own error */
        err = "4:4:4 or an unknown picture type";
        goto error;
    }
    img.hs[0] = (samp >> 20) & 0xf;
    img.vs[0] = (samp >> 16) & 0xf;
    img.hs[1] = img.hs[2] = (samp >> 12) & 0xf;
    img.vs[1] = img.vs[2] = (samp >> 8) & 0xf;
    if (img.ncomp == 1) {
        img.hs[0] = img.vs[0] = 1;
    }
    if (!mcux || !mcuy || !img.hs[0] || !img.vs[0] ||
        (img.ncomp == 3 && (!img.hs[1] || !img.vs[1] ||
                            img.hs[0] % img.hs[1] || img.vs[0] % img.vs[1]))) {
        err = "sampling factors the block cannot lay out";
        goto error;
    }
    /* the frame is whole MCUs; the block knows nothing finer */
    img.w = mcux * 8 * img.hs[0];
    img.h = mcuy * 8 * img.vs[0];
    if (img.w > 8192 || img.h > 8192) {
        err = "picture too large";
        goto error;
    }
    if (st < bst || en > ben || en <= st || en - st > JPGD_MAX_STREAM) {
        err = "the data is not inside the stream buffer";
        goto error;
    }

    for (i = 0; i < 64; i++) {
        uint32_t wd = jj(s, JPGD_QUANT + 4 * i);

        for (c = 0; c < 3; c++) {
            qt[c][i] = (wd >> (8 * c)) & 0xff;
        }
    }
    for (c = 0; c < 2; c++) {
        if (!jpgd_dc_table(s, c, &dct[c], &err) ||
            !jpgd_ac_table(s, c, &act[c], &err)) {
            if (c == 1 && img.ncomp == 1) {
                dct[1] = dct[0];        /* grey: no chroma tables needed */
                act[1] = act[0];
                err = NULL;
                continue;
            }
            goto error;
        }
    }
    for (c = 0; c < 3; c++) {
        dc[c] = &dct[c ? 1 : 0];
        ac[c] = &act[c ? 1 : 0];
    }

    ecs = g_malloc(en - st);
    if (dma_memory_read(&address_space_memory, st, ecs, en - st,
                        MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
        err = "stream not in memory";
        goto error;
    }
    if (!jpeg_dec_scan(ecs, en - st, &img, qp, dc, ac,
                       jj(s, JPGD_DRI) & 0xffff, &short_stream, &err)) {
        goto error;
    }

    /* luma, whole MCUs, clipped to the stride */
    w = img.pw[0];
    h = img.ph[0];
    if (w > ys) {
        qemu_log_mask(LOG_GUEST_ERROR, "hisi-jpgd: picture %d wide, luma "
                      "stride %u: clipped\n", w, ys);
        w = ys;
    }
    jpgd_put_plane(img.plane[0], img.pw[0], w, h, jj(s, JPGD_YSTADDR), ys);

    if (img.ncomp == 3) {
        /* 4:2:0, Cr first: each chroma sample covers 2 x 2 luma */
        g_autofree uint8_t *uv = NULL;
        int fx = img.hmax / img.hs[1], fy = img.vmax / img.vs[1];

        cw = img.pw[0] / 2;
        ch = img.ph[0] / 2;
        uv = g_malloc((size_t)cw * 2 * ch);
        for (y = 0; y < ch; y++) {
            for (x = 0; x < cw; x++) {
                int sum[3] = { 0 }, dx, dy, k;

                /* the 2 x 2 luma area, in the source chroma's grid */
                for (dy = 0; dy < 2; dy++) {
                    for (dx = 0; dx < 2; dx++) {
                        int sx = (2 * x + dx) / fx, sy = (2 * y + dy) / fy;

                        for (k = 1; k < 3; k++) {
                            sum[k] += img.plane[k][(size_t)sy * img.pw[k] +
                                                   sx];
                        }
                    }
                }
                uv[(size_t)y * cw * 2 + 2 * x] = (sum[2] + 2) / 4;
                uv[(size_t)y * cw * 2 + 2 * x + 1] = (sum[1] + 2) / 4;
            }
        }
        if (cw * 2 > cs) {
            qemu_log_mask(LOG_GUEST_ERROR, "hisi-jpgd: chroma %d wide, "
                          "stride %u: clipped\n", cw * 2, cs);
        }
        jpgd_put_plane(uv, cw * 2, MIN(cw * 2, cs), ch,
                       jj(s, JPGD_UVSTADDR), cs);
    }
    jpeg_dec_free(&img);
    s->regs[JPGD_TIME / 4] = (uint32_t)(mcux * mcuy * 64);
    return JPGD_INT_FINISH;

error:
    qemu_log_mask(LOG_GUEST_ERROR, "hisi-jpgd: %s\n", err ? err : "error");
    return short_stream ? JPGD_INT_CONTINUE : JPGD_INT_ERROR;
}

/*
 * The end of the busy time: the picture is decoded and written now, from
 * the registers START latched, so a reset while busy (which drops this
 * timer) leaves the output buffers untouched, as stopping the block does.
 */
static void jpgd_done(void *opaque)
{
    HisiJpgdState *s = HISI_JPGD(opaque);

    s->result = jpgd_decode(s);
    if (s->trace) {
        qemu_log("hisi-jpgd: type %u mcu %ux%u samp 0x%06x stride 0x%x "
                 "data 0x%x..0x%x -> INT 0x%x\n", jj(s, JPGD_PICTYPE),
                 jj(s, JPGD_PICSIZE) & 0xffff, jj(s, JPGD_PICSIZE) >> 16,
                 jj(s, JPGD_SAMPLING), jj(s, JPGD_STRIDE),
                 jj(s, JPGD_STADD), jj(s, JPGD_ENDADD), s->result);
    }
    s->regs[JPGD_START / 4] &= ~(JPGD_START_BUSY | JPGD_START_RUN);
    s->regs[JPGD_INT / 4] |= s->result;
    jpgd_update_irq(s);
}

static uint64_t jpgd_read(void *opaque, hwaddr addr, unsigned size)
{
    HisiJpgdState *s = HISI_JPGD(opaque);

    addr &= ~3;
    if (addr >= JPGD_NREGS * 4) {
        return 0;
    }
    return s->regs[addr / 4];
}

static void jpgd_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    HisiJpgdState *s = HISI_JPGD(opaque);

    addr &= ~3;
    if (addr >= JPGD_NREGS * 4) {
        return;
    }
    if (s->in_reset) {
        qemu_log_mask(LOG_GUEST_ERROR, "hisi-jpgd: write 0x%x while held in "
                      "reset\n", (unsigned)addr);
        return;
    }
    switch (addr) {
    case JPGD_INT:
        s->regs[JPGD_INT / 4] &= ~val;
        jpgd_update_irq(s);
        return;
    case JPGD_INTMASK:
        s->regs[addr / 4] = val;
        jpgd_update_irq(s);
        return;
    case JPGD_START:
        if (!(val & JPGD_START_RUN) ||
            (s->regs[JPGD_START / 4] & JPGD_START_BUSY)) {
            return;
        }
        s->regs[JPGD_START / 4] = JPGD_START_RUN | JPGD_START_BUSY;
        memcpy(s->job, s->regs, sizeof(s->job));
        timer_mod(s->done, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  JPGD_DECODE_NS);
        return;
    }
    s->regs[addr / 4] = val;
}

static const MemoryRegionOps jpgd_ops = {
    .read = jpgd_read,
    .write = jpgd_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void jpgd_clear(HisiJpgdState *s)
{
    timer_del(s->done);
    memset(s->regs, 0, sizeof(s->regs));
    memset(s->job, 0, sizeof(s->job));
    s->result = 0;
    jpgd_update_irq(s);
}

/* the CRG's soft reset of the block: held, it is cleared and idle */
static void jpgd_set_reset(void *opaque, int n, int level)
{
    HisiJpgdState *s = HISI_JPGD(opaque);

    s->in_reset = level;
    if (level) {
        jpgd_clear(s);
    }
}

static void jpgd_reset(DeviceState *dev)
{
    jpgd_clear(HISI_JPGD(dev));
}

static void jpgd_realize(DeviceState *dev, Error **errp)
{
    HisiJpgdState *s = HISI_JPGD(dev);

    s->done = timer_new_ns(QEMU_CLOCK_VIRTUAL, jpgd_done, s);
}

static void jpgd_init(Object *obj)
{
    HisiJpgdState *s = HISI_JPGD(obj);

    memory_region_init_io(&s->iomem, obj, &jpgd_ops, s, TYPE_HISI_JPGD,
                          JPGD_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    qdev_init_gpio_in_named(DEVICE(obj), jpgd_set_reset, "reset", 1);
}

static const Property jpgd_properties[] = {
    DEFINE_PROP_BOOL("trace", HisiJpgdState, trace, false),
};

static const VMStateDescription vmstate_jpgd = {
    .name = TYPE_HISI_JPGD,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, HisiJpgdState, JPGD_NREGS),
        VMSTATE_UINT32_ARRAY(job, HisiJpgdState, JPGD_NREGS),
        VMSTATE_UINT32(result, HisiJpgdState),
        VMSTATE_BOOL(in_reset, HisiJpgdState),
        VMSTATE_TIMER_PTR(done, HisiJpgdState),
        VMSTATE_END_OF_LIST()
    }
};

static void jpgd_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = jpgd_realize;
    device_class_set_legacy_reset(dc, jpgd_reset);
    device_class_set_props(dc, jpgd_properties);
    dc->vmsd = &vmstate_jpgd;
}

static const TypeInfo jpgd_types[] = {
    {
        .name           = TYPE_HISI_JPGD,
        .parent         = TYPE_SYS_BUS_DEVICE,
        .instance_size  = sizeof(HisiJpgdState),
        .instance_init  = jpgd_init,
        .class_init     = jpgd_class_init,
    },
};

DEFINE_TYPES(jpgd_types)
