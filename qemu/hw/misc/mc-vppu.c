/*
 * Molchip VPPU: the scaler, 2D engine and their DMA copier
 *
 * Register and command use from the vendor's vppu.ko (not stripped), which
 * serves VPSS, VGS and TDE with it.  FY01 (version 1) has three windows and
 * interrupts:
 *
 * VPPU (0x30200000): channel 0 (video, SPI 81) at 0x100, channel 1 (RGB,
 * SPI 71) at 0xA00:
 *   +0x00 bit 0 starts, +0x04 commands - 1, +0x08 their address
 *   +0x0C background, 0xAAYYUUVV or 0xAARRGGBB
 *   +0x10 status, +0x14 enable, +0x18 clear: bit 0 done, [3:1] errors
 * A command is an image of registers in memory, 0x700 bytes on channel 0
 * and 0x400 on channel 1:
 *   0x000  bit 0 image, 2 overlay, 3 the overlay is NV12, 8 / 9 second and
 *          third outputs (the image again, each at its own size)
 *   0x004  the image: control, crop x/y, w/h, pitch, luma, chroma, place
 *          x/y, scaled w/h at 0x04..0x20 (channel 1: control, crop, w/h,
 *          pitch, address, alpha, place, scaled w/h)
 *   0x040  the overlay: control, crop, w/h, pitch, address, alpha (or the
 *          chroma address), place
 *   0x060  the output: control, w/h, x/y, pitch, luma, chroma; 0x080 and
 *          0x0A0 the others
 *   channel 1 0x078, 0x07C: bit 0 scales the blended picture to the output
 *          from the size at 0x078
 * YUV control: bit 0 4:2:2, Cr first bit 3 (inputs) or 7 (outputs).  RGB:
 * mc-media.h; outputs have bit 2 for RGB and bit 7 for "alpha on top".
 * Output control [22:21] mirrors (1), flips (2) or both (3).
 *
 * VDMA (0x30300000, SPI 66): 0x100 config, bit 16 starts and reads back
 * clear; 0x104 control, bit 30 fills with 0x50 rather than copying; 0x108
 * source, 0x10C destination, 0x114 bytes / lines, 0x118 the two pitches.
 *
 * FY10P (version 2) has two, each with one channel at 0x100 as above but for
 * +0x0C: VPPU (0x24300000, SPI 75) for video and G2D (0x24200000, SPI 72)
 * for RGB, which also copies and fills.  Its commands are 0x800 and 0x300
 * bytes, with the same groups of registers at other places:
 *   VPPU  0x000 control, 0x004 background, 0x040 image, 0x070 overlay, 0x0A0,
 *         0x0C0 and 0x0E0 outputs
 *   G2D   0x000 control: 0 a copy or (bit 1 clear) a fill of units of
 *         1 << [3:2] bytes, 4 image, 5 overlay, 6 scale, 7 scale the blended
 *         picture, of the size at 0x00C; 0x004 background, 0x010 image,
 *         0x030 overlay, 0x068 output; for a copy 0x054 the fill value,
 *         0x058 source, 0x05C x/y, 0x060 w/h, 0x064 pitch, and the output's
 * A compressed RGB output has 8 bytes before it: its size in units of 8 bytes
 * and a zero word; the VOU's driver shows no picture without them.
 * The rotation unit at VPPU 0xA00 is storage: the driver never starts it.
 *
 * Jobs finish after a delay of "job-us".  Scaling takes the nearest pixel.
 * Not modelled: the filter coefficients, CSC settings, colour key, mosaic.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/irq.h"
#include "hw/misc/mc-media.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qapi/error.h"
#include "qom/object.h"

#define TYPE_MC_VPPU "mc-vppu"
OBJECT_DECLARE_SIMPLE_TYPE(McVppuState, MC_VPPU)

#define VPPU_SIZE       0x1000
#define VDMA_SIZE       0x200

#define CH_START        0x00
#define CH_COUNT        0x04
#define CH_ADDR         0x08
#define CH_BG           0x0C
#define CH_STATUS       0x10
#define CH_ENABLE       0x14
#define CH_CLEAR        0x18

#define CMD_IMAGE       (1u << 0)
#define CMD_OVERLAY     (1u << 2)
#define CMD_OVERLAY_YUV (1u << 3)
#define CMD_REGS        (0x100 / 4)

#define G2D_DMA         (1u << 0)
#define G2D_DMA_COPY    (1u << 1)
#define G2D_IMAGE       (1u << 4)
#define G2D_OVERLAY     (1u << 5)
#define G2D_SCALE       (1u << 6)
#define G2D_SCALE_OUT   (1u << 7)

#define VDMA_TC         0x04
#define VDMA_TC_CLEAR   0x08
#define VDMA_FILL       0x50
#define VDMA_CFG        0x100
#define VDMA_CTL        0x104
#define VDMA_SRC        0x108
#define VDMA_DST        0x10C
#define VDMA_LEN        0x114
#define VDMA_PITCH      0x118

enum { JOB_CH0, JOB_CH1, JOB_VDMA, JOBS };

/* Where a channel is, in the window "g2d" if set, and what its commands hold */
typedef struct {
    hwaddr base;
    bool g2d;
    uint32_t stride;
    uint32_t image, overlay, out[3];
} McVppuCh;

static const McVppuCh mc_vppu_chs[2][2] = {
    {
        { 0x100, false, 0x700, 0x04, 0x40, { 0x60, 0x80, 0xA0 } },
        { 0xA00, false, 0x400, 0x04, 0x40, { 0x60 } },
    }, {
        { 0x100, false, 0x800, 0x40, 0x70, { 0xA0, 0xC0, 0xE0 } },
        { 0x100, true, 0x300, 0x10, 0x30, { 0x68 } },
    },
};

struct McVppuState {
    SysBusDevice parent_obj;

    MemoryRegion iomem, vdma;
    qemu_irq irq[JOBS];
    QEMUTimer *timer;
    uint32_t regs[VPPU_SIZE / 4];
    uint32_t dma[VDMA_SIZE / 4];        /* version 2: G2D's registers */
    int64_t due[JOBS];                  /* 0: idle */
    uint32_t job_us;
    uint32_t version;
    const McVppuCh *ch;
    bool trace;
};

/* An input: its cached lines, and what a pixel of it is. */
typedef struct {
    bool on, yuv;
    uint32_t ctl, x, y, w, h, pitch;    /* the crop */
    uint32_t dx, dy, dw, dh;            /* and where it goes */
    hwaddr addr, chroma;
    uint8_t a0, a1;
    unsigned global;                    /* 0..128 */
    uint8_t *line, *cline;
    uint32_t cached;
} McSurface;

static uint32_t lo(uint32_t v, unsigned bits)
{
    return v & ((1u << bits) - 1);
}

static uint32_t hi(uint32_t v, unsigned bits)
{
    return v >> 16 & ((1u << bits) - 1);
}

static bool mc_surface_line(McSurface *f, uint32_t y)
{
    unsigned bpp = f->yuv ? 1 : mc_rgb_bpp(f->ctl);

    y += f->y;
    if (f->cached == y + 1) {
        return true;
    }
    if (!f->line) {
        f->line = g_malloc((f->x + f->w) * bpp + 2);
        f->cline = g_malloc(f->x + f->w + 2);
    }
    if (!mc_mem_read(f->addr + (hwaddr)y * f->pitch * bpp, f->line,
                     (f->x + f->w) * bpp) ||
        (f->yuv &&
         !mc_mem_read(f->chroma + (hwaddr)(f->ctl & 1 ? y : y / 2) * f->pitch,
                      f->cline, ROUND_UP(f->x + f->w, 2)))) {
        return false;
    }
    f->cached = y + 1;
    return true;
}

/* A pixel of the line, in YUV or RGB as asked. */
static uint32_t mc_surface_pixel(McSurface *f, uint32_t x, bool yuv)
{
    uint32_t p;

    x += f->x;
    if (f->yuv) {
        int cr = f->ctl >> 3 & 1;

        p = 0xFF000000 | f->line[x] << 16 | f->cline[(x & ~1) + cr] << 8 |
            f->cline[(x & ~1) + !cr];
        return yuv ? p : mc_yuv_rgb(p);
    }
    p = mc_rgb_get(f->line + x * mc_rgb_bpp(f->ctl), f->ctl, f->a0, f->a1);
    return yuv ? mc_rgb_yuv(p) : p;
}

static void mc_surface_free(McSurface *f)
{
    g_free(f->line);
    g_free(f->cline);
}

/* The output at register group "o", from the inputs over the background. */
static void mc_vppu_output(McVppuState *s, const uint32_t *c, uint32_t o,
                           McSurface *img, McSurface *osd, uint32_t bg,
                           uint32_t cw, uint32_t ch)
{
    uint32_t ctl = c[o / 4], w = lo(c[o / 4 + 1], 13), h = hi(c[o / 4 + 1], 13);
    uint32_t x0 = lo(c[o / 4 + 2], 12), y0 = hi(c[o / 4 + 2], 12);
    uint32_t pitch = lo(c[o / 4 + 3], 13);
    hwaddr addr = c[o / 4 + 4], chroma = c[o / 4 + 5];
    bool rgb = ctl & 4, mirror = ctl & (1u << 21), flip = ctl & (1u << 22);
    uint32_t fmt = (ctl & 0x13) | (ctl & 0x80 ? 8 : 0);
    unsigned bpp = rgb ? mc_rgb_bpp(fmt) : 1;
    g_autofree uint32_t *row = NULL;
    g_autofree uint8_t *out = NULL, *cout = NULL;

    if (!w || !h || !addr) {
        return;
    }
    cw = cw ? cw : w;
    ch = ch ? ch : h;
    row = g_new(uint32_t, w);
    out = g_malloc(w * bpp);
    cout = g_malloc(w + 2);
    for (uint32_t dy = 0; dy < h; dy++) {
        uint32_t y = (uint64_t)dy * ch / h;
        uint32_t line = y0 + (flip ? h - 1 - dy : dy);
        bool in = img->on && y >= img->dy && y - img->dy < img->dh &&
                  mc_surface_line(img, (uint64_t)(y - img->dy) * img->h /
                                       img->dh);
        bool ov = osd && osd->on && y >= osd->dy && y - osd->dy < osd->h &&
                  mc_surface_line(osd, y - osd->dy);

        for (uint32_t dx = 0; dx < w; dx++) {
            uint32_t x = (uint64_t)dx * cw / w, p = bg;

            if (in && x >= img->dx && x - img->dx < img->dw) {
                p = mc_surface_pixel(img, (uint64_t)(x - img->dx) * img->w /
                                          img->dw, !rgb);
            }
            if (ov && x >= osd->dx && x - osd->dx < osd->w) {
                uint32_t q = mc_surface_pixel(osd, x - osd->dx, !rgb);

                p = mc_mix(q, p, MIN((q >> 24) * osd->global / 128, 255));
            }
            row[mirror ? w - 1 - dx : dx] = p;
        }
        if (rgb) {
            for (uint32_t x = 0; x < w; x++) {
                mc_rgb_put(out + x * bpp, fmt, row[x], ctl >> 8 & 0xFF);
            }
            mc_mem_write(addr + ((hwaddr)line * pitch + x0) * bpp, out,
                         w * bpp);
            continue;
        }
        for (uint32_t x = 0; x < w; x++) {
            out[x] = row[x] >> 16;
        }
        mc_mem_write(addr + (hwaddr)line * pitch + x0, out, w);
        if (!(ctl & 1) && (line & 1)) {
            continue;
        }
        for (uint32_t x = 0; x < w; x += 2) {
            cout[x + !!(ctl & 0x80)] = row[x] >> 8;
            cout[x + !(ctl & 0x80)] = row[x];
        }
        mc_mem_write(chroma + (hwaddr)(ctl & 1 ? line : line / 2) * pitch +
                     (x0 & ~1), cout, ROUND_UP(w, 2));
    }
    if (s->version > 1 && rgb && (ctl & 8)) {
        /* what the display driver looks for before a compressed picture */
        uint32_t head[2] = {
            cpu_to_le32(DIV_ROUND_UP(pitch * (y0 + h) * bpp, 8)), 0
        };

        mc_mem_write(addr - sizeof(head), head, sizeof(head));
    }
}

static uint32_t *mc_vppu_regs(McVppuState *s, int ch)
{
    return (s->ch[ch].g2d ? s->dma : s->regs) + s->ch[ch].base / 4;
}

static void mc_copy(hwaddr src, uint32_t sp, hwaddr dst, uint32_t dp,
                    uint32_t len, uint32_t lines, bool fill, uint32_t value)
{
    g_autofree uint8_t *buf = g_malloc(len + 4);

    for (uint32_t i = 0; fill && i < len; i += 4) {
        stl_le_p(buf + i, value);
    }
    for (uint32_t y = 0; y < lines; y++) {
        if (!fill && !mc_mem_read(src + (hwaddr)y * sp, buf, len)) {
            return;
        }
        if (!mc_mem_write(dst + (hwaddr)y * dp, buf, len)) {
            return;
        }
    }
}

/* G2D's own copies and fills */
static void mc_g2d_dma(const uint32_t *c)
{
    unsigned unit = 1u << (c[0] >> 2 & 3);
    uint32_t sp = lo(c[0x64 / 4], 13) * unit, dp = lo(c[0x74 / 4], 13) * unit;
    uint32_t w = lo(c[0x60 / 4], 13), h = hi(c[0x60 / 4], 13);
    uint32_t value = c[0x54 / 4];

    if (unit == 1) {
        value = (value & 0xFF) * 0x01010101;
    } else if (unit == 2) {
        value = (value & 0xFFFF) * 0x00010001;
    }
    mc_copy(c[0x58 / 4] + (hwaddr)hi(c[0x5C / 4], 12) * sp +
            lo(c[0x5C / 4], 12) * unit, sp,
            c[0x78 / 4] + (hwaddr)hi(c[0x70 / 4], 12) * dp +
            lo(c[0x70 / 4], 12) * unit, dp, w * unit, h,
            !(c[0] & G2D_DMA_COPY), value);
}

static void mc_vppu_command(McVppuState *s, int ch, hwaddr at, uint32_t bg)
{
    const McVppuCh *l = &s->ch[ch];
    uint32_t c[CMD_REGS], cw = 0, chh = 0;
    const uint32_t *in = &c[l->image / 4], *ov = &c[l->overlay / 4];
    McSurface img = { 0 }, osd = { 0 };
    bool scale = true;

    if (!mc_mem_read(at, c, sizeof(c))) {
        return;
    }
    for (int i = 0; i < CMD_REGS; i++) {
        c[i] = le32_to_cpu(c[i]);
    }
    if (s->trace) {
        for (int i = 0; i < CMD_REGS; i += 8) {
            qemu_log_mask(LOG_UNIMP, "mc-vppu: ch%d %03x: %08x %08x %08x %08x "
                          "%08x %08x %08x %08x\n", ch, i * 4, c[i], c[i + 1],
                          c[i + 2], c[i + 3], c[i + 4], c[i + 5], c[i + 6],
                          c[i + 7]);
        }
    }
    if (s->version > 1) {
        bg = c[1];
    }
    if (l->g2d) {
        if (c[0] & G2D_DMA) {
            mc_g2d_dma(c);
            return;
        }
        img.on = c[0] & G2D_IMAGE;
        osd.on = c[0] & G2D_OVERLAY;
        scale = (c[0] & (G2D_SCALE | G2D_SCALE_OUT)) == G2D_SCALE;
        if ((c[0] & G2D_SCALE) && !scale) {
            cw = lo(c[0x0C / 4], 13);
            chh = hi(c[0x0C / 4], 13);
        }
    } else {
        img.on = c[0] & CMD_IMAGE;
        osd.on = c[0] & CMD_OVERLAY;
        if (ch && (c[0x7C / 4] & 1)) {
            cw = lo(c[0x78 / 4], 13);
            chh = hi(c[0x78 / 4], 13);
        }
    }
    img.yuv = !ch;
    img.ctl = in[0];
    img.x = lo(in[1], 12);
    img.y = hi(in[1], 12);
    img.w = lo(in[2], 13);
    img.h = hi(in[2], 13);
    img.pitch = lo(in[3], 13);
    img.addr = in[4];
    img.chroma = in[5];
    img.a0 = mc_alpha128(in[5] >> 16);  /* channel 1: the alpha register */
    img.a1 = mc_alpha128(in[5] >> 24);
    img.dx = lo(in[6], 12);
    img.dy = hi(in[6], 12);
    img.dw = scale ? lo(in[7], 13) : img.w;
    img.dh = scale ? hi(in[7], 13) : img.h;
    img.on = img.on && img.w && img.h && img.dw && img.dh;

    osd.yuv = !ch && (c[0] & CMD_OVERLAY_YUV);
    osd.ctl = ov[0];
    osd.x = lo(ov[1], 12);
    osd.y = hi(ov[1], 12);
    osd.w = lo(ov[2], 13);
    osd.h = hi(ov[2], 13);
    osd.pitch = lo(ov[3], 13);
    osd.addr = ov[4];
    osd.chroma = ov[5];
    osd.global = osd.yuv ? 128 : ov[5] >> 8 & 0xFF;
    osd.a0 = mc_alpha128(ov[5] >> 16);
    osd.a1 = mc_alpha128(ov[5] >> 24);
    osd.dx = lo(ov[6], 12);
    osd.dy = hi(ov[6], 12);
    osd.on = osd.on && osd.w && osd.h;

    mc_vppu_output(s, c, l->out[0], &img, &osd, bg, cw, chh);
    for (int i = 0; !ch && i < 2; i++) {
        uint32_t o = l->out[1 + i];

        if (c[0] >> (8 + i) & 1) {
            img.dx = img.dy = 0;
            img.dw = lo(c[o / 4 + 1], 13);
            img.dh = hi(c[o / 4 + 1], 13);
            img.cached = 0;
            if (img.dw && img.dh) {
                mc_vppu_output(s, c, o, &img, NULL, bg, 0, 0);
            }
        }
    }
    mc_surface_free(&img);
    mc_surface_free(&osd);
}

static void mc_vdma_run(McVppuState *s)
{
    uint32_t len = lo(s->dma[VDMA_LEN / 4], 16);
    uint32_t lines = s->dma[VDMA_LEN / 4] >> 16;
    uint32_t sp = lo(s->dma[VDMA_PITCH / 4], 16);
    uint32_t dp = s->dma[VDMA_PITCH / 4] >> 16;
    hwaddr src = s->dma[VDMA_SRC / 4], dst = s->dma[VDMA_DST / 4];
    bool fill = s->dma[VDMA_CTL / 4] & (1u << 30);

    if (s->trace) {
        qemu_log_mask(LOG_UNIMP, "mc-vppu: vdma %s %08x -> %08x, %u x %u, "
                      "pitch %u -> %u, %08x\n", fill ? "fill" : "copy",
                      (uint32_t)src, (uint32_t)dst, len, lines, sp, dp,
                      s->dma[VDMA_FILL / 4]);
    }
    mc_copy(src, sp, dst, dp, len, lines, fill, s->dma[VDMA_FILL / 4]);
}

/* ---- interrupts ---- */

static void mc_vppu_update_irq(McVppuState *s)
{
    for (int i = 0; i < 2; i++) {
        const uint32_t *r = mc_vppu_regs(s, i);

        qemu_set_irq(s->irq[i], (r[CH_STATUS / 4] & r[CH_ENABLE / 4]) != 0);
    }
    qemu_set_irq(s->irq[JOB_VDMA], s->version == 1 && s->dma[VDMA_TC / 4]);
}

static void mc_vppu_arm(McVppuState *s)
{
    int64_t next = 0;

    for (int i = 0; i < JOBS; i++) {
        if (s->due[i] && (!next || s->due[i] < next)) {
            next = s->due[i];
        }
    }
    if (next) {
        timer_mod(s->timer, next);
    } else {
        timer_del(s->timer);
    }
}

static void mc_vppu_start(McVppuState *s, int job)
{
    s->due[job] = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  (int64_t)s->job_us * SCALE_US;
    mc_vppu_arm(s);
}

static void mc_vppu_timer(void *opaque)
{
    McVppuState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    for (int i = 0; i < JOBS; i++) {
        if (!s->due[i] || s->due[i] > now) {
            continue;
        }
        s->due[i] = 0;
        if (i == JOB_VDMA) {
            s->dma[VDMA_CFG / 4] &= ~(1u << 16);
            s->dma[0] |= 1;
            s->dma[VDMA_TC / 4] |= 1;
        } else {
            mc_vppu_regs(s, i)[CH_STATUS / 4] |= 1;
        }
    }
    mc_vppu_update_irq(s);
    mc_vppu_arm(s);
}

/* ---- registers ---- */

static uint64_t mc_vppu_read(void *opaque, hwaddr off, unsigned size)
{
    McVppuState *s = opaque;

    return s->regs[off / 4];
}

/* A write to a channel's registers; false: it is not one with an effect. */
static bool mc_vppu_ch_write(McVppuState *s, int i, hwaddr off, uint32_t val)
{
    uint32_t *r = mc_vppu_regs(s, i);

    switch (off - s->ch[i].base) {
    case CH_START:
        if (val & 1) {
            for (int n = 0; n <= (r[CH_COUNT / 4] & 1); n++) {
                mc_vppu_command(s, i, r[CH_ADDR / 4] + n * s->ch[i].stride,
                                r[CH_BG / 4]);
            }
            mc_vppu_start(s, i);
        }
        return true;                    /* reads back idle */
    case CH_STATUS:
        return true;
    case CH_CLEAR:
        r[CH_STATUS / 4] &= ~val;
        mc_vppu_update_irq(s);
        return true;
    }
    return false;
}

static void mc_vppu_write(void *opaque, hwaddr off, uint64_t val,
                          unsigned size)
{
    McVppuState *s = opaque;

    for (int i = 0; i < 2; i++) {
        if (!s->ch[i].g2d && mc_vppu_ch_write(s, i, off, val)) {
            return;
        }
    }
    s->regs[off / 4] = val;
    mc_vppu_update_irq(s);
}

static uint64_t mc_vdma_read(void *opaque, hwaddr off, unsigned size)
{
    McVppuState *s = opaque;

    return s->dma[off / 4];
}

static void mc_vdma_write(void *opaque, hwaddr off, uint64_t val,
                          unsigned size)
{
    McVppuState *s = opaque;

    if (s->version > 1) {
        if (!mc_vppu_ch_write(s, 1, off, val)) {
            s->dma[off / 4] = val;
            mc_vppu_update_irq(s);
        }
        return;
    }
    switch (off) {
    case 0x00:
    case VDMA_TC:
        return;
    case VDMA_TC_CLEAR:
        s->dma[VDMA_TC / 4] &= ~val;
        s->dma[0] = s->dma[VDMA_TC / 4];
        mc_vppu_update_irq(s);
        return;
    case VDMA_CFG:
        if ((val & (1u << 16)) && !(s->dma[off / 4] & (1u << 16))) {
            s->dma[off / 4] = val;
            mc_vdma_run(s);
            mc_vppu_start(s, JOB_VDMA);
            return;
        }
        break;
    }
    s->dma[off / 4] = val;
}

static const MemoryRegionOps mc_vppu_ops = {
    .read = mc_vppu_read,
    .write = mc_vppu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static const MemoryRegionOps mc_vdma_ops = {
    .read = mc_vdma_read,
    .write = mc_vdma_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void mc_vppu_reset(DeviceState *dev)
{
    McVppuState *s = MC_VPPU(dev);

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->dma, 0, sizeof(s->dma));
    memset(s->due, 0, sizeof(s->due));
    timer_del(s->timer);
    mc_vppu_update_irq(s);
}

static void mc_vppu_realize(DeviceState *dev, Error **errp)
{
    McVppuState *s = MC_VPPU(dev);

    if (s->version < 1 || s->version > ARRAY_SIZE(mc_vppu_chs)) {
        error_setg(errp, "mc-vppu: no version %u", s->version);
        return;
    }
    s->ch = mc_vppu_chs[s->version - 1];
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, mc_vppu_timer, s);
}

static void mc_vppu_init(Object *obj)
{
    McVppuState *s = MC_VPPU(obj);

    memory_region_init_io(&s->iomem, obj, &mc_vppu_ops, s, TYPE_MC_VPPU,
                          VPPU_SIZE);
    memory_region_init_io(&s->vdma, obj, &mc_vdma_ops, s, "mc-vdma",
                          VDMA_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->vdma);
    for (int i = 0; i < JOBS; i++) {
        sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq[i]);
    }
}

static const Property mc_vppu_properties[] = {
    DEFINE_PROP_UINT32("job-us", McVppuState, job_us, 500),
    DEFINE_PROP_UINT32("version", McVppuState, version, 1),
    DEFINE_PROP_BOOL("trace", McVppuState, trace, false),
};

static const VMStateDescription vmstate_mc_vppu = {
    .name = TYPE_MC_VPPU,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, McVppuState, VPPU_SIZE / 4),
        VMSTATE_UINT32_ARRAY(dma, McVppuState, VDMA_SIZE / 4),
        VMSTATE_INT64_ARRAY(due, McVppuState, JOBS),
        VMSTATE_TIMER_PTR(timer, McVppuState),
        VMSTATE_END_OF_LIST()
    },
};

static void mc_vppu_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = mc_vppu_realize;
    dc->vmsd = &vmstate_mc_vppu;
    device_class_set_legacy_reset(dc, mc_vppu_reset);
    device_class_set_props(dc, mc_vppu_properties);
}

static const TypeInfo mc_vppu_info = {
    .name = TYPE_MC_VPPU,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(McVppuState),
    .instance_init = mc_vppu_init,
    .class_init = mc_vppu_class_init,
};

static void mc_vppu_register_types(void)
{
    type_register_static(&mc_vppu_info);
}

type_init(mc_vppu_register_types)
