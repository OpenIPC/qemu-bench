/*
 * Molchip VPU (FY01: 0x30D00000, SPI 80): the scaler in front of the
 * encoders, at the interface the vendor's vpu.ko programs.
 *
 * It is Fullhan's (hw/misc/fh-v200-vpu.c: the same registers to 0x0C, and
 * the "packages", lists of register writes in memory) but works from memory
 * to memory, with other offsets:
 *
 *   0x004  mode; bit 0 runs the package at 0x0A0
 *   0x008  status, write 1 to clear: bit 8 started, bit 0 done; 0x00C enable
 *   0x014  the parts' done bits: 0x3FFFF8 when idle, which the driver waits
 *          for, with the DDR's own idle bit (0x2C100304 bit 24)
 *   0x0A4  what is on: bit 1 the input is 4:2:0 (else 4:2:2); channels 0 to
 *          3 in bits 22, 23, 28, 29, their 4:2:0 in bits 20, 21, 31, and
 *          the preview in bit 30; bits 25, 26, 27 the mean, background and
 *          complexity maps
 *   0x0A8  bits 0, 1 a compressed input; 4 and 16, 5, 7 compressed outputs
 *   0x0B0  input: [26:16] h - 1, [10:0] w - 1; 0x0B4, 0x0B8 [31:16] pitches,
 *          0x0BC luma, 0x0FC chroma; 0x9404, 0x9434 a compressed one's size
 *   0x120  bits 24, 25 channels 0 and 1 in macroblock order; [17:16] and
 *          [19:18] their tiles' size, 192, 224 or 256 bytes
 *   0x384 + 0x38 * n  the channel: crop w - 1, w - 1, crop h - 1, h - 1; at
 *          +0x10 and +0x1C the first pixel, +0x28 and +0x30 the step, in
 *          1 / 2^20 of a pixel
 *   0x7B0.. the outputs: luma, [31:16] pitch, chroma, pitch
 *   0x780  mean map: 16 >> code pixels a block, luma to 0x784 (pitch 0x788),
 *          chroma to 0x78C (0x790)
 *   0x798  channel 0's luma over 8, for hw/misc/fh-v200-bgm.c; 0x79C pitch
 *   0x7A0  a byte a macroblock of complexity, whose scale is not known: 0
 *
 * Each channel may have masks and overlays:
 *   masks: control ([7:0] which of eight, 8 mosaic, 9 its larger blocks,
 *          [19:16], [23:20], [27:24] the high bits of Y, Cb, Cr), then two
 *          words each: x0 / 2, [26:16] x1 / 2; the same for y
 *   overlays: control ([15:0] pitch, [18:16] first bit, [26:24] 1, 2, 4, 8,
 *          16 or 32 bits a pixel, 30 on), [15:0] colour key, [23:16] alpha,
 *          [26:24] 1 RGB565, 2 ARGB1555, 3 ARGB4444, 27 key on, 28 alpha on;
 *          address; w - 1, h - 1; x, y.  Palettes have 256 ARGB words
 *
 * FY10P (version 2: 0x33000000, SPI 79) has the same registers but for the
 * package's address at 0x08C and what is on:
 *   0x0A0  bit 1 the input is 4:2:0; channels 0 to 5 in bits 10 to 15, their
 *          4:2:0 in bits 26 to 31, masks in 16 to 20, overlays in 21 to 25
 *   0x0A4  bits 0, 1 a compressed input; 4 and 5, 7 compressed outputs; 27,
 *          28, 29 the mean, background and complexity maps
 *   0x0A8  bit 10 channel 3 compressed
 * Its driver also copies a package into the registers itself and starts that.
 *
 * Channels 0 and 1 compress for the encoder into tiles, luma and chroma in
 * one plane (hw/misc/fh-v200-tile.h).  Whatever else only these blocks
 * read, macroblock order included, is NV12 at a pitch of the width rounded
 * up to 16 (hw/misc/mc-media.h).  Scaling interpolates between two pixels
 * each way.  Not modelled: deinterlacing, noise reduction, the picture
 * controls, histograms, compressed overlays.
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
#include "fh-v200-tile.h"

#define TYPE_MC_VPU "mc-vpu"
OBJECT_DECLARE_SIMPLE_TYPE(McVpuState, MC_VPU)

#define VPU_SIZE        0x10000

#define R_MODE          0x004
#define R_STATUS        0x008
#define R_INTEN         0x00C
#define R_PARTS         0x014
#define R_VISIZE        0x0B0
#define R_PITCH_Y       0x0B4
#define R_PITCH_C       0x0B8
#define R_IN_Y          0x0BC
#define R_IN_C          0x0FC
#define R_ORDER         0x120
#define R_CHAN          0x384
#define CHAN_SIZE       0x38
#define R_PREV_SIZE     0x76C
#define R_PREV_STEP_X   0x778
#define R_PREV_STEP_Y   0x77C
#define R_RGB_ALPHA     0x74C
#define R_MEAN          0x780
#define R_BGM           0x798
#define R_CPY           0x7A0
#define R_RGB           0x7D0
#define R_DC_SIZE       0x9404
#define R_EC_SIZE       0x9434

#define ST_DONE         (1u << 0)
#define ST_START        (1u << 8)
#define PARTS_IDLE      0x3FFFF8

#define CHANS           6
#define QUEUE           4
#define MASKS           8
#define PALETTE         0x400

/* A bit of one of the registers that say what is on: 0xA0, 0xA4, 0xA8 */
typedef uint8_t McVpuBit;
#define A0(n)           (0x20 + (n))
#define A4(n)           (0x40 + (n))
#define A8(n)           (0x60 + (n))

typedef struct {
    McVpuBit en, c420, tile, comp;
    uint32_t order, out;
    int unit;                           /* the tile size's bits at 0x120 */
    McVpuBit mask_en, osd_en;
    uint32_t mask, osd, palette;
} McVpuChan;

typedef struct {
    hwaddr next;
    McVpuBit in420, dc, ec, dc128;      /* dc128: size rounded up to 128 */
    McVpuBit mean, bgm, cpy;
    int preview, rgb;                   /* channels, -1 for none */
    int osds, osd_stride, osd_shift;
    uint32_t palette_stride;            /* 0: one for a channel */
    McVpuChan chan[CHANS];
} McVpuLayout;

static const McVpuLayout mc_vpu_layouts[] = {
    {
        .next = 0xA0,
        .in420 = A4(1), .dc = A8(0), .ec = A8(1), .dc128 = A8(21),
        .mean = A4(25), .bgm = A4(26), .cpy = A4(27),
        .preview = 4, .rgb = 2,
        .osds = 8, .osd_stride = 0x14, .osd_shift = 1,
        .palette_stride = PALETTE,
        .chan = {
            { A4(22), A4(20), A8(4), A8(16), 1u << 24, 0x7B0, 16,
              A4(13), A4(16), 0x470, 0x560, 0x3000 },
            { A4(23), A4(21), A8(5), 0, 1u << 25, 0x7C0, 18,
              A4(14), A4(17), 0x4B4, 0x600, 0x5000 },
            { A4(28), A4(31), 0, 0, 0, 0x7D4 },
            { A4(29), 0, 0, A8(7), 0, 0x7EC, 0,
              A4(15), A4(19), 0x4F8, 0x6A0, 0x7000 },
            { A4(30), 0, 0, 0, 0, 0x7FC },
        },
    }, {
        .next = 0x8C,
        .in420 = A0(1), .dc = A4(0), .ec = A4(1), .dc128 = A4(30),
        .mean = A4(27), .bgm = A4(28), .cpy = A4(29),
        .preview = -1, .rgb = 5,
        .osds = 16, .osd_stride = 0x20,
        .chan = {
            { A0(10), A0(26), A4(4), 0, 1u << 24, 0x7B0, 16,
              A0(16), A0(21), 0x500, 0x3400, 0x3000 },
            { A0(11), A0(27), A4(5), 0, 1u << 25, 0x7C0, 18,
              A0(17), A0(22), 0x544, 0x3C00, 0x3800 },
            { A0(12), A0(28), 0, A4(7), 0, 0x700, 0,
              A0(18), A0(23), 0x588, 0x4400, 0x4000 },
            { A0(13), A0(29), 0, A8(10), 0, 0x7EC, 0,
              A0(19), A0(24), 0x5CC, 0x4C00, 0x4800 },
            { A0(14), A0(30), 0, 0, 0, 0x7FC, 0,
              A0(20), A0(25), 0x610, 0x5400, 0x5000 },
            { A0(15), A0(31), 0, 0, 0, 0x7D4 },
        },
    },
};

struct McVpuState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer timer;
    uint32_t regs[VPU_SIZE / 4];
    uint32_t queue[QUEUE], queued;
    uint32_t job_us;
    uint32_t version;
    const McVpuLayout *l;
    bool trace;
};

#define REG(s, off) ((s)->regs[(off) / 4])

/* Whether a bit is set; no such bit: no */
static bool mc_vpu_on(McVpuState *s, McVpuBit b)
{
    return b && (REG(s, 0xA0 + (b >> 5) * 4 - 4) >> (b & 31) & 1);
}

/* The input, read whole: NV12 or NV16. */
typedef struct {
    int w, h, ch;
    uint8_t *y, *c;
} McVpuPic;

static void mc_vpu_update(McVpuState *s)
{
    qemu_set_irq(s->irq, !!(REG(s, R_STATUS) & REG(s, R_INTEN)));
}

static void mc_vpu_fetch(McVpuState *s, hwaddr p)
{
    /* the driver's is 0x8CB0 bytes */
    const hwaddr end = p + 0x10000;

    while (p < end) {
        uint32_t w[128], n, reg;

        if (!mc_mem_read(p, w, 4)) {
            return;
        }
        w[0] = le32_to_cpu(w[0]);
        n = extract32(w[0], 24, 6);
        n = n ? n : 64;
        reg = extract32(w[0], 0, 16);
        mc_mem_read(p + 4, w + 1, n * 4);
        for (uint32_t i = 0; i < n && reg + i < VPU_SIZE / 4; i++) {
            s->regs[reg + i] = le32_to_cpu(w[1 + i]);
        }
        if (!(w[0] >> 31)) {
            return;
        }
        p = ROUND_UP(p + 4 + 4 * n, 8);
    }
}

static bool mc_vpu_input(McVpuState *s, McVpuPic *pic)
{
    const uint32_t vis = REG(s, R_VISIZE);
    const bool dc = mc_vpu_on(s, s->l->dc);
    int py = REG(s, R_PITCH_Y) >> 16, pc = REG(s, R_PITCH_C) >> 16;

    /* bit 11 of the sizes is not there: from what else gives them */
    pic->w = extract32(vis, 0, 11) + 1;
    pic->h = extract32(vis, 16, 11) + 1;
    if (dc || mc_vpu_on(s, s->l->ec)) {
        uint32_t size = REG(s, dc ? R_DC_SIZE : R_EC_SIZE);
        int cw = extract32(size, 0, 13) + 1, ch = extract32(size, 16, 13) + 1;

        while (pic->w + 2048 <= cw) {
            pic->w += 2048;
        }
        while (pic->h + 2048 <= ch) {
            pic->h += 2048;
        }
        py = pc = ROUND_UP(mc_vpu_on(s, s->l->dc128) ? pic->w : cw, 16);
    } else {
        if (pic->w + 2048 <= py) {
            pic->w += 2048;
        }
        if (extract32(REG(s, R_CHAN + 8), 0, 12) >= 2048) {
            pic->h += 2048;
        }
    }
    pic->ch = mc_vpu_on(s, s->l->in420) ? pic->h / 2 : pic->h;
    if (pic->w < 2 || pic->h < 2 || py < pic->w || pc < pic->w) {
        qemu_log_mask(LOG_GUEST_ERROR, "mc-vpu: input %dx%d, pitch %d\n",
                      pic->w, pic->h, py);
        return false;
    }
    pic->y = g_malloc0((size_t)pic->w * pic->h);
    pic->c = g_malloc0((size_t)(pic->w + 1) * pic->ch);
    for (int r = 0; r < pic->h; r++) {
        mc_mem_read(REG(s, R_IN_Y) + (hwaddr)r * py,
                    pic->y + (size_t)r * pic->w, pic->w);
    }
    for (int r = 0; r < pic->ch; r++) {
        mc_mem_read(REG(s, R_IN_C) + (hwaddr)r * pc,
                    pic->c + (size_t)r * pic->w, pic->w);
    }
    return true;
}

/* A phase register: whole pixels to 4095, or just below 0. */
static int64_t mc_vpu_phase(uint32_t v)
{
    return v >= 0xF0000000u ? (int64_t)(int32_t)v : v;
}

/* An NV12 picture as tiles of unit bytes, its edges repeated to fill them. */
static void mc_vpu_tiles(hwaddr at, unsigned unit, int w, int h,
                         const uint8_t *y, const uint8_t *c)
{
    const unsigned stride = fh_tile_stride(unit, w);
    g_autofree uint8_t *row = g_malloc(stride);

    for (int r = 0; r < h; r += 4) {
        for (int x = 0; x < w; x += 64) {
            uint8_t ty[4 * 64], cb[2 * 32], cr[2 * 32];

            for (int i = 0; i < 4 * 64; i++) {
                ty[i] = y[(size_t)MIN(r + i / 64, h - 1) * w +
                          MIN(x + i % 64, w - 1)];
            }
            for (int i = 0; i < 2 * 32; i++) {
                const uint8_t *p = c +
                    (size_t)MIN(r / 2 + i / 32, h / 2 - 1) * w +
                    MIN(x + i % 32 * 2, w - 2);

                cb[i] = p[0];
                cr[i] = p[1];
            }
            fh_tile_pack(row + x / 64 * unit, unit, ty, 64, cb, cr, 32);
        }
        mc_mem_write(at + (hwaddr)(r / 4) * stride, row, stride);
    }
}

/*
 * A plane of n bytes a pixel, w x h from a sw x sh one of the given pitch,
 * starting at x0, y0 in steps of dx, dy, all in 1 / 2^20 of a pixel.
 */
static void mc_vpu_scale(uint8_t *out, int w, int h, const uint8_t *in,
                         int pitch, int sw, int sh, int n, int64_t x0,
                         int64_t dx, int64_t y0, int64_t dy)
{
    g_autofree int *sx = g_new(int, w), *nx = g_new(int, w);
    g_autofree int *fx = g_new(int, w);

    for (int x = 0; x < w; x++) {
        int64_t at = MIN(MAX(x0 + dx * x, 0), (int64_t)(sw - 1) << 20);

        sx[x] = (at >> 20) * n;
        nx[x] = MIN((at >> 20) + 1, sw - 1) * n;
        fx[x] = at >> 12 & 0xFF;
    }
    for (int r = 0; r < h; r++) {
        int64_t at = MIN(MAX(y0 + dy * r, 0), (int64_t)(sh - 1) << 20);
        const uint8_t *a = in + (size_t)(at >> 20) * pitch;
        const uint8_t *b = in + (size_t)MIN((at >> 20) + 1, sh - 1) * pitch;
        int fy = at >> 12 & 0xFF;

        for (int x = 0; x < w; x++) {
            for (int i = 0; i < n; i++) {
                int t = a[sx[x] + i] * (256 - fx[x]) + a[nx[x] + i] * fx[x];
                int u = b[sx[x] + i] * (256 - fx[x]) + b[nx[x] + i] * fx[x];

                *out++ = (t * (256 - fy) + u * fy + 0x8000) >> 16;
            }
        }
    }
}

/* A channel's picture: NV12 or, with ch == h, NV16 */
typedef struct {
    int w, h, ch;
    uint8_t *y, *uv;
} McVpuOut;

static void mc_vpu_masks(McVpuState *s, const McVpuChan *l, McVpuOut *o)
{
    const uint32_t *m = &REG(s, l->mask);
    const int block = m[0] & (1u << 9) ? 32 : 16, sub = o->h / o->ch;
    const uint8_t col[3] = {
        extract32(m[0], 16, 4) << 4, extract32(m[0], 20, 4) << 4,
        extract32(m[0], 24, 4) << 4,
    };

    for (int i = 0; i < MASKS; i++) {
        int x0 = extract32(m[1 + 2 * i], 0, 11) * 2;
        int x1 = MIN(extract32(m[1 + 2 * i], 16, 11) * 2, o->w);
        int y0 = extract32(m[2 + 2 * i], 0, 11) * 2;
        int y1 = MIN(extract32(m[2 + 2 * i], 16, 11) * 2, o->h);

        for (int y = y0; (m[0] >> i & 1) && y < y1; y++) {
            uint8_t *ly = o->y + (size_t)y * o->w;
            uint8_t *lc = o->uv + (size_t)(y / sub) * o->w;
            const int by = y - y % block;

            for (int x = x0; x < x1; x++) {
                const int bx = x - x % block;

                /* mosaic: the block's first pixel, which is still there */
                ly[x] = m[0] & (1u << 8) ? o->y[(size_t)by * o->w + bx]
                                         : col[0];
                lc[x] = m[0] & (1u << 8)
                      ? o->uv[(size_t)(by / sub) * o->w + bx + (x & 1)]
                      : col[1 + (x & 1)];
            }
        }
    }
}

/* One pixel of an overlay, as 0xAARRGGBB */
static uint32_t mc_vpu_osd_pixel(McVpuState *s, const uint8_t *row, int x,
                                 uint32_t ctl, uint32_t ctl2, uint32_t pal)
{
    const int fmt = extract32(ctl, 24, 3), sub = extract32(ctl2, 24, 3);
    uint32_t v, a;

    if (fmt < 4) {
        const int bits = 1 << fmt, at = x * bits + extract32(ctl, 16, 3);

        v = row[at / 8] >> (at % 8 & ~(bits - 1)) & ((1 << bits) - 1);
        return REG(s, pal + v * 4);
    }
    if (fmt > 4) {
        return ldl_le_p(row + x * 4);
    }
    v = lduw_le_p(row + x * 2);
    if ((ctl2 & (1u << 27)) && v == extract32(ctl2, 0, 16)) {
        return 0;
    }
    switch (sub) {
    case 1:
        return 0xFF000000 | extract32(v, 11, 5) * 255 / 31 << 16 |
               extract32(v, 5, 6) * 255 / 63 << 8 | (v & 0x1F) * 255 / 31;
    case 3:
        return (v >> 12) * 0x11000000 | (v >> 8 & 0xF) * 0x110000 |
               (v >> 4 & 0xF) * 0x1100 | (v & 0xF) * 0x11;
    default:
        a = v & 0x8000 ? 0xFF000000 : 0;
        return a | extract32(v, 10, 5) * 255 / 31 << 16 |
               extract32(v, 5, 5) * 255 / 31 << 8 | (v & 0x1F) * 255 / 31;
    }
}

static void mc_vpu_osd(McVpuState *s, const McVpuChan *l, int i, McVpuOut *o)
{
    const uint32_t *c = &REG(s, l->osd + i * s->l->osd_stride);
    const uint32_t pal = l->palette + i * s->l->palette_stride;
    const int pitch = extract32(c[0], 0, 16), fmt = extract32(c[0], 24, 3);
    const int w = extract32(c[3], 0, 12) + 1, h = extract32(c[3], 16, 12) + 1;
    const int x0 = extract32(c[4], 0, 12) << s->l->osd_shift;
    const int y0 = extract32(c[4], 16, 12) << s->l->osd_shift;
    const int len = DIV_ROUND_UP((w << MIN(fmt, 5)) + 7, 8);
    const int alpha = c[1] & (1u << 28) ? mc_alpha128(c[1] >> 16) : 255;
    const int sub = o->h / o->ch;
    g_autofree uint8_t *row = g_malloc0(len);

    if (!(c[0] & (1u << 30))) {
        return;
    }
    if (c[0] & (1u << 23)) {
        qemu_log_mask(LOG_UNIMP, "mc-vpu: compressed overlay\n");
        return;
    }
    for (int y = 0; y < h && y0 + y < o->h; y++) {
        uint8_t *ly = o->y + (size_t)(y0 + y) * o->w;
        uint8_t *lc = o->uv + (size_t)((y0 + y) / sub) * o->w;

        if (!mc_mem_read(c[2] + (hwaddr)y * pitch, row, len)) {
            return;
        }
        for (int x = 0; x < w && x0 + x < o->w; x++) {
            uint32_t p = mc_vpu_osd_pixel(s, row, x, c[0], c[1], pal);
            const int at = x0 + x, a = (p >> 24) * alpha / 255;

            if (!a) {
                continue;
            }
            p = mc_rgb_yuv(p);
            ly[at] += ((int)(p >> 16 & 0xFF) - ly[at]) * a / 255;
            if (!(at & 1) && !((y0 + y) % sub)) {
                lc[at] += ((int)(p >> 8 & 0xFF) - lc[at]) * a / 255;
                lc[at + 1] += ((int)(p & 0xFF) - lc[at + 1]) * a / 255;
            }
        }
    }
}

/* RGB: three planes, or 24 or 32 bits a pixel at the third address */
static void mc_vpu_rgb(McVpuState *s, const McVpuOut *o, const uint32_t *r)
{
    const int mode = extract32(REG(s, R_RGB), 1, 2), n = mode ? mode + 2 : 1;
    const uint8_t alpha = REG(s, R_RGB_ALPHA);
    g_autofree uint8_t *row = g_malloc((size_t)o->w * 4);

    for (int y = 0; y < o->h; y++) {
        const uint8_t *ly = o->y + (size_t)y * o->w;
        const uint8_t *lc = o->uv + (size_t)(y * o->ch / o->h) * o->w;

        for (int c = 0; c < (mode ? 1 : 3); c++) {
            for (int x = 0; x < o->w; x++) {
                uint32_t p = mc_yuv_rgb((uint32_t)alpha << 24 | ly[x] << 16 |
                                        lc[x & ~1] << 8 | lc[x | 1]);

                for (int i = 0; i < n; i++) {
                    row[x * n + i] = p >> (mode ? i * 8 : 16 - c * 8);
                }
            }
            mc_mem_write(r[mode ? 4 : 2 * c] +
                         (hwaddr)y * (r[mode ? 5 : 2 * c + 1] >> 16),
                         row, (size_t)o->w * n);
        }
    }
}

static void mc_vpu_channel(McVpuState *s, const McVpuPic *in, int n)
{
    const McVpuChan *l = &s->l->chan[n];
    const uint32_t *o = &REG(s, l->out);
    const uint32_t *c = &REG(s, R_CHAN + n * CHAN_SIZE);
    const bool rgb = n == s->l->rgb && !(REG(s, R_RGB) & 1);
    int64_t x0 = 0, y0 = 0, dx, dy;
    int w, h, ch, py, pc;
    unsigned unit = 0;
    g_autofree uint8_t *y = NULL, *uv = NULL;
    McVpuOut pic;

    if (n == s->l->preview) {
        w = extract32(REG(s, R_PREV_SIZE), 0, 11) + 1;
        h = extract32(REG(s, R_PREV_SIZE), 16, 11) + 1;
        /* 1 / 2^23 of a pixel there */
        dx = extract32(REG(s, R_PREV_STEP_X), 0, 26) >> 3;
        dy = extract32(REG(s, R_PREV_STEP_Y), 0, 26) >> 3;
    } else {
        w = extract32(c[1], 0, 12) + 1;
        h = extract32(c[3], 0, 12) + 1;
        x0 = mc_vpu_phase(c[4]);
        y0 = mc_vpu_phase(c[7]);
        dx = c[10];
        dy = c[12];
    }
    w &= ~1;
    h &= ~1;
    py = o[1] >> 16;
    pc = o[3] >> 16;
    if (mc_vpu_on(s, l->comp) || (REG(s, R_ORDER) & l->order)) {
        py = pc = ROUND_UP(w, 16);
    }
    if (mc_vpu_on(s, l->tile)) {
        unit = fh_tile_unit(2 + extract32(REG(s, R_ORDER), l->unit, 2));
        if (!unit) {
            qemu_log_mask(LOG_UNIMP, "mc-vpu: channel %d: tile code 3\n", n);
            return;
        }
        py = pc = w;                    /* not used */
    }
    if (s->trace) {
        fprintf(stderr, "mc-vpu: %dx%d at 0x%08x on %08x %08x %08x order %08x "
                "-> %d: %dx%d at 0x%08x 0x%08x pitch %d from %" PRId64 ",%"
                PRId64 " step %" PRIx64 ",%" PRIx64 " tile %u\n", in->w,
                in->h, REG(s, R_IN_Y), REG(s, 0xA0), REG(s, 0xA4),
                REG(s, 0xA8), REG(s, R_ORDER), n, w, h, o[0], o[2], py,
                x0 >> 20, y0 >> 20, dx, dy, unit);
    }
    if (w < 2 || h < 2 || (!rgb && (!o[0] || py < w || pc < w))) {
        qemu_log_mask(LOG_GUEST_ERROR, "mc-vpu: channel %d %dx%d, pitch %d\n",
                      n, w, h, py);
        return;
    }

    /* tiles, and the channels with no bit for it, are 4:2:0 only */
    ch = unit || !l->c420 || mc_vpu_on(s, l->c420) ? h / 2 : h;
    y = g_malloc((size_t)w * h);
    uv = g_malloc((size_t)w * ch);
    mc_vpu_scale(y, w, h, in->y, in->w, in->w, in->h, 1, x0, dx, y0, dy);
    mc_vpu_scale(uv, w / 2, ch, in->c, in->w, in->w / 2, in->ch, 2, x0 / 2,
                 dx, y0 * in->ch / in->h, dy * (h / ch) * in->ch / in->h);

    pic = (McVpuOut) { w, h, ch, y, uv };
    if (mc_vpu_on(s, l->mask_en)) {
        mc_vpu_masks(s, l, &pic);
    }
    for (int i = 0; mc_vpu_on(s, l->osd_en) && i < s->l->osds; i++) {
        mc_vpu_osd(s, l, i, &pic);
    }

    if (rgb) {
        mc_vpu_rgb(s, &pic, o);
        return;
    }
    if (unit) {
        mc_vpu_tiles(o[0], unit, w, h, y, uv);
        return;
    }
    for (int r = 0; r < h; r++) {
        mc_mem_write(o[0] + (hwaddr)r * py, y + (size_t)r * w, w);
    }
    if (o[2] == o[0]) {
        qemu_log_mask(LOG_UNIMP, "mc-vpu: channel %d in one plane\n", n);
        return;
    }
    for (int r = 0; o[2] && r < ch; r++) {
        mc_mem_write(o[2] + (hwaddr)r * pc, uv + (size_t)r * w, w);
    }
}

/* The mean of an n x n block of channel 0's picture, every step-th byte. */
static uint8_t mc_vpu_mean(const uint8_t *p, int pw, int ph, int step, int x,
                           int y, int n)
{
    unsigned sum = 0, cnt = 0;

    for (int r = y; r < MIN(y + n, ph); r++) {
        for (int c = x; c < MIN(x + n, pw / step); c++) {
            sum += p[(size_t)r * pw + c * step];
            cnt++;
        }
    }
    return cnt ? sum / cnt : 0;
}

/* The maps, of the input's crop as channel 0 shows it. */
static void mc_vpu_maps(McVpuState *s, const McVpuPic *in)
{
    const uint32_t *c = &REG(s, R_CHAN);
    const int w = extract32(c[1], 0, 12) + 1, h = extract32(c[3], 0, 12) + 1;
    const int64_t x0 = mc_vpu_phase(c[4]), y0 = mc_vpu_phase(c[7]);
    const int mw = DIV_ROUND_UP(w, 8), mh = ROUND_UP(h, 16) / 8;
    g_autofree uint8_t *row = g_malloc0(w);

    if (mc_vpu_on(s, s->l->bgm) && REG(s, R_BGM)) {
        for (int r = 0; r < mh; r++) {
            const int y = MIN(MAX((y0 + (int64_t)c[12] * r * 8) >> 20, 0),
                              in->h - 1);

            for (int x = 0; x < mw; x++) {
                const int sx = MIN(MAX((x0 + (int64_t)c[10] * x * 8) >> 20, 0),
                                   in->w - 1);

                row[x] = in->y[(size_t)y * in->w + sx];
            }
            mc_mem_write(REG(s, R_BGM) + (hwaddr)r * (REG(s, R_BGM + 4) >> 16),
                         row, mw);
        }
    }
    if (mc_vpu_on(s, s->l->cpy) && REG(s, R_CPY)) {
        memset(row, 0, w);
        for (int r = 0; r < DIV_ROUND_UP(h, 16); r++) {
            mc_mem_write(REG(s, R_CPY) + (hwaddr)r * (REG(s, R_CPY + 4) >> 16),
                         row, DIV_ROUND_UP(w, 16));
        }
    }
    if (mc_vpu_on(s, s->l->mean) && REG(s, R_MEAN + 4) && REG(s, R_MEAN + 12)) {
        const uint32_t *m = &REG(s, R_MEAN);
        const int n = 16 >> (m[0] & 3);

        for (int r = 0; r < h / n; r++) {
            for (int x = 0; x < w / n; x++) {
                row[x] = mc_vpu_mean(in->y, in->w, in->h, 1,
                                     (x0 + (int64_t)c[10] * x * n) >> 20,
                                     (y0 + (int64_t)c[12] * r * n) >> 20, n);
            }
            mc_mem_write(m[1] + (hwaddr)r * (m[2] >> 16), row, w / n);
            for (int x = 0; x < w / n; x++) {
                const int cx = ((x0 + (int64_t)c[10] * x * n) >> 20) / 2;
                const int cy = ((y0 + (int64_t)c[12] * r * n) >> 20) *
                               in->ch / in->h;
                uint8_t uv[2] = {
                    mc_vpu_mean(in->c, in->w, in->ch, 2, cx, cy, n / 2),
                    mc_vpu_mean(in->c + 1, in->w, in->ch, 2, cx, cy, n / 2),
                };

                mc_mem_write(m[3] + (hwaddr)r * (m[4] >> 16) + 2 * x, uv, 2);
            }
        }
    }
}

static void mc_vpu_run(void *opaque)
{
    McVpuState *s = opaque;

    for (uint32_t i = 0; i < s->queued; i++) {
        McVpuPic in = { 0 };

        if (s->queue[i]) {
            mc_vpu_fetch(s, s->queue[i]);
        }
        if (mc_vpu_input(s, &in)) {
            for (int n = 0; n < CHANS; n++) {
                if (mc_vpu_on(s, s->l->chan[n].en)) {
                    mc_vpu_channel(s, &in, n);
                }
            }
            mc_vpu_maps(s, &in);
        }
        g_free(in.y);
        g_free(in.c);
    }
    s->queued = 0;
    REG(s, R_STATUS) |= ST_DONE;
    mc_vpu_update(s);
}

static uint64_t mc_vpu_read(void *opaque, hwaddr off, unsigned size)
{
    McVpuState *s = opaque;

    if (off == R_PARTS) {
        return timer_pending(&s->timer) ? 0 : PARTS_IDLE;
    }
    return s->regs[off / 4];
}

static void mc_vpu_write(void *opaque, hwaddr off, uint64_t val,
                         unsigned size)
{
    McVpuState *s = opaque;

    if (off == R_STATUS) {
        s->regs[off / 4] &= ~val;
        mc_vpu_update(s);
        return;
    }
    if (off == s->l->next && val && s->queued < QUEUE) {
        /* two groups in one go are two of these, then the start */
        s->queue[s->queued++] = val;
    }
    s->regs[off / 4] = val;
    if (off == R_INTEN) {
        mc_vpu_update(s);
    } else if (off == R_MODE && (val & 1) &&
               (s->queued || s->version > 1) && !timer_pending(&s->timer)) {
        if (!s->queued) {
            s->queue[s->queued++] = 0;  /* what the registers have */
        }
        REG(s, R_STATUS) |= ST_START;
        mc_vpu_update(s);
        timer_mod(&s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                             (int64_t)s->job_us * SCALE_US);
    }
}

static const MemoryRegionOps mc_vpu_ops = {
    .read = mc_vpu_read,
    .write = mc_vpu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void mc_vpu_reset(DeviceState *dev)
{
    McVpuState *s = MC_VPU(dev);

    timer_del(&s->timer);
    memset(s->regs, 0, sizeof(s->regs));
    s->queued = 0;
    mc_vpu_update(s);
}

static void mc_vpu_realize(DeviceState *dev, Error **errp)
{
    McVpuState *s = MC_VPU(dev);

    if (s->version < 1 || s->version > ARRAY_SIZE(mc_vpu_layouts)) {
        error_setg(errp, "mc-vpu: no version %u", s->version);
        return;
    }
    s->l = &mc_vpu_layouts[s->version - 1];
}

static void mc_vpu_init(Object *obj)
{
    McVpuState *s = MC_VPU(obj);

    memory_region_init_io(&s->iomem, obj, &mc_vpu_ops, s, TYPE_MC_VPU,
                          VPU_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    timer_init_ns(&s->timer, QEMU_CLOCK_VIRTUAL, mc_vpu_run, s);
}

static int mc_vpu_post_load(void *opaque, int version_id)
{
    McVpuState *s = opaque;

    return s->queued > QUEUE ? -EINVAL : 0;
}

static const VMStateDescription vmstate_mc_vpu = {
    .name = TYPE_MC_VPU,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = mc_vpu_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, McVpuState, VPU_SIZE / 4),
        VMSTATE_UINT32_ARRAY(queue, McVpuState, QUEUE),
        VMSTATE_UINT32(queued, McVpuState),
        VMSTATE_TIMER(timer, McVpuState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property mc_vpu_properties[] = {
    DEFINE_PROP_UINT32("job-us", McVpuState, job_us, 1000),
    DEFINE_PROP_UINT32("version", McVpuState, version, 1),
    /* every channel painted, to stderr */
    DEFINE_PROP_BOOL("trace", McVpuState, trace, false),
};

static void mc_vpu_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = mc_vpu_realize;
    dc->vmsd = &vmstate_mc_vpu;
    device_class_set_legacy_reset(dc, mc_vpu_reset);
    device_class_set_props(dc, mc_vpu_properties);
}

static const TypeInfo mc_vpu_info = {
    .name = TYPE_MC_VPU,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(McVpuState),
    .instance_init = mc_vpu_init,
    .class_init = mc_vpu_class_init,
};

static void mc_vpu_register_types(void)
{
    type_register_static(&mc_vpu_info);
}

type_init(mc_vpu_register_types)
