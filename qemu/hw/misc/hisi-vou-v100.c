/*
 * HiSilicon Hi3520 V100 VOU, the video output unit (0x20130000, VIC
 * source 19), as the SDVR611Z firmware's drivers use it: the slave's
 * hi3520_vou.ko (display channels, video layers, the interrupt) and the
 * master's hifb.ko (graphics layers).  Register map from the Hi3520
 * datasheet (6.2), checked against both drivers.
 *
 * Three display channels, each with a sync generator, a mixer and a
 * vertical-timing interrupt: DHD at 0xc00 (Mixer1; VGA on these boards,
 * 1024x768@60), DAD at 0xd00 (Mixer2; CVBS PAL) and DSD at 0xe00 (Mixer3).
 *   C+0x00 CTRL   [31] interface enable, [7] progressive
 *   C+0x04 VSYNC  [11:0] active lines - 1 (a field's, interlaced)
 *   C+0x08 HSYNC1 [15:0] active pixels - 1
 *   C+0x10 VPLUS  [11:0] the bottom field's active lines - 1
 *   C+0x1c VTTHD  [16] interrupt per field (0: per frame)
 *   C+0xf0 STATE  [2] bottom field, [1] vblank
 * Global: 0x004 INTSTA (raw, write 1 to clear; [4] DHD, [2] DAD, [0] DSD
 * vertical timing), 0x008 INTMSK (1 enables), 0x02c PARAUP (coefficient
 * loads; done at once here).  The interrupt is INTSTA & INTMSK.  Every
 * other register reads back what was written; the drivers read-modify-
 * write nearly all of them, and the master's hifb sizes its screen from
 * DHD's timing registers, so they reset to the datasheet's values.
 *
 * Video layers VHD 0x100, VAD 0x200, VSD 0x300 (B):
 *   B+0x00 CTRL [31] enable, [3:0] 3 = semi-planar YCbCr 4:2:0, 4 = 4:2:2
 *   B+0x04 UPD [0] register update (cleared at the next interrupt)
 *   B+0x10 / 0x14 the displayed picture's luma / chroma address
 *   B+0x20 strides in bytes, luma [15:0], chroma [31:16]
 *   B+0x24 [7:0] global alpha, 0..128
 *   B+0x28 ORESO / B+0x2c IRESO: output / input size, w - 1 [11:0],
 *          h - 1 [27:16]: the layer scales IRESO to ORESO
 *   B+0x30 SFPOS the source origin, B+0x34 / 0x38 DFPOS / DLPOS the
 *          window's first and last pixel, x [11:0], y [27:16]
 * Chroma is Cr first (the VIU writes NV21); "chroma-cb-first" flips it.
 *
 * Graphics layers G0 0x400, G1 0x500, G2 0x600, G3 0x700, cursor 0x800:
 *   B+0x00 CTRL [31] enable, [9:8] how short components widen (0x: zero
 *          fill, 10: the top bit, 11: replicate), [7:0] format (0x49
 *          ARGB1555; hifb also programs 0x42 RGB565, 0x48 ARGB4444,
 *          0x50 RGB888, 0x68 ARGB8888)
 *   B+0x08 address, B+0x0c [15:0] stride in bytes
 *   B+0x10 [7:0] global alpha 0..128, [8] pixel alpha 0..255 (else
 *          0..128), [12] pixel alpha on, [14] colour key on, [15] key
 *          outside the range
 *   B+0x14 [31:24] alpha of an ARGB1555 pixel with A = 0, [23:0] key max
 *   B+0x18 [31:24] alpha with A = 1, [23:0] key min
 *   B+0x1c IRESO, B+0x28 / 0x2c DFPOS / DLPOS as for video
 * Mixers: 0xb00 / 0xb04 Mixer1 / Mixer2 background (Y [23:16], Cb
 * [15:8], Cr [7:0]); 0xb0c CBCFG: bindings [24] VHD, [25] VAD, [27] G1,
 * [28] G2, [29] cursor (0 Mixer1, 1 Mixer2; G0 is Mixer1's), the order
 * bottom up in [2:0], [5:3] .. [14:12] (1 VHD, 2 VAD, 3 G0, 4 G1, 5 G2;
 * one list for both mixers), the cursor on top; Mixer3 draws G3 over VSD
 * ([15] = 0) or under it.
 *
 * Each channel interrupts at its own rate while enabled: progressive 60
 * Hz, interlaced 25 Hz with 288-line fields (PAL), else 30, per field if
 * VTTHD says so (the driver's own rate table: it does frame-rate control
 * against it).  The slave's whole live view runs off this interrupt: it
 * shows the next composed picture, starts composing the following one
 * (TDE) and recycles frames; the video layer is first enabled from it.
 *
 * The console shows one channel ("channel", -1: the first enabled):
 * background, then the layers bound to its mixer in order; video through
 * the output's colour matrix (BT.709 limited range on DHD, the VGA path;
 * BT.601 on the others), graphics as RGB.  Writes take effect at once
 * (no shadow registers): the drivers program a picture between two
 * interrupts.  Not modelled: the de-interlacer, the scaler filters
 * (nearest pixel here), gamma, the DATE encoder, underflow and bus-error
 * interrupts.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include "ui/console.h"

#define TYPE_HISI_VOU_V100 "hisi-vou-v100"
OBJECT_DECLARE_SIMPLE_TYPE(HisiVouV100State, HISI_VOU_V100)

#define VOU_SIZE            0x10000
#define VOU_NREGS           (VOU_SIZE / 4)
#define VOU_NUM_CH          3
#define VOU_MAX_DIM         2048
#define VOU_DEFAULT_W       720
#define VOU_DEFAULT_H       576

#define VO_INTSTA           0x004
#define VO_INTMSK           0x008
#define VO_PARAUP           0x02c
#define VO_CBMBKG1          0xb00
#define VO_CBMBKG2          0xb04
#define VO_CBCFG            0xb0c

#define VHD                 0x100
#define VAD                 0x200
#define VSD                 0x300
#define G0                  0x400
#define G1                  0x500
#define G2                  0x600
#define G3                  0x700
#define HC                  0x800

#define L_CTRL              0x00
#define L_UPD               0x04
#define L_EN                (1u << 31)

#define V_CADDR             0x10
#define V_CCADDR            0x14
#define V_STRIDE            0x20
#define V_CBMPARA           0x24
#define V_ORESO             0x28
#define V_IRESO             0x2c
#define V_SFPOS             0x30
#define V_DFPOS             0x34
#define V_DLPOS             0x38

#define G_ADDR              0x08
#define G_STRIDE            0x0c
#define G_CBMPARA           0x10
#define G_CKEYMAX           0x14
#define G_CKEYMIN           0x18
#define G_IRESO             0x1c
#define G_DFPOS             0x28
#define G_DLPOS             0x2c
#define G_PALPHA_RANGE      (1u << 8)
#define G_PALPHA_EN         (1u << 12)
#define G_KEY_EN            (1u << 14)
#define G_KEY_OUT           (1u << 15)

#define C_CTRL              0x00
#define C_VSYNC             0x04
#define C_HSYNC1            0x08
#define C_VPLUS             0x10
#define C_VTTHD             0x1c
#define C_STATE             0xf0
#define C_PROGRESSIVE       (1u << 7)

static const uint32_t ch_base[VOU_NUM_CH] = { 0xc00, 0xd00, 0xe00 };
static const uint32_t ch_int[VOU_NUM_CH] = { 0x10, 0x04, 0x01 };

struct HisiVouV100State {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    QemuConsole *con;
    QEMUTimer *tick[VOU_NUM_CH];
    qemu_irq irq;

    int32_t channel;            /* the one shown; -1: the first enabled */
    bool cb_first;              /* chroma byte order: Cb, Cr */

    uint32_t width, height;
    uint32_t fields[VOU_NUM_CH];
    uint32_t fmt_logged;

    uint32_t regs[VOU_NREGS];
};

static inline uint32_t vr(HisiVouV100State *s, uint32_t off)
{
    return s->regs[off / 4];
}

static void vou_update_irq(HisiVouV100State *s)
{
    qemu_set_irq(s->irq, !!(vr(s, VO_INTSTA) & vr(s, VO_INTMSK)));
}

static bool ch_on(HisiVouV100State *s, int c)
{
    return vr(s, ch_base[c] + C_CTRL) & L_EN;
}

static bool ch_progressive(HisiVouV100State *s, int c)
{
    return vr(s, ch_base[c] + C_CTRL) & C_PROGRESSIVE;
}

/* a channel's active picture, from its sync generator */
static void ch_size(HisiVouV100State *s, int c, uint32_t *w, uint32_t *h)
{
    uint32_t b = ch_base[c];

    *w = (vr(s, b + C_HSYNC1) & 0xffff) + 1;
    *h = (vr(s, b + C_VSYNC) & 0xfff) + 1;
    if (!ch_progressive(s, c)) {
        *h += (vr(s, b + C_VPLUS) & 0xfff) + 1;
    }
    *w = MIN(*w, VOU_MAX_DIM);
    *h = MIN(*h, VOU_MAX_DIM);
}

/* the time between two of the channel's interrupts */
static int64_t ch_period_ns(HisiVouV100State *s, int c)
{
    uint32_t hz;

    if (ch_progressive(s, c)) {
        hz = 60;
    } else {
        hz = (vr(s, ch_base[c] + C_VSYNC) & 0xfff) + 1 == 288 ? 25 : 30;
        if (vr(s, ch_base[c] + C_VTTHD) & (1u << 16)) {
            hz *= 2;                        /* per field */
        }
    }
    return NANOSECONDS_PER_SECOND / hz;
}

static void vou_tick(HisiVouV100State *s, int c)
{
    static const uint32_t layers[] = { VHD, VAD, VSD, G0, G1, G2, G3, HC };

    timer_mod(s->tick[c], qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              ch_period_ns(s, c));
    if (!ch_on(s, c)) {
        return;
    }
    s->fields[c]++;
    /* register updates and coefficient loads take at the boundary */
    for (int i = 0; i < ARRAY_SIZE(layers); i++) {
        s->regs[(layers[i] + L_UPD) / 4] &= ~1u;
    }
    s->regs[VO_PARAUP / 4] = 0;
    s->regs[VO_INTSTA / 4] |= ch_int[c];
    vou_update_irq(s);
}

static void vou_tick0(void *opaque)
{
    vou_tick(opaque, 0);
}

static void vou_tick1(void *opaque)
{
    vou_tick(opaque, 1);
}

static void vou_tick2(void *opaque)
{
    vou_tick(opaque, 2);
}

/* rendering */

static inline uint8_t clamp8(int v)
{
    return v < 0 ? 0 : v > 255 ? 255 : v;
}

/* limited-range YCbCr to RGB, BT.709 (bt709) or BT.601 */
static uint32_t yuv_to_rgb(bool bt709, int y, int cb, int cr)
{
    int r, g, b;

    y = (y - 16) * 298;
    cb -= 128;
    cr -= 128;
    if (bt709) {
        r = (y + 459 * cr + 128) >> 8;
        g = (y - 55 * cb - 136 * cr + 128) >> 8;
        b = (y + 541 * cb + 128) >> 8;
    } else {
        r = (y + 409 * cr + 128) >> 8;
        g = (y - 100 * cb - 208 * cr + 128) >> 8;
        b = (y + 516 * cb + 128) >> 8;
    }
    return 0xff000000 | clamp8(r) << 16 | clamp8(g) << 8 | clamp8(b);
}

static inline uint32_t blend(uint32_t dst, uint32_t rgb, unsigned a)
{
    unsigned na = 255 - a;

    if (a >= 255) {
        return 0xff000000 | rgb;
    }
    return 0xff000000 |
           ((((rgb >> 16) & 0xff) * a + ((dst >> 16) & 0xff) * na) / 255)
           << 16 |
           ((((rgb >> 8) & 0xff) * a + ((dst >> 8) & 0xff) * na) / 255)
           << 8 |
           (((rgb & 0xff) * a + (dst & 0xff) * na) / 255);
}

/* an n-bit component at 8 bits, as CTRL [9:8] says */
static inline unsigned widen(unsigned v, int n, unsigned mode)
{
    unsigned x = v << (8 - n);

    if (mode == 2 && (v >> (n - 1))) {
        x |= (1u << (8 - n)) - 1;           /* fill with the top bit */
    } else if (mode == 3) {
        x |= v >> (2 * n - 8);              /* replicate the top bits */
    }
    return x & 0xff;
}

static void xy(uint32_t v, int *x, int *y)
{
    *x = v & 0xfff;
    *y = (v >> 16) & 0xfff;
}

static void vou_log_fmt(HisiVouV100State *s, bool video, uint32_t fmt)
{
    uint32_t bit = video ? 31 : (fmt & 0x1f);

    if (!(s->fmt_logged & (1u << bit))) {
        s->fmt_logged |= 1u << bit;
        qemu_log_mask(LOG_UNIMP, "hisi-vou-v100: %s layer format 0x%x not "
                      "modelled, layer skipped\n",
                      video ? "video" : "graphics", fmt);
    }
}

/* the visible window of a layer: its rectangle clipped to the screen */
static bool vou_window(uint32_t dfpos, uint32_t dlpos, int w, int h,
                       uint32_t W, uint32_t H, int *x0, int *y0, int *x1,
                       int *y1)
{
    int lx, ly;

    xy(dfpos, x0, y0);
    xy(dlpos, &lx, &ly);
    *x1 = MIN(MIN(lx + 1, *x0 + w), (int)W);
    *y1 = MIN(MIN(ly + 1, *y0 + h), (int)H);
    return *x1 > *x0 && *y1 > *y0;
}

static void vou_draw_video(HisiVouV100State *s, uint32_t b, bool bt709,
                           uint32_t *dst, uint32_t W, uint32_t H)
{
    uint32_t ctrl = vr(s, b + L_CTRL), fmt = ctrl & 0xf;
    uint32_t stride = vr(s, b + V_STRIDE);
    uint32_t ys = stride & 0xffff, cs = stride >> 16;
    uint32_t ya = vr(s, b + V_CADDR), ca = vr(s, b + V_CCADDR);
    unsigned galpha = MIN(vr(s, b + V_CBMPARA) & 0xff, 128) * 255 / 128;
    int iw = (vr(s, b + V_IRESO) & 0xfff) + 1;
    int ih = ((vr(s, b + V_IRESO) >> 16) & 0xfff) + 1;
    int ow = (vr(s, b + V_ORESO) & 0xfff) + 1;
    int oh = ((vr(s, b + V_ORESO) >> 16) & 0xfff) + 1;
    int sx, sy, x0, y0, x1, y1;
    int ci = s->cb_first ? 0 : 1;           /* index of Cb in a pair */
    uint8_t *yrow, *crow;
    int *map;

    if (fmt != 3 && fmt != 4) {
        vou_log_fmt(s, true, fmt);
        return;
    }
    if (!ya || !ys || !cs || !galpha) {
        return;
    }
    xy(vr(s, b + V_SFPOS), &sx, &sy);
    if (!vou_window(vr(s, b + V_DFPOS), vr(s, b + V_DLPOS), ow, oh, W, H,
                    &x0, &y0, &x1, &y1)) {
        return;
    }
    yrow = g_malloc(iw + 1);
    crow = g_malloc(iw + 2);
    map = g_new(int, x1 - x0);
    for (int x = x0; x < x1; x++) {
        map[x - x0] = (int)((int64_t)(x - x0) * iw / ow);
    }
    for (int y = y0; y < y1; y++) {
        int iy = sy + (int)((int64_t)(y - y0) * ih / oh);
        int cy = fmt == 3 ? iy / 2 : iy;
        uint32_t *d = dst + (size_t)y * W;

        if (dma_memory_read(&address_space_memory,
                            ya + (uint64_t)iy * ys + sx, yrow, iw,
                            MEMTXATTRS_UNSPECIFIED) ||
            dma_memory_read(&address_space_memory,
                            ca + (uint64_t)cy * cs + (sx & ~1), crow,
                            (iw + 1) & ~1, MEMTXATTRS_UNSPECIFIED)) {
            break;
        }
        for (int x = x0; x < x1; x++) {
            int ix = map[x - x0];
            const uint8_t *c = crow + (ix & ~1);
            uint32_t rgb = yuv_to_rgb(bt709, yrow[ix], c[ci], c[ci ^ 1]);

            d[x] = blend(d[x], rgb & 0xffffff, galpha);
        }
    }
    g_free(map);
    g_free(crow);
    g_free(yrow);
}

static void vou_draw_gfx(HisiVouV100State *s, uint32_t b, uint32_t *dst,
                         uint32_t W, uint32_t H)
{
    uint32_t ctrl = vr(s, b + L_CTRL), fmt = ctrl & 0xff;
    unsigned ext = (ctrl >> 8) & 3;
    uint32_t cbm = vr(s, b + G_CBMPARA);
    uint32_t kmax = vr(s, b + G_CKEYMAX), kmin = vr(s, b + G_CKEYMIN);
    unsigned galpha = MIN(cbm & 0xff, 128);
    unsigned va0 = kmax >> 24, va1 = kmin >> 24;
    bool range255 = cbm & G_PALPHA_RANGE;
    uint32_t addr = vr(s, b + G_ADDR), stride = vr(s, b + G_STRIDE) & 0xffff;
    int w = (vr(s, b + G_IRESO) & 0xfff) + 1;
    int h = ((vr(s, b + G_IRESO) >> 16) & 0xfff) + 1;
    int bpp, x0, y0, x1, y1;
    uint8_t *row;

    switch (fmt) {
    case 0x42: case 0x48: case 0x49:
        bpp = 2;
        break;
    case 0x50:
        bpp = 3;
        break;
    case 0x68:
        bpp = 4;
        break;
    default:
        vou_log_fmt(s, false, fmt);
        return;
    }
    if (!addr || !galpha ||
        !vou_window(vr(s, b + G_DFPOS), vr(s, b + G_DLPOS), w, h, W, H,
                    &x0, &y0, &x1, &y1)) {
        return;
    }
    row = g_malloc((size_t)(x1 - x0) * bpp);
    for (int y = y0; y < y1; y++) {
        uint32_t *d = dst + (size_t)y * W;

        if (dma_memory_read(&address_space_memory,
                            addr + (uint64_t)(y - y0) * stride, row,
                            (size_t)(x1 - x0) * bpp,
                            MEMTXATTRS_UNSPECIFIED)) {
            break;
        }
        for (int x = x0; x < x1; x++) {
            const uint8_t *p = row + (size_t)(x - x0) * bpp;
            uint32_t v = p[0] | p[1] << 8 |
                         (bpp > 2 ? p[2] << 16 : 0) |
                         (bpp > 3 ? (uint32_t)p[3] << 24 : 0);
            unsigned r, g, bl, pa = 255, a;
            bool has_alpha = true;

            switch (fmt) {
            case 0x42:                      /* RGB565 */
                r = widen(v >> 11, 5, ext);
                g = widen((v >> 5) & 0x3f, 6, ext);
                bl = widen(v & 0x1f, 5, ext);
                has_alpha = false;
                break;
            case 0x48:                      /* ARGB4444 */
                pa = (v >> 12) * 17;
                r = widen((v >> 8) & 0xf, 4, ext);
                g = widen((v >> 4) & 0xf, 4, ext);
                bl = widen(v & 0xf, 4, ext);
                break;
            case 0x49:                      /* ARGB1555 */
                pa = (v & 0x8000) ? va1 : va0;
                r = widen((v >> 10) & 0x1f, 5, ext);
                g = widen((v >> 5) & 0x1f, 5, ext);
                bl = widen(v & 0x1f, 5, ext);
                break;
            case 0x50:                      /* RGB888 */
                r = (v >> 16) & 0xff;
                g = (v >> 8) & 0xff;
                bl = v & 0xff;
                has_alpha = false;
                break;
            default:                        /* ARGB8888 */
                pa = v >> 24;
                r = (v >> 16) & 0xff;
                g = (v >> 8) & 0xff;
                bl = v & 0xff;
                break;
            }
            if (!(cbm & G_PALPHA_EN) || !has_alpha) {
                pa = 255;
            } else if (!range255) {
                pa = MIN(pa, 128) * 255 / 128;
            }
            if (cbm & G_KEY_EN) {
                bool in = r >= ((kmin >> 16) & 0xff) &&
                          r <= ((kmax >> 16) & 0xff) &&
                          g >= ((kmin >> 8) & 0xff) &&
                          g <= ((kmax >> 8) & 0xff) &&
                          bl >= (kmin & 0xff) && bl <= (kmax & 0xff);

                if (in != !!(cbm & G_KEY_OUT)) {
                    continue;
                }
            }
            a = pa * galpha / 128;
            if (a) {
                d[x] = blend(d[x], r << 16 | g << 8 | bl, a);
            }
        }
    }
    g_free(row);
}

/* Mixer 1 (DHD) or 2 (DAD): the bound layers in the priority order */
static void vou_mix(HisiVouV100State *s, int m, bool bt709, uint32_t *dst,
                    uint32_t W, uint32_t H)
{
    uint32_t cfg = vr(s, VO_CBCFG);
    bool m2 = m == 2;

    /* by layer code: its registers, its binding bit (0: Mixer1 only) */
    static const struct {
        uint32_t base;
        int bind;
    } code[6] = {
        [1] = { VHD, 0 }, [2] = { VAD, 25 }, [3] = { G0, 0 },
        [4] = { G1, 27 }, [5] = { G2, 28 },
    };

    for (int i = 0; i < 5; i++) {
        int c = (cfg >> (3 * i)) & 7;
        uint32_t b = c < 6 ? code[c].base : 0;
        bool here;

        if (!b) {
            continue;
        }
        here = code[c].bind ? !!(cfg & (1u << code[c].bind)) == m2 : !m2;
        if (!here || !(vr(s, b + L_CTRL) & L_EN)) {
            continue;
        }
        if (b < G0) {
            vou_draw_video(s, b, bt709, dst, W, H);
        } else {
            vou_draw_gfx(s, b, dst, W, H);
        }
    }
    if (!!(cfg & (1u << 29)) == m2 && (vr(s, HC + L_CTRL) & L_EN)) {
        vou_draw_gfx(s, HC, dst, W, H);
    }
}

static void vou_compose(HisiVouV100State *s, int c, uint32_t *dst,
                        uint32_t W, uint32_t H)
{
    bool bt709 = c == 0;
    uint32_t bkg = c == 0 ? vr(s, VO_CBMBKG1) :
                   c == 1 ? vr(s, VO_CBMBKG2) : 0x108080;
    uint32_t fill = yuv_to_rgb(bt709, (bkg >> 16) & 0xff, (bkg >> 8) & 0xff,
                               bkg & 0xff);

    for (size_t i = 0; i < (size_t)W * H; i++) {
        dst[i] = fill;
    }
    if (c < 2) {
        vou_mix(s, c + 1, bt709, dst, W, H);
        return;
    }
    /* Mixer3: G3 over VSD, or under it with CBCFG [15] */
    for (int i = 0; i < 2; i++) {
        uint32_t b = (i == 0) == !(vr(s, VO_CBCFG) & (1u << 15)) ? VSD : G3;

        if (vr(s, b + L_CTRL) & L_EN) {
            if (b == VSD) {
                vou_draw_video(s, b, false, dst, W, H);
            } else {
                vou_draw_gfx(s, b, dst, W, H);
            }
        }
    }
}

static int vou_shown_channel(HisiVouV100State *s)
{
    if (s->channel >= 0 && s->channel < VOU_NUM_CH) {
        return ch_on(s, s->channel) ? s->channel : -1;
    }
    for (int c = 0; c < VOU_NUM_CH; c++) {
        if (ch_on(s, c)) {
            return c;
        }
    }
    return -1;
}

static void vou_gfx_update(void *opaque)
{
    HisiVouV100State *s = HISI_VOU_V100(opaque);
    DisplaySurface *surface;
    int c = vou_shown_channel(s);
    uint32_t w = s->width, h = s->height;

    if (c >= 0) {
        ch_size(s, c, &w, &h);
    }
    if (w != s->width || h != s->height) {
        s->width = w;
        s->height = h;
        qemu_console_resize(s->con, w, h);
    }
    surface = qemu_console_surface(s->con);
    if (c < 0) {
        memset(surface_data(surface), 0, surface_stride(surface) * h);
    } else {
        vou_compose(s, c, (uint32_t *)surface_data(surface), w, h);
    }
    dpy_gfx_update_full(s->con);
}

static void vou_invalidate(void *opaque)
{
}

static const GraphicHwOps vou_gfx_ops = {
    .invalidate = vou_invalidate,
    .gfx_update = vou_gfx_update,
};

static uint64_t vou_read(void *opaque, hwaddr addr, unsigned size)
{
    HisiVouV100State *s = HISI_VOU_V100(opaque);

    addr &= ~3;
    for (int c = 0; c < VOU_NUM_CH; c++) {
        if (addr == ch_base[c] + C_STATE) {
            /* the field being shown; vblank as the interrupt is taken */
            return 2 | (!ch_progressive(s, c) && (s->fields[c] & 1) ? 4 : 0);
        }
    }
    return s->regs[addr / 4];
}

static void vou_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    HisiVouV100State *s = HISI_VOU_V100(opaque);

    addr &= ~3;
    switch (addr) {
    case VO_INTSTA:
        s->regs[addr / 4] &= ~val;          /* write 1 to clear */
        vou_update_irq(s);
        return;
    case VO_INTMSK:
        s->regs[addr / 4] = val;
        vou_update_irq(s);
        return;
    case 0x00c:                             /* version: read only */
    case 0x010:
        return;
    }
    s->regs[addr / 4] = val;
}

static const MemoryRegionOps vou_ops = {
    .read = vou_read,
    .write = vou_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

/* the datasheet's reset values of the registers the drivers read back */
static const struct {
    uint32_t off, val;
} vou_reset_regs[] = {
    { 0x00c, 0x76756f76 }, { 0x010, 0x30303034 },
    { 0x1f0, 0x08000001 }, { 0x2f0, 0x08000001 },
    { 0xc00, 0x000000ec }, { 0xc04, 0x0010a257 }, { 0xc08, 0x00d7031f },
    { 0xc0c, 0x00000027 }, { 0xc14, 0x0003007f }, { 0xc1c, 0x00000001 },
    { 0xd04, 0x0011511f }, { 0xd08, 0x010702cf }, { 0xd0c, 0x00000017 },
    { 0xd10, 0x0011611f }, { 0xd1c, 0x00000001 },
    { 0xe04, 0x0011511f }, { 0xe08, 0x010702cf }, { 0xe0c, 0x00000017 },
    { 0xe10, 0x0011611f }, { 0xe1c, 0x00000001 },
};

static void vou_reset(DeviceState *dev)
{
    HisiVouV100State *s = HISI_VOU_V100(dev);

    memset(s->regs, 0, sizeof(s->regs));
    for (int i = 0; i < ARRAY_SIZE(vou_reset_regs); i++) {
        s->regs[vou_reset_regs[i].off / 4] = vou_reset_regs[i].val;
    }
    for (int c = 0; c < VOU_NUM_CH; c++) {
        uint32_t b = ch_base[c];

        /* output colour matrix and clip, all channels */
        s->regs[(b + 0x20) / 4] = 0x07c30180;
        s->regs[(b + 0x28) / 4] = 0x0000012a;
        s->regs[(b + 0x2c) / 4] = 0x012a01cb;
        s->regs[(b + 0x30) / 4] = 0x1f771fc9;
        s->regs[(b + 0x34) / 4] = 0x021d012a;
        s->regs[(b + 0x3c) / 4] = 0x00101010;
        s->regs[(b + 0x40) / 4] = 0x00ebf0f0;
        s->fields[c] = 0;
        timer_mod(s->tick[c], qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  ch_period_ns(s, c));
    }
    vou_update_irq(s);
}

static void vou_realize(DeviceState *dev, Error **errp)
{
    HisiVouV100State *s = HISI_VOU_V100(dev);
    static QEMUTimerCB *const ticks[VOU_NUM_CH] = {
        vou_tick0, vou_tick1, vou_tick2,
    };

    if (s->channel < -1 || s->channel >= VOU_NUM_CH) {
        error_setg(errp, "hisi-vou-v100: channel %d: -1 (the first "
                   "enabled), 0 (HD), 1 (AD) or 2 (SD)", s->channel);
        return;
    }
    for (int c = 0; c < VOU_NUM_CH; c++) {
        s->tick[c] = timer_new_ns(QEMU_CLOCK_VIRTUAL, ticks[c], s);
    }
    s->width = VOU_DEFAULT_W;
    s->height = VOU_DEFAULT_H;
    s->con = graphic_console_init(dev, 0, &vou_gfx_ops, s);
    qemu_console_resize(s->con, s->width, s->height);
}

static void vou_init(Object *obj)
{
    HisiVouV100State *s = HISI_VOU_V100(obj);

    memory_region_init_io(&s->iomem, obj, &vou_ops, s, TYPE_HISI_VOU_V100,
                          VOU_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static const Property vou_properties[] = {
    DEFINE_PROP_INT32("channel", HisiVouV100State, channel, -1),
    DEFINE_PROP_BOOL("chroma-cb-first", HisiVouV100State, cb_first, false),
};

static int vou_post_load(void *opaque, int version_id)
{
    vou_update_irq(HISI_VOU_V100(opaque));
    return 0;
}

static const VMStateDescription vmstate_vou = {
    .name = TYPE_HISI_VOU_V100,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = vou_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, HisiVouV100State, VOU_NREGS),
        VMSTATE_UINT32_ARRAY(fields, HisiVouV100State, VOU_NUM_CH),
        VMSTATE_TIMER_PTR_ARRAY(tick, HisiVouV100State, VOU_NUM_CH),
        VMSTATE_END_OF_LIST()
    }
};

static void vou_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = vou_realize;
    device_class_set_legacy_reset(dc, vou_reset);
    device_class_set_props(dc, vou_properties);
    dc->vmsd = &vmstate_vou;
}

static const TypeInfo vou_types[] = {
    {
        .name           = TYPE_HISI_VOU_V100,
        .parent         = TYPE_SYS_BUS_DEVICE,
        .instance_size  = sizeof(HisiVouV100State),
        .instance_init  = vou_init,
        .class_init     = vou_class_init,
    },
};

DEFINE_TYPES(vou_types)
