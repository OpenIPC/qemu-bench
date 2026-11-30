/*
 * HiSilicon Hi3536CV100 / Hi3536DV100 video output unit (VOU, "VDP")
 *
 * The NVR SoCs' display engine: video layers (YUV semi-planar surfaces,
 * the live-view windows and U-Boot's "startvl" picture), graphics layers
 * (the framebuffers HiFB and U-Boot's "startgx" logo use) and a mixer per
 * output channel that puts them over a background colour, timed by that
 * channel's sync generator. The model composites the planes of one
 * channel into a QEMU console and raises the channel's vertical timing
 * interrupt each frame.
 *
 * Register map, from the vendor U-Boot VO driver (product/hiosd/vo/
 * hi3536c and hi3536dv100: vou_reg.h's VOU_REGS_S, vou_hal.c). Both dies
 * have the same block; they name its parts differently. Offsets from the
 * VOU base (0x13020000 on both):
 *
 *   0x0004 VOINTSTA     raw interrupt status
 *   0x0008 VOMSKINTSTA  masked status; write 1 to clear
 *   0x000c VOINTMSK     1 = enabled
 *   0x0024..0x002c      a second status / masked / mask set, the same bits
 *          bits: 0..2 channel 0 vertical timing thresholds 1..3, 4..6 the
 *          same for channel 1, 16 channel 2's (DSD)
 *   0x0800 + n * 0x1000 video layer n (V0..V4)
 *        +0x000 CTRL  [3:0] ifmt (3 SP420, 4 SP422), [11] uv_order,
 *                     [31] surface_en
 *        +0x004 UPD   [0] regup, cleared by the next frame
 *        +0x038 CBMPARA [7:0] global alpha
 *        +0x108 VFPOS / +0x10c VLPOS  video rect (inclusive), x[11:0] y[23:12]
 *        +0x200 + a * 0x20 multi-area region a (0..15):
 *             +0x00 RESO [11:0] width - 1   +0x04 LADDR  +0x08 CADDR
 *             +0x0c STRIDE luma [15:0], chroma [31:16], bytes
 *             +0x10 VFPOS / +0x14 VLPOS  the area on the layer
 *             +0x18 CTRL  [5] p0_en
 *   0x6000 + n * 0x800  graphics layer n (G0..G4)
 *        +0x000 CTRL  [7:0] ifmt (0x49 ARGB1555, 0x68 ARGB8888, ...),
 *                     [31] surface_en
 *        +0x004 UPD   [0] regup
 *        +0x010 ADDR  +0x01c STRIDE [15:0] in 16 byte units
 *        +0x020 IRESO width - 1 [11:0], height - 1 [23:12]
 *        +0x030 CBMPARA [7:0] global alpha, [12] pixel alpha on,
 *                       [13] premultiplied
 *        +0x034 CKEYMAX [31:24] va0, ARGB1555's alpha for A = 0
 *        +0x038 CKEYMIN [31:24] va1, its alpha for A = 1
 *        +0x080 DFPOS / +0x084 DLPOS  display rect (inclusive)
 *   0xb400 / 0xb408     channel 0's background (CBM_BKG1) and mixer
 *                       (CBM_MIX1); 0xb420 / 0xb428 channel 1's; 0xb600 /
 *                       0xb608 channel 2's (MIXDSD). Background: 10-bit
 *                       Y [29:20], Cb [19:10], Cr [9:0]. Mixer: priority
 *                       0 (bottom) to 4 in nibbles, each a layer code:
 *                         channel 0: 1 V0, 2 G0, 9 V1 (VP), 0xa G2 (HC0)
 *                         channel 1: 3 V3, 4 G4, 9 V1, 0xa G2
 *                         channel 2: 1 V4, 2 G1, 0xa G2
 *   0xc000 + c * 0x400  channel c's sync generator (DHD0, DHD1, DSD0)
 *        +0x00 CTRL   [0] regup, [4] iop (1 progressive), [31] intf_en
 *        +0x04 VSYNC  vact - 1 [11:0], vbb - 1 [19:12], vfb - 1 [27:20]
 *        +0x08 HSYNC1 hact - 1 [15:0], hbb - 1 [31:16]
 *        +0x0c HSYNC2 hfb - 1 [15:0]
 *        +0x10 VPLUS  the bottom field's bvact - 1 [11:0] ...
 *        +0xf0 STATE  [0] vback_blank, [1] vblank, [2] bottom field,
 *                     [15:3] current line
 *
 * The Hi3536CV100 driver calls the channels DHD0 (0xc000), DHD1 (0xc400)
 * and DSD0, its layers VHD0 = V0, VP = V1, VHD1 = V3, VSD0 = V4 and
 * G0, G1, HC0 = G2, HC1 = G3, G4. The Hi3536DV100 driver has one HD
 * channel, which it calls DHD1, at 0xc400 (mixer CBM_MIX2), its VHD1 at
 * V3 and its framebuffer layer G4 at 0x8000 -- the same silicon with
 * DHD0 / V0 / G0 left out.
 *
 * Modelled: the active size from the channel's timing (top + bottom
 * field when interlaced), the background, graphics layers in ARGB1555,
 * ARGB4444, ARGB8888, RGB565, RGB555, RGB444, RGB888 and KRGB888 with
 * per-pixel and global alpha, video layers in YCbCr semi-planar 4:2:0 and
 * 4:2:2 (up to 16 areas, global alpha), mixed in the mixer's priority
 * order (the driver's default order when it never programmed a mixer).
 * The YCbCr parts (background, video) are converted as full-range BT.601,
 * which is what the driver's Rgb2Yuv_full() makes of a background colour.
 * Not modelled: scaling (layers are shown 1:1), the colour space
 * converters, gamma, write-back, compression, colour keys and the CVBS
 * encoder. Registers are not double-buffered: a write shows at once, and
 * regup / paraup bits clear at the next frame, as the hardware's do.
 *
 * The console shows one channel: the "channel" property, or by default
 * the lowest-numbered one whose interface is enabled.
 *
 * Copyright (c) 2026 OpenIPC
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "ui/console.h"
#include "qom/object.h"
#include "system/address-spaces.h"

#define TYPE_HISI_VOU "hisi-vou"
OBJECT_DECLARE_SIMPLE_TYPE(HisiVouState, HISI_VOU)

#define VOU_SIZE            0x10000
#define VOU_NREGS           (VOU_SIZE / 4)

#define VOINTSTA            0x0004
#define VOMSKINTSTA         0x0008
#define VOINTMSK            0x000c
#define VOINTSTA1           0x0024
#define VOMSKINTSTA1        0x0028
#define VOINTMSK1           0x002c

#define VOU_NUM_V           5
#define V_BASE(n)           (0x0800 + (n) * 0x1000)
#define V_CTRL              0x000
#define V_UPD               0x004
#define V_CBMPARA           0x038
#define V_PARAUP            0x040
#define V_VFPOS             0x108
#define V_AREA(a)           (0x200 + (a) * 0x20)
#define V_AREA_RESO         0x00
#define V_AREA_LADDR        0x04
#define V_AREA_CADDR        0x08
#define V_AREA_STRIDE       0x0c
#define V_AREA_VFPOS        0x10
#define V_AREA_VLPOS        0x14
#define V_AREA_CTRL         0x18
#define V_AREA_EN           (1 << 5)
#define V_NUM_AREAS         16
#define V_UV_ORDER          (1 << 11)
#define V_FMT_SP420         0x3
#define V_FMT_SP422         0x4

#define VOU_NUM_G           5
#define G_BASE(n)           (0x6000 + (n) * 0x800)
#define G_CTRL              0x000
#define G_UPD               0x004
#define G_ADDR              0x010
#define G_STRIDE            0x01c
#define G_IRESO             0x020
#define G_CBMPARA           0x030
#define G_CKEYMAX           0x034
#define G_CKEYMIN           0x038
#define G_PARAUP            0x044
#define G_DFPOS             0x080
#define G_DLPOS             0x084
#define G_PALPHA_EN         (1 << 12)
#define G_PREMULT           (1 << 13)

/* HAL_DISP_PIXEL_FORMAT_E (vou_def.h) */
#define G_FMT_RGB444        0x40
#define G_FMT_RGB555        0x41
#define G_FMT_RGB565        0x42
#define G_FMT_ARGB4444      0x48
#define G_FMT_ARGB1555      0x49
#define G_FMT_RGB888        0x50
#define G_FMT_KRGB888       0x60
#define G_FMT_ARGB8888      0x68

#define CTRL_SURFACE_EN     (1u << 31)
#define UPD_REGUP           1

#define VOU_NUM_CH          3
#define DHD_BASE(c)         (0xc000 + (c) * 0x400)
#define DHD_CTRL            0x00
#define DHD_VSYNC           0x04
#define DHD_HSYNC1          0x08
#define DHD_HSYNC2          0x0c
#define DHD_VPLUS           0x10
#define DHD_PARAUP          0xec
#define DHD_STATE           0xf0
#define DHD_CTRL_IOP        (1 << 4)
#define DHD_CTRL_INTF_EN    (1u << 31)

/* self-clearing update requests outside the layers and channels */
static const uint32_t vou_upd_regs[] = {
    0x5804, 0x5810,                     /* VP0_UPD, VP0_PARAUP */
    0x9004, 0x9018,                     /* GP0_UPD, GP0_PARAUP */
    0xa004, 0xa804, 0xac04,             /* WBC_G0, WBC_GP0, WBC_DHD0 UPD */
    0xd004, 0xd104, 0xd204, 0xd304,     /* INTF_UPD, per interface */
};

/* each channel's background, mixer, and its vertical timing bits */
static const struct {
    uint32_t bkg, mix, int_bits;
    int8_t code[16];        /* mixer code -> layer: 0..4 V, 5..9 G */
    int8_t dflt[5];         /* the driver's VOU_DRV_DefLayerBindDev */
} vou_ch[VOU_NUM_CH] = {
    { 0xb400, 0xb408, 0x7,
      { -1, 0, 5, -1, -1, -1, -1, -1, -1, 1, 7, -1, -1, -1, -1, -1 },
      { 0, 1, 5, 7, -1 } },
    { 0xb420, 0xb428, 0x70,
      { -1, -1, -1, 3, 9, -1, -1, -1, -1, 1, 7, -1, -1, -1, -1, -1 },
      { 3, 1, 9, -1, -1 } },
    { 0xb600, 0xb608, 0x10000,
      { -1, 4, 6, -1, -1, -1, -1, -1, -1, -1, 7, -1, -1, -1, -1, -1 },
      { 4, 6, 7, -1, -1 } },
};

#define VOU_DEFAULT_W       640
#define VOU_DEFAULT_H       480
#define VOU_MAX_DIM         4096

struct HisiVouState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    QemuConsole *con;
    QEMUTimer *vblank;
    qemu_irq irq;

    uint32_t refresh_hz;
    int32_t channel;            /* -1: the first enabled one */

    uint32_t width, height;
    uint32_t frames;
    int64_t frame_start;        /* virtual ns of the last frame start */
    uint32_t fmt_logged[8];     /* unsupported formats, once each */

    uint32_t regs[VOU_NREGS];
};

static inline uint32_t vr(HisiVouState *s, uint32_t off)
{
    return s->regs[off / 4];
}

static int64_t vou_period_ns(HisiVouState *s)
{
    return NANOSECONDS_PER_SECOND / (s->refresh_hz ? s->refresh_hz : 60);
}

static void vou_update_irq(HisiVouState *s)
{
    uint32_t raw = vr(s, VOINTSTA);

    qemu_set_irq(s->irq, !!((raw & vr(s, VOINTMSK)) |
                            (raw & vr(s, VOINTMSK1))));
}

/* A channel's active picture, from its sync generator */
static bool vou_ch_size(HisiVouState *s, int c, uint32_t *w, uint32_t *h)
{
    uint32_t b = DHD_BASE(c);
    uint32_t ctrl = vr(s, b + DHD_CTRL);

    if (!(ctrl & DHD_CTRL_INTF_EN)) {
        return false;
    }
    *w = (vr(s, b + DHD_HSYNC1) & 0xffff) + 1;
    *h = (vr(s, b + DHD_VSYNC) & 0xfff) + 1;
    if (!(ctrl & DHD_CTRL_IOP)) {           /* interlaced: both fields */
        *h += (vr(s, b + DHD_VPLUS) & 0xfff) + 1;
    }
    *w = MIN(*w, VOU_MAX_DIM);
    *h = MIN(*h, VOU_MAX_DIM);
    return true;
}

static int vou_shown_channel(HisiVouState *s)
{
    uint32_t w, h;
    int c;

    if (s->channel >= 0 && s->channel < VOU_NUM_CH) {
        return s->channel;
    }
    for (c = 0; c < VOU_NUM_CH; c++) {
        if (vou_ch_size(s, c, &w, &h)) {
            return c;
        }
    }
    return -1;
}

static void vou_log_fmt(HisiVouState *s, bool video, uint32_t fmt)
{
    uint32_t bit = (video ? 0x100 : 0) | (fmt & 0xff);

    if (!(s->fmt_logged[bit / 32 & 7] & (1u << (bit % 32)))) {
        s->fmt_logged[bit / 32 & 7] |= 1u << (bit % 32);
        qemu_log_mask(LOG_UNIMP, "hisi-vou: %s layer format 0x%x not "
                      "modelled, layer skipped\n",
                      video ? "video" : "graphics", fmt);
    }
}

static inline uint8_t clamp8(int v)
{
    return v < 0 ? 0 : v > 255 ? 255 : v;
}

/* full-range BT.601, the inverse of the driver's Rgb2Yuv_full() */
static uint32_t yuv_to_rgb(int y, int cb, int cr)
{
    int r = y + ((359 * (cr - 128)) >> 8);
    int g = y - ((88 * (cb - 128) + 183 * (cr - 128)) >> 8);
    int b = y + ((454 * (cb - 128)) >> 8);

    return 0xff000000 | clamp8(r) << 16 | clamp8(g) << 8 | clamp8(b);
}

static inline uint32_t blend(uint32_t dst, uint32_t rgb, unsigned a,
                             bool premult)
{
    unsigned na = 255 - a;
    unsigned r = (rgb >> 16) & 0xff, g = (rgb >> 8) & 0xff, b = rgb & 0xff;
    unsigned dr = (dst >> 16) & 0xff, dg = (dst >> 8) & 0xff, db = dst & 0xff;

    if (a == 255 && !premult) {
        return 0xff000000 | rgb;
    }
    if (premult) {
        r = MIN(255, r + dr * na / 255);
        g = MIN(255, g + dg * na / 255);
        b = MIN(255, b + db * na / 255);
    } else {
        r = (r * a + dr * na) / 255;
        g = (g * a + dg * na) / 255;
        b = (b * a + db * na) / 255;
    }
    return 0xff000000 | r << 16 | g << 8 | b;
}

static inline unsigned x5(unsigned v)
{
    return (v << 3) | (v >> 2);
}

static inline unsigned x4(unsigned v)
{
    return v * 17;
}

static inline unsigned x6(unsigned v)
{
    return (v << 2) | (v >> 4);
}

static void vou_draw_gfx(HisiVouState *s, int n, uint32_t *dst,
                         uint32_t W, uint32_t H)
{
    uint32_t b = G_BASE(n);
    uint32_t ctrl = vr(s, b + G_CTRL), fmt = ctrl & 0xff;
    uint32_t cbm = vr(s, b + G_CBMPARA);
    uint32_t galpha = cbm & 0xff;
    bool palpha = cbm & G_PALPHA_EN, premult = cbm & G_PREMULT;
    unsigned va0 = vr(s, b + G_CKEYMAX) >> 24;
    unsigned va1 = vr(s, b + G_CKEYMIN) >> 24;
    hwaddr addr = vr(s, b + G_ADDR);
    uint32_t stride = (vr(s, b + G_STRIDE) & 0xffff) << 4;
    uint32_t ireso = vr(s, b + G_IRESO);
    uint32_t iw = (ireso & 0xfff) + 1, ih = ((ireso >> 12) & 0xfff) + 1;
    uint32_t df = vr(s, b + G_DFPOS), dl = vr(s, b + G_DLPOS);
    uint32_t x0 = df & 0xfff, y0 = (df >> 12) & 0xfff;
    uint32_t x1 = dl & 0xfff, y1 = (dl >> 12) & 0xfff;
    uint32_t w = iw, h = ih, bpp, x, y;
    g_autofree uint8_t *line = NULL;

    if (!(ctrl & CTRL_SURFACE_EN) || !galpha) {
        return;
    }
    switch (fmt) {
    case G_FMT_RGB444: case G_FMT_RGB555: case G_FMT_RGB565:
    case G_FMT_ARGB4444: case G_FMT_ARGB1555:
        bpp = 2;
        break;
    case G_FMT_RGB888:
        bpp = 3;
        break;
    case G_FMT_KRGB888: case G_FMT_ARGB8888:
        bpp = 4;
        break;
    default:
        vou_log_fmt(s, false, fmt);
        return;
    }
    if (x1 >= x0 && y1 >= y0 && (x1 | y1)) {
        w = MIN(w, x1 - x0 + 1);
        h = MIN(h, y1 - y0 + 1);
    }
    if (x0 >= W || y0 >= H) {
        return;
    }
    w = MIN(w, W - x0);
    h = MIN(h, H - y0);
    line = g_malloc(w * bpp);

    for (y = 0; y < h; y++) {
        uint32_t *d = dst + (y0 + y) * W + x0;

        address_space_read(&address_space_memory, addr + (hwaddr)y * stride,
                           MEMTXATTRS_UNSPECIFIED, line, w * bpp);
        for (x = 0; x < w; x++) {
            const uint8_t *p = line + x * bpp;
            uint32_t v = bpp == 2 ? lduw_le_p(p) :
                         bpp == 3 ? (p[0] | p[1] << 8 | p[2] << 16) :
                         ldl_le_p(p);
            unsigned r, g, bl, a = 255;

            switch (fmt) {
            case G_FMT_ARGB1555:
                a = palpha ? ((v & 0x8000) ? va1 : va0) : 255;
                /* fall through */
            case G_FMT_RGB555:
                r = x5(v >> 10 & 31); g = x5(v >> 5 & 31); bl = x5(v & 31);
                break;
            case G_FMT_ARGB4444:
                a = palpha ? x4(v >> 12) : 255;
                /* fall through */
            case G_FMT_RGB444:
                r = x4(v >> 8 & 15); g = x4(v >> 4 & 15); bl = x4(v & 15);
                break;
            case G_FMT_RGB565:
                r = x5(v >> 11); g = x6(v >> 5 & 63); bl = x5(v & 31);
                break;
            case G_FMT_ARGB8888:
                a = palpha ? v >> 24 : 255;
                /* fall through */
            default:        /* RGB888, KRGB888 */
                r = v >> 16 & 0xff; g = v >> 8 & 0xff; bl = v & 0xff;
                break;
            }
            a = a * galpha / 255;
            if (a) {
                d[x] = blend(d[x], r << 16 | g << 8 | bl, a, premult);
            }
        }
    }
}

static void vou_draw_video(HisiVouState *s, int n, uint32_t *dst,
                           uint32_t W, uint32_t H)
{
    uint32_t b = V_BASE(n);
    uint32_t ctrl = vr(s, b + V_CTRL), fmt = ctrl & 0xf;
    uint32_t galpha = vr(s, b + V_CBMPARA) & 0xff;
    uint32_t vf = vr(s, b + V_VFPOS);
    uint32_t ox = vf & 0xfff, oy = (vf >> 12) & 0xfff;
    bool vu = !(ctrl & V_UV_ORDER);     /* 0: Cr first, YVU (NV21) */
    int a;

    if (!(ctrl & CTRL_SURFACE_EN) || !galpha) {
        return;
    }
    if (fmt != V_FMT_SP420 && fmt != V_FMT_SP422) {
        vou_log_fmt(s, true, fmt);
        return;
    }
    for (a = 0; a < V_NUM_AREAS; a++) {
        uint32_t ab = b + V_AREA(a);
        uint32_t f = vr(s, ab + V_AREA_VFPOS), l = vr(s, ab + V_AREA_VLPOS);
        uint32_t x0 = ox + (f & 0xfff), y0 = oy + ((f >> 12) & 0xfff);
        uint32_t x1 = ox + (l & 0xfff), y1 = oy + ((l >> 12) & 0xfff);
        uint32_t st = vr(s, ab + V_AREA_STRIDE);
        uint32_t ls = st & 0xffff, cs = st >> 16;
        hwaddr la = vr(s, ab + V_AREA_LADDR), ca = vr(s, ab + V_AREA_CADDR);
        uint32_t w, h, x, y;
        g_autofree uint8_t *yl = NULL, *cl = NULL;

        if (!(vr(s, ab + V_AREA_CTRL) & V_AREA_EN) || x1 < x0 || y1 < y0) {
            continue;
        }
        w = MIN(x1 - x0 + 1, (vr(s, ab + V_AREA_RESO) & 0xfff) + 1);
        h = y1 - y0 + 1;
        if (x0 >= W || y0 >= H) {
            continue;
        }
        w = MIN(w, W - x0);
        h = MIN(h, H - y0);
        if (!cs) {
            cs = ls;
        }
        yl = g_malloc(w);
        cl = g_malloc(w + 2);
        for (y = 0; y < h; y++) {
            uint32_t *d = dst + (y0 + y) * W + x0;
            uint32_t cy = fmt == V_FMT_SP420 ? y / 2 : y;

            address_space_read(&address_space_memory, la + (hwaddr)y * ls,
                               MEMTXATTRS_UNSPECIFIED, yl, w);
            address_space_read(&address_space_memory, ca + (hwaddr)cy * cs,
                               MEMTXATTRS_UNSPECIFIED, cl, (w + 1) & ~1);
            for (x = 0; x < w; x++) {
                const uint8_t *c = cl + (x & ~1);
                int cb = vu ? c[1] : c[0], cr = vu ? c[0] : c[1];
                uint32_t rgb = yuv_to_rgb(yl[x], cb, cr) & 0xffffff;

                d[x] = blend(d[x], rgb, galpha, false);
            }
        }
    }
}

static void vou_compose(HisiVouState *s, int c, uint32_t *dst,
                        uint32_t W, uint32_t H)
{
    uint32_t bkg = vr(s, vou_ch[c].bkg), mix = vr(s, vou_ch[c].mix);
    uint32_t fill = yuv_to_rgb((bkg >> 22) & 0xff, (bkg >> 12) & 0xff,
                               (bkg >> 2) & 0xff);
    int8_t order[5];
    int i;

    for (i = 0; i < W * H; i++) {
        dst[i] = fill;
    }
    for (i = 0; i < 5; i++) {
        order[i] = mix ? vou_ch[c].code[(mix >> (4 * i)) & 0xf] :
                         vou_ch[c].dflt[i];
    }
    for (i = 0; i < 5; i++) {
        if (order[i] < 0) {
            continue;
        }
        if (order[i] < VOU_NUM_V) {
            vou_draw_video(s, order[i], dst, W, H);
        } else {
            vou_draw_gfx(s, order[i] - VOU_NUM_V, dst, W, H);
        }
    }
}

static void vou_gfx_update(void *opaque)
{
    HisiVouState *s = HISI_VOU(opaque);
    DisplaySurface *surface;
    int c = vou_shown_channel(s);
    uint32_t w = s->width, h = s->height;

    if (c >= 0 && !vou_ch_size(s, c, &w, &h)) {
        c = -1;                             /* forced channel, disabled */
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

static void vou_vblank(void *opaque)
{
    HisiVouState *s = HISI_VOU(opaque);
    int c, n;

    s->frames++;
    s->frame_start = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    for (c = 0; c < VOU_NUM_CH; c++) {
        uint32_t b = DHD_BASE(c);

        s->regs[(b + DHD_CTRL) / 4] &= ~UPD_REGUP;
        s->regs[(b + DHD_PARAUP) / 4] = 0;
        if (vr(s, b + DHD_CTRL) & DHD_CTRL_INTF_EN) {
            s->regs[VOINTSTA / 4] |= vou_ch[c].int_bits;
        }
    }
    for (n = 0; n < VOU_NUM_V; n++) {
        s->regs[(V_BASE(n) + V_UPD) / 4] &= ~UPD_REGUP;
        s->regs[(V_BASE(n) + V_PARAUP) / 4] = 0;
    }
    for (n = 0; n < VOU_NUM_G; n++) {
        s->regs[(G_BASE(n) + G_UPD) / 4] &= ~UPD_REGUP;
        s->regs[(G_BASE(n) + G_PARAUP) / 4] = 0;
    }
    for (n = 0; n < ARRAY_SIZE(vou_upd_regs); n++) {
        s->regs[vou_upd_regs[n] / 4] = 0;
    }
    vou_update_irq(s);
    timer_mod(s->vblank, s->frame_start + vou_period_ns(s));
}

/* DHDn_STATE: where the scan is, from the time since the frame began */
static uint32_t vou_dhd_state(HisiVouState *s, int c)
{
    uint32_t b = DHD_BASE(c);
    uint32_t vs = vr(s, b + DHD_VSYNC);
    uint32_t vact = (vs & 0xfff) + 1;
    uint32_t vtotal = vact + ((vs >> 12) & 0xff) + 1 + ((vs >> 20) & 0xff) + 1;
    int64_t t = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->frame_start;
    uint32_t line, st;

    t = MAX(0, MIN(t, vou_period_ns(s) - 1));
    line = t * vtotal / vou_period_ns(s);
    st = (line & 0x1fff) << 3;
    if (line >= vact) {
        st |= 3;                            /* vback_blank, vblank */
    }
    if (!(vr(s, b + DHD_CTRL) & DHD_CTRL_IOP) && (s->frames & 1)) {
        st |= 4;                            /* bottom field */
    }
    return st;
}

static uint64_t vou_read(void *opaque, hwaddr addr, unsigned size)
{
    HisiVouState *s = HISI_VOU(opaque);
    uint32_t raw = vr(s, VOINTSTA);
    int c;

    addr &= ~3;
    switch (addr) {
    case VOMSKINTSTA:
        return raw & vr(s, VOINTMSK);
    case VOINTSTA1:
        return raw;
    case VOMSKINTSTA1:
        return raw & vr(s, VOINTMSK1);
    }
    for (c = 0; c < VOU_NUM_CH; c++) {
        if (addr == DHD_BASE(c) + DHD_STATE) {
            return vou_dhd_state(s, c);
        }
    }
    return s->regs[addr / 4];
}

static void vou_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    HisiVouState *s = HISI_VOU(opaque);

    addr &= ~3;
    switch (addr) {
    case VOINTSTA:
    case VOMSKINTSTA:
    case VOINTSTA1:
    case VOMSKINTSTA1:
        s->regs[VOINTSTA / 4] &= ~val;      /* write 1 to clear */
        vou_update_irq(s);
        return;
    case VOINTMSK:
    case VOINTMSK1:
        s->regs[addr / 4] = val;
        vou_update_irq(s);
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

static void vou_reset(DeviceState *dev)
{
    HisiVouState *s = HISI_VOU(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->frames = 0;
    vou_update_irq(s);
}

static void vou_realize(DeviceState *dev, Error **errp)
{
    HisiVouState *s = HISI_VOU(dev);

    s->width = VOU_DEFAULT_W;
    s->height = VOU_DEFAULT_H;
    s->con = graphic_console_init(dev, 0, &vou_gfx_ops, s);
    qemu_console_resize(s->con, s->width, s->height);

    s->vblank = timer_new_ns(QEMU_CLOCK_VIRTUAL, vou_vblank, s);
    s->frame_start = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    timer_mod(s->vblank, s->frame_start + vou_period_ns(s));
}

static void vou_init(Object *obj)
{
    HisiVouState *s = HISI_VOU(obj);

    memory_region_init_io(&s->iomem, obj, &vou_ops, s, TYPE_HISI_VOU,
                          VOU_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static const Property vou_properties[] = {
    DEFINE_PROP_UINT32("refresh-hz", HisiVouState, refresh_hz, 60),
    DEFINE_PROP_INT32("channel", HisiVouState, channel, -1),
};

static const VMStateDescription vmstate_vou = {
    .name = TYPE_HISI_VOU,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, HisiVouState, VOU_NREGS),
        VMSTATE_UINT32(frames, HisiVouState),
        VMSTATE_INT64(frame_start, HisiVouState),
        VMSTATE_TIMER_PTR(vblank, HisiVouState),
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
        .name           = TYPE_HISI_VOU,
        .parent         = TYPE_SYS_BUS_DEVICE,
        .instance_size  = sizeof(HisiVouState),
        .instance_init  = vou_init,
        .class_init     = vou_class_init,
    },
};

DEFINE_TYPES(vou_types)
