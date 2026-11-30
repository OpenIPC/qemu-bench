/*
 * HiSilicon Hi3536CV100 / Hi3536DV100 / Hi3520DV200 video output unit
 * (VOU, "VDP")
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
 *                       [13] premultiplied, [14] colour key on,
 *                       [15] key mode (0 the colours inside the range are
 *                       keyed, 1 those outside it)
 *        +0x034 CKEYMAX [31:24] va0, ARGB1555's alpha for A = 0;
 *                       [23:0] the key range's top, R [23:16] G B [7:0]
 *        +0x038 CKEYMIN [31:24] va1, its alpha for A = 1; [23:0] the
 *                       range's bottom
 *        +0x03c CMASK   [23:0] the bits of each component compared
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
 * A graphics layer's colour key makes the pixels it matches transparent,
 * so the layers below show there: each of R, G and B, masked by CMASK, is
 * compared with CKEYMIN and CKEYMAX masked the same way, and the pixel
 * matches when all three are within. HiFB sets this from FBIOPUT_COLORKEY
 * (hifb's colour convert: the key's components widened to 8 bits as the
 * range's bottom, the bits the format lacks as its top, the format's bits
 * as the mask, mode 0), and an NVR UI keys out the video windows that
 * way. The model compares the colour the pixel format widens to 8 bits,
 * before global alpha.
 * Not modelled: scaling (layers are shown 1:1), the colour space
 * converters, gamma, write-back, compression and the CVBS encoder. Registers are not double-buffered: a write shows at once, and
 * regup / paraup bits clear at the next frame, as the hardware's do.
 *
 * The console shows one channel: the "channel" property, or by default
 * the lowest-numbered one whose interface is enabled.
 *
 * Hi3520DV200 ("layout" 1), at 0x205c0000: the generation before, with
 * the same parts and the same meaning of their fields, at other offsets
 * (product/hiosd/vo/hi3520d vou_reg.h, whose VOU_REGS_S has #if 0 holes:
 * the offsets come from compiling it):
 *   0xce04 / 0xce08 / 0xce0c  VOINTSTA / VOMSKINTSTA / VOINTMSK, one set;
 *          DHD0's threshold is bit 4, DSD0's bit 0, DSD1's bit 1
 *   video  VHD0 at 0x0000, the SD layers at 0x3000 + n * 0x1000 (the
 *          driver's VSD0 at 0x6000, VSD1 at 0x4000): CBMPARA 0x34, areas
 *          at 0x400 + a * 0x20 (same fields), enabled by bit a of 0xc04;
 *          no uv_order bit
 *   graphics  G0 0x9000, G2 0x9400, G3 0x9600, HC0 0x9a00 (0x200 apart):
 *          ADDR 0x08, STRIDE 0x0c in bytes, CBMPARA 0x10, CKEYMAX 0x14,
 *          CKEYMIN 0x18, CMASK 0x1c, IRESO 0x20, DFPOS 0x2c, DLPOS 0x30
 *   mixers  CBMBKG1 / 3 / 4 at 0x9e00 / 0x9e08 / 0x9e0c (8-bit Y [23:16],
 *          Cb [15:8], Cr [7:0]), CBMMIX1 / 3 / 4 at 0x9e14 / 0x9e1c /
 *          0x9e20 for DHD0 / DSD0 / DSD1; one set of layer codes: 1 VHD0,
 *          4 VSD0, 5 VSD1, 9 G0, 0xb G2, 0xc G3, 0xe HC0
 *   channels  DHD0 0xa000, DSD0 0xa800, DSD1 0xac00: iop is CTRL bit 7,
 *          there is no regup in CTRL
 * Its driver computes the background with the limited-range Rgb2Yuv(), so
 * that layout converts YCbCr as limited-range BT.601.
 *
 * Copyright (c) 2026 OpenIPC
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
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

#define VOU_NUM_V           5
#define VOU_NUM_G           5
#define VOU_NUM_CH          3
#define V_NUM_AREAS         16

/* area registers, from an area's base (both generations) */
#define V_AREA_RESO         0x00
#define V_AREA_LADDR        0x04
#define V_AREA_CADDR        0x08
#define V_AREA_STRIDE       0x0c
#define V_AREA_VFPOS        0x10
#define V_AREA_VLPOS        0x14
#define V_AREA_CTRL         0x18
#define V_AREA_EN           (1 << 5)
#define V_AREA_STEP         0x20
#define V_FMT_SP420         0x3
#define V_FMT_SP422         0x4

#define LAYER_UPD           0x004       /* regup [0], every layer */
#define G_PALPHA_EN         (1 << 12)
#define G_PREMULT           (1 << 13)
#define G_KEY_EN            (1 << 14)
#define G_KEY_OUT           (1 << 15)   /* key the colours outside the range */

/* HAL_DISP_PIXEL_FORMAT_E (vou_def.h), the same on both generations */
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

/* channel (sync generator) registers, from its base (both generations) */
#define DHD_CTRL            0x00
#define DHD_VSYNC           0x04
#define DHD_HSYNC1          0x08
#define DHD_VPLUS           0x10
#define DHD_STATE           0xf0
#define DHD_CTRL_INTF_EN    (1u << 31)

/* One generation's register map; layer indices 0..4 video, 5..9 graphics */
typedef struct VouLayout {
    uint32_t int_sta, int_msk_sta, int_msk;
    uint32_t int_sta1, int_msk_sta1, int_msk1;  /* 0: no second set */

    uint32_t v_base[VOU_NUM_V];
    uint32_t v_cbmpara, v_paraup;
    uint32_t v_origin;          /* the layer's video rect start, or 0 */
    uint32_t v_area;            /* area 0 */
    uint32_t v_area_en;         /* enable bitmask register, or 0: per area */
    uint32_t v_uv_order;        /* CTRL bit: Cb first; 0: always Cr first */

    uint32_t g_base[VOU_NUM_G];
    uint32_t g_addr, g_stride, g_stride_shift, g_ireso, g_cbmpara;
    uint32_t g_ckeymax, g_ckeymin, g_cmask, g_dfpos, g_dlpos, g_paraup;

    uint32_t ch_base[VOU_NUM_CH];
    uint32_t ch_iop;            /* CTRL bit: progressive */
    uint32_t ch_regup;          /* CTRL bit, or 0 */
    uint32_t ch_paraup;         /* register offset, or 0 */
    struct {
        uint32_t bkg, mix, int_bits, dflt_mix;
        int8_t code[16];        /* mixer code -> layer index */
    } ch[VOU_NUM_CH];
    unsigned bkg_bits;          /* 10: Y [29:20]; 8: Y [23:16] */
    bool limited;               /* YCbCr is limited range */

    uint32_t upd_regs[12];      /* other self-clearing update requests */
} VouLayout;

#define V(n)                (n)
#define G(n)                (VOU_NUM_V + (n))
#define NO                  -1

static const VouLayout vou_layouts[] = {
    [0] = {     /* Hi3536CV100 / Hi3536DV100 */
        .int_sta = 0x04, .int_msk_sta = 0x08, .int_msk = 0x0c,
        .int_sta1 = 0x24, .int_msk_sta1 = 0x28, .int_msk1 = 0x2c,
        .v_base = { 0x0800, 0x1800, 0x2800, 0x3800, 0x4800 },
        .v_cbmpara = 0x038, .v_paraup = 0x040, .v_origin = 0x108,
        .v_area = 0x200, .v_area_en = 0, .v_uv_order = 1 << 11,
        .g_base = { 0x6000, 0x6800, 0x7000, 0x7800, 0x8000 },
        .g_addr = 0x10, .g_stride = 0x1c, .g_stride_shift = 4,
        .g_ireso = 0x20, .g_cbmpara = 0x30, .g_ckeymax = 0x34,
        .g_ckeymin = 0x38, .g_cmask = 0x3c, .g_dfpos = 0x80,
        .g_dlpos = 0x84,
        .g_paraup = 0x44,
        .ch_base = { 0xc000, 0xc400, 0xc800 },
        .ch_iop = 1 << 4, .ch_regup = 1, .ch_paraup = 0xec,
        .ch = {
            /* DHD0: CBM_MIX1; 1 V0, 2 G0, 9 V1 (VP), 0xa G2 (HC0) */
            { 0xb400, 0xb408, 0x7, 0xa291,
              { NO, V(0), G(0), NO, NO, NO, NO, NO, NO, V(1), G(2),
                NO, NO, NO, NO, NO } },
            /* DHD1: CBM_MIX2; 3 V3, 4 G4, 9 V1, 0xa G2 */
            { 0xb420, 0xb428, 0x70, 0x493,
              { NO, NO, NO, V(3), G(4), NO, NO, NO, NO, V(1), G(2),
                NO, NO, NO, NO, NO } },
            /* DSD0: MIXDSD; 1 V4, 2 G1, 0xa G2 */
            { 0xb600, 0xb608, 0x10000, 0xa21,
              { NO, V(4), G(1), NO, NO, NO, NO, NO, NO, NO, G(2),
                NO, NO, NO, NO, NO } },
        },
        .bkg_bits = 10, .limited = false,
        .upd_regs = {
            0x5804, 0x5810,                     /* VP0_UPD, VP0_PARAUP */
            0x9004, 0x9018,                     /* GP0_UPD, GP0_PARAUP */
            0xa004, 0xa804, 0xac04,             /* WBC UPDs */
            0xd004, 0xd104, 0xd204, 0xd304,     /* INTF_UPD per interface */
        },
    },
    [1] = {     /* Hi3520DV200 */
        .int_sta = 0xce04, .int_msk_sta = 0xce08, .int_msk = 0xce0c,
        .v_base = { 0x0000, 0x3000, 0x4000, 0x5000, 0x6000 },
        .v_cbmpara = 0x034, .v_paraup = 0, .v_origin = 0,
        .v_area = 0x400, .v_area_en = 0xc04, .v_uv_order = 0,
        .g_base = { 0x9000, 0x9200, 0x9400, 0x9600, 0x9a00 },
        .g_addr = 0x08, .g_stride = 0x0c, .g_stride_shift = 0,
        .g_ireso = 0x20, .g_cbmpara = 0x10, .g_ckeymax = 0x14,
        .g_ckeymin = 0x18, .g_cmask = 0x1c, .g_dfpos = 0x2c,
        .g_dlpos = 0x30,
        .g_paraup = 0,
        .ch_base = { 0xa000, 0xa800, 0xac00 },
        .ch_iop = 1 << 7, .ch_regup = 0, .ch_paraup = 0,
#define HI3520D_CODES { NO, V(0), NO, NO, V(4), V(2), NO, NO, NO, G(0), \
                        NO, G(2), G(3), NO, G(4), NO }
        .ch = {
            { 0x9e00, 0x9e14, 0x10, 0xe941, HI3520D_CODES },  /* DHD0 */
            { 0x9e08, 0x9e1c, 0x1, 0xeb4, HI3520D_CODES },    /* DSD0 */
            { 0x9e0c, 0x9e20, 0x2, 0xec5, HI3520D_CODES },    /* DSD1 */
        },
        .bkg_bits = 8, .limited = true,
        .upd_regs = { 0x8204, 0xce40 },          /* WBCUPD, VOPARAUP */
    },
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

    uint32_t layout;
    const VouLayout *l;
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

/* the frame rate the vblank timer runs at, "refresh-hz" (1 .. 1000) */
#define VOU_MAX_REFRESH_HZ  1000

static int64_t vou_period_ns(HisiVouState *s)
{
    return NANOSECONDS_PER_SECOND / s->refresh_hz;
}

static void vou_update_irq(HisiVouState *s)
{
    const VouLayout *l = s->l;
    uint32_t raw = vr(s, l->int_sta);
    uint32_t msk = vr(s, l->int_msk) | (l->int_msk1 ? vr(s, l->int_msk1) : 0);

    qemu_set_irq(s->irq, !!(raw & msk));
}

/* A channel's active picture, from its sync generator */
static bool vou_ch_size(HisiVouState *s, int c, uint32_t *w, uint32_t *h)
{
    uint32_t b = s->l->ch_base[c];
    uint32_t ctrl = vr(s, b + DHD_CTRL);

    if (!(ctrl & DHD_CTRL_INTF_EN)) {
        return false;
    }
    *w = (vr(s, b + DHD_HSYNC1) & 0xffff) + 1;
    *h = (vr(s, b + DHD_VSYNC) & 0xfff) + 1;
    if (!(ctrl & s->l->ch_iop)) {           /* interlaced: both fields */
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

/*
 * BT.601: full range is the inverse of the Hi3536 driver's
 * Rgb2Yuv_full(), limited range that of the Hi3520D driver's Rgb2Yuv().
 */
static uint32_t yuv_to_rgb(bool limited, int y, int cb, int cr)
{
    int r, g, b;

    cb -= 128;
    cr -= 128;
    if (limited) {
        y = (y - 16) * 298;
        r = (y + 409 * cr + 128) >> 8;
        g = (y - 100 * cb - 208 * cr + 128) >> 8;
        b = (y + 516 * cb + 128) >> 8;
    } else {
        r = y + ((359 * cr) >> 8);
        g = y - ((88 * cb + 183 * cr) >> 8);
        b = y + ((454 * cb) >> 8);
    }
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

/* RGB888 within the colour key's range, in the bits of the mask */
static bool vou_keyed(uint32_t rgb, uint32_t kmin, uint32_t kmax,
                      uint32_t msk)
{
    int sh;

    for (sh = 0; sh <= 16; sh += 8) {
        unsigned m = (msk >> sh) & 0xff, c = (rgb >> sh) & m;

        if (c < ((kmin >> sh) & m) || c > ((kmax >> sh) & m)) {
            return false;
        }
    }
    return true;
}

static void vou_draw_gfx(HisiVouState *s, int n, uint32_t *dst,
                         uint32_t W, uint32_t H)
{
    const VouLayout *l = s->l;
    uint32_t b = l->g_base[n];
    uint32_t ctrl = vr(s, b), fmt = ctrl & 0xff;
    uint32_t cbm = vr(s, b + l->g_cbmpara);
    uint32_t galpha = cbm & 0xff;
    bool palpha = cbm & G_PALPHA_EN, premult = cbm & G_PREMULT;
    uint32_t kmax = vr(s, b + l->g_ckeymax), kmin = vr(s, b + l->g_ckeymin);
    uint32_t kmsk = vr(s, b + l->g_cmask) & 0xffffff;
    unsigned va0 = kmax >> 24, va1 = kmin >> 24;
    bool key = cbm & G_KEY_EN, key_out = cbm & G_KEY_OUT;
    hwaddr addr = vr(s, b + l->g_addr);
    uint32_t stride = (vr(s, b + l->g_stride) & 0xffff) << l->g_stride_shift;
    uint32_t ireso = vr(s, b + l->g_ireso);
    uint32_t iw = (ireso & 0xfff) + 1, ih = ((ireso >> 12) & 0xfff) + 1;
    uint32_t df = vr(s, b + l->g_dfpos), dl = vr(s, b + l->g_dlpos);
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
            if (key && vou_keyed(r << 16 | g << 8 | bl, kmin, kmax, kmsk) !=
                key_out) {
                continue;                   /* keyed out: transparent */
            }
            a = a * galpha / 255;
            if (premult && galpha != 255) {
                /* the colour carries the pixel's alpha already; the
                 * global one scales it as it scales that alpha */
                r = r * galpha / 255;
                g = g * galpha / 255;
                bl = bl * galpha / 255;
            }
            if (a || (premult && (r | g | bl))) {
                d[x] = blend(d[x], r << 16 | g << 8 | bl, a, premult);
            }
        }
    }
}

static bool vou_area_on(HisiVouState *s, uint32_t b, int a)
{
    const VouLayout *l = s->l;

    if (l->v_area_en) {
        return vr(s, b + l->v_area_en) & (1u << a);
    }
    return vr(s, b + l->v_area + a * V_AREA_STEP + V_AREA_CTRL) & V_AREA_EN;
}

static void vou_draw_video(HisiVouState *s, int n, uint32_t *dst,
                           uint32_t W, uint32_t H)
{
    const VouLayout *l = s->l;
    uint32_t b = l->v_base[n];
    uint32_t ctrl = vr(s, b), fmt = ctrl & 0xf;
    uint32_t galpha = vr(s, b + l->v_cbmpara) & 0xff;
    uint32_t vf = l->v_origin ? vr(s, b + l->v_origin) : 0;
    uint32_t ox = vf & 0xfff, oy = (vf >> 12) & 0xfff;
    bool vu = !(ctrl & l->v_uv_order);  /* Cr first, YVU (NV21) */
    int a;

    if (!(ctrl & CTRL_SURFACE_EN) || !galpha) {
        return;
    }
    if (fmt != V_FMT_SP420 && fmt != V_FMT_SP422) {
        vou_log_fmt(s, true, fmt);
        return;
    }
    for (a = 0; a < V_NUM_AREAS; a++) {
        uint32_t ab = b + l->v_area + a * V_AREA_STEP;
        uint32_t f = vr(s, ab + V_AREA_VFPOS), e = vr(s, ab + V_AREA_VLPOS);
        uint32_t x0 = ox + (f & 0xfff), y0 = oy + ((f >> 12) & 0xfff);
        uint32_t x1 = ox + (e & 0xfff), y1 = oy + ((e >> 12) & 0xfff);
        uint32_t st = vr(s, ab + V_AREA_STRIDE);
        uint32_t ls = st & 0xffff, cs = st >> 16;
        hwaddr la = vr(s, ab + V_AREA_LADDR), ca = vr(s, ab + V_AREA_CADDR);
        uint32_t w, h, x, y;
        g_autofree uint8_t *yl = NULL, *cl = NULL;

        if (!vou_area_on(s, b, a) || x1 < x0 || y1 < y0) {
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
                uint32_t rgb = yuv_to_rgb(l->limited, yl[x], cb, cr);

                d[x] = blend(d[x], rgb & 0xffffff, galpha, false);
            }
        }
    }
}

static void vou_compose(HisiVouState *s, int c, uint32_t *dst,
                        uint32_t W, uint32_t H)
{
    const VouLayout *l = s->l;
    uint32_t bkg = vr(s, l->ch[c].bkg), mix = vr(s, l->ch[c].mix);
    unsigned bb = l->bkg_bits, sh = bb - 8;
    uint32_t fill = yuv_to_rgb(l->limited, (bkg >> (2 * bb + sh)) & 0xff,
                               (bkg >> (bb + sh)) & 0xff, (bkg >> sh) & 0xff);
    int i;

    for (i = 0; i < W * H; i++) {
        dst[i] = fill;
    }
    if (!mix) {
        mix = l->ch[c].dflt_mix;
    }
    for (i = 0; i < 5; i++) {
        int layer = l->ch[c].code[(mix >> (4 * i)) & 0xf];

        if (layer < 0) {
            continue;
        }
        if (layer < VOU_NUM_V) {
            vou_draw_video(s, layer, dst, W, H);
        } else {
            vou_draw_gfx(s, layer - VOU_NUM_V, dst, W, H);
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
    const VouLayout *l = s->l;
    int c, n;

    s->frames++;
    s->frame_start = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    for (c = 0; c < VOU_NUM_CH; c++) {
        uint32_t b = l->ch_base[c];

        s->regs[(b + DHD_CTRL) / 4] &= ~l->ch_regup;
        if (l->ch_paraup) {
            s->regs[(b + l->ch_paraup) / 4] = 0;
        }
        if (vr(s, b + DHD_CTRL) & DHD_CTRL_INTF_EN) {
            s->regs[l->int_sta / 4] |= l->ch[c].int_bits;
        }
    }
    for (n = 0; n < VOU_NUM_V; n++) {
        s->regs[(l->v_base[n] + LAYER_UPD) / 4] &= ~UPD_REGUP;
        if (l->v_paraup) {
            s->regs[(l->v_base[n] + l->v_paraup) / 4] = 0;
        }
    }
    for (n = 0; n < VOU_NUM_G; n++) {
        s->regs[(l->g_base[n] + LAYER_UPD) / 4] &= ~UPD_REGUP;
        if (l->g_paraup) {
            s->regs[(l->g_base[n] + l->g_paraup) / 4] = 0;
        }
    }
    for (n = 0; n < ARRAY_SIZE(l->upd_regs) && l->upd_regs[n]; n++) {
        s->regs[l->upd_regs[n] / 4] = 0;
    }
    vou_update_irq(s);
    timer_mod(s->vblank, s->frame_start + vou_period_ns(s));
}

/* DHDn_STATE: where the scan is, from the time since the frame began */
static uint32_t vou_dhd_state(HisiVouState *s, int c)
{
    uint32_t b = s->l->ch_base[c];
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
    if (!(vr(s, b + DHD_CTRL) & s->l->ch_iop) && (s->frames & 1)) {
        st |= 4;                            /* bottom field */
    }
    return st;
}

static uint64_t vou_read(void *opaque, hwaddr addr, unsigned size)
{
    HisiVouState *s = HISI_VOU(opaque);
    const VouLayout *l = s->l;
    uint32_t raw = vr(s, l->int_sta);
    int c;

    addr &= ~3;
    if (addr == l->int_msk_sta) {
        return raw & vr(s, l->int_msk);
    }
    if (l->int_sta1 && addr == l->int_sta1) {
        return raw;
    }
    if (l->int_msk_sta1 && addr == l->int_msk_sta1) {
        return raw & vr(s, l->int_msk1);
    }
    for (c = 0; c < VOU_NUM_CH; c++) {
        if (addr == l->ch_base[c] + DHD_STATE) {
            return vou_dhd_state(s, c);
        }
    }
    return s->regs[addr / 4];
}

static void vou_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    HisiVouState *s = HISI_VOU(opaque);
    const VouLayout *l = s->l;

    addr &= ~3;
    if (addr == l->int_sta || addr == l->int_msk_sta ||
        (l->int_sta1 && (addr == l->int_sta1 || addr == l->int_msk_sta1))) {
        s->regs[l->int_sta / 4] &= ~val;    /* write 1 to clear */
        vou_update_irq(s);
        return;
    }
    s->regs[addr / 4] = val;
    if (addr == l->int_msk || (l->int_msk1 && addr == l->int_msk1)) {
        vou_update_irq(s);
    }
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

    if (s->layout >= ARRAY_SIZE(vou_layouts)) {
        error_setg(errp, "hisi-vou: layout %u: 0 (Hi3536CV100 / DV100) "
                   "or 1 (Hi3520DV200)", s->layout);
        return;
    }
    if (!s->refresh_hz || s->refresh_hz > VOU_MAX_REFRESH_HZ) {
        error_setg(errp, "hisi-vou: refresh-hz %u: 1 to %u",
                   s->refresh_hz, VOU_MAX_REFRESH_HZ);
        return;
    }
    s->l = &vou_layouts[s->layout];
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
    DEFINE_PROP_UINT32("layout", HisiVouState, layout, 0),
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
