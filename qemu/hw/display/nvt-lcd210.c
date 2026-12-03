/*
 * Novatek LCD210 display controller and TVE100 TV encoder: the second
 * display path of NA51103 (lcd2@0x2_F0820000 SPI 20, tve@0x2_F0840000 SPI
 * 51) and NA51068 (lcd200@0xFDB00000 SPI 12, tve100@0xFAD00000 SPI 33).
 *
 * LCD210 ("nvt,lcd200", the SDK's "lcd200") is a Faraday FTLCDC210.  It
 * sends BT.656 to the TV encoder (CVBS) or parallel RGB to the VGA DAC.
 * Programmed by kdrv_videoout/lcd210/flcd200-{common,drv}.ko and
 * kflow_videoout/lcd210/flcd200-pip.ko (NA51068: flcd200-pip.ko holds the
 * controller) and by opennovatek's open_flcd200-*; register names from
 * the NA51068 SDK's lcd210/dev.h.
 *
 *   0x000  FEATURE: bit 0 enable, 1 panel on (RGB out), 3 YUV, [9:8]
 *          blending, [11:10] sub pictures shown (0..2), 13 BT.656 out,
 *          14 the pattern generator (colour bars)
 *   0x004  PANEL_PARAM: [2:0] image 0's bits a pixel (0..3 1 / 2 / 4 / 8
 *          through the palette, 4 RGB565, 5 RGB888 in 32 bits), [6:5]
 *          endian (0: the lowest bits are the first pixel of a byte)
 *   0x008 / 0x00C / 0x010  interrupt mask / clear (write 1) / status;
 *          bit 2 frame done, the one the drivers enable
 *   0x018 + 0xC n  image n's frame base (images 0..2)
 *   0x100  [7:0] the line length / 16 - 1; 0x104 [11:0] lines - 1: the
 *          size image 0 has (the "desk")
 *   0x208  BT.656 [23:12] lines a frame (525 NTSC, 625 PAL)
 *   0x300  blending: [7:0] sub picture 1's weight, [15:8] sub picture 2's
 *   0x304 / 0x308  sub picture 1 position x << 16 | y, size w << 16 | h
 *          (11 bits each; bit 27 of 0x308 is the vendor's update strobe)
 *   0x30C / 0x310  the same for sub picture 2
 *   0x314  image n's priority in [2n+1:2n]: higher is drawn over lower
 *   0x318  image n's format in [4n+3:4n]: 0..3 1 / 2 / 4 / 8 bits a pixel
 *          through the palette, 4 RGB565, 5 RGB888 (32 bits), 6
 *          ARGB8888, 7 RGB555 ([25+2n:24+2n] 1: ARGB1555, 2: RGB444), 8
 *          YUV422 UYVY.  Image 0: YUV422 while FEATURE bit 3 is set, else
 *          [3:0] here, or PANEL_PARAM's bits a pixel while that is 0 --
 *          the vendor U-Boot's boot logo sets only PANEL_PARAM (0x84:
 *          RGB565), the kernel drivers write this register
 *   0x320  colour key: [23:0] RGB888, bit 24 on, for both sub pictures
 *          (the vendor's pip_set_ckey() writes it for either); 0x324 a
 *          second one, sub picture 2's (the vendor sets it on, black)
 *   0xA00  palette RAM, 256 RGB565 entries two a word (even in [15:0])
 *
 * A sub picture's lines are its width apart, image 0's the desk's.
 * Palette index 0 is transparent (the vendor's API keeps it for that), as
 * are ARGB pixels with alpha 0 and the key colours.  A blended sub picture
 * (FEATURE [9:8] >= its number) is mixed with what is below by its weight
 * in 0x300 (255 opaque, 0 invisible).  The vendor's flcd200-pip starts at
 * 0x00FF (sub picture 1 opaque, 2 invisible) and Sofia sets 0xFFFF.
 *
 * The frame interrupt comes at 30 (NTSC) or 25 (PAL) frames a second in
 * BT.656, 60 in RGB, while the controller is enabled.
 *
 * The picture is a console of its own (QOM id "lcd210": "screendump
 * file.ppm lcd210"; the first console stays LCD310's).  In BT.656 it is
 * what the TV encoder sends: 720x480 or 720x576 as TVE100's standard says,
 * black while either is off, the CVBS DAC is powered down, the encoder is
 * in reset or set to send black, or the LCD210's frame has the other
 * standard's line count.  In RGB it is what the VGA DAC shows from
 * LCD210 (DAC_TOP_CTRL source 0): the desk at its size.
 *
 * Not modelled: the scaler (0x1100), POP, the hardware cursor (0x1200),
 * gamma (0x600), colour management (0x400: brightness, hue, saturation,
 * contrast), YUV420, frame-base latching (the registers are read at each
 * screen update), underrun / bus-error interrupts, and the TVE100's CVBS
 * plug detection (its interrupt never fires).
 *
 * trace=on logs every register write (-d unimp).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include "system/address-spaces.h"
#include "ui/console.h"

/* ---- TVE100 ---- */

#define TYPE_NVT_TVE100 "nvt-tve100"
OBJECT_DECLARE_SIMPLE_TYPE(NvtTve100State, NVT_TVE100)

/*
 * TVE100 (the NA51068 SDK's tve100_reg.h):
 *   0x00  FORMAT_CTRL [1:0] standard: 0 NTSC, 2 PAL (1 / 3: their
 *         525 / 625-line variants)
 *   0x08  OUTPUT_CTRL bit 4 send black, bit 5 send blue
 *   0x10  SWRST bit 0: the encoder held in reset
 *   0x44  CVBS DAC: bit 0 analog, bit 1 digital power down
 *   0x58  VGA DAC bit 0 analog power down; 0x5C / 0x60 / 0x64 R / G / B
 *         DAC bit 0 power down
 *   0x68  DAC_TOP_CTRL [1:0] the VGA DAC's source: 0 LCD210, 1 / 2 LCD310
 *   0x6C  TEST_CTRL [1:0] test mode: 2 holds the CVBS DAC at 0x48's
 *         [9:0] (the plug detection's level): a flat grey picture
 * Everything else is storage.  Reset leaves every register 0: the DACs
 * powered, NTSC.  The boards load the drivers with plug detection off,
 * and neither NA51103's vendor module nor the Apps then power the CVBS
 * DAC on: on silicon it must come up powered.
 */
#define TVE_SIZE            0x1000
#define TVE_FORMAT          0x00
#define TVE_OUTPUT          0x08
#define TVE_SWRST           0x10
#define TVE_CVBS_DAC        0x44
#define TVE_DAC_VAL         0x48
#define TVE_VGA_DAC         0x58
#define TVE_VGA_R_DAC       0x5C
#define TVE_VGA_G_DAC       0x60
#define TVE_VGA_B_DAC       0x64
#define TVE_DAC_TOP         0x68
#define TVE_TEST            0x6C

#define TVE_OUT_BLACK       (1u << 4)
#define TVE_OUT_BLUE        (1u << 5)

struct NvtTve100State {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    uint32_t regs[TVE_SIZE / 4];
    bool trace;
};

static uint64_t nvt_tve100_read(void *opaque, hwaddr offset, unsigned size)
{
    NvtTve100State *s = opaque;

    return s->regs[offset / 4];
}

static void nvt_tve100_write(void *opaque, hwaddr offset, uint64_t value,
                             unsigned size)
{
    NvtTve100State *s = opaque;

    if (s->trace) {
        qemu_log_mask(LOG_UNIMP, "nvt-tve100: 0x%03x <- 0x%08x\n",
                      (unsigned)offset, (uint32_t)value);
    }
    s->regs[offset / 4] = value;
}

static const MemoryRegionOps nvt_tve100_ops = {
    .read = nvt_tve100_read,
    .write = nvt_tve100_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

/* the standard's active lines */
static uint32_t nvt_tve100_lines(NvtTve100State *s)
{
    return s->regs[TVE_FORMAT / 4] & 2 ? 576 : 480;
}

/* the lines a frame of the standard has, BT.656 blanking included */
static uint32_t nvt_tve100_total(NvtTve100State *s)
{
    return s->regs[TVE_FORMAT / 4] & 2 ? 625 : 525;
}

static bool nvt_tve100_cvbs_on(NvtTve100State *s)
{
    return !(s->regs[TVE_SWRST / 4] & 1) &&
           !(s->regs[TVE_CVBS_DAC / 4] & 3);
}

static bool nvt_tve100_vga_from_lcd210(NvtTve100State *s)
{
    return !(s->regs[TVE_DAC_TOP / 4] & 3) &&
           !((s->regs[TVE_VGA_DAC / 4] | s->regs[TVE_VGA_R_DAC / 4] |
              s->regs[TVE_VGA_G_DAC / 4] | s->regs[TVE_VGA_B_DAC / 4]) & 1);
}

static void nvt_tve100_reset(DeviceState *dev)
{
    NvtTve100State *s = NVT_TVE100(dev);

    memset(s->regs, 0, sizeof(s->regs));
    qemu_irq_lower(s->irq);
}

static void nvt_tve100_init(Object *obj)
{
    NvtTve100State *s = NVT_TVE100(obj);

    memory_region_init_io(&s->iomem, obj, &nvt_tve100_ops, s,
                          TYPE_NVT_TVE100, TVE_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static const Property nvt_tve100_properties[] = {
    DEFINE_PROP_BOOL("trace", NvtTve100State, trace, false),
};

static const VMStateDescription vmstate_nvt_tve100 = {
    .name = TYPE_NVT_TVE100,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, NvtTve100State, TVE_SIZE / 4),
        VMSTATE_END_OF_LIST()
    },
};

static void nvt_tve100_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, nvt_tve100_reset);
    device_class_set_props(dc, nvt_tve100_properties);
    dc->vmsd = &vmstate_nvt_tve100;
}

/* ---- LCD210 ---- */

#define TYPE_NVT_LCD210 "nvt-lcd210"
OBJECT_DECLARE_SIMPLE_TYPE(NvtLcd210State, NVT_LCD210)

#define LCD_SIZE            0x10000
#define LCD_FEATURE         0x000
#define LCD_PANEL_PARAM     0x004
#define LCD_INT_MASK        0x008
#define LCD_INT_CLEAR       0x00C
#define LCD_INT_STATUS      0x010
#define LCD_FB_BASE(n)      (0x018 + 0x0C * (n))
#define LCD_HTIMING         0x100
#define LCD_VTIMING0        0x104
#define LCD_CCIR_RES        0x208
#define LCD_PIP_BLEND       0x300
#define LCD_PIP_POS(n)      (0x304 + 8 * ((n) - 1))
#define LCD_PIP_DIM(n)      (0x308 + 8 * ((n) - 1))
#define LCD_PIP_PRI         0x314
#define LCD_IMG_FMT         0x318
#define LCD_COLOR_KEY       0x320
#define LCD_COLOR_KEY2      0x324
#define LCD_PALETTE         0xA00

#define FEAT_EN             (1u << 0)
#define FEAT_ON             (1u << 1)
#define FEAT_YUV            (1u << 3)
#define FEAT_BLEND_SHIFT    8
#define FEAT_PIP_SHIFT      10
#define FEAT_CCIR           (1u << 13)
#define FEAT_PATGEN         (1u << 14)

#define INT_VSTATUS         (1u << 2)

#define LCD_IMAGES          3
#define LCD_MAX_W           2048
#define LCD_MAX_H           2048
#define LCD_TV_W            720

struct NvtLcd210State {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QemuConsole *con;
    QEMUTimer *vsync;
    NvtTve100State *tve;
    uint32_t regs[LCD_SIZE / 4];
    uint32_t width, height;
    uint32_t *desk;
    uint32_t desk_w, desk_h;
    bool trace;
    bool warned_std;
};

static uint32_t *lreg(NvtLcd210State *s, hwaddr off)
{
    return &s->regs[off / 4];
}

static void nvt_lcd210_update_irq(NvtLcd210State *s)
{
    qemu_set_irq(s->irq, (*lreg(s, LCD_INT_STATUS) &
                          *lreg(s, LCD_INT_MASK) & 0xF) != 0);
}

static bool nvt_lcd210_tv(NvtLcd210State *s)
{
    return *lreg(s, LCD_FEATURE) & FEAT_CCIR;
}

/* frames a second: from the BT.656 line count, else 60 */
static int64_t nvt_lcd210_period(NvtLcd210State *s)
{
    uint32_t fps = 60;

    if (nvt_lcd210_tv(s)) {
        fps = ((*lreg(s, LCD_CCIR_RES) >> 12) & 0xFFF) >= 600 ? 25 : 30;
    }
    return NANOSECONDS_PER_SECOND / fps;
}

static void nvt_lcd210_vsync(void *opaque)
{
    NvtLcd210State *s = opaque;

    if (*lreg(s, LCD_FEATURE) & FEAT_EN) {
        *lreg(s, LCD_INT_STATUS) |= INT_VSTATUS;
        nvt_lcd210_update_irq(s);
    }
    timer_mod(s->vsync, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              nvt_lcd210_period(s));
}

static uint8_t clamp8(int v)
{
    return v < 0 ? 0 : v > 255 ? 255 : v;
}

static uint32_t yuv2rgb(int y, int u, int v)
{
    int c = y - 16;

    u -= 128;
    v -= 128;
    return 0xFF000000 |
           clamp8((298 * c + 409 * v + 128) >> 8) << 16 |
           clamp8((298 * c - 100 * u - 208 * v + 128) >> 8) << 8 |
           clamp8((298 * c + 516 * u + 128) >> 8);
}

static uint32_t expand5(uint32_t v)
{
    return v << 3 | v >> 2;
}

static uint32_t rgb565_to_argb(uint16_t p)
{
    uint32_t g = (p >> 5) & 0x3F;

    return 0xFF000000 | expand5(p >> 11) << 16 | (g << 2 | g >> 4) << 8 |
           expand5(p & 0x1F);
}

/* bytes a line of w pixels of format fmt takes; 0 for one not modelled */
static uint32_t nvt_lcd210_line_bytes(uint32_t fmt, uint32_t w)
{
    switch (fmt) {
    case 0 ... 3:
        return DIV_ROUND_UP(w << fmt, 8);
    case 4:
    case 7:
        return w * 2;
    case 8:                         /* UYVY: four bytes a pixel pair */
        return DIV_ROUND_UP(w, 2) * 4;
    case 5:
    case 6:
        return w * 4;
    default:
        return 0;
    }
}

/*
 * Line sy of image n (w pixels, fmt) as ARGB, alpha 0 transparent.
 * ext: the RGB555 variant ([25+2n:24+2n]).
 */
static void nvt_lcd210_fetch(NvtLcd210State *s, int n, uint32_t fmt,
                             uint32_t ext, uint32_t w, uint32_t sy,
                             uint8_t *tmp, uint32_t *out)
{
    uint32_t bytes = nvt_lcd210_line_bytes(fmt, w), x;
    hwaddr a = *lreg(s, LCD_FB_BASE(n)) + (hwaddr)sy * bytes;

    address_space_read(&address_space_memory, a, MEMTXATTRS_UNSPECIFIED,
                       tmp, bytes);
    for (x = 0; x < w; x++) {
        switch (fmt) {
        case 0 ... 3: {             /* palette indexes, the low bits first */
            uint32_t bits = 1u << fmt, per = 8 / bits;
            uint32_t i = (tmp[x / per] >> (x % per * bits)) &
                         ((1u << bits) - 1);
            uint32_t word = *lreg(s, LCD_PALETTE + (i >> 1) * 4);

            out[x] = i ? rgb565_to_argb(i & 1 ? word >> 16 : word & 0xFFFF)
                       : 0;
            break;
        }
        case 4:
            out[x] = rgb565_to_argb(lduw_le_p(tmp + x * 2));
            break;
        case 5:
            out[x] = 0xFF000000 | ldl_le_p(tmp + x * 4);
            break;
        case 6: {
            uint32_t p = ldl_le_p(tmp + x * 4);

            out[x] = p >> 24 ? 0xFF000000 | p : 0;
            break;
        }
        case 7: {
            uint16_t p = lduw_le_p(tmp + x * 2);

            if (ext == 2) {         /* RGB444 */
                out[x] = 0xFF000000 | ((p >> 8) & 0xF) * 0x110000 |
                         ((p >> 4) & 0xF) * 0x1100 | (p & 0xF) * 0x11;
            } else if (ext == 1 && !(p & 0x8000)) {
                out[x] = 0;         /* ARGB1555, alpha clear */
            } else {
                out[x] = 0xFF000000 | expand5((p >> 10) & 0x1F) << 16 |
                         expand5((p >> 5) & 0x1F) << 8 | expand5(p & 0x1F);
            }
            break;
        }
        case 8: {                   /* UYVY: Cb Y0 Cr Y1 */
            uint8_t *p = tmp + (x & ~1) * 2;

            out[x] = yuv2rgb(p[1 + (x & 1) * 2], p[0], p[2]);
            break;
        }
        }
    }
}

/* image n onto the desk, at its place, over what the lower ones drew */
static void nvt_lcd210_draw_image(NvtLcd210State *s, int n, uint32_t *desk,
                                  uint32_t dw, uint32_t dh)
{
    uint32_t feat = *lreg(s, LCD_FEATURE);
    uint32_t fmts = *lreg(s, LCD_IMG_FMT);
    uint32_t fmt = (fmts >> (4 * n)) & 0xF;
    uint32_t ext = (fmts >> (24 + 2 * n)) & 3;
    uint32_t px = 0, py = 0, w = dw, h = dh, x, y;
    uint32_t key = *lreg(s, LCD_COLOR_KEY);
    uint32_t key2 = n == 2 ? *lreg(s, LCD_COLOR_KEY2) : 0;
    bool blended = n && ((feat >> FEAT_BLEND_SHIFT) & 3) >= n;
    /* sub picture n's weight, PIP_BLEND [8n-1:8n-8]; image 0 has none */
    uint32_t a = blended ? (*lreg(s, LCD_PIP_BLEND) >> (8 * (n - 1))) & 0xFF
                         : 255;
    g_autofree uint8_t *tmp = NULL;
    g_autofree uint32_t *line = NULL;

    if (!*lreg(s, LCD_FB_BASE(n))) {
        return;
    }
    if (!n && (feat & FEAT_YUV)) {
        fmt = 8;
    } else if (!n && !fmt) {
        static const uint8_t bpp_fmt[8] = { 0, 1, 2, 3, 4, 5, 15, 15 };

        fmt = bpp_fmt[*lreg(s, LCD_PANEL_PARAM) & 7];
    }
    if (!nvt_lcd210_line_bytes(fmt, 1)) {
        qemu_log_mask(LOG_UNIMP, "nvt-lcd210: image %d format %u\n", n, fmt);
        return;
    }
    if (n) {
        uint32_t pos = *lreg(s, LCD_PIP_POS(n));
        uint32_t dim = *lreg(s, LCD_PIP_DIM(n));

        px = (pos >> 16) & 0x7FF;
        py = pos & 0x7FF;
        w = (dim >> 16) & 0x7FF;
        h = dim & 0x7FF;
    }
    if (!w || !h) {
        return;
    }
    tmp = g_malloc(w * 4 + 4);
    line = g_malloc(w * 4);
    for (y = 0; y < h && py + y < dh; y++) {
        uint32_t *d = desk + (size_t)(py + y) * dw;

        nvt_lcd210_fetch(s, n, fmt, ext, w, y, tmp, line);
        for (x = 0; x < w && px + x < dw; x++) {
            uint32_t p = line[x], q = d[px + x];
            int c;

            if (!p) {
                continue;
            }
            if (n && (((key & (1u << 24)) && !((p ^ key) & 0xFFFFFF)) ||
                      ((key2 & (1u << 24)) && !((p ^ key2) & 0xFFFFFF)))) {
                continue;           /* the colour keys */
            }
            if (blended) {
                uint32_t r = 0xFF000000;

                for (c = 0; c < 24; c += 8) {
                    r |= ((((p >> c) & 0xFF) * a +
                           ((q >> c) & 0xFF) * (255 - a) + 127) / 255) << c;
                }
                p = r;
            }
            d[px + x] = p;
        }
    }
}

static void nvt_lcd210_fill(uint32_t *dst, uint32_t w, uint32_t h,
                            uint32_t stride, uint32_t rgb)
{
    uint32_t x, y;

    for (y = 0; y < h; y++) {
        uint32_t *d = (uint32_t *)((uint8_t *)dst + y * stride);

        for (x = 0; x < w; x++) {
            d[x] = 0xFF000000 | rgb;
        }
    }
}

/* the pattern generator's eight colour bars, full intensity */
static const uint32_t nvt_lcd210_bars[8] = {
    0xFFFFFF, 0xFFFF00, 0x00FFFF, 0x00FF00,
    0xFF00FF, 0xFF0000, 0x0000FF, 0x000000,
};

/* what the screen shows */
static void nvt_lcd210_scanout(NvtLcd210State *s, uint32_t *dst,
                               uint32_t w, uint32_t h, uint32_t stride)
{
    uint32_t feat = *lreg(s, LCD_FEATURE);
    uint32_t dw = ((*lreg(s, LCD_HTIMING) & 0xFF) + 1) * 16;
    uint32_t dh = (*lreg(s, LCD_VTIMING0) & 0xFFF) + 1;
    uint32_t pip = (feat >> FEAT_PIP_SHIFT) & 3, pri = *lreg(s, LCD_PIP_PRI);
    uint32_t cw, ch, x, y;
    int order[LCD_IMAGES], n, i, lvl;

    nvt_lcd210_fill(dst, w, h, stride, 0);
    if (!(feat & FEAT_EN)) {
        return;
    }
    if (nvt_lcd210_tv(s)) {
        uint32_t lines = (*lreg(s, LCD_CCIR_RES) >> 12) & 0xFFF;

        if (!s->tve || !nvt_tve100_cvbs_on(s->tve)) {
            return;
        }
        if (lines && lines != nvt_tve100_total(s->tve)) {
            if (!s->warned_std) {
                qemu_log_mask(LOG_GUEST_ERROR, "nvt-lcd210: %u-line BT.656 "
                              "frames, the TV encoder is set for %u: no "
                              "picture\n", lines, nvt_tve100_total(s->tve));
                s->warned_std = true;
            }
            return;
        }
        s->warned_std = false;
        if (s->tve->regs[TVE_OUTPUT / 4] & TVE_OUT_BLUE) {
            nvt_lcd210_fill(dst, w, h, stride, 0x0000FF);
            return;
        }
        if (s->tve->regs[TVE_OUTPUT / 4] & TVE_OUT_BLACK) {
            return;
        }
        if ((s->tve->regs[TVE_TEST / 4] & 3) == 2) {
            uint32_t v = (s->tve->regs[TVE_DAC_VAL / 4] & 0x3FF) >> 2;

            nvt_lcd210_fill(dst, w, h, stride, v * 0x010101);
            return;
        }
    } else if (!(feat & FEAT_ON) ||
               (s->tve && !nvt_tve100_vga_from_lcd210(s->tve))) {
        return;
    }
    cw = MIN(w, dw);
    ch = MIN(h, dh);
    if (feat & FEAT_PATGEN) {
        for (y = 0; y < ch; y++) {
            uint32_t *d = (uint32_t *)((uint8_t *)dst + y * stride);

            for (x = 0; x < cw; x++) {
                d[x] = 0xFF000000 | nvt_lcd210_bars[x * 8 / cw];
            }
        }
        return;
    }
    if (dw != s->desk_w || dh != s->desk_h) {
        g_free(s->desk);
        s->desk = g_new(uint32_t, (size_t)dw * dh);
        s->desk_w = dw;
        s->desk_h = dh;
    }
    memset(s->desk, 0, (size_t)dw * dh * 4);
    /* the images shown, lowest priority first (equal: by number) */
    for (n = 0, lvl = 0; lvl < 4; lvl++) {
        for (i = 0; i <= MIN(pip, 2u); i++) {
            if (((pri >> (2 * i)) & 3) == lvl) {
                order[n++] = i;
            }
        }
    }
    for (i = 0; i < n; i++) {
        nvt_lcd210_draw_image(s, order[i], s->desk, dw, dh);
    }
    for (y = 0; y < ch; y++) {
        uint32_t *d = (uint32_t *)((uint8_t *)dst + y * stride);

        for (x = 0; x < cw; x++) {
            d[x] = 0xFF000000 | s->desk[(size_t)y * dw + x];
        }
    }
}

static void nvt_lcd210_gfx_update(void *opaque)
{
    NvtLcd210State *s = opaque;
    DisplaySurface *surface;
    uint32_t w = s->width, h = s->height;

    if (nvt_lcd210_tv(s) || !(*lreg(s, LCD_FEATURE) & FEAT_EN)) {
        /* the TV's picture; off: the TV encoder's standard too */
        w = LCD_TV_W;
        h = s->tve ? nvt_tve100_lines(s->tve) : 576;
    } else {
        w = ((*lreg(s, LCD_HTIMING) & 0xFF) + 1) * 16;
        h = (*lreg(s, LCD_VTIMING0) & 0xFFF) + 1;
        if (w > LCD_MAX_W || h > LCD_MAX_H) {
            w = LCD_TV_W;
            h = 576;
        }
    }
    if (w != s->width || h != s->height) {
        s->width = w;
        s->height = h;
        qemu_console_resize(s->con, w, h);
    }
    surface = qemu_console_surface(s->con);
    nvt_lcd210_scanout(s, (uint32_t *)surface_data(surface), w, h,
                       surface_stride(surface));
    dpy_gfx_update_full(s->con);
}

static const GraphicHwOps nvt_lcd210_gfx_ops = {
    .gfx_update = nvt_lcd210_gfx_update,
};

static uint64_t nvt_lcd210_read(void *opaque, hwaddr offset, unsigned size)
{
    NvtLcd210State *s = opaque;

    if (offset == LCD_INT_CLEAR) {
        return 0;
    }
    return *lreg(s, offset);
}

static void nvt_lcd210_write(void *opaque, hwaddr offset, uint64_t value,
                             unsigned size)
{
    NvtLcd210State *s = opaque;
    uint32_t val = value;

    if (s->trace) {
        qemu_log_mask(LOG_UNIMP, "nvt-lcd210: 0x%04x <- 0x%08x\n",
                      (unsigned)offset, val);
    }
    switch (offset) {
    case LCD_INT_STATUS:
        return;                             /* read-only */
    case LCD_INT_CLEAR:
        *lreg(s, LCD_INT_STATUS) &= ~val;
        nvt_lcd210_update_irq(s);
        return;
    }
    *lreg(s, offset) = val;
    if (offset == LCD_INT_MASK) {
        nvt_lcd210_update_irq(s);
    }
}

static const MemoryRegionOps nvt_lcd210_ops = {
    .read = nvt_lcd210_read,
    .write = nvt_lcd210_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void nvt_lcd210_reset(DeviceState *dev)
{
    NvtLcd210State *s = NVT_LCD210(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->warned_std = false;
    qemu_irq_lower(s->irq);
}

static void nvt_lcd210_realize(DeviceState *dev, Error **errp)
{
    NvtLcd210State *s = NVT_LCD210(dev);

    s->width = LCD_TV_W;
    s->height = 480;
    s->con = graphic_console_init(dev, 0, &nvt_lcd210_gfx_ops, s);
    qemu_console_resize(s->con, s->width, s->height);
    s->vsync = timer_new_ns(QEMU_CLOCK_VIRTUAL, nvt_lcd210_vsync, s);
    timer_mod(s->vsync, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              nvt_lcd210_period(s));
}

static void nvt_lcd210_finalize(Object *obj)
{
    NvtLcd210State *s = NVT_LCD210(obj);

    g_free(s->desk);
}

static void nvt_lcd210_init(Object *obj)
{
    NvtLcd210State *s = NVT_LCD210(obj);

    memory_region_init_io(&s->iomem, obj, &nvt_lcd210_ops, s,
                          TYPE_NVT_LCD210, LCD_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static const Property nvt_lcd210_properties[] = {
    DEFINE_PROP_BOOL("trace", NvtLcd210State, trace, false),
    DEFINE_PROP_LINK("tve", NvtLcd210State, tve, TYPE_NVT_TVE100,
                     NvtTve100State *),
};

static const VMStateDescription vmstate_nvt_lcd210 = {
    .name = TYPE_NVT_LCD210,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, NvtLcd210State, LCD_SIZE / 4),
        VMSTATE_TIMER_PTR(vsync, NvtLcd210State),
        VMSTATE_END_OF_LIST()
    },
};

static void nvt_lcd210_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = nvt_lcd210_realize;
    device_class_set_legacy_reset(dc, nvt_lcd210_reset);
    device_class_set_props(dc, nvt_lcd210_properties);
    dc->vmsd = &vmstate_nvt_lcd210;
}

static const TypeInfo nvt_lcd210_types[] = {
    {
        .name           = TYPE_NVT_TVE100,
        .parent         = TYPE_SYS_BUS_DEVICE,
        .instance_size  = sizeof(NvtTve100State),
        .instance_init  = nvt_tve100_init,
        .class_init     = nvt_tve100_class_init,
    }, {
        .name           = TYPE_NVT_LCD210,
        .parent         = TYPE_SYS_BUS_DEVICE,
        .instance_size  = sizeof(NvtLcd210State),
        .instance_init  = nvt_lcd210_init,
        .instance_finalize = nvt_lcd210_finalize,
        .class_init     = nvt_lcd210_class_init,
    },
};

DEFINE_TYPES(nvt_lcd210_types)
