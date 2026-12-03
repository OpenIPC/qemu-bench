/*
 * Novatek NA51103 LCD300 display controller (0x2_F0800000, SPI 18): the
 * HDMI / VGA output path the NVR GUI draws through.
 *
 * Driven by the HDAL's kdrv_videoout/lcd310/flcd300-{common,drv}.ko and
 * kflow_videoout/lcd310/flcd300-pip.ko (not stripped), and by the vendor
 * U-Boot's boot logo.  Registers so far:
 *
 *   0x000  CTRL      bit 31 register update request: software sets it
 *                    after changing the configuration and the controller
 *                    clears it at the next frame, once it has taken the
 *                    new values.  The driver's tasklet will not program
 *                    anything while it reads high
 *                    (dev_check_regupdate_high()), so it must drop.
 *   0x004  output size: [27:16] height, [11:0] width (0x02D00500 = 720p)
 *   0x010  the input channels, 0x28 apart (see below)
 *   0x1A4  interrupt status; bit 5 frame end (bits 0x2F are the ones the
 *          driver's handler takes as "frame done")
 *   0x1A8  interrupt enable (the kernel sets bit 5)
 *   0x1AC  write 1 to clear status
 *   0x840  [27:16] vertical total, [12:0] horizontal total
 *
 * The frame-end interrupt is not optional: flcd300-pip only writes a
 * plane's new framebuffer address from its handler, so without it the
 * GUI never reaches the registers.  Frames run at 60 Hz.
 *
 * Scanout scales, places and stacks the channels (see below).  trace=on logs
 * every register write (-d unimp), for working out the rest of the plane
 * layout from a running firmware.
 *
 * NA51068 (NT98321 / NT98323, 0xFDA00000, SPI 10) has the same block as
 * "LCD310"; vtc=on models what its U-Boot boot logo (the SDK's
 * common/cmd_bootlogo.c) relies on.  The picture is what the video timing
 * controller sends: blank (black) while 0x800 bit 0 (the timing
 * generator's enable) is clear, at the active size of 0x808 [15:0] by
 * 0x810 [15:0] (CTRL2 / CTRL4: sync width << 16 | active).  0x004 is
 * then only the background plane's size.  Format 2 is RGB888 in 32 bits
 * (dev_get_color_format()), opaque, the top byte ignored.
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

#define TYPE_NVT_LCD300 "nvt-lcd300"
OBJECT_DECLARE_SIMPLE_TYPE(NvtLcd300State, NVT_LCD300)

#define LCD_SIZE            0x10000
#define LCD_CTRL            0x000
#define LCD_OUT_SIZE        0x004
#define LCD_INT_STS         0x1A4
#define LCD_INT_EN          0x1A8
#define LCD_INT_CLR         0x1AC
#define LCD_VTC_CTRL        0x800
#define LCD_VTC_HTIMING     0x808
#define LCD_VTC_VTIMING     0x810

#define VTC_EN              (1u << 0)

#define CTRL_UPDATE         (1u << 31)
#define INT_FRAME_END       (1u << 5)

#define LCD_REFRESH_NS      (NANOSECONDS_PER_SECOND / 60)
#define LCD_DEFAULT_W       1280
#define LCD_DEFAULT_H       720
#define LCD_MAX_W           3840
#define LCD_MAX_H           2160

struct NvtLcd300State {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QemuConsole *con;
    QEMUTimer *vsync;
    uint32_t regs[LCD_SIZE / 4];
    uint32_t width, height;
    uint32_t *desk;                     /* the desktop, kept between frames */
    uint32_t desk_w, desk_h;
    bool trace;
    bool vtc;
};

static uint32_t *reg(NvtLcd300State *s, hwaddr off)
{
    return &s->regs[off / 4];
}

static void nvt_lcd300_update_irq(NvtLcd300State *s)
{
    qemu_set_irq(s->irq, (*reg(s, LCD_INT_STS) & *reg(s, LCD_INT_EN)) != 0);
}

static void nvt_lcd300_vsync(void *opaque)
{
    NvtLcd300State *s = opaque;

    *reg(s, LCD_CTRL) &= ~CTRL_UPDATE;
    *reg(s, LCD_INT_STS) |= INT_FRAME_END;
    nvt_lcd300_update_irq(s);
    timer_mod(s->vsync, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              LCD_REFRESH_NS);
}

/*
 * The three input channels, 0x28 apart from 0x010 (dev_channel_cfg()):
 * +0x00 / +0x04 the buffer (luma / chroma for YUV), +0x08 the part shown
 * ([27:16] height, [11:0] width), +0x0C / +0x10 its byte offset in the
 * luma / chroma buffer, +0x14 / +0x18 the bytes skipped at each line end,
 * +0x1C the size after the channel's input scaler, +0x24 control: bit 31
 * enable, [3:0] the format.  0x1E4 + 4n: the channel's position on the
 * desktop, [27:16] y, [11:0] x.  0x190: the mixer, layer l (bottom first)
 * shows channel [2l+1:2l].  As the NVR firmware sets them: channel 0 is
 * video, YUV 4:2:0 with chroma in its own plane (format 9); channel 1 the
 * GUI framebuffer, ARGB1555 (format 1); channel 2 the mouse cursor
 * (format 5: 2 bits a pixel through the palette; Sofia on NA51068 uses
 * format 6, 4 bits).  The formats, as both chips' vendor flcd300 maps the
 * HDAL's: 0 RGB565, 1 ARGB1555, 2 RGB888, 3 ARGB8888, 4..7 1/2/4/8 bits
 * a pixel through the palette (the lowest bits of a byte first), 8
 * YUV422 packed, 9 YUV420 with chroma in its own plane.  The palette RAM:
 * 256 RGB565 entries, two a word from 0xF000 (even in [15:0]); reset
 * leaves entries 0..7 white, yellow, cyan, green, magenta, red, blue,
 * black.  Colour key, 0x150 + 8n: [23:16] G, [7:0] B, and at +4 bit 31
 * on, [7:0] R; a channel's pixels of that colour (to RGB565 precision)
 * are transparent.
 *
 * The channels are scaled (nearest pixel) to their size on the desktop
 * (0x004), placed and stacked in mixer order; the desktop is then scaled
 * to the screen (the output scaler) when the timing generator's active
 * size differs.  Blending is on/off: ARGB pixels with alpha clear are
 * transparent, the rest opaque.
 */
#define LCD_CH_BASE(n)      (0x010 + 0x28 * (n))
#define LCD_CH_ADDR0        0x00
#define LCD_CH_ADDR1        0x04
#define LCD_CH_SIZE         0x08
#define LCD_CH_Y_XY         0x0C
#define LCD_CH_CBR_XY       0x10
#define LCD_CH_Y_OFS        0x14
#define LCD_CH_CBR_OFS      0x18
#define LCD_CH_SC_SIZE      0x1C
#define LCD_CH_CTRL         0x24
#define LCD_CH_XY(n)        (0x1E4 + 4 * (n))
#define LCD_MIXER           0x190
#define LCD_CHANNELS        3
#define LCD_DESK_MAX        4096

#define CH_EN               (1u << 31)
#define FMT_RGB565          0
#define FMT_ARGB1555        1
#define FMT_RGB888          2
#define FMT_ARGB8888        3
#define FMT_PAL1            4
#define FMT_PAL8            7
#define FMT_YUV422          8
#define FMT_YUV420SP        9
#define LCD_CKEY(n)         (0x150 + 8 * (n))
#define LCD_PALETTE         0xF000

static const uint16_t nvt_lcd300_pal_reset[8] = {
    0xFFFF, 0xFFE0, 0x07FF, 0x07E0, 0xF81F, 0xF800, 0x001F, 0x0000,
};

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

/*
 * One source line of a channel as 32-bit ARGB (alpha 0: transparent), w
 * pixels, line sy of the part shown.
 */
static void nvt_lcd300_fetch(NvtLcd300State *s, int n, uint32_t fmt,
                             uint32_t w, uint32_t sy, uint8_t *tmp,
                             uint8_t *ctmp, uint32_t *out)
{
    hwaddr base = LCD_CH_BASE(n);
    hwaddr a0 = *reg(s, base + LCD_CH_ADDR0) + *reg(s, base + LCD_CH_Y_XY);
    uint32_t x;

    switch (fmt) {
    case FMT_YUV420SP: {
        uint32_t ystride = w + *reg(s, base + LCD_CH_Y_OFS);
        /* a CbCr pair per two pixels, the last one whole for an odd w */
        uint32_t cstride = ROUND_UP(w, 2) + *reg(s, base + LCD_CH_CBR_OFS);
        hwaddr a1 = *reg(s, base + LCD_CH_ADDR1) +
                    *reg(s, base + LCD_CH_CBR_XY);

        address_space_read(&address_space_memory, a0 + (hwaddr)sy * ystride,
                           MEMTXATTRS_UNSPECIFIED, tmp, w);
        address_space_read(&address_space_memory,
                           a1 + (hwaddr)(sy / 2) * cstride,
                           MEMTXATTRS_UNSPECIFIED, ctmp, ROUND_UP(w, 2));
        for (x = 0; x < w; x++) {
            out[x] = yuv2rgb(tmp[x], ctmp[x & ~1], ctmp[x | 1]);
        }
        break;
    }
    case FMT_YUV422: {                      /* packed, Y0 U Y1 V */
        uint32_t stride = w * 2 + *reg(s, base + LCD_CH_Y_OFS);

        address_space_read(&address_space_memory, a0 + (hwaddr)sy * stride,
                           MEMTXATTRS_UNSPECIFIED, tmp, w * 2 + 2);
        for (x = 0; x < w; x++) {
            uint8_t *p = tmp + (x & ~1) * 2;

            out[x] = yuv2rgb(p[(x & 1) * 2], p[1], p[3]);
        }
        break;
    }
    case FMT_RGB888:
    case FMT_ARGB8888: {
        uint32_t stride = w * 4 + *reg(s, base + LCD_CH_Y_OFS);

        address_space_read(&address_space_memory, a0 + (hwaddr)sy * stride,
                           MEMTXATTRS_UNSPECIFIED, tmp, w * 4);
        for (x = 0; x < w; x++) {
            uint32_t p = ldl_le_p(tmp + x * 4);

            out[x] = fmt == FMT_RGB888 ? 0xFF000000 | p :
                     (p >> 24) ? 0xFF000000 | p : 0;
        }
        break;
    }
    case FMT_PAL1 ... FMT_PAL8: {             /* palette indexes, LSBs first */
        uint32_t bits = 1u << (fmt - FMT_PAL1), per = 8 / bits;
        uint32_t stride = DIV_ROUND_UP(w * bits, 8) +
                          *reg(s, base + LCD_CH_Y_OFS);

        address_space_read(&address_space_memory, a0 + (hwaddr)sy * stride,
                           MEMTXATTRS_UNSPECIFIED, tmp,
                           DIV_ROUND_UP(w * bits, 8));
        for (x = 0; x < w; x++) {
            uint32_t i = (tmp[x / per] >> (x % per * bits)) & ((1u << bits) - 1);
            uint32_t word = *reg(s, LCD_PALETTE + (i >> 1) * 4);

            out[x] = rgb565_to_argb(i & 1 ? word >> 16 : word & 0xFFFF);
        }
        break;
    }
    case FMT_ARGB1555:
    case FMT_RGB565: {
        uint32_t stride = w * 2 + *reg(s, base + LCD_CH_Y_OFS);

        address_space_read(&address_space_memory, a0 + (hwaddr)sy * stride,
                           MEMTXATTRS_UNSPECIFIED, tmp, w * 2);
        for (x = 0; x < w; x++) {
            uint16_t p = lduw_le_p(tmp + x * 2);

            if (fmt == FMT_RGB565) {
                out[x] = rgb565_to_argb(p);
            } else {
                out[x] = !(p & 0x8000) ? 0 :
                         0xFF000000 | expand5((p >> 10) & 0x1F) << 16 |
                         expand5((p >> 5) & 0x1F) << 8 | expand5(p & 0x1F);
            }
        }
        break;
    }
    default:
        memset(out, 0, w * 4);
        break;
    }
    /* the colour key: those pixels transparent */
    if (*reg(s, LCD_CKEY(n) + 4) & (1u << 31)) {
        uint32_t key = (*reg(s, LCD_CKEY(n) + 4) & 0xFF) << 16 |
                       (*reg(s, LCD_CKEY(n)) & 0xFF0000) >> 8 |
                       (*reg(s, LCD_CKEY(n)) & 0xFF);

        for (x = 0; x < w; x++) {
            if (out[x] && ((out[x] ^ key) & 0xF8FCF8) == 0) {
                out[x] = 0;
            }
        }
    }
}

/* One channel onto the desktop: scaled to its size there, at its place. */
static void nvt_lcd300_draw_channel(NvtLcd300State *s, int n, uint32_t *desk,
                                    uint32_t dw, uint32_t dh)
{
    hwaddr base = LCD_CH_BASE(n);
    uint32_t ctrl = *reg(s, base + LCD_CH_CTRL);
    uint32_t sz = *reg(s, base + LCD_CH_SIZE);
    uint32_t sc = *reg(s, base + LCD_CH_SC_SIZE);
    uint32_t xy = *reg(s, LCD_CH_XY(n));
    uint32_t w = sz & 0xFFF, h = (sz >> 16) & 0xFFF;
    uint32_t ow = sc & 0xFFF, oh = (sc >> 16) & 0xFFF;
    uint32_t px = xy & 0xFFF, py = (xy >> 16) & 0xFFF;
    uint32_t fmt = ctrl & 0xF, x, y, last = UINT32_MAX;
    g_autofree uint8_t *tmp = NULL, *ctmp = NULL;
    g_autofree uint32_t *line = NULL;

    if (!(ctrl & CH_EN) || !*reg(s, base + LCD_CH_ADDR0) || !w || !h) {
        return;
    }
    if (!ow || !oh) {
        ow = w;
        oh = h;
    }
    if (fmt > FMT_YUV420SP) {
        qemu_log_mask(LOG_UNIMP, "nvt-lcd300: channel %d format %u\n",
                      n, fmt);
        return;
    }
    tmp = g_malloc(w * 4 + 4);
    ctmp = g_malloc(w + 2);
    line = g_malloc(w * 4);
    for (y = 0; y < oh && py + y < dh; y++) {
        uint32_t sy = (uint64_t)y * h / oh;
        uint32_t *d = desk + (py + y) * dw;

        if (sy != last) {
            nvt_lcd300_fetch(s, n, fmt, w, sy, tmp, ctmp, line);
            last = sy;
        }
        for (x = 0; x < ow && px + x < dw; x++) {
            uint32_t p = line[(uint64_t)x * w / ow];

            if (p) {
                d[px + x] = p;
            }
        }
    }
}

static void nvt_lcd300_scanout(NvtLcd300State *s, uint32_t *dst,
                               uint32_t w, uint32_t h, uint32_t stride)
{
    uint32_t bg = *reg(s, LCD_OUT_SIZE), mix = *reg(s, LCD_MIXER);
    uint32_t dw = bg & 0xFFF, dh = (bg >> 16) & 0xFFF, x, y;
    uint32_t *desk;
    int l;

    for (y = 0; y < h; y++) {
        memset((uint8_t *)dst + y * stride, 0, w * 4);
    }
    if (s->vtc && !(*reg(s, LCD_VTC_CTRL) & VTC_EN)) {
        return;                             /* no timing: no picture */
    }
    if (!dw || !dh || dw > LCD_DESK_MAX || dh > LCD_DESK_MAX) {
        dw = w;
        dh = h;
    }
    if (dw != s->desk_w || dh != s->desk_h) {
        g_free(s->desk);
        s->desk = g_new(uint32_t, (size_t)dw * dh);
        s->desk_w = dw;
        s->desk_h = dh;
    }
    desk = s->desk;
    memset(desk, 0, (size_t)dw * dh * 4);
    if ((mix & 0x3F) == 0) {
        mix = 0x24;                         /* never set: in channel order */
    }
    for (l = 0; l < LCD_CHANNELS; l++) {
        int n = (mix >> (2 * l)) & 3;

        if (n < LCD_CHANNELS) {
            nvt_lcd300_draw_channel(s, n, desk, dw, dh);
        }
    }
    /* the output scaler: desktop to screen */
    for (y = 0; y < h; y++) {
        uint32_t *d = (uint32_t *)((uint8_t *)dst + y * stride);
        uint32_t *src = desk + (uint64_t)y * dh / h * dw;

        for (x = 0; x < w; x++) {
            d[x] = 0xFF000000 | src[(uint64_t)x * dw / w];
        }
    }
}

static void nvt_lcd300_gfx_update(void *opaque)
{
    NvtLcd300State *s = opaque;
    DisplaySurface *surface;
    uint32_t sz = *reg(s, LCD_OUT_SIZE);
    uint32_t w = sz & 0xFFF, h = (sz >> 16) & 0xFFF;

    /* the screen: the timing generator's active size when it has one */
    if (s->vtc || (*reg(s, LCD_VTC_CTRL) & VTC_EN)) {
        uint32_t vw = *reg(s, LCD_VTC_HTIMING) & 0xFFFF;
        uint32_t vh = *reg(s, LCD_VTC_VTIMING) & 0xFFFF;

        if (vw && vh) {
            w = vw;
            h = vh;
        }
    }

    if (!w || !h || w > LCD_MAX_W || h > LCD_MAX_H) {
        w = LCD_DEFAULT_W;
        h = LCD_DEFAULT_H;
    }
    if (w != s->width || h != s->height) {
        s->width = w;
        s->height = h;
        qemu_console_resize(s->con, w, h);
    }
    surface = qemu_console_surface(s->con);
    nvt_lcd300_scanout(s, (uint32_t *)surface_data(surface), w, h,
                       surface_stride(surface));
    dpy_gfx_update_full(s->con);
}

static const GraphicHwOps nvt_lcd300_gfx_ops = {
    .gfx_update = nvt_lcd300_gfx_update,
};

static uint64_t nvt_lcd300_read(void *opaque, hwaddr offset, unsigned size)
{
    NvtLcd300State *s = opaque;

    return *reg(s, offset & ~3);
}

static void nvt_lcd300_write(void *opaque, hwaddr offset, uint64_t value,
                             unsigned size)
{
    NvtLcd300State *s = opaque;
    uint32_t val = value;

    offset &= ~3;
    if (s->trace) {
        qemu_log_mask(LOG_UNIMP, "nvt-lcd300: 0x%04x <- 0x%08x\n",
                      (unsigned)offset, val);
    }
    switch (offset) {
    case LCD_INT_STS:
        return;                             /* read-only */
    case LCD_INT_CLR:
        *reg(s, LCD_INT_STS) &= ~val;
        nvt_lcd300_update_irq(s);
        return;
    }
    *reg(s, offset) = val;
    if (offset == LCD_INT_EN) {
        nvt_lcd300_update_irq(s);
    }
}

static const MemoryRegionOps nvt_lcd300_ops = {
    .read = nvt_lcd300_read,
    .write = nvt_lcd300_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void nvt_lcd300_reset(DeviceState *dev)
{
    NvtLcd300State *s = NVT_LCD300(dev);
    int i;

    memset(s->regs, 0, sizeof(s->regs));
    for (i = 0; i < ARRAY_SIZE(nvt_lcd300_pal_reset); i += 2) {
        *reg(s, LCD_PALETTE + i * 2) = nvt_lcd300_pal_reset[i] |
                                       nvt_lcd300_pal_reset[i + 1] << 16;
    }
    qemu_irq_lower(s->irq);
}

static void nvt_lcd300_realize(DeviceState *dev, Error **errp)
{
    NvtLcd300State *s = NVT_LCD300(dev);

    s->width = LCD_DEFAULT_W;
    s->height = LCD_DEFAULT_H;
    s->con = graphic_console_init(dev, 0, &nvt_lcd300_gfx_ops, s);
    qemu_console_resize(s->con, s->width, s->height);
    s->vsync = timer_new_ns(QEMU_CLOCK_VIRTUAL, nvt_lcd300_vsync, s);
    timer_mod(s->vsync, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              LCD_REFRESH_NS);
}

static void nvt_lcd300_finalize(Object *obj)
{
    NvtLcd300State *s = NVT_LCD300(obj);

    g_free(s->desk);
}

static void nvt_lcd300_init(Object *obj)
{
    NvtLcd300State *s = NVT_LCD300(obj);

    memory_region_init_io(&s->iomem, obj, &nvt_lcd300_ops, s,
                          TYPE_NVT_LCD300, LCD_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static const Property nvt_lcd300_properties[] = {
    DEFINE_PROP_BOOL("trace", NvtLcd300State, trace, false),
    DEFINE_PROP_BOOL("vtc", NvtLcd300State, vtc, false),
};

static const VMStateDescription vmstate_nvt_lcd300 = {
    .name = TYPE_NVT_LCD300,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, NvtLcd300State, LCD_SIZE / 4),
        VMSTATE_TIMER_PTR(vsync, NvtLcd300State),
        VMSTATE_END_OF_LIST()
    },
};

static void nvt_lcd300_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = nvt_lcd300_realize;
    device_class_set_legacy_reset(dc, nvt_lcd300_reset);
    device_class_set_props(dc, nvt_lcd300_properties);
    dc->vmsd = &vmstate_nvt_lcd300;
}

static const TypeInfo nvt_lcd300_info = {
    .name           = TYPE_NVT_LCD300,
    .parent         = TYPE_SYS_BUS_DEVICE,
    .instance_size  = sizeof(NvtLcd300State),
    .instance_init  = nvt_lcd300_init,
    .instance_finalize = nvt_lcd300_finalize,
    .class_init     = nvt_lcd300_class_init,
};

static void nvt_lcd300_register_types(void)
{
    type_register_static(&nvt_lcd300_info);
}

type_init(nvt_lcd300_register_types)
