/*
 * Molchip video output unit (0x34100000), shown on QEMU consoles
 *
 * Register use from the vendor's vou.ko (not stripped), which has one driver
 * for each of two layouts.
 *
 * FY01 (version 1): two devices, HD at 0x1000 (HDMI and VGA, SPI 77) and SD
 * at 0x400 (CVBS, SPI 78), each:
 *
 *   0x000  control: 0 set for the HD, clear for the SD, 1 test pattern,
 *          3 / 4 / 5 / 6 the video blocks / the GUI / the cursor / the PIP
 *          on
 *   0x004  video blocks on [15:0]
 *   0x008  update: a bit per layer, set once its registers are written,
 *          clear once a frame has taken them (irq_shadow_done_handler)
 *   0x00C  bit 0 runs the device
 *   0x010  interrupt status, 0x014 enable, 0x018 clear; bit 3 a frame, the
 *          others errors, which do not happen here
 *   0x020  background Y [7:0] Cb [15:8] Cr [23:16]
 *   0x024  active width [12:0], height [27:16]; 0x028 the total
 *   0x090  write-back: control, luma, chroma, crop x/y, crop w/h, size
 *   0x100  cursor, 0x120 GUI: control ([1:0] 0 ARGB1555, 1 ARGB4444, 2 32
 *          bits; 2 compressed; 3 / 4 see mc-media.h), alpha ([15:8] the
 *          layer's, [23:16] / [31:24] of a 1555 pixel by its bit, 0x80 is
 *          opaque), crop x/y, w/h, stride in pixels, address, position
 *   0x140  PIP, 0x200 + 0x40 n the 16 video blocks (the SD has one): control
 *          (0 4:2:2, 1 compressed, 2 Cr first, 6 scaled), crop x/y, w/h,
 *          stride, luma, chroma, position, scaled w/h
 *
 * FY10P (version 2): HD0 at 0x4000, HD1 at 0x8000 and SD at 0x1000 (SPI 54,
 * 55, 56), each:
 *
 *   0x000  interrupt status (raw and enabled), 0x004 enable, 0x008 clear,
 *          0x00C raw; the same bits
 *   0x01C  bit 0: idle
 *   0x020  update: 4 the GUI, 5 the cursor, 7 the write-back, 8 the PIP (the
 *          SD's video); 0x024 / 0x028 video blocks 0-31 / 32-63
 *   0x02C  bit 0 runs the device
 *   0x10C  background, 0x110 active width, height
 *   0x200  write-back; 0x300 cursor; 0x400 GUI; 0x500 PIP; 0x1000 + 0x40 n
 *          the 64 video blocks, all as above but for bit 31 of the control,
 *          which shows the layer, and an RGB layer's alpha and red order,
 *          bits 4 and 5
 *
 * A layer's registers take effect at the next frame after its update bit.
 * Frames come at "refresh" Hz (HD) and 50 or 60 (SD, by its lines).
 *
 * Not modelled: gamma and CSC adjustments, the scaler's filters (nearest
 * pixel here), rims, the test pattern, error interrupts.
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
#include "ui/console.h"

#define TYPE_MC_VOU "mc-vou"
OBJECT_DECLARE_SIMPLE_TYPE(McVouState, MC_VOU)

#define VOU_MAX_SIZE    0xA000
#define VOU_DEV_SIZE    0x2000
#define VOU_DEVS        3
#define VOU_BLOCKS      64

/* version 1's control and update registers */
#define CTRL_VIDEO      (1u << 3)
#define CTRL_GUI        (1u << 4)
#define CTRL_CURSOR     (1u << 5)
#define CTRL_PIP        (1u << 6)
#define R1_CTRL         0x000
#define R1_BLOCKS       0x004
#define UPD1_DEV        (1u << 11)

#define R2_RAW          0x00C
#define R2_IDLE         0x01C
#define LAYER_SHOWN     (1u << 31)      /* version 2 */

#define INT_FRAME       (1u << 3)

#define VOU_MAX_W       4096
#define VOU_MAX_H       2304

typedef struct McVouLayout {
    uint32_t size;
    int devs;
    hwaddr base[VOU_DEVS];
    uint32_t dev_size[VOU_DEVS];
    int blocks[VOU_DEVS];
    /* registers of a device */
    hwaddr status, enable, clear, run, update[3];
    hwaddr bg, active;
    hwaddr wbc, cursor, gui, pip, block0;
    /* bits of the first update register */
    uint32_t upd_wbc, upd_cursor, upd_gui, upd_pip;
} McVouLayout;

static const McVouLayout mc_vou_layouts[] = {
    {
        .size = 0x2000, .devs = 2,
        .base = { 0x1000, 0x400 }, .dev_size = { 0x600, 0x600 },
        .blocks = { 16, 1 },
        .status = 0x010, .enable = 0x014, .clear = 0x018, .run = 0x00C,
        .update = { 0x008 }, .bg = 0x020, .active = 0x024,
        .wbc = 0x090, .cursor = 0x100, .gui = 0x120, .pip = 0x140,
        .block0 = 0x200,
        .upd_wbc = 1u << 10, .upd_cursor = 1u << 8, .upd_gui = 1u << 5,
        .upd_pip = 1u << 6,
    }, {
        .size = 0xA000, .devs = 3,
        .base = { 0x4000, 0x8000, 0x1000 },
        .dev_size = { 0x2000, 0x2000, 0x1000 },
        .blocks = { 64, 64, 0 },
        .status = 0x000, .enable = 0x004, .clear = 0x008, .run = 0x02C,
        .update = { 0x020, 0x024, 0x028 }, .bg = 0x10C, .active = 0x110,
        .wbc = 0x200, .cursor = 0x300, .gui = 0x400, .pip = 0x500,
        .block0 = 0x1000,
        .upd_wbc = 1u << 7, .upd_cursor = 1u << 5, .upd_gui = 1u << 4,
        .upd_pip = 1u << 8,
    },
};

#define UPD1_SD_BLOCK   (1u << 4)

typedef struct McVouDev {
    McVouState *s;
    int idx;
    bool sd;
    qemu_irq irq;
    QemuConsole *con;
    QEMUTimer *frame;
    uint32_t regs[VOU_DEV_SIZE / 4];
    uint32_t active[VOU_DEV_SIZE / 4];
    uint32_t status;
    uint32_t width, height;
} McVouDev;

struct McVouState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    uint32_t regs[VOU_MAX_SIZE / 4];    /* everything outside the devices */
    McVouDev dev[VOU_DEVS];
    const McVouLayout *l;
    uint32_t refresh;
    uint32_t version;
};

static uint32_t act(McVouDev *d, hwaddr off)
{
    return d->active[off / 4];
}

static void mc_vou_update_irq(McVouDev *d)
{
    const McVouLayout *l = d->s->l;

    qemu_set_irq(d->irq, (d->status & d->regs[l->enable / 4]) != 0);
}

static int64_t mc_vou_period(McVouDev *d)
{
    uint32_t hz = d->s->refresh;

    if (d->sd) {
        hz = (act(d, d->s->l->active) >> 16 & 0xFFF) % 288 ? 60 : 50;
    }
    return NANOSECONDS_PER_SECOND / hz;
}

static void mc_vou_take(McVouDev *d, hwaddr off, size_t len)
{
    memcpy(&d->active[off / 4], &d->regs[off / 4], len);
}

static void mc_vou_latch(McVouDev *d)
{
    const McVouLayout *l = d->s->l;
    uint32_t upd = d->regs[l->update[0] / 4];
    uint64_t blocks;

    if (d->s->version == 1) {
        blocks = upd >> 16 | (upd & UPD1_SD_BLOCK && d->sd);
        if (upd & UPD1_DEV) {
            mc_vou_take(d, R1_CTRL, 8);
            mc_vou_take(d, l->bg, l->wbc - l->bg);
        }
    } else {
        blocks = d->regs[l->update[1] / 4] |
                 (uint64_t)d->regs[l->update[2] / 4] << 32;
        mc_vou_take(d, 0x100, 0x100);
        d->regs[l->update[1] / 4] = d->regs[l->update[2] / 4] = 0;
    }
    d->regs[l->update[0] / 4] = 0;
    if (upd & l->upd_wbc) {
        mc_vou_take(d, l->wbc, 0x18);
    }
    if (upd & l->upd_cursor) {
        mc_vou_take(d, l->cursor, 0x20);
    }
    if (upd & l->upd_gui) {
        mc_vou_take(d, l->gui, 0x20);
    }
    if (upd & l->upd_pip) {
        mc_vou_take(d, l->pip, 0x40);
    }
    for (int i = 0; i < l->blocks[d->idx]; i++) {
        if (blocks >> i & 1) {
            mc_vou_take(d, l->block0 + 0x40 * i, 0x40);
        }
    }
}

/* ---- composition: into XRGB8888 ---- */

static void mc_vou_video(McVouDev *d, hwaddr l, uint32_t *out, uint32_t w,
                         uint32_t h)
{
    uint32_t ctl = act(d, l), size = act(d, l + 0x08), pos = act(d, l + 0x18);
    uint32_t crop = act(d, l + 0x04), osize = act(d, l + 0x1C);
    uint32_t sw = size & 0x1FFF, sh = size >> 16 & 0xFFF;
    uint32_t sx = crop & 0xFFF, sy = crop >> 16 & 0xFFF;
    uint32_t dw = sw, dh = sh, x0 = pos & 0xFFF, y0 = pos >> 16 & 0xFFF;
    uint32_t stride = act(d, l + 0x0C) & 0x1FFF;
    hwaddr luma = act(d, l + 0x10), chroma = act(d, l + 0x14);
    int cr = ctl >> 2 & 1;
    g_autofree uint8_t *yl = NULL, *cl = NULL;
    uint32_t last = UINT32_MAX;

    if (ctl & (1u << 6)) {
        dw = osize & 0x1FFF;
        dh = osize >> 16 & 0xFFF;
    }
    if (!sw || !sh || !dw || !dh || !stride || !luma || x0 >= w || y0 >= h) {
        return;
    }
    yl = g_malloc(sx + sw + 1);
    cl = g_malloc(sx + sw + 2);
    for (uint32_t y = 0; y < dh && y0 + y < h; y++) {
        uint32_t line = sy + (uint64_t)y * sh / dh;
        uint32_t *o = out + (size_t)(y0 + y) * w + x0;

        if (line != last) {
            if (!mc_mem_read(luma + (hwaddr)line * stride, yl, sx + sw) ||
                !mc_mem_read(chroma + (hwaddr)(ctl & 1 ? line : line / 2) *
                            stride, cl, ROUND_UP(sx + sw, 2))) {
                return;
            }
            last = line;
        }
        for (uint32_t x = 0; x < dw && x0 + x < w; x++) {
            uint32_t px = sx + (uint64_t)x * sw / dw;

            o[x] = mc_yuv_rgb(yl[px] << 16 | cl[(px & ~1) + cr] << 8 |
                              cl[(px & ~1) + !cr]);
        }
    }
}

static void mc_vou_gui(McVouDev *d, hwaddr l, uint32_t *out, uint32_t w,
                       uint32_t h)
{
    uint32_t ctl = act(d, l), alpha = act(d, l + 0x04);
    uint32_t fmt = d->s->version == 1 ? ctl : (ctl & 3) | (ctl >> 1 & 0x18);
    uint32_t crop = act(d, l + 0x08), size = act(d, l + 0x0C);
    uint32_t pos = act(d, l + 0x18), stride = act(d, l + 0x10) & 0x1FFF;
    uint32_t sw = size & 0x1FFF, sh = size >> 16 & 0xFFF;
    uint32_t sx = crop & 0xFFF, sy = crop >> 16 & 0xFFF;
    uint32_t x0 = pos & 0xFFF, y0 = pos >> 16 & 0xFFF;
    hwaddr addr = act(d, l + 0x14);
    unsigned bpp = (ctl & 3) == 2 ? 4 : 2;
    unsigned a0 = mc_alpha128(alpha >> 16), a1 = mc_alpha128(alpha >> 24);
    unsigned global = alpha >> 8 & 0xFF;
    g_autofree uint8_t *row = NULL;

    if (l == d->s->l->cursor) {
        sx = sy = 0;                    /* it has no crop register */
    }
    if (!sw || !sh || !stride || !addr || x0 >= w || y0 >= h) {
        return;
    }
    if ((ctl & 3) == 3) {
        qemu_log_mask(LOG_UNIMP, "mc-vou: GUI control 0x%x\n", ctl);
        return;
    }
    row = g_malloc((sx + sw) * bpp);
    for (uint32_t y = 0; y < sh && y0 + y < h; y++) {
        uint32_t *o = out + (size_t)(y0 + y) * w + x0;

        if (!mc_mem_read(addr + (hwaddr)(sy + y) * stride * bpp, row,
                        (sx + sw) * bpp)) {
            return;
        }
        for (uint32_t x = 0; x < sw && x0 + x < w; x++) {
            uint32_t p = mc_rgb_get(row + (sx + x) * bpp, fmt, a0, a1);

            o[x] = mc_mix(p, o[x], MIN((p >> 24) * global / 128, 255));
        }
    }
}

/* v1_bit: in version 1's control register */
static bool mc_vou_shown(McVouDev *d, hwaddr layer, uint32_t v1_bit)
{
    return d->s->version == 1 ? act(d, R1_CTRL) & v1_bit
                              : act(d, layer) & LAYER_SHOWN;
}

static void mc_vou_compose(McVouDev *d, uint32_t *out, uint32_t w, uint32_t h,
                           bool gui)
{
    const McVouLayout *l = d->s->l;
    uint32_t bg = act(d, l->bg);

    bg = mc_yuv_rgb((bg & 0xFF) << 16 | (bg & 0xFF00) | (bg >> 16 & 0xFF));
    for (size_t i = 0; i < (size_t)w * h; i++) {
        out[i] = bg;
    }
    for (int i = 0; i < l->blocks[d->idx]; i++) {
        hwaddr at = l->block0 + 0x40 * i;

        if (mc_vou_shown(d, at, CTRL_VIDEO) &&
            (d->s->version > 1 || d->sd || (act(d, R1_BLOCKS) >> i & 1))) {
            mc_vou_video(d, at, out, w, h);
        }
    }
    if (mc_vou_shown(d, l->pip, CTRL_PIP)) {
        mc_vou_video(d, l->pip, out, w, h);
    }
    if (gui && mc_vou_shown(d, l->gui, CTRL_GUI)) {
        mc_vou_gui(d, l->gui, out, w, h);
    }
    if (gui && mc_vou_shown(d, l->cursor, CTRL_CURSOR)) {
        mc_vou_gui(d, l->cursor, out, w, h);
    }
}

static bool mc_vou_size(McVouDev *d, uint32_t *w, uint32_t *h)
{
    uint32_t active = act(d, d->s->l->active);

    *w = active & 0x1FFF;
    *h = active >> 16 & 0xFFF;
    if (d->sd) {
        *h = *h < 400 ? *h * 2 : *h;    /* a field's lines */
    }
    return *w && *h && *w <= VOU_MAX_W && *h <= VOU_MAX_H;
}

/* The write-back: the composed picture, scaled, as NV12 (or NV16). */
static void mc_vou_writeback(McVouDev *d)
{
    hwaddr r = d->s->l->wbc;
    uint32_t ctl = act(d, r), w, h, ow, oh;
    hwaddr luma = act(d, r + 0x04), chroma = act(d, r + 0x08);
    g_autofree uint32_t *pic = NULL;
    g_autofree uint8_t *line = NULL;

    if (!(ctl & 1) || !luma || !mc_vou_size(d, &w, &h)) {
        return;
    }
    ow = w;
    oh = h;
    if (ctl & (1u << 5)) {
        ow = act(d, r + 0x14) & 0xFFF;
        oh = act(d, r + 0x14) >> 16 & 0x7FF;
    }
    if (!ow || !oh) {
        return;
    }
    pic = g_new(uint32_t, (size_t)w * h);
    line = g_malloc(ow + 1);
    mc_vou_compose(d, pic, w, h, (ctl >> 1 & 3) == 3);
    for (uint32_t y = 0; y < oh; y++) {
        const uint32_t *in = pic + (size_t)((uint64_t)y * h / oh) * w;

        for (int c = 0; c < 2; c++) {
            if (c && !(ctl & 0x80) && (y & 1)) {
                break;
            }
            for (uint32_t x = 0; x < ow; x++) {
                uint32_t p = in[(uint64_t)(c ? x & ~1 : x) * w / ow];

                line[x] = mc_rgb_yuv(p) >> (!c ? 16 : x & 1 ? 0 : 8);
            }
            mc_mem_write(c ? chroma + (hwaddr)(ctl & 0x80 ? y : y / 2) *
                                    ow : luma + (hwaddr)y * ow,
                                line, ow);
        }
    }
}

static void mc_vou_frame(void *opaque)
{
    McVouDev *d = opaque;
    const McVouLayout *l = d->s->l;
    bool wbc = d->regs[l->update[0] / 4] & l->upd_wbc;

    mc_vou_latch(d);
    if (wbc) {
        mc_vou_writeback(d);
    }
    d->status |= INT_FRAME;
    mc_vou_update_irq(d);
    timer_mod(d->frame, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              mc_vou_period(d));
}

static void mc_vou_gfx_update(void *opaque)
{
    McVouDev *d = opaque;
    DisplaySurface *surface;
    uint32_t w, h;
    bool on = (d->regs[d->s->l->run / 4] & 1) && mc_vou_size(d, &w, &h);
    g_autofree uint32_t *pic = NULL;

    if (on && (w != d->width || h != d->height)) {
        d->width = w;
        d->height = h;
        qemu_console_resize(d->con, w, h);
    }
    surface = qemu_console_surface(d->con);
    if (surface_bits_per_pixel(surface) != 32) {
        return;
    }
    w = surface_width(surface);
    h = surface_height(surface);
    pic = g_new0(uint32_t, (size_t)w * h);
    if (on) {
        mc_vou_compose(d, pic, w, h, true);
    }
    for (uint32_t y = 0; y < h; y++) {
        memcpy((uint8_t *)surface_data(surface) +
               (size_t)y * surface_stride(surface), pic + (size_t)y * w,
               (size_t)w * 4);
    }
    dpy_gfx_update(d->con, 0, 0, w, h);
}

static const GraphicHwOps mc_vou_gfx_ops = {
    .gfx_update = mc_vou_gfx_update,
};

/* ---- registers ---- */

static McVouDev *mc_vou_dev(McVouState *s, hwaddr *off)
{
    const McVouLayout *l = s->l;

    for (int i = 0; i < l->devs; i++) {
        if (*off >= l->base[i] && *off < l->base[i] + l->dev_size[i]) {
            *off -= l->base[i];
            return &s->dev[i];
        }
    }
    return NULL;
}

static uint64_t mc_vou_read(void *opaque, hwaddr off, unsigned size)
{
    McVouState *s = opaque;
    McVouDev *d = mc_vou_dev(s, &off);

    if (!d) {
        return s->regs[off / 4];
    }
    if (s->version > 1) {
        switch (off) {
        case R2_RAW:
            return d->status;
        case R2_IDLE:
            return !(d->regs[s->l->run / 4] & 1);
        }
        return off == s->l->status ? d->status & d->regs[s->l->enable / 4]
                                   : d->regs[off / 4];
    }
    return off == s->l->status ? d->status : d->regs[off / 4];
}

static void mc_vou_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    McVouState *s = opaque;
    McVouDev *d = mc_vou_dev(s, &off);
    const McVouLayout *l = s->l;
    uint32_t old;

    if (!d) {
        s->regs[off / 4] = val;
        return;
    }
    old = d->regs[off / 4];
    if (off == l->status) {
        return;
    } else if (off == l->clear) {
        d->status &= ~val;
        mc_vou_update_irq(d);
        return;
    } else if (off == l->update[0] ||
               (l->update[1] && (off == l->update[1] ||
                                 off == l->update[2]))) {
        d->regs[off / 4] |= val;
        return;
    }
    d->regs[off / 4] = val;
    if (off == l->enable) {
        mc_vou_update_irq(d);
    } else if (off == l->run && ((old ^ val) & 1)) {
        if (val & 1) {
            /* what was set up before the start shows from the first frame */
            memcpy(d->active, d->regs, sizeof(d->active));
            timer_mod(d->frame, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      mc_vou_period(d));
        } else {
            timer_del(d->frame);
        }
        for (int i = 0; i < 3; i++) {
            if (!i || l->update[i]) {
                d->regs[l->update[i] / 4] = 0;
            }
        }
    }
}

static const MemoryRegionOps mc_vou_ops = {
    .read = mc_vou_read,
    .write = mc_vou_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void mc_vou_reset(DeviceState *dev)
{
    McVouState *s = MC_VOU(dev);

    memset(s->regs, 0, sizeof(s->regs));
    for (int i = 0; i < s->l->devs; i++) {
        McVouDev *d = &s->dev[i];

        timer_del(d->frame);
        d->status = 0;
        memset(d->regs, 0, sizeof(d->regs));
        memset(d->active, 0, sizeof(d->active));
        qemu_irq_lower(d->irq);
    }
}

static void mc_vou_realize(DeviceState *dev, Error **errp)
{
    McVouState *s = MC_VOU(dev);

    if (s->version < 1 || s->version > ARRAY_SIZE(mc_vou_layouts)) {
        error_setg(errp, "mc-vou: no version %u", s->version);
        return;
    }
    s->l = &mc_vou_layouts[s->version - 1];
    s->refresh = MAX(s->refresh, 1);
    memory_region_init_io(&s->iomem, OBJECT(dev), &mc_vou_ops, s, TYPE_MC_VOU,
                          s->l->size);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    for (int i = 0; i < s->l->devs; i++) {
        McVouDev *d = &s->dev[i];

        sysbus_init_irq(SYS_BUS_DEVICE(dev), &d->irq);
        d->s = s;
        d->idx = i;
        d->sd = i == s->l->devs - 1;
        d->width = d->sd ? 720 : 1024;
        d->height = d->sd ? 576 : 768;
        d->con = graphic_console_init(dev, i, &mc_vou_gfx_ops, d);
        qemu_console_resize(d->con, d->width, d->height);
        d->frame = timer_new_ns(QEMU_CLOCK_VIRTUAL, mc_vou_frame, d);
    }
}

static const Property mc_vou_properties[] = {
    DEFINE_PROP_UINT32("refresh", McVouState, refresh, 60),
    DEFINE_PROP_UINT32("version", McVouState, version, 1),
};

static const VMStateDescription vmstate_mc_vou_dev = {
    .name = "mc-vou-dev",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, McVouDev, VOU_DEV_SIZE / 4),
        VMSTATE_UINT32_ARRAY(active, McVouDev, VOU_DEV_SIZE / 4),
        VMSTATE_UINT32(status, McVouDev),
        VMSTATE_TIMER_PTR(frame, McVouDev),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription vmstate_mc_vou = {
    .name = TYPE_MC_VOU,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, McVouState, VOU_MAX_SIZE / 4),
        VMSTATE_STRUCT_ARRAY(dev, McVouState, VOU_DEVS, 1,
                             vmstate_mc_vou_dev, McVouDev),
        VMSTATE_END_OF_LIST()
    },
};

static void mc_vou_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = mc_vou_realize;
    dc->vmsd = &vmstate_mc_vou;
    device_class_set_legacy_reset(dc, mc_vou_reset);
    device_class_set_props(dc, mc_vou_properties);
}

static const TypeInfo mc_vou_info = {
    .name = TYPE_MC_VOU,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(McVouState),
    .class_init = mc_vou_class_init,
};

static void mc_vou_register_types(void)
{
    type_register_static(&mc_vou_info);
}

type_init(mc_vou_register_types)
