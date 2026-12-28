/*
 * Ingenic A1 display engine (VDE) with its HDMI and VGA PHYs.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/irq.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include "ui/console.h"
#include "qom/object.h"

#define TYPE_INGENIC_VDE "ingenic-vde"
OBJECT_DECLARE_SIMPLE_TYPE(IngenicVdeState, INGENIC_VDE)

#define VDE_SIZE        0xA0000
#define PHY_SIZE        0x1000

#define VDE_TOP_CTRL    0x10000
#define VDE_TOP_ACK     0x1000C
#define VDE_INT_EN1     0x60020
#define VDE_INT_CLR1    0x60024
#define VDE_INT_ST1     0x60028
#define VDE_INT_EN2     0x60030
#define VDE_INT_CLR2    0x60034
#define VDE_INT_ST2     0x60038
#define VDE_FRAME_END   (1u << 0)
#define HDMI_STATUS     0x80410
#define HDMI_SIGNAL     0x3c
#define HDMI_PLL_LOCK   (1u << 1)
#define HDMI_HPD        (1u << 0)
#define HDMI_REG(r)     (0x80000 + (r) * 4)
#define HDMI_I2CM_STAT  HDMI_REG(0x0105)
#define HDMI_I2CM_MUTE  HDMI_REG(0x0185)
#define HDMI_MUTE       HDMI_REG(0x01FF)
#define HDMI_I2CM_SLAVE HDMI_REG(0x7E00)
#define HDMI_I2CM_ADDR  HDMI_REG(0x7E01)
#define HDMI_I2CM_DATAI HDMI_REG(0x7E03)
#define HDMI_I2CM_OP    HDMI_REG(0x7E04)
#define HDMI_I2CM_SEGPTR HDMI_REG(0x7E0A)
#define HDMI_I2CM_ERROR (1u << 0)
#define HDMI_I2CM_DONE  (1u << 1)
#define HDMI_EDID_ADDR  0x50

#define PHY_PRE_PLL     0x280
#define PHY_PRE_LOCK    0x2A4
#define PHY_POST_PLL    0x2A8
#define PHY_POST_LOCK   0x2BC

#define VDE_SCREEN      0x30010
#define VDE_GUI_FMT     0x00624
#define VDE_GUI_ADDR    0x0063C
#define VDE_GUI_STRIDE  0x00640
#define VDE_WIN_STEP    0x20
#define VDE_LAYER_Y     0x08
#define VDE_LAYER_YS    0x0C
#define VDE_LAYER_C     0x10
#define VDE_LAYER_CS    0x14
#define VDE_LAYER_EN    0x00044
#define VDE_EN_VIDEO0   (1u << 0)
#define VDE_EN_VIDEO1   (1u << 4)
#define VDE_EN_GUI      (1u << 8)
#define VDE_EN_CURSOR   (1u << 12)
#define VDE_CUR_FMT     0x005E0
#define VDE_CUR_ADDR    0x005E4
#define VDE_CUR_STRIDE  0x005E8
#define VDE_CUR_POS     0x005EC
#define VDE_CUR_SIZE    0x005F0
#define VDE_ALPHA01     0x202BC
#define VDE_KEY_EN      (1u << 28)
#define VDE_MODE_GLOBAL (1u << 16)
#define VDE_MODE_PIXEL  (1u << 17)

#define FRAME_NS        (NANOSECONDS_PER_SECOND / 60)
#define SCREEN_MAX      4096

struct IngenicVdeState {
    SysBusDevice parent_obj;

    MemoryRegion vde_mr, hdmi_phy_mr, vga_phy_mr;
    qemu_irq irq, hdmi_irq;
    QemuConsole *con;
    QEMUTimer *frame;
    uint32_t regs[VDE_SIZE / 4];
    uint32_t hdmi_phy[PHY_SIZE / 4];
    uint32_t vga_phy[PHY_SIZE / 4];
    bool top_ack;
};

static void vde_update_irq(IngenicVdeState *s)
{
    qemu_set_irq(s->irq,
                 (s->regs[VDE_INT_ST1 >> 2] & s->regs[VDE_INT_EN1 >> 2]) ||
                 (s->regs[VDE_INT_ST2 >> 2] & s->regs[VDE_INT_EN2 >> 2]));
}

/* a 1080p monitor with stereo PCM on the HDMI connector */
static const uint8_t vde_edid[256] = {
    0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00, 0x3d, 0x30, 0xa1, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x01, 0x24, 0x01, 0x03, 0x80, 0x34, 0x1d, 0x78,
    0x0a, 0xee, 0x91, 0xa3, 0x54, 0x4c, 0x99, 0x26, 0x0f, 0x50, 0x54, 0x21,
    0x08, 0x00, 0x81, 0x80, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
    0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
    0x02, 0x3a, 0x80, 0x18, 0x71, 0x38, 0x2d, 0x40, 0x58, 0x2c, 0x45, 0x00,
    0x08, 0x22, 0x21, 0x00, 0x00, 0x1e,
    0x01, 0x1d, 0x00, 0x72, 0x51, 0xd0, 0x1e, 0x20, 0x6e, 0x28, 0x55, 0x00,
    0x08, 0x22, 0x21, 0x00, 0x00, 0x1e,
    0x00, 0x00, 0x00, 0xfc, 0x00, 'O', 'p', 'e', 'n', 'I', 'P', 'C', ' ',
    'A', '1', 0x0a, 0x20, 0x20,
    0x00, 0x00, 0x00, 0xfd, 0x00, 0x32, 0x4b, 0x1e, 0x50, 0x11, 0x00, 0x0a,
    0x20, 0x20, 0x20, 0x20, 0x20, 0x20,
    0x01, 0x00,
    0x02, 0x03, 0x15, 0x40, 0x42, 0x90, 0x04, 0x23, 0x09, 0x07, 0x07, 0x83,
    0x01, 0x00, 0x00, 0x65, 0x03, 0x0c, 0x00, 0x10, 0x00,
};

static uint8_t vde_edid_byte(uint8_t addr, bool high)
{
    const uint8_t *block = vde_edid + (high ? 128 : 0);
    uint8_t sum = 0;
    int i;

    if (addr < 127) {
        return block[addr];
    }
    for (i = 0; i < 127; i++) {
        sum += block[i];
    }
    return -sum;
}

static void vde_update_hdmi_irq(IngenicVdeState *s)
{
    qemu_set_irq(s->hdmi_irq,
                 !(s->regs[HDMI_MUTE >> 2] & 1) &&
                 (s->regs[HDMI_I2CM_STAT >> 2] &
                  ~s->regs[HDMI_I2CM_MUTE >> 2] & 3));
}

static void vde_i2cm(IngenicVdeState *s, uint32_t op)
{
    uint8_t addr = s->regs[HDMI_I2CM_ADDR >> 2];

    if (!(op & 0x13)) {
        return;
    }
    if ((s->regs[HDMI_I2CM_SLAVE >> 2] & 0x7f) != HDMI_EDID_ADDR ||
        ((op & 2) && s->regs[HDMI_I2CM_SEGPTR >> 2])) {
        s->regs[HDMI_I2CM_STAT >> 2] |= HDMI_I2CM_ERROR;
    } else {
        if (op & 3) {
            s->regs[HDMI_I2CM_DATAI >> 2] =
                vde_edid_byte(addr & 0x7f, addr & 0x80);
        }
        s->regs[HDMI_I2CM_STAT >> 2] |= HDMI_I2CM_DONE;
    }
    vde_update_hdmi_irq(s);
}

static void vde_frame(void *opaque)
{
    IngenicVdeState *s = opaque;

    if (!(s->regs[VDE_INT_EN1 >> 2] & VDE_FRAME_END)) {
        return;
    }
    s->regs[VDE_INT_ST1 >> 2] |= VDE_FRAME_END;
    vde_update_irq(s);
    timer_mod(s->frame, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + FRAME_NS);
}

/* fb.ko's formats (global_ingenic_fbfmts): red, green, blue positions */
static const uint8_t vde_fmt16[12][3] = {
    { 10, 5, 0 }, { 10, 0, 5 }, { 0, 10, 5 },
    { 5, 10, 0 }, { 0, 5, 10 }, { 5, 0, 10 },
    { 11, 6, 1 }, { 11, 1, 6 }, { 1, 11, 6 },
    { 6, 11, 1 }, { 1, 6, 11 }, { 6, 1, 11 },
};
static const uint8_t vde_fmt32[12][3] = {
    { 16, 8, 0 }, { 16, 0, 8 }, { 0, 16, 8 },
    { 8, 16, 0 }, { 0, 8, 16 }, { 8, 0, 16 },
    { 24, 16, 0 }, { 24, 0, 16 }, { 0, 24, 16 },
    { 16, 24, 0 }, { 0, 16, 24 }, { 16, 0, 24 },
};

static uint32_t vde_pixel(uint32_t fmt, const uint8_t *p)
{
    const uint8_t *f;
    uint32_t v;

    if (fmt < 12) {
        f = vde_fmt32[fmt];
        v = ldl_le_p(p);
        return (extract32(v, f[0], 8) << 16) | (extract32(v, f[1], 8) << 8) |
               extract32(v, f[2], 8);
    }
    f = vde_fmt16[fmt - 12];
    v = lduw_le_p(p);
    return ((extract32(v, f[0], 5) * 255 / 31) << 16) |
           ((extract32(v, f[1], 5) * 255 / 31) << 8) |
           extract32(v, f[2], 5) * 255 / 31;
}

typedef struct VdeMix {
    hwaddr key_r, key_gb, mask_rg, mask_b, ctrl;
    int global_shift, alpha01_shift, key_alpha_shift;
} VdeMix;

static const VdeMix vde_mix_gui = {
    0x202C0, 0x202C4, 0x202D0, 0x202D4, 0x202D8, 8, 0, 8,
};
static const VdeMix vde_mix_cursor = {
    0x202C8, 0x202CC, 0x202DC, 0x202E0, 0x202E4, 0, 16, 16,
};

static bool vde_key_in(uint32_t v, uint32_t ends, uint32_t mask)
{
    uint32_t a = extract32(ends, 0, 8) & mask;
    uint32_t b = extract32(ends, 8, 8) & mask;

    v &= mask;
    return v >= MIN(a, b) && v <= MAX(a, b);
}

/* each channel of px under its mask within the key's range */
static bool vde_key_match(IngenicVdeState *s, const VdeMix *m, uint32_t px)
{
    uint32_t r = s->regs[m->key_r >> 2], gb = s->regs[m->key_gb >> 2];
    uint32_t mrg = s->regs[m->mask_rg >> 2], mb = s->regs[m->mask_b >> 2];

    return vde_key_in(extract32(px, 16, 8), extract32(r, 16, 16),
                      extract32(mrg, 0, 8)) &&
           vde_key_in(extract32(px, 8, 8), extract32(gb, 0, 16),
                      extract32(mrg, 16, 8)) &&
           vde_key_in(extract32(px, 0, 8), extract32(gb, 16, 16),
                      extract32(mb, 0, 8));
}

/* a graphics or cursor pixel's alpha through the mixer */
static uint32_t vde_alpha(IngenicVdeState *s, const VdeMix *m, uint32_t fmt,
                          const uint8_t *p, uint32_t px)
{
    uint32_t ctrl = s->regs[m->ctrl >> 2];
    uint32_t mode = s->regs[m->mask_b >> 2];
    uint32_t a01 = s->regs[VDE_ALPHA01 >> 2] >> m->alpha01_shift;
    const uint8_t *f;
    bool abit;

    if ((ctrl & VDE_KEY_EN) && vde_key_match(s, m, px)) {
        return extract32(ctrl, m->key_alpha_shift, 8);
    }
    if (mode & VDE_MODE_GLOBAL) {
        return extract32(s->regs[m->key_r >> 2], m->global_shift, 8);
    }
    if (fmt < 12) {
        f = vde_fmt32[fmt];
        return extract32(ldl_le_p(p), 48 - f[0] - f[1] - f[2], 8);
    }
    if (!(mode & VDE_MODE_PIXEL)) {
        return 255;
    }
    abit = extract32(lduw_le_p(p), fmt < 18 ? 15 : 0, 1);
    return extract32(a01, abit ? 8 : 0, 8);
}

static uint8_t vde_clip(int v)
{
    return v < 0 ? 0 : v > 255 ? 255 : v;
}

/* BT.601, limited range */
static uint32_t vde_yuv(int y, int u, int v)
{
    int c = 298 * (y - 16), d = u - 128, e = v - 128;

    return vde_clip((c + 409 * e + 128) >> 8) << 16 |
           vde_clip((c - 100 * d - 208 * e + 128) >> 8) << 8 |
           vde_clip((c + 516 * d + 128) >> 8);
}

static const struct {
    hwaddr base;
    int windows;
    hwaddr pos, size;
    uint32_t enable;
} vde_video[] = {
    { 0x000F0, 36, 0x00, 0x04, VDE_EN_VIDEO0 },
    { 0x00590, 2, 0x04, 0x00, VDE_EN_VIDEO1 },
};

/* one video layer's windows, NV12, each 1:1 at its place, clipped */
static void vde_draw_layer(IngenicVdeState *s, DisplaySurface *surf,
                           uint32_t w, uint32_t h, int k)
{
    g_autofree uint8_t *ly = g_malloc(w);
    g_autofree uint8_t *lc = g_malloc(w + 2);
    int n;

    for (n = 0; n < vde_video[k].windows; n++) {
        const uint32_t *l =
            &s->regs[(vde_video[k].base + n * VDE_WIN_STEP) >> 2];
        uint32_t lx = extract32(l[vde_video[k].pos >> 2], 0, 16);
        uint32_t ly0 = extract32(l[vde_video[k].pos >> 2], 16, 16);
        uint32_t lw = extract32(l[vde_video[k].size >> 2], 0, 16);
        uint32_t lh = extract32(l[vde_video[k].size >> 2], 16, 16);
        hwaddr ya = l[VDE_LAYER_Y >> 2], ca = l[VDE_LAYER_C >> 2];
        uint32_t ys = l[VDE_LAYER_YS >> 2], cs = l[VDE_LAYER_CS >> 2];
        uint32_t x, y, cw;

        if (!ya || !ca || !lw || !lh || lx >= w || ly0 >= h ||
            ys < lw || cs < lw) {
            continue;
        }
        cw = MIN(lw, w - lx);
        for (y = 0; y < lh && ly0 + y < h; y++) {
            uint32_t *row = (uint32_t *)(surface_data(surf) +
                                         (ly0 + y) * surface_stride(surf)) + lx;

            dma_memory_read(&address_space_memory, ya + (hwaddr)y * ys,
                            ly, cw, MEMTXATTRS_UNSPECIFIED);
            dma_memory_read(&address_space_memory, ca + (hwaddr)(y / 2) * cs,
                            lc, (cw + 1) & ~1u, MEMTXATTRS_UNSPECIFIED);
            for (x = 0; x < cw; x++) {
                row[x] = vde_yuv(ly[x], lc[x & ~1u], lc[x | 1]);
            }
        }
    }
}

static void vde_draw_layers(IngenicVdeState *s, DisplaySurface *surf,
                            uint32_t w, uint32_t h)
{
    int k;

    for (k = 0; k < ARRAY_SIZE(vde_video); k++) {
        if (s->regs[VDE_LAYER_EN >> 2] & vde_video[k].enable) {
            vde_draw_layer(s, surf, w, h, k);
        }
    }
}

static uint32_t vde_blend(uint32_t dst, uint32_t src, uint32_t a)
{
    uint32_t r = 0;
    int i;

    for (i = 0; i < 24; i += 8) {
        r |= ((extract32(src, i, 8) * a +
               extract32(dst, i, 8) * (255 - a) + 127) / 255) << i;
    }
    return r;
}

/* the graphics layer or the cursor, 1:1 at (x0, y0), through the mixer */
static void vde_draw_overlay(IngenicVdeState *s, DisplaySurface *surf,
                             uint32_t w, uint32_t h, const VdeMix *m,
                             uint32_t fmt, hwaddr addr, uint32_t stride,
                             uint32_t x0, uint32_t y0, uint32_t ow,
                             uint32_t oh)
{
    uint32_t bpp = fmt < 12 ? 4 : 2;
    g_autofree uint8_t *line = NULL;
    uint32_t x, y, a, px;

    if (!addr || fmt >= 24 || !ow || !oh || stride < ow * bpp ||
        x0 >= w || y0 >= h) {
        return;
    }
    ow = MIN(ow, w - x0);
    line = g_malloc(ow * bpp);
    for (y = 0; y < oh && y0 + y < h; y++) {
        uint32_t *row = (uint32_t *)(surface_data(surf) +
                                     (y0 + y) * surface_stride(surf)) + x0;

        dma_memory_read(&address_space_memory, addr + (hwaddr)y * stride,
                        line, ow * bpp, MEMTXATTRS_UNSPECIFIED);
        for (x = 0; x < ow; x++) {
            px = vde_pixel(fmt, line + x * bpp);
            a = vde_alpha(s, m, fmt, line + x * bpp, px);
            if (a == 255) {
                row[x] = px;
            } else if (a) {
                row[x] = vde_blend(row[x], px, a);
            }
        }
    }
}

static void vde_gfx_update(void *opaque)
{
    IngenicVdeState *s = opaque;
    uint32_t w = extract32(s->regs[VDE_SCREEN >> 2], 0, 16);
    uint32_t h = extract32(s->regs[VDE_SCREEN >> 2], 16, 16);
    uint32_t cpos = s->regs[VDE_CUR_POS >> 2];
    uint32_t csize = s->regs[VDE_CUR_SIZE >> 2];
    DisplaySurface *surf;
    uint32_t y;

    if (!w || !h || w > SCREEN_MAX || h > SCREEN_MAX) {
        return;
    }
    surf = qemu_console_surface(s->con);
    if (!surf || surface_width(surf) != w || surface_height(surf) != h) {
        qemu_console_resize(s->con, w, h);
        surf = qemu_console_surface(s->con);
    }
    for (y = 0; y < h; y++) {
        memset(surface_data(surf) + y * surface_stride(surf), 0, w * 4);
    }
    vde_draw_layers(s, surf, w, h);
    if (s->regs[VDE_LAYER_EN >> 2] & VDE_EN_GUI) {
        vde_draw_overlay(s, surf, w, h, &vde_mix_gui,
                         s->regs[VDE_GUI_FMT >> 2], s->regs[VDE_GUI_ADDR >> 2],
                         s->regs[VDE_GUI_STRIDE >> 2], 0, 0, w, h);
    }
    if (s->regs[VDE_LAYER_EN >> 2] & VDE_EN_CURSOR) {
        vde_draw_overlay(s, surf, w, h, &vde_mix_cursor,
                         s->regs[VDE_CUR_FMT >> 2], s->regs[VDE_CUR_ADDR >> 2],
                         s->regs[VDE_CUR_STRIDE >> 2], extract32(cpos, 0, 16),
                         extract32(cpos, 16, 16), extract32(csize, 0, 16),
                         extract32(csize, 16, 16));
    }
    dpy_gfx_update_full(s->con);
}

static const GraphicHwOps vde_gfx_ops = {
    .gfx_update = vde_gfx_update,
};

static uint64_t vde_read(void *opaque, hwaddr off, unsigned size)
{
    IngenicVdeState *s = opaque;

    switch (off) {
    case VDE_TOP_ACK:
        return s->top_ack ? 1 : s->regs[off >> 2];
    case HDMI_STATUS:
        return s->regs[off >> 2] | HDMI_SIGNAL | HDMI_PLL_LOCK |
               HDMI_HPD;
    /* design and revision, product, then I2S audio and a vendor PHY */
    case HDMI_REG(0x0000):
        return 0x21;
    case HDMI_REG(0x0001):
        return 0x1a;
    case HDMI_REG(0x0002):
        return 0xa0;
    case HDMI_REG(0x0003):
        return 0x01;
    case HDMI_REG(0x0004):
        return 0x10;
    case HDMI_REG(0x0005):
        return 0x00;
    case HDMI_REG(0x0006):
        return 0xfe;
    case HDMI_REG(0x0007):
        return 0x00;
    default:
        return s->regs[off >> 2];
    }
}

static void vde_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    IngenicVdeState *s = opaque;

    switch (off) {
    case VDE_INT_CLR1:
        s->regs[VDE_INT_ST1 >> 2] &= ~val;
        vde_update_irq(s);
        return;
    case VDE_INT_CLR2:
        s->regs[VDE_INT_ST2 >> 2] &= ~val;
        vde_update_irq(s);
        return;
    case VDE_INT_ST1:
    case VDE_INT_ST2:
        return;
    case VDE_INT_EN1:
        s->regs[off >> 2] = val;
        if ((val & VDE_FRAME_END) && !timer_pending(s->frame)) {
            timer_mod(s->frame, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                                FRAME_NS);
        }
        vde_update_irq(s);
        return;
    case VDE_INT_EN2:
        s->regs[off >> 2] = val;
        vde_update_irq(s);
        return;
    case HDMI_I2CM_STAT:
        s->regs[off >> 2] &= ~val;
        vde_update_hdmi_irq(s);
        return;
    case HDMI_I2CM_MUTE:
    case HDMI_MUTE:
        s->regs[off >> 2] = val;
        vde_update_hdmi_irq(s);
        return;
    case HDMI_I2CM_OP:
        vde_i2cm(s, val);
        return;
    case VDE_TOP_CTRL:
        s->regs[off >> 2] = val;
        s->top_ack = val & 3;
        return;
    default:
        s->regs[off >> 2] = val;
        return;
    }
}

static const MemoryRegionOps vde_ops = {
    .read = vde_read,
    .write = vde_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static uint64_t vde_phy_read(void *opaque, hwaddr off, unsigned size)
{
    uint32_t *regs = opaque;

    switch (off) {
    case PHY_PRE_LOCK:
        return !(regs[PHY_PRE_PLL >> 2] & 1);
    case PHY_POST_LOCK:
        return !(regs[PHY_POST_PLL >> 2] & 1);
    default:
        return regs[off >> 2];
    }
}

static void vde_phy_write(void *opaque, hwaddr off, uint64_t val,
                          unsigned size)
{
    ((uint32_t *)opaque)[off >> 2] = val;
}

static const MemoryRegionOps vde_phy_ops = {
    .read = vde_phy_read,
    .write = vde_phy_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void vde_reset(DeviceState *dev)
{
    IngenicVdeState *s = INGENIC_VDE(dev);

    timer_del(s->frame);
    memset(s->regs, 0, sizeof(s->regs));
    memset(s->hdmi_phy, 0, sizeof(s->hdmi_phy));
    memset(s->vga_phy, 0, sizeof(s->vga_phy));
    s->top_ack = false;
    qemu_irq_lower(s->irq);
    qemu_irq_lower(s->hdmi_irq);
}

static void vde_init(Object *obj)
{
    IngenicVdeState *s = INGENIC_VDE(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->vde_mr, obj, &vde_ops, s, "ingenic-vde",
                          VDE_SIZE);
    memory_region_init_io(&s->hdmi_phy_mr, obj, &vde_phy_ops, s->hdmi_phy,
                          "ingenic-vde.hdmi-phy", PHY_SIZE);
    memory_region_init_io(&s->vga_phy_mr, obj, &vde_phy_ops, s->vga_phy,
                          "ingenic-vde.vga-phy", PHY_SIZE);
    sysbus_init_mmio(sbd, &s->vde_mr);
    sysbus_init_mmio(sbd, &s->hdmi_phy_mr);
    sysbus_init_mmio(sbd, &s->vga_phy_mr);
    sysbus_init_irq(sbd, &s->irq);
    sysbus_init_irq(sbd, &s->hdmi_irq);
    s->frame = timer_new_ns(QEMU_CLOCK_VIRTUAL, vde_frame, s);
}

static void vde_realize(DeviceState *dev, Error **errp)
{
    IngenicVdeState *s = INGENIC_VDE(dev);

    s->con = graphic_console_init(dev, 0, &vde_gfx_ops, s);
    qemu_console_resize(s->con, 640, 480);
}

static const VMStateDescription vmstate_vde = {
    .name = TYPE_INGENIC_VDE,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, IngenicVdeState, VDE_SIZE / 4),
        VMSTATE_UINT32_ARRAY(hdmi_phy, IngenicVdeState, PHY_SIZE / 4),
        VMSTATE_UINT32_ARRAY(vga_phy, IngenicVdeState, PHY_SIZE / 4),
        VMSTATE_BOOL(top_ack, IngenicVdeState),
        VMSTATE_TIMER_PTR(frame, IngenicVdeState),
        VMSTATE_END_OF_LIST()
    }
};

static void vde_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = vde_realize;
    device_class_set_legacy_reset(dc, vde_reset);
    dc->vmsd = &vmstate_vde;
}

static const TypeInfo vde_info = {
    .name = TYPE_INGENIC_VDE,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(IngenicVdeState),
    .instance_init = vde_init,
    .class_init = vde_class_init,
};

static void vde_register_types(void)
{
    type_register_static(&vde_info);
}

type_init(vde_register_types)
