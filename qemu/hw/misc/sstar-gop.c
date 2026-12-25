/*
 * SigmaStar Ifado overlays: the graphics planes (GOP) and cover windows
 * that MI_RGN puts on the scaler's outputs and on the encoder's pictures.
 *
 * The registers are those of the HAL in sstar_mi.ko (HAL_RGN_GOP_* and
 * HAL_RGN_MFF_*), 16 bits on a 4-byte stride; r is a register of the bank.
 *
 * A GOP is two banks: 0x1231 / 0x1232 for the scaler, 0x1683 / 0x1684 for
 * the encoder.
 *   r00  bit 0 reset, bit 10 YUV output, bit 11 colour key, bit 15 alpha
 *        inverted
 *   r03  palette data G << 8 | B      r04  A << 8 | R
 *   r05  palette index [7:0], bit 8 stores the entry, bit 15 CPU access
 *   r24  colour key G << 8 | B        r25  R
 *   r30 / r31  the picture's width and height
 *   r48  bit 0 (encoder) one picture's trigger, [6:4] the codec
 * and four windows (GWIN) in the second bank, 8 registers apart 0x10:
 *   +0   bit 0 enable, bit 1 the pixel's own alpha, [7:4] format, [13:8]
 *        palette bank                 +1 / +2  buffer, in 16-byte units
 *   +3 / +4  first and last column    +5 / +6  first and last row
 *   +7   line stride in 16-byte units
 *   +8   constant alpha, ARGB1555's alpha for a 0 bit;  +9 for a 1 bit
 *
 * The scaler has one GOP for its three outputs: 0x121A r6C names the port,
 * 0x121A r60 bit 0 / r64 bit 0 / 0x123A r10 bit 0 turn it on there.  Each
 * port has four cover windows of its own: +0 bit 0 enable, +1 / +2 columns
 * and +3 / +4 rows (the end is the first one not covered), +5 V | Y << 8,
 * +6 U.
 *
 * The encoder's covers and frames are sixteen windows in memory, bank
 * 0x1687:
 *   r08  bit 0 enable, bit 4 windows from memory, [15:8] how many
 *   r09  a bit per window: filled; else a frame
 *   r10..r13  frame thickness - 1, r20..r23 palette index, 4 bits each
 *   r36 / r37  the windows, in 16-byte units, 32 bytes each: the corners
 *        (bottom right, top right, bottom left, top left), sine and cosine
 *        at 0x14, the rectangle, ends included, at 0x18
 *   r50 + 2 * i  U << 8 | Y, V: the palette
 *
 * How the hardware rounds a blend is not known: these are plain weighted
 * means, with full-range BT.601 for the RGB of a window, the lowest bits
 * the first pixel of a palette format, and the higher window on top.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "hw/misc/sstar-gop.h"
#include "hw/misc/sstar-riu.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"

#define TYPE_SSTAR_GOP "sstar-gop"
OBJECT_DECLARE_SIMPLE_TYPE(SstarGopState, SSTAR_GOP)

enum { GOP_SCL, GOP_VENC, GOPS };

#define GOP_REGS        0x100       /* two banks */
#define R_CTRL          0x00
#define   CTRL_KEY      (1 << 11)
#define   CTRL_INVERT   (1 << 15)
#define R_PAL_GB        0x03
#define R_PAL_AR        0x04
#define R_PAL_INDEX     0x05
#define   PAL_STORE     (1 << 8)
#define R_KEY_GB        0x24
#define R_KEY_R         0x25
#define R_ENC           0x48
#define   ENC_TRIGGER   (1 << 0)
#define R_GWIN(n)       (0x80 + (n) * 0x10)
#define GWINS           4
#define GOP_MAX_LINE    (8192 * 4)

#define BANK_SCL_GOP    0x121A
#define BANK_SCL_GOP2   0x123A
#define BANK_VENC_MFF   0x1687
#define MFF_WINDOWS     16

struct SstarGopState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    uint16_t regs[GOP_REGS];
    uint32_t palette[256];          /* ARGB */
    uint32_t index;
    SstarRiuState *riu;
};

static SstarGopState *gops[GOPS];

typedef struct Yuva {
    int y, u, v, a;
} Yuva;

static Yuva gop_yuva(uint32_t argb)
{
    int a = argb >> 24, r = (argb >> 16) & 0xFF;
    int g = (argb >> 8) & 0xFF, b = argb & 0xFF;

    return (Yuva) {
        .y = (77 * r + 150 * g + 29 * b + 128) >> 8,
        .u = CLAMP(((-43 * r - 85 * g + 128 * b + 128) >> 8) + 128, 0, 255),
        .v = CLAMP(((128 * r - 107 * g - 21 * b + 128) >> 8) + 128, 0, 255),
        .a = a,
    };
}

static uint32_t rgb_bits(uint32_t v, int rb, int gb, int bb)
{
    uint32_t b = v & ((1 << bb) - 1), g = (v >> bb) & ((1 << gb) - 1);
    uint32_t r = (v >> (bb + gb)) & ((1 << rb) - 1);

    r = (r << (8 - rb)) | (r >> (2 * rb - 8));
    g = (g << (8 - gb)) | (g >> (2 * gb - 8));
    b = (b << (8 - bb)) | (b >> (2 * bb - 8));
    return r << 16 | g << 8 | b;
}

static int gop_bpp(int format)
{
    static const uint8_t bpp[] = { 8, 4, 2, 16, 16, 16, 32 };

    return format < ARRAY_SIZE(bpp) ? bpp[format] : 0;
}

static uint32_t gop_pixel(SstarGopState *s, const uint16_t *win, int format,
                          const uint8_t *line, uint32_t x)
{
    bool pixel_alpha = win[0] & 2;
    uint32_t alpha = win[8] & 0xFF, v, key, c;
    int bpp = gop_bpp(format);

    switch (bpp) {
    case 32:
        v = ldl_le_p(line + x * 4);
        break;
    case 16:
        v = lduw_le_p(line + x * 2);
        break;
    default:
        v = (line[x * bpp / 8] >> (x * bpp % 8)) & ((1 << bpp) - 1);
        break;
    }
    switch (format) {
    case 3:
        c = key = rgb_bits(v, 5, 5, 5);
        alpha = pixel_alpha ? win[v & 0x8000 ? 9 : 8] & 0xFF : alpha;
        break;
    case 4:
        c = key = rgb_bits(v, 4, 4, 4);
        alpha = pixel_alpha ? (v >> 12) * 17 : alpha;
        break;
    case 5:
        c = key = rgb_bits(v, 5, 6, 5);
        alpha = pixel_alpha ? 0xFF : alpha;
        break;
    case 6:
        c = key = v & 0xFFFFFF;
        alpha = pixel_alpha ? v >> 24 : alpha;
        break;
    default:
        key = v * 0x010101;
        c = s->palette[(v + (((win[0] >> 8) & 0x3F) << bpp)) & 0xFF];
        alpha = pixel_alpha ? c >> 24 : alpha;
        break;
    }
    if (s->regs[R_CTRL] & CTRL_INVERT) {
        alpha = 0xFF - alpha;
    }
    if ((s->regs[R_CTRL] & CTRL_KEY) &&
        key == ((s->regs[R_KEY_R] & 0xFFu) << 16 | s->regs[R_KEY_GB])) {
        alpha = 0;
    }
    return alpha << 24 | (c & 0xFFFFFF);
}

static uint8_t blend(int under, int over, int alpha, int full)
{
    return (under * (full - alpha) + over + full / 2) / full;
}

static void gop_window(SstarGopState *s, const uint16_t *win,
                       const SstarNv12 *p)
{
    int format = (win[0] >> 4) & 0xF, bpp = gop_bpp(format), i;
    uint64_t base = ((uint64_t)win[2] << 16 | win[1]) << 4;
    uint32_t stride = (win[7] & 0x7FFF) << 4;
    uint32_t x0 = win[3], x1 = MIN(win[4], p->w - 1);
    uint32_t y0 = win[5], y1 = MIN(win[6], p->h - 1), x, y, bytes;
    g_autofree uint8_t *line = NULL;
    g_autofree int32_t *sum = NULL;

    if (!(win[0] & 1) || !bpp || !base || x0 > x1 || y0 > y1) {
        return;
    }
    bytes = DIV_ROUND_UP((x1 - x0 + 1) * bpp, 8);
    if (bytes > GOP_MAX_LINE) {
        return;
    }
    line = g_malloc(bytes);
    sum = g_new0(int32_t, (p->w / 2 + 1) * 3);
    for (y = y0; y <= y1; y++) {
        sstar_miu_rw_cpu(base + (uint64_t)(y - y0) * stride, line, bytes,
                         false);
        for (x = x0; x <= x1; x++) {
            Yuva c = gop_yuva(gop_pixel(s, win, format, line, x - x0));
            uint8_t *to = p->y + (size_t)y * p->y_stride + x;
            int32_t *t = sum + x / 2 * 3;

            *to = blend(*to, c.y * c.a, c.a, 255);
            t[0] += c.a;
            t[1] += c.a * c.u;
            t[2] += c.a * c.v;
        }
        if (!(y & 1) && y != y1) {
            continue;
        }
        for (x = x0 / 2; x <= x1 / 2 && x < p->w / 2 && y / 2 < p->h / 2;
             x++) {
            uint8_t *to = p->uv + (size_t)(y / 2) * p->uv_stride + x * 2;

            for (i = 0; i < 2; i++) {
                to[i] = blend(to[i], sum[x * 3 + 1 + i], sum[x * 3], 4 * 255);
            }
        }
        memset(sum, 0, (p->w / 2 + 1) * 3 * sizeof(*sum));
    }
}

static void gop_blend(SstarGopState *s, const SstarNv12 *p)
{
    int n;

    for (n = 0; n < GWINS; n++) {
        gop_window(s, &s->regs[R_GWIN(n)], p);
    }
}

static void put_yuv(const SstarNv12 *p, uint32_t x, uint32_t y,
                    const uint8_t *yuv)
{
    uint8_t *uv = p->uv + (size_t)(y / 2) * p->uv_stride + (x & ~1);

    p->y[(size_t)y * p->y_stride + x] = yuv[0];
    if (!((x | y) & 1) && x + 1 < p->w && y + 1 < p->h) {
        uv[0] = yuv[1];
        uv[1] = yuv[2];
    }
}

static const struct {
    uint32_t cover_bank, cover, bank, reg;
} scl_osd[] = {
    { 0x122D, 0x08, BANK_SCL_GOP, 0x60 },
    { 0x122D, 0x48, BANK_SCL_GOP, 0x64 },
    { 0x123D, 0x08, BANK_SCL_GOP2, 0x10 },
};

static bool scl_gop_on(SstarGopState *s, int port)
{
    return (sstar_riu_get(s->riu, scl_osd[port].bank, scl_osd[port].reg) & 1) &&
           (sstar_riu_get(s->riu, BANK_SCL_GOP, 0x6C) & 3) == port;
}

bool sstar_gop_scl_on(int port)
{
    SstarGopState *s = gops[GOP_SCL];
    int n;

    if (!s || port >= ARRAY_SIZE(scl_osd)) {
        return false;
    }
    for (n = 0; n < 4; n++) {
        if (sstar_riu_get(s->riu, scl_osd[port].cover_bank,
                          scl_osd[port].cover + n * 8) & 1) {
            return true;
        }
    }
    return scl_gop_on(s, port);
}

void sstar_gop_scl(int port, const SstarNv12 *p)
{
    SstarGopState *s = gops[GOP_SCL];
    uint16_t r[7];
    uint32_t x, y;
    int n, i;

    if (!s || port >= ARRAY_SIZE(scl_osd)) {
        return;
    }
    for (n = 0; n < 4; n++) {
        for (i = 0; i < ARRAY_SIZE(r); i++) {
            r[i] = sstar_riu_get(s->riu, scl_osd[port].cover_bank,
                                 scl_osd[port].cover + n * 8 + i);
        }
        if (r[0] & 1) {
            const uint8_t yuv[] = { r[5] >> 8, r[6], r[5] };

            for (y = r[3] & 0x1FFF; y < MIN(r[4] & 0x1FFF, p->h); y++) {
                for (x = r[1] & 0x1FFF; x < MIN(r[2] & 0x1FFF, p->w); x++) {
                    put_yuv(p, x, y, yuv);
                }
            }
        }
    }
    if (scl_gop_on(s, port)) {
        gop_blend(s, p);
    }
}

/* Twice the area to the right of the edge a -> b, >= 0 inside a quad */
static int64_t edge(const int16_t *a, const int16_t *b, int x, int y)
{
    return (int64_t)(b[0] - a[0]) * (y - a[1]) -
           (int64_t)(b[1] - a[1]) * (x - a[0]);
}

static bool quad_has(const int16_t q[4][2], int x, int y)
{
    int i;

    for (i = 0; i < 4; i++) {
        if (edge(q[i], q[(i + 1) & 3], x, y) < 0) {
            return false;
        }
    }
    return true;
}

static void venc_window(const uint8_t *w, bool filled, int border,
                        const uint8_t *yuv, const SstarNv12 *p)
{
    static const uint8_t corner[] = { 0x0C, 0x04, 0x00, 0x08 };
    bool rect = !lduw_le_p(w + 0x14) && !lduw_le_p(w + 0x16);
    int16_t q[4][2];
    int x, y, i, x0 = INT_MAX, x1 = 0, y0 = INT_MAX, y1 = 0;

    for (i = 0; i < 4; i++) {
        q[i][0] = ldsw_le_p(w + corner[i]);
        q[i][1] = ldsw_le_p(w + corner[i] + 2);
        x0 = MIN(x0, q[i][0]);
        x1 = MAX(x1, q[i][0]);
        y0 = MIN(y0, q[i][1]);
        y1 = MAX(y1, q[i][1]);
    }
    if (rect) {
        x0 = lduw_le_p(w + 0x18);
        y0 = lduw_le_p(w + 0x1A);
        x1 = lduw_le_p(w + 0x1C);
        y1 = lduw_le_p(w + 0x1E);
    }
    for (y = MAX(y0, 0); y <= y1 && y < (int)p->h; y++) {
        for (x = MAX(x0, 0); x <= x1 && x < (int)p->w; x++) {
            if (!rect && !quad_has(q, x, y)) {
                continue;
            }
            if (filled || !rect || x - x0 < border || x1 - x < border ||
                y - y0 < border || y1 - y < border) {
                put_yuv(p, x, y, yuv);
            }
        }
    }
}

static void venc_covers(SstarRiuState *riu, const SstarNv12 *p)
{
    uint16_t ctrl = sstar_riu_get(riu, BANK_VENC_MFF, 0x08);
    uint16_t filled = sstar_riu_get(riu, BANK_VENC_MFF, 0x09);
    uint64_t at = ((uint64_t)sstar_riu_get(riu, BANK_VENC_MFF, 0x37) << 16 |
                   sstar_riu_get(riu, BANK_VENC_MFF, 0x36)) << 4;
    uint8_t w[32];
    int n;

    if (!(ctrl & 1)) {
        return;
    }
    if (!(ctrl & 0x10) || !at) {
        qemu_log_mask(LOG_UNIMP, "sstar-gop: encoder covers without a window "
                      "buffer\n");
        return;
    }
    for (n = 0; n < MIN(ctrl >> 8, MFF_WINDOWS); n++) {
        int shift = n % 4 * 4;
        int c = sstar_riu_get(riu, BANK_VENC_MFF, 0x20 + n / 4) >> shift & 15;
        int border = (sstar_riu_get(riu, BANK_VENC_MFF, 0x10 + n / 4) >>
                      shift & 15) + 1;
        uint16_t uy = sstar_riu_get(riu, BANK_VENC_MFF, 0x50 + 2 * c);
        const uint8_t yuv[] = {
            uy, uy >> 8, sstar_riu_get(riu, BANK_VENC_MFF, 0x51 + 2 * c),
        };

        sstar_miu_rw_cpu(at + n * sizeof(w), w, sizeof(w), false);
        venc_window(w, filled & (1 << n), border, yuv, p);
    }
}

void sstar_gop_venc(const SstarNv12 *p)
{
    SstarGopState *s = gops[GOP_VENC];

    if (!s) {
        return;
    }
    venc_covers(s->riu, p);
    if ((s->regs[R_ENC] & ENC_TRIGGER)) {
        s->regs[R_ENC] &= ~ENC_TRIGGER;
        gop_blend(s, p);
    }
}

void sstar_gop_run_list(uint64_t start, uint64_t end)
{
    uint32_t cmd[2];

    if (!start || end <= start || end - start > 0x10000) {
        return;
    }
    for (; start < end; start += sizeof(cmd)) {
        uint32_t lo, hi;
        uint16_t mask, v;
        hwaddr a;

        sstar_miu_rw_cpu(start, cmd, sizeof(cmd), false);
        lo = le32_to_cpu(cmd[0]);
        hi = le32_to_cpu(cmd[1]);
        a = SSTAR_RIU_BASE + (hwaddr)(hi & 0xFFFFFF) * 4;
        if ((hi >> 24) != 0x10 || a >= SSTAR_RIU_BASE + SSTAR_RIU_SIZE) {
            continue;
        }
        mask = (lo & 0xFFFF) == 0xFFFF ? 0xFFFF : ~lo;
        v = mask == 0xFFFF ? 0 : address_space_lduw_le(&address_space_memory,
                a, MEMTXATTRS_UNSPECIFIED, NULL);
        address_space_stw_le(&address_space_memory, a,
                             (v & ~mask) | ((lo >> 16) & mask),
                             MEMTXATTRS_UNSPECIFIED, NULL);
    }
}

static uint64_t gop_read(void *opaque, hwaddr off, unsigned size)
{
    SstarGopState *s = opaque;
    uint16_t v = s->regs[off >> 2];

    if (off & 2) {
        return 0;
    }
    return off & 1 ? v >> 8 : size == 1 ? v & 0xFF : v;
}

static void gop_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    SstarGopState *s = opaque;
    uint32_t r = off >> 2;
    uint16_t *reg = &s->regs[r], old = *reg;

    if (off & 2) {
        return;
    }
    if (size == 1) {
        *reg = off & 1 ? (old & 0xFF) | (val & 0xFF) << 8
                       : (old & 0xFF00) | (val & 0xFF);
    } else {
        *reg = val;
    }
    if (r == R_PAL_INDEX && (*reg & ~old & PAL_STORE)) {
        s->palette[*reg & 0xFF] = (uint32_t)(s->regs[R_PAL_AR] >> 8) << 24 |
                                  (s->regs[R_PAL_AR] & 0xFF) << 16 |
                                  s->regs[R_PAL_GB];
    }
}

static const MemoryRegionOps gop_ops = {
    .read = gop_read,
    .write = gop_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void gop_reset(DeviceState *dev)
{
    SstarGopState *s = SSTAR_GOP(dev);

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->palette, 0, sizeof(s->palette));
}

static void gop_realize(DeviceState *dev, Error **errp)
{
    SstarGopState *s = SSTAR_GOP(dev);

    if (s->index >= GOPS || !s->riu) {
        error_setg(errp, "sstar-gop: index is 0 or 1 and riu is required");
        return;
    }
    gops[s->index] = s;
}

static void gop_init(Object *obj)
{
    SstarGopState *s = SSTAR_GOP(obj);

    memory_region_init_io(&s->iomem, obj, &gop_ops, s, TYPE_SSTAR_GOP,
                          GOP_REGS * 4);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
}

static const VMStateDescription gop_vmstate = {
    .name = TYPE_SSTAR_GOP,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_ARRAY(regs, SstarGopState, GOP_REGS),
        VMSTATE_UINT32_ARRAY(palette, SstarGopState, 256),
        VMSTATE_END_OF_LIST()
    },
};

static const Property gop_props[] = {
    DEFINE_PROP_UINT32("index", SstarGopState, index, GOP_SCL),
    DEFINE_PROP_LINK("riu", SstarGopState, riu, TYPE_SSTAR_RIU,
                     SstarRiuState *),
};

static void gop_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    device_class_set_legacy_reset(dc, gop_reset);
    device_class_set_props(dc, gop_props);
    dc->realize = gop_realize;
    dc->vmsd = &gop_vmstate;
}

static const TypeInfo gop_info = {
    .name = TYPE_SSTAR_GOP,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SstarGopState),
    .instance_init = gop_init,
    .class_init = gop_class_init,
};

static void gop_register(void)
{
    type_register_static(&gop_info);
}

type_init(gop_register)
