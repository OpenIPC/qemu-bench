/*
 * SigmaStar infinity6e DIVP (the vendor's "DIP"): a memory to memory scaler,
 * cropper and colour converter, one job at a time.
 *
 * Read from the symbols of a stock camera's mhal.ko (HAL_XC_DIP_*), checked
 * against the registers it writes.  Bank 0x123B, this device:
 *
 *   reg 0x01 [5:4]     output format: 0 YUYV, 1 RGB565, 2 ARGB, 3 NV12
 *   reg 0x02           bit 14 swap U and V, bit 15 Y and C, on the output
 *   reg 0x0A           interrupt flags, bit 0 the frame's end
 *   reg 0x0B           bit 9 mirror, bit 10 flip
 *   reg 0x10/0x11      output Y (or packed) address, 16-byte units
 *   reg 0x20/0x21      output C address
 *   reg 0x1F 0x2F 0x3F output width, height and pitch in pixels
 *   reg 0x27 0x37 0x74 input width, height and pitch in pixels
 *   reg 0x58, 0x68     interrupt mask (1 masked): the CPU's, the CMDQ's
 *   reg 0x59, 0x69     clear, likewise
 *   reg 0x78/0x79      input Y (or packed) address
 *   reg 0x7A/0x7B      input C address
 *   reg 0x7C           bit 15 start; bit 0 swap Y and C, bit 1 R and B,
 *                      bit 2 U and V, on the input
 *   reg 0x7D [7:6]     input format, as the output's
 *   reg 0x7E           bit 13 swap R and B on the output
 *
 * Bank 0x123A, in the RIU's storage: reg 0x10 bit 15 rotates, reg 0x60 bits
 * 0-1 crop the input to columns 0x61-0x62 and rows 0x63-0x64, counted from 1
 * with the last included.  Bank 0x123C has the scaler's ratios, which follow
 * from the sizes and are not read.
 *
 * Addresses are the CPU's, DRAM at 0x20000000.
 *
 * Scaling is nearest neighbour, colour is BT.601 limited range [assumed: the
 * driver loads no matrix], and a job takes a fixed time.  Not modelled:
 * rotation, the filters, and the UYVY/RGB dithering bits.  INT_IRQ_DIP.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/irq.h"
#include "hw/misc/sstar-riu.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_SSTAR_I6E_DIVP "sstar-i6e-divp"
OBJECT_DECLARE_SIMPLE_TYPE(SstarI6eDivpState, SSTAR_I6E_DIVP)

#define DIVP_REGS       0x80
#define BANK_TOP        0x123A

#define R_OUT_FMT       0x01
#define R_OUT_SWAP      0x02
#define R_FLAG          0x0A
#define R_MIRROR        0x0B
#define R_OUT_Y         0x10
#define R_OUT_C         0x20
#define R_OUT_W         0x1F
#define R_OUT_H         0x2F
#define R_OUT_PITCH     0x3F
#define R_IN_W          0x27
#define R_IN_H          0x37
#define R_IN_PITCH      0x74
#define R_MASK          0x58
#define R_CLEAR         0x59
#define R_MASK_CMDQ     0x68
#define R_CLEAR_CMDQ    0x69
#define R_IN_Y          0x78
#define R_IN_C          0x7A
#define R_START         0x7C
#define R_IN_FMT        0x7D
#define R_OUT_SWAP2     0x7E

#define T_ROTATE        0x10
#define T_CROP          0x60

#define START           0x8000
#define FLAG_DONE       0x0001
#define DIVP_MAX_DIM    4096
#define DIVP_JOB_NS     (2 * SCALE_MS)

enum { FMT_YUYV, FMT_RGB565, FMT_ARGB, FMT_NV12 };

typedef struct DivpPic {
    int fmt, w, h, pitch;       /* pitch in pixels */
    uint64_t y, c;
    bool swap_uv, swap_yc, swap_rb;
} DivpPic;

struct SstarI6eDivpState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer timer;
    SstarRiuState *riu;
    uint16_t regs[DIVP_REGS];
    bool trace;
    uint32_t jobs;
};

static void divp_update_irq(SstarI6eDivpState *s)
{
    qemu_set_irq(s->irq, !!(s->regs[R_FLAG] & ~s->regs[R_MASK] & 0xFF));
}

static uint64_t divp_addr(SstarI6eDivpState *s, int reg)
{
    return ((uint64_t)(s->regs[reg + 1] & 0x7FF) << 16 | s->regs[reg]) << 4;
}

static int divp_bpp(int fmt)
{
    return fmt == FMT_NV12 ? 1 : fmt == FMT_ARGB ? 4 : 2;
}

static uint8_t clip8(int v)
{
    return v < 0 ? 0 : v > 255 ? 255 : v;
}

static void yuv_to_rgb(uint8_t *p)
{
    int y = 298 * (p[0] - 16), u = p[1] - 128, v = p[2] - 128;

    p[0] = clip8((y + 409 * v + 128) >> 8);
    p[1] = clip8((y - 100 * u - 208 * v + 128) >> 8);
    p[2] = clip8((y + 516 * u + 128) >> 8);
}

static void rgb_to_yuv(uint8_t *p)
{
    int r = p[0], g = p[1], b = p[2];

    p[0] = ((66 * r + 129 * g + 25 * b + 128) >> 8) + 16;
    p[1] = ((-38 * r - 74 * g + 112 * b + 128) >> 8) + 128;
    p[2] = ((112 * r - 94 * g - 18 * b + 128) >> 8) + 128;
}

/* Pixel @x of the row in @l (and @c, NV12's chroma): YUV or RGB, as stored */
static void divp_get(const DivpPic *in, const uint8_t *l, const uint8_t *c,
                     int x, uint8_t *p)
{
    const uint8_t *q;
    uint16_t v;

    switch (in->fmt) {
    case FMT_NV12:
        p[0] = l[x];
        p[1 + in->swap_uv] = c[x & ~1];
        p[2 - in->swap_uv] = c[x | 1];
        break;
    case FMT_YUYV:
        q = l + (x & ~1) * 2;
        p[0] = q[(x & 1) * 2 + in->swap_yc];
        p[1 + in->swap_uv] = q[1 - in->swap_yc];
        p[2 - in->swap_uv] = q[3 - in->swap_yc];
        break;
    case FMT_RGB565:
        v = lduw_le_p(l + x * 2);
        p[in->swap_rb ? 2 : 0] = (v >> 11) << 3;
        p[1] = ((v >> 5) & 0x3F) << 2;
        p[in->swap_rb ? 0 : 2] = (v & 0x1F) << 3;
        break;
    default:                    /* ARGB8888: B, G, R, A in memory */
        q = l + x * 4;
        p[0] = q[in->swap_rb ? 0 : 2];
        p[1] = q[1];
        p[2] = q[in->swap_rb ? 2 : 0];
        break;
    }
}

static void divp_set(const DivpPic *out, uint8_t *l, uint8_t *c, int x,
                     const uint8_t *p)
{
    uint8_t *q;

    switch (out->fmt) {
    case FMT_NV12:
        l[x] = p[0];
        if (!(x & 1)) {
            c[x + out->swap_uv] = p[1];
            c[x + 1 - out->swap_uv] = p[2];
        }
        break;
    case FMT_YUYV:
        q = l + (x & ~1) * 2;
        q[(x & 1) * 2 + out->swap_yc] = p[0];
        if (!(x & 1)) {
            q[(out->swap_uv ? 3 : 1) - out->swap_yc] = p[1];
            q[(out->swap_uv ? 1 : 3) - out->swap_yc] = p[2];
        }
        break;
    case FMT_RGB565:
        stw_le_p(l + x * 2, (p[out->swap_rb ? 2 : 0] >> 3) << 11 |
                            (p[1] >> 2) << 5 |
                            p[out->swap_rb ? 0 : 2] >> 3);
        break;
    default:
        q = l + x * 4;
        q[out->swap_rb ? 2 : 0] = p[2];
        q[1] = p[1];
        q[out->swap_rb ? 0 : 2] = p[0];
        q[3] = 0xFF;
        break;
    }
}

static bool divp_ok(const DivpPic *p)
{
    /* chroma is moved in pairs: an odd NV12 row takes a byte more */
    int row = p->fmt == FMT_NV12 ? (p->w + 1) & ~1 : p->w;

    return p->w >= 2 && p->h >= 2 && p->w <= DIVP_MAX_DIM &&
           p->h <= DIVP_MAX_DIM && p->pitch >= row && p->y &&
           (p->fmt != FMT_NV12 || p->c);
}

static void divp_run(SstarI6eDivpState *s)
{
    uint16_t crop = sstar_riu_get(s->riu, BANK_TOP, T_CROP);
    uint16_t ctl = s->regs[R_START];
    bool mirror = s->regs[R_MIRROR] & 0x0200;
    bool flip = s->regs[R_MIRROR] & 0x0400;
    DivpPic in = {
        .fmt = (s->regs[R_IN_FMT] >> 6) & 3,
        .w = s->regs[R_IN_W] & 0xFFF, .h = s->regs[R_IN_H] & 0xFFF,
        .pitch = s->regs[R_IN_PITCH] & 0x1FFF,
        .y = divp_addr(s, R_IN_Y), .c = divp_addr(s, R_IN_C),
        .swap_yc = ctl & 1, .swap_rb = ctl & 2, .swap_uv = ctl & 4,
    };
    DivpPic out = {
        .fmt = (s->regs[R_OUT_FMT] >> 4) & 3,
        .w = s->regs[R_OUT_W] & 0xFFF, .h = s->regs[R_OUT_H] & 0xFFF,
        .pitch = s->regs[R_OUT_PITCH] & 0xFFF,
        .y = divp_addr(s, R_OUT_Y), .c = divp_addr(s, R_OUT_C),
        .swap_yc = s->regs[R_OUT_SWAP] & 0x8000,
        .swap_uv = s->regs[R_OUT_SWAP] & 0x4000,
        .swap_rb = s->regs[R_OUT_SWAP2] & 0x2000,
    };
    int cx = 0, cy = 0, cw = in.w, ch = in.h;
    bool in_yuv = in.fmt == FMT_NV12 || in.fmt == FMT_YUYV;
    bool out_yuv = out.fmt == FMT_NV12 || out.fmt == FMT_YUYV;
    g_autofree uint8_t *il = NULL, *ic = NULL, *ol = NULL, *oc = NULL;
    int ibpp = divp_bpp(in.fmt), obpp = divp_bpp(out.fmt);
    g_autofree uint16_t *map = NULL;
    int have_l = -1, have_c = -1;
    bool plain;
    int x, y;

    if (s->trace) {
        qemu_log("sstar-i6e-divp: job %u fmt %d %dx%d/%d 0x%" PRIx64 " 0x%"
                 PRIx64 " -> fmt %d %dx%d/%d 0x%" PRIx64 " 0x%" PRIx64
                 " crop %x\n", s->jobs, in.fmt, in.w, in.h, in.pitch, in.y,
                 in.c, out.fmt, out.w, out.h, out.pitch, out.y, out.c, crop);
    }
    s->jobs++;
    if (sstar_riu_get(s->riu, BANK_TOP, T_ROTATE) & 0x8000) {
        qemu_log_mask(LOG_UNIMP, "sstar-i6e-divp: rotation\n");
        return;
    }
    if (!divp_ok(&in) || !divp_ok(&out)) {
        qemu_log_mask(LOG_GUEST_ERROR, "sstar-i6e-divp: bad job %dx%d/%d to "
                      "%dx%d/%d\n", in.w, in.h, in.pitch, out.w, out.h,
                      out.pitch);
        return;
    }
    if (crop & 3) {
        int x1 = sstar_riu_get(s->riu, BANK_TOP, T_CROP + 2);
        int y1 = sstar_riu_get(s->riu, BANK_TOP, T_CROP + 4);

        cx = sstar_riu_get(s->riu, BANK_TOP, T_CROP + 1) - 1;
        cy = sstar_riu_get(s->riu, BANK_TOP, T_CROP + 3) - 1;
        cw = x1 - cx;
        ch = y1 - cy;
        if (cx < 0 || cy < 0 || cw < 2 || ch < 2 || x1 > in.w || y1 > in.h) {
            qemu_log_mask(LOG_GUEST_ERROR, "sstar-i6e-divp: bad crop\n");
            return;
        }
    }

    /* zeroed: an odd YUYV row's last chroma is past what is read */
    il = g_malloc0(DIVP_MAX_DIM * 4);
    ic = g_malloc(DIVP_MAX_DIM + 2);
    ol = g_malloc(DIVP_MAX_DIM * 4);
    oc = g_malloc(DIVP_MAX_DIM + 2);
    map = g_new(uint16_t, out.w);
    for (x = 0; x < out.w; x++) {
        map[x] = cx + (int64_t)(mirror ? out.w - 1 - x : x) * cw / out.w;
    }
    /* a 4K stream goes through here as a copy, 25 times a second */
    plain = in.fmt == out.fmt && cw == out.w && !mirror && !(cx & 1) &&
            in.swap_uv == out.swap_uv && in.swap_yc == out.swap_yc &&
            in.swap_rb == out.swap_rb;

    for (y = 0; y < out.h; y++) {
        int sy = cy + (int64_t)(flip ? out.h - 1 - y : y) * ch / out.h;
        bool chroma = out.fmt == FMT_NV12 && !(y & 1);

        if (sy != have_l) {
            sstar_miu_rw_cpu(in.y + (uint64_t)sy * in.pitch * ibpp, il,
                         in.w * ibpp, false);
            have_l = sy;
        }
        if (in.fmt == FMT_NV12 && sy / 2 != have_c) {
            sstar_miu_rw_cpu(in.c + (uint64_t)(sy / 2) * in.pitch, ic,
                         (in.w + 1) & ~1, false);
            have_c = sy / 2;
        }
        if (plain) {
            sstar_miu_rw_cpu(out.y + (uint64_t)y * out.pitch * obpp,
                         il + cx * ibpp, out.w * obpp, true);
            if (chroma) {
                sstar_miu_rw_cpu(out.c + (uint64_t)(y / 2) * out.pitch, ic + cx,
                             (out.w + 1) & ~1, true);
            }
            continue;
        }
        for (x = 0; x < out.w; x++) {
            uint8_t p[3];

            divp_get(&in, il, ic, map[x], p);
            if (in_yuv && !out_yuv) {
                yuv_to_rgb(p);
            } else if (!in_yuv && out_yuv) {
                rgb_to_yuv(p);
            }
            divp_set(&out, ol, oc, x, p);
        }
        sstar_miu_rw_cpu(out.y + (uint64_t)y * out.pitch * obpp, ol,
                         out.w * obpp, true);
        if (chroma) {
            sstar_miu_rw_cpu(out.c + (uint64_t)(y / 2) * out.pitch, oc,
                         (out.w + 1) & ~1, true);
        }
    }
}

static void divp_done(void *opaque)
{
    SstarI6eDivpState *s = opaque;

    divp_run(s);
    s->regs[R_START] &= ~START;
    s->regs[R_FLAG] |= FLAG_DONE;
    divp_update_irq(s);
}

static uint64_t divp_read(void *opaque, hwaddr off, unsigned size)
{
    SstarI6eDivpState *s = opaque;
    uint16_t v;

    if ((off & 3) >= 2) {
        return 0;
    }
    v = s->regs[(off >> 2) & (DIVP_REGS - 1)];
    if (off & 1) {
        return v >> 8;
    }
    return size == 1 ? (v & 0xFF) : v;
}

static void divp_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    SstarI6eDivpState *s = opaque;
    int r = (off >> 2) & (DIVP_REGS - 1);
    uint16_t mask = 0xFFFF, v = val;

    if ((off & 3) >= 2) {
        return;
    }
    if (size == 1) {
        mask = off & 1 ? 0xFF00 : 0x00FF;
        v = off & 1 ? (val & 0xFF) << 8 : val & 0xFF;
    }
    if (r == R_FLAG) {
        return;
    }
    s->regs[r] = (s->regs[r] & ~mask) | (v & mask);
    switch (r) {
    case R_CLEAR:
    case R_CLEAR_CMDQ:
        s->regs[R_FLAG] &= ~(v & mask);
        s->regs[r] = 0;
        divp_update_irq(s);
        break;
    case R_MASK:
    case R_MASK_CMDQ:
        divp_update_irq(s);
        break;
    case R_START:
        if ((v & mask & START) && !timer_pending(&s->timer)) {
            timer_mod(&s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      DIVP_JOB_NS);
        }
        break;
    }
}

static const MemoryRegionOps divp_ops = {
    .read = divp_read,
    .write = divp_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 1,
    .impl.max_access_size = 2,
};

static void divp_reset(DeviceState *dev)
{
    SstarI6eDivpState *s = SSTAR_I6E_DIVP(dev);

    timer_del(&s->timer);
    memset(s->regs, 0, sizeof(s->regs));
    s->regs[R_MASK] = 0xFF;
    s->regs[R_MASK_CMDQ] = 0xFF;
    s->jobs = 0;
    qemu_set_irq(s->irq, 0);
}

static void divp_init(Object *obj)
{
    SstarI6eDivpState *s = SSTAR_I6E_DIVP(obj);

    timer_init_ns(&s->timer, QEMU_CLOCK_VIRTUAL, divp_done, s);
    memory_region_init_io(&s->iomem, obj, &divp_ops, s, TYPE_SSTAR_I6E_DIVP,
                          DIVP_REGS * 4);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static const VMStateDescription vmstate_divp = {
    .name = TYPE_SSTAR_I6E_DIVP,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_ARRAY(regs, SstarI6eDivpState, DIVP_REGS),
        VMSTATE_TIMER(timer, SstarI6eDivpState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property divp_props[] = {
    DEFINE_PROP_LINK("riu", SstarI6eDivpState, riu, TYPE_SSTAR_RIU,
                     SstarRiuState *),
    DEFINE_PROP_BOOL("trace", SstarI6eDivpState, trace, false),
};

static void divp_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    device_class_set_legacy_reset(dc, divp_reset);
    device_class_set_props(dc, divp_props);
    dc->vmsd = &vmstate_divp;
}

static const TypeInfo divp_info = {
    .name = TYPE_SSTAR_I6E_DIVP,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SstarI6eDivpState),
    .instance_init = divp_init,
    .class_init = divp_class_init,
};

static void divp_register(void)
{
    type_register_static(&divp_info);
}

type_init(divp_register)
