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
 *                      infinity6b0 ("i6b0", a stock MC-J10's mhal.ko):
 *                      0x08, 0x28 and 0x09, 0x29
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
 * Ifado ("ifado", hal_scl_dip.c) has the same block as its scaler's port 2:
 *
 *   - bank 0x123A r7C bit 15 takes the ISP's stream in place of memory;
 *   - an output needs bank 0x123A r33 bit 0 with it, which its end clears;
 *   - the interrupt groups have a flag each, 0x5A and 0x6A, and the CMDQ's
 *     is line DIP_TRIG;
 *   - reg 0x1F is the width in whole 16 pixels, 0x123C r24/r25 the picture's;
 *   - a mirror turns the chroma pairs too, which its driver undoes with the
 *     U/V swap;
 *   - the port's GOP is on its output.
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
#include "hw/misc/sstar-gop.h"
#include "hw/misc/sstar-i6e-divp.h"
#include "hw/misc/sstar-riu.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_SSTAR_I6E_DIVP "sstar-i6e-divp"
OBJECT_DECLARE_SIMPLE_TYPE(SstarI6eDivpState, SSTAR_I6E_DIVP)

#define DIVP_REGS       0x80
#define BANK_TOP        0x123A
#define BANK_REGS       0x123B
#define BANK_SCALER     0x123C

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
/* the CPU's mask, the CMDQ's, and the clear after each: "i6b0" moves them */
#define R_MASK(s)       ((s)->i6b0 ? 0x08 : 0x58)
#define R_CLEAR(s)      (R_MASK(s) + 1)
#define R_MASK_CMDQ(s)  ((s)->i6b0 ? 0x28 : 0x68)
#define R_CLEAR_CMDQ(s) (R_MASK_CMDQ(s) + 1)
#define R_FLAG_CPU      0x5A        /* Ifado */
#define R_FLAG_CMDQ     0x6A        /* Ifado */
#define R_IN_Y          0x78
#define R_IN_C          0x7A
#define R_START         0x7C
#define R_IN_FMT        0x7D
#define R_OUT_SWAP2     0x7E

#define T_ROTATE        0x10
#define T_CROP          0x60
#define T_WRITE         0x33        /* Ifado: bit 0 arms the output */
#define T_SOURCE        0x7C        /* Ifado: bit 15 the ISP, not memory */
#define SCALER_OUT      0x24

#define BUS_DIP         17
#define GOP_PORT        2

#define START           0x8000
#define FLAG_DONE       0x0001
#define DIVP_MAX_DIM    4096
#define DIVP_JOB_NS     (2 * SCALE_MS)

enum { FMT_YUYV, FMT_RGB565, FMT_ARGB, FMT_NV12 };

typedef struct DivpPic {
    int fmt, w, h, pitch;       /* pitch in pixels */
    uint64_t y, c;
    bool swap_uv, swap_yc, swap_rb;
    uint8_t *host_y, *host_c;   /* in place of y and c */
} DivpPic;

typedef struct DivpJob {
    uint16_t regs[DIVP_REGS];
    uint16_t crop[5];
    uint16_t out_w, out_h;
} DivpJob;

struct SstarI6eDivpState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer timer;
    SstarRiuState *riu;
    uint16_t regs[DIVP_REGS];
    bool trace;
    bool ifado;
    uint32_t jobs;
    bool i6b0;
    DivpJob stream;
};

static SstarI6eDivpState *divp_state;

static void divp_update_irq(SstarI6eDivpState *s)
{
    int flag = s->ifado ? R_FLAG_CPU : R_FLAG;

    qemu_set_irq(s->irq, !!(s->regs[flag] & ~s->regs[R_MASK(s)] & 0xFF));
    if (s->ifado) {
        sstar_cmdq_set_bus(BUS_DIP, s->regs[R_FLAG_CMDQ] &
                                    ~s->regs[R_MASK_CMDQ(s)] & 0xFF);
    }
}

static uint64_t divp_addr(const uint16_t *regs, int reg)
{
    return ((uint64_t)(regs[reg + 1] & 0x7FF) << 16 | regs[reg]) << 4;
}

static int divp_bpp(int fmt)
{
    return fmt == FMT_NV12 ? 1 : fmt == FMT_ARGB ? 4 : 2;
}

static uint8_t clip8(int v)
{
    return v < 0 ? 0 : v > 255 ? 255 : v;
}

void sstar_yuv_to_rgb(uint8_t *p)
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
           p->h <= DIVP_MAX_DIM && p->pitch >= row && (p->host_y ||
           (p->y && (p->fmt != FMT_NV12 || p->c)));
}

static void divp_row(const DivpPic *p, bool chroma, int row, uint8_t *buf,
                     int len, bool write)
{
    uint64_t at = (uint64_t)row * p->pitch * (chroma ? 1 : divp_bpp(p->fmt));
    uint8_t *host = chroma ? p->host_c : p->host_y;

    if (!host) {
        sstar_miu_rw_cpu((chroma ? p->c : p->y) + at, buf, len, write);
    } else if (write) {
        memcpy(host + at, buf, len);
    } else {
        memcpy(buf, host + at, len);
    }
}

/* @c: the part of @in to take, in a stream that @in stands for */
static void divp_convert(const DivpPic *in, const DivpPic *out,
                         const SstarSclCrop *c, bool mirror, bool flip)
{
    bool in_yuv = in->fmt == FMT_NV12 || in->fmt == FMT_YUYV;
    bool out_yuv = out->fmt == FMT_NV12 || out->fmt == FMT_YUYV;
    /* zeroed: an odd YUYV row's last chroma is past what is read */
    g_autofree uint8_t *il = g_malloc0(DIVP_MAX_DIM * 4);
    g_autofree uint8_t *ic = g_malloc(DIVP_MAX_DIM + 2);
    g_autofree uint8_t *ol = g_malloc(DIVP_MAX_DIM * 4);
    g_autofree uint8_t *oc = g_malloc(DIVP_MAX_DIM + 2);
    g_autofree uint16_t *map = g_new(uint16_t, out->w);
    int ibpp = divp_bpp(in->fmt), obpp = divp_bpp(out->fmt);
    int have_l = -1, have_c = -1;
    bool plain;
    int x, y;

    for (x = 0; x < out->w; x++) {
        map[x] = ((int64_t)c->x * out->w +
                  (int64_t)(mirror ? out->w - 1 - x : x) * c->cw) *
                 in->w / ((int64_t)out->w * c->w);
    }
    /* a 4K stream goes through here as a copy, 25 times a second */
    plain = in->fmt == out->fmt && c->w == in->w && c->cw == out->w &&
            !mirror && !(c->x & 1) && in->swap_uv == out->swap_uv &&
            in->swap_yc == out->swap_yc && in->swap_rb == out->swap_rb;

    for (y = 0; y < out->h; y++) {
        int sy = ((int64_t)c->y * out->h +
                  (int64_t)(flip ? out->h - 1 - y : y) * c->ch) *
                 in->h / ((int64_t)out->h * c->h);
        bool chroma = out->fmt == FMT_NV12 && !(y & 1);

        if (sy != have_l) {
            divp_row(in, false, sy, il, in->w * ibpp, false);
            have_l = sy;
        }
        if (in->fmt == FMT_NV12 && sy / 2 != have_c) {
            divp_row(in, true, sy / 2, ic, (in->w + 1) & ~1, false);
            have_c = sy / 2;
        }
        if (plain) {
            divp_row(out, false, y, il + c->x * ibpp, out->w * obpp, true);
            if (chroma) {
                divp_row(out, true, y / 2, ic + c->x, (out->w + 1) & ~1, true);
            }
            continue;
        }
        for (x = 0; x < out->w; x++) {
            uint8_t p[3];

            divp_get(in, il, ic, map[x], p);
            if (in_yuv && !out_yuv) {
                sstar_yuv_to_rgb(p);
            } else if (!in_yuv && out_yuv) {
                rgb_to_yuv(p);
            }
            divp_set(out, ol, oc, x, p);
        }
        divp_row(out, false, y, ol, out->w * obpp, true);
        if (chroma) {
            divp_row(out, true, y / 2, oc, (out->w + 1) & ~1, true);
        }
    }
}

static void divp_job(SstarI6eDivpState *s, DivpJob *j)
{
    int i;

    memcpy(j->regs, s->regs, sizeof(j->regs));
    for (i = 0; i < ARRAY_SIZE(j->crop); i++) {
        j->crop[i] = sstar_riu_get(s->riu, BANK_TOP, T_CROP + i);
    }
    j->out_w = s->regs[R_OUT_W] & 0xFFF;
    j->out_h = s->regs[R_OUT_H] & 0xFFF;
    if (s->ifado) {
        int w = sstar_riu_get(s->riu, BANK_SCALER, SCALER_OUT) & 0x1FFF;

        if (w && w < j->out_w) {
            j->out_w = w;
        }
    }
}

/* @picture stands for a stream cropped to @stream; NULL to read memory */
static void divp_run(SstarI6eDivpState *s, const DivpJob *j,
                     const DivpPic *picture, const SstarSclCrop *stream)
{
    const uint16_t *r = j->regs;
    uint16_t ctl = r[R_START];
    bool mirror = r[R_MIRROR] & 0x0200;
    bool flip = r[R_MIRROR] & 0x0400;
    DivpPic in = {
        .fmt = (r[R_IN_FMT] >> 6) & 3,
        .w = r[R_IN_W] & 0xFFF, .h = r[R_IN_H] & 0xFFF,
        .pitch = r[R_IN_PITCH] & 0x1FFF,
        .y = divp_addr(r, R_IN_Y), .c = divp_addr(r, R_IN_C),
        .swap_yc = ctl & 1, .swap_rb = ctl & 2, .swap_uv = ctl & 4,
    };
    DivpPic out = {
        .fmt = (r[R_OUT_FMT] >> 4) & 3,
        .w = j->out_w, .h = j->out_h,
        .pitch = r[R_OUT_PITCH] & 0xFFF,
        .y = divp_addr(r, R_OUT_Y), .c = divp_addr(r, R_OUT_C),
        .swap_yc = r[R_OUT_SWAP] & 0x8000,
        .swap_uv = r[R_OUT_SWAP] & 0x4000,
        .swap_rb = r[R_OUT_SWAP2] & 0x2000,
    };
    SstarSclCrop c;

    if (picture) {
        in = *picture;
        c = *stream;
    } else {
        c = (SstarSclCrop) { in.w, in.h, 0, 0, in.w, in.h };
    }
    if (s->ifado && mirror) {
        out.swap_uv = !out.swap_uv;
    }
    if (s->trace) {
        qemu_log("sstar-i6e-divp: job %u %s fmt %d %dx%d/%d 0x%" PRIx64 " 0x%"
                 PRIx64 " -> fmt %d %dx%d/%d 0x%" PRIx64 " 0x%" PRIx64
                 " crop %x\n", s->jobs, picture ? "stream" : "memory",
                 in.fmt, c.w, c.h, in.pitch, in.y, in.c, out.fmt, out.w,
                 out.h, out.pitch, out.y, out.c, j->crop[0]);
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
    if (j->crop[0] & 3) {
        int x = j->crop[1] - 1, y = j->crop[3] - 1;
        int cw = j->crop[2] - x, ch = j->crop[4] - y;

        if (x < 0 || y < 0 || cw < 2 || ch < 2 || x + cw > c.cw ||
            y + ch > c.ch) {
            qemu_log_mask(LOG_GUEST_ERROR, "sstar-i6e-divp: bad crop\n");
            return;
        }
        c.x += x;
        c.y += y;
        c.cw = cw;
        c.ch = ch;
    }
    if (s->ifado ? sstar_gop_scl_on(GOP_PORT) :
                   sstar_gop_port_on(SSTAR_GOP_DIVP)) {
        SstarNv12 pic;
        DivpPic mid = {
            .fmt = FMT_NV12, .w = out.w, .h = out.h, .pitch = (out.w + 1) & ~1,
        };
        g_autofree uint8_t *whole = g_malloc0((size_t)mid.pitch *
                                              (out.h + (out.h + 1) / 2));

        mid.host_y = whole;
        mid.host_c = whole + (size_t)mid.pitch * out.h;
        divp_convert(&in, &mid, &c, mirror, flip);
        pic = (SstarNv12) {
            mid.host_y, mid.host_c, mid.pitch, mid.pitch, mid.w & ~1,
            mid.h & ~1,
        };
        if (s->ifado) {
            sstar_gop_scl(GOP_PORT, &pic);
        } else {
            sstar_gop_port(SSTAR_GOP_DIVP, &pic);
        }
        c = (SstarSclCrop) { mid.w, mid.h, 0, 0, mid.w, mid.h };
        divp_convert(&mid, &out, &c, false, false);
        return;
    }
    divp_convert(&in, &out, &c, mirror, flip);
}

void sstar_divp_latch(void)
{
    if (divp_state) {
        divp_job(divp_state, &divp_state->stream);
    }
}

void sstar_divp_stream(const uint8_t *y, const uint8_t *uv, int pw, int ph,
                       const SstarSclCrop *c)
{
    DivpPic in = {
        .fmt = FMT_NV12, .w = pw, .h = ph, .pitch = pw,
        .host_y = (uint8_t *)y, .host_c = (uint8_t *)uv,
    };

    if (divp_state) {
        divp_run(divp_state, &divp_state->stream, &in, c);
    }
}

/* Kept in the RIU as well, for the scaler's side of the block */
static void divp_set_reg(SstarI6eDivpState *s, int r, uint16_t v)
{
    s->regs[r] = v;
    sstar_riu_set(s->riu, BANK_REGS, r, v);
}

static void divp_done(void *opaque)
{
    SstarI6eDivpState *s = opaque;
    uint16_t write = sstar_riu_get(s->riu, BANK_TOP, T_WRITE);
    DivpJob j;

    if (s->ifado && (sstar_riu_get(s->riu, BANK_TOP, T_SOURCE) & 0x8000)) {
        qemu_log_mask(LOG_GUEST_ERROR, "sstar-i6e-divp: started on the ISP's "
                      "stream\n");
        return;
    }
    if (s->ifado && !(write & 1)) {
        qemu_log_mask(LOG_GUEST_ERROR, "sstar-i6e-divp: no output armed\n");
        return;
    }
    divp_job(s, &j);
    divp_run(s, &j, NULL, NULL);
    if (s->ifado) {
        sstar_riu_set(s->riu, BANK_TOP, T_WRITE, write & ~1);
        s->regs[R_FLAG_CPU] |= FLAG_DONE;
        s->regs[R_FLAG_CMDQ] |= FLAG_DONE;
    }
    divp_set_reg(s, R_START, s->regs[R_START] & ~START);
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
    if (r == R_FLAG || (s->ifado && (r == R_FLAG_CPU || r == R_FLAG_CMDQ))) {
        return;
    }
    divp_set_reg(s, r, (s->regs[r] & ~mask) | (v & mask));
    if (r == R_CLEAR(s) || r == R_CLEAR_CMDQ(s)) {
        s->regs[R_FLAG] &= ~(v & mask);
        if (s->ifado) {
            s->regs[r + 1] &= ~(v & mask);
        }
        divp_set_reg(s, r, 0);
        divp_update_irq(s);
    } else if (r == R_MASK(s) || r == R_MASK_CMDQ(s)) {
        divp_update_irq(s);
    } else if (r == R_START && (v & mask & START) &&
               !timer_pending(&s->timer)) {
        timer_mod(&s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  DIVP_JOB_NS);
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
    s->regs[R_MASK(s)] = 0xFF;
    s->regs[R_MASK_CMDQ(s)] = 0xFF;
    s->jobs = 0;
    memset(&s->stream, 0, sizeof(s->stream));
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

static void divp_realize(DeviceState *dev, Error **errp)
{
    SstarI6eDivpState *s = SSTAR_I6E_DIVP(dev);

    if (s->ifado) {
        divp_state = s;
    }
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
    DEFINE_PROP_BOOL("ifado", SstarI6eDivpState, ifado, false),
    DEFINE_PROP_BOOL("i6b0", SstarI6eDivpState, i6b0, false),
};

static void divp_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    device_class_set_legacy_reset(dc, divp_reset);
    device_class_set_props(dc, divp_props);
    dc->realize = divp_realize;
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
