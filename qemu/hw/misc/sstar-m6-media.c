/*
 * SigmaStar Mercury6 LDC and scaler write-out, run at their CMDQ kicks, and
 * the same for infinity6e with two sensors: its LDC (bank 0x143C, the driver
 * HAL_LDC_SetBlockAttrEx) has Mercury6's registers, its scaler its own.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include <math.h>
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "hw/misc/sstar-gop.h"
#include "hw/misc/sstar-riu.h"
#include "hw/misc/sstar-iford-isp.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define M6_MAX_W            8192

static uint16_t m6_merge(uint16_t old, hwaddr off, uint64_t val,
                         unsigned size)
{
    if (size == 1) {
        return off & 1 ? (old & 0x00FF) | (val & 0xFF) << 8
                       : (old & 0xFF00) | (val & 0xFF);
    }
    return val;
}

static uint64_t m6_get(const uint16_t *regs, hwaddr off, unsigned size)
{
    uint16_t v = regs[off >> 2];

    if ((off & 3) >= 2) {
        return 0;
    }
    if (off & 1) {
        return v >> 8;
    }
    return size == 1 ? (v & 0xFF) : v;
}

#define TYPE_SSTAR_M6_LDC "sstar-m6-ldc"
OBJECT_DECLARE_SIMPLE_TYPE(SstarM6LdcState, SSTAR_M6_LDC)

#define LDC_REGS            0x100
#define LDC_B1(r)           (0x80 + (r))

#define LDC_BLOCKS          32
#define LDC_COLS            48      /* POS table: output grid columns */
#define LDC_ROWS            32      /* and rows */
#define LDC_RECS            21      /* DELTA table: 2x2 records a row pair */
#define LDC_POS_BYTES       0xA0
#define LDC_MAX_BW          2048    /* a block: the D80's are 512 x 1952 */
#define LDC_MAX_BH          4096
#define LDC_VIEWS           4

typedef struct LdcMap {
    int nc, nr;
    uint16_t c[LDC_COLS], r[LDC_ROWS];
    int16_t d[LDC_ROWS][LDC_RECS * 2][2];   /* dy, dx in 1/16 pixel */
} LdcMap;

/* a block's source offsets in its sensor's picture, kept while its map holds */
typedef struct LdcLut {
    LdcMap map;
    int32_t ow, oh, ix, iy, pw, ph;
    uint32_t pitch;
    uint32_t *y, *uv;
} LdcLut;

typedef struct LdcBlk {
    int32_t oc, ow, oh, ix, iy, view;
    LdcMap map;
} LdcBlk;

struct SstarM6LdcState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    uint16_t regs[LDC_REGS];
    Object *isp;
    int pass;
    uint64_t base;
    uint64_t view0;                 /* the pass's first view: sensor 0 */
    int n;
    LdcBlk cur[LDC_BLOCKS];
    bool lens_done;
    LdcLut lut[LDC_BLOCKS];
};

static int ldc_list(const uint16_t *v, int max)
{
    int n = 1;

    while (n < max && v[n] != 0xFFFF && v[n] > v[n - 1]) {
        n++;
    }
    return n;
}

/* HAL_LDC_SetBlockAttrEx: POS table at 12F1:10/11, DELTA table at 03/04 */
static bool ldc_map_read(const uint16_t *r, LdcMap *m)
{
    uint64_t pos = ((uint64_t)r[LDC_B1(0x11)] << 16 | r[LDC_B1(0x10)]) * 32;
    uint64_t dt = ((uint64_t)r[LDC_B1(0x04)] << 16 | r[LDC_B1(0x03)]) * 32;
    uint16_t hdr[LDC_POS_BYTES / 2];
    g_autofree int16_t *rec = g_new(int16_t, LDC_ROWS / 2 * LDC_RECS * 8);
    static const uint8_t dc[4] = { 1, 0, 1, 0 }, dr[4] = { 1, 1, 0, 0 };
    int g, k, q;

    if (!pos || !dt) {
        return false;
    }
    sstar_miu_rw(pos, hdr, sizeof(hdr), false);
    for (g = 0; g < ARRAY_SIZE(hdr); g++) {
        hdr[g] = le16_to_cpu(hdr[g]);
    }
    memcpy(m->c, hdr, sizeof(m->c));
    memcpy(m->r, hdr + LDC_COLS, sizeof(m->r));
    m->nc = ldc_list(m->c, MIN(LDC_COLS, LDC_RECS * 2));
    m->nr = ldc_list(m->r, LDC_ROWS);
    if (m->nc < 2 || m->nr < 2 || m->c[0] || m->r[0]) {
        return false;
    }
    sstar_miu_rw(dt, rec, LDC_ROWS / 2 * LDC_RECS * 16, false);
    for (g = 0; g < LDC_ROWS / 2; g++) {
        for (k = 0; k < LDC_RECS; k++) {
            const int16_t *p = rec + (g * LDC_RECS + k) * 8;

            for (q = 0; q < 4; q++) {
                int16_t *d = m->d[2 * g + dr[q]][2 * k + dc[q]];

                d[0] = le16_to_cpu(p[2 * q]);
                d[1] = le16_to_cpu(p[2 * q + 1]);
            }
        }
    }
    return true;
}

static int ldc_cell(const uint16_t *v, int n, double p, double *f)
{
    int i = 0;

    while (i < n - 2 && p >= v[i + 1]) {
        i++;
    }
    *f = MIN(MAX((p - v[i]) / (double)(v[i + 1] - v[i]), 0), 1);
    return i;
}

/* output row @v of block @b: each pixel's input point */
static void ldc_row(const LdcBlk *b, int v, double *xs, double *ys)
{
    const LdcMap *m = &b->map;
    double fy, fx, cy[LDC_COLS], cx[LDC_COLS];
    int i = ldc_cell(m->r, m->nr, v, &fy), j, u;

    for (j = 0; j < m->nc; j++) {
        cy[j] = m->d[i][j][0] + fy * (m->d[i + 1][j][0] - m->d[i][j][0]);
        cx[j] = m->d[i][j][1] + fy * (m->d[i + 1][j][1] - m->d[i][j][1]);
    }
    for (u = 0; u < b->ow; u++) {
        j = ldc_cell(m->c, m->nc, u, &fx);
        xs[u] = b->ix + u + (cx[j] + fx * (cx[j + 1] - cx[j])) / 16;
        ys[u] = b->iy + v + (cy[j] + fx * (cy[j + 1] - cy[j])) / 16;
    }
}

/* Each sensor's lens: the inverse of a whole frame's maps */
static void ldc_build_lens(SstarM6LdcState *s, int pw, int ph, double k,
                           uint32_t sy)
{
    int views = 0, i, v, u, oh = 0;
    g_autofree double *xs = NULL, *ys = NULL;
    g_autofree float *lens = NULL;

    for (i = 0; i < s->n; i++) {
        if (s->cur[i].oc != (i ? s->cur[i - 1].oc + s->cur[i - 1].ow : 0)) {
            return;
        }
        views = MAX(views, s->cur[i].view + 1);
        oh = MAX(oh, s->cur[i].oh);
    }
    if (!views || !oh || !sy ||
        s->cur[s->n - 1].oc + s->cur[s->n - 1].ow != sy) {
        return;
    }
    xs = g_new(double, M6_MAX_W);
    ys = g_new(double, M6_MAX_W);
    lens = g_new(float, (size_t)views * pw * ph * 2);
    for (i = 0; i < views * pw * ph * 2; i++) {
        lens[i] = -1;
    }
    for (i = 0; i < s->n; i++) {
        const LdcBlk *b = &s->cur[i];
        float *l = lens + (size_t)b->view * pw * ph * 2;

        for (v = 0; v < b->oh; v++) {
            ldc_row(b, v, xs, ys);
            for (u = 0; u < b->ow; u++) {
                int gx = xs[u] * k, gy = ys[u] * k;

                if (gx >= 0 && gy >= 0 && gx < pw && gy < ph &&
                    l[2 * (gy * pw + gx)] < 0) {
                    l[2 * (gy * pw + gx)] = (double)(b->oc + u) / sy;
                    l[2 * (gy * pw + gx) + 1] = (double)v / oh;
                }
            }
        }
    }
    for (v = 0; v < views; v++) {
        sstar_iford_isp_set_lens(s->isp, v, pw, ph, (double)sy / oh,
                                 lens + (size_t)v * pw * ph * 2);
    }
    s->lens_done = true;
}

static void ldc_lut(LdcLut *l, const LdcBlk *b, int pw, int ph, double k)
{
    g_autofree double *xs = g_new(double, b->ow);
    g_autofree double *ys = g_new(double, b->ow);
    int x, y;

    g_free(l->y);
    g_free(l->uv);
    l->map = b->map;
    l->ow = b->ow;
    l->oh = b->oh;
    l->ix = b->ix;
    l->iy = b->iy;
    l->pw = pw;
    l->ph = ph;
    l->y = g_new(uint32_t, (size_t)b->ow * b->oh);
    l->uv = g_new(uint32_t, (size_t)(b->ow / 2) * ((b->oh + 1) / 2));
    for (y = 0; y < b->oh; y++) {
        ldc_row(b, y, xs, ys);
        for (x = 0; x < b->ow; x++) {
            int sx = MIN(MAX((int)(xs[x] * k), 0), pw - 1);
            int sr = MIN(MAX((int)(ys[x] * k), 0), ph - 1);

            l->y[(size_t)y * b->ow + x] = sr * pw + sx;
            if (!(y & 1) && !(x & 1) && x + 1 < b->ow) {
                sr = MIN(MAX((int)(ys[x] * k / 2), 0), ph / 2 - 1);
                l->uv[(size_t)(y / 2) * (b->ow / 2) + x / 2] =
                    sr * pw + (sx & ~1);
            }
        }
    }
}

static void ldc_block(SstarM6LdcState *s)
{
    const uint16_t *r = s->regs;
    int32_t ix = r[LDC_B1(0x0C)], iy = r[LDC_B1(0x0D)];
    int32_t ow = r[0x0F] & 0x1FFF, oh = r[0x10] & 0x1FFF;
    uint64_t oy = ((uint64_t)r[0x25] << 16 | r[0x24]) * 8;
    uint64_t ouv = ((uint64_t)r[0x27] << 16 | r[0x26]) * 8;
    uint32_t sy = r[0x4C], suv = r[0x4D], pitch = r[LDC_B1(0x0B)];
    uint64_t vy = ((uint64_t)r[LDC_B1(0x06)] << 16 | r[LDC_B1(0x05)]) * 32;
    int pass = r[LDC_B1(0x54)] & 3;
    const uint8_t *py, *puv;
    g_autofree uint8_t *line = NULL;
    LdcBlk *b;
    LdcLut *lut;
    int64_t col;
    int pw, ph, x, y, view = 0;
    double k;

    if (!s->isp || ow <= 0 || oh <= 0 || !pitch || ow > LDC_MAX_BW ||
        oh > LDC_MAX_BH || ow > sy || ow > suv) {
        return;
    }
    sstar_iford_isp_picture(s->isp, &py, &puv, &pw, &ph);
    if (!py || pw <= 0 || ph <= 0) {
        return;
    }
    k = (double)pw / pitch;
    col = (int64_t)(oy - s->base);
    if (pass != s->pass || s->n == LDC_BLOCKS || oy < s->base ||
        col >= sy || (s->n && col <= s->cur[s->n - 1].oc)) {
        if (s->n && !s->lens_done) {
            ldc_build_lens(s, pw, ph, k, sy);
        }
        s->pass = pass;
        s->n = 0;
        s->base = oy;
        s->view0 = vy;
        col = 0;
    }
    if (vy > s->view0) {
        view = lrint((vy - s->view0) / (pitch * (ph / k)));
    }
    if (view >= LDC_VIEWS) {
        return;
    }
    b = &s->cur[s->n];
    *b = (LdcBlk){ .oc = col, .ow = ow, .oh = oh, .ix = ix, .iy = iy,
                   .view = view };
    if (!ldc_map_read(r, &b->map)) {
        return;
    }
    lut = &s->lut[s->n++];
    sstar_iford_isp_view(s->isp, view, &py, &puv, &pw, &ph);
    if (!lut->y || lut->ow != ow || lut->oh != oh || lut->ix != ix ||
        lut->iy != iy || lut->pw != pw || lut->ph != ph ||
        lut->pitch != pitch ||
        memcmp(&lut->map, &b->map, sizeof(b->map))) {
        ldc_lut(lut, b, pw, ph, k);
        lut->pitch = pitch;
    }
    line = g_malloc(ow);
    for (y = 0; y < oh; y++) {
        const uint32_t *ly = lut->y + (size_t)y * ow;

        for (x = 0; x < ow; x++) {
            line[x] = py[ly[x]];
        }
        sstar_miu_rw(oy + (uint64_t)y * sy, line, ow, true);
        if (y & 1) {
            continue;
        }
        ly = lut->uv + (size_t)(y / 2) * (ow / 2);
        for (x = 0; x + 1 < ow; x += 2) {
            line[x] = puv[ly[x / 2]];
            line[x + 1] = puv[ly[x / 2] + 1];
        }
        sstar_miu_rw(ouv + (uint64_t)(y / 2) * suv, line, ow & ~1, true);
    }
}

static uint64_t ldc_read(void *opaque, hwaddr off, unsigned size)
{
    SstarM6LdcState *s = opaque;

    return m6_get(s->regs, off, size);
}

static void ldc_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    SstarM6LdcState *s = opaque;
    int reg = off >> 2;
    uint16_t v;

    if ((off & 3) >= 2) {
        return;
    }
    v = m6_merge(s->regs[reg], off, val, size);
    if (reg == LDC_B1(0x00) && (v & 1)) {
        s->regs[LDC_B1(0x38)] &= ~0x400;
    }
    if (reg == LDC_B1(0x01) && (v & 1)) {
        ldc_block(s);
        s->regs[LDC_B1(0x38)] |= 0x400;
        s->regs[LDC_B1(0x2F)] |= 1;     /* what infinity6e's jobs poll */
        v &= ~1;
    }
    s->regs[reg] = v;
}

static const MemoryRegionOps ldc_ops = {
    .read = ldc_read,
    .write = ldc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 1,
    .impl.max_access_size = 2,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static void ldc_reset(DeviceState *dev)
{
    SstarM6LdcState *s = SSTAR_M6_LDC(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->n = 0;
    s->pass = 0;
    s->base = 0;
    s->view0 = 0;
    s->lens_done = false;
}

static void ldc_init(Object *obj)
{
    SstarM6LdcState *s = SSTAR_M6_LDC(obj);

    memory_region_init_io(&s->iomem, obj, &ldc_ops, s, TYPE_SSTAR_M6_LDC,
                          LDC_REGS * 4);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
}

static const Property ldc_props[] = {
    DEFINE_PROP_LINK("isp", SstarM6LdcState, isp, TYPE_OBJECT, Object *),
};

static const VMStateDescription vmstate_ldc = {
    .name = TYPE_SSTAR_M6_LDC,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_ARRAY(regs, SstarM6LdcState, LDC_REGS),
        VMSTATE_END_OF_LIST()
    }
};

static void ldc_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    device_class_set_legacy_reset(dc, ldc_reset);
    device_class_set_props(dc, ldc_props);
    dc->vmsd = &vmstate_ldc;
}

#define TYPE_SSTAR_M6_SCL "sstar-m6-scl"
OBJECT_DECLARE_SIMPLE_TYPE(SstarM6SclState, SSTAR_M6_SCL)

#define SCL_PORTS           3
#define SCL_REGS            0x80
#define SCL_IN_BANK         0x1212
/*
 * The input's crop, a bank for each output (HalSclHwSetSizeConfig): reg 0x10
 * bit 0 enables it, 0x13 x, 0x14 width, 0x15 y, 0x16 height.  Banks 0x1214-6
 * are the realtime device's.
 */
#define SCL_CROP_BANK(p)    (0x1217 + (p))

struct SstarM6SclState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    uint16_t regs[SCL_PORTS * SCL_REGS];
    SstarRiuState *riu;
    qemu_irq done;              /* a pulse: the frame is written */
    QEMUTimer timer;
};

/* [assumed] the ports of one job are kicked together: one end for them all */
#define SCL_FRAME_NS        (500 * SCALE_US)

static uint64_t scl_addr(uint16_t lo, uint16_t hi)
{
    return ((uint64_t)hi << 16 | lo) << 4;
}

/* A port's job: an NV12 picture's crop, resized by nearest neighbour */
typedef struct SclJob {
    uint64_t iy, iuv, oy, ouv;
    uint32_t is, iw, ih, cx, cy, cw, ch, os, ow, oh;
} SclJob;

static void scl_crop(SclJob *j, uint32_t x, uint32_t w, uint32_t y, uint32_t h)
{
    if (w && h && x + w <= j->iw && y + h <= j->ih) {
        j->cx = x;
        j->cy = y;
        j->cw = w;
        j->ch = h;
    }
}

/* False for a job that writes nothing */
static bool scl_run(const SclJob *j)
{
    g_autofree uint8_t *in = NULL, *out = NULL;
    g_autofree uint32_t *col = NULL;
    uint32_t x, y;

    if (!j->ow || !j->oh || j->iw < 2 || !j->ih || j->ow > j->os ||
        j->iw > j->is || j->ow > M6_MAX_W || j->is > M6_MAX_W) {
        return false;
    }
    in = g_malloc(j->is);
    out = g_malloc(j->ow);
    col = g_new(uint32_t, j->ow);
    for (x = 0; x < j->ow; x++) {
        col[x] = j->cx + x * j->cw / j->ow;
    }
    for (y = 0; y < j->oh; y++) {
        sstar_miu_rw(j->iy + (uint64_t)(j->cy + y * j->ch / j->oh) * j->is,
                     in, j->is, false);
        for (x = 0; x < j->ow; x++) {
            out[x] = in[col[x]];
        }
        sstar_miu_rw(j->oy + (uint64_t)y * j->os, out, j->ow, true);
    }
    for (y = 0; y < j->oh / 2; y++) {
        sstar_miu_rw(j->iuv +
                     (uint64_t)((j->cy + 2 * y * j->ch / j->oh) / 2) * j->is,
                     in, j->is, false);
        for (x = 0; x + 1 < j->ow; x += 2) {
            uint32_t c = MIN(col[x] & ~1, j->is - 2);

            out[x] = in[c];
            out[x + 1] = in[c + 1];
        }
        sstar_miu_rw(j->ouv + (uint64_t)y * j->os, out, j->ow & ~1, true);
    }
    return true;
}

static void scl_port(SstarM6SclState *s, int p)
{
    const uint16_t *r = s->regs + p * SCL_REGS;
    SstarRiuState *riu = s->riu;
    SclJob j = {
        .iy = scl_addr(sstar_riu_get(riu, SCL_IN_BANK, 0x08),
                       sstar_riu_get(riu, SCL_IN_BANK, 0x09)),
        .iuv = scl_addr(sstar_riu_get(riu, SCL_IN_BANK, 0x10),
                        sstar_riu_get(riu, SCL_IN_BANK, 0x11)),
        .is = sstar_riu_get(riu, SCL_IN_BANK, 0x30),
        .iw = sstar_riu_get(riu, SCL_IN_BANK, 0x04) & 0x1FFF,
        .ih = sstar_riu_get(riu, SCL_IN_BANK, 0x05) & 0x1FFF,
        .oy = scl_addr(r[0x08], r[0x09]),
        .ouv = scl_addr(r[0x10], r[0x11]),
        .ow = r[0x04] & 0x1FFF,
        .oh = r[0x05] & 0x1FFF,
        .os = r[0x30],
    };

    if (r[0x03] & 0x8000) {
        /* 4 bytes a pixel, which sstar-i6e-scl does for the realtime ports */
        qemu_log_mask(LOG_UNIMP, "sstar-m6-scl: port %d: RGB output\n", p);
        return;
    }
    j.cw = j.iw;
    j.ch = j.ih;
    if (sstar_riu_get(riu, SCL_CROP_BANK(p), 0x10) & 1) {
        scl_crop(&j, sstar_riu_get(riu, SCL_CROP_BANK(p), 0x13),
                 sstar_riu_get(riu, SCL_CROP_BANK(p), 0x14),
                 sstar_riu_get(riu, SCL_CROP_BANK(p), 0x15),
                 sstar_riu_get(riu, SCL_CROP_BANK(p), 0x16));
    }
    scl_run(&j);
}

static void scl_done(void *opaque)
{
    SstarM6SclState *s = opaque;

    qemu_irq_pulse(s->done);
}

static uint64_t scl_read(void *opaque, hwaddr off, unsigned size)
{
    SstarM6SclState *s = opaque;

    return m6_get(s->regs, off, size);
}

static void scl_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    SstarM6SclState *s = opaque;
    int reg = off >> 2;
    uint16_t v;

    if ((off & 3) >= 2) {
        return;
    }
    v = m6_merge(s->regs[reg], off, val, size);
    if (reg % SCL_REGS == 0x01 && (v & 1)) {
        if (s->riu) {
            scl_port(s, reg / SCL_REGS);
        }
        timer_mod(&s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                             SCL_FRAME_NS);
        v &= ~1;
    }
    s->regs[reg] = v;
}

static const MemoryRegionOps scl_ops = {
    .read = scl_read,
    .write = scl_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 1,
    .impl.max_access_size = 2,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static void scl_reset(DeviceState *dev)
{
    SstarM6SclState *s = SSTAR_M6_SCL(dev);

    timer_del(&s->timer);
    memset(s->regs, 0, sizeof(s->regs));
}

static void scl_init(Object *obj)
{
    SstarM6SclState *s = SSTAR_M6_SCL(obj);

    memory_region_init_io(&s->iomem, obj, &scl_ops, s, TYPE_SSTAR_M6_SCL,
                          SCL_PORTS * SCL_REGS * 4);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    qdev_init_gpio_out_named(DEVICE(obj), &s->done, "done", 1);
    timer_init_ns(&s->timer, QEMU_CLOCK_VIRTUAL, scl_done, s);
}

static const Property scl_props[] = {
    DEFINE_PROP_LINK("riu", SstarM6SclState, riu, TYPE_SSTAR_RIU,
                     SstarRiuState *),
};

static const VMStateDescription vmstate_scl = {
    .name = TYPE_SSTAR_M6_SCL,
    .version_id = 2,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_ARRAY(regs, SstarM6SclState, SCL_PORTS * SCL_REGS),
        VMSTATE_TIMER_V(timer, SstarM6SclState, 2),
        VMSTATE_END_OF_LIST()
    }
};

static void scl_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    device_class_set_legacy_reset(dc, scl_reset);
    device_class_set_props(dc, scl_props);
    dc->vmsd = &vmstate_scl;
}

/*
 * infinity6e's scaler fed from memory, for a camera of two sensors: one
 * scaler, whose input is bank 0x122F here and the ISP otherwise.  mi_vpe's
 * jobs in CMDQ engine 3 set reg 0x20/0x21 the Y plane, 0x28/0x29 the C
 * plane (MIU >> 3, like the outputs), 0x32 / 0x33 the size and bank 0x1215
 * reg 0x55 the stride; the outputs are the ports sstar-i6e-scl draws, on
 * with bit 15 of their control instead of bit 6; crops in bank 0x1219.
 * Bank 0x1211 reg 0x5D bit 1 starts it, and its end is CMDQ event 0x0008.
 * The bit is a level: each job sets it and, at its end, clears it itself (the
 * register = 0, mask 3), so its rise is the start.
 */
#define TYPE_SSTAR_I6E_MSCL "sstar-i6e-mscl"
OBJECT_DECLARE_SIMPLE_TYPE(SstarI6eMsclState, SSTAR_I6E_MSCL)

#define MSCL_KICK           0x0002
#define MSCL_ON             0x8000
#define MSCL_EV_DONE        0x0008
#define MSCL_BANK_IN        0x122F
#define MSCL_BANK_STRIDE    0x1215
#define MSCL_BANK_CROP      0x1219

typedef struct MsclPort {
    uint16_t bank;
    uint8_t ctl, y, c, w, h, stride, crop;
} MsclPort;

static const MsclPort mscl_ports[] = {
    { 0x1213, 0x01, 0x08, 0x10, 0x1A, 0x1B, 0x54, 0x00 },
    { 0x1213, 0x04, 0x50, 0x58, 0x62, 0x63, 0x58, 0x10 },
    { 0x1214, 0x01, 0x08, 0x10, 0x1A, 0x1B, 0x71, 0x18 },
};

struct SstarI6eMsclState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    uint16_t kick;
    SstarRiuState *riu;
    qemu_irq done;              /* a pulse: the frame is written */
    QEMUTimer timer;
};

static uint64_t mscl_addr(SstarI6eMsclState *s, uint32_t bank, int reg)
{
    return ((uint64_t)sstar_riu_get(s->riu, bank, reg + 1) << 16 |
            sstar_riu_get(s->riu, bank, reg)) << 3;
}

static void mscl_port(SstarI6eMsclState *s, const MsclPort *p)
{
    SclJob j = {
        .iy = mscl_addr(s, MSCL_BANK_IN, 0x20),
        .iuv = mscl_addr(s, MSCL_BANK_IN, 0x28),
        .iw = sstar_riu_get(s->riu, MSCL_BANK_IN, 0x32) & 0x1FFF,
        .ih = sstar_riu_get(s->riu, MSCL_BANK_IN, 0x33) & 0x1FFF,
        .is = sstar_riu_get(s->riu, MSCL_BANK_STRIDE, 0x55) & 0x1FFF,
        .oy = mscl_addr(s, p->bank, p->y),
        .ouv = mscl_addr(s, p->bank, p->c),
        .ow = sstar_riu_get(s->riu, p->bank, p->w) & 0x1FFF,
        .oh = sstar_riu_get(s->riu, p->bank, p->h) & 0x1FFF,
        .os = sstar_riu_get(s->riu, MSCL_BANK_STRIDE, p->stride) & 0x1FFF,
    };

    if (!(sstar_riu_get(s->riu, p->bank, p->ctl) & MSCL_ON) ||
        !j.iy || !j.iuv || !j.oy || !j.ouv) {
        return;
    }
    j.cw = j.iw;
    j.ch = j.ih;
    if (sstar_riu_get(s->riu, MSCL_BANK_CROP, p->crop) & 1) {
        scl_crop(&j, sstar_riu_get(s->riu, MSCL_BANK_CROP, p->crop + 3),
                 sstar_riu_get(s->riu, MSCL_BANK_CROP, p->crop + 4),
                 sstar_riu_get(s->riu, MSCL_BANK_CROP, p->crop + 5),
                 sstar_riu_get(s->riu, MSCL_BANK_CROP, p->crop + 6));
    }
    if (scl_run(&j)) {
        sstar_gop_port_mem(SSTAR_GOP_PORT0 + (p - mscl_ports), j.oy, j.ouv,
                           j.ow, j.oh, j.os);
    }
}

static void mscl_done(void *opaque)
{
    SstarI6eMsclState *s = opaque;

    qemu_irq_pulse(s->done);
    sstar_cmdq_trigger(MSCL_EV_DONE);
}

static uint64_t mscl_read(void *opaque, hwaddr off, unsigned size)
{
    SstarI6eMsclState *s = opaque;

    return m6_get(&s->kick, off, size);
}

static void mscl_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    SstarI6eMsclState *s = opaque;
    uint16_t v;
    int i;

    if (off >= 2) {
        return;
    }
    v = m6_merge(s->kick, off, val, size);
    if ((v & MSCL_KICK) && !(s->kick & MSCL_KICK) && s->riu) {
        for (i = 0; i < ARRAY_SIZE(mscl_ports); i++) {
            mscl_port(s, &mscl_ports[i]);
        }
        timer_mod(&s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                             SCL_FRAME_NS);
    }
    s->kick = v;
}

static const MemoryRegionOps mscl_ops = {
    .read = mscl_read,
    .write = mscl_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 1,
    .impl.max_access_size = 2,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static void mscl_reset(DeviceState *dev)
{
    SstarI6eMsclState *s = SSTAR_I6E_MSCL(dev);

    timer_del(&s->timer);
    s->kick = 0;
}

static void mscl_init(Object *obj)
{
    SstarI6eMsclState *s = SSTAR_I6E_MSCL(obj);

    memory_region_init_io(&s->iomem, obj, &mscl_ops, s, TYPE_SSTAR_I6E_MSCL,
                          4);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    qdev_init_gpio_out_named(DEVICE(obj), &s->done, "done", 1);
    timer_init_ns(&s->timer, QEMU_CLOCK_VIRTUAL, mscl_done, s);
}

static const Property mscl_props[] = {
    DEFINE_PROP_LINK("riu", SstarI6eMsclState, riu, TYPE_SSTAR_RIU,
                     SstarRiuState *),
};

static const VMStateDescription vmstate_mscl = {
    .name = TYPE_SSTAR_I6E_MSCL,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16(kick, SstarI6eMsclState),
        VMSTATE_TIMER(timer, SstarI6eMsclState),
        VMSTATE_END_OF_LIST()
    }
};

static void mscl_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    device_class_set_legacy_reset(dc, mscl_reset);
    device_class_set_props(dc, mscl_props);
    dc->vmsd = &vmstate_mscl;
}

static const TypeInfo sstar_m6_media_types[] = {
    {
        .name           = TYPE_SSTAR_I6E_MSCL,
        .parent         = TYPE_SYS_BUS_DEVICE,
        .instance_size  = sizeof(SstarI6eMsclState),
        .instance_init  = mscl_init,
        .class_init     = mscl_class_init,
    },
    {
        .name           = TYPE_SSTAR_M6_LDC,
        .parent         = TYPE_SYS_BUS_DEVICE,
        .instance_size  = sizeof(SstarM6LdcState),
        .instance_init  = ldc_init,
        .class_init     = ldc_class_init,
    },
    {
        .name           = TYPE_SSTAR_M6_SCL,
        .parent         = TYPE_SYS_BUS_DEVICE,
        .instance_size  = sizeof(SstarM6SclState),
        .instance_init  = scl_init,
        .class_init     = scl_class_init,
    },
};

DEFINE_TYPES(sstar_m6_media_types)
