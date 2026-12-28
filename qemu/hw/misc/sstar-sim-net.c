/*
 * SigmaStar network files, run from the graph they carry.
 *
 * The compiler of SigmaStar's IPU SDK writes a file ("SGSI") with two forms of
 * one network: commands for the unit, whose encoding is not known, and the
 * graph they were made from, a FlatBuffer with the identifier "SIM2" that has
 * the layout of a TensorFlow Lite model: tensors with their scales, operators
 * with TensorFlow Lite's numbers, and the weights.  This runs the graph.
 *
 * What differs from TensorFlow Lite, found in a stock SSC378DE camera's
 * person detector:
 *
 * - A bias is int16 rows, one element a filter: the bias, a multiplier, then
 *   a byte row of shifts before and one of shifts after:
 *       out = ((sum >> before) + bias) * multiplier >> after
 *   This gives the scales of the tensors exactly.  That each shift rounds to
 *   nearest is assumed.
 * - Weights are int8, zero point 0, in the order the unit loads them.  The
 *   convolution's option 40 lists the parts, offset and bytes: filters come in
 *   groups, and a group's input channels in parts (see layout_find()).
 *   3x3: four filters, eight channels of one after another, nine pixels of
 *   those eight.  1x1: the part's channels of each filter, but parts of 48
 *   channels hold 16 filters, 16 channels of each at a time.
 * - The input tensor names the format the unit is given, 5 for NV12, and the
 *   one the network was trained on, 1 for RGB.  The unit converts; the
 *   matrix is the inverse of the SDK's own, full range BT.709.  The other
 *   formats' numbers are not known.
 * - An output whose recorded range starts at 0 has gone through a ReLU, also
 *   when it is int16.  The upper bound is the type's.
 *
 * The file records the smallest and largest weight of each filter, and weights
 * that do not agree with it are not used.
 *
 * Ifado's files, found in a stock SSC375 camera's object detector, differ:
 *
 * - The constants are outside the graph; a buffer gives their offset in the
 *   whole file, and their size.
 * - A bias tensor's shifts are a pair of bytes a filter, before and after.
 * - A convolution's weights are cut into tiles of option 12 filters by option
 *   10 input channels, 16 where there is none, and a tile into blocks of eight
 *   filters by eight channels: each pixel's eight filters, eight channels of
 *   each.  Some 3x3 ones have blocks of two filters by four channels instead,
 *   nine pixels of each filter, padded from 72 to 80 bytes.
 * - No ranges are recorded.  A convolution's option 3 is 1 for a ReLU.
 * - The input does not name the trained format; it is RGB.
 * - Custom operators have a name, and options in a FlexBuffer.  The detector
 *   ends with SigmaStar's PostProcess_Unpack, TFLite_Detection_NMS and
 *   Fix2Float.  Assumed from TensorFlow Lite's fast NMS, which has the same
 *   options: classes suppress each other, equal scores keep the input's order,
 *   and what is past the last detection is zero.
 *
 * infinity6e's files, found in the stock person detectors of an SSC30KQ and an
 * SSC338Q camera, have a graph with the identifier "TFL3" and are older than
 * both:
 *
 * - A bias is two int16 rows, bias and multiplier, each padded to a multiple of
 *   eight.  The shifts are the convolution's options 35 and 37, for all of its
 *   filters.
 * - A tensor has a zero point.  A convolution pads with it; its bias takes it
 *   out of the sum.
 * - Weights come in four nested cuts, each of filters by input channels:
 *   options 13 and 11 (else all), then 12 and 10 (else 16), then 16 by 16.
 *   Each pixel of the last has 16 channels a filter, padded to 32 bytes.
 * - An upsampling is a TILE of the channels and the columns, and the
 *   concatenation after it takes its output as the shape it was meant to have.
 * - A picture arrives as B, G, R, A.  That the network is given R, G, B is
 *   assumed: it finds people either way, with RGB a little more surely.
 *
 * Mercury6's, found in a stock SSC359G camera's person detector, are the same
 * from an older compiler:
 *
 * - A bias tensor has four rows for two: after bias and multiplier come a byte
 *   a filter of shifts before and one of shifts after, each padded to 16.
 *   They give the scales of the tensors exactly.
 * - Weights are in the same cuts, but the rows of the last cut are padded to
 *   4 channels for 3 and 16 for 12 (taken for: a power of two).  One 3x3
 *   convolution of 16 channels has none, one filter after another, each pixel
 *   its 16 channels; nobody is found with any other order of these.
 * - A convolution's option 3 is 1 for a ReLU.
 * - An upsampling is the usual operator, and a product may have one constant
 *   for all elements.  A constant is padded with zeros to 64 bytes.
 *
 * The file comes from the guest: every offset is checked, and a network with
 * anything not known here is refused as a whole.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include <math.h>
#include "qemu/atomic.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "qemu/host-utils.h"
#include "hw/misc/sstar-sim-net.h"

#define MAX_TENSORS     4096
#define MAX_OPS         4096
#define MAX_PARTS       4096
#define MAX_ELEMENTS    (32 * 1024 * 1024)
#define MAX_TOTAL       (128 * 1024 * 1024)     /* values and weights */
#define MAX_WORK        (16LL << 30)            /* multiply-adds */
#define MAX_FILTERS     4096
#define MAX_DIMS        6
#define MAX_NAME        255
#define MAX_INPUTS      8
#define MAX_DETECTIONS  4096
#define BOX_WORK        16              /* to compare two boxes */
#define PART_ALIGN      32
#define NV12_PITCH      16

#define INPUT_NV12      5
#define TRAINED_RGB     1

#define FILE_GRAPH      0x2000      /* the graph's place in a whole file */
#define I6E_CUT         16          /* infinity6e: weights a filter, a row */
#define I6E_BIAS_ALIGN  8
#define I6E_SHIFT_ALIGN 16              /* bytes */
#define I6E_CONSTANT_ALIGN 64
#define IFADO_TILE      16
#define ACT_RELU        1

enum { T_FLOAT32 = 0, T_INT32 = 2, T_UINT8 = 3, T_INT16 = 7, T_INT8 = 9 };

/* tflite::BuiltinOperator */
enum {
    OP_ADD = 0, OP_CONCATENATION = 2, OP_CONV_2D = 3, OP_LOGISTIC = 14,
    OP_MAX_POOL_2D = 17, OP_MUL = 18, OP_CUSTOM = 32, OP_TRANSPOSE = 39,
    OP_SUB = 41, OP_TILE = 69, OP_RESIZE_NEAREST = 97, OP_LEAKY_RELU = 98,
    /* custom operators by name */
    OP_UNPACK = 0x10000, OP_NMS, OP_FIX2FLOAT,
};

typedef struct Fb {
    const uint8_t *d;
    size_t len;
    bool bad;
    bool option;                /* bad for want of a custom option */
} Fb;

typedef struct Vec {
    size_t at;
    uint32_t n;
} Vec;

/* PostProcess_Unpack: columns of the last axis */
typedef struct Unpack {
    int column[5];              /* x, y, w, h, confidence */
    int scores, classes;
} Unpack;

enum { NMS_X1, NMS_Y1, NMS_X2, NMS_Y2, NMS_CONFIDENCE, NMS_SCORE, NMS_CLASS,
       NMS_INPUTS };
enum { NMS_BOXES, NMS_CLASSES, NMS_SCORES, NMS_COUNT, NMS_OUTPUTS };

typedef struct Nms {
    int in[NMS_INPUTS], out[NMS_OUTPUTS];       /* tensors */
    int max;
    float score, iou, clip;
} Nms;

typedef struct Tensor {
    SstarSimTensor t;
    int type;
    float scale;
    bool relu;
    Vec raw;                    /* a constant's bytes in the file */
    Vec low, high, scales;      /* recorded, one or one a filter */
    int16_t *data;
    char *name;
    bool set;
    bool constant;              /* data comes from raw */
} Tensor;

typedef struct Op {
    int code;
    int n_in, in[MAX_INPUTS], out;
    int n_out, outs[MAX_INPUTS];
    int axis;
    /* convolutions and pools */
    int kh, kw, sh, sw, top, left;
    int8_t *weights;            /* filter, row, column, channel */
    int16_t *bias, *mult;
    uint8_t *before, *after;
    int perm[MAX_DIMS];         /* of a tile, the repeats */
    float slope;
    Unpack unpack;
    Nms nms;
} Op;

struct SstarSimNet {
    SstarSimFormat format;
    int n_tensors, n_ops, n_outputs;
    int input;
    int outputs[MAX_INPUTS];
    Tensor *tensors;
    Op *ops;
    size_t total;
    int64_t work;
    const bool *cancel;         /* the run's, atomic */
};

/* FlatBuffers: every read is checked, a bad one gives 0 and marks the file */

static bool fb_ok(Fb *f, size_t at, size_t n)
{
    if (at > f->len || n > f->len - at) {
        f->bad = true;
    }
    return !f->bad;
}

static uint32_t fb_u32(Fb *f, size_t at)
{
    return fb_ok(f, at, 4) ? ldl_le_p(f->d + at) : 0;
}

static float fb_float(Fb *f, size_t at)
{
    union { uint32_t u; float f; } v = { .u = fb_u32(f, at) };

    return v.f;
}

static size_t fb_ref(Fb *f, size_t at)
{
    return at + fb_u32(f, at);
}

/* Where field @n of the table at @t is, 0 if it is not there */
static size_t fb_field(Fb *f, size_t t, int n)
{
    int64_t v = (int64_t)t - (int32_t)fb_u32(f, t);
    uint32_t size, off;

    if (v < 0 || !fb_ok(f, v, 4)) {
        f->bad = true;
        return 0;
    }
    size = lduw_le_p(f->d + v);
    if (4 + 2 * n + 2 > size || !fb_ok(f, v, size)) {
        return 0;
    }
    off = lduw_le_p(f->d + v + 4 + 2 * n);
    return off ? t + off : 0;
}

static uint32_t fb_int(Fb *f, size_t t, int n)
{
    size_t at = fb_field(f, t, n);

    return at ? fb_u32(f, at) : 0;
}

static uint8_t fb_byte(Fb *f, size_t t, int n)
{
    size_t at = fb_field(f, t, n);

    return at && fb_ok(f, at, 1) ? f->d[at] : 0;
}

static Vec fb_vec(Fb *f, size_t t, int n, size_t size)
{
    size_t at = fb_field(f, t, n);
    Vec v = { 0 };

    if (at) {
        at = fb_ref(f, at);
        v.n = fb_u32(f, at);
        v.at = at + 4;
        if (!fb_ok(f, v.at, (uint64_t)v.n * size)) {
            v.n = 0;
        }
    }
    return v;
}

static bool fb_is(Fb *f, Vec v, const char *s)
{
    return v.n == strlen(s) && fb_ok(f, v.at, v.n) &&
           !memcmp(f->d + v.at, s, v.n);
}

/* FlexBuffers: a map of names to numbers, as custom operators have */

static uint64_t flex_uint(Fb *f, size_t at, int width)
{
    if (width != 1 && width != 2 && width != 4 && width != 8) {
        f->bad = true;
        return 0;
    }
    return fb_ok(f, at, width) ? ldn_le_p(f->d + at, width) : 0;
}

static size_t flex_ref(Fb *f, size_t at, int width)
{
    uint64_t back = flex_uint(f, at, width);

    if (back > at) {
        f->bad = true;
        return 0;
    }
    return at - back;
}

/* The number called @name in the map @v; the file is bad if there is none */
static double flex_number(Fb *f, Vec v, const char *name)
{
    enum { FLEX_INT = 1, FLEX_UINT = 2, FLEX_FLOAT = 3, FLEX_MAP = 9 };
    size_t end = v.at + v.n, map, keys;
    int width, wide, key;
    uint64_t n, i;

    /* the smallest map, so that what is before its end is in the file */
    if (v.n < 11 || f->d[end - 2] >> 2 != FLEX_MAP || f->d[end - 1] > 8) {
        f->bad = true;
        return 0;
    }
    width = f->d[end - 1];
    wide = 1 << (f->d[end - 2] & 3);
    map = flex_ref(f, end - 2 - width, width);
    if (f->bad || map < 3 * wide) {
        f->bad = true;
        return 0;
    }
    n = flex_uint(f, map - wide, wide);
    key = flex_uint(f, map - 2 * wide, wide);
    keys = flex_ref(f, map - 3 * wide, wide);
    if (f->bad || n > v.n) {
        f->bad = true;
        return 0;
    }
    for (i = 0; i < n; i++) {
        size_t s = flex_ref(f, keys + i * key, key), at = map + i * wide;
        uint8_t type;

        if (!fb_ok(f, s, strlen(name) + 1) ||
            !fb_ok(f, map + n * wide + i, 1)) {
            return 0;
        }
        if (memcmp(f->d + s, name, strlen(name) + 1)) {
            continue;
        }
        type = f->d[map + n * wide + i] >> 2;
        if (type == FLEX_INT && fb_ok(f, at, wide)) {
            return sextract64(ldn_le_p(f->d + at, wide), 0, 8 * wide);
        } else if (type == FLEX_UINT) {
            return flex_uint(f, at, wide);
        } else if (type == FLEX_FLOAT && wide == 4) {
            return fb_float(f, at);
        } else if (type == FLEX_FLOAT && wide == 8) {
            union { uint64_t u; double d; } u = { .u = flex_uint(f, at, 8) };

            return u.d;
        }
        break;
    }
    f->bad = f->option = true;
    return 0;
}

/* The same as an index below @end, or -1 */
static int flex_index(Fb *f, Vec v, const char *name, int end)
{
    double n = flex_number(f, v, name);

    return n >= 0 && n < end ? (int)n : -1;
}

static size_t part_align(size_t n)
{
    return QEMU_ALIGN_UP(n, PART_ALIGN);
}

/* The bytes of four filters, or the @u left over, in a 3x3 part */
static size_t quad_bytes(int u, int k, int c)
{
    return c / 8 * part_align((size_t)u * k * 8) +
           part_align((size_t)u * k * QEMU_ALIGN_UP(c % 8, 4));
}

/* The bytes of a part: @g filters of @k pixels, @c channels */
static size_t part_bytes(int g, int k, int c)
{
    if (k == 1) {
        return part_align((size_t)g * c);
    }
    return g / 4 * quad_bytes(4, k, c) + quad_bytes(g % 4, k, c);
}

typedef struct Part {
    uint32_t at, bytes;
    bool last;                  /* marked as its group's last */
} Part;

/*
 * The table gives the parts' sizes, but neither the filters of a group nor the
 * channels of a part.  All groups but the last have the same number of
 * filters, a multiple of 16, and all parts but a group's last the same number
 * of channels: 16, and for 1x1 also 32 or 48.  Some tables mark the last part
 * of each group, some mark none.  Two pairs can give the table's sizes: 640 and
 * 160 bytes are 20 filters in parts of 32 and 8 channels, or 16 and 4 filters
 * of 40.  See weights_unpack() for which is taken.
 */
static bool layout_fits(const Part *p, int count, bool marked, int n, int k,
                        int ci, int g, int c)
{
    int per = DIV_ROUND_UP(ci, c), i;

    if ((int64_t)per * DIV_ROUND_UP(n, g) != count) {
        return false;
    }
    for (i = 0; i < count; i++) {
        int f = MIN(g, n - i / per * g), z = i % per;

        if (part_bytes(f, k, MIN(c, ci - z * c)) != p[i].bytes ||
            (marked && p[i].last != (z == per - 1))) {
            return false;
        }
    }
    return true;
}

/* Ifado: a tile of @g filters from @f0 on, @c channels from @c0 on */
static bool tile_copy(int8_t *to, int k, int ci, int f0, int g, int c0, int c,
                      const int8_t *s, size_t bytes)
{
    bool small = bytes != (size_t)g * k * c;
    int fb = small ? 2 : 8, cb = small ? 4 : 8, f, i, j, u;

    if (small && (k != 9 || g % 2 ||
                  bytes != (size_t)g / 2 * DIV_ROUND_UP(c, 4) * 80)) {
        return false;
    }
    for (f = 0; f < g; f += fb) {
        for (i = 0; i < c; i += cb) {
            int nf = MIN(fb, g - f), nc = MIN(cb, c - i);

            for (j = 0; j < k; j++) {
                for (u = 0; u < nf; u++) {
                    memcpy(to + ((size_t)(f0 + f + u) * k + j) * ci + c0 + i,
                           s + (small ? (u * k + j) * cb : (j * nf + u) * nc),
                           nc);
                }
            }
            s += small ? 80 : nf * k * nc;
        }
    }
    return true;
}

static bool tiles_unpack(Op *op, const Part *p, int count, const int8_t *w,
                         uint32_t tf, uint32_t tc, int n, int ci)
{
    int k = op->kh * op->kw, f, c, at = 0;

    if (!tf || !tc) {
        return false;
    }
    for (f = 0; f < n; f += MIN(tf, n - f)) {
        for (c = 0; c < ci; c += MIN(tc, ci - c), at++) {
            if (at == count ||
                !tile_copy(op->weights, k, ci, f, MIN(tf, n - f), c,
                           MIN(tc, ci - c), w + p[at].at, p[at].bytes)) {
                return false;
            }
        }
    }
    return at == count;
}

/*
 * A table of one part.  1x1: each filter padded to 16 channels, seen up to 32
 * wide.  3x3: as any part, but up to four channels also without the padding
 * between the filters.  Gives the bytes from one filter to the next, 0 for the
 * usual order, -1 if it is neither.
 */
static int single_step(size_t bytes, int n, int k, int ci)
{
    if (k == 1) {
        int step = QEMU_ALIGN_UP(ci, 16);

        return ci <= 32 && bytes == part_align((size_t)n * step) ? step : -1;
    }
    if (ci <= 16 && bytes == part_bytes(n, k, ci)) {
        return 0;
    }
    return ci <= 4 && bytes == part_align((size_t)n * k * 4) ? k * 4 : -1;
}

/*
 * @g filters, channels @c0 to @c0 + @c of @ci, from a part whose size was
 * found to be theirs.  @step: see single_step().
 */
static void part_copy(int8_t *to, int k, int ci, int g, int c0, int c,
                      const int8_t *s, int step, bool wide)
{
    int fs = k == 1 ? (wide ? 16 : 1) : 4;
    int cs = k == 1 ? (wide ? 16 : c) : 8;
    size_t pos = 0;
    int f, i, j, u;

    for (f = 0; f < g; f += fs) {
        if (step) {
            pos = (size_t)f * step;
        }
        for (i = 0; i < c; i += cs) {
            int n = MIN(cs, c - i);
            int px = k == 1 ? n : QEMU_ALIGN_UP(n, 4);

            for (u = f; u < MIN(g, f + fs); u++) {
                for (j = 0; j < k; j++, pos += px) {
                    memcpy(to + ((size_t)u * k + j) * ci + c0 + i, s + pos,
                           n);
                }
            }
            if (k != 1 && !step) {
                pos = part_align(pos);
            }
        }
    }
}

/* infinity6e, and with @padded Mercury6 */
static bool cuts_unpack(Fb *f, Op *op, Vec raw, size_t options, int n, int ci,
                        bool padded)
{
    const int8_t *w = (const int8_t *)f->d + raw.at;
    int k = op->kh * op->kw, fg, cg, ft, ct, fi, c, j, u;
    uint32_t big_f = fb_int(f, options, 13), big_c = fb_int(f, options, 11);
    uint32_t mid_f = fb_int(f, options, 12), mid_c = fb_int(f, options, 10);
    size_t pos = 0;

    big_c = big_f && big_c ? MIN(big_c, ci) : ci;
    big_f = big_f ? MIN(big_f, n) : n;
    mid_f = mid_f ? MIN(mid_f, n) : I6E_CUT;
    mid_c = mid_c ? MIN(mid_c, ci) : I6E_CUT;
    for (fg = 0; fg < n; fg += big_f) {
        int fg_end = MIN(n, fg + big_f);

        for (cg = 0; cg < ci; cg += big_c) {
            int cg_end = MIN(ci, cg + big_c);

            for (ft = fg; ft < fg_end; ft += mid_f) {
                int ft_end = MIN(fg_end, ft + mid_f);

                for (ct = cg; ct < cg_end; ct += mid_c) {
                    int ct_end = MIN(cg_end, ct + mid_c);

                    for (fi = ft; fi < ft_end; fi += I6E_CUT) {
                        int nf = MIN(I6E_CUT, ft_end - fi);

                        for (c = ct; c < ct_end; c += I6E_CUT) {
                            int nc = MIN(I6E_CUT, ct_end - c);
                            int row = padded ? pow2ceil(nc) : nc;
                            size_t step = part_align(nf * row);

                            if (step * k > raw.n - pos) {
                                return false;
                            }
                            for (j = 0; j < k; j++, pos += step) {
                                for (u = 0; u < nf; u++) {
                                    memcpy(op->weights +
                                           ((size_t)(fi + u) * k + j) * ci + c,
                                           w + pos + u * row, nc);
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    return pos == raw.n;
}

/*
 * Whether each filter's smallest and largest weight are the ones the file
 * records, give or take the rounding.  Weights in a wrong order are not.
 * With @wide a recorded -127 to 127 may be wider than the weights, as for one
 * filter in 2,815 of Mercury6's network, but not for half of them or more: the
 * others are what tells an order from another.
 */
static bool weights_in_range(Fb *f, const Tensor *t, const int8_t *w, int n,
                             size_t size, bool wide)
{
    size_t k;
    int i, unchecked = 0;

    for (i = 0; i < n; i++, w += size) {
        double scale = fb_float(f, t->scales.at + 4 * i);
        double low = MIN(fb_float(f, t->low.at + 4 * i) / scale, 0);
        double high = MAX(fb_float(f, t->high.at + 4 * i) / scale, 0);
        int a = 0, b = 0;

        for (k = 0; k < size; k++) {
            a = MIN(a, w[k]);
            b = MAX(b, w[k]);
        }
        /* this way round a NaN is out of range */
        if (fabs(a - low) < 1.6 && fabs(b - high) < 1.6) {
            continue;
        }
        if (!wide || !(fabs(low + INT8_MAX) < 0.01 &&
                       fabs(high - INT8_MAX) < 0.01)) {
            return false;
        }
        unchecked++;
    }
    return unchecked < n - unchecked;
}

static void parts_copy(int8_t *to, const int8_t *w, const Part *p, int count,
                       int n, int k, int ci, int g, int c, int step)
{
    int per = DIV_ROUND_UP(ci, c), at;

    for (at = 0; at < count; at++) {
        int f0 = at / per * g, c0 = at % per * c;

        part_copy(to + (size_t)f0 * k * ci, k, ci, MIN(g, n - f0), c0,
                  MIN(c, ci - c0), w + p[at].at, step, c > 32);
    }
}

/*
 * The layout is the one whose sizes fit and whose weights have the recorded
 * ranges.  Without ranges, it must be the only one that fits.
 */
static bool weights_unpack(Fb *f, Op *op, const Tensor *t, size_t options,
                           int n, int ci, SstarSimFormat format)
{
    Vec raw = t->raw;
    Vec v = fb_vec(f, options, 40, 4);
    g_autofree Part *parts = NULL;
    const int8_t *w = (const int8_t *)f->d + raw.at;
    int k = op->kh * op->kw, count = 0, found = 0, i, g, c;
    size_t size = (size_t)k * ci;
    bool marked = false;
    bool ranges = t->low.n == n && t->high.n == n && t->scales.n == n;

    if (format == SSTAR_SIM_I6E) {
        op->weights = g_malloc0(n * size);
        if (!ranges) {
            return false;
        }
        for (i = 0; i < 2; i++) {
            if (cuts_unpack(f, op, raw, options, n, ci, i) &&
                weights_in_range(f, t, op->weights, n, size, true)) {
                return true;
            }
        }
        if (k != 9 || ci > I6E_CUT || raw.n != n * size) {
            return false;
        }
        memcpy(op->weights, w, raw.n);
        return weights_in_range(f, t, op->weights, n, size, true);
    }
    if (f->bad || !v.n || v.n > MAX_PARTS) {
        return false;
    }
    parts = g_new0(Part, v.n);
    for (i = 0; i < v.n; i++) {
        size_t e = fb_ref(f, v.at + 4 * i);
        Part p = { .at = fb_int(f, e, 0), .bytes = fb_int(f, e, 1) };

        if (p.at > raw.n || p.bytes > raw.n - p.at) {
            return false;
        }
        if (p.bytes) {
            parts[count++] = p;
        }
        /* the mark comes with the part or after it */
        if (fb_byte(f, e, 3)) {
            if (!count) {
                return false;
            }
            parts[count - 1].last = marked = true;
        }
    }
    if (f->bad || !count) {
        return false;
    }
    op->weights = g_malloc0(n * size);
    if (format == SSTAR_SIM_IFADO) {
        return tiles_unpack(op, parts, count, w,
                            fb_field(f, options, 12) ?
                            fb_int(f, options, 12) : IFADO_TILE,
                            fb_field(f, options, 10) ?
                            fb_int(f, options, 10) : IFADO_TILE, n, ci);
    }
    if (count == 1) {
        int step = single_step(parts[0].bytes, n, k, ci);

        if (step < 0) {
            return false;
        }
        parts_copy(op->weights, w, parts, 1, n, k, ci, n, ci, step);
        return !ranges ||
               weights_in_range(f, t, op->weights, n, size, false);
    }
    for (c = 16; c <= (k == 1 ? 48 : 16); c += 16) {
        for (g = 16; g < n + 16; g += 16) {
            if (!layout_fits(parts, count, marked, n, k, ci, MIN(g, n), c)) {
                continue;
            }
            /* each layout fills all the weights */
            parts_copy(op->weights, w, parts, count, n, k, ci, MIN(g, n), c,
                       0);
            if (!ranges) {
                found++;
            } else if (weights_in_range(f, t, op->weights, n, size, false)) {
                return true;
            }
        }
        if (c >= ci) {
            break;
        }
    }
    return found == 1;
}

static const char *conv_load(Fb *f, SstarSimNet *net, Op *op, size_t options)
{
    Tensor *x = &net->tensors[op->in[0]], *w, *b;
    Tensor *o = &net->tensors[op->out];
    int n, ci, i, right, bottom, rows, shifts = 0;
    bool i6e = net->format == SSTAR_SIM_I6E;

    if (op->n_in != 3) {
        return "a convolution without three inputs";
    }
    w = &net->tensors[op->in[1]];
    b = &net->tensors[op->in[2]];
    if (w->type != T_INT8 || w->t.nd != 4 || x->t.nd != 4 || o->t.nd != 4 ||
        b->type != T_INT16) {
        return "a convolution's types";
    }
    n = w->t.dim[0];
    op->kh = w->t.dim[1];
    op->kw = w->t.dim[2];
    ci = w->t.dim[3];
    op->sw = fb_int(f, options, 1);
    op->sh = fb_int(f, options, 2);
    if (!((op->kh == 1 && op->kw == 1) || (op->kh == 3 && op->kw == 3)) ||
        op->sw < 1 || op->sw > 8 || op->sh < 1 || op->sh > 8 ||
        ci != x->t.dim[3] || n != o->t.dim[3] || n > MAX_FILTERS ||
        x->t.dim[0] != 1 || o->t.dim[0] != 1) {
        return "a convolution's shape";
    }
    op->left = fb_int(f, options, 6);
    op->top = fb_int(f, options, 8);
    right = fb_int(f, options, 7);
    bottom = fb_int(f, options, 9);
    if (op->left < 0 || op->left >= op->kw || op->top < 0 ||
        op->top >= op->kh || right < 0 || right >= op->kw || bottom < 0 ||
        bottom >= op->kh || x->t.dim[1] + op->top + bottom < op->kh ||
        x->t.dim[2] + op->left + right < op->kw ||
        o->t.dim[1] != (x->t.dim[1] + op->top + bottom - op->kh) / op->sh +
                       1 ||
        o->t.dim[2] != (x->t.dim[2] + op->left + right - op->kw) / op->sw +
                       1) {
        return "a convolution's padding";
    }
    if (net->format != SSTAR_SIM_I6C) {
        if (fb_byte(f, options, 3) > ACT_RELU) {
            return "a convolution's activation";
        }
        o->relu = fb_byte(f, options, 3) == ACT_RELU;
    }
    if (o->t.zero) {
        return "a convolution's zero point";
    }
    rows = i6e ? QEMU_ALIGN_UP(n, I6E_BIAS_ALIGN) : n;
    if (i6e && b->t.nd == 2 && b->t.dim[0] == 4) {
        shifts = QEMU_ALIGN_UP(n, I6E_SHIFT_ALIGN);
    } else if (i6e && (b->t.nd != 2 || b->t.dim[0] != 2)) {
        return "a convolution's bias";
    }
    if (b->raw.n < (size_t)rows * (i6e ? 4 : 6) + 2 * shifts || !w->raw.n) {
        return "a convolution's constants";
    }
    net->total += w->t.count;
    net->work += (int64_t)o->t.count * op->kh * op->kw * ci;
    if (net->total > MAX_TOTAL || net->work > MAX_WORK) {
        return "the network's size";
    }
    op->bias = g_new(int16_t, n);
    op->mult = g_new(int16_t, n);
    op->before = g_malloc(n);
    op->after = g_malloc(n);
    for (i = 0; i < n; i++) {
        const uint8_t *r = f->d + b->raw.at;

        op->bias[i] = lduw_le_p(r + 2 * i);
        op->mult[i] = lduw_le_p(r + 2 * rows + 2 * i);
        if (shifts) {
            op->before[i] = r[4 * rows + i];
            op->after[i] = r[4 * rows + shifts + i];
        } else if (i6e) {
            op->before[i] = MIN(fb_int(f, options, 35), UINT8_MAX);
            op->after[i] = MIN(fb_int(f, options, 37), UINT8_MAX);
        } else if (net->format == SSTAR_SIM_IFADO) {
            op->before[i] = r[4 * n + 2 * i];
            op->after[i] = r[4 * n + 2 * i + 1];
        } else {
            op->before[i] = r[4 * n + i];
            op->after[i] = r[5 * n + i];
        }
        if (op->before[i] > 31 || op->after[i] > 47) {
            return "a convolution's shifts";
        }
    }
    if (!weights_unpack(f, op, w, options, n, ci, net->format)) {
        return "a convolution's weight order";
    }
    return NULL;
}

static bool same_shape(const Tensor *a, const Tensor *b)
{
    return a->t.nd == b->t.nd &&
           !memcmp(a->t.dim, b->t.dim, sizeof(int) * a->t.nd);
}

/* For the operators that move values and do not scale them */
static bool same_values(const Tensor *a, const Tensor *b)
{
    return a->type == b->type && a->scale == b->scale &&
           a->t.zero == b->t.zero;
}

/* As TensorFlow Lite broadcasts, but only axes of 1 in front, or one value */
static bool same_end(const Tensor *a, const Tensor *b)
{
    int i;

    if (a->t.count == 1) {
        return true;
    }
    if (a->t.nd > b->t.nd || a->t.count != b->t.count) {
        return false;
    }
    for (i = 1; i <= a->t.nd; i++) {
        if (a->t.dim[a->t.nd - i] != b->t.dim[b->t.nd - i]) {
            return false;
        }
    }
    return true;
}

static const char *unpack_load(Fb *f, SstarSimNet *net, Op *op, Vec v)
{
    static const char * const offset[] = {
        "x_offset", "y_offset", "w_offset", "h_offset", "confidence_offset",
    };
    static const char * const length[] = {
        "x_lengh", "y_lengh", "w_lengh", "h_lengh", "confidence_lengh",
    };
    const Tensor *x = &net->tensors[op->in[0]];
    int row = x->t.nd ? x->t.dim[x->t.nd - 1] : 0, i;
    Unpack *u = &op->unpack;

    if (op->n_in != 1 || op->n_out != 7) {
        return "an unpack's tensors";
    }
    for (i = 0; i < 5; i++) {
        u->column[i] = flex_index(f, v, offset[i], row);
        if (u->column[i] < 0 || flex_number(f, v, length[i]) != 1) {
            return "an unpack's columns";
        }
    }
    u->scores = flex_index(f, v, "scores_offset", row);
    u->classes = flex_index(f, v, "scores_lengh", row + 1);
    if (u->scores < 0 || u->classes < 1 || u->classes > row - u->scores ||
        flex_number(f, v, "max_score") != 1) {
        return "an unpack's scores";
    }
    for (i = 0; i < op->n_out; i++) {
        if (net->tensors[op->outs[i]].t.count != x->t.count / row) {
            return "an unpack's shape";
        }
    }
    return NULL;
}

static const char *nms_load(Fb *f, SstarSimNet *net, Op *op, Vec v)
{
    static const char * const in[] = {
        "input_coordinate_x1", "input_coordinate_y1", "input_coordinate_x2",
        "input_coordinate_y2", "input_confidence_idx", "input_score_idx",
        "input_class_idx",
    };
    static const char * const out[] = {
        "output_detection_boxes_idx", "output_detection_classes_idx",
        "output_detection_scores_idx", "output_num_detection_idx",
    };
    Nms *n = &op->nms;
    int i, k;

    if (op->n_in != NMS_INPUTS || op->n_out != NMS_OUTPUTS ||
        flex_number(f, v, "input_facecoordinate_idx") != -1 ||
        flex_number(f, v, "output_detection_boxes_index_idx") != -1) {
        return "an NMS's tensors";
    }
    for (i = 0; i < NMS_INPUTS; i++) {
        k = flex_index(f, v, in[i], op->n_in);
        if (k < 0 || net->tensors[op->in[k]].t.count !=
                     net->tensors[op->in[0]].t.count) {
            return "an NMS's inputs";
        }
        n->in[i] = op->in[k];
    }
    n->max = flex_index(f, v, "max_detections", MAX_DETECTIONS + 1);
    if (n->max < 1) {
        return "an NMS's limit";
    }
    for (i = 0; i < NMS_OUTPUTS; i++) {
        k = flex_index(f, v, out[i], op->n_out);
        if (k < 0 || net->tensors[op->outs[k]].t.count !=
                     (i == NMS_BOXES ? 4 * n->max :
                      i == NMS_COUNT ? 1 : n->max)) {
            return "an NMS's outputs";
        }
        n->out[i] = op->outs[k];
    }
    net->work += (int64_t)n->max * net->tensors[op->in[0]].t.count * BOX_WORK;
    if (net->work > MAX_WORK) {
        return "the network's size";
    }
    n->score = flex_number(f, v, "nms_score_threshold");
    n->iou = flex_number(f, v, "nms_iou_threshold");
    n->clip = flex_number(f, v, "clip");
    return isfinite(n->score) && isfinite(n->iou) && isfinite(n->clip) &&
           n->clip > 0 ? NULL : "an NMS's thresholds";
}

static const char *op_load(Fb *f, SstarSimNet *net, Op *op, size_t options,
                           Vec custom)
{
    Tensor *x = &net->tensors[op->in[0]], *o = &net->tensors[op->out], *c;
    int i, k, sum = 0, seen = 0;
    size_t slope;

    if (op->code != OP_UNPACK && op->code != OP_NMS && op->n_out != 1) {
        return "an operator's outputs";
    }
    switch (op->code) {
    case OP_CONV_2D:
        return conv_load(f, net, op, options);
    case OP_ADD:
    case OP_SUB:
    case OP_MUL:
        if (op->n_in != 2 || !same_end(x, o) ||
            !same_end(&net->tensors[op->in[1]], o)) {
            return "a sum's or product's shape";
        }
        if (net->format != SSTAR_SIM_I6C && fb_byte(f, options, 0)) {
            return "a sum's or product's activation";
        }
        return NULL;
    case OP_LOGISTIC:
        return op->n_in == 1 && x->t.count == o->t.count ? NULL :
               "a sigmoid's shape";
    case OP_CONCATENATION:
        op->axis = net->format == SSTAR_SIM_I6C ? o->t.nd - 1 :
                   (int)fb_int(f, options, 0);
        if (op->axis < 0) {
            op->axis += o->t.nd;        /* counted from the end */
        }
        if (o->t.nd < 2 || op->axis < 0 || op->axis >= o->t.nd) {
            return "a concatenation's axis";
        }
        if (net->format == SSTAR_SIM_I6E) {
            size_t rows = o->t.count / o->t.dim[o->t.nd - 1], all = 0;

            if (fb_byte(f, options, 1)) {
                return "a concatenation's activation";
            }
            for (i = 0; i < op->n_in; i++) {
                all += net->tensors[op->in[i]].t.count;
                if (net->tensors[op->in[i]].t.count % rows) {
                    return "a concatenation's shape";
                }
            }
            return op->axis == o->t.nd - 1 && all == o->t.count ? NULL :
                   "a concatenation's shape";
        }
        for (i = 0; i < op->n_in; i++) {
            c = &net->tensors[op->in[i]];
            if (c->t.nd != o->t.nd) {
                return "a concatenation's shape";
            }
            for (k = 0; k < o->t.nd; k++) {
                if (k != op->axis && c->t.dim[k] != o->t.dim[k]) {
                    return "a concatenation's shape";
                }
            }
            sum += c->t.dim[op->axis];
        }
        return sum == o->t.dim[op->axis] ? NULL : "a concatenation's shape";
    case OP_MAX_POOL_2D:
        op->sw = fb_int(f, options, 1);
        op->sh = fb_int(f, options, 2);
        op->kw = fb_int(f, options, 3);
        op->kh = fb_int(f, options, 4);
        if (op->sw != 1 || op->sh != 1 || !(op->kw & 1) || !(op->kh & 1) ||
            op->kw < 1 || op->kw > 31 || op->kh < 1 || op->kh > 31 ||
            x->t.nd != 4 || x->t.dim[0] != 1 || !same_shape(x, o)) {
            return "a pool's shape";
        }
        if (net->format == SSTAR_SIM_I6E && fb_byte(f, options, 5)) {
            return "a pool's activation";
        }
        if (!same_values(x, o)) {
            return "a pool that scales";
        }
        net->work += (int64_t)o->t.count * op->kh * op->kw;
        if (net->work > MAX_WORK) {
            return "the network's size";
        }
        return NULL;
    case OP_RESIZE_NEAREST:
        if (x->t.nd != 4 || o->t.nd != 4 || x->t.dim[3] != o->t.dim[3] ||
            x->t.dim[0] != 1 || o->t.dim[0] != 1) {
            return "a resize's shape";
        }
        if (!same_values(x, o)) {
            return "a resize that scales";
        }
        return NULL;
    case OP_CUSTOM:             /* a reshape: see custom_code() */
        return x->t.count == o->t.count && same_values(x, o) ? NULL :
               "a reshape's size";
    case OP_UNPACK:
        return unpack_load(f, net, op, custom);
    case OP_NMS:
        return nms_load(f, net, op, custom);
    case OP_FIX2FLOAT:
        o->scale = x->scale;
        return x->t.count == o->t.count ? NULL : "a conversion's size";
    case OP_LEAKY_RELU:
        slope = fb_field(f, options, 0);
        op->slope = slope ? fb_float(f, slope) : 0;
        return x->t.count == o->t.count && isfinite(op->slope) ? NULL :
               "a leaky ReLU's shape";
    case OP_TILE:
        c = op->n_in == 2 ? &net->tensors[op->in[1]] : NULL;
        if (!c || c->type != T_INT32 || x->t.nd != o->t.nd ||
            c->raw.n < 4 * x->t.nd || !same_values(x, o)) {
            return "a tile's shape";
        }
        for (i = 0; i < x->t.nd; i++) {
            uint32_t p = fb_u32(f, c->raw.at + 4 * i);

            if (!p || p > o->t.dim[i] || o->t.dim[i] / p != x->t.dim[i] ||
                o->t.dim[i] % p) {
                return "a tile's shape";
            }
        }
        return NULL;
    case OP_TRANSPOSE:
        c = op->n_in == 2 ? &net->tensors[op->in[1]] : NULL;
        if (!c || c->type != T_INT32 || x->t.nd != o->t.nd ||
            c->raw.n < 4 * x->t.nd || !same_values(x, o)) {
            return "a transpose's shape";
        }
        for (i = 0; i < x->t.nd; i++) {
            uint32_t p = fb_u32(f, c->raw.at + 4 * i);

            if (p >= x->t.nd || (seen & 1 << p) ||
                o->t.dim[i] != x->t.dim[p]) {
                return "a transpose's order";
            }
            seen |= 1 << p;
            op->perm[i] = p;
        }
        return NULL;
    default:
        return "an operator";
    }
}

/* A buffer's bytes: in the graph, or for Ifado at an offset in the file */
static Vec buffer_bytes(Fb *f, size_t t, SstarSimFormat format)
{
    size_t at = fb_field(f, t, 1), n = fb_field(f, t, 2);
    Vec v = { 0 };

    if (format != SSTAR_SIM_IFADO) {
        return fb_vec(f, t, 0, 1);
    }
    if (at && n && fb_ok(f, at, 8) && fb_ok(f, n, 8)) {
        uint64_t from = ldq_le_p(f->d + at), size = ldq_le_p(f->d + n);

        if (fb_ok(f, from, size)) {
            v = (Vec) { from, size };
        }
    }
    return v;
}

static const char *tensor_load(Fb *f, Tensor *t, size_t at, Vec buffers,
                               SstarSimFormat format)
{
    Vec shape = fb_vec(f, at, 0, 4);
    uint32_t buffer = fb_int(f, at, 2);
    size_t q = fb_field(f, at, 4);
    int i;

    t->type = fb_byte(f, at, 1);
    if (shape.n > MAX_DIMS) {
        return "a tensor's rank";
    }
    t->t.nd = shape.n;
    t->t.count = 1;
    for (i = 0; i < shape.n; i++) {
        uint32_t n = fb_u32(f, shape.at + 4 * i);

        if (!n || n > MAX_ELEMENTS || t->t.count * n > MAX_ELEMENTS) {
            return "a tensor's size";
        }
        t->t.dim[i] = n;
        t->t.count *= n;
    }
    t->t.bytes = t->type == T_UINT8 || t->type == T_INT8 ? 1 :
                 t->type == T_FLOAT32 ? 4 : 2;
    if (q) {
        q = fb_ref(f, q);
        t->low = fb_vec(f, q, 0, 4);
        t->high = fb_vec(f, q, 1, 4);
        t->scales = fb_vec(f, q, 2, 4);
        t->relu = t->low.n == 1 && fb_float(f, t->low.at) >= 0;
        t->scale = t->scales.n ? fb_float(f, t->scales.at) : 0;
    }
    if (format == SSTAR_SIM_I6E) {
        Vec zero = q ? fb_vec(f, q, 3, 8) : (Vec) { 0 };
        Vec name = fb_vec(f, at, 3, 1);
        int64_t z = zero.n ? (int64_t)ldq_le_p(f->d + zero.at) : 0;

        if (z < 0 || z > (t->type == T_UINT8 ? UINT8_MAX : 0)) {
            return "a tensor's zero point";
        }
        t->t.zero = z;
        t->relu = false;
        t->name = name.n ? g_strndup((const char *)f->d + name.at,
                                     MIN(name.n, MAX_NAME)) : g_strdup("");
        t->t.name = t->name;
    }
    if (buffer >= buffers.n) {
        return "a tensor's buffer";
    }
    t->raw = buffer_bytes(f, fb_ref(f, buffers.at + 4 * buffer), format);
    return NULL;
}

static bool has_values(const Tensor *t)
{
    return (t->type == T_UINT8 || t->type == T_INT16) && t->scale > 0 &&
           isfinite(t->scale);
}

/* A constant that is worked with like a result */
static bool tensor_constant(Tensor *t, SstarSimFormat format)
{
    size_t n = t->t.count * t->t.bytes;

    if (has_values(t) && t->raw.n && (t->raw.n == n ||
        (format == SSTAR_SIM_I6E &&
         t->raw.n == QEMU_ALIGN_UP(n, I6E_CONSTANT_ALIGN)))) {
        t->constant = t->set = true;
    }
    return t->constant;
}

static void constant_load(Fb *f, Tensor *t)
{
    size_t i;

    for (i = 0; i < t->t.count; i++) {
        t->data[i] = t->t.bytes == 1 ? f->d[t->raw.at + i] :
                     (int16_t)lduw_le_p(f->d + t->raw.at + 2 * i);
    }
}

static int custom_code(Fb *f, size_t code)
{
    Vec name = fb_vec(f, code, 1, 1);

    return fb_is(f, name, "Reshape_Alias") ? OP_CUSTOM :
           fb_is(f, name, "PostProcess_Unpack") ? OP_UNPACK :
           fb_is(f, name, "TFLite_Detection_NMS") ? OP_NMS :
           fb_is(f, name, "Fix2Float") ? OP_FIX2FLOAT : -1;
}

/* How many of an operator's inputs are data, the rest being its constants */
static int data_inputs(const Op *op)
{
    switch (op->code) {
    case OP_ADD:
    case OP_SUB:
    case OP_MUL:
    case OP_CONCATENATION:
    case OP_NMS:
        return op->n_in;
    default:
        return 1;
    }
}

SstarSimNet *sstar_sim_net_new(const uint8_t *fb, size_t len,
                               SstarSimFormat format, const char **why)
{
    Fb file = { .d = fb, .len = len }, *f = &file;
    SstarSimNet *net = g_new0(SstarSimNet, 1);
    Vec codes, graphs, buffers, tensors, ops, in, out;
    const char *bad = NULL;
    size_t start = format == SSTAR_SIM_I6C ? 0 : FILE_GRAPH, root, graph;
    bool ifado = format == SSTAR_SIM_IFADO, i6e = format == SSTAR_SIM_I6E;
    int i, j;

    net->format = format;
    if (len < start + 8 || memcmp(fb + start + 4,
                                        i6e ? "TFL3" : "SIM2", 4)) {
        bad = "no graph";
        goto fail;
    }
    root = fb_ref(f, start);
    codes = fb_vec(f, root, 1, 4);
    graphs = fb_vec(f, root, 2, 4);
    buffers = fb_vec(f, root, 4, 4);
    if (f->bad || graphs.n != 1) {
        bad = "not one graph";
        goto fail;
    }
    graph = fb_ref(f, graphs.at);
    tensors = fb_vec(f, graph, 0, 4);
    in = fb_vec(f, graph, 1, 4);
    out = fb_vec(f, graph, 2, 4);
    ops = fb_vec(f, graph, 3, 4);
    if (f->bad || !tensors.n || tensors.n > MAX_TENSORS || !ops.n ||
        ops.n > MAX_OPS || in.n != 1 || !out.n || out.n > MAX_INPUTS) {
        bad = "the graph's size";
        goto fail;
    }
    net->n_tensors = tensors.n;
    net->tensors = g_new0(Tensor, tensors.n);
    for (i = 0; i < tensors.n && !bad; i++) {
        bad = tensor_load(f, &net->tensors[i],
                          fb_ref(f, tensors.at + 4 * i), buffers, format);
    }
    net->input = fb_u32(f, in.at);
    net->n_outputs = out.n;
    for (i = 0; i < out.n; i++) {
        net->outputs[i] = fb_u32(f, out.at + 4 * i);
        if ((uint32_t)net->outputs[i] >= tensors.n) {
            bad = "an output";
        }
    }
    if (!bad && (uint32_t)net->input < tensors.n &&
        net->tensors[net->input].type != T_UINT8) {
        bad = "the input is not a picture";
    }
    if (bad || f->bad || (uint32_t)net->input >= tensors.n ||
        !has_values(&net->tensors[net->input])) {
        bad = bad ?: "the input";
        goto fail;
    }
    {
        size_t t = fb_ref(f, tensors.at + 4 * net->input);
        const SstarSimTensor *x = &net->tensors[net->input].t;

        if (fb_byte(f, t, 8) != (i6e ? 0 : INPUT_NV12) ||
            fb_byte(f, t, 11) != (ifado || i6e ? 0 : TRAINED_RGB) ||
            x->nd != 4 || x->dim[0] != 1 || x->dim[3] != 3 ||
            (x->dim[1] | x->dim[2]) & 1) {
            bad = "the input's format";
            goto fail;
        }
    }
    net->tensors[net->input].set = true;
    net->ops = g_new0(Op, ops.n);
    for (i = 0; i < ops.n; i++) {
        Op *op = &net->ops[net->n_ops++];
        size_t t = fb_ref(f, ops.at + 4 * i), options;
        uint32_t code = fb_int(f, t, 0);
        Vec oi = fb_vec(f, t, 1, 4), oo = fb_vec(f, t, 2, 4);

        if (f->bad || code >= codes.n || !oi.n || oi.n > MAX_INPUTS ||
            !oo.n || oo.n > MAX_INPUTS) {
            bad = "an operator's inputs";
            goto fail;
        }
        op->code = i6e ? fb_byte(f, fb_ref(f, codes.at + 4 * code), 0) :
                   fb_int(f, fb_ref(f, codes.at + 4 * code), 3);
        if (op->code == OP_CUSTOM) {
            op->code = custom_code(f, fb_ref(f, codes.at + 4 * code));
            if (op->code < 0 || (!ifado && op->code != OP_CUSTOM)) {
                bad = "a custom operator";
                goto fail;
            }
        }
        op->n_in = oi.n;
        for (j = 0; j < oi.n; j++) {
            op->in[j] = fb_u32(f, oi.at + 4 * j);
            if ((uint32_t)op->in[j] >= tensors.n) {
                bad = "an operator's inputs";
                goto fail;
            }
        }
        /* inputs made before they are used, each tensor made once */
        for (j = 0; j < data_inputs(op); j++) {
            if (!net->tensors[op->in[j]].set &&
                !tensor_constant(&net->tensors[op->in[j]], format)) {
                bad = "the operators' order";
                goto fail;
            }
        }
        op->n_out = oo.n;
        for (j = 0; j < oo.n; j++) {
            Tensor *o;

            op->outs[j] = fb_u32(f, oo.at + 4 * j);
            o = &net->tensors[(uint32_t)op->outs[j] < tensors.n ?
                              op->outs[j] : 0];
            if ((uint32_t)op->outs[j] >= tensors.n || o->set ||
                !(op->code == OP_FIX2FLOAT ? o->type == T_FLOAT32 :
                  has_values(o))) {
                bad = "an operator's output";
                goto fail;
            }
            o->set = true;
        }
        op->out = op->outs[0];
        options = fb_field(f, t, 4);
        bad = op_load(f, net, op, options ? fb_ref(f, options) : t,
                      fb_vec(f, t, 5, 1));
        if (bad || f->bad) {
            goto fail;
        }
    }
    for (i = 0; i < out.n; i++) {
        if (!net->tensors[net->outputs[i]].set) {
            bad = "an output";
            goto fail;
        }
    }
    for (i = 0; i < tensors.n; i++) {
        Tensor *t = &net->tensors[i];

        if (t->set) {
            net->total += t->t.count;
            if (net->total > MAX_TOTAL) {
                bad = "the network's size";
                goto fail;
            }
            t->data = g_new0(int16_t, t->t.count);
            t->t.data = t->data;
            t->t.scale = t->scale;
            if (t->constant) {
                constant_load(f, t);
            }
        }
    }
    return net;
fail:
    *why = f->option ? "a custom operator's options" :
           f->bad ? "an offset past the end" : bad;
    sstar_sim_net_free(net);
    return NULL;
}

void sstar_sim_net_free(SstarSimNet *net)
{
    int i;

    if (!net) {
        return;
    }
    for (i = 0; i < net->n_ops; i++) {
        g_free(net->ops[i].weights);
        g_free(net->ops[i].bias);
        g_free(net->ops[i].mult);
        g_free(net->ops[i].before);
        g_free(net->ops[i].after);
    }
    for (i = 0; net->tensors && i < net->n_tensors; i++) {
        g_free(net->tensors[i].data);
        g_free(net->tensors[i].name);
    }
    g_free(net->tensors);
    g_free(net->ops);
    g_free(net);
}

size_t sstar_sim_net_input_bytes(SstarSimNet *net)
{
    const SstarSimTensor *x = &net->tensors[net->input].t;

    if (net->format == SSTAR_SIM_I6E) {
        return (size_t)x->dim[1] * x->dim[2] * 4;
    }
    return (size_t)x->dim[1] * 3 / 2 * QEMU_ALIGN_UP(x->dim[2], NV12_PITCH);
}

const SstarSimTensor *sstar_sim_net_input(SstarSimNet *net)
{
    return &net->tensors[net->input].t;
}

int sstar_sim_net_outputs(SstarSimNet *net)
{
    return net->n_outputs;
}

const SstarSimTensor *sstar_sim_net_output(SstarSimNet *net, int n)
{
    return &net->tensors[net->outputs[n]].t;
}

static bool cancelled(SstarSimNet *net)
{
    return qatomic_read(net->cancel);
}

static int16_t clamp_to(const Tensor *t, int64_t v)
{
    if (t->type == T_UINT8) {
        return MIN(MAX(v, 0), UINT8_MAX);
    }
    return MIN(MAX(v, t->relu ? 0 : INT16_MIN), INT16_MAX);
}

static int64_t shift_round(int64_t v, int n)
{
    return n ? (v + (1LL << (n - 1))) >> n : v;
}

static int64_t dot(const int16_t *a, const int8_t *b, int n)
{
    int64_t total = 0;
    int i, end;

    for (i = 0; i < n;) {
        int32_t sum = 0;        /* 512 products fit */

        for (end = MIN(n, i + 512); i < end; i++) {
            sum += a[i] * b[i];
        }
        total += sum;
    }
    return total;
}

static void run_conv(SstarSimNet *net, Op *op)
{
    Tensor *x = &net->tensors[op->in[0]], *o = &net->tensors[op->out];
    int ih = x->t.dim[1], iw = x->t.dim[2], ci = x->t.dim[3];
    int oh = o->t.dim[1], ow = o->t.dim[2], n = o->t.dim[3];
    size_t size = (size_t)op->kh * op->kw * ci;
    g_autofree int16_t *patch = g_new(int16_t, size);
    int16_t *to = o->data;
    int r, c, y, i, f;

    for (r = 0; r < oh; r++) {
        for (c = 0; c < ow; c++) {
            const int16_t *in = patch;

            if (cancelled(net)) {
                return;
            }
            if (size == ci) {
                in = x->data + ((size_t)r * op->sh * iw + c * op->sw) * ci;
            } else {
                for (y = 0; y < op->kh; y++) {
                    for (i = 0; i < op->kw; i++) {
                        int py = r * op->sh - op->top + y;
                        int px = c * op->sw - op->left + i;
                        int16_t *p = patch + (size_t)(y * op->kw + i) * ci;

                        if (py < 0 || py >= ih || px < 0 || px >= iw) {
                            for (f = 0; f < ci; f++) {
                                p[f] = x->t.zero;
                            }
                        } else {
                            memcpy(p, x->data + ((size_t)py * iw + px) * ci,
                                   ci * sizeof(*p));
                        }
                    }
                }
            }
            for (f = 0; f < n; f++) {
                int64_t v = dot(in, op->weights + f * size, size);

                v = shift_round(v, op->before[f]) + op->bias[f];
                *to++ = clamp_to(o, shift_round(v * op->mult[f],
                                                op->after[f]));
            }
        }
    }
}

/* To the output's type, to nearest */
static int16_t quantise(const Tensor *t, double v)
{
    return clamp_to(t, MIN(MAX(floor(v + 0.5), -1e9), 1e9));
}

static void run_binary(SstarSimNet *net, Op *op)
{
    Tensor *a = &net->tensors[op->in[0]], *b = &net->tensors[op->in[1]];
    Tensor *o = &net->tensors[op->out];
    double ka = (double)a->scale / o->scale, kb = (double)b->scale / o->scale;
    double k = (double)a->scale * b->scale / o->scale;
    size_t i;

    if (op->code == OP_SUB) {
        kb = -kb;
    }
    for (i = 0; i < o->t.count; i++) {
        double p = a->data[a->t.count == 1 ? 0 : i] - a->t.zero;
        double q = b->data[b->t.count == 1 ? 0 : i] - b->t.zero;

        o->data[i] = quantise(o, (op->code == OP_MUL ? p * q * k :
                                  p * ka + q * kb) + o->t.zero);
    }
}

static void run_logistic(SstarSimNet *net, Op *op)
{
    Tensor *x = &net->tensors[op->in[0]], *o = &net->tensors[op->out];
    size_t i;

    for (i = 0; i < o->t.count; i++) {
        double v = (double)(x->data[i] - x->t.zero) * x->scale;

        o->data[i] = quantise(o, 1 / (1 + exp(-v)) / o->scale + o->t.zero);
    }
}

static void run_leaky_relu(SstarSimNet *net, Op *op)
{
    Tensor *x = &net->tensors[op->in[0]], *o = &net->tensors[op->out];
    double k = (double)x->scale / o->scale;
    size_t i;

    for (i = 0; i < o->t.count; i++) {
        int v = x->data[i] - x->t.zero;

        o->data[i] = quantise(o, v * (v < 0 ? k * op->slope : k) +
                                 o->t.zero);
    }
}

static void run_tile(SstarSimNet *net, Op *op)
{
    Tensor *x = &net->tensors[op->in[0]], *o = &net->tensors[op->out];
    int nd = x->t.nd, at[MAX_DIMS] = { 0 }, d;
    size_t step[MAX_DIMS], i;

    for (d = nd - 1, i = 1; d >= 0; d--) {
        step[d] = i;
        i *= x->t.dim[d];
    }
    for (i = 0; i < o->t.count; i++) {
        size_t from = 0;

        for (d = 0; d < nd; d++) {
            from += at[d] % x->t.dim[d] * step[d];
        }
        o->data[i] = x->data[from];
        for (d = nd - 1; d >= 0 && ++at[d] == o->t.dim[d]; d--) {
            at[d] = 0;
        }
    }
}

static void run_unpack(SstarSimNet *net, Op *op)
{
    Tensor *x = &net->tensors[op->in[0]];
    int row = x->t.dim[x->t.nd - 1], i, c;
    size_t r;

    for (r = 0; r < x->t.count / row; r++) {
        const int16_t *in = x->data + r * row, *s = in + op->unpack.scores;
        double v[7];

        for (i = 0; i < 5; i++) {
            v[i] = in[op->unpack.column[i]] * (double)x->scale;
        }
        for (i = 0, c = 1; c < op->unpack.classes; c++) {
            i = s[c] > s[i] ? c : i;
        }
        v[5] = s[i] * (double)x->scale;
        v[6] = i;
        for (i = 0; i < 7; i++) {
            Tensor *o = &net->tensors[op->outs[i]];

            o->data[r] = quantise(o, v[i] / o->scale);
        }
    }
}

typedef struct Candidate {
    int16_t confidence;
    uint32_t at;
} Candidate;

static int candidate_order(const void *a, const void *b)
{
    const Candidate *p = a, *q = b;

    return p->confidence != q->confidence ?
           (p->confidence < q->confidence ? 1 : -1) :
           (p->at > q->at ? 1 : -1);
}

static double box_area(const double *b)
{
    return MAX(b[NMS_X2] - b[NMS_X1], 0) * MAX(b[NMS_Y2] - b[NMS_Y1], 0);
}

static double box_iou(const double *a, const double *b)
{
    double both[4] = {
        MAX(a[NMS_X1], b[NMS_X1]), MAX(a[NMS_Y1], b[NMS_Y1]),
        MIN(a[NMS_X2], b[NMS_X2]), MIN(a[NMS_Y2], b[NMS_Y2]),
    };
    double shared = box_area(both), all = box_area(a) + box_area(b) - shared;

    return all > 0 ? shared / all : 0;
}

static void run_nms(SstarSimNet *net, Op *op)
{
    static const int order[4] = { NMS_Y1, NMS_X1, NMS_Y2, NMS_X2 };
    const Nms *n = &op->nms;
    Tensor *in[NMS_INPUTS], *out[NMS_OUTPUTS];
    g_autofree Candidate *cand = NULL;
    g_autofree double *kept = g_new(double, 4 * (size_t)n->max);
    size_t count = 0, i;
    int done = 0, k;

    for (k = 0; k < NMS_INPUTS; k++) {
        in[k] = &net->tensors[n->in[k]];
    }
    for (k = 0; k < NMS_OUTPUTS; k++) {
        out[k] = &net->tensors[n->out[k]];
        memset(out[k]->data, 0, out[k]->t.count * sizeof(int16_t));
    }
    cand = g_new(Candidate, in[0]->t.count);
    for (i = 0; i < in[0]->t.count; i++) {
        int16_t c = in[NMS_CONFIDENCE]->data[i];

        if ((double)c * in[NMS_CONFIDENCE]->scale >= n->score) {
            cand[count++] = (Candidate) { c, i };
        }
    }
    qsort(cand, count, sizeof(*cand), candidate_order);
    for (i = 0; i < count && done < n->max; i++) {
        double *box = kept + 4 * done;
        uint32_t at = cand[i].at;

        if (cancelled(net)) {
            return;
        }
        for (k = 0; k < 4; k++) {
            box[k] = (double)in[k]->data[at] * in[k]->scale;
        }
        for (k = 0; k < done && box_iou(kept + 4 * k, box) <= n->iou; k++) {
            ;
        }
        if (k < done) {
            continue;
        }
        for (k = 0; k < 4; k++) {
            out[NMS_BOXES]->data[4 * done + k] =
                quantise(out[NMS_BOXES], MIN(MAX(box[order[k]], 0), n->clip) /
                                         out[NMS_BOXES]->scale);
        }
        out[NMS_CLASSES]->data[done] =
            quantise(out[NMS_CLASSES], (double)in[NMS_CLASS]->data[at] *
                     in[NMS_CLASS]->scale / out[NMS_CLASSES]->scale);
        out[NMS_SCORES]->data[done] =
            quantise(out[NMS_SCORES], (double)in[NMS_SCORE]->data[at] *
                     in[NMS_SCORE]->scale / out[NMS_SCORES]->scale);
        done++;
    }
    out[NMS_COUNT]->data[0] = quantise(out[NMS_COUNT],
                                       done / (double)out[NMS_COUNT]->scale);
}

static void run_concatenation(SstarSimNet *net, Op *op)
{
    Tensor *o = &net->tensors[op->out];
    size_t step = 1, row, rows, at = 0, r, c;
    int i;

    for (i = op->axis + 1; i < o->t.nd; i++) {
        step *= o->t.dim[i];
    }
    row = step * o->t.dim[op->axis];
    rows = o->t.count / row;

    for (i = 0; i < op->n_in; i++) {
        Tensor *x = &net->tensors[op->in[i]];
        double k = (double)x->scale / o->scale;
        size_t n = x->t.count / rows;

        for (r = 0; r < rows; r++) {
            for (c = 0; c < n; c++) {
                int v = x->data[r * n + c] - x->t.zero;

                o->data[r * row + at + c] = quantise(o, v * k + o->t.zero);
            }
        }
        at += n;
    }
}

static void run_pool(SstarSimNet *net, Op *op)
{
    Tensor *x = &net->tensors[op->in[0]], *o = &net->tensors[op->out];
    int h = x->t.dim[1], w = x->t.dim[2], n = x->t.dim[3];
    int r, c, i, y, z;

    for (r = 0; r < h; r++) {
        for (c = 0; c < w; c++) {
            int16_t *to = o->data + ((size_t)r * w + c) * n;

            for (i = 0; i < n; i++) {
                to[i] = INT16_MIN;
            }
            for (y = MAX(0, r - op->kh / 2); y <= MIN(h - 1, r + op->kh / 2);
                 y++) {
                if (cancelled(net)) {
                    return;
                }
                for (z = MAX(0, c - op->kw / 2);
                     z <= MIN(w - 1, c + op->kw / 2); z++) {
                    const int16_t *in = x->data + ((size_t)y * w + z) * n;

                    for (i = 0; i < n; i++) {
                        to[i] = MAX(to[i], in[i]);
                    }
                }
            }
        }
    }
}

static void run_resize(SstarSimNet *net, Op *op)
{
    Tensor *x = &net->tensors[op->in[0]], *o = &net->tensors[op->out];
    int n = x->t.dim[3], r, c;
    int16_t *to = o->data;

    for (r = 0; r < o->t.dim[1]; r++) {
        int64_t y = (int64_t)r * x->t.dim[1] / o->t.dim[1];

        for (c = 0; c < o->t.dim[2]; c++, to += n) {
            int64_t z = (int64_t)c * x->t.dim[2] / o->t.dim[2];

            memcpy(to, x->data + (y * x->t.dim[2] + z) * n, n * sizeof(*to));
        }
    }
}

static void run_transpose(SstarSimNet *net, Op *op)
{
    Tensor *x = &net->tensors[op->in[0]], *o = &net->tensors[op->out];
    size_t step[MAX_DIMS], from = 0, i;
    int nd = x->t.nd, at[MAX_DIMS] = { 0 }, d;

    for (d = nd - 1, i = 1; d >= 0; d--) {
        step[d] = i;
        i *= x->t.dim[d];
    }
    for (i = 0; i < o->t.count; i++) {
        o->data[i] = x->data[from];
        for (d = nd - 1; d >= 0; d--) {
            from += step[op->perm[d]];
            if (++at[d] < o->t.dim[d]) {
                break;
            }
            from -= step[op->perm[d]] * at[d];
            at[d] = 0;
        }
    }
}

static void load_bgra(Tensor *t, const uint8_t *in)
{
    int16_t *to = t->data, *end = to + t->t.count;

    for (; to < end; to += 3, in += 4) {
        to[0] = in[2];
        to[1] = in[1];
        to[2] = in[0];
    }
}

/* NV12 to the RGB the network was trained on */
static void load_nv12(Tensor *t, const uint8_t *in)
{
    int h = t->t.dim[1], w = t->t.dim[2], r, c;
    size_t pitch = QEMU_ALIGN_UP(w, NV12_PITCH);
    int16_t *to = t->data;

    for (r = 0; r < h; r++) {
        const uint8_t *luma = in + r * pitch;
        const uint8_t *chroma = in + (h + r / 2) * pitch;

        for (c = 0; c < w; c++, to += 3) {
            int y = luma[c], u = chroma[c & ~1] - 128;
            int v = chroma[c | 1] - 128;

            to[0] = MIN(MAX(y + ((1613 * v + 512) >> 10), 0), 255);
            to[1] = MIN(MAX(y - ((192 * u + 479 * v + 512) >> 10), 0), 255);
            to[2] = MIN(MAX(y + ((1900 * u + 512) >> 10), 0), 255);
        }
    }
}

void sstar_sim_net_run(SstarSimNet *net, const uint8_t *in, const bool *cancel)
{
    int i;

    net->cancel = cancel;
    if (net->format == SSTAR_SIM_I6E) {
        load_bgra(&net->tensors[net->input], in);
    } else {
        load_nv12(&net->tensors[net->input], in);
    }
    for (i = 0; i < net->n_ops && !cancelled(net); i++) {
        Op *op = &net->ops[i];

        switch (op->code) {
        case OP_CONV_2D:
            run_conv(net, op);
            break;
        case OP_ADD:
        case OP_SUB:
        case OP_MUL:
            run_binary(net, op);
            break;
        case OP_LOGISTIC:
            run_logistic(net, op);
            break;
        case OP_UNPACK:
            run_unpack(net, op);
            break;
        case OP_NMS:
            run_nms(net, op);
            break;
        case OP_CONCATENATION:
            run_concatenation(net, op);
            break;
        case OP_MAX_POOL_2D:
            run_pool(net, op);
            break;
        case OP_RESIZE_NEAREST:
            run_resize(net, op);
            break;
        case OP_CUSTOM:
        case OP_FIX2FLOAT:      /* the scale does it */
            memcpy(net->tensors[op->out].data,
                   net->tensors[op->in[0]].data,
                   net->tensors[op->out].t.count * sizeof(int16_t));
            break;
        case OP_LEAKY_RELU:
            run_leaky_relu(net, op);
            break;
        case OP_TILE:
            run_tile(net, op);
            break;
        case OP_TRANSPOSE:
            run_transpose(net, op);
            break;
        }
    }
}
