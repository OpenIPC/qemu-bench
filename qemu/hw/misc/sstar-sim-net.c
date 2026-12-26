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
#include "qemu/bswap.h"
#include "hw/misc/sstar-sim-net.h"

#define MAX_TENSORS     4096
#define MAX_OPS         4096
#define MAX_PARTS       4096
#define MAX_ELEMENTS    (32 * 1024 * 1024)
#define MAX_TOTAL       (128 * 1024 * 1024)     /* values and weights */
#define MAX_WORK        (16LL << 30)            /* multiply-adds */
#define MAX_FILTERS     4096
#define MAX_DIMS        6
#define MAX_INPUTS      8
#define PART_ALIGN      32
#define NV12_PITCH      16

#define INPUT_NV12      5
#define TRAINED_RGB     1

enum { T_INT32 = 2, T_UINT8 = 3, T_INT16 = 7, T_INT8 = 9 };

/* tflite::BuiltinOperator */
enum {
    OP_ADD = 0, OP_CONCATENATION = 2, OP_CONV_2D = 3, OP_MAX_POOL_2D = 17,
    OP_CUSTOM = 32, OP_TRANSPOSE = 39, OP_RESIZE_NEAREST = 97,
};

typedef struct Fb {
    const uint8_t *d;
    size_t len;
    bool bad;
} Fb;

typedef struct Vec {
    size_t at;
    uint32_t n;
} Vec;

typedef struct Tensor {
    SstarSimTensor t;
    int type;
    float scale;
    bool relu;
    Vec raw;                    /* a constant's bytes in the file */
    Vec low, high, scales;      /* recorded, one or one a filter */
    int16_t *data;
    bool set;
} Tensor;

typedef struct Op {
    int code;
    int n_in, in[MAX_INPUTS], out;
    /* convolutions and pools */
    int kh, kw, sh, sw, top, left;
    int8_t *weights;            /* filter, row, column, channel */
    int16_t *bias, *mult;
    uint8_t *before, *after;
    int perm[MAX_DIMS];
} Op;

struct SstarSimNet {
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

/*
 * Whether each filter's smallest and largest weight are the ones the file
 * records, give or take the rounding.  Weights in a wrong order are not.
 */
static bool weights_in_range(Fb *f, const Tensor *t, const int8_t *w, int n,
                             size_t size)
{
    size_t k;
    int i;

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
        if (!(fabs(a - low) < 1.6 && fabs(b - high) < 1.6)) {
            return false;
        }
    }
    return true;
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
                           int n, int ci)
{
    Vec raw = t->raw;
    Vec v = fb_vec(f, options, 40, 4);
    g_autofree Part *parts = NULL;
    const int8_t *w = (const int8_t *)f->d + raw.at;
    int k = op->kh * op->kw, count = 0, found = 0, i, g, c;
    size_t size = (size_t)k * ci;
    bool marked = false;
    bool ranges = t->low.n == n && t->high.n == n && t->scales.n == n;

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
    if (count == 1) {
        int step = single_step(parts[0].bytes, n, k, ci);

        if (step < 0) {
            return false;
        }
        parts_copy(op->weights, w, parts, 1, n, k, ci, n, ci, step);
        return !ranges || weights_in_range(f, t, op->weights, n, size);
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
            } else if (weights_in_range(f, t, op->weights, n, size)) {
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
    int n, ci, i;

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
    if (op->left < 0 || op->left >= op->kw || op->top < 0 ||
        op->top >= op->kh || fb_int(f, options, 7) != op->left ||
        fb_int(f, options, 9) != op->top ||
        o->t.dim[1] != (x->t.dim[1] + 2 * op->top - op->kh) / op->sh + 1 ||
        o->t.dim[2] != (x->t.dim[2] + 2 * op->left - op->kw) / op->sw + 1) {
        return "a convolution's padding";
    }
    if (b->raw.n < (size_t)n * 6 || !w->raw.n) {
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
        op->mult[i] = lduw_le_p(r + 2 * n + 2 * i);
        op->before[i] = r[4 * n + i];
        op->after[i] = r[5 * n + i];
        if (op->before[i] > 31 || op->after[i] > 47) {
            return "a convolution's shifts";
        }
    }
    if (!weights_unpack(f, op, w, options, n, ci)) {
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
    return a->type == b->type && a->scale == b->scale;
}

static const char *op_load(Fb *f, SstarSimNet *net, Op *op, size_t options)
{
    Tensor *x = &net->tensors[op->in[0]], *o = &net->tensors[op->out], *c;
    int i, sum = 0, seen = 0;

    switch (op->code) {
    case OP_CONV_2D:
        return conv_load(f, net, op, options);
    case OP_ADD:
        if (op->n_in != 2 || !same_shape(x, o) ||
            !same_shape(&net->tensors[op->in[1]], o)) {
            return "an addition's shape";
        }
        return NULL;
    case OP_CONCATENATION:
        for (i = 0; i < op->n_in; i++) {
            c = &net->tensors[op->in[i]];
            if (c->t.nd != o->t.nd || o->t.nd < 2 ||
                memcmp(c->t.dim, o->t.dim, sizeof(int) * (o->t.nd - 1))) {
                return "a concatenation's shape";
            }
            sum += c->t.dim[c->t.nd - 1];
        }
        return sum == o->t.dim[o->t.nd - 1] ? NULL :
               "a concatenation's shape";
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
    case OP_CUSTOM:             /* a reshape: see custom_known() */
        return x->t.count == o->t.count && same_values(x, o) ? NULL :
               "a reshape's size";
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

/* Custom operators go by name, and one is known */
static bool custom_known(Fb *f, size_t code)
{
    static const char name[] = "Reshape_Alias";
    Vec v = fb_vec(f, code, 1, 1);

    return v.n == strlen(name) && !memcmp(f->d + v.at, name, v.n);
}

static const char *tensor_load(Fb *f, Tensor *t, size_t at, Vec buffers)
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
    t->t.bytes = t->type == T_UINT8 || t->type == T_INT8 ? 1 : 2;
    if (q) {
        q = fb_ref(f, q);
        t->low = fb_vec(f, q, 0, 4);
        t->high = fb_vec(f, q, 1, 4);
        t->scales = fb_vec(f, q, 2, 4);
        t->relu = t->low.n == 1 && fb_float(f, t->low.at) >= 0;
        t->scale = t->scales.n ? fb_float(f, t->scales.at) : 0;
    }
    if (buffer >= buffers.n) {
        return "a tensor's buffer";
    }
    t->raw = fb_vec(f, fb_ref(f, buffers.at + 4 * buffer), 0, 1);
    return NULL;
}

static bool has_values(const Tensor *t)
{
    return (t->type == T_UINT8 || t->type == T_INT16) && t->scale > 0 &&
           isfinite(t->scale);
}

SstarSimNet *sstar_sim_net_new(const uint8_t *fb, size_t len,
                               const char **why)
{
    Fb file = { .d = fb, .len = len }, *f = &file;
    SstarSimNet *net = g_new0(SstarSimNet, 1);
    Vec codes, graphs, buffers, tensors, ops, in, out;
    const char *bad = NULL;
    size_t root, graph;
    int i, j;

    if (len < 8 || memcmp(fb + 4, "SIM2", 4)) {
        bad = "no SIM2 graph";
        goto fail;
    }
    root = fb_ref(f, 0);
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
                          fb_ref(f, tensors.at + 4 * i), buffers);
    }
    net->input = fb_u32(f, in.at);
    net->n_outputs = out.n;
    for (i = 0; i < out.n; i++) {
        net->outputs[i] = fb_u32(f, out.at + 4 * i);
        if ((uint32_t)net->outputs[i] >= tensors.n) {
            bad = "an output";
        }
    }
    if (bad || f->bad || (uint32_t)net->input >= tensors.n ||
        net->tensors[net->input].type != T_UINT8 ||
        !has_values(&net->tensors[net->input])) {
        bad = bad ?: "the input";
        goto fail;
    }
    {
        size_t t = fb_ref(f, tensors.at + 4 * net->input);
        const SstarSimTensor *x = &net->tensors[net->input].t;

        if (fb_byte(f, t, 8) != INPUT_NV12 ||
            fb_byte(f, t, 11) != TRAINED_RGB || x->nd != 4 ||
            x->dim[0] != 1 || x->dim[3] != 3 || (x->dim[1] | x->dim[2]) & 1) {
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
            oo.n != 1) {
            bad = "an operator's inputs";
            goto fail;
        }
        op->code = fb_int(f, fb_ref(f, codes.at + 4 * code), 3);
        if (op->code == OP_CUSTOM &&
            !custom_known(f, fb_ref(f, codes.at + 4 * code))) {
            bad = "a custom operator";
            goto fail;
        }
        op->n_in = oi.n;
        for (j = 0; j < oi.n; j++) {
            op->in[j] = fb_u32(f, oi.at + 4 * j);
            if ((uint32_t)op->in[j] >= tensors.n) {
                bad = "an operator's inputs";
                goto fail;
            }
        }
        op->out = fb_u32(f, oo.at);
        /* inputs made before they are used, each tensor made once */
        for (j = 0; j < (op->code == OP_ADD || op->code == OP_CONCATENATION ?
                         oi.n : 1); j++) {
            if (!net->tensors[op->in[j]].set) {
                bad = "the operators' order";
                goto fail;
            }
        }
        if ((uint32_t)op->out >= tensors.n || net->tensors[op->out].set ||
            !has_values(&net->tensors[op->out])) {
            bad = "an operator's output";
            goto fail;
        }
        net->tensors[op->out].set = true;
        options = fb_field(f, t, 4);
        bad = op_load(f, net, op, options ? fb_ref(f, options) : t);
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
        }
    }
    return net;
fail:
    *why = f->bad ? "an offset past the end" : bad;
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
    }
    g_free(net->tensors);
    g_free(net->ops);
    g_free(net);
}

size_t sstar_sim_net_input_bytes(SstarSimNet *net)
{
    const SstarSimTensor *x = &net->tensors[net->input].t;

    return (size_t)x->dim[1] * 3 / 2 * QEMU_ALIGN_UP(x->dim[2], NV12_PITCH);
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
                            memset(p, 0, ci * sizeof(*p));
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

static void run_add(SstarSimNet *net, Op *op)
{
    Tensor *a = &net->tensors[op->in[0]], *b = &net->tensors[op->in[1]];
    Tensor *o = &net->tensors[op->out];
    double ka = (double)a->scale / o->scale, kb = (double)b->scale / o->scale;
    size_t i;

    for (i = 0; i < o->t.count; i++) {
        o->data[i] = clamp_to(o, MIN(MAX(floor(a->data[i] * ka +
                                               b->data[i] * kb + 0.5),
                                         -1e9), 1e9));
    }
}

static void run_concatenation(SstarSimNet *net, Op *op)
{
    Tensor *o = &net->tensors[op->out];
    int row = o->t.dim[o->t.nd - 1], at = 0, i, c;
    size_t rows = o->t.count / row, r;

    for (i = 0; i < op->n_in; i++) {
        Tensor *x = &net->tensors[op->in[i]];
        double k = (double)x->scale / o->scale;
        int n = x->t.dim[x->t.nd - 1];

        for (r = 0; r < rows; r++) {
            for (c = 0; c < n; c++) {
                double v = floor(x->data[r * n + c] * k + 0.5);

                o->data[r * row + at + c] = clamp_to(o, MIN(MAX(v, -1e9),
                                                            1e9));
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

/* NV12 to the RGB the network was trained on */
static void load_input(Tensor *t, const uint8_t *in)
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
    load_input(&net->tensors[net->input], in);
    for (i = 0; i < net->n_ops && !cancelled(net); i++) {
        Op *op = &net->ops[i];

        switch (op->code) {
        case OP_CONV_2D:
            run_conv(net, op);
            break;
        case OP_ADD:
            run_add(net, op);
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
            memcpy(net->tensors[op->out].data,
                   net->tensors[op->in[0]].data,
                   net->tensors[op->out].t.count * sizeof(int16_t));
            break;
        case OP_TRANSPOSE:
            run_transpose(net, op);
            break;
        }
    }
}
