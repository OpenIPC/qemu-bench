/*
 * A minimal HEVC intra encoder for the HEVC engine models (xm-hevc).
 *
 * Every picture is an IDR access unit with its own VPS, SPS and PPS, one I
 * slice, 16x16 CTBs each split into four 8x8 coding units.  Every CU is
 * 2Nx2N intra DC (chroma: DM, so DC too) with one transform unit -- an 8x8
 * luma and two 4x4 chroma blocks -- that carries only its DC coefficient.
 * So the picture comes out at 8x8 (chroma 4x4) block resolution, which is
 * plenty for a test pattern.  PCM, sign hiding and transform skip are off,
 * QP deltas cap the QP (HEVC_QP_MAX), and the encoder reconstructs exactly as a
 * decoder does (ITU-T H.265 8.4.4.2: reference sample availability and
 * substitution, DC prediction with its edge filter; 8.6.2-8.6.4: scaling
 * and the inverse transform of a DC-only block), so intra prediction never
 * drifts and the decoded picture equals the reconstruction.
 *
 * Engines that ask for it (HevcEncParams.inter) get P slices with real inter
 * coding instead: hevc-enc-inter.c.inc.
 *
 * The CABAC engine is H.264's (the arithmetic coder is the same), copied
 * from hantro-h264.c with its x264-derived tables; the contexts and their
 * I-slice init values are HEVC's (Tables 9-5 to 9-37).
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/thread.h"
#include "qemu/atomic.h"
#include <math.h>
/* SSE2 is part of the x86-64 ABI. Keep the C path testable on this host. */
#if defined(HOST_X86_64) && !defined(HEVC_DISABLE_SIMD)
#define HEVC_SSE2
#include <emmintrin.h>
#endif
#include "hevc-enc.h"
#include "hantro-h264-tables.h"

/* ---- bit writer ---------------------------------------------------------- */

typedef struct BitWriter {
    uint8_t *p;
    size_t n, cap;
    uint32_t acc;
    int bits;
} BitWriter;

static void bw_bits(BitWriter *w, uint32_t v, int n)
{
    while (n--) {
        w->acc = (w->acc << 1) | ((v >> n) & 1);
        if (++w->bits == 8) {
            if (w->n < w->cap) {
                w->p[w->n] = w->acc;
            }
            w->n++;
            w->acc = w->bits = 0;
        }
    }
}

static void bw_ue(BitWriter *w, uint32_t v)
{
    int len = 0;
    uint32_t t = v + 1;

    while (t >> (len + 1)) {
        len++;
    }
    bw_bits(w, 0, len);
    bw_bits(w, v + 1, len + 1);
}

static void bw_se(BitWriter *w, int32_t v)
{
    bw_ue(w, v > 0 ? 2 * v - 1 : -2 * v);
}

static void bw_trailing(BitWriter *w)
{
    bw_bits(w, 1, 1);
    while (w->bits) {
        bw_bits(w, 0, 1);
    }
}

/* ---- CABAC engine (as hantro-h264.c) ------------------------------------- */

enum {
    CTX_SPLIT_CU = 0,           /* 3 */
    CTX_PART_MODE = 3,
    CTX_PREV_INTRA = 4,
    CTX_CHROMA_MODE = 5,
    CTX_CBF_LUMA = 6,           /* 2 */
    CTX_CBF_CHROMA = 8,         /* 4 */
    CTX_LAST_X = 12,            /* 18 */
    CTX_LAST_Y = 30,            /* 18 */
    CTX_GT1 = 48,               /* 24 */
    CTX_GT2 = 72,               /* 6 */
    CTX_CU_QP_DELTA = 78,       /* 2 */
    CTX_SKIP = 80,              /* 3, P slices */
    CTX_PRED_MODE = 83,         /* P slices */
    CTX_SAO_MERGE = 84,
    CTX_SAO_TYPE = 85,
    CTX_MERGE_IDX = 86,         /* P slices */
    CTX_SPLIT_TRAFO = 87,       /* 3 */
    CTX_TRANSFORM_SKIP = 90,    /* 2: luma, chroma */
    /* inter coding (hevc-enc-inter.c.inc) */
    CTX_MERGE_FLAG = 92,
    CTX_MVD_G0 = 93,            /* abs_mvd_greater0_flag */
    CTX_MVD_G1 = 94,            /* abs_mvd_greater1_flag */
    CTX_MVP = 95,               /* mvp_l0_flag */
    CTX_ROOT_CBF = 96,          /* rqt_root_cbf */
    CTX_CSBF = 97,              /* coded_sub_block_flag: 4 */
    CTX_SIG = 101,              /* sig_coeff_flag: 42 */
    CTX_INTER_PRED = 143,       /* inter_pred_idc: 5, B slices */
    CTX_NUM = 148
};

/* initValue, in the order above: initType 0 (I slices), 1 (P slices
 * with cabac_init_flag 0, which is what the XM libraries' P slice headers
 * say) and 2 (P slices with cabac_init_flag 1: Ingenic's libimp) */
static const uint8_t hevc_init[3][CTX_NUM] = { {
    139, 141, 157,                                      /* split_cu_flag */
    184,                                                /* part_mode */
    184,                                                /* prev_intra_luma */
    63,                                                 /* intra_chroma */
    111, 141,                                           /* cbf_luma */
    94, 138, 182, 154,                                  /* cbf_cb/cr */
    110, 110, 124, 125, 140, 153, 125, 127, 140, 109, 111, 143, 127, 111,
    79, 108, 123, 63,                                   /* last_x_prefix */
    110, 110, 124, 125, 140, 153, 125, 127, 140, 109, 111, 143, 127, 111,
    79, 108, 123, 63,                                   /* last_y_prefix */
    140, 92, 137, 138, 140, 152, 138, 139, 153, 74, 149, 92, 139, 107, 122,
    152, 140, 179, 166, 182, 140, 227, 122, 197,        /* greater1 */
    138, 153, 136, 167, 152, 152,                       /* greater2 */
    154, 154,                                           /* cu_qp_delta_abs */
    154, 154, 154,                                      /* (cu_skip_flag) */
    154,                                                /* (pred_mode) */
    153,                                                /* sao_merge */
    200,                                                /* sao_type_idx */
    154,                                                /* (merge_idx) */
    153, 138, 138,                                      /* split_transform */
    139, 139,                                           /* transform_skip */
    154,                                                /* (merge_flag) */
    154, 154,                                           /* (mvd g0, g1) */
    154,                                                /* (mvp_l0_flag) */
    154,                                                /* (rqt_root_cbf) */
    91, 171, 134, 141,                                  /* coded_sub_block */
    111, 111, 125, 110, 110, 94, 124, 108, 124, 107, 125, 141, 179, 153,
    125, 107, 125, 141, 179, 153, 125, 107, 125, 141, 179, 153, 125, 140,
    139, 182, 182, 152, 136, 152, 136, 153, 136, 139, 111, 136, 139, 111,
                                                        /* sig_coeff_flag */
    154, 154, 154, 154, 154,                            /* (inter_pred) */
}, {
    107, 139, 126,
    154,
    154,
    152,
    153, 111,
    149, 107, 167, 154,
    125, 110, 94, 110, 95, 79, 125, 111, 110, 78, 110, 111, 111, 95,
    94, 108, 123, 108,
    125, 110, 94, 110, 95, 79, 125, 111, 110, 78, 110, 111, 111, 95,
    94, 108, 123, 108,
    154, 196, 196, 167, 154, 152, 167, 182, 182, 134, 149, 136, 153, 121, 136,
    137, 169, 194, 166, 167, 154, 167, 137, 182,
    107, 167, 91, 122, 107, 167,
    154, 154,
    197, 185, 201,
    149,
    153,
    185,
    122,
    124, 138, 94,
    139, 139,
    110,
    140, 198,
    168,
    79,
    121, 140, 61, 154,
    155, 154, 139, 153, 139, 123, 123, 63, 153, 166, 183, 140, 136, 153,
    154, 166, 183, 140, 136, 153, 154, 166, 183, 140, 136, 153, 154, 170,
    153, 123, 123, 107, 121, 107, 121, 167, 151, 183, 140, 151, 183, 140,
    95, 79, 63, 31, 31,                                 /* inter_pred_idc */
}, {
    107, 139, 126,
    154,
    183,
    152,
    153, 111,
    149, 92, 167, 154,
    125, 110, 124, 110, 95, 94, 125, 111, 111, 79, 125, 126, 111, 111,
    79, 108, 123, 93,
    125, 110, 124, 110, 95, 94, 125, 111, 111, 79, 125, 126, 111, 111,
    79, 108, 123, 93,
    154, 196, 167, 167, 154, 152, 167, 182, 182, 134, 149, 136, 153, 121, 136,
    122, 169, 208, 166, 167, 154, 152, 167, 182,
    107, 167, 91, 107, 107, 167,
    154, 154,
    197, 185, 201,
    134,
    153,
    160,
    137,
    224, 167, 122,
    139, 139,
    154,
    169, 198,
    168,
    79,
    121, 140, 61, 154,
    170, 154, 139, 153, 139, 123, 123, 63, 124, 166, 183, 140, 136, 153,
    154, 166, 183, 140, 136, 153, 154, 166, 183, 140, 136, 153, 154, 170,
    153, 138, 138, 122, 121, 122, 121, 167, 151, 183, 140, 151, 183, 140,
    95, 79, 63, 31, 31,
}
};

typedef struct Cabac {
    uint8_t state[CTX_NUM];
    int low, range, queue, outstanding;
    uint8_t *p, *start, *end;
} Cabac;

static void cabac_init(Cabac *c, int qp, int init_type, uint8_t *p,
                       uint8_t *end)
{
    int i;

    for (i = 0; i < CTX_NUM; i++) {
        const int m = (hevc_init[init_type][i] >> 4) * 5 - 45;
        const int n = ((hevc_init[init_type][i] & 15) << 3) - 16;
        const int st = MIN(MAX(((m * MIN(MAX(qp, 0), 51)) >> 4) + n, 1), 126);
        c->state[i] = (MIN(st, 127 - st) << 1) | (st >> 6);
    }
    c->low = 0;
    c->range = 0x1fe;
    c->queue = -9;
    c->outstanding = 0;
    c->p = c->start = p;
    c->end = end;
}

static void cabac_put(Cabac *c, uint8_t b)
{
    if (c->p < c->end) {
        *c->p = b;
    }
    c->p++;
}

static void cabac_putbyte(Cabac *c)
{
    if (c->queue >= 0) {
        const int out = c->low >> (c->queue + 10);
        c->low &= (0x400 << c->queue) - 1;
        c->queue -= 8;
        if ((out & 0xff) == 0xff) {
            c->outstanding++;
        } else {
            const int carry = out >> 8;
            if (c->p > c->start && c->p - 1 < c->end) {
                c->p[-1] += carry;
            }
            while (c->outstanding > 0) {
                cabac_put(c, carry - 1);
                c->outstanding--;
            }
            cabac_put(c, out);
        }
    }
}

static void cabac_renorm(Cabac *c)
{
    const int shift = h264_cabac_renorm_shift[c->range >> 3];

    c->range <<= shift;
    c->low <<= shift;
    c->queue += shift;
    cabac_putbyte(c);
}

static void cabac_decision(Cabac *c, int ctx, int b)
{
    const int st = c->state[ctx];
    const int lps = h264_cabac_range_lps[st >> 1][(c->range >> 6) - 4];

    c->range -= lps;
    if (b != (st & 1)) {
        c->low += c->range;
        c->range = lps;
    }
    c->state[ctx] = h264_cabac_transition[st][b];
    cabac_renorm(c);
}

static void cabac_bypass(Cabac *c, int b)
{
    c->low <<= 1;
    c->low += b ? c->range : 0;
    c->queue += 1;
    cabac_putbyte(c);
}

static void cabac_terminate0(Cabac *c)
{
    c->range -= 2;
    cabac_renorm(c);
}

/* end_of_slice_segment_flag = 1, then flush (with the stop bit) */
static void cabac_flush(Cabac *c)
{
    c->low += c->range - 2;
    c->low |= 1;
    c->low <<= 9;
    c->queue += 9;
    cabac_putbyte(c);
    cabac_putbyte(c);
    c->low <<= -c->queue;
    c->low |= 1 << 10;
    c->queue = 0;
    cabac_putbyte(c);
    while (c->outstanding > 0) {
        cabac_put(c, 0xff);
        c->outstanding--;
    }
}

/* ---- residual: one DC coefficient (7.3.8.11, 9.3.3.11) -------------------- */

static void cabac_egk(Cabac *c, uint32_t v, int k)
{
    for (;;) {
        if (v >= (1u << k)) {
            cabac_bypass(c, 1);
            v -= 1u << k;
            k++;
        } else {
            cabac_bypass(c, 0);
            while (k--) {
                cabac_bypass(c, (v >> k) & 1);
            }
            return;
        }
    }
}

/* residual_coding() of a TB whose only non-zero coefficient is DC: last
 * position (0, 0), one level */
static void residual_dc(Cabac *c, int level, int log2, bool chroma,
                        bool transform_skip)
{
    const int a = abs(level);
    int last_ctx;

    if (transform_skip && log2 == 2) {
        /* transform_skip_enabled_flag: 4x4 TBs say they are transformed */
        cabac_decision(c, CTX_TRANSFORM_SKIP + chroma, 0);
    }
    if (chroma) {
        last_ctx = 15;
    } else {
        last_ctx = 3 * (log2 - 2) + ((log2 - 1) >> 2);
    }
    cabac_decision(c, CTX_LAST_X + last_ctx, 0);    /* last_x_prefix = 0 */
    cabac_decision(c, CTX_LAST_Y + last_ctx, 0);    /* last_y_prefix = 0 */
    /* sub-block 0 only, its position 0 the last: no sig flags */
    cabac_decision(c, CTX_GT1 + 1 + (chroma ? 16 : 0), a > 1);
    if (a > 1) {
        cabac_decision(c, CTX_GT2 + (chroma ? 4 : 0), a > 2);
    }
    cabac_bypass(c, level < 0);
    if (a > 2) {
        const uint32_t v = a - 3;                   /* cRiceParam 0 */
        if (v < 4) {
            for (uint32_t i = 0; i < v; i++) {
                cabac_bypass(c, 1);
            }
            cabac_bypass(c, 0);
        } else {
            for (int i = 0; i < 4; i++) {
                cabac_bypass(c, 1);
            }
            cabac_egk(c, v - 4, 1);
        }
    }
}

/* ---- prediction, scaling, reconstruction --------------------------------- */

typedef struct Pic {
    int w, h;                       /* luma, multiples of 8 */
    uint8_t *y, *cb, *cr;           /* reconstruction */
    uint8_t *done;                  /* decoded 8x8 blocks, (w/8) x (h/8) */
    const uint8_t *sy, *suv;
    int sw, sh, sys, scs;
    int *xmap, *ymap;               /* luma x, y -> source column, row */
    int *cxmap, *cymap;             /* chroma likewise (source pairs) */
    bool qp_delta_coded;            /* in the current quantization group */
    int qp;                         /* the QP the CUs are quantized with */
    int qp_base;                    /* qp before prm->qp_delta */
    int qp_prev;                    /* QpY of the last CU decoded */
    int qg_pred;                    /* qPY_PRED of the current group */
    int log2_ctb, log2_qg;          /* CTB and quantization group sizes */
    int cqp_offset;                 /* pps_cb_qp_offset = pps_cr_qp_offset */
    const HevcEncRef *ref;          /* a P slice's reference, or NULL */
    const HevcEncRef *ref1;         /* a B slice's L1 reference */
    bool bslice;                    /* B: every inter CU bi-predicted */
    bool ref1_same;                 /* the L1 reference is the L0 picture */
    int16_t *mvx1, *mvy1;           /* B: each CU's L1 vector */
    const uint8_t *cy;              /* source luma, borrowed if contiguous */
    uint8_t *ccb, *ccr;             /* planar source chroma */
    uint8_t *skip;                  /* per 8x8 CU: skipped (else intra) */
    uint8_t *cuqp;                  /* per 8x8 CU: its QpY */
    int skip_thr;                   /* skip_threshold() at qp */
    const HevcEncParams *prm;
    /* inter coding (hevc-enc-inter.c.inc), per 8x8 CU */
    bool force_intra;               /* code the CU intra, not skipped */
    bool late;                      /* past prm->deadline_us: skip */
    uint8_t *intra;                 /* intra (else skipped / inter) */
    int16_t *mvx, *mvy;             /* its vector, quarter samples */
    uint8_t *cbfy;                  /* luma coefficients */
    /*
     * P: the reference as the motion compensation reads it
     * (HevcEncParams.ref_row), NULL: ref; mref is its HevcEncRef
     */
    RefRowView *mview;
    const HevcEncRef *mref;
} Pic;

static void hevc_enc_ref_clear(HevcEncRef *r);

/* a decoded picture (deblocked): what the next P picture of the stream
 * refers to */
struct HevcEncRef {
    int w, h;
    uint8_t *y, *cb, *cr;
    /* its motion, per 8x8 block, when it was inter coded: for the
     * temporal candidates of the picture after (NULL: none) */
    uint8_t *intra;
    int16_t *mvx, *mvy;
};

static uint8_t clip1(int v)
{
    return v < 0 ? 0 : v > 255 ? 255 : v;
}

/*
 * DC (8.4.4.2.2, 8.4.4.2.6) uses only the adjacent top and left CUs,
 * already reconstructed in z-scan. Extend the nearest sample across a
 * missing side at picture edges. Only luma needs filtered predictions.
 */
static inline int pred_dc(const uint8_t *plane, int stride, int x0, int y0,
                          int n, uint8_t *pred)
{
    const uint8_t *pos = plane + y0 * stride + x0;
    int sum = n;

    if (!x0 && !y0) {
        if (pred) {
            memset(pred, 128, n * n);
        }
        return 128;
    }
    for (int i = 0; i < n; i++) {
        sum += y0 ? pos[i - stride] : pos[-1];
        sum += x0 ? pos[i * stride - 1] : pos[-stride];
    }
    int dc = sum / (2 * n);

    if (pred) {
        int left = x0 ? pos[-1] : pos[-stride];
        int top = y0 ? pos[-stride] : pos[-1];

        memset(pred, dc, n * n);
        pred[0] = (left + 2 * dc + top + 2) >> 2;
        for (int i = 1; i < n; i++) {
            pred[i] = ((y0 ? pos[i - stride] : top) + 3 * dc + 2) >> 2;
            pred[i * n] = ((x0 ? pos[i * stride - 1] : left) + 3 * dc + 2) >> 2;
        }
    }
    return dc;
}

static const int level_scale[6] = { 40, 45, 51, 57, 64, 72 };

/* 8.6.2-8.6.4.2: the residual every sample of an n x n block gets from a
 * DC-only level (flat scaling, 8-bit) */
static int dc_residual(int level, int qp, int log2n)
{
    const int bd_shift = 8 + log2n - 5;
    int64_t d = ((int64_t)level * 16 * level_scale[qp % 6]) << (qp / 6);
    d = (d + (1 << (bd_shift - 1))) >> bd_shift;
    d = MIN(MAX(d, -32768), 32767);
    int g = (int)((64 * d + 64) >> 7);
    g = MIN(MAX(g, -32768), 32767);
    return (64 * g + 2048) >> 12;
}

/* the level whose residual comes closest to target */
static int dc_level_search(int target, int qp, int log2n)
{
    const int bd_shift = 8 + log2n - 5;
    /* the two transform stages take d to ((64 d + 64) >> 7) * 64 >> 12,
     * about d / 128; d is about level * 16 s 2^(qp/6) >> bd_shift */
    const double per = 16.0 * level_scale[qp % 6] * (1 << (qp / 6)) /
                       (double)(1 << bd_shift) / 128.0;
    const int est = (int)lround(target / per);
    int best = 0, best_err = INT_MAX;

    for (int l = est - 3; l <= est + 3; l++) {
        const int e = abs(dc_residual(l, qp, log2n) - target);
        if (e < best_err || (e == best_err && abs(l) < abs(best))) {
            best_err = e;
            best = l;
        }
    }
    return MIN(MAX(best, -32767), 32767);
}

/* dc_level_search, tabulated: targets are mean differences, -255..255 */
static int dc_level(int target, int qp, int log2n)
{
    static int16_t table[52][4][511];
    static bool filled[52][4];
    static QemuMutex lock;
    static gsize lock_init;

    if (target < -255 || target > 255 || log2n < 2 || log2n > 5) {
        return dc_level_search(target, qp, log2n);
    }
    if (!qatomic_load_acquire(&filled[qp][log2n - 2])) {
        /* the engines' workers (one an instance) may race here */
        if (g_once_init_enter(&lock_init)) {
            qemu_mutex_init(&lock);
            g_once_init_leave(&lock_init, 1);
        }
        qemu_mutex_lock(&lock);
        if (!filled[qp][log2n - 2]) {
            for (int t = -255; t <= 255; t++) {
                table[qp][log2n - 2][t + 255] = dc_level_search(t, qp, log2n);
            }
            qatomic_store_release(&filled[qp][log2n - 2], true);
        }
        qemu_mutex_unlock(&lock);
    }
    return table[qp][log2n - 2][target + 255];
}

static int src_y(Pic *p, int x, int y)
{
    return p->sy[p->ymap[y] + p->xmap[x]];
}

static int src_c(Pic *p, int comp, int x, int y)
{
    return p->suv[p->cymap[y] + p->cxmap[x] + comp];
}

/* the source sample offsets of the nearest-neighbour scaling */
static void pic_maps(Pic *p)
{
    int i;

    p->xmap = g_new(int, p->w);
    p->ymap = g_new(int, p->h);
    p->cxmap = g_new(int, p->w / 2);
    p->cymap = g_new(int, p->h / 2);
    for (i = 0; i < p->w; i++) {
        p->xmap[i] = i * p->sw / p->w;
    }
    for (i = 0; i < p->h; i++) {
        p->ymap[i] = (i * p->sh / p->h) * p->sys;
    }
    for (i = 0; i < p->w / 2; i++) {
        p->cxmap[i] = 2 * (i * (p->sw / 2) / (p->w / 2));
    }
    for (i = 0; i < p->h / 2; i++) {
        p->cymap[i] = (i * (p->sh / 2) / (p->h / 2)) * p->scs;
    }
}

static void pic_maps_free(Pic *p)
{
    g_free(p->xmap);
    g_free(p->ymap);
    g_free(p->cxmap);
    g_free(p->cymap);
}

/* chroma QP for ChromaArrayType 1 (Table 8-10) */
static int chroma_qp(int qpi)
{
    static const uint8_t t[] = { 29, 30, 31, 32, 33, 33, 34, 34, 35, 35,
                                 36, 36, 37, 37 };
    if (qpi < 30) {
        return qpi;
    }
    if (qpi > 43) {
        return qpi - 6;
    }
    return t[qpi - 30];
}

/* cu_qp_delta_abs (prefix TU of 5, first bin context 0, the rest 1; then
 * EG0) and cu_qp_delta_sign_flag (9.3.3.10) */
static void cu_qp_delta(Cabac *c, int d)
{
    const int a = abs(d);

    for (int i = 0; i < MIN(a, 5); i++) {
        cabac_decision(c, CTX_CU_QP_DELTA + !!i, 1);
    }
    if (a < 5) {
        cabac_decision(c, CTX_CU_QP_DELTA + !!a, 0);
    } else {
        cabac_egk(c, a - 5, 0);
    }
    if (a) {
        cabac_bypass(c, d < 0);
    }
}

/*
 * A P picture's CU is skipped (its reference block copied) where that costs
 * no more than coding it intra: the block's squared error against the
 * source, with the bits the intra CU would take at lambda (HM's for P
 * pictures).  An intra block next to a bright neighbour has its DC
 * prediction's filtered edge pulled up and its interior pulled down to keep
 * the mean; skipped as long as its own source does not change, it would keep
 * that after the neighbour has gone.  Measured, it is coded again.
 */
#define INTRA_BITS      12

static int skip_threshold(int qp)
{
    return (int)(0.57 * pow(2.0, (qp - 12) / 3.0) * INTRA_BITS);
}

/* one 8x8 CU at luma (x0, y0) */
/* hevc-enc-inter.c.inc's transform, quantisation and residual_coding() */
static void fwd_quant(const Pic *p, const int *res, int log2, int qp,
                      bool inter, int *lev);
static void dequant_inv(const Pic *p, const int *lev, int log2, int qp,
                        bool inter, int *res);
static void residual_full(Pic *p, Cabac *c, int *lev, int log2, int cidx);

#ifdef HEVC_SSE2
/* No vector load may straddle a source row at the right picture edge. */
static inline __m128i load_row(const uint8_t *p, int n)
{
    if (n == 8) {
        return _mm_loadl_epi64((const __m128i *)p);
    }
    int32_t word;

    memcpy(&word, p, sizeof(word));
    return _mm_cvtsi32_si128(word);
}
#endif

static inline int block_sum(const uint8_t *p, int stride, int n)
{
#ifdef HEVC_SSE2
    __m128i sum = _mm_setzero_si128();

    for (int i = 0; i < n; i++) {
        sum = _mm_add_epi32(sum, _mm_sad_epu8(load_row(p + i * stride, n),
                                             _mm_setzero_si128()));
    }
    return _mm_cvtsi128_si32(sum);
#else
    int sum = 0;

    for (int i = 0; i < n; i++) {
        for (int j = 0; j < n; j++) {
            sum += p[i * stride + j];
        }
    }
    return sum;
#endif
}

/* The maximum squared error for all three planes is 96 * 255^2. */
static inline int block_ssd(const uint8_t *a, int as, const uint8_t *b, int bs,
                            int n)
{
#ifdef HEVC_SSE2
    const __m128i zero = _mm_setzero_si128();
    __m128i acc = zero;

    for (int i = 0; i < n; i++) {
        __m128i va = load_row(a + i * as, n);
        __m128i vb = load_row(b + i * bs, n);
        __m128i d = _mm_sub_epi16(_mm_unpacklo_epi8(va, zero),
                                  _mm_unpacklo_epi8(vb, zero));
        acc = _mm_add_epi32(acc, _mm_madd_epi16(d, d));
    }
    acc = _mm_add_epi32(acc, _mm_srli_si128(acc, 8));
    return _mm_cvtsi128_si32(_mm_add_epi32(acc, _mm_srli_si128(acc, 4)));
#else
    int sum = 0;

    for (int i = 0; i < n; i++) {
        for (int j = 0; j < n; j++) {
            int d = a[i * as + j] - b[i * bs + j];
            sum += d * d;
        }
    }
    return sum;
#endif
}

static void encode_cu(Pic *p, Cabac *c, int x0, int y0, int qp, bool p_slice)
{
    /* with prm->intra_ac: the whole residual, transformed, as levels */
    int lev8[64], lev4[2][16];
    uint8_t rec_y[64], rec_c[2][16];
    bool ac = p->prm->intra_ac;
    uint8_t pred[64];
    int x, y, comp, k;
    int lev_y = 0, lev_c[2] = { 0 }, pred_c[2], r_c[2];
    const int cw = p->w >> 3, cu = (y0 >> 3) * cw + (x0 >> 3);
    const int cs = p->w / 2;

    /*
     * A P-slice CU whose skip distortion alone is within the threshold is
     * skipped whatever the intra candidate costs (skip = sse_s <= sse_i +
     * skip_thr, sse_i >= 0): decide that first and leave the intra
     * analysis -- most of this function's time -- to the CUs that move.
     * Bit-exact with the full decision.
     */
    const int yo = y0 * p->w + x0, co = y0 / 2 * cs + x0 / 2;
    const bool may_skip = p_slice && p->ref && !p->force_intra;
    int sse_s = 0;

    if (may_skip && !p->late) {
        sse_s = block_ssd(p->cy + yo, p->w, p->ref->y + yo, p->w, 8) +
                block_ssd(p->ccb + co, cs, p->ref->cb + co, cs, 4) +
                block_ssd(p->ccr + co, cs, p->ref->cr + co, cs, 4);
    }
    bool early_skip = may_skip && (p->late || sse_s <= p->skip_thr);

    if (early_skip) {
        goto p_cu;
    }

    /* the intra candidate: DC prediction, DC residual, luma 8x8 */
    pred_dc(p->y, p->w, x0, y0, 8, pred);
    int sum = block_sum(p->cy + yo, p->w, 8) - block_sum(pred, 8, 8);
    qp = p->qp;
    lev_y = dc_level((sum + (sum < 0 ? -32 : 32)) / 64, qp, 3);
    const int r_y = dc_residual(lev_y, qp, 3);

    /* chroma, 4x4 at (x0/2, y0/2) */
    const int qpc = chroma_qp(MIN(MAX(qp + p->cqp_offset, 0), 57));
    for (comp = 0; comp < 2; comp++) {
        const uint8_t *plane = comp ? p->cr : p->cb;
        const uint8_t *src = comp ? p->ccr : p->ccb;
        pred_c[comp] = pred_dc(plane, cs, x0 / 2, y0 / 2, 4, NULL);
        int t = block_sum(src + co, cs, 4) - 16 * pred_c[comp];
        lev_c[comp] = dc_level((t + (t < 0 ? -8 : 8)) / 16, qpc, 2);
        r_c[comp] = dc_residual(lev_c[comp], qpc, 2);
    }
    if (ac) {
        /*
         * Only where it pays: a CU whose residual around its mean varies
         * by less than about half a quantiser step quantises to its DC
         * anyway, and flat CUs are most of a camera picture -- the
         * transforms of every CU of a 4K frame would outlast the driver's
         * job timeout.
         */
        const double qstep = pow(2.0, (qp - 4) / 6.0);
        int64_t sq = 0;

        for (y = 0; y < 8; y++) {
            for (x = 0; x < 8; x++) {
                const int d = p->cy[(y0 + y) * p->w + x0 + x] -
                              pred[y * 8 + x];
                sq += d * d;
            }
        }
        /* the variance (64 samples) against (qstep / 2)^2 */
        ac = (sq - (int64_t)sum * sum / 64) * 4 > 64 * qstep * qstep;
    }
    if (ac) {
        /* DC prediction, the residual through the 8x8 / 4x4 transforms:
         * the picture at its own resolution, not the blocks' means */
        int res[64], nz;

        for (y = 0; y < 8; y++) {
            for (x = 0; x < 8; x++) {
                res[y * 8 + x] = p->cy[(y0 + y) * p->w + x0 + x] -
                                 pred[y * 8 + x];
            }
        }
        fwd_quant(p, res, 3, qp, false, lev8);
        for (k = nz = 0; k < 64; k++) {
            nz |= lev8[k];
        }
        lev_y = nz;
        dequant_inv(p, lev8, 3, qp, false, res);
        for (k = 0; k < 64; k++) {
            rec_y[k] = clip1(pred[k] + (nz ? res[k] : 0));
        }
        for (comp = 0; comp < 2; comp++) {
            const uint8_t *src = comp ? p->ccr : p->ccb;

            for (y = 0; y < 4; y++) {
                for (x = 0; x < 4; x++) {
                    res[y * 4 + x] = src[(y0 / 2 + y) * cs + x0 / 2 + x] -
                                     pred_c[comp];
                }
            }
            fwd_quant(p, res, 2, qpc, false, lev4[comp]);
            for (k = nz = 0; k < 16; k++) {
                nz |= lev4[comp][k];
            }
            lev_c[comp] = nz;
            dequant_inv(p, lev4[comp], 2, qpc, false, res);
            for (k = 0; k < 16; k++) {
                rec_c[comp][k] = clip1(pred_c[comp] + (nz ? res[k] : 0));
            }
        }
    } else {
#ifdef HEVC_SSE2
        __m128i bias = _mm_set1_epi16(r_y);

        for (k = 0; k < 64; k += 16) {
            __m128i a = _mm_loadu_si128((const __m128i *)(pred + k));
            __m128i lo = _mm_unpacklo_epi8(a, _mm_setzero_si128());
            __m128i hi = _mm_unpackhi_epi8(a, _mm_setzero_si128());
            __m128i rec = _mm_packus_epi16(_mm_add_epi16(lo, bias),
                                          _mm_add_epi16(hi, bias));
            _mm_storeu_si128((__m128i *)(rec_y + k), rec);
        }
#else
        for (k = 0; k < 64; k++) {
            rec_y[k] = clip1(pred[k] + r_y);
        }
#endif
        for (comp = 0; comp < 2; comp++) {
            memset(rec_c[comp], clip1(pred_c[comp] + r_c[comp]), 16);
        }
    }

p_cu:
    if (p_slice) {
        /* cu_skip_flag, its context from the left and upper CUs' */
        const int ctx = (x0 > 0 && p->skip[cu - 1]) +
                        (y0 > 0 && p->skip[cu - cw]);
        bool skip = early_skip;

        if (!skip && may_skip) {
            int sse_i = block_ssd(p->cy + yo, p->w, rec_y, 8, 8) +
                        block_ssd(p->ccb + co, cs, rec_c[0], 4, 4) +
                        block_ssd(p->ccr + co, cs, rec_c[1], 4, 4);
            skip = sse_s <= sse_i + p->skip_thr;
        }
        if (skip) {
            /* merge candidate 0 (every candidate is the zero vector into
             * the one reference), no residual */
            cabac_decision(c, CTX_SKIP + ctx, 1);
            cabac_decision(c, CTX_MERGE_IDX, 0);
            for (y = 0; y < 8; y++) {
                int o = yo + y * p->w;

                memcpy(p->y + o, p->ref->y + o, 8);
            }
            for (y = 0; y < 4; y++) {
                int o = co + y * cs;

                memcpy(&p->cb[o], &p->ref->cb[o], 4);
                memcpy(&p->cr[o], &p->ref->cr[o], 4);
            }
            p->skip[cu] = 1;
            p->cuqp[cu] = p->qp_delta_coded ? p->qp : p->qg_pred;
            p->qp_prev = p->cuqp[cu];
            p->done[cu] = 1;
            return;
        }
        /* not skipped, coded intra */
        cabac_decision(c, CTX_SKIP + ctx, 0);
        cabac_decision(c, CTX_PRED_MODE, 1);
    }

    /* part_mode 2Nx2N, prev_intra_luma_pred_flag 1, mpm_idx 1 (DC: the
     * neighbours are all DC, so the list is planar, DC, vertical) */
    cabac_decision(c, CTX_PART_MODE, 1);
    cabac_decision(c, CTX_PREV_INTRA, 1);
    cabac_bypass(c, 1);
    cabac_bypass(c, 0);
    cabac_decision(c, CTX_CHROMA_MODE, 0);              /* DM */

    /* transform_tree: no split (said when the SPS allows one: ctxInc
     * 5 - log2TrafoSize); cbf_cb, cbf_cr, cbf_luma */
    if (p->prm->trafo_depth_intra > 0) {
        cabac_decision(c, CTX_SPLIT_TRAFO + 5 - 3, 0);
    }
    cabac_decision(c, CTX_CBF_CHROMA + 0, lev_c[0] != 0);
    cabac_decision(c, CTX_CBF_CHROMA + 0, lev_c[1] != 0);
    cabac_decision(c, CTX_CBF_LUMA + 1, lev_y != 0);
    /* cu_qp_delta, once per quantization group: from the group's
     * predicted QP (8.6.1) to ours */
    if ((lev_y || lev_c[0] || lev_c[1]) && !p->qp_delta_coded) {
        cu_qp_delta(c, p->qp - p->qg_pred);
        p->qp_delta_coded = true;
    }
    if (lev_y) {
        if (ac) {
            residual_full(p, c, lev8, 3, 0);
        } else {
            residual_dc(c, lev_y, 3, false, p->prm->transform_skip);
        }
    }
    for (comp = 0; comp < 2; comp++) {
        if (lev_c[comp]) {
            if (ac) {
                residual_full(p, c, lev4[comp], 2, comp + 1);
            } else {
                residual_dc(c, lev_c[comp], 2, true, p->prm->transform_skip);
            }
        }
    }

    /* reconstruct */
    for (y = 0; y < 8; y++) {
        memcpy(p->y + yo + y * p->w, &rec_y[y * 8], 8);
    }
    for (y = 0; y < 4; y++) {
        memcpy(p->cb + co + y * cs, &rec_c[0][y * 4], 4);
        memcpy(p->cr + co + y * cs, &rec_c[1][y * 4], 4);
    }
    p->cuqp[cu] = p->qp_delta_coded ? p->qp : p->qg_pred;
    p->qp_prev = p->cuqp[cu];
    p->done[cu] = 1;
}

/* ---- parameter sets and NAL units ---------------------------------------- */

static void profile_tier_level(BitWriter *w, int level_idc)
{
    bw_bits(w, 0, 2);                       /* general_profile_space */
    bw_bits(w, 0, 1);                       /* general_tier_flag */
    bw_bits(w, 1, 5);                       /* Main */
    bw_bits(w, 0x60000000, 32);             /* compatible with 1, 2 */
    bw_bits(w, 0, 4);                       /* progressive, interlaced,
                                             * non_packed, frame_only: 0 */
    bw_bits(w, 0, 32);                      /* 43 reserved + 1 bits */
    bw_bits(w, 0, 12);
    bw_bits(w, level_idc, 8);
}

static size_t nal_wrap(uint8_t *out, size_t cap, int type, const uint8_t *rbsp,
                       size_t n)
{
    size_t o = 0, i;
    int zeros = 0;
#define PUT(b) do { if (o < cap) { out[o] = (b); } o++; } while (0)
    PUT(0); PUT(0); PUT(0); PUT(1);
    PUT(type << 1);                         /* forbidden 0, layer 0 */
    PUT(1);                                 /* temporal_id_plus1 */
    for (i = 0; i < n; i++) {
        if (zeros >= 2 && rbsp[i] <= 3) {
            PUT(3);
            zeros = 0;
        }
        PUT(rbsp[i]);
        zeros = rbsp[i] ? 0 : zeros + 1;
    }
#undef PUT
    return o;
}

enum { NAL_TRAIL_R = 1, NAL_IDR_W_RADL = 19, NAL_VPS = 32, NAL_SPS = 33,
       NAL_PPS = 34 };

/* emulation prevention over the slice data alone, as the engine writes it
 * after the slice header the library puts in front */
static size_t escape(uint8_t *out, size_t cap, const uint8_t *rbsp, size_t n)
{
    size_t o = 0, i;
    int zeros = 0;

    for (i = 0; i < n; i++) {
        if (zeros >= 2 && rbsp[i] <= 3) {
            if (o < cap) {
                out[o] = 3;
            }
            o++;
            zeros = 0;
        }
        if (o < cap) {
            out[o] = rbsp[i];
        }
        o++;
        zeros = rbsp[i] ? 0 : zeros + 1;
    }
    return o;
}

/* ---- deblocking (8.7.2), as the decoder does it ---------------------------
 * Every CU is 8x8 with one TU, so the edges are the 8x8 grid's.  bS is 2
 * where either side is intra, else 0: two skipped CUs have the same (zero)
 * vector into the same picture and no coefficients.  Vertical edges of the
 * whole picture first, then the horizontal ones. */

static const uint8_t beta_table[52] = {
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 6, 7, 8, 9, 10, 11, 12,
    13, 14, 15, 16, 17, 18, 20, 22, 24, 26, 28, 30, 32, 34, 36, 38, 40, 42,
    44, 46, 48, 50, 52, 54, 56, 58, 60, 62, 64
};

static const uint8_t tc_table[54] = {
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 5, 5, 6, 6, 7, 8, 9, 10, 11,
    13, 14, 16, 18, 20, 22, 24
};

/* one luma edge segment of 4 lines: pix the q0 sample of line 0, xs the
 * step across the edge, ls the step along it (8.7.2.5.3, .6, .7) */
static void deblock_luma(uint8_t *pix, int xs, int ls, int beta, int tc)
{
#define P(k, i) pix[(k) * ls - ((i) + 1) * xs]
#define Q(k, i) pix[(k) * ls + (i) * xs]
    const int dp0 = abs(P(0, 2) - 2 * P(0, 1) + P(0, 0));
    const int dp3 = abs(P(3, 2) - 2 * P(3, 1) + P(3, 0));
    const int dq0 = abs(Q(0, 2) - 2 * Q(0, 1) + Q(0, 0));
    const int dq3 = abs(Q(3, 2) - 2 * Q(3, 1) + Q(3, 0));
    const int dpq0 = dp0 + dq0, dpq3 = dp3 + dq3;
    const int dp = dp0 + dp3, dq = dq0 + dq3;

    if (dpq0 + dpq3 >= beta) {
        return;
    }
    bool strong = true;
    for (int k = 0; k < 4; k += 3) {
        const int dpq = 2 * (k ? dpq3 : dpq0);
        if (!(dpq < (beta >> 2) &&
              abs(P(k, 3) - P(k, 0)) + abs(Q(k, 0) - Q(k, 3)) < (beta >> 3) &&
              abs(P(k, 0) - Q(k, 0)) < ((5 * tc + 1) >> 1))) {
            strong = false;
        }
    }
    const bool dep = dp < ((beta + (beta >> 1)) >> 3);
    const bool deq = dq < ((beta + (beta >> 1)) >> 3);

    for (int k = 0; k < 4; k++) {
        const int p0 = P(k, 0), p1 = P(k, 1), p2 = P(k, 2), p3 = P(k, 3);
        const int q0 = Q(k, 0), q1 = Q(k, 1), q2 = Q(k, 2), q3 = Q(k, 3);

        if (strong) {
            const int t2 = 2 * tc;
            P(k, 0) = MIN(MAX((p2 + 2 * p1 + 2 * p0 + 2 * q0 + q1 + 4) >> 3,
                              p0 - t2), p0 + t2);
            P(k, 1) = MIN(MAX((p2 + p1 + p0 + q0 + 2) >> 2, p1 - t2), p1 + t2);
            P(k, 2) = MIN(MAX((2 * p3 + 3 * p2 + p1 + p0 + q0 + 4) >> 3,
                              p2 - t2), p2 + t2);
            Q(k, 0) = MIN(MAX((p1 + 2 * p0 + 2 * q0 + 2 * q1 + q2 + 4) >> 3,
                              q0 - t2), q0 + t2);
            Q(k, 1) = MIN(MAX((p0 + q0 + q1 + q2 + 2) >> 2, q1 - t2), q1 + t2);
            Q(k, 2) = MIN(MAX((p0 + q0 + q1 + 3 * q2 + 2 * q3 + 4) >> 3,
                              q2 - t2), q2 + t2);
            continue;
        }
        int d = (9 * (q0 - p0) - 3 * (q1 - p1) + 8) >> 4;
        if (abs(d) >= tc * 10) {
            continue;
        }
        d = MIN(MAX(d, -tc), tc);
        P(k, 0) = clip1(p0 + d);
        Q(k, 0) = clip1(q0 - d);
        if (dep) {
            const int dd = (((p2 + p0 + 1) >> 1) - p1 + d) >> 1;
            P(k, 1) = clip1(p1 + MIN(MAX(dd, -(tc >> 1)), tc >> 1));
        }
        if (deq) {
            const int dd = (((q2 + q0 + 1) >> 1) - q1 - d) >> 1;
            Q(k, 1) = clip1(q1 + MIN(MAX(dd, -(tc >> 1)), tc >> 1));
        }
    }
#undef P
#undef Q
}

/* one chroma edge segment of n lines (8.7.2.5.5) */
static void deblock_chroma(uint8_t *pix, int xs, int ls, int n, int tc)
{
    for (int k = 0; k < n; k++) {
        uint8_t *q = pix + k * ls;
        const int p0 = q[-xs], p1 = q[-2 * xs], q0 = q[0], q1 = q[xs];
        int d = (((q0 - p0) * 4) + p1 - q1 + 4) >> 3;

        d = MIN(MAX(d, -tc), tc);
        q[-xs] = clip1(p0 + d);
        q[0] = clip1(q0 - d);
    }
}

/* A constant neighbourhood is unchanged by either deblocking filter. */
static inline bool flat_edge(const uint8_t *pix, int xs, int stride, int n)
{
    const uint8_t *start = pix - n / 2 * xs;
    const uint64_t same = (uint64_t)*start * UINT64_C(0x0101010101010101);

    for (int i = 0; i < n; i++) {
        if (memcmp(start + i * stride, &same, n)) {
            return false;
        }
    }
    return true;
}

static void deblock(Pic *p, const HevcEncParams *prm)
{
    const int cw = p->w >> 3, ch = p->h >> 3, cs = p->w / 2;

    for (int dir = 0; dir < 2; dir++) {         /* 0 vertical edges */
        for (int by = dir; by < ch; by++) {
            for (int bx = !dir; bx < cw; bx++) {
                const int q = by * cw + bx, pp = dir ? q - cw : q - 1;
                if (p->skip[q] && p->skip[pp]) {
                    continue;                   /* bS 0 */
                }
                const int qpl = (p->cuqp[q] + p->cuqp[pp] + 1) >> 1;
                const int beta = beta_table[MIN(MAX(qpl + 2 *
                                         prm->beta_offset_div2, 0), 51)];
                const int tc = tc_table[MIN(MAX(qpl + 2 +
                                         2 * prm->tc_offset_div2, 0), 53)];
                const int xs = dir ? p->w : 1, ls = dir ? 1 : p->w;
                uint8_t *pix = &p->y[by * 8 * p->w + bx * 8];

                if (beta && tc && !flat_edge(pix, xs, p->w, 8)) {
                    deblock_luma(pix, xs, ls, beta, tc);
                    deblock_luma(pix + 4 * ls, xs, ls, beta, tc);
                }
                /* chroma edges on the 8x8 chroma grid: luma 16 */
                if ((dir ? by : bx) & 1) {
                    continue;
                }
                const int qpc = chroma_qp(qpl + prm->chroma_qp_offset);
                const int tcc = tc_table[MIN(MAX(qpc + 2 +
                                          2 * prm->tc_offset_div2, 0), 53)];
                if (!tcc) {
                    continue;
                }
                const int o = by * 4 * cs + bx * 4;
                if (!flat_edge(&p->cb[o], dir ? cs : 1, cs, 4)) {
                    deblock_chroma(&p->cb[o], dir ? cs : 1,
                                   dir ? 1 : cs, 4, tcc);
                }
                if (!flat_edge(&p->cr[o], dir ? cs : 1, cs, 4)) {
                    deblock_chroma(&p->cr[o], dir ? cs : 1,
                                   dir ? 1 : cs, 4, tcc);
                }
            }
        }
    }
}

#include "hevc-enc-inter.c.inc"

/* coding quadtree (7.3.8.4) from a CTB down to 8x8 CUs: split_cu_flag
 * coded inside the picture, inferred at its edges; z-scan order */
static void quadtree(Pic *p, Cabac *c, int x0, int y0, int log2, int qp,
                     bool p_slice)
{
    if (log2 == MAX(p->log2_qg, 3)) {
        /*
         * A quantization group starts (8.6.1): qPY_PRED from the QpY left
         * of and above it where those are in this CTB, qPY_PREV (the last
         * CU's QpY, the slice QP at first) elsewhere.
         */
        const int cw = p->w >> 3, m = (1 << p->log2_ctb) - 1;
        const int a = (x0 & m) ? p->cuqp[(y0 >> 3) * cw + (x0 >> 3) - 1]
                               : p->qp_prev;
        const int b = (y0 & m) ? p->cuqp[((y0 >> 3) - 1) * cw + (x0 >> 3)]
                               : p->qp_prev;

        p->qg_pred = (a + b + 1) >> 1;
        p->qp_delta_coded = false;
        if (p_slice && !p->bslice && p->prm->qp_delta) {
            const int8_t *map = p->prm->qp_delta;
            const int mw = p->prm->qp_delta_w, mh = p->prm->qp_delta_h;
            const int x1 = MIN(x0 + (1 << log2), p->w) - 1;
            const int y1 = MIN(y0 + (1 << log2), p->h) - 1;
            int d = 127, bx, by;

            for (by = y0 >> 4; by <= y1 >> 4 && by < mh; by++) {
                for (bx = x0 >> 4; bx <= x1 >> 4 && bx < mw; bx++) {
                    d = MIN(d, map[by * mw + bx]);
                }
            }
            p->qp = MIN(MAX(p->qp_base + (d == 127 ? 0 : d), 0), 51);
            p->skip_thr = skip_threshold(p->qp);
        }
    }
    if (log2 == 3) {
        if (p_slice && p->prm->inter && p->bslice) {
            encode_cu_inter_b(p, c, x0, y0);
        } else if (p_slice && p->prm->inter) {
            encode_cu_inter(p, c, x0, y0);
        } else {
            encode_cu(p, c, x0, y0, qp, p_slice);
        }
        return;
    }
    if (x0 + (1 << log2) <= p->w && y0 + (1 << log2) <= p->h) {
        /* every neighbouring CU is 8x8, deeper than this node */
        cabac_decision(c, CTX_SPLIT_CU + (x0 > 0) + (y0 > 0), 1);
    }
    for (int k = 0; k < 4; k++) {
        const int x = x0 + (k & 1) * (1 << (log2 - 1));
        const int y = y0 + (k >> 1) * (1 << (log2 - 1));
        if (x < p->w && y < p->h) {
            quadtree(p, c, x, y, log2 - 1, qp, p_slice);
        }
    }
}

/*
 * The QP the CUs are coded with at most, whatever the slice's.  The vendor
 * libraries' rate control raises the slice QP as far as 44 (XM533's main
 * stream, within a GOP), where DC-only blocks go blotchy; and on a flat
 * picture even QP 30's DC steps (2.5 luma, 4.5 chroma levels) show as bands
 * where blocks were coded again in a P picture next to ones from the I
 * picture.  cu_qp_delta brings it down to where neither shows; skipped P
 * blocks keep the cost down.
 */
#define HEVC_QP_MAX     22

/* The input has interleaved Cb, Cr bytes. Width is in chroma samples. */
static void split_uv(const uint8_t *uv, uint8_t *cb, uint8_t *cr, int width)
{
    int x = 0;
#ifdef HEVC_SSE2
    const __m128i mask = _mm_set1_epi16(0xff);

    for (; x + 16 <= width; x += 16) {
        __m128i a = _mm_loadu_si128((const __m128i *)(uv + 2 * x));
        __m128i b = _mm_loadu_si128((const __m128i *)(uv + 2 * x + 16));
        __m128i u = _mm_packus_epi16(_mm_and_si128(a, mask),
                                     _mm_and_si128(b, mask));
        __m128i v = _mm_packus_epi16(_mm_srli_epi16(a, 8),
                                     _mm_srli_epi16(b, 8));
        _mm_storeu_si128((__m128i *)(cb + x), u);
        _mm_storeu_si128((__m128i *)(cr + x), v);
    }
#endif
    for (; x < width; x++) {
        cb[x] = uv[2 * x];
        cr[x] = uv[2 * x + 1];
    }
}

/* slice_segment_data() of a picture: CABAC from its first byte */
static size_t slice_data(const HevcEncParams *prm, int w, int h, int qp,
                         bool p_slice, const HevcEncRef *ref,
                         const HevcEncRef *ref1, bool bslice, bool ref1_same,
                         HevcEncRef *recon, const uint8_t *y, int sw, int sh,
                         int ys, const uint8_t *uv, int cs, uint8_t *rbsp,
                         size_t cap)
{
    const int ctb = 1 << prm->log2_ctb;
    int x, yy;
    /*
     * The CUs' QP: at most HEVC_QP_MAX whatever the slice's (cu_qp_delta),
     * inter coded P pictures too -- the libraries' rate control goes as far
     * as QP 44 on these scenes, where the residuals of fine detail (a
     * counter's 6-sample cells) quantise away and the intra fallback is DC
     * only; cu_qp (an engine fitting a picture into its buffer) overrides
     */
    const int cuqp_p = prm->cu_qp ? MIN(MAX(prm->cu_qp, 0), 51)
                                  : MIN(qp, HEVC_QP_MAX);
    Pic p = { .w = w, .h = h, .sy = y, .suv = uv, .sw = sw, .sh = sh,
              .sys = ys, .scs = cs,
              .qp = prm->inter && p_slice ? cuqp_p : MIN(qp, HEVC_QP_MAX),
              .qp_prev = qp, .log2_ctb = prm->log2_ctb,
              .cqp_offset = prm->chroma_qp_offset,
              .log2_qg = prm->log2_qg ? prm->log2_qg : prm->log2_ctb,
              .prm = prm };
    /*
     * Every CU writes all three planes. Reuse an independent output
     * picture, but keep aliased references alive until coding is done.
     */
    bool reuse = recon && recon != ref && recon != ref1 && recon->y != y &&
                 recon->w == w && recon->h == h;
    g_autofree uint8_t *ry = reuse ? NULL : g_malloc((size_t)w * h);
    g_autofree uint8_t *rcb = reuse ? NULL : g_malloc((size_t)w * h / 4);
    g_autofree uint8_t *rcr = reuse ? NULL : g_malloc((size_t)w * h / 4);
    g_autofree uint8_t *done = g_malloc0((size_t)(w / 8) * (h / 8));
    g_autofree uint8_t *skip = g_malloc0((size_t)(w / 8) * (h / 8));
    g_autofree uint8_t *cuqp = g_malloc0((size_t)(w / 8) * (h / 8));
    bool direct = sw == w && sh == h && ys == w;
    g_autofree uint8_t *cy = direct ? NULL : g_malloc((size_t)w * h);
    g_autofree uint8_t *ccb = g_malloc((size_t)w * h / 4);
    g_autofree uint8_t *ccr = g_malloc((size_t)w * h / 4);
    const size_t ncu = prm->inter ? (size_t)(w / 8) * (h / 8) : 0;
    g_autofree uint8_t *intra = g_malloc0(ncu);
    g_autofree int16_t *mvx = g_new0(int16_t, ncu);
    g_autofree int16_t *mvy = g_new0(int16_t, ncu);
    g_autofree uint8_t *cbfy = g_malloc0(ncu);
    g_autofree int16_t *mvx1 = g_new0(int16_t, bslice ? ncu : 0);
    g_autofree int16_t *mvy1 = g_new0(int16_t, bslice ? ncu : 0);
    p.mvx1 = mvx1;
    p.mvy1 = mvy1;
    p.intra = intra;
    p.mvx = mvx;
    p.mvy = mvy;
    p.cbfy = cbfy;
    p.y = reuse ? recon->y : ry;
    p.cb = reuse ? recon->cb : rcb;
    p.cr = reuse ? recon->cr : rcr;
    p.done = done;
    p.skip = skip;
    p.cuqp = cuqp;
    p.cy = direct ? y : cy;
    p.ccb = ccb;
    p.ccr = ccr;
    if (sw == w && sh == h) {
        if (!direct) {
            for (yy = 0; yy < h; yy++) {
                memcpy(&cy[yy * w], &y[(size_t)yy * ys], w);
            }
        }
        for (yy = 0; yy < h / 2; yy++) {
            const uint8_t *s2 = &uv[(size_t)yy * cs];
            uint8_t *db = &ccb[yy * (w / 2)], *dr = &ccr[yy * (w / 2)];

            split_uv(s2, db, dr, w / 2);
        }
    } else {
        pic_maps(&p);
        for (yy = 0; yy < h; yy++) {
            for (x = 0; x < w; x++) {
                cy[yy * w + x] = src_y(&p, x, yy);
            }
        }
        for (yy = 0; yy < h / 2; yy++) {
            for (x = 0; x < w / 2; x++) {
                ccb[yy * (w / 2) + x] = src_c(&p, 0, x, yy);
                ccr[yy * (w / 2) + x] = src_c(&p, 1, x, yy);
            }
        }
        pic_maps_free(&p);
    }
    if (p_slice && ref && ref->w == w && ref->h == h) {
        p.ref = ref;
    }
    if (bslice) {
        /* B: a missing reference is taken as the other's picture */
        p.bslice = true;
        p.ref1 = ref1 && ref1->w == w && ref1->h == h && ref1->y ? ref1
                                                                 : p.ref;
        if (!p.ref) {
            p.ref = p.ref1;
        }
        p.ref1_same = ref1_same || p.ref == p.ref1;
    }
    p.skip_thr = skip_threshold(p.qp);
    p.qp_base = p.qp;

    Cabac c;
    /* initType: P 1 (2 with cabac_init_flag), B 2 (1 with the flag) */
    cabac_init(&c, qp, !p_slice ? 0 : bslice ? (prm->cabac_init_flag ? 1 : 2)
                                       : (prm->cabac_init_flag ? 2 : 1),
               rbsp, rbsp + cap);
    const int ctbw = (w + ctb - 1) / ctb, ctbh = (h + ctb - 1) / ctb;
    RefRowView view = { 0 };
    HevcEncRef mref;

    if (prm->ref_row && prm->inter && p_slice && !bslice && p.ref &&
        p.ref->y) {
        ref_row_view_init(&view, w, h, p.ref->y, p.ref->cb, p.ref->cr);
        mref = *p.ref;
        mref.y = view.y;
        mref.cb = view.cb;
        mref.cr = view.cr;
        p.mview = &view;
        p.mref = &mref;
    }
    for (yy = 0; yy < ctbh; yy++) {
        if (p.mview) {
            ref_row_view_at(&view, p.ref->y, p.ref->cb, p.ref->cr,
                            prm->ref_row, prm->ref_row_opaque, yy * ctb, ctb);
        }
        for (x = 0; x < ctbw; x++) {
            if (prm->sao) {
                /* sao(): not merged, type 0 (off) for luma and chroma */
                if (x > 0) {
                    cabac_decision(&c, CTX_SAO_MERGE, 0);
                }
                if (yy > 0) {
                    cabac_decision(&c, CTX_SAO_MERGE, 0);
                }
                cabac_decision(&c, CTX_SAO_TYPE, 0);
                if (!prm->sao_luma_only) {
                    cabac_decision(&c, CTX_SAO_TYPE, 0);
                }
            }
            if (prm->deadline_us && !prm->inter && p.ref && !p.late &&
                g_get_monotonic_time() > prm->deadline_us) {
                p.late = true;
            }
            quadtree(&p, &c, x * ctb, yy * ctb, prm->log2_ctb, qp, p_slice);
            if (x == ctbw - 1 && yy == ctbh - 1) {
                cabac_flush(&c);
            } else {
                cabac_terminate0(&c);
            }
        }
    }
    ref_row_view_free(&view);
    if (prm->inter && !p_slice) {
        memset(intra, 1, ncu);          /* every CU of an I picture */
    }
    if (recon) {
        /* the in-loop filter, then keep the picture as the next one's
         * reference */
        if (prm->inter && p_slice) {
            deblock_inter(&p, prm);
        } else {
            deblock(&p, prm);
        }
        if (!reuse) {
            hevc_enc_ref_clear(recon);
            recon->w = w;
            recon->h = h;
            recon->y = g_steal_pointer(&ry);
            recon->cb = g_steal_pointer(&rcb);
            recon->cr = g_steal_pointer(&rcr);
        }
        g_free(recon->intra);
        g_free(recon->mvx);
        g_free(recon->mvy);
        recon->intra = NULL;
        recon->mvx = recon->mvy = NULL;
        if (prm->inter) {
            recon->intra = g_memdup2(intra, ncu);
            recon->mvx = g_memdup2(mvx, ncu * sizeof(int16_t));
            recon->mvy = g_memdup2(mvy, ncu * sizeof(int16_t));
        }
    }
    return MIN((size_t)(c.p - rbsp), cap);
}

static void hevc_enc_ref_clear(HevcEncRef *r)
{
    g_free(r->y);
    g_free(r->cb);
    g_free(r->cr);
    g_free(r->intra);
    g_free(r->mvx);
    g_free(r->mvy);
    *r = (HevcEncRef){ 0 };
}

HevcEncRef *hevc_enc_ref_new(void)
{
    return g_new0(HevcEncRef, 1);
}

void hevc_enc_ref_planes(const HevcEncRef *r, const uint8_t **y,
                         const uint8_t **cb, const uint8_t **cr)
{
    *y = r ? r->y : NULL;
    *cb = r ? r->cb : NULL;
    *cr = r ? r->cr : NULL;
}

void hevc_enc_ref_free(HevcEncRef *r)
{
    if (r) {
        hevc_enc_ref_clear(r);
        g_free(r);
    }
}

static bool size_ok(int w, int h)
{
    return w > 0 && h > 0 && !(w & 7) && !(h & 7) && w <= 8192 && h <= 8192;
}

const HevcEncParams hevc_params_ctb16 = {
    .log2_ctb = 4, .sao = false, .beta_offset_div2 = 5, .tc_offset_div2 = -2,
    .vui = false,
};

const HevcEncParams hevc_params_ctb32_sao = {
    .log2_ctb = 5, .sao = true, .beta_offset_div2 = 5, .tc_offset_div2 = -5,
    .vui = true,
};

size_t hevc_enc_slice_data(const HevcEncParams *prm,
                           int w, int h, int qp, bool p_slice,
                           const HevcEncRef *ref, HevcEncRef *recon,
                           const uint8_t *y, int sw, int sh, int ys,
                           const uint8_t *uv, int cs,
                           uint8_t *out, size_t cap)
{
    if (!size_ok(w, h)) {
        return 0;
    }
    /* an inter CU's residual may take a few hundred bytes */
    const size_t rbsp_cap = (size_t)(w / 8) * (h / 8) *
                            (prm->inter ? 320 : 48) + 256;
    g_autofree uint8_t *rbsp = g_malloc(rbsp_cap);
    const size_t n = slice_data(prm, w, h, MIN(MAX(qp, 0), 51), p_slice,
                                ref, NULL, false, false, recon, y, sw, sh,
                                ys, uv, cs, rbsp, rbsp_cap);
    return escape(out, cap, rbsp, n);
}

size_t hevc_enc_slice_data_b(const HevcEncParams *prm, int w, int h, int qp,
                             const HevcEncRef *ref0, const HevcEncRef *ref1,
                             bool ref1_same, HevcEncRef *recon,
                             const uint8_t *y, int sw, int sh, int ys,
                             const uint8_t *uv, int cs,
                             uint8_t *out, size_t cap)
{
    if (!size_ok(w, h) || !prm->inter) {
        return 0;
    }
    const size_t rbsp_cap = (size_t)(w / 8) * (h / 8) * 400 + 256;
    g_autofree uint8_t *rbsp = g_malloc(rbsp_cap);
    const size_t n = slice_data(prm, w, h, MIN(MAX(qp, 0), 51), true,
                                ref0, ref1, true, ref1_same, recon, y, sw,
                                sh, ys, uv, cs, rbsp, rbsp_cap);
    return escape(out, cap, rbsp, n);
}

size_t hevc_enc_frame(const HevcEncParams *prm,
                      int w, int h, int qp, bool p_slice, int poc,
                      const HevcEncRef *ref, HevcEncRef *recon,
                      const uint8_t *y, int sw, int sh, int ys,
                      const uint8_t *uv, int cs,
                      uint8_t *out, size_t cap)
{
    uint8_t hdr[128];
    size_t o = 0;
    BitWriter b;

    if (!size_ok(w, h)) {
        return 0;
    }
    qp = MIN(MAX(qp, 0), 51);
    /* the parameter sets Sofia's jc_v200 library itself sends (decoded
     * from its RTSP stream): it codes skip P slices against them, so ours
     * must carry the same fields -- one short-term RPS, 10-bit POC LSBs,
     * cabac_init_present, cu_qp_delta, deblocking with slice override */
    const int level_idc = 63;

    if (p_slice) {
        goto slice;
    }
    /* VPS */
    b = (BitWriter){ .p = hdr, .cap = sizeof(hdr) };
    bw_bits(&b, 0, 4);                      /* vps id */
    bw_bits(&b, 3, 2);                      /* base layer internal, available */
    bw_bits(&b, 0, 6);                      /* max_layers_minus1 */
    bw_bits(&b, 0, 3);                      /* max_sub_layers_minus1 */
    bw_bits(&b, 1, 1);                      /* temporal_id_nesting */
    bw_bits(&b, 0xffff, 16);
    profile_tier_level(&b, level_idc);
    bw_bits(&b, 1, 1);                      /* sub_layer_ordering_info */
    bw_ue(&b, 1);                           /* max_dec_pic_buffering - 1 */
    bw_ue(&b, 0);
    bw_ue(&b, 0);
    bw_bits(&b, 0, 6);                      /* max_layer_id */
    bw_ue(&b, 0);                           /* num_layer_sets_minus1 */
    bw_bits(&b, 1, 1);                      /* timing_info */
    bw_bits(&b, 1000, 32);                  /* num_units_in_tick */
    bw_bits(&b, 12000, 32);                 /* time_scale: 12 fps */
    bw_bits(&b, 0, 1);                      /* poc_proportional_to_timing */
    bw_ue(&b, 0);                           /* num_hrd_parameters */
    bw_bits(&b, 0, 1);                      /* extension */
    bw_trailing(&b);
    o += nal_wrap(out + MIN(o, cap), cap > o ? cap - o : 0, NAL_VPS, hdr, b.n);

    /* SPS */
    b = (BitWriter){ .p = hdr, .cap = sizeof(hdr) };
    bw_bits(&b, 0, 4);                      /* vps id */
    bw_bits(&b, 0, 3);                      /* max_sub_layers_minus1 */
    bw_bits(&b, 1, 1);                      /* temporal_id_nesting */
    profile_tier_level(&b, level_idc);
    bw_ue(&b, 0);                           /* sps id */
    bw_ue(&b, 1);                           /* 4:2:0 */
    bw_ue(&b, w);
    bw_ue(&b, h);
    bw_bits(&b, 1, 1);                      /* conformance_window, */
    bw_ue(&b, 0);                           /*   all offsets 0 */
    bw_ue(&b, 0);
    bw_ue(&b, 0);
    bw_ue(&b, 0);
    bw_ue(&b, 0);                           /* bit depths 8 */
    bw_ue(&b, 0);
    bw_ue(&b, 6);                           /* log2_max_poc_lsb 10 */
    bw_bits(&b, 1, 1);                      /* sub_layer_ordering_info */
    bw_ue(&b, 1);
    bw_ue(&b, 0);
    bw_ue(&b, 0);
    bw_ue(&b, 0);                           /* min CB 8 */
    bw_ue(&b, prm->log2_ctb - 3);           /* CTB 16, 32 or 64 */
    bw_ue(&b, 0);                           /* min TB 4 */
    bw_ue(&b, MIN(prm->log2_ctb, 5) - 2);   /* max TB: the CTB, 32 at most */
    /* the inter coder's engines say what their libraries' SPS says */
    bw_ue(&b, prm->inter ? prm->trafo_depth_inter : 0); /* depth inter */
    bw_ue(&b, prm->inter ? prm->trafo_depth_intra : 0); /* depth intra */
    bw_bits(&b, prm->inter && prm->scaling_list, 1);   /* scaling lists */
    if (prm->inter && prm->scaling_list) {
        bw_bits(&b, 0, 1);                  /*   the defaults */
    }
    bw_bits(&b, 0, 1);                      /* amp */
    bw_bits(&b, prm->sao, 1);               /* sao */
    bw_bits(&b, 0, 1);                      /* pcm */
    bw_ue(&b, 1);                           /* one short-term RPS: */
    bw_ue(&b, 1);                           /*   one negative picture, */
    bw_ue(&b, 0);                           /*   no positive ones, */
    bw_ue(&b, 0);                           /*   delta POC -1, */
    bw_bits(&b, 1, 1);                      /*   used by the current one */
    bw_bits(&b, 0, 1);                      /* long-term refs */
    bw_bits(&b, prm->inter && prm->tmvp, 1); /* temporal mvp */
    bw_bits(&b, 0, 1);                      /* strong intra smoothing */
    bw_bits(&b, prm->vui, 1);               /* vui: */
    if (prm->vui) {
        bw_bits(&b, 0, 8);                  /*   aspect ratio .. display window */
        bw_bits(&b, 1, 1);                  /*   timing info */
        bw_bits(&b, 1000, 32);
        bw_bits(&b, 12000, 32);
        bw_bits(&b, 0, 1);                  /*   poc proportional */
        bw_bits(&b, 0, 1);                  /*   hrd */
        bw_bits(&b, 0, 1);                  /*   bitstream restriction */
    }
    bw_bits(&b, 0, 1);                      /* extension */
    bw_trailing(&b);
    o += nal_wrap(out + MIN(o, cap), cap > o ? cap - o : 0, NAL_SPS, hdr, b.n);

    /* PPS */
    b = (BitWriter){ .p = hdr, .cap = sizeof(hdr) };
    bw_ue(&b, 0);                           /* pps id */
    bw_ue(&b, 0);                           /* sps id */
    bw_bits(&b, 0, 1);                      /* dependent slices */
    bw_bits(&b, 0, 1);                      /* output_flag_present */
    bw_bits(&b, 0, 3);                      /* extra slice header bits */
    bw_bits(&b, prm->inter && prm->sign_hiding, 1); /* sign data hiding */
    bw_bits(&b, 1, 1);                      /* cabac_init_present */
    bw_ue(&b, 0);
    bw_ue(&b, 0);
    bw_se(&b, 0);                           /* init_qp 26 */
    bw_bits(&b, 0, 1);                      /* constrained intra */
    bw_bits(&b, prm->inter && prm->transform_skip, 1); /* transform skip */
    bw_bits(&b, 1, 1);                      /* cu_qp_delta, */
    bw_ue(&b, prm->log2_qg ? prm->log2_ctb - prm->log2_qg : 0); /* QG */
    bw_se(&b, prm->chroma_qp_offset);       /* pps_cb_qp_offset */
    bw_se(&b, prm->chroma_qp_offset);       /* pps_cr_qp_offset */
    bw_bits(&b, 0, 1);                      /* slice chroma qp offsets */
    bw_bits(&b, 0, 1);                      /* weighted pred */
    bw_bits(&b, 0, 1);                      /* weighted bipred */
    bw_bits(&b, 0, 1);                      /* transquant bypass */
    bw_bits(&b, 0, 1);                      /* tiles */
    bw_bits(&b, 0, 1);                      /* entropy sync */
    bw_bits(&b, 1, 1);                      /* loop filter across slices */
    bw_bits(&b, 1, 1);                      /* deblocking control */
    bw_bits(&b, 1, 1);                      /*   override enabled */
    bw_bits(&b, 0, 1);                      /*   disabled */
    bw_se(&b, prm->beta_offset_div2);       /*   beta_offset_div2 */
    bw_se(&b, prm->tc_offset_div2);         /*   tc_offset_div2 */
    bw_bits(&b, 0, 1);                      /* scaling list data */
    bw_bits(&b, 0, 1);                      /* lists modification */
    bw_ue(&b, 0);                           /* parallel merge level */
    bw_bits(&b, 0, 1);                      /* slice header extension */
    bw_bits(&b, 0, 1);                      /* extension */
    bw_trailing(&b);
    o += nal_wrap(out + MIN(o, cap), cap > o ? cap - o : 0, NAL_PPS, hdr, b.n);

slice:
    /* the slice header the library writes (decoded from its stream), then
     * the slice data */
    b = (BitWriter){ .p = hdr, .cap = sizeof(hdr) };
    bw_bits(&b, 1, 1);                      /* first_slice_segment_in_pic */
    if (!p_slice) {
        bw_bits(&b, 0, 1);                  /* no_output_of_prior_pics */
    }
    bw_ue(&b, 0);                           /* pps id */
    bw_ue(&b, p_slice ? 1 : 2);             /* P / I */
    if (p_slice) {
        bw_bits(&b, poc & 1023, 10);        /* pic_order_cnt_lsb */
        bw_bits(&b, 1, 1);                  /* the SPS's RPS */
        if (prm->inter && prm->tmvp) {
            bw_bits(&b, 1, 1);              /* slice_temporal_mvp_enabled */
        }
    }
    if (prm->sao) {
        bw_bits(&b, prm->sao_luma_only ? 2 : 3, 2); /* slice_sao_luma/chroma */
    }
    if (p_slice) {
        bw_bits(&b, 0, 1);                  /* num_ref_idx_active_override */
        bw_bits(&b, prm->cabac_init_flag, 1); /* cabac_init_flag */
        bw_ue(&b, prm->inter ? 5 - (prm->max_merge_cand ?
                                   prm->max_merge_cand : 5) : 1);
                                            /* five_minus_max_num_merge_cand */
    }
    bw_se(&b, qp - 26);                     /* slice_qp_delta */
    bw_bits(&b, 1, 1);                      /* deblocking override: */
    bw_bits(&b, 0, 1);                      /*   on, */
    bw_se(&b, prm->beta_offset_div2);       /*   beta_offset_div2 */
    bw_se(&b, prm->tc_offset_div2);         /*   tc_offset_div2 */
    bw_bits(&b, 1, 1);                      /* loop filter across slices */
    bw_bits(&b, 1, 1);                      /* byte_alignment() */
    while (b.bits) {
        bw_bits(&b, 0, 1);
    }
    /* NAL: header bytes, then the escaped slice data */
    {
        const int type = p_slice ? NAL_TRAIL_R : NAL_IDR_W_RADL;
        const size_t hl = nal_wrap(out + MIN(o, cap), cap > o ? cap - o : 0,
                                   type, hdr, b.n);
        o += hl;
        o += hevc_enc_slice_data(prm, w, h, qp, p_slice, ref, recon, y, sw,
                                 sh, ys, uv, cs,
                                 out + MIN(o, cap), cap > o ? cap - o : 0);
    }
    return o;
}

/* ---- slices for a library's own parameter sets --------------------------- */

typedef struct BitReader {
    uint8_t *p;             /* the RBSP: emulation prevention removed */
    size_t n, pos;          /* bytes, bit position */
    bool err;
} BitReader;

static uint32_t br_u(BitReader *r, int n)
{
    uint32_t v = 0;

    while (n--) {
        if (r->pos >= r->n * 8) {
            r->err = true;
            return 0;
        }
        v = (v << 1) | ((r->p[r->pos >> 3] >> (7 - (r->pos & 7))) & 1);
        r->pos++;
    }
    return v;
}

static uint32_t br_ue(BitReader *r)
{
    int z = 0;

    while (!br_u(r, 1)) {
        if (r->err || ++z > 31) {
            r->err = true;
            return 0;
        }
    }
    return ((1u << z) - 1) + br_u(r, z);
}

static int32_t br_se(BitReader *r)
{
    uint32_t v = br_ue(r);

    return (v & 1) ? (int32_t)((v + 1) / 2) : -(int32_t)(v / 2);
}

/* the RBSP of the NAL unit at nal (header included) into r->p */
static void br_init(BitReader *r, const uint8_t *nal, size_t len)
{
    size_t i;
    int zeros = 0;

    r->p = g_malloc(len + 1);
    r->n = r->pos = 0;
    r->err = false;
    for (i = 2; i < len; i++) {                 /* past the NAL header */
        if (zeros >= 2 && nal[i] == 3) {
            zeros = 0;
            continue;
        }
        r->p[r->n++] = nal[i];
        zeros = nal[i] ? 0 : zeros + 1;
    }
}

static void ptl_skip(BitReader *r, int sub)
{
    int i;
    bool prof[8], lvl[8];

    br_u(r, 32);                                /* general_profile ... */
    br_u(r, 32);                                /* ... flags, 43 + 1 */
    br_u(r, 32);                                /* reserved bits, level */
    for (i = 0; i < sub; i++) {
        prof[i] = br_u(r, 1);
        lvl[i] = br_u(r, 1);
    }
    if (sub > 0) {
        br_u(r, 2 * (8 - sub));
    }
    for (i = 0; i < sub; i++) {
        if (prof[i]) {
            br_u(r, 32);
            br_u(r, 32);
            br_u(r, 24);
        }
        if (lvl[i]) {
            br_u(r, 8);
        }
    }
}

static bool parse_sps(HevcEncHdr *h, BitReader *r)
{
    int sub, i, cnt[65];

    br_u(r, 4);                                 /* vps id */
    sub = br_u(r, 3);
    br_u(r, 1);
    ptl_skip(r, sub);
    if (br_ue(r) != 0 || br_ue(r) != 1) {       /* sps id 0, 4:2:0 */
        return false;
    }
    h->w = br_ue(r);
    h->h = br_ue(r);
    if (br_u(r, 1)) {                           /* conformance window */
        br_ue(r);
        br_ue(r);
        br_ue(r);
        br_ue(r);
    }
    if (br_ue(r) || br_ue(r)) {                 /* 8-bit only */
        return false;
    }
    h->log2_poc_lsb = br_ue(r) + 4;
    for (i = br_u(r, 1) ? 0 : sub; i <= sub; i++) {
        br_ue(r);
        br_ue(r);
        br_ue(r);
    }
    const int log2_min_cb = br_ue(r) + 3;
    const int log2_ctb = log2_min_cb + br_ue(r);
    const int log2_min_tb = br_ue(r) + 2;
    const int log2_max_tb = log2_min_tb + br_ue(r);
    h->prm.trafo_depth_inter = br_ue(r);        /* for inter coding */
    h->prm.trafo_depth_intra = br_ue(r);
    /* every CU 8x8, its TB 8x8 (chroma 4x4) */
    if (log2_min_cb != 3 || log2_ctb < 4 || log2_ctb > 6 ||
        log2_min_tb != 2 || log2_max_tb < 3) {
        return false;
    }
    h->prm.log2_ctb = log2_ctb;
    /*
     * Scaling lists: the defaults only (FH865x's enc.ko sets the flag, its
     * FH885xV200 build does not).  Table 7-6's 8x8 lists are 16 at DC and
     * 4x4 is flat, so a DC-only block scales as without them; scale_m()
     * applies the rest to AC and inter residuals.
     */
    if (br_u(r, 1)) {
        if (br_u(r, 1)) {                       /* sps_scaling_list_data */
            return false;
        }
        h->prm.scaling_list = true;
    }
    br_u(r, 1);                                 /* amp: CUs at MinCb */
    h->prm.sao = br_u(r, 1);
    if (br_u(r, 1)) {                           /* pcm */
        return false;
    }
    h->num_rps = br_ue(r);
    if (h->num_rps > 64) {
        return false;
    }
    h->rps_idx = -1;
    for (i = 0; i < h->num_rps && !r->err; i++) {
        if (i && br_u(r, 1)) {                  /* predicted from i - 1 */
            int j, n = 0;

            br_u(r, 1);                         /* delta_rps_sign */
            br_ue(r);                           /* abs_delta_rps_minus1 */
            for (j = 0; j <= cnt[i - 1]; j++) {
                if (br_u(r, 1) || br_u(r, 1)) {
                    n++;
                }
            }
            cnt[i] = n;
        } else {
            const uint32_t neg = br_ue(r), pos = br_ue(r);
            uint32_t j, d0 = 1, u0 = 0;

            if (neg > 16 || pos > 16 || neg + pos > 16) {
                return false;
            }
            for (j = 0; j < neg + pos; j++) {
                const uint32_t d = br_ue(r), u = br_u(r, 1);

                if (j == 0) {
                    d0 = d;
                    u0 = u;
                }
            }
            cnt[i] = neg + pos;
            if (h->rps_idx < 0 && neg == 1 && pos == 0 && d0 == 0 && u0) {
                h->rps_idx = i;
            }
        }
    }
    h->long_term = br_u(r, 1);
    if (h->long_term) {
        h->num_lt_sps = br_ue(r);
        for (i = 0; i < h->num_lt_sps && !r->err; i++) {
            br_u(r, h->log2_poc_lsb + 1);
        }
    }
    h->tmvp = br_u(r, 1);
    /* strong intra smoothing (32x32 TBs only) and VUI: nothing here */
    return !r->err && h->log2_poc_lsb <= 16;
}

static bool parse_pps(HevcEncHdr *h, BitReader *r)
{
    h->pps_id = br_ue(r);
    if (br_ue(r) != 0 || h->pps_id > 63) {      /* sps id */
        return false;
    }
    br_u(r, 1);                                 /* dependent slices: one
                                                 * slice per picture */
    h->output_flag = br_u(r, 1);
    h->extra_bits = br_u(r, 3);
    if (br_u(r, 1)) {                           /* sign data hiding */
        return false;
    }
    h->cabac_init_present = br_u(r, 1);
    h->num_ref_l0 = br_ue(r) + 1;
    br_ue(r);
    h->init_qp = 26 + br_se(r);
    if (br_u(r, 1)) {                           /* constrained intra */
        return false;
    }
    h->prm.transform_skip = br_u(r, 1);
    if (!br_u(r, 1)) {                          /* cu_qp_delta: the slice */
        return false;                           /* data codes it */
    }
    const int depth = br_ue(r);
    if (depth > h->prm.log2_ctb - 3) {
        return false;
    }
    h->prm.log2_qg = depth ? h->prm.log2_ctb - depth : 0;
    const int cb = br_se(r), cr = br_se(r);
    if (cb != cr) {
        return false;
    }
    h->prm.chroma_qp_offset = cb;
    h->slice_chroma_qp = br_u(r, 1);
    h->weighted_pred = br_u(r, 1);              /* P slices: a table of
                                                 * no weights */
    if (br_u(r, 1) ||                           /* weighted bipred */
        br_u(r, 1) ||                           /* transquant bypass */
        br_u(r, 1) || br_u(r, 1)) {             /* tiles, entropy sync */
        return false;
    }
    h->lf_across_slices = br_u(r, 1);
    h->prm.beta_offset_div2 = h->prm.tc_offset_div2 = 0;
    if (br_u(r, 1)) {                           /* deblocking control */
        h->deblocking_override = br_u(r, 1);
        if (br_u(r, 1)) {                       /* deblocking off */
            return false;
        }
        h->prm.beta_offset_div2 = br_se(r);
        h->prm.tc_offset_div2 = br_se(r);
    }
    if (br_u(r, 1)) {                           /* scaling list data */
        return false;
    }
    br_u(r, 1);                                 /* lists modification:
                                                 * one picture, none */
    if (br_ue(r) != 0) {                        /* parallel merge level */
        return false;
    }
    h->slice_ext = br_u(r, 1);
    if (br_u(r, 1)) {                           /* pps extensions */
        return false;
    }
    return !r->err;
}

bool hevc_enc_parse_headers(HevcEncHdr *h, const uint8_t *buf, size_t len)
{
    bool have_vps = false, have_sps = false, have_pps = false, ok = true;
    size_t i = 0;

    memset(h, 0, sizeof(*h));
    while (ok && i + 3 < len) {
        size_t s, e;

        if (buf[i] || buf[i + 1] || buf[i + 2] != 1) {
            i++;
            continue;
        }
        s = i + 3;
        for (e = s; e + 2 < len; e++) {
            if (!buf[e] && !buf[e + 1] && buf[e + 2] <= 1) {
                break;
            }
        }
        if (e + 2 >= len) {
            e = len;
        }
        if (e - s >= 3) {
            BitReader r;
            const int type = (buf[s] >> 1) & 63;

            br_init(&r, buf + s, e - s);
            if (type == NAL_VPS) {
                have_vps = true;
            } else if (type == NAL_SPS) {
                ok = parse_sps(h, &r);
                have_sps = true;
            } else if (type == NAL_PPS) {
                ok = have_sps && parse_pps(h, &r);
                have_pps = true;
            }
            g_free(r.p);
        }
        i = e;
    }
    return ok && have_vps && have_sps && have_pps && size_ok(h->w, h->h);
}

size_t hevc_enc_hdr_frame(const HevcEncHdr *h, int qp, bool p_slice, int poc,
                          const HevcEncRef *ref, HevcEncRef *recon,
                          const uint8_t *y, int sw, int sh, int ys,
                          const uint8_t *uv, int cs,
                          uint8_t *out, size_t cap)
{
    const HevcEncParams *prm = &h->prm;
    uint8_t hdr[64];
    BitWriter b = { .p = hdr, .cap = sizeof(hdr) };
    int i;

    qp = MIN(MAX(qp, 0), 51);
    /* slice_segment_header() (7.3.6.1) of a picture's one slice */
    bw_bits(&b, 1, 1);                      /* first_slice_segment_in_pic */
    if (!p_slice) {
        bw_bits(&b, 0, 1);                  /* no_output_of_prior_pics */
    }
    bw_ue(&b, h->pps_id);
    bw_bits(&b, 0, h->extra_bits);          /* slice_reserved_flag */
    bw_ue(&b, p_slice ? 1 : 2);             /* P / I */
    if (h->output_flag) {
        bw_bits(&b, 1, 1);                  /* pic_output_flag */
    }
    if (p_slice) {
        bw_bits(&b, poc & ((1 << h->log2_poc_lsb) - 1), h->log2_poc_lsb);
        if (h->rps_idx >= 0) {
            /* the SPS's RPS {POC - 1}: short_term_ref_pic_set_idx in
             * Ceil(Log2(num_short_term_ref_pic_sets)) bits */
            bw_bits(&b, 1, 1);
            for (i = 0; (1 << i) < h->num_rps; i++) {
                continue;
            }
            bw_bits(&b, h->rps_idx, i);
        } else {
            bw_bits(&b, 0, 1);              /* an RPS of its own: */
            if (h->num_rps) {
                bw_bits(&b, 0, 1);          /*   not predicted, */
            }
            bw_ue(&b, 1);                   /*   one negative picture, */
            bw_ue(&b, 0);                   /*   no positive ones, */
            bw_ue(&b, 0);                   /*   delta POC -1, */
            bw_bits(&b, 1, 1);              /*   used by this one */
        }
        if (h->long_term) {
            if (h->num_lt_sps) {
                bw_ue(&b, 0);               /* num_long_term_sps */
            }
            bw_ue(&b, 0);                   /* num_long_term_pics */
        }
        if (h->tmvp) {
            bw_bits(&b, 0, 1);              /* slice_temporal_mvp_enabled */
        }
    }
    if (prm->sao) {
        bw_bits(&b, prm->sao_luma_only ? 2 : 3, 2); /* slice_sao_luma/chroma */
    }
    if (p_slice) {
        if (h->num_ref_l0 != 1) {
            bw_bits(&b, 1, 1);              /* num_ref_idx_active_override */
            bw_ue(&b, 0);                   /*   one reference */
        } else {
            bw_bits(&b, 0, 1);
        }
        if (h->cabac_init_present) {
            bw_bits(&b, prm->cabac_init_flag, 1);
        }
        if (h->weighted_pred) {
            /* pred_weight_table() (7.3.6.3), the weights' defaults */
            bw_ue(&b, 0);                   /* luma_log2_weight_denom */
            bw_se(&b, 0);                   /* delta_chroma_log2_... */
            bw_bits(&b, 0, 1);              /* luma_weight_l0_flag */
            bw_bits(&b, 0, 1);              /* chroma_weight_l0_flag */
        }
        bw_ue(&b, 1);                       /* five_minus_max_num_merge_cand */
    }
    bw_se(&b, qp - h->init_qp);             /* slice_qp_delta */
    if (h->slice_chroma_qp) {
        bw_se(&b, 0);                       /* slice_cb_qp_offset */
        bw_se(&b, 0);                       /* slice_cr_qp_offset */
    }
    if (h->deblocking_override) {
        bw_bits(&b, 0, 1);                  /* the PPS's deblocking */
    }
    if (h->lf_across_slices) {              /* deblocking is on */
        bw_bits(&b, 1, 1);                  /* loop filter across slices */
    }
    if (h->slice_ext) {
        bw_ue(&b, 0);                       /* header extension length */
    }
    bw_bits(&b, 1, 1);                      /* byte_alignment() */
    while (b.bits) {
        bw_bits(&b, 0, 1);
    }

    const size_t hl = nal_wrap(out, cap, p_slice ? NAL_TRAIL_R :
                               NAL_IDR_W_RADL, hdr, b.n);
    return hl + hevc_enc_slice_data(prm, h->w, h->h, qp, p_slice, ref, recon,
                                    y, sw, sh, ys, uv, cs,
                                    out + MIN(hl, cap),
                                    cap > hl ? cap - hl : 0);
}
