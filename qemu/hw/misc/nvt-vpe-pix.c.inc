/*
 * The pre-scaler pixel work of NA51103's VPE and NA51068's VPE321
 * (nvt-engine work=vpe / work=vpe321), included by nvt-engine.c.
 *
 * A job (one column of one) reads the part of the source it processes
 * into a buffer of full-resolution Y, Cb and Cr planes, runs the blocks
 * its registers enable on it -- range conversion, edge smoothing, MRNR,
 * TMNR, sharpening, privacy masks -- and the scaler then samples the
 * buffer for every output.  The two engines share the register layout of
 * these blocks (0x130..0x27C, 0xA00..); where they differ the callers say
 * so (VpeJob).
 *
 * Exact (pixel for pixel, the tests compare against a host-side
 * computation): flips and rotation, the masks' windows, outside / line
 * areas, palette fill, alpha and mosaic, the TMNR reference read and
 * write.  Approximate (Novatek's filters are not documented; the
 * structure follows the registers so a setting has the effect it names):
 * range conversion, edge smoothing, MRNR, TMNR's blend, sharpening.  See
 * docs/novatek.md, "VPE pixel work".
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * A picture in guest memory: UV (Cb Cr pairs) after Y, or 4:2:2; or
 * the H.265 decoder's 16x2 tiles (t16x2, the VPE's source format 7 /
 * VPE321's 6, "420HEVC"): Y and UV both as nvt-h26xdec writes them, a
 * line of 2 x stride bytes holding two rows (two chroma rows in UV) as
 * 32-byte tiles, 16 bytes of the upper row then 16 of the lower, UV at
 * stride x h after Y.
 */
typedef struct VpePic {
    hwaddr base;
    uint32_t stride, h;         /* line offset in pixels, rows */
    bool nv12;                  /* else packed 4:2:2 Cb Y0 Cr Y1 */
    bool uvswap;
    bool t16x2;                 /* 4:2:0 in 16x2 tiles (read only) */
} VpePic;

/* a picture region, Y Cb Cr per pixel (chroma repeated over its pixels) */
typedef struct VpeBuf {
    uint32_t w, h;
    uint8_t *c[3];
} VpeBuf;

/* the picture regions a job may hold; more is a guest error */
#define VPE_BUF_MAX_PIXELS  (16u << 20)

#define VB(b, k, x, y)  ((b)->c[k][(size_t)(y) * (b)->w + (x)])

static bool vpe_buf_alloc(VpeBuf *b, uint32_t w, uint32_t h)
{
    int k;

    memset(b, 0, sizeof(*b));
    if (!w || !h || (uint64_t)w * h > VPE_BUF_MAX_PIXELS) {
        return false;
    }
    b->w = w;
    b->h = h;
    for (k = 0; k < 3; k++) {
        b->c[k] = g_try_malloc((size_t)w * h);
        if (!b->c[k]) {
            while (k--) {
                g_free(b->c[k]);
            }
            return false;
        }
    }
    return true;
}

static void vpe_buf_free(VpeBuf *b)
{
    int k;

    for (k = 0; k < 3; k++) {
        g_free(b->c[k]);
        b->c[k] = NULL;
    }
}

/* rows [y, y + b->h) and columns [x, x + b->w) of a picture into b */
/*
 * bytes [x, x + n) of row r of a 16x2-tiled plane at base, line offset
 * 2 x stride: the tiles they are in, read whole into t
 */
static const uint8_t *t16x2_row(hwaddr base, uint32_t stride, uint32_t x,
                                uint32_t n, uint32_t r, uint8_t *t,
                                uint32_t *t0)
{
    uint32_t first = x / 16, last = (x + n + 15) / 16;

    mem_read(base + (hwaddr)(r / 2) * stride * 2 + first * 32, t,
             (last - first) * 32);
    *t0 = first;
    return t + (r & 1) * 16;
}

#define T16X2(t, t0, x) ((t)[((x) / 16 - (t0)) * 32 + (x) % 16])

static void vpe_pic_read(const VpePic *p, uint32_t x, uint32_t y, VpeBuf *b)
{
    uint32_t a = x & ~1u, n = ((x + b->w + 1) & ~1u) - a, i, j;
    g_autofree uint8_t *line = g_malloc(n * 2 + 2);
    int cb = p->uvswap ? 2 : 1, cr = p->uvswap ? 1 : 2;

    if (p->t16x2) {
        g_autofree uint8_t *t = g_malloc((n / 16 + 3) * 32);
        hwaddr uv = p->base + (hwaddr)p->stride * p->h;
        const uint8_t *row;
        uint32_t t0;

        for (j = 0; j < b->h; j++) {
            row = t16x2_row(p->base, p->stride, x, b->w, y + j, t, &t0);
            for (i = 0; i < b->w; i++) {
                VB(b, 0, i, j) = T16X2(row, t0, x + i);
            }
            row = t16x2_row(uv, p->stride, a, n, (y + j) / 2, t, &t0);
            for (i = 0; i < b->w; i++) {
                uint32_t q = (x + i) & ~1u;

                VB(b, cb, i, j) = T16X2(row, t0, q);
                VB(b, cr, i, j) = T16X2(row, t0, q + 1);
            }
        }
        return;
    }
    for (j = 0; j < b->h; j++) {
        uint32_t row = y + j;

        if (p->nv12) {
            mem_read(p->base + (hwaddr)row * p->stride + x, &VB(b, 0, 0, j),
                     b->w);
            mem_read(p->base + (hwaddr)p->stride * p->h +
                     (hwaddr)(row / 2) * p->stride + a, line, n);
            for (i = 0; i < b->w; i++) {
                uint32_t q = ((x + i) & ~1u) - a;

                VB(b, cb, i, j) = line[q];
                VB(b, cr, i, j) = line[q + 1];
            }
        } else {
            mem_read(p->base + ((hwaddr)row * p->stride + a) * 2, line,
                     n * 2);
            for (i = 0; i < b->w; i++) {
                uint32_t q = (((x + i) & ~1u) - a) * 2;

                VB(b, 0, i, j) = line[(x + i - a) * 2 + 1];
                VB(b, cb, i, j) = line[q];
                VB(b, cr, i, j) = line[q + 2];
            }
        }
    }
}

/*
 * Columns [bx, bx + bw) of the rows of b to a picture at (x, y): Y of
 * every pixel, the chroma of a pair from its even pixel (of an even row
 * for 4:2:0).
 */
static void vpe_pic_write(const VpePic *p, uint32_t x, uint32_t y,
                          const VpeBuf *b, uint32_t bx, uint32_t bw)
{
    uint32_t a = x & ~1u, n = ((x + bw + 1) & ~1u) - a, i, j;
    g_autofree uint8_t *line = g_malloc(n * 2 + 2);
    int cb = p->uvswap ? 2 : 1, cr = p->uvswap ? 1 : 2;

    for (j = 0; j < b->h; j++) {
        uint32_t row = y + j;

        if (p->nv12) {
            hwaddr uv = p->base + (hwaddr)p->stride * p->h +
                        (hwaddr)(row / 2) * p->stride + a;

            mem_write(p->base + (hwaddr)row * p->stride + x,
                      &VB(b, 0, bx, j), bw);
            if (row & 1) {
                continue;
            }
            mem_read(uv, line, n);
            for (i = 0; i < bw; i++) {
                uint32_t q = (x + i) - a;

                if (!(q & 1)) {
                    line[q] = VB(b, cb, bx + i, j);
                    line[q + 1] = VB(b, cr, bx + i, j);
                }
            }
            mem_write(uv, line, n);
        } else {
            hwaddr r = p->base + ((hwaddr)row * p->stride + a) * 2;

            mem_read(r, line, n * 2);
            for (i = 0; i < bw; i++) {
                uint32_t q = (x + i) - a;

                line[q * 2 + 1] = VB(b, 0, bx + i, j);
                if (!(q & 1)) {
                    line[q * 2] = VB(b, cb, bx + i, j);
                    line[q * 2 + 2] = VB(b, cr, bx + i, j);
                }
            }
            mem_write(r, line, n * 2);
        }
    }
}

/*
 * Pixel (u, v) of a w x h picture turned by rot (2 clockwise, 3 counter-
 * clockwise, else not) and then flipped (hf / vf, in the turned
 * picture): the pixel (x, y) of the picture it comes from.
 */
static void vpe_unmap(int rot, bool hf, bool vf, uint32_t w, uint32_t h,
                      uint32_t u, uint32_t v, uint32_t *x, uint32_t *y)
{
    uint32_t tw = rot == 2 || rot == 3 ? h : w;
    uint32_t th = rot == 2 || rot == 3 ? w : h;

    u = hf ? tw - 1 - u : u;
    v = vf ? th - 1 - v : v;
    switch (rot) {
    case 2:
        *x = v;
        *y = h - 1 - u;
        break;
    case 3:
        *x = w - 1 - v;
        *y = u;
        break;
    default:
        *x = u;
        *y = v;
        break;
    }
}

static uint8_t clamp_u8(int v)
{
    return v < 0 ? 0 : v > 255 ? 255 : v;
}

/* a/b rounded to the nearest, for any sign of a (b > 0) */
static int div_round(int a, int b)
{
    return a >= 0 ? (a + b / 2) / b : -((-a + b / 2) / b);
}

/*
 * Range conversion (0x008 [21:20] for the source, an output's control
 * [9:8]): 2 full ("PC") to limited ("TV") range, 3 back; the BT.601
 * scales (Y 219 / 255, chroma 224 / 255 around 128), rounded.
 */
static void vpe_drt_lut(int drt, uint8_t lut[2][256])
{
    int v, k;

    for (k = 0; k < 2; k++) {
        int span = k ? 224 : 219;

        for (v = 0; v < 256; v++) {
            if (drt == 2) {
                lut[k][v] = 16 + div_round(v * span, 255);
            } else if (drt == 3) {
                lut[k][v] = clamp_u8(div_round((v - 16) * 255, span));
            } else {
                lut[k][v] = v;
            }
        }
    }
}

static void vpe_drt_buf(int drt, VpeBuf *b)
{
    uint8_t lut[2][256];
    size_t i, n = (size_t)b->w * b->h;
    int k;

    if (drt != 2 && drt != 3) {
        return;
    }
    vpe_drt_lut(drt, lut);
    for (k = 0; k < 3; k++) {
        for (i = 0; i < n; i++) {
            b->c[k][i] = lut[!!k][b->c[k][i]];
        }
    }
}

/* the plane's pixel at (x, y), the picture's edge repeated outside it */
static uint8_t px_at(const uint8_t *p, uint32_t w, uint32_t h, int x, int y)
{
    x = x < 0 ? 0 : x >= (int)w ? (int)w - 1 : x;
    y = y < 0 ? 0 : y >= (int)h ? (int)h - 1 : y;
    return p[(size_t)y * w + x];
}

/* ---- sharpening (0x240..0x25C) ---- */

/*
 * An unsharp mask on Y.  The detail d is the pixel minus its 3x3
 * binomial blur; coring_th (0x248 [7:0]) plus the noise curve at the
 * pixel's level (0x24C.., 17 points 16 levels apart) times noise_level
 * (0x240 [31:24]) / 256 is cut from it.  The edge weight w (0..255) is
 * (|dx| + |dy| - edge_weight_th) * edge_weight_gain / 64 (0x240 [15:8],
 * [23:16]); the strength goes from flat_sharp_str (0x244 [23:16]) at
 * w = 0 to the edge strengths (str1 at [7:0] blending to str2 at [15:8]
 * as w grows) at w = 255.  The pixel moves by d * strength / 8, at most
 * bright_halo_clip up and dark_halo_clip down (0x248 [23:16], [31:24]).
 * blend_inv_gamma and the edge weight source are not modelled.
 */
static void vpe_sharpen(NvtEngineState *s, VpeBuf *b)
{
    uint32_t ew = rd(s, 0x240), st = rd(s, 0x244), cl = rd(s, 0x248);
    int th = (ew >> 8) & 0xFF, gain = (ew >> 16) & 0xFF, nl = ew >> 24;
    int e1 = st & 0xFF, e2 = (st >> 8) & 0xFF, fl = (st >> 16) & 0xFF;
    int cor = cl & 0xFF, bright = (cl >> 16) & 0xFF, dark = cl >> 24;
    uint8_t curve[18];
    g_autofree uint8_t *y = g_memdup2(b->c[0], (size_t)b->w * b->h);
    uint32_t i, j;

    for (i = 0; i < 17; i++) {
        curve[i] = rd(s, 0x24C + (i & ~3u)) >> (8 * (i & 3));
    }
    curve[17] = curve[16];
    for (j = 0; j < b->h; j++) {
        for (i = 0; i < b->w; i++) {
            int c = px_at(y, b->w, b->h, i, j);
            int n = px_at(y, b->w, b->h, i, j - 1);
            int so = px_at(y, b->w, b->h, i, j + 1);
            int we = px_at(y, b->w, b->h, i - 1, j);
            int ea = px_at(y, b->w, b->h, i + 1, j);
            int blur = (4 * c + 2 * (n + so + we + ea) +
                        px_at(y, b->w, b->h, i - 1, j - 1) +
                        px_at(y, b->w, b->h, i + 1, j - 1) +
                        px_at(y, b->w, b->h, i - 1, j + 1) +
                        px_at(y, b->w, b->h, i + 1, j + 1) + 8) >> 4;
            int d = c - blur, a = abs(ea - we) + abs(so - n);
            int w = (a - th) * gain / 64;
            int es, str, cth, delta;

            w = w < 0 ? 0 : w > 255 ? 255 : w;
            es = e1 + (e2 - e1) * w / 255;
            str = fl + (es - fl) * w / 255;
            cth = cor + (((curve[c >> 4] * (16 - (c & 15)) +
                           curve[(c >> 4) + 1] * (c & 15)) >> 4) * nl >> 8);
            if (abs(d) <= cth) {
                continue;
            }
            d -= d > 0 ? cth : -cth;
            delta = d * str / 8;
            delta = delta > bright ? bright : delta < -dark ? -dark : delta;
            VB(b, 0, i, j) = clamp_u8(c + delta);
        }
    }
}

/* ---- MRNR (0x130..0x168) ---- */

/*
 * One smoothing pass over a plane: each pixel moves toward the mean of
 * itself and those of its eight neighbours at distance dist (the 3x3
 * ring, or the 5x5 one's corners and edge centres) that differ from it
 * by at most its threshold, by str / 15.  thr[] holds a threshold per
 * level (the pixel >> 5) or one for all.
 */
static void vpe_smooth(uint8_t *p, uint32_t w, uint32_t h, int dist,
                       const uint8_t *thr, bool per_level, int str)
{
    g_autofree uint8_t *src = g_memdup2(p, (size_t)w * h);
    uint32_t i, j;
    int dx, dy;

    for (j = 0; j < h; j++) {
        for (i = 0; i < w; i++) {
            int c = src[(size_t)j * w + i], sum = c, n = 1;
            int t = thr[per_level ? c >> 5 : 0], avg;

            for (dy = -dist; dy <= dist; dy += dist) {
                for (dx = -dist; dx <= dist; dx += dist) {
                    int v;

                    if (!dx && !dy) {
                        continue;
                    }
                    v = px_at(src, w, h, (int)i + dx, (int)j + dy);
                    if (abs(v - c) <= t) {
                        sum += v;
                        n++;
                    }
                }
            }
            avg = (sum + n / 2) / n;
            p[(size_t)j * w + i] = clamp_u8(c + (avg - c) * str / 15);
        }
    }
}

/*
 * Edge-preserving smoothing in two layers: Y at distance 1 with the
 * thresholds 0x140..0x147 and strength 0x168 [3:0], then at distance 2
 * with 0x148..0x14F and [7:4] (the threshold of a level, the pixel >> 5,
 * is the byte / 4); Cb and Cr at distance 1 with the edge-detection
 * thresholds 0x130 / 0x138 [25:16] / 4 and strength 0x168 [23:20].  The
 * luma edge-detection tables are not used.
 */
static void vpe_mrnr(NvtEngineState *s, VpeBuf *b)
{
    uint32_t nr = rd(s, 0x168);
    int s1 = nr & 15, s2 = (nr >> 4) & 15, sc = (nr >> 20) & 15, l, k;
    uint8_t t[2][8], tc;

    for (l = 0; l < 2; l++) {
        for (k = 0; k < 8; k++) {
            t[l][k] = ((rd(s, 0x140 + 8 * l + (k & 4)) >> (8 * (k & 3))) &
                       0xFF) / 4;
        }
    }
    if (s1) {
        vpe_smooth(b->c[0], b->w, b->h, 1, t[0], true, s1);
    }
    if (s2) {
        vpe_smooth(b->c[0], b->w, b->h, 2, t[1], true, s2);
    }
    for (k = 1; sc && k < 3; k++) {
        tc = ((rd(s, k == 1 ? 0x130 : 0x138) >> 16) & 0x3FF) / 4;
        vpe_smooth(b->c[k], b->w, b->h, 1, &tc, false, sc);
    }
}

/* ---- edge smoothing (VPE321 0x3D0..0x3D8) ---- */

/*
 * Smoothing along edges, on Y: the gradients across the four directions
 * (horizontal, vertical, the diagonals) of each pixel; their largest is
 * its edge energy.  Below edeng_th_lo (0x3D0 [7:0]) the pixel is left
 * alone; the weight ew rises from ew_lo ([21:16]) by ew_slope (0x3D4
 * [13:0]) / 8 per step of energy above it, to ew_hi ([29:24]).  When the
 * largest gradient exceeds the smallest by edi_th ([21:16] of 0x3D4) or
 * more, the pixel moves by ew / 32 toward the 5-tap filter [fa fb fc fb
 * fa] / 16 (0x3D8 [3:0], [11:8], [20:16]) along the direction of the
 * smallest gradient, the edge.  A straight edge along a row, a column or
 * a diagonal is thus left as it is, a staircase is smoothed.
 */
static void vpe_edge_smooth(NvtEngineState *s, VpeBuf *b)
{
    static const int dir[4][2] = { { 1, 0 }, { 0, 1 }, { 1, 1 }, { 1, -1 } };
    uint32_t r0 = rd(s, 0x3D0), r1 = rd(s, 0x3D4), r2 = rd(s, 0x3D8);
    int lo = r0 & 0xFF, ew_lo = (r0 >> 16) & 0x3F, ew_hi = (r0 >> 24) & 0x3F;
    int slope = r1 & 0x3FFF, edi = (r1 >> 16) & 0x3F;
    int fa = r2 & 0xF, fb = (r2 >> 8) & 0xF, fc = (r2 >> 16) & 0x1F;
    g_autofree uint8_t *y = g_memdup2(b->c[0], (size_t)b->w * b->h);
    uint32_t i, j;

    for (j = 0; j < b->h; j++) {
        for (i = 0; i < b->w; i++) {
            int g[4], k, kmin = 0, gmax = 0, ew, f;
            int c = px_at(y, b->w, b->h, i, j);

            for (k = 0; k < 4; k++) {
                g[k] = abs(px_at(y, b->w, b->h, i + dir[k][0], j + dir[k][1]) -
                           px_at(y, b->w, b->h, i - dir[k][0], j - dir[k][1]));
                kmin = g[k] < g[kmin] ? k : kmin;
                gmax = MAX(gmax, g[k]);
            }
            if (gmax < lo || gmax - g[kmin] < edi) {
                continue;
            }
            ew = ew_lo + (gmax - lo) * slope / 8;
            ew = MIN(ew, ew_hi);
            k = kmin;           /* along the edge */
            f = (fa * (px_at(y, b->w, b->h, i - 2 * dir[k][0], j - 2 * dir[k][1]) +
                       px_at(y, b->w, b->h, i + 2 * dir[k][0], j + 2 * dir[k][1])) +
                 fb * (px_at(y, b->w, b->h, i - dir[k][0], j - dir[k][1]) +
                       px_at(y, b->w, b->h, i + dir[k][0], j + dir[k][1])) +
                 fc * c + 8) >> 4;
            VB(b, 0, i, j) = clamp_u8(c + (f - c) * ew / 32);
        }
    }
}

/* ---- TMNR (0x170..0x23C) ---- */

/* the TMNR's DMA and column registers of one engine */
typedef struct VpeTmnrRegs {
    hwaddr refr, refw;          /* reference read / write address regs */
    bool hi;                    /* +4 holds address bits 35:32 */
    int size_bits;              /* 0x014 / 0x018 field width */
    bool refr_own_size;         /* the reference's size is 0x014's */
    hwaddr col;                 /* the column block: +4 x, +8 crop */
    bool crop_flag;             /* the crop's [31] turns it on */
} VpeTmnrRegs;

/*
 * The fraction (/ 256) of the way a pixel moves toward its reference:
 * strength / (strength + 16) (8: a third, 16: half), times the motion
 * factor: 1 up to a difference of k1, falling to 0 at k2.
 */
static int vpe_tmnr_w(int d, int k1, int k2, int str)
{
    int m = d <= k1 ? 256 : d >= k2 || k2 <= k1 ? 0 :
            256 * (k2 - d) / (k2 - k1);

    return str * 256 / (str + 16) * m / 256;
}

/*
 * Temporal noise reduction against a reference picture, per channel (Y
 * when 0x170 [0], Cb / Cr when [1]): each pixel moves toward the
 * reference's by vpe_tmnr_w() of their difference, the motion thresholds
 * 0x174 ([7:0] / [15:8] Y k1 / k2, [23:16] / [31:24] chroma) and the 3D
 * strengths 0x17C [7:0] Y / [15:8] chroma; then toward the mean of its
 * 3x3 neighbours that differ from it by at most the 2D LUT's first
 * threshold (0x200 / 0x224 [7:0]), by the 2D strength ([23:16] / [31:24])
 * the same way.  The reference is read (0x008 [2], unless 0x238 [0]: the
 * source is its own reference) from its picture at the column's
 * reference x and 0x020 [28:16]; the result is written (0x008 [0]) to the
 * reference-write picture at the column's write x and 0x024 [12:0].
 * Noise models, LUTs beyond the first entry, dithering, false-colour
 * suppression and the motion buffers are not modelled.  The reference
 * picture is the source's size and format on NA51103 (the flow's
 * reference is the previous source), 0x014's size in the format 0x008
 * [15:13] on VPE321; the written one 0x018's size.
 */
static void vpe_tmnr(NvtEngineState *s, VpeBuf *b, const VpeTmnrRegs *t,
                     const VpePic *src)
{
    uint32_t g8 = rd(s, 0x008), ctl = rd(s, 0x170), th = rd(s, 0x174);
    uint32_t str = rd(s, 0x17C), mask = (1u << t->size_bits) - 1;
    bool v321 = !t->hi;
    VpePic rp = *src;
    VpeBuf ref = { 0 };
    bool use_ref = (g8 & 4) && !(rd(s, 0x238) & 1);
    uint32_t rx = rd(s, t->col + 4) & 0x1FFF, ry = (rd(s, 0x020) >> 16) & 0x1FFF;
    int k;

    if (v321) {
        rp.nv12 = ((g8 >> 13) & 7) == 4;
    }
    rp.uvswap = g8 & (1u << 25);
    if (use_ref) {
        rp.base = rd(s, t->refr) |
                  (t->hi ? (hwaddr)(rd(s, t->refr + 4) & 0xF) << 32 : 0);
        if (t->refr_own_size) {
            rp.stride = rd(s, 0x014) & mask;
            rp.h = (rd(s, 0x014) >> 16) & mask;
        }
        if (!rp.base || rx + b->w > rp.stride || ry + b->h > rp.h ||
            !vpe_buf_alloc(&ref, b->w, b->h)) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: TMNR reference (%u, %u) "
                          "%ux%u outside its %ux%u picture\n", s->name, rx,
                          ry, b->w, b->h, rp.stride, rp.h);
            use_ref = false;
        } else {
            vpe_pic_read(&rp, rx, ry, &ref);
        }
    }
    for (k = 0; k < 3; k++) {
        int k1 = k ? (th >> 16) & 0xFF : th & 0xFF;
        int k2 = k ? th >> 24 : (th >> 8) & 0xFF;
        int s3 = k ? (str >> 8) & 0xFF : str & 0xFF;
        int s2 = k ? str >> 24 : (str >> 16) & 0xFF;
        uint8_t t2 = rd(s, k ? 0x224 : 0x200) & 0xFF;
        uint8_t *p = b->c[k];
        size_t i, n = (size_t)b->w * b->h;

        if (!(ctl & (k ? 2 : 1))) {
            continue;
        }
        if (use_ref && s3) {
            for (i = 0; i < n; i++) {
                int c = p[i], r = ref.c[k][i];

                p[i] = clamp_u8(c + (r - c) * vpe_tmnr_w(abs(r - c), k1, k2,
                                                         s3) / 256);
            }
        }
        if (s2) {
            g_autofree uint8_t *cur = g_memdup2(p, n);
            uint32_t x, y;

            for (y = 0; y < b->h; y++) {
                for (x = 0; x < b->w; x++) {
                    int c = cur[(size_t)y * b->w + x], sum = c, m = 1, dx, dy;

                    for (dy = -1; dy <= 1; dy++) {
                        for (dx = -1; dx <= 1; dx++) {
                            int v = px_at(cur, b->w, b->h, x + dx, y + dy);

                            if ((dx || dy) && abs(v - c) <= t2) {
                                sum += v;
                                m++;
                            }
                        }
                    }
                    sum = (sum + m / 2) / m;
                    p[(size_t)y * b->w + x] =
                        clamp_u8(c + (sum - c) * s2 / (s2 + 16));
                }
            }
        }
    }
    vpe_buf_free(&ref);
    if (g8 & 1) {
        uint32_t wsz = rd(s, 0x018), crop = rd(s, t->col + 8);
        uint32_t wx = (rd(s, t->col + 4) >> 16) & 0x1FFF;
        uint32_t wy = rd(s, 0x024) & 0x1FFF;
        uint32_t cx = crop & 0x1FFF, cw = (crop >> 16) & 0x1FFF;
        VpePic wp = rp;

        if (t->crop_flag) {
            cw &= 0xFFF;
        }
        if (t->crop_flag ? !(crop >> 31) : !cw) {
            cx = 0;
            cw = b->w;
        }
        wp.base = rd(s, t->refw) |
                  (t->hi ? (hwaddr)(rd(s, t->refw + 4) & 0xF) << 32 : 0);
        wp.stride = wsz & mask;
        wp.h = (wsz >> 16) & mask;
        wp.uvswap = g8 & (1u << 26);
        if (!wp.base || cx + cw > b->w || wx + cw > wp.stride ||
            wy + b->h > wp.h) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: TMNR reference write (%u, "
                          "%u) %ux%u outside its %ux%u picture\n", s->name,
                          wx, wy, cw, b->h, wp.stride, wp.h);
        } else {
            vpe_pic_write(&wp, wx, wy, b, cx, cw);
        }
    }
}

/* ---- privacy masks (0xA00..0xB24) ---- */

/*
 * Pixel (x, y) is inside window k's quadrilateral: its four lines
 * a*x + b*y + c (+0x04 + 8 j: [15:0] a, [31:16] b signed, +0x08 [29:0] c
 * signed), taken at the pixel's centre, all have the same sign (zero
 * counting as either).  NA51103's kflow orders the corners clockwise on
 * the screen, NA51068's vendor kflow counter-clockwise: either way an
 * axis-aligned rectangle from (x0, y0) to (x1, y1) covers
 * [x0, x1) x [y0, y1).
 */
static bool vpe_mask_in(const int32_t ln[4][3], int64_t x, int64_t y)
{
    bool neg = false, pos = false;
    int j;

    for (j = 0; j < 4; j++) {
        int64_t v = 2 * (ln[j][0] * x + ln[j][1] * y + ln[j][2]) +
                    ln[j][0] + ln[j][1];

        neg |= v < 0;
        pos |= v > 0;
    }
    return !(neg && pos);
}

/*
 * The masks: window k on in 0x004 [8 + k], at 0xA08 + 0x24 k: [1:0]
 * mosaic (NA51103; VPE321's mask_did, taken the same), [6:4] its palette
 * entry, [9:8] the area -- 0 inside the quadrilateral, 1 outside it, 2
 * its outline (the inside pixels next to an outside one) -- and [24:16]
 * 256 minus the alpha (kdrv_vpe writes 256 - alpha; NA51068's vendor
 * kflow_vpe gives vpe321_drv 256 - alpha too), 0 opaque.  A masked
 * pixel takes the palette colour, or with mosaic the mean of its block
 * (0xA00 [23:16] x [31:24], on a grid from the picture's origin, the
 * block's pixels within this job), blended over the pixel by alpha / 256.
 * Window 0 has the highest priority: a pixel takes the first window that
 * hits it.  (ox, oy): b's place in the mask coordinates (the source
 * picture's on NA51103, the turned and flipped picture's on VPE321).
 * The per-line "outside" bits ([31:30] of the c words) are not used (the
 * window's area says it), nor VPE321's bitmap masks.
 */
static void vpe_masks(NvtEngineState *s, VpeBuf *b, uint32_t ox, uint32_t oy,
                      bool v321)
{
    uint32_t en = (rd(s, 0x004) >> 8) & 0xFF, mz = rd(s, 0xA00);
    uint32_t bw = MAX((mz >> 16) & 0xFF, 1), bh = MAX(mz >> 24, 1);
    int32_t ln[8][4][3];
    uint32_t ctl[8], i, j;
    uint8_t *mos[3] = { NULL, NULL, NULL };
    int k, l, c;

    if (!en) {
        return;
    }
    for (k = 0; k < 8; k++) {
        hwaddr w = 0xA08 + 0x24 * k;

        ctl[k] = rd(s, w);
        for (l = 0; l < 4; l++) {
            uint32_t ab = rd(s, w + 4 + 8 * l), cc = rd(s, w + 8 + 8 * l);

            ln[k][l][0] = (int16_t)(ab & 0xFFFF);
            ln[k][l][1] = (int16_t)(ab >> 16);
            ln[k][l][2] = (int32_t)(cc << 2) >> 2;
        }
        if ((en & (1u << k)) && (ctl[k] & 3) && !mos[0]) {
            /* the mosaic: each block's mean, over the job's pixels */
            uint32_t x0, y0, x1, y1;

            for (c = 0; c < 3; c++) {
                mos[c] = g_malloc((size_t)b->w * b->h);
            }
            for (y0 = 0; y0 < b->h; y0 = y1) {
                y1 = MIN(b->h, (oy + y0) / bh * bh + bh - oy);
                for (x0 = 0; x0 < b->w; x0 = x1) {
                    uint64_t sum[3] = { 0, 0, 0 }, n;

                    x1 = MIN(b->w, (ox + x0) / bw * bw + bw - ox);
                    n = (uint64_t)(x1 - x0) * (y1 - y0);
                    for (j = y0; j < y1; j++) {
                        for (i = x0; i < x1; i++) {
                            for (c = 0; c < 3; c++) {
                                sum[c] += VB(b, c, i, j);
                            }
                        }
                    }
                    for (c = 0; c < 3; c++) {
                        uint8_t m = (sum[c] + n / 2) / n;

                        for (j = y0; j < y1; j++) {
                            memset(&mos[c][(size_t)j * b->w + x0], m, x1 - x0);
                        }
                    }
                }
            }
        }
    }
    for (j = 0; j < b->h; j++) {
        for (i = 0; i < b->w; i++) {
            int64_t x = ox + i, y = oy + j;

            for (k = 0; k < 8; k++) {
                uint32_t area = (ctl[k] >> 8) & 3, al, pal;
                bool hit, in;

                if (!(en & (1u << k))) {
                    continue;
                }
                in = vpe_mask_in(ln[k], x, y);
                if (area == 1) {
                    hit = !in;
                } else if (area == 2) {
                    hit = in && (!vpe_mask_in(ln[k], x - 1, y) ||
                                 !vpe_mask_in(ln[k], x + 1, y) ||
                                 !vpe_mask_in(ln[k], x, y - 1) ||
                                 !vpe_mask_in(ln[k], x, y + 1));
                } else {
                    hit = in;
                }
                if (!hit) {
                    continue;
                }
                al = (ctl[k] >> 16) & 0x1FF;
                al = 256 - MIN(al, 256);
                pal = rd(s, 0x260 + 4 * ((ctl[k] >> 4) & 7));
                for (c = 0; c < 3; c++) {
                    int o = VB(b, c, i, j);
                    int m = (ctl[k] & 3) ? mos[c][(size_t)j * b->w + i] :
                            (pal >> (8 * c)) & 0xFF;

                    VB(b, c, i, j) = (m * al + o * (256 - al) + 128) >> 8;
                }
                break;
            }
        }
    }
    for (c = 0; c < 3; c++) {
        g_free(mos[c]);
    }
}

/* ---- the job's pre-scaler work ---- */

enum { VPE_ST_MRNR, VPE_ST_TMNR, VPE_ST_SHP };

/*
 * Runs what 0x004 enables on b, the job's part of the source picture
 * src (b's place in the mask coordinates (mx, my)): the
 * source's range conversion, then (VPE321) edge smoothing, then MRNR,
 * TMNR and sharpening -- on VPE321 in the order of their pipe positions
 * (0x3C0 [3:0] / [11:8] / [19:16], 15: not in the pipe; all 0: this
 * order), on NA51103 always so -- then the masks.
 */
static void vpe_prescale(NvtEngineState *s, VpeBuf *b, const VpePic *src,
                         uint32_t mx, uint32_t my, bool v321, int col)
{
    uint32_t en = rd(s, 0x004), pipe = rd(s, 0x3C0);
    bool on[3];
    int pos[3], st, p;
    VpeTmnrRegs t;

    vpe_drt_buf((rd(s, 0x008) >> 20) & 3, b);
    if (v321) {
        on[VPE_ST_SHP] = en & 4;
        on[VPE_ST_MRNR] = en & 8;
        on[VPE_ST_TMNR] = en & 0x10;
        pos[VPE_ST_SHP] = pipe & 0xF;
        pos[VPE_ST_MRNR] = (pipe >> 8) & 0xF;
        pos[VPE_ST_TMNR] = (pipe >> 16) & 0xF;
        if (!pipe && !rd(s, 0x3C4)) {
            pos[VPE_ST_MRNR] = 0;
            pos[VPE_ST_TMNR] = 1;
            pos[VPE_ST_SHP] = 2;
        }
        t = (VpeTmnrRegs) { .refr = 0x308, .refw = 0x30C, .hi = false,
                            .size_bits = 13, .refr_own_size = true,
                            .col = 0x800 + 0x20 * col, .crop_flag = false };
        if (en & 2) {
            vpe_edge_smooth(s, b);
        }
    } else {
        on[VPE_ST_SHP] = en & 8;
        on[VPE_ST_MRNR] = en & 0x10;
        on[VPE_ST_TMNR] = en & 0x20;
        pos[VPE_ST_MRNR] = 0;
        pos[VPE_ST_TMNR] = 1;
        pos[VPE_ST_SHP] = 2;
        t = (VpeTmnrRegs) { .refr = 0x310, .refw = 0x318, .hi = true,
                            .size_bits = 14, .refr_own_size = false,
                            .col = 0x800, .crop_flag = true };
    }
    for (p = 0; p < 15; p++) {
        for (st = 0; st < 3; st++) {
            if (!on[st] || pos[st] != p) {
                continue;
            }
            switch (st) {
            case VPE_ST_MRNR:
                vpe_mrnr(s, b);
                break;
            case VPE_ST_TMNR:
                vpe_tmnr(s, b, &t, src);
                break;
            case VPE_ST_SHP:
                vpe_sharpen(s, b);
                break;
            }
        }
    }
    vpe_masks(s, b, mx, my, v321);
}
