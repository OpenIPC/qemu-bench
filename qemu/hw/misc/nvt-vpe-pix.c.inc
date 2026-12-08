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
 * write, the tile layouts.  Approximate (Novatek's filters are not
 * documented; the structure follows the registers so a setting has the
 * effect it names): range conversion, edge smoothing, MRNR, TMNR's blend,
 * noise model, LUTs, dithering, false-colour suppression and motion
 * buffers, sharpening, VPE321's bitmap format.  See docs/novatek.md, "VPE
 * pixel work".
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * A picture in guest memory: 4:2:0 semi-planar (Y, then the chroma pairs
 * at stride * h) or packed 4:2:2 (Cb Y0 Cr Y1), either raster or in
 * tiles.  The 4:2:0 pairs are in the chip's order: Cb Cr (NV12), or Cr Cb
 * (NV21) for crcb -- the engines' yuv420-nv21 (NA51068's and NA51103's,
 * where HDAL's YUV420 is NV21; see nvt-engine.c) --, each swapped by its
 * UV swap bit (uvswap).  The layouts:
 *
 *   PIC_MB     macroblock scan (YUV420 MB / YUV422 MB): 16x16 pixel tiles
 *              in raster order, each tile's rows one after another.  NV12:
 *              Y in tiles of 16x16 bytes (256), CbCr in tiles of 16 bytes
 *              by 8 chroma rows (128), a row of tiles 16 / 8 times the line
 *              offset (NA51068's JPEG source, nvt-media jpg68).  4:2:2:
 *              tiles of 32 bytes by 16 rows (512), the packed pixels of
 *              16x16 (this model's reading: the MB DMA applied to the
 *              packed lines; no consumer of it reads it back otherwise).
 *   PIC_T16X2  the H.265 decoder's 16x2 tiles (nvt-h26xdec hevc-16x2): a
 *              "line" of 2 * stride bytes holds two rows as 32-byte tiles,
 *              16 bytes of the upper row then 16 of the lower; CbCr the
 *              same with chroma rows, after stride * h.
 *   PIC_SCE    NV12 compressed (HDAL's YUV420 SCE), as the nvt-sce.h
 *              stand-in keeps it: each row at the SCE line offset
 *              nvt_sce_pitch(stride), resampled into nvt_sce_line(stride)
 *              bytes; the CbCr rows after h of them.  Read, a row is
 *              stretched back; written, only the stand-in bytes of the
 *              pixels written change.
 */
enum { PIC_RASTER, PIC_MB, PIC_T16X2, PIC_SCE };

typedef struct VpePic {
    hwaddr base;
    uint32_t stride, h;         /* line offset in pixels, rows */
    bool nv12;                  /* 4:2:0 semi-planar, else packed 4:2:2 */
    bool uvswap;                /* the UV swap bit: the other order */
    bool crcb;                  /* 4:2:0: the chip's order is Cr Cb (NV21) */
    int tiles;                  /* PIC_RASTER, PIC_MB, PIC_T16X2, PIC_SCE */
} VpePic;

/*
 * The offset of byte xb of row `row` of a plane (0: Y, or the packed
 * pixels; 1: NV12's CbCr, row a chroma row) from the picture's base.
 */
static hwaddr pic_off(const VpePic *p, int plane, uint32_t row, uint32_t xb)
{
    hwaddr lb = p->nv12 ? p->stride : 2 * (hwaddr)p->stride;
    hwaddr o = plane ? (hwaddr)p->stride * p->h : 0;
    uint32_t tw, th;

    switch (p->tiles) {
    case PIC_MB:
        tw = p->nv12 ? 16 : 32;
        th = plane ? 8 : 16;
        return o + (row / th) * lb * th + (hwaddr)(xb / tw) * tw * th +
               (row % th) * tw + xb % tw;
    case PIC_T16X2:
        return o + (row / 2) * lb * 2 + (hwaddr)(xb / 16) * 32 +
               (row % 2) * 16 + xb % 16;
    default:
        return o + row * lb + xb;
    }
}

/*
 * Plain bytes [xb, xb + n) of an SCE row (chroma: whole CbCr pairs, xb
 * and xb + n even or the row's end), to or from buf
 */
static void pic_sce_io(const VpePic *p, int plane, uint32_t row, uint32_t xb,
                       uint32_t n, uint8_t *buf, bool write)
{
    uint32_t w = p->stride, pitch = nvt_sce_pitch(w), x1 = MIN(xb + n, w);
    hwaddr a = p->base + (plane ? (hwaddr)pitch * p->h : 0) +
               (hwaddr)row * pitch;
    g_autofree uint8_t *pk = g_malloc(nvt_sce_line(w) + 2);
    uint32_t i0, i1;

    if (xb >= x1) {
        return;
    }
    if (write) {
        nvt_sce_span(w, plane, xb, x1, &i0, &i1);
        nvt_sce_pack_part(buf, w, plane, xb, i0, i1, pk);
        mem_write(a + i0, pk, i1 - i0);
    } else {
        mem_read(a, pk, nvt_sce_line(w));
        nvt_sce_unpack_part(pk, w, plane, xb, x1, buf);
    }
}

/* bytes [xb, xb + n) of a row of a plane, to or from buf */
static void pic_row_io(const VpePic *p, int plane, uint32_t row, uint32_t xb,
                       uint32_t n, uint8_t *buf, bool write)
{
    uint32_t run = p->tiles == PIC_T16X2 ? 16 :
                   p->tiles == PIC_MB ? (p->nv12 ? 16 : 32) : 0;

    if (p->tiles == PIC_SCE) {
        pic_sce_io(p, plane, row, xb, n, buf, write);
        return;
    }
    while (n) {
        uint32_t c = run ? MIN(n, run - xb % run) : n;
        hwaddr a = p->base + pic_off(p, plane, row, xb);

        if (write) {
            mem_write(a, buf, c);
        } else {
            mem_read(a, buf, c);
        }
        xb += c;
        buf += c;
        n -= c;
    }
}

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

/*
 * Whether a picture's chroma pairs are Cr first in memory: a 4:2:0 one in
 * the chip's order (crcb), either swapped by its UV swap bit; a 4:2:2 one
 * (Cb Y0 Cr Y1) only by the swap bit.
 */
static bool vpe_pic_cr_first(const VpePic *p)
{
    return p->uvswap ^ (p->nv12 && p->crcb);
}

/*
 * The plane (1 Cb, 2 Cr) whose sample goes to the chroma byte of pixel x
 * of a picture's row, in the chip's order: what vpe_put_row()'s cv[] holds
 */
static int vpe_pic_cplane(const VpePic *p, uint32_t x)
{
    return 1 + ((x & 1) ^ (p->nv12 && p->crcb));
}

/* rows [y, y + b->h) and columns [x, x + b->w) of a picture into b */
static void vpe_pic_read(const VpePic *p, uint32_t x, uint32_t y, VpeBuf *b)
{
    uint32_t a = x & ~1u, n = ((x + b->w + 1) & ~1u) - a, i, j;
    g_autofree uint8_t *line = g_malloc(n * 2 + 2);
    bool crf = vpe_pic_cr_first(p);
    int cb = crf ? 2 : 1, cr = crf ? 1 : 2;

    for (j = 0; j < b->h; j++) {
        uint32_t row = y + j;

        if (p->nv12) {
            pic_row_io(p, 0, row, x, b->w, &VB(b, 0, 0, j), false);
            pic_row_io(p, 1, row / 2, a, n, line, false);
            for (i = 0; i < b->w; i++) {
                uint32_t q = ((x + i) & ~1u) - a;

                VB(b, cb, i, j) = line[q];
                VB(b, cr, i, j) = line[q + 1];
            }
        } else {
            pic_row_io(p, 0, row, a * 2, n * 2, line, false);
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
    bool crf = vpe_pic_cr_first(p);
    int cb = crf ? 2 : 1, cr = crf ? 1 : 2;

    for (j = 0; j < b->h; j++) {
        uint32_t row = y + j;

        if (p->nv12) {
            pic_row_io(p, 0, row, x, bw, (uint8_t *)&VB(b, 0, bx, j), true);
            if (row & 1) {
                continue;
            }
            pic_row_io(p, 1, row / 2, a, n, line, false);
            for (i = 0; i < bw; i++) {
                uint32_t q = (x + i) - a;

                if (!(q & 1)) {
                    line[q] = VB(b, cb, bx + i, j);
                    line[q + 1] = VB(b, cr, bx + i, j);
                }
            }
            pic_row_io(p, 1, row / 2, a, n, line, true);
        } else {
            pic_row_io(p, 0, row, a * 2, n * 2, line, false);
            for (i = 0; i < bw; i++) {
                uint32_t q = (x + i) - a;

                line[q * 2 + 1] = VB(b, 0, bx + i, j);
                if (!(q & 1)) {
                    line[q * 2] = VB(b, cb, bx + i, j);
                    line[q * 2 + 2] = VB(b, cr, bx + i, j);
                }
            }
            pic_row_io(p, 0, row, a * 2, n * 2, line, true);
        }
    }
}

/*
 * Writes the pixels [x0, x1) of row y of a picture (x0 even for 4:2:2's
 * pairs): Y from yv[], chroma from cv[] (the byte at x as the picture
 * holds it, vpe_pic_cplane(): Cb at even and Cr at odd x but for a crcb
 * 4:2:0 picture; 4:2:0 only on even rows); keep[] marks the pixels left
 * as they are, ckeep[] (NULL: keep[]) the chroma bytes.
 */
static void vpe_put_row(const VpePic *d, uint32_t y, uint32_t x0, uint32_t x1,
                        const uint8_t *yv, const uint8_t *cv,
                        const bool *keep, const bool *ckeep)
{
    uint32_t x, a = x0 & ~1u, b = (x1 + 1) & ~1u;
    g_autofree uint8_t *buf = NULL;

    if (b > d->stride) {
        b = d->stride & ~1u;
    }
    if (a >= b || y >= d->h) {
        return;
    }
    if (!ckeep) {
        ckeep = keep;
    }
    if (d->nv12) {
        buf = g_malloc(b - a);
        pic_row_io(d, 0, y, a, b - a, buf, false);
        for (x = x0; x < x1 && x < b; x++) {
            if (!keep[x - x0]) {
                buf[x - a] = yv[x - x0];
            }
        }
        pic_row_io(d, 0, y, a, b - a, buf, true);
        if (y & 1) {
            return;
        }
        pic_row_io(d, 1, y / 2, a, b - a, buf, false);
        for (x = x0; x < x1 && x < b; x++) {
            if (!ckeep[x - x0]) {
                buf[x - a] = cv[x - x0];
            }
        }
        pic_row_io(d, 1, y / 2, a, b - a, buf, true);
    } else {
        buf = g_malloc((b - a) * 2);
        pic_row_io(d, 0, y, a * 2, (b - a) * 2, buf, false);
        for (x = x0; x < x1 && x < b; x++) {
            if (!keep[x - x0]) {
                buf[(x - a) * 2 + 1] = yv[x - x0];
            }
            if (!ckeep[x - x0]) {
                buf[((x & ~1u) - a) * 2 + ((x & 1) ? 2 : 0)] = cv[x - x0];
            }
        }
        pic_row_io(d, 0, y, a * 2, (b - a) * 2, buf, true);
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
typedef struct VpeSharpen {
    VpeBuf *b;
    const uint8_t *y;           /* Y before */
    int th, gain, nl, e1, e2, fl, cor, bright, dark;
    uint8_t curve[18];
} VpeSharpen;

static void vpe_sharpen_rows(void *opaque, uint32_t j0, uint32_t j1)
{
    const VpeSharpen *k = opaque;
    VpeBuf *b = k->b;
    const uint8_t *y = k->y, *curve = k->curve;
    int th = k->th, gain = k->gain, nl = k->nl, e1 = k->e1, e2 = k->e2;
    int fl = k->fl, cor = k->cor, bright = k->bright, dark = k->dark;
    uint32_t i, j;

    for (j = j0; j < j1; j++) {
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

static void vpe_sharpen(NvtEngineState *s, VpeBuf *b)
{
    uint32_t ew = rd(s, 0x240), st = rd(s, 0x244), cl = rd(s, 0x248);
    g_autofree uint8_t *y = g_memdup2(b->c[0], (size_t)b->w * b->h);
    VpeSharpen k = {
        .b = b, .y = y,
        .th = (ew >> 8) & 0xFF, .gain = (ew >> 16) & 0xFF, .nl = ew >> 24,
        .e1 = st & 0xFF, .e2 = (st >> 8) & 0xFF, .fl = (st >> 16) & 0xFF,
        .cor = cl & 0xFF, .bright = (cl >> 16) & 0xFF, .dark = cl >> 24,
    };
    uint32_t i;

    for (i = 0; i < 17; i++) {
        k.curve[i] = rd(s, 0x24C + (i & ~3u)) >> (8 * (i & 3));
    }
    k.curve[17] = k.curve[16];
    nvt_rows(s->threads, b->h, vpe_sharpen_rows, &k);
}

/* ---- MRNR (0x130..0x168) ---- */

/*
 * One smoothing pass over a plane: each pixel moves toward the mean of
 * itself and those of its eight neighbours at distance dist (the 3x3
 * ring, or the 5x5 one's corners and edge centres) that differ from it
 * by at most its threshold, by str / 15.  thr[] holds a threshold per
 * level (the pixel >> 5) or one for all.
 */
typedef struct VpeSmooth {
    uint8_t *p;
    const uint8_t *src;         /* the plane before */
    uint32_t w, h;
    int dist, str, no;
    const uint8_t *thr;
    bool per_level;
    ptrdiff_t off[8];
} VpeSmooth;

static void vpe_smooth_rows(void *opaque, uint32_t j0, uint32_t j1)
{
    const VpeSmooth *m = opaque;
    uint8_t *p = m->p;
    const uint8_t *src = m->src, *thr = m->thr;
    const ptrdiff_t *off = m->off;
    uint32_t w = m->w, h = m->h, i, j;
    int dist = m->dist, str = m->str, no = m->no, dx, dy, k;
    bool per_level = m->per_level;

    for (j = j0; j < j1; j++) {
        bool rows = j >= (uint32_t)dist && j + dist < h;

        for (i = 0; i < w; i++) {
            const uint8_t *q = src + (size_t)j * w + i;
            int c = *q, sum = c, n = 1;
            int t = thr[per_level ? c >> 5 : 0], avg;

            if (rows && i >= (uint32_t)dist && i + dist < w) {
                for (k = 0; k < no; k++) {      /* inside: no clamping */
                    int v = q[off[k]];

                    if (abs(v - c) <= t) {
                        sum += v;
                        n++;
                    }
                }
            } else {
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
            }
            avg = (sum + n / 2) / n;
            p[(size_t)j * w + i] = clamp_u8(c + (avg - c) * str / 15);
        }
    }
}

static void vpe_smooth(unsigned threads, uint8_t *p, uint32_t w,
                       uint32_t h, int dist, const uint8_t *thr,
                       bool per_level, int str)
{
    g_autofree uint8_t *src = g_memdup2(p, (size_t)w * h);
    VpeSmooth m = { .p = p, .src = src, .w = w, .h = h, .dist = dist,
                    .str = str, .thr = thr, .per_level = per_level };
    int dx, dy;

    for (dy = -dist; dy <= dist; dy += dist) {
        for (dx = -dist; dx <= dist; dx += dist) {
            if (dx || dy) {
                m.off[m.no++] = (ptrdiff_t)dy * w + dx;
            }
        }
    }
    nvt_rows(threads, h, vpe_smooth_rows, &m);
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
        vpe_smooth(s->threads, b->c[0], b->w, b->h, 1, t[0], true, s1);
    }
    if (s2) {
        vpe_smooth(s->threads, b->c[0], b->w, b->h, 2, t[1], true, s2);
    }
    for (k = 1; sc && k < 3; k++) {
        tc = ((rd(s, k == 1 ? 0x130 : 0x138) >> 16) & 0x3FF) / 4;
        vpe_smooth(s->threads, b->c[k], b->w, b->h, 1, &tc, false, sc);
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
    hwaddr motr, motw;          /* motion buffer read / write address regs */
    uint32_t mot_off;           /* this column's place in them */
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
 * The noise model: the noise level of a channel at a pixel's band (its
 * value >> 5), Y y_channel[b].std (0x180 + 8 b [31:16]), Cb / Cr
 * cb_channel / cr_channel[b].std (0x1C0 / 0x1E0 + 4 b [31:16]); 0 when
 * unset (no model: differences are taken as they are).
 */
static int vpe_tmnr_std(NvtEngineState *s, int k, int v)
{
    int b = (v >> 5) & 7;

    return k == 0 ? rd(s, 0x180 + 8 * b) >> 16 :
           rd(s, (k == 1 ? 0x1C0 : 0x1E0) + 4 * b) >> 16;
}

/* a difference in units of the noise model (64: one noise level) */
static int vpe_tmnr_dn(int d, int std)
{
    return std ? d * 64 / std : d;
}

/* the largest: a difference of 255 with a noise level of 1 */
#define VPE_TMNR_DN_MAX     (255 * 64)

/*
 * The 3D LUT: thresholds lut_y_3d1_th[4] (0x20C, bytes) on the
 * normalised difference, weights lut_y_3d2_th[4] (0x218) for Y and
 * lut_c_3d_th[4] (0x230) for chroma, linear between the points, the
 * first weight 1 (256); 256 when the LUT is unset.
 */
static int vpe_tmnr_lut3(NvtEngineState *s, int k, int dn)
{
    uint32_t th = rd(s, 0x20C), wt = rd(s, k ? 0x230 : 0x218);
    int t[4], w[4], i;

    if (!th || !(wt & 0xFF)) {
        return 256;
    }
    for (i = 0; i < 4; i++) {
        t[i] = (th >> (8 * i)) & 0xFF;
        w[i] = ((wt >> (8 * i)) & 0xFF) * 256 / (wt & 0xFF);
    }
    if (dn <= t[0]) {
        return 256;
    }
    for (i = 1; i < 4; i++) {
        if (dn <= t[i]) {
            return t[i] > t[i - 1] ?
                   w[i - 1] + (w[i] - w[i - 1]) * (dn - t[i - 1]) /
                   (t[i] - t[i - 1]) : w[i];
        }
    }
    return w[3];
}

/* a 32-bit xorshift: the dither's random numbers */
static uint32_t vpe_rnd(uint32_t *x)
{
    uint32_t v = *x ? *x : 0x2545F491;

    v ^= v << 13;
    v ^= v >> 17;
    v ^= v << 5;
    *x = v;
    return v;
}

/* the 3x3 mean of a plane at (x, y), edges repeated */
static int vpe_mean3(const uint8_t *p, uint32_t w, uint32_t h, int x, int y)
{
    int sum = 0, dx, dy;

    if (x >= 1 && y >= 1 && x + 1 < (int)w && y + 1 < (int)h) {
        for (dy = -1; dy <= 1; dy++) {
            const uint8_t *q = p + (size_t)(y + dy) * w + x - 1;

            sum += q[0] + q[1] + q[2];
        }
        return (sum + 4) / 9;
    }
    for (dy = -1; dy <= 1; dy++) {
        for (dx = -1; dx <= 1; dx++) {
            sum += px_at(p, w, h, x + dx, y + dy);
        }
    }
    return (sum + 4) / 9;
}

/* the 3D blend of a channel's rows: the work of vpe_tmnr() */
typedef struct VpeTmnr3d {
    uint8_t *p;                 /* the channel, blended in place */
    const uint8_t *r;           /* the reference's */
    const uint8_t *ry, *y0;     /* Y of the reference and before: blur */
    const uint8_t *mprev;       /* the previous frame's motion bits */
    const int *wtab;            /* the 3D weight of a normalised difference */
    const uint8_t *dith;        /* each pixel's random fraction, or NULL */
    const int *stdk;
    uint32_t w, h;
    bool blur;
} VpeTmnr3d;

static void vpe_tmnr_3d_rows(void *opaque, uint32_t y0, uint32_t y1)
{
    const VpeTmnr3d *t = opaque;
    uint32_t x, y;

    for (y = y0; y < y1; y++) {
        for (x = 0; x < t->w; x++) {
            size_t i = (size_t)y * t->w + x;
            int c = t->p[i], r = t->r[i], d, w;
            bool moved = (t->mprev[(y / 8) * 32 + x / 64] >> (x / 8 % 8)) & 1;

            d = t->blur ? abs(vpe_mean3(t->ry, t->w, t->h, x, y) -
                              vpe_mean3(t->y0, t->w, t->h, x, y)) :
                abs(r - c);
            w = t->wtab[vpe_tmnr_dn(d, t->stdk[(c >> 5) & 7])];
            if (moved) {
                w /= 2;
            }
            if (t->dith) {
                int v = c * 256 + (r - c) * w + t->dith[i];

                t->p[i] = clamp_u8(v >> 8);
            } else {
                t->p[i] = clamp_u8(c + (r - c) * w / 256);
            }
        }
    }
}

/* the 2D filter of a channel's rows */
typedef struct VpeTmnr2d {
    uint8_t *p;
    const uint8_t *cur;         /* the channel before */
    const int *stdk;
    uint32_t w, h;
    int t2, s2;
    bool wzero;
} VpeTmnr2d;

static void vpe_tmnr_2d_rows(void *opaque, uint32_t y0, uint32_t y1)
{
    const VpeTmnr2d *t = opaque;
    const uint8_t *cur = t->cur;
    uint32_t x, y, w = t->w, h = t->h;
    int s2 = t->s2;
    bool wzero = t->wzero;

    for (y = y0; y < y1; y++) {
        bool rows = y >= 1 && y + 1 < h;

        for (x = 0; x < w; x++) {
            const uint8_t *q = cur + (size_t)y * w + x;
            int c = *q, dx, dy;
            int lim = t->t2 + t->stdk[(c >> 5) & 7] / 8;
            int sum = wzero ? 0 : c, m = wzero ? 0 : 1;

            if (rows && x >= 1 && x + 1 < w) {
                /* inside: the neighbours without clamping */
                for (dy = -1; dy <= 1; dy++) {
                    const uint8_t *r = q + (ptrdiff_t)dy * w;

                    for (dx = -1; dx <= 1; dx++) {
                        int v = r[dx];

                        if ((dx || dy) && abs(v - c) <= lim) {
                            sum += v;
                            m++;
                        }
                    }
                }
            } else {
                for (dy = -1; dy <= 1; dy++) {
                    for (dx = -1; dx <= 1; dx++) {
                        int v = px_at(cur, w, h, x + dx, y + dy);

                        if ((dx || dy) && abs(v - c) <= lim) {
                            sum += v;
                            m++;
                        }
                    }
                }
            }
            if (!m) {
                continue;
            }
            sum = (sum + m / 2) / m;
            t->p[(size_t)y * w + x] = clamp_u8(c + (sum - c) * s2 / (s2 + 16));
        }
    }
}

/*
 * Temporal noise reduction against a reference picture, per channel (Y
 * when 0x170 [0], Cb / Cr when [1]).
 *
 * 3D: each pixel moves toward the reference's by vpe_tmnr_w() of their
 * difference -- the motion thresholds 0x174 ([7:0] / [15:8] Y k1 / k2,
 * [23:16] / [31:24] chroma) and the 3D strengths 0x17C [7:0] Y / [15:8]
 * chroma -- times the 3D LUT's weight (vpe_tmnr_lut3()).  The difference
 * is taken in units of the noise model (vpe_tmnr_std(): d * 64 / std),
 * Y's on 3x3 means with blur_str_y (0x170 [7:6]).  The motion buffers
 * (VpeTmnrRegs motr / motw: per band of 8 rows 32 bytes, a bit per 8x8
 * block of the column, LSB first, set when the block's mean normalised Y
 * difference is above k1): a block that moved in the previous frame
 * (read) takes half the 3D weight; this frame's are written.  With
 * dithering (0x178 [4]; [7:5] / [10:8] / [13:11] the bits of Y / Cb /
 * Cr) the blend is rounded with random fractions in its lowest bits --
 * seeds 0x228 / 0x22C (Y odd / even rows) and 0x23C (chroma), a
 * xorshift each -- else truncated.
 *
 * 2D: then each pixel moves toward the mean of its 3x3 neighbours that
 * differ from it by at most the 2D LUT's first threshold (0x200 / 0x224
 * [7:0]) plus its noise level / 8, by the 2D strength ([23:16] / [31:24])
 * the same way; center_wzero_y_2d_en (0x170 [3]) leaves the centre out
 * of Y's mean.
 *
 * False-colour suppression (0x234 [0], [7:4] strength, [15:8]
 * threshold): where Y's edge (|dx| + |dy| of the centred differences) is
 * above the threshold, Cb and Cr move toward 128 by strength / 16.
 *
 * The reference is read (0x008 [2], unless 0x238 [0]: the source is its
 * own reference) from its picture at the column's reference x and 0x020
 * [28:16]; the result is written (0x008 [0]) to the reference-write
 * picture at the column's write x and 0x024 [12:0].  The reference
 * picture is the source's size and format on NA51103 (the flow's
 * reference is the previous source), 0x014's size in the format 0x008
 * [15:13] on VPE321; the written one 0x018's size.  Both are in the
 * engine's (turned, flipped) frame.  Not modelled: the noise model's
 * base / coefficients and chroma means, small-vibration suppression,
 * residue avoidance, the noise estimate and its info buffer (0x008 [1]),
 * the status control.
 */
static void vpe_tmnr(NvtEngineState *s, VpeBuf *b, const VpeTmnrRegs *t,
                     const VpePic *src)
{
    uint32_t g8 = rd(s, 0x008), ctl = rd(s, 0x170), th = rd(s, 0x174);
    uint32_t str = rd(s, 0x17C), mask = (1u << t->size_bits) - 1;
    uint32_t dith = rd(s, 0x178), fcs = rd(s, 0x234);
    bool v321 = !t->hi;
    VpePic rp = *src;
    VpeBuf ref = { 0 };
    bool use_ref = (g8 & 4) && !(rd(s, 0x238) & 1);
    uint32_t rx = rd(s, t->col + 4) & 0x1FFF, ry = (rd(s, 0x020) >> 16) & 0x1FFF;
    uint32_t bx = DIV_ROUND_UP(b->w, 8), by = DIV_ROUND_UP(b->h, 8);
    uint32_t seed[3] = { rd(s, 0x22C), rd(s, 0x228), rd(s, 0x23C) };
    hwaddr motr = rd(s, t->motr), motw = rd(s, t->motw);
    g_autofree uint8_t *mprev = NULL, *mnow = NULL;
    g_autofree uint8_t *y0 = g_memdup2(b->c[0], (size_t)b->w * b->h);
    int k;

    if (v321) {
        rp.nv12 = ((g8 >> 13) & 7) == 4;
        rp.tiles = PIC_RASTER;
    } else if (rp.tiles == PIC_SCE) {
        rp.tiles = PIC_RASTER;  /* SCE only with tmnr_refr_dec_en */
    }
    rp.uvswap = g8 & (1u << 25);
    if (use_ref) {
        rp.base = rd(s, t->refr) |
                  (t->hi ? (hwaddr)(rd(s, t->refr + 4) & 0xF) << 32 : 0);
        if (t->refr_own_size) {
            rp.stride = rd(s, 0x014) & mask;
            rp.h = (rd(s, 0x014) >> 16) & mask;
        }
        if (rp.nv12 && (g8 & (1u << 6))) {
            /*
             * tmnr_refr_dec_en (both VPEs; kflow_vpe's FUNC_TMNR_REF_SCE_EN):
             * the reference is read compressed, in the nvt-sce.h stand-in,
             * from a buffer HDAL sizes at 3/4 of the plain picture
             */
            rp.tiles = PIC_SCE;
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
    /* the motion buffers: 32 bytes (256 blocks) per band of 8 rows */
    mprev = g_malloc0((size_t)by * 32);
    mnow = g_malloc0((size_t)by * 32);
    if (use_ref && motr && bx <= 256) {
        mem_read(motr + t->mot_off, mprev, (size_t)by * 32);
    }
    for (k = 0; k < 3; k++) {
        int k1 = k ? (th >> 16) & 0xFF : th & 0xFF;
        int k2 = k ? th >> 24 : (th >> 8) & 0xFF;
        int s3 = k ? (str >> 8) & 0xFF : str & 0xFF;
        int s2 = k ? str >> 24 : (str >> 16) & 0xFF;
        int dbits = (dith >> (5 + 3 * k)) & 7;
        uint8_t t2 = rd(s, k ? 0x224 : 0x200) & 0xFF;
        uint8_t *p = b->c[k];
        bool blur = !k && ((ctl >> 6) & 3);
        uint32_t x, y;
        int stdk[8], b8;

        if (!(ctl & (k ? 2 : 1))) {
            continue;
        }
        for (b8 = 0; b8 < 8; b8++) {    /* the noise level of each band */
            stdk[b8] = vpe_tmnr_std(s, k, b8 << 5);
        }
        dbits = (dith & 0x10) ? MIN(dbits, 8) : 0;
        if (use_ref && s3) {
            /*
             * The 3D weight of each normalised difference, then the
             * random fractions in the order the dither draws them (row by
             * row, Y's odd and even rows and the chroma each from their
             * own xorshift), so that bands of rows can blend apart.
             */
            g_autofree int *wtab = g_new(int, VPE_TMNR_DN_MAX + 1);
            g_autofree uint8_t *df = NULL;
            VpeTmnr3d t3 = { .p = p, .r = ref.c[k], .ry = ref.c[0],
                             .y0 = y0, .mprev = mprev, .wtab = wtab,
                             .stdk = stdk, .w = b->w, .h = b->h,
                             .blur = blur };
            int d;

            /* those a difference of 0..255 at the bands' noise levels makes */
            memset(wtab, 0xFF, sizeof(int) * (VPE_TMNR_DN_MAX + 1));
            for (b8 = 0; b8 < 8; b8++) {
                for (d = 0; d < 256; d++) {
                    int dn = vpe_tmnr_dn(d, stdk[b8]);

                    if (wtab[dn] < 0) {
                        wtab[dn] = vpe_tmnr_w(dn, k1, k2, s3) *
                                   vpe_tmnr_lut3(s, k, dn) / 256;
                    }
                }
            }
            if (dbits) {
                df = g_malloc((size_t)b->w * b->h);
                for (y = 0; y < b->h; y++) {
                    uint32_t *rnd = &seed[k ? 2 : y & 1];

                    for (x = 0; x < b->w; x++) {
                        df[(size_t)y * b->w + x] =
                            (vpe_rnd(rnd) & ((1u << dbits) - 1)) <<
                            (8 - dbits);
                    }
                }
                t3.dith = df;
            }
            nvt_rows(s->threads, b->h, vpe_tmnr_3d_rows, &t3);
        }
        if (s2) {
            g_autofree uint8_t *cur = g_memdup2(p, (size_t)b->w * b->h);
            VpeTmnr2d t2d = { .p = p, .cur = cur, .stdk = stdk, .w = b->w,
                              .h = b->h, .t2 = t2, .s2 = s2,
                              .wzero = !k && (ctl & 8) };

            nvt_rows(s->threads, b->h, vpe_tmnr_2d_rows, &t2d);
        }
    }
    /* this frame's motion: blocks whose mean normalised Y difference > k1 */
    if (use_ref && motw && bx <= 256) {
        uint32_t i, j, x, y;
        int ystd[8];

        for (k = 0; k < 8; k++) {
            ystd[k] = vpe_tmnr_std(s, 0, k << 5);
        }
        for (j = 0; j < by; j++) {
            for (i = 0; i < bx; i++) {
                uint32_t sum = 0, n = 0;

                for (y = j * 8; y < MIN(j * 8 + 8, b->h); y++) {
                    for (x = i * 8; x < MIN(i * 8 + 8, b->w); x++) {
                        size_t q = (size_t)y * b->w + x;

                        sum += vpe_tmnr_dn(abs(ref.c[0][q] - y0[q]),
                                           ystd[(y0[q] >> 5) & 7]);
                        n++;
                    }
                }
                if (n && sum > (th & 0xFF) * n) {
                    mnow[j * 32 + i / 8] |= 1u << (i % 8);
                }
            }
        }
        mem_write(motw + t->mot_off, mnow, (size_t)by * 32);
    }
    /* false-colour suppression: chroma toward grey on luma edges */
    if ((fcs & 1) && (ctl & 2)) {
        int fs = (fcs >> 4) & 15, fth = (fcs >> 8) & 0xFF;
        g_autofree uint8_t *yl = g_memdup2(b->c[0], (size_t)b->w * b->h);
        uint32_t x, y;

        for (y = 0; y < b->h; y++) {
            for (x = 0; x < b->w; x++) {
                int e = abs(px_at(yl, b->w, b->h, x + 1, y) -
                            px_at(yl, b->w, b->h, x - 1, y)) +
                        abs(px_at(yl, b->w, b->h, x, y + 1) -
                            px_at(yl, b->w, b->h, x, y - 1));

                if (e > fth) {
                    for (k = 1; k < 3; k++) {
                        int c = VB(b, k, x, y);

                        VB(b, k, x, y) = clamp_u8(128 + (c - 128) * (16 - fs) /
                                                  16);
                    }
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
        /* tmnr_refw_enc_en (both VPEs): the reference written so */
        if (wp.nv12 && (g8 & (1u << 7))) {
            wp.tiles = PIC_SCE;
        } else if (wp.tiles == PIC_SCE) {
            wp.tiles = PIC_RASTER;
        }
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
 * VPE321's bitmap (mask_map_addr 0x338; 0xA04 [12:0] / [28:16] its width
 * and height in entries, 0xA00 [4:3] bitmap_step): an entry covers a
 * square of 2^(1 + step) pixels of the masks' coordinates; 2 bits an
 * entry, 16 to a little-endian 32-bit word, the lowest bits first, rows
 * of width / 4 bytes (kflow_vpe wants the width a multiple of 16) -- the
 * layout of the MD maps.  0: not hit, 1..3 hit (HIT_MAP: the palette
 * entry).  The layout is this model's reading: the drivers only pass the
 * address and the sizes.
 */
typedef struct VpeBitmap {
    uint8_t *e;                 /* one entry a byte, bw x bh */
    uint32_t bw, bh;
    int shift;
} VpeBitmap;

static void vpe_bitmap_load(NvtEngineState *s, VpeBitmap *m)
{
    uint32_t w = rd(s, 0xA04) & 0x1FFF, h = (rd(s, 0xA04) >> 16) & 0x1FFF;
    uint32_t stride = DIV_ROUND_UP(w, 16) * 4, x, y;
    hwaddr a = rd(s, 0x338);
    g_autofree uint8_t *row = NULL;

    memset(m, 0, sizeof(*m));
    if (!a || !w || !h || (uint64_t)w * h > VPE_BUF_MAX_PIXELS) {
        return;
    }
    m->bw = w;
    m->bh = h;
    m->shift = 1 + ((rd(s, 0xA00) >> 3) & 3);
    m->e = g_malloc((size_t)w * h);
    row = g_malloc(stride);
    for (y = 0; y < h; y++) {
        mem_read(a + (hwaddr)y * stride, row, stride);
        for (x = 0; x < w; x++) {
            m->e[(size_t)y * w + x] = (row[x / 4] >> (2 * (x % 4))) & 3;
        }
    }
}

static uint8_t vpe_bitmap_at(const VpeBitmap *m, int64_t x, int64_t y)
{
    int64_t ex = x >> m->shift, ey = y >> m->shift;

    if (!m->e || x < 0 || y < 0 || ex >= m->bw || ey >= m->bh) {
        return 0;
    }
    return m->e[(size_t)ey * m->bw + ex];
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
 * window's area says it).
 *
 * VPE321's bitmap masks (VpeBitmap): a window's [3:2] (mask_bitmap) 1
 * (HIT_PAL) hits only where the bitmap's entry is not 0, in the window's
 * colour; 2 (HIT_MAP) the same in the palette entry the bitmap gives.
 * 0x004 [6] (mask_bitmap_en) is the default bitmap: a pixel no window
 * took, whose entry is not 0, is de-identified by 0xA00 [2:1]
 * (mask_bitmap_did): 0 the entry's palette colour, else mosaic; opaque.
 */
static void vpe_masks(NvtEngineState *s, VpeBuf *b, uint32_t ox, uint32_t oy,
                      bool v321)
{
    uint32_t en = (rd(s, 0x004) >> 8) & 0xFF, mz = rd(s, 0xA00);
    uint32_t bw = MAX((mz >> 16) & 0xFF, 1), bh = MAX(mz >> 24, 1);
    bool bmp_en = v321 && (rd(s, 0x004) & 0x40);
    bool bmp_mos = bmp_en && ((mz >> 1) & 3);
    int32_t ln[8][4][3];
    uint32_t ctl[8], i, j;
    uint8_t *mos[3] = { NULL, NULL, NULL };
    VpeBitmap bm = { 0 };
    bool need_bm = bmp_en, need_mos = bmp_mos;
    int k, l, c;

    if (!en && !bmp_en) {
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
        if (!(en & (1u << k))) {
            continue;
        }
        need_mos |= ctl[k] & 3;
        need_bm |= v321 && ((ctl[k] >> 2) & 3);
    }
    if (need_bm) {
        vpe_bitmap_load(s, &bm);
    }
    if (need_mos) {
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
    for (j = 0; j < b->h; j++) {
        for (i = 0; i < b->w; i++) {
            int64_t x = ox + i, y = oy + j;
            uint8_t ent = need_bm ? vpe_bitmap_at(&bm, x, y) : 0;
            bool done = false;

            for (k = 0; k < 8; k++) {
                uint32_t area = (ctl[k] >> 8) & 3, al, pal, bmode;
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
                bmode = v321 ? (ctl[k] >> 2) & 3 : 0;
                if (!hit || (bmode && !ent)) {
                    continue;
                }
                al = (ctl[k] >> 16) & 0x1FF;
                al = 256 - MIN(al, 256);
                pal = rd(s, 0x260 + 4 * (bmode == 2 ? ent :
                                         (ctl[k] >> 4) & 7));
                for (c = 0; c < 3; c++) {
                    int o = VB(b, c, i, j);
                    int m = (ctl[k] & 3) ? mos[c][(size_t)j * b->w + i] :
                            (pal >> (8 * c)) & 0xFF;

                    VB(b, c, i, j) = (m * al + o * (256 - al) + 128) >> 8;
                }
                done = true;
                break;
            }
            if (!done && bmp_en && ent) {
                uint32_t pal = rd(s, 0x260 + 4 * ent);

                for (c = 0; c < 3; c++) {
                    VB(b, c, i, j) = bmp_mos ? mos[c][(size_t)j * b->w + i] :
                                     (pal >> (8 * c)) & 0xFF;
                }
            }
        }
    }
    for (c = 0; c < 3; c++) {
        g_free(mos[c]);
    }
    g_free(bm.e);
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
                            .col = 0x800 + 0x20 * col, .crop_flag = false,
                            .motr = 0x314, .motw = 0x318,
                            .mot_off = col * DIV_ROUND_UP(b->h, 8) * 32 };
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
                            .col = 0x800, .crop_flag = true,
                            .motr = 0x320, .motw = 0x328, .mot_off = 0 };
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
