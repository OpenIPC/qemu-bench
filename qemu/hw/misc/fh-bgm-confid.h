/*
 * The Fullhan background model's confidence map, as the ARC firmware
 * computes it for FH885xV200's bgm.ko (vbus "v_score" command 0x00A04302):
 * media_process.ko carries the same code for the ARM, unreachable in the
 * shipped build (softcore_confidence_map_gen() and the four functions it
 * calls), and this follows it.
 *
 * In, from the BGM block (hw/misc/fh-v200-bgm.c), for a w x h picture
 * (the VI picture over 8, 320 x 180 for 2560 x 1440):
 *   - the foreground plane, 2 bits a pixel, 4 to a byte from bit 0, lines
 *     w / 4 bytes apart: bit 0 "fgA", bit 1 "fgB";
 *   - the run tables of fgA: a u32 per line, its low half the line's run
 *     count, and the runs packed one after another, a u32 each, start x in
 *     the low half and end x (inclusive) in the high;
 *   - the picture itself, a byte a pixel.
 * Out: the confidence map, a byte per 16 x 16 macroblock of the picture
 * the encoder sees (8 w x 8 h), 0 static background to 7 moving; and a
 * rect table (+4 count, +8 / +12 the picture's size, +16 up to 50 rects
 * {x, y, w - 1, h - 1} as u32).
 *
 * The steps (bgm_get_bounding_rectangle(), bgm_calc_confidence(),
 * bgm_resize_confidpic(), bgm_gau_blur()):
 *   1. runs that overlap on neighbouring lines join; each component is a
 *      rect;
 *   2. a "mid" plane, 2 bits a pixel: 0 outside every rect, inside one 2,
 *      or 3 where the pixel is foreground -- by fgA when fgA covers at most
 *      1% of the rect (and the picture there is flat), otherwise by fgB
 *      over the rect grown by 2;
 *   3. every 2 x 2 of the mid plane is a macroblock, the largest of its
 *      codes mapped 0 -> 0, 1 -> 2, 2 -> 4, 3 -> 7;
 *   4. a [1 2 1] x [1 2 1] / 16 blur over the macroblocks, the outer rows
 *      kept, the first column kept and the last copied from its neighbour.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_FH_BGM_CONFID_H
#define HW_MISC_FH_BGM_CONFID_H

#define FH_BGM_RECTS        50
#define FH_BGM_RECT_BYTES   (16 + 16 * FH_BGM_RECTS)

typedef struct FhBgmRect {
    int x0, y0, x1, y1;
} FhBgmRect;

static inline int fh_bgm_find(int *up, int i)
{
    while (up[i] != i) {
        up[i] = up[up[i]];
        i = up[i];
    }
    return i;
}

static int fh_bgm_rect_order(const void *a, const void *b)
{
    const FhBgmRect *x = a, *y = b;

    /* the line a component closes on, then its first run's place */
    return x->y1 != y->y1 ? x->y1 - y->y1 : x->x0 - y->x0;
}

/*
 * The runs' components as rects, in the order they close (the last line
 * they reach, then left to right), as the vendor's list hands them on.
 * -1 when a line claims more runs than it can hold, as the vendor's does,
 * or a run is not inside the picture and in order (the guest's tables).
 * Runs within a line come left to right, so neighbouring lines are joined
 * in one pass over both.
 */
static inline int fh_bgm_rects(const uint32_t *cnt, const uint32_t *pos,
                               uint32_t npos, int w, int h,
                               FhBgmRect **out)
{
    g_autofree int *up = NULL, *line = NULL;
    g_autofree FhBgmRect *box = NULL;
    uint32_t total = 0;
    int y, i, n = 0, prev0 = 0, prev1 = 0;

    for (y = 0; y < h; y++) {
        uint32_t c = cnt[y] & 0xFFFF;

        if (c > (uint32_t)(w + 1) / 2) {
            return -1;
        }
        total += c;
    }
    if (total > npos) {
        return -1;
    }
    for (i = 0; i < (int)total; i++) {
        const int s = pos[i] & 0xFFFF, e = pos[i] >> 16;

        if (s > e || e >= w) {
            return -1;
        }
    }
    up = g_new(int, total + 1);
    line = g_new(int, total + 1);
    for (y = 0, i = 0; y < h; y++) {
        const int c = cnt[y] & 0xFFFF, first = i;
        int j = prev0, k;

        for (k = 0; k < c; k++, i++) {
            const int s = pos[i] & 0xFFFF, e = pos[i] >> 16;

            up[i] = i;
            line[i] = y;
            /* the line above's runs that end left of this one are done */
            while (j < prev1 && (int)(pos[j] >> 16) < s) {
                j++;
            }
            for (int m = j; m < prev1 && (int)(pos[m] & 0xFFFF) <= e; m++) {
                const int a = fh_bgm_find(up, i), b = fh_bgm_find(up, m);

                up[MAX(a, b)] = MIN(a, b);
            }
        }
        prev0 = first;
        prev1 = i;
    }
    box = g_new(FhBgmRect, total + 1);
    for (i = 0; i < (int)total; i++) {
        const int s = pos[i] & 0xFFFF, e = pos[i] >> 16;
        const int root = fh_bgm_find(up, i);

        if (root == i) {
            box[i] = (FhBgmRect){ s, line[i], e, line[i] };
        } else {
            FhBgmRect *r = &box[root];

            r->x0 = MIN(r->x0, s);
            r->x1 = MAX(r->x1, e);
            r->y1 = MAX(r->y1, line[i]);
        }
    }
    *out = g_new(FhBgmRect, total + 1);
    for (i = 0; i < (int)total; i++) {
        if (fh_bgm_find(up, i) == i) {
            (*out)[n++] = box[i];
        }
    }
    qsort(*out, n, sizeof(**out), fh_bgm_rect_order);
    return n;
}

static inline int fh_bgm_fg(const uint8_t *fg, int w, int x, int y, int bit)
{
    return (fg[y * (w / 4) + x / 4] >> (2 * (x & 3) + bit)) & 1;
}

/* step 2: the mid plane (lines (w + 3) / 4 bytes apart) and the rect table */
static inline void fh_bgm_mid(const uint8_t *fg, const uint8_t *pic,
                              int w, int h, const FhBgmRect *rect, int n,
                              uint8_t *mid, uint8_t *tab)
{
    const int mp = ((w + 3) & ~3) / 4;
    int i, x, y, kept = 0;

    memset(mid, 0, (size_t)mp * h);
    stl_le_p(tab + 8, w);
    stl_le_p(tab + 12, h);
    for (i = 0; i < n; i++) {
        FhBgmRect r = rect[i];
        const int64_t area = (int64_t)(r.x1 - r.x0 + 1) * (r.y1 - r.y0 + 1);
        int64_t fga = 0, sum = 0, var = 0, mean;
        int bit = 0;

        if (kept < FH_BGM_RECTS) {
            uint8_t *e = tab + 16 + 16 * kept++;

            stl_le_p(e, r.x0);
            stl_le_p(e + 4, r.y0);
            stl_le_p(e + 8, r.x1 - r.x0);
            stl_le_p(e + 12, r.y1 - r.y0);
        }
        for (y = r.y0; y <= r.y1; y++) {
            for (x = r.x0; x <= r.x1; x++) {
                fga += fh_bgm_fg(fg, w, x, y, 0);
                sum += pic[y * w + x];
            }
        }
        if (100 * fga > area) {
            bit = 1;
        } else {
            /* the vendor's 16x fixed point: its threshold, 400 squared, */
            /* is out of an 8-bit picture's reach -- fgA it stays */
            mean = 16 * sum / area;
            for (y = r.y0; y <= r.y1; y++) {
                for (x = r.x0; x <= r.x1; x++) {
                    int64_t d = 16 * pic[y * w + x] - mean;

                    var += (d * d) >> 4;
                }
            }
            if ((var / area) >> 4 > 400 * 400) {
                bit = 1;
            }
        }
        if (bit) {
            r.x0 = MAX(r.x0 - 2, 0);
            r.y0 = MAX(r.y0 - 2, 0);
            r.x1 = MIN(r.x1 + 2, w - 1);
            r.y1 = MIN(r.y1 + 2, h - 1);
        }
        for (y = r.y0; y <= r.y1; y++) {
            for (x = r.x0; x <= r.x1; x++) {
                uint8_t *m = &mid[y * mp + x / 4];
                const int sh = 2 * (x & 3);

                *m = (*m & ~(3 << sh)) |
                     ((2 | fh_bgm_fg(fg, w, x, y, bit)) << sh);
            }
        }
    }
    stl_le_p(tab + 4, kept);
}

/* steps 3 and 4: the macroblock map, (w / 2) x (h / 2), lines w / 2 apart */
static inline void fh_bgm_map(const uint8_t *mid, int w, int h, uint8_t *map)
{
    static const uint8_t code[4] = { 0, 2, 4, 7 };
    const int mp = ((w + 3) & ~3) / 4, n = w / 2, rows = h / 2;
    g_autofree uint8_t *m = g_malloc((size_t)n * rows);
    int x, y;

    for (y = 0; y < rows; y++) {
        for (x = 0; x < n; x++) {
            uint8_t v = 0;
            int dy, dx;

            for (dy = 0; dy < 2; dy++) {
                for (dx = 0; dx < 2; dx++) {
                    const int px = 2 * x + dx, py = 2 * y + dy;

                    v = MAX(v, code[(mid[py * mp + px / 4] >>
                                     (2 * (px & 3))) & 3]);
                }
            }
            m[y * n + x] = v;
        }
    }
    memcpy(map, m, (size_t)n * rows);
    for (y = 1; y + 1 < rows; y++) {
        uint8_t *o = map + (size_t)y * n;

        for (x = 1; x + 1 < n; x++) {
            int s = 0, dy, dx;

            for (dy = -1; dy <= 1; dy++) {
                for (dx = -1; dx <= 1; dx++) {
                    s += m[(y + dy) * n + x + dx] * (2 - !!dy) * (2 - !!dx);
                }
            }
            o[x] = s >> 4;
        }
        if (n > 2) {
            o[n - 1] = o[n - 2];
        }
    }
}

#endif
