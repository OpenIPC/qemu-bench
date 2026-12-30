/*
 * The reference picture as an engine's motion compensation reads it, where
 * that is not the picture the decoder holds: a copy of the reference in
 * which, before each macroblock / CTB row, every row is the row a callback
 * says the engine fetches in its place.  The coders' motion search keeps
 * reading the reference itself; only the prediction that is coded against
 * (and that the reconstruction is built from) comes from the view.
 *
 * ingenic-avpu uses it for an Allegro core whose L2 prefetch window is
 * larger than the core's L2 (see avpu_l2_row() there).
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_REF_ROW_VIEW_H
#define HW_MISC_REF_ROW_VIEW_H

/*
 * For the row of blocks whose top luma row is y0 and whose height is lcu,
 * the reference luma row the engine reads when it asks for row r (r itself
 * when that row reads true).  Chroma row c follows luma row 2c.
 */
typedef int (*RefRowFn)(void *opaque, int y0, int lcu, int r);

typedef struct RefRowView {
    int w, h;                   /* luma; chroma is w / 2 x h / 2, planar */
    uint8_t *y, *cb, *cr;       /* what the motion compensation reads */
    int *held;                  /* each luma row: the row it holds now */
} RefRowView;

static inline void ref_row_view_init(RefRowView *v, int w, int h,
                                     const uint8_t *ty, const uint8_t *tcb,
                                     const uint8_t *tcr)
{
    int r;

    v->w = w;
    v->h = h;
    v->y = g_memdup2(ty, (size_t)w * h);
    v->cb = g_memdup2(tcb, (size_t)w * h / 4);
    v->cr = g_memdup2(tcr, (size_t)w * h / 4);
    v->held = g_new(int, h);
    for (r = 0; r < h; r++) {
        v->held[r] = r;
    }
}

/* the view for the row of blocks at y0, from the true planes */
static inline void ref_row_view_at(RefRowView *v, const uint8_t *ty,
                                   const uint8_t *tcb, const uint8_t *tcr,
                                   RefRowFn fn, void *opaque, int y0, int lcu)
{
    const int cw = v->w / 2;
    int r;

    for (r = 0; r < v->h; r++) {
        int s = fn(opaque, y0, lcu, r);

        s = s < 0 ? 0 : s >= v->h ? v->h - 1 : s;
        if (s == v->held[r]) {
            continue;
        }
        v->held[r] = s;
        memcpy(v->y + (size_t)r * v->w, ty + (size_t)s * v->w, v->w);
        if (!(r & 1) && r / 2 < v->h / 2) {
            memcpy(v->cb + (size_t)(r / 2) * cw, tcb + (size_t)(s / 2) * cw,
                   cw);
            memcpy(v->cr + (size_t)(r / 2) * cw, tcr + (size_t)(s / 2) * cw,
                   cw);
        }
    }
}

static inline void ref_row_view_free(RefRowView *v)
{
    g_free(v->y);
    g_free(v->cb);
    g_free(v->cr);
    g_free(v->held);
    v->y = v->cb = v->cr = NULL;
    v->held = NULL;
}

#endif
