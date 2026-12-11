/*
 * The picture a Fullhan V200-generation VPU channel delivers from the
 * scene (hw/misc/hisi-scene.c), shared by the VPU at 0xEC000000
 * (fh-v200-vpu.c) and the VPU inside FH8626V200's ISP window
 * (fh-v200-isp.c): both scale the VI window the same way, a channel's
 * 0x38-byte block giving its output size (+0x08 / +0x10), phases (+0x14 /
 * +0x20, 12.20) and steps (+0x2C / +0x34, 12.20).
 *
 * The scene through the window and the scale, the frame number as 16
 * squares along the top, planar 4:2:0 at the output size.  Rendering is
 * most of what a frame costs (tens of ms at 2560x1440), so a channel keeps
 * its last picture and redoes it only when the scene, the frame's look or
 * the geometry changes; otherwise only the frame number is.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_FH_V200_PIC_H
#define HW_MISC_FH_V200_PIC_H

#include "qemu/log.h"
#include "qemu/rcu.h"
#include "hw/misc/hisi-scene.h"
#include "system/address-spaces.h"
#include "system/memory.h"
#include "system/dma.h"

#define FH_PIC_SCENE_MAX    2048

/* the geometry a picture is rendered for */
enum {
    FH_PIC_VISIZE,          /* VI window: (W - 1) | (H - 1) << 16, 12 bits */
    FH_PIC_PHX,
    FH_PIC_PHY,
    FH_PIC_STX,
    FH_PIC_STY,
    FH_PIC_GEOM
};

typedef struct FhV200Pic {
    uint8_t *y, *cb, *cr;
    int w, h;
    uint32_t geom[FH_PIC_GEOM];
    uint32_t gen;
    double level, tint[3], wb[3];
} FhV200Pic;

static inline void fh_v200_pic_render(HisiSceneState *scene, uint32_t frames,
                                      const uint32_t *geom, int w, int h,
                                      uint8_t *y, uint8_t *cb, uint8_t *cr,
                                      int rows)
{
    const int viw = extract32(geom[FH_PIC_VISIZE], 0, 12) + 1;
    const int vih = extract32(geom[FH_PIC_VISIZE], 16, 12) + 1;
    const int32_t phx = geom[FH_PIC_PHX], phy = geom[FH_PIC_PHY];
    const uint32_t stx = geom[FH_PIC_STX], sty = geom[FH_PIC_STY];
    const int gw = MIN(viw, FH_PIC_SCENE_MAX);
    const int gh = MIN(vih, FH_PIC_SCENE_MAX);
    const float *grid = scene && rows > h / 12 ?
                        hisi_scene_grid(scene, gw, gh) : NULL;
    const int sq = MAX(w / 16, 1);
    g_autofree float *row = g_new(float, (size_t)w * 3);
    g_autofree uint8_t *vu = g_malloc(w + 2);
    int ox, oy;

    for (oy = 0; oy < rows; oy++) {
        int64_t sy = ((int64_t)phy + (int64_t)oy * sty) >> 20;
        uint8_t *yl = y + (size_t)oy * w;

        sy = MIN(MAX(sy, 0), vih - 1);
        if (oy < h / 12) {
            for (ox = 0; ox < w; ox++) {
                yl[ox] = (frames >> (15 - MIN(ox / sq, 15))) & 1 ? 235 : 16;
            }
            memset(vu, 128, w);
        } else if (grid) {
            const float *g = grid + (size_t)(sy * gh / vih) * gw * 3;

            for (ox = 0; ox < w; ox++) {
                int64_t sx = ((int64_t)phx + (int64_t)ox * stx) >> 20;

                sx = MIN(MAX(sx, 0), viw - 1);
                memcpy(&row[ox * 3], &g[sx * gw / viw * 3], 3 * sizeof(float));
            }
            hisi_scene_display_row(scene, row, w, yl, vu);
        } else {
            memset(yl, 128, w);
            memset(vu, 128, w);
        }
        if (!(oy & 1)) {
            for (ox = 0; ox + 1 < w + 1 && ox / 2 < w / 2; ox += 2) {
                cr[(oy / 2) * (w / 2) + ox / 2] = vu[ox];
                cb[(oy / 2) * (w / 2) + ox / 2] = vu[ox + 1];
            }
        }
    }
}

/* p's picture for this frame, w x h, rendered again only where it must be */
static inline FhV200Pic *fh_v200_pic_update(FhV200Pic *p,
                                            HisiSceneState *scene,
                                            uint32_t frames,
                                            const uint32_t *geom,
                                            int w, int h)
{
    double level = 0, tint[3] = { 0 }, wb[3] = { 0 };
    uint32_t gen = 0;
    bool fresh;

    if (scene) {
        level = hisi_scene_get_frame(scene, tint, wb);
        gen = hisi_scene_generation(scene);
    }
    if (!p->y || p->w != w || p->h != h) {
        g_free(p->y);
        g_free(p->cb);
        g_free(p->cr);
        p->y = g_malloc((size_t)w * h);
        p->cb = g_malloc((size_t)w * h / 4);
        p->cr = g_malloc((size_t)w * h / 4);
        p->w = w;
        p->h = h;
        fresh = true;
    } else {
        fresh = memcmp(p->geom, geom, sizeof(p->geom)) || p->gen != gen ||
                p->level != level || memcmp(p->tint, tint, sizeof(tint)) ||
                memcmp(p->wb, wb, sizeof(wb));
    }
    memcpy(p->geom, geom, sizeof(p->geom));
    p->gen = gen;
    p->level = level;
    memcpy(p->tint, tint, sizeof(tint));
    memcpy(p->wb, wb, sizeof(wb));
    fh_v200_pic_render(scene, frames, geom, w, h, p->y, p->cb, p->cr,
                       fresh ? h : h / 12);
    return p;
}

/* whether [a, a + len) of as is RAM, all of it in one region */
static inline bool fh_v200_is_ram(AddressSpace *as, hwaddr a, hwaddr len)
{
    MemoryRegion *mr;
    hwaddr xlat, l = len;

    RCU_READ_LOCK_GUARD();
    mr = address_space_translate(as, a, &xlat, &l, true,
                                 MEMTXATTRS_UNSPECIFIED);
    return memory_region_is_ram(mr) && !memory_region_is_rom(mr) && l >= len;
}

/*
 * A planar picture to DDR (as seen by the media master as) as NV12, Y and
 * CbCr lines ys / cs apart.  A plane that does not lie in RAM is the
 * guest's error: nothing is written (a stray address would otherwise send
 * the pixels to a device's registers).  Whether it was written.
 */
static inline bool fh_v200_write_nv12(AddressSpace *as, hwaddr ya,
                                      uint32_t ys, hwaddr ca,
                                      uint32_t cs, int w, int h,
                                      const uint8_t *y, const uint8_t *cb,
                                      const uint8_t *cr)
{
    g_autofree uint8_t *line = NULL;
    int r, x;

    if (!fh_v200_is_ram(as, ya, (hwaddr)(h - 1) * ys + w) ||
        !fh_v200_is_ram(as, ca, (hwaddr)(h / 2 - 1) * cs + w / 2 * 2)) {
        qemu_log_mask(LOG_GUEST_ERROR, "fh-v200: NV12 %dx%d at 0x%" HWADDR_PRIx
                      " / 0x%" HWADDR_PRIx " is not all in RAM, not written\n",
                      w, h, ya, ca);
        return false;
    }
    line = g_malloc(w);

    for (r = 0; r < h; r++) {
        dma_memory_write(as, ya + (hwaddr)r * ys,
                         y + (size_t)r * w, w, MEMTXATTRS_UNSPECIFIED);
    }
    for (r = 0; r < h / 2; r++) {
        for (x = 0; x < w / 2; x++) {
            line[2 * x] = cb[r * (w / 2) + x];
            line[2 * x + 1] = cr[r * (w / 2) + x];
        }
        dma_memory_write(as, ca + (hwaddr)r * cs, line,
                         w / 2 * 2, MEMTXATTRS_UNSPECIFIED);
    }
    return true;
}

static inline uint8_t fh_v200_clip8(int v)
{
    return v < 0 ? 0 : v > 255 ? 255 : v;
}

/*
 * A planar picture to DDR as 32-bit pixels, lines ys apart: the VPU's
 * RGB888 output (isp.ko's VOMODE 5: w x 4 bytes a line, no chroma plane),
 * converted from BT.601 limited-range YCbCr.  Bytes R, G, B, 0xFF in a
 * pixel: the order is not in the driver (the NN library that reads the
 * plane does not name it) and is a stand-in.  Whether it was written.
 */
static inline bool fh_v200_write_rgb32(AddressSpace *as, hwaddr a,
                                       uint32_t ys, int w, int h,
                                       const uint8_t *y, const uint8_t *cb,
                                       const uint8_t *cr)
{
    g_autofree uint8_t *line = NULL;
    int r, x;

    if (!fh_v200_is_ram(as, a, (hwaddr)(h - 1) * ys + (hwaddr)w * 4)) {
        qemu_log_mask(LOG_GUEST_ERROR, "fh-v200: RGB32 %dx%d at 0x%"
                      HWADDR_PRIx " is not all in RAM, not written\n",
                      w, h, a);
        return false;
    }
    line = g_malloc((size_t)w * 4);
    for (r = 0; r < h; r++) {
        for (x = 0; x < w; x++) {
            int yy = 298 * (y[(size_t)r * w + x] - 16);
            int u = cb[(r / 2) * (w / 2) + x / 2] - 128;
            int v = cr[(r / 2) * (w / 2) + x / 2] - 128;

            line[4 * x] = fh_v200_clip8((yy + 409 * v + 128) >> 8);
            line[4 * x + 1] = fh_v200_clip8((yy - 100 * u - 208 * v + 128)
                                            >> 8);
            line[4 * x + 2] = fh_v200_clip8((yy + 516 * u + 128) >> 8);
            line[4 * x + 3] = 0xFF;
        }
        dma_memory_write(as, a + (hwaddr)r * ys, line, (size_t)w * 4,
                         MEMTXATTRS_UNSPECIFIED);
    }
    return true;
}

#endif
