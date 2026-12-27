/*
 * Molchip media blocks: guest memory and pixel helpers
 *
 * "Compressed" surfaces are the vendor's own lossless format, which only
 * these blocks read and write: here they hold the picture uncompressed, at
 * the same address and pitch.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_MC_MEDIA_H
#define HW_MISC_MC_MEDIA_H

#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "system/address-spaces.h"
#include "system/memory.h"

static inline bool mc_mem_read(hwaddr addr, void *buf, size_t len)
{
    return address_space_read(&address_space_memory, addr,
                              MEMTXATTRS_UNSPECIFIED, buf, len) == MEMTX_OK;
}

static inline bool mc_mem_write(hwaddr addr, const void *buf, size_t len)
{
    return address_space_write(&address_space_memory, addr,
                               MEMTXATTRS_UNSPECIFIED, buf, len) == MEMTX_OK;
}

static inline uint8_t mc_clamp8(int v)
{
    return v < 0 ? 0 : v > 255 ? 255 : v;
}

/* Alpha registers count to 0x80; pixels here to 0xFF. */
static inline uint8_t mc_alpha128(uint32_t v)
{
    v &= 0xFF;
    return v >= 128 ? 255 : v * 255 / 128;
}

/* Pixels are 0xAARRGGBB or 0xAAYYUUVV; BT.709 limited range. */
static inline uint32_t mc_yuv_rgb(uint32_t p)
{
    int c = 298 * ((int)(p >> 16 & 0xFF) - 16) + 128;
    int u = (int)(p >> 8 & 0xFF) - 128, v = (int)(p & 0xFF) - 128;

    return (p & 0xFF000000) | mc_clamp8((c + 459 * v) >> 8) << 16 |
           mc_clamp8((c - 55 * u - 136 * v) >> 8) << 8 |
           mc_clamp8((c + 541 * u) >> 8);
}

static inline uint32_t mc_rgb_yuv(uint32_t p)
{
    int r = p >> 16 & 0xFF, g = p >> 8 & 0xFF, b = p & 0xFF;

    return (p & 0xFF000000) | (16 + ((47 * r + 157 * g + 16 * b) >> 8)) << 16 |
           (128 + ((-26 * r - 86 * g + 112 * b) >> 8)) << 8 |
           (128 + ((112 * r - 102 * g - 10 * b) >> 8));
}

/* s over d with alpha a, 0..255 */
static inline uint32_t mc_mix(uint32_t s, uint32_t d, unsigned a)
{
    uint32_t da = d >> 24, out = (a + da * (255 - a) / 255) << 24;

    for (int i = 0; i < 24; i += 8) {
        out |= (((s >> i & 0xFF) * a + (d >> i & 0xFF) * (255 - a) + 127) /
                255) << i;
    }
    return out;
}

/*
 * An RGB surface's control bits, the same in the VOU and the VPPU's inputs:
 * [1:0] 0 ARGB1555, 1 ARGB4444, 2 32 bits; bit 3 alpha on top of 32 bits;
 * bit 4 red above blue.
 */
static inline unsigned mc_rgb_bpp(uint32_t ctl)
{
    return (ctl & 3) == 2 ? 4 : 2;
}

/* a0 / a1: the alpha of a 1555 pixel by its bit */
static inline uint32_t mc_rgb_get(const uint8_t *p, uint32_t ctl, uint8_t a0,
                                  uint8_t a1)
{
    uint32_t v, a, r, g, b;

    if ((ctl & 3) == 2) {
        v = ldl_le_p(p);
        if (!(ctl & 8)) {
            v = ror32(v, 8);            /* alpha below */
        }
        if (ctl & 0x10) {
            return v;
        }
        return (v & 0xFF00FF00) | (v & 0xFF) << 16 | (v >> 16 & 0xFF);
    }
    v = lduw_le_p(p);
    if ((ctl & 3) == 1) {
        a = (v >> 12) * 17;
        r = (v >> 8 & 0xF) * 17;
        g = (v >> 4 & 0xF) * 17;
        b = (v & 0xF) * 17;
    } else {
        a = v & 0x8000 ? a1 : a0;
        r = (v >> 10 & 0x1F) * 255 / 31;
        g = (v >> 5 & 0x1F) * 255 / 31;
        b = (v & 0x1F) * 255 / 31;
    }
    return ctl & 0x10 ? a << 24 | r << 16 | g << 8 | b
                      : a << 24 | b << 16 | g << 8 | r;
}

static inline void mc_rgb_put(uint8_t *p, uint32_t ctl, uint32_t v,
                              uint8_t threshold)
{
    uint32_t a = v >> 24, r, g = v >> 8 & 0xFF, b;

    if (!(ctl & 0x10)) {
        v = (v & 0xFF00FF00) | (v & 0xFF) << 16 | (v >> 16 & 0xFF);
    }
    r = v >> 16 & 0xFF;
    b = v & 0xFF;
    if ((ctl & 3) == 2) {
        stl_le_p(p, ctl & 8 ? v : rol32(v, 8));
    } else if ((ctl & 3) == 1) {
        stw_le_p(p, (a >> 4) << 12 | (r >> 4) << 8 | (g >> 4) << 4 | b >> 4);
    } else {
        stw_le_p(p, (a >= threshold ? 0x8000 : 0) | (r >> 3) << 10 |
                    (g >> 3) << 5 | b >> 3);
    }
}

#endif
