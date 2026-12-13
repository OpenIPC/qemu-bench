/*
 * FH885xV200 VPU tile formats (VPU_VOMODE_TILE192 / 224 / 256): the
 * compressed picture the VPU writes and the VEU and JPEG engines read.
 *
 * What the vendor drivers fix is the geometry (vpu.ko's
 * vpu_calc_output_ystride/ysize): one plane of N-byte units, each covering
 * 64 x 4 luma pixels and their 4:2:0 chroma, ALIGN64(W) / 64 units a row of
 * four lines, the stride (ALIGN64(W) / 64) * N, no separate chroma plane.
 * The compression itself is the silicon's and not documented; the twin's
 * VPU, VEU and JPEG models share this fixed-rate packing instead, which
 * fills each unit exactly: the 256 luma samples at (N - 64) * 8 / 256 bits
 * (4, 5 or 6), then the 64 Cb and 64 Cr at 4 bits, LSB first (code k
 * for 16k, so 128 survives).
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_FH_V200_TILE_H
#define HW_MISC_FH_V200_TILE_H

#include <stdint.h>
#include <string.h>

/* bytes a unit, from the VO mode (2, 3, 4); 0 if not a tile mode */
static inline unsigned fh_tile_unit(unsigned vomode)
{
    return vomode >= 2 && vomode <= 4 ? 192 + 32 * (vomode - 2) : 0;
}

static inline unsigned fh_tile_stride(unsigned unit, unsigned w)
{
    return (w + 63) / 64 * unit;
}

/* LSB-first bit packing through a 64-bit accumulator */
typedef struct FhTileBits {
    uint8_t *p;
    const uint8_t *q;
    uint64_t acc;
    unsigned n;
} FhTileBits;

static inline void fh_tile_put(FhTileBits *b, unsigned v, unsigned n)
{
    b->acc |= (uint64_t)v << b->n;
    b->n += n;
    while (b->n >= 8) {
        *b->p++ = b->acc;
        b->acc >>= 8;
        b->n -= 8;
    }
}

static inline unsigned fh_tile_get(FhTileBits *b, unsigned n)
{
    unsigned v;

    while (b->n < n) {
        b->acc |= (uint64_t)*b->q++ << b->n;
        b->n += 8;
    }
    v = b->acc & ((1u << n) - 1);
    b->acc >>= n;
    b->n -= n;
    return v;
}

/* an n-bit sample back to 8 bits, its top bits repeated below */
static inline uint8_t fh_tile_expand(unsigned v, unsigned n)
{
    unsigned x = v << (8 - n);

    return x | (x >> n);
}

/*
 * Cb and Cr in 4 bits, centred: code k stands for 16k, rounded to it, so
 * no colour (128) is code 8 and comes back 128.  Expanding them as luma
 * does turned 128 into 136, and every tiled picture came out magenta.
 */
static inline unsigned fh_tile_chroma_code(uint8_t v)
{
    unsigned k = (v + 8u) >> 4;

    return k > 15 ? 15 : k;
}

/*
 * One unit from planar 8-bit samples: y is 64 x 4 (stride ys), cb and cr
 * 32 x 2 (stride cs).  Every section is a whole number of bytes.
 */
static inline void fh_tile_pack(uint8_t *unit, unsigned size,
                                const uint8_t *y, unsigned ys,
                                const uint8_t *cb, const uint8_t *cr,
                                unsigned cs)
{
    const unsigned yb = (size - 64) * 8 / 256;
    FhTileBits b = { .p = unit };
    unsigned r, c;

    for (r = 0; r < 4; r++) {
        for (c = 0; c < 64; c++) {
            fh_tile_put(&b, y[r * ys + c] >> (8 - yb), yb);
        }
    }
    for (r = 0; r < 2; r++) {
        for (c = 0; c < 32; c++) {
            fh_tile_put(&b, fh_tile_chroma_code(cb[r * cs + c]), 4);
        }
    }
    for (r = 0; r < 2; r++) {
        for (c = 0; c < 32; c++) {
            fh_tile_put(&b, fh_tile_chroma_code(cr[r * cs + c]), 4);
        }
    }
}

static inline void fh_tile_unpack(const uint8_t *unit, unsigned size,
                                  uint8_t *y, unsigned ys,
                                  uint8_t *cb, uint8_t *cr, unsigned cs)
{
    const unsigned yb = (size - 64) * 8 / 256;
    FhTileBits b = { .q = unit };
    unsigned r, c;

    for (r = 0; r < 4; r++) {
        for (c = 0; c < 64; c++) {
            y[r * ys + c] = fh_tile_expand(fh_tile_get(&b, yb), yb);
        }
    }
    for (r = 0; r < 2; r++) {
        for (c = 0; c < 32; c++) {
            cb[r * cs + c] = fh_tile_get(&b, 4) << 4;
        }
    }
    for (r = 0; r < 2; r++) {
        for (c = 0; c < 32; c++) {
            cr[r * cs + c] = fh_tile_get(&b, 4) << 4;
        }
    }
}

#endif
