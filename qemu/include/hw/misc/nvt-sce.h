/*
 * Novatek's compressed picture format ("SCE", HDAL's YUV420 SCE): a
 * stand-in that fits its buffers.
 *
 * HDAL sizes an SCE picture of width w at 3/4 of the plain one: its lines
 * are ((w + 31) & ~31) * 3 / 4 bytes, rounded up to 16 for the line offset
 * (FORMAT_SIZE_YUV420_SCE: 240 for 320, 720 for 960, 272 for 352), the
 * CbCr lines after the luma ones at that line offset.  The capture
 * (vcap316, DMA_W (w / 32) * 24 and DMA_CW ((w + 31) & ~31) * 3 / 4 for
 * such an output) writes them so, the VPE and the H.26x encoders read
 * them, the VPE writes SCE copies.  Novatek's coding is not known: the
 * models store each line resampled (nearest) to ((w + 31) & ~31) * 3 / 4
 * bytes -- luma pixels, or CbCr pairs for a chroma line -- and stretch it
 * back when they read it, as nvt-h26xdec does for its reduced copies.
 * Lossy in x only, and it never writes past the buffer HDAL gave.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_NVT_SCE_H
#define HW_MISC_NVT_SCE_H

/* the bytes the stand-in keeps of a w-pixel line */
static inline uint32_t nvt_sce_line(uint32_t w)
{
    return ((w + 31) & ~31u) * 3 / 4;
}

/* the line offset HDAL gives a w-pixel SCE picture: that, up to 16 */
static inline uint32_t nvt_sce_pitch(uint32_t w)
{
    return (nvt_sce_line(w) + 15) & ~15u;
}

/*
 * The mapping, in units (a luma pixel, or a CbCr pair for a chroma line):
 * plain unit x reads back stand-in unit x * N / W, stand-in unit i holds
 * plain unit ceil(i * W / N) -- the first one that reads it back, so a
 * line unpacked, changed in part and packed again keeps the rest as it
 * was -- for W plain and N stand-in units.  Stepped, not divided per
 * unit: the VPE and the encoders go through every line of every job.
 */
static inline void nvt_sce_units(uint32_t w, bool chroma, uint32_t *uw,
                                 uint32_t *un, uint32_t *b)
{
    *b = chroma ? 2 : 1;
    *uw = w / *b;
    *un = nvt_sce_line(w) / *b;
}

/*
 * The stand-in bytes [*i0, *i1) whose plain pixel lies in [x0, x1)
 * (chroma: whole pairs, x0 and x1 even or x1 == w)
 */
static inline void nvt_sce_span(uint32_t w, bool chroma, uint32_t x0,
                                uint32_t x1, uint32_t *i0, uint32_t *i1)
{
    uint32_t uw, un, b, u0, u1;

    nvt_sce_units(w, chroma, &uw, &un, &b);
    u0 = x0 / b;
    u1 = MIN((x1 + b - 1) / b, uw);
    *i0 = u0 ? MIN((uint32_t)((uint64_t)(u0 - 1) * un / uw) + 1, un) : 0;
    *i1 = u1 >= uw ? un :
          u1 ? MIN((uint32_t)((uint64_t)(u1 - 1) * un / uw) + 1, un) : 0;
    *i0 *= b;
    *i1 = MAX(*i1 * b, *i0);
}

/*
 * Stand-in bytes [i0, i1) of a line (out[0] is byte i0) from the plain
 * pixels [x0, ...) of it (plain[0] is pixel x0); i0, i1 from
 * nvt_sce_span(x0, ...)
 */
static inline void nvt_sce_pack_part(const uint8_t *plain, uint32_t w,
                                     bool chroma, uint32_t x0, uint32_t i0,
                                     uint32_t i1, uint8_t *out)
{
    uint32_t uw, un, b, i, s, rem;
    uint64_t num;

    nvt_sce_units(w, chroma, &uw, &un, &b);
    if (!un || i1 <= i0) {
        return;
    }
    num = (uint64_t)(i0 / b) * uw + un - 1;
    s = num / un;
    rem = num % un;
    for (i = i0 / b; i < i1 / b; i++) {
        uint32_t u = MIN(s, uw - 1) - x0 / b;

        out[(i - i0 / b) * b] = plain[u * b];
        if (b == 2) {
            out[(i - i0 / b) * 2 + 1] = plain[u * 2 + 1];
        }
        s += uw / un;
        rem += uw % un;
        if (rem >= un) {
            rem -= un;
            s++;
        }
    }
}

/*
 * Plain pixels [x0, x1) of a line (plain[0] is pixel x0) from its whole
 * stand-in line (chroma: x0, x1 even, CbCr pairs)
 */
static inline void nvt_sce_unpack_part(const uint8_t *sce, uint32_t w,
                                       bool chroma, uint32_t x0, uint32_t x1,
                                       uint8_t *plain)
{
    uint32_t uw, un, b, u, idx, rem;
    uint64_t q;

    nvt_sce_units(w, chroma, &uw, &un, &b);
    if (!uw) {
        return;
    }
    q = (uint64_t)(x0 / b) * un;
    idx = q / uw;
    rem = q % uw;
    for (u = x0 / b; u < x1 / b && u < uw; u++) {
        plain[(u - x0 / b) * b] = sce[idx * b];
        if (b == 2) {
            plain[(u - x0 / b) * 2 + 1] = sce[idx * 2 + 1];
        }
        rem += un;
        while (rem >= uw) {
            rem -= uw;
            idx++;
        }
    }
}

/* a plain line of w bytes into its stand-in of nvt_sce_line(w) bytes */
static inline void nvt_sce_pack(const uint8_t *plain, uint32_t w,
                                uint8_t *out, bool chroma)
{
    uint32_t n = nvt_sce_line(w);

    if (chroma) {
        /* an odd stand-in line keeps its last byte as it was */
        nvt_sce_pack_part(plain, w, true, 0, 0, n & ~1u, out);
    } else {
        nvt_sce_pack_part(plain, w, false, 0, 0, n, out);
    }
}

/* the w-byte plain line a stand-in line stands for */
static inline void nvt_sce_unpack(const uint8_t *sce, uint32_t w,
                                  uint8_t *plain, bool chroma)
{
    nvt_sce_unpack_part(sce, w, chroma, 0, chroma ? w & ~1u : w, plain);
}

#endif
