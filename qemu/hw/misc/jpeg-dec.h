/*
 * A baseline JPEG decoder (ITU T.81, sequential Huffman, 8-bit), for the
 * device models whose hardware decodes JPEG: each component's plane at
 * its own sampling, padded to whole MCUs.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_JPEG_DEC_H
#define HW_MISC_JPEG_DEC_H

typedef struct JpegDecImage {
    int w, h;                   /* the frame's size */
    int ncomp;                  /* 1 (grey) or 3 (Y, Cb, Cr) */
    int hs[3], vs[3];           /* sampling factors */
    int hmax, vmax;
    int pw[3], ph[3];           /* each plane's size, whole MCUs */
    uint8_t *plane[3];          /* row-major, pw bytes a row */
} JpegDecImage;

/*
 * Decode the JPEG file @buf (SOI .. EOI) into @img; false with @err set
 * (a static string) when it is not one this decoder takes (progressive,
 * arithmetic, 12-bit, more than three components) or is broken.
 */
bool jpeg_dec_decode(const uint8_t *buf, size_t len, JpegDecImage *img,
                     const char **err);
void jpeg_dec_free(JpegDecImage *img);

/* One Huffman table as a DHT segment carries it */
typedef struct JpegDecTable {
    uint8_t bits[17];           /* bits[n]: codes of length n (1..16) */
    uint8_t val[256];           /* the symbols, in code order */
} JpegDecTable;

/*
 * Decode one interleaved scan, for hardware whose driver has parsed the
 * headers and programmed the tables itself: @ecs .. @ecs + @len is the
 * entropy-coded data, @img comes with w, h, ncomp, hs[] and vs[] set,
 * @q[c] is component c's quantiser in natural (raster) order, @dc[c] and
 * @ac[c] its Huffman tables, @restart the restart interval in MCUs (0:
 * none). On success the planes are allocated as jpeg_dec_decode() does.
 * On failure @err says why; *@short_stream is set when the data ran out
 * before the last MCU.
 */
bool jpeg_dec_scan(const uint8_t *ecs, size_t len, JpegDecImage *img,
                   const uint16_t *q[3], const JpegDecTable *dc[3],
                   const JpegDecTable *ac[3], int restart, bool *short_stream,
                   const char **err);

#endif
