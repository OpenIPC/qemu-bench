/*
 * A 16-bit mono WAV file that is whole after every write: what the Fullhan
 * ARC models (fh-xbus, fh-vbus) keep of the sound a guest plays.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_FH_WAV_H
#define HW_MISC_FH_WAV_H

#include "qemu/bswap.h"

/* the header, for "bytes" of samples at "rate" */
static inline void fh_wav_header(FILE *f, uint32_t rate, uint32_t bytes)
{
    uint8_t h[44];

    memcpy(h, "RIFF", 4);
    stl_le_p(h + 4, 36 + bytes);
    memcpy(h + 8, "WAVEfmt ", 8);
    stl_le_p(h + 16, 16);
    stw_le_p(h + 20, 1);
    stw_le_p(h + 22, 1);
    stl_le_p(h + 24, rate);
    stl_le_p(h + 28, rate * 2);
    stw_le_p(h + 32, 2);
    stw_le_p(h + 34, 16);
    memcpy(h + 36, "data", 4);
    stl_le_p(h + 40, bytes);
    if (fseek(f, 0, SEEK_SET) == 0) {
        fwrite(h, 1, sizeof(h), f);
    }
}

/* "n" bytes more after "*bytes"; the first write settles the rate */
static inline void fh_wav_write(FILE *f, uint32_t *rate, uint32_t *bytes,
                                uint32_t now_rate, const uint8_t *pcm,
                                uint32_t n)
{
    if (!f || !n) {
        return;
    }
    if (!*rate) {
        *rate = now_rate;
    }
    if (fseeko(f, 44 + (off_t)*bytes, SEEK_SET) == 0 &&
        fwrite(pcm, 1, n, f) == n) {
        *bytes += n;
        fh_wav_header(f, *rate, *bytes);
        fflush(f);
    }
}

#endif /* HW_MISC_FH_WAV_H */
