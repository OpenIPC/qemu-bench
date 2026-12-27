/*
 * SigmaStar DIP, the scaler with a memory input (hw/misc/sstar-i6e-divp.c).
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_SSTAR_I6E_DIVP_H
#define HW_MISC_SSTAR_I6E_DIVP_H

/* A crop of a w x h stream, before a stage that scales it to out_w x out_h */
typedef struct SstarSclCrop {
    int w, h;
    int x, y, cw, ch;
} SstarSclCrop;

/*
 * Ifado's scaler port 2 is this block fed by the ISP's stream instead of
 * memory: latch the job at a frame's start, draw it at its end from an NV12
 * picture of any size that stands for the stream @c describes.
 */
void sstar_divp_latch(void);
void sstar_divp_stream(const uint8_t *y, const uint8_t *uv, int pw, int ph,
                       const SstarSclCrop *c);

/* Y, Cb, Cr to R, G, B in place: BT.601, limited range */
void sstar_yuv_to_rgb(uint8_t *p);

#endif
