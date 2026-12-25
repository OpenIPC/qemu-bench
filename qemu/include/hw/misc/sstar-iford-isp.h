/*
 * SigmaStar Iford image pipe (hw/misc/sstar-iford-isp.c).
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_SSTAR_IFORD_ISP_H
#define HW_MISC_SSTAR_IFORD_ISP_H

#include "qom/object.h"

#define TYPE_SSTAR_IFORD_ISP "sstar-iford-isp"

/* One frame through the pipe, for an owner with no "frame" input wired. */
void sstar_iford_isp_frame(Object *isp);

/* The sensor's half of a frame: Bayer data, not yet through the pipe. */
void sstar_iford_isp_expose(Object *isp);

/* The pipe's half, on @bayer, as large as sstar_iford_isp_bayer()'s. */
void sstar_iford_isp_process(Object *isp, uint16_t *bayer);

/*
 * The ISP's last picture, 8-bit NV12 at half the sensor's window.  @y has
 * *w x *h bytes, @uv *w x *h / 2.  The pointers hold until the next frame.
 */
void sstar_iford_isp_picture(Object *isp, const uint8_t **y,
                             const uint8_t **uv, int *w, int *h);

/* The same for sensor @view of a pipe with "views" sensors on one scene. */
void sstar_iford_isp_view(Object *isp, int view, const uint8_t **y,
                          const uint8_t **uv, int *w, int *h);

/* Sensor @view's lens: each @gw x @gh cell's panorama (X, Y) in [0, 1] */
void sstar_iford_isp_set_lens(Object *isp, int view, int gw, int gh,
                              double aspect, const float *xy);

/* The frame's Bayer samples: 12 bits, BGGR, w x h of the whole window */
void sstar_iford_isp_bayer(Object *isp, const uint16_t **bayer, int *w,
                           int *h);

#endif
