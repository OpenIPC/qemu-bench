/*
 * SigmaStar Ifado camera path (hw/misc/sstar-ifado-isp.c).
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_SSTAR_IFADO_ISP_H
#define HW_MISC_SSTAR_IFADO_ISP_H

/*
 * An engine fired on a buffer the scaler is about to fill, or is filling,
 * runs behind it: the ticket of that frame, 0 when there is none.
 */
uint32_t sstar_ifado_scl_ticket(uint64_t miu_y);
bool sstar_ifado_scl_written(uint32_t ticket);

/*
 * Port 0 can write into a ring of a few hundred lines that the encoder drains
 * as they appear. The encoder's source is then the last whole picture, false
 * when miu_y is not the ring.
 */
bool sstar_ifado_scl_ring(uint64_t miu_y, uint32_t w, uint32_t h,
                          const uint8_t **y, const uint8_t **uv,
                          uint32_t *stride);

/* One plane to w x h bytes; a sample is unit bytes, 2 for interleaved CbCr */
void sstar_ifado_scale(const uint8_t *in, int stride, int pw, int ph,
                       uint8_t *out, int w, int h, int unit);

#endif
