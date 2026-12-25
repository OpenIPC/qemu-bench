/*
 * SigmaStar Ifado overlays: the GOPs and cover windows of MI_RGN
 * (hw/misc/sstar-gop.c).
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_SSTAR_GOP_H
#define HW_MISC_SSTAR_GOP_H

typedef struct SstarNv12 {
    uint8_t *y, *uv;
    uint32_t y_stride, uv_stride;
    uint32_t w, h;
} SstarNv12;

/* The regions on an output port of the scaler: covers, then the GOP */
void sstar_gop_scl(int port, const SstarNv12 *pic);
bool sstar_gop_scl_on(int port);

/* The regions on a picture the encoder codes, once per trigger */
void sstar_gop_venc(const SstarNv12 *pic);

/* A command list in the CMDQ's format that an engine runs by itself */
void sstar_gop_run_list(uint64_t start, uint64_t end);

#endif
