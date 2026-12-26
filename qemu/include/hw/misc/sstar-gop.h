/*
 * SigmaStar Ifado and infinity6 overlays: the GOPs and cover windows of MI_RGN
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

/*
 * infinity6e and infinity6b0: the regions on an output of the scaler or on
 * the DIVP's, in the host's memory or in a buffer at MIU addresses.  Nothing
 * is drawn on a machine without these planes.
 */
enum {
    SSTAR_GOP_PORT0, SSTAR_GOP_PORT1, SSTAR_GOP_PORT2, SSTAR_GOP_DIVP,
    SSTAR_GOP_PORTS
};
bool sstar_gop_port_on(int port);
void sstar_gop_port(int port, const SstarNv12 *pic);
void sstar_gop_port_mem(int port, uint64_t y, uint64_t uv, uint32_t w,
                        uint32_t h, uint32_t stride);

/* The regions on a picture the encoder codes, once per trigger */
void sstar_gop_venc(const SstarNv12 *pic);

/*
 * Ifliegen: the regions on a picture for the encoder, from the picture's list
 * of register values at a MIU address, and on one for the JPEG encoder.
 */
void sstar_gop_ge(uint64_t list, uint32_t bytes, const SstarNv12 *pic);
void sstar_gop_jpe(const SstarNv12 *pic);

/* A command list in the CMDQ's format that an engine runs by itself */
void sstar_gop_run_list(uint64_t start, uint64_t end);

#endif
