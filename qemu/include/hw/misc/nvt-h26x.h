/*
 * Novatek H.26x encoder pictures (hw/misc/nvt-h26x.c: NA51089, NA51103,
 * NA51068), for the nvt-media H.26x engines.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_NVT_H26X_H
#define HW_MISC_NVT_H26X_H

typedef struct NvtH26x NvtH26x;

typedef struct {
    uint32_t len;               /* bytes written to the bitstream buffer */
    uint32_t qp_sum;            /* slice QP x macroblocks / CTBs */
    bool full;                  /* the buffer could not take the picture */
} NvtH26xResult;

/* whether pictures of the codec are coded (QEMU built with x264 / x265) */
bool nvt_h26x_codes(bool h264);

NvtH26x *nvt_h26x_new(void);
void nvt_h26x_free(NvtH26x *h);

/*
 * NA51103 / NA51068's engine: PIC_CFG (0x0B4) bit 4 says whether the
 * picture's reconstruction is written -- without it nothing refers to
 * the picture (temporal layers).  Otherwise every picture's is.
 */
void nvt_h26x_set_rec_flag(NvtH26x *h, bool on);

/*
 * Whether an encoder may be rebuilt at a reference from the pictures
 * since the IDR (default on); off, a picture whose reference no encoder
 * holds is coded intra (nvt-media's h26x-rebuild, for tests).
 */
void nvt_h26x_set_rebuild(NvtH26x *h, bool on);

/*
 * venc-fast (the machines' option, nvt-media's venc-fast): IDRs coded for
 * real, every other picture filler data (no slice: decoders show the
 * IDRs).
 * The engine is serial and x265 codes a 1080p P picture in about
 * 80..120 ms under TCG, so a firmware's several 1080p streams at 30 fps
 * are out of reach with every picture coded; this trades the P pictures'
 * content for throughput (long stock-App runs).
 */
void nvt_h26x_set_fast(NvtH26x *h, bool on);

/*
 * NA51103 / NA51068's engine: the OSD windows and privacy masks of the
 * picture registers from 0x400 (regs must reach 0xAD4) are blended into
 * the source before it is coded (default off).
 */
void nvt_h26x_set_osd(NvtH26x *h, bool on);

/*
 * A compressed (SCE) source is the nvt-sce.h stand-in what fills it on
 * this machine writes: the capture, the VPE, IME (default off: the plain
 * picture it stands for).
 */
void nvt_h26x_set_sce_standin(NvtH26x *h, bool on);

/*
 * Forget every stream: after a reset each starts again at an IDR.  A
 * picture still coding is dropped.
 */
void nvt_h26x_reset(NvtH26x *h);

typedef void NvtH26xDone(void *opaque, const NvtH26xResult *r);

/*
 * Encode the picture the engine's registers (regs[off / 4]) describe and
 * write it to the bitstream buffer, with its NAL length list; then call
 * done, at once or -- when an encoder codes it, in a worker thread --
 * later, from the main loop.  After a reset, a picture still coding is
 * dropped without its call.
 */
void nvt_h26x_encode(NvtH26x *h, const uint32_t *regs, NvtH26xDone *done,
                     void *opaque);

#endif
