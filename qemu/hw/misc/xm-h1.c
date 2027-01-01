/*
 * Hantro H1 video encoder, as XM530 carries it (0x20070000, SPI 45).
 *
 * The vendor driver is xm530_h264.ko, Hantro's own hx280enc: at load it reads
 * swreg0 and wants a product ID of 0x6280/0x7280/0x8270/0x8290, and Hantro's
 * EWL in the SDK reads the synthesis configuration (swreg63) before any
 * encoder initialises.
 *
 * Realtek's RTS3903 has one too (0x18060000), under Hantro's own library:
 * "id" and "mb-ns" are for it, and xm_h1_h264_from_regs().
 *
 * Encoding follows the register contract of the open-source H1 driver in
 * mainline Linux (drivers/media/platform/verisilicon: hantro_h1_regs.h,
 * hantro_h1_jpeg_enc.c, hantro_jpeg.c), not any vendor code:
 *
 *   ADDR_IN_PLANE_0/1/2   input planes;  IN_IMG_CTRL  row length, format
 *                         (0 YUV420 planar, 1 YUV420 semi-planar)
 *   ADDR_OUTPUT_STREAM    where the entropy-coded scan goes (the driver
 *                         writes the JFIF header in front of it itself)
 *   STR_BUF_LIMIT         bytes available; on completion, bits written
 *   JPEG_LUMA/CHROMA_QUAT the quantisers, packed big-endian four to a word
 *                         in the driver's hw_reorder order
 *   ENC_CTRL              MB width/height, mode, EN: writing EN starts it
 *   INTERRUPT             FRAME_RDY | IRQ on completion, the line raised
 *                         unless DIS
 *
 * JPEG: baseline, 4:2:0, the Annex K Huffman tables hantro_jpeg puts in the
 * header, ending with EOI.  The frame completes before the start write
 * returns.  As for H.264 below, the header bytes past an 8-byte aligned
 * ADDR_OUTPUT_STREAM come in STR_HDR_REM_MSB/LSB (RLC_CTRL[28:23] bits of
 * them) and go out first: Hantro's JPEG library (Xiongmai's XM533/XM535
 * snapshots) ends its header there, mainline Linux leaves them 0.
 *
 * H.264 (mode 3): Hantro's library writes the SPS and PPS itself, up to an
 * 8-byte aligned ADDR_OUTPUT_STREAM, and hands the H1 the bits that did not
 * fit: STR_HDR_REM_MSB/LSB, RLC_CTRL[28:23] of them.  The model emits those
 * first, then a slice from hantro-h264.c fitted to the SPS/PPS it reads
 * back out of the stream buffer.  ENC_CTRL's intra bit makes it an IDR;
 * ENC_CTRL0[31:26] is the QP.
 *
 * dump-dir (-global xm-h1.dump-dir=DIR) keeps every job on the host, to see
 * what a guest's encoder actually produced: a JPEG job as a complete
 * frame-NNNNN.jpg (the model writes the JFIF header the driver would, from
 * the programmed quantisers), an H.264 job as frame-NNNNN.h264, the bytes
 * the H1 wrote; and each job's registers as frame-NNNNN.regs.
 *
 * Copyright (c) 2026 OpenIPC.
 * Written by Dmitry Ilyin
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/irq.h"
#include "hw/sysbus.h"
#include "qemu/log.h"
#include "qom/object.h"
#include "system/dma.h"
#include "hw/qdev-properties.h"
#include "qemu/timer.h"
#include "hantro-h264.h"
#include "jpeg-enc.h"

#define TYPE_XM_H1 "xm-h1"
OBJECT_DECLARE_SIMPLE_TYPE(XmH1State, XM_H1)

#define H1_REGS_SIZE    0x1000
#define H1_SWREG0_ID    0x000
/*
 * 8290 is the H1 in the driver's list; low half is the build. Later H1s
 * (RTS3903) say 0x4831 there: the id property.
 */
#define H1_ID           0x82901000u
/* swreg63, the synthesis configuration Hantro's EWL reads before any
 * encoder will initialise (EWLReadAsicConfig): max width (bits 10:0,
 * pixels), and the codecs the silicon has -- VS 24, JPEG 25, VP8 26,
 * H.264 27, RGB 28 -- with an AXI bus (type 1, bits 23:20) 64 bits wide
 * (bits 13:12 = 1). */
#define H1_SWREG63_CFG  0x0FC
#define H1_CFG          ((1u << 28) | (1u << 27) | (1u << 26) | (1u << 25) | \
                         (1u << 24) | (1u << 20) | (1u << 12))
#define H1_CFG_MAXW     0xFFF   /* XM530's reads 1920; max-width sets it */

/* hantro_h1_regs.h */
#define H1_REG_INTERRUPT            0x004
/* 0x08 and 0x20 as Hantro's own encoder names them (encasiccontroller.h):
 * ASIC_STATUS_ERROR and ASIC_STATUS_BUFF_FULL */
#define   H1_INT_BUF_FULL           (1u << 5)
#define   H1_INT_ERROR              (1u << 3)
#define   H1_INT_FRAME_RDY          (1u << 2)
#define   H1_INT_DIS                (1u << 1)
#define   H1_INT_BIT                (1u << 0)
#define H1_REG_ADDR_OUTPUT_STREAM   0x014
#define H1_REG_ADDR_REF_LUMA        0x01c   /* the picture coded against */
#define H1_REG_ADDR_RECON_LUMA      0x024   /* where this one is rebuilt */
#define H1_REG_ADDR_IN_PLANE_0      0x02c
#define H1_REG_ADDR_IN_PLANE_1      0x030
#define H1_REG_ADDR_IN_PLANE_2      0x034
#define H1_REG_ENC_CTRL             0x038
#define   H1_ENC_EN                 (1u << 0)
#define   H1_ENC_MODE(v)            (((v) >> 1) & 3)
#define   H1_ENC_MODE_JPEG          2
#define   H1_ENC_WIDTH_MB(v)        (((v) >> 19) & 0x1ff)
#define   H1_ENC_HEIGHT_MB(v)       (((v) >> 10) & 0x1ff)
#define H1_REG_IN_IMG_CTRL          0x03c
#define   H1_IN_ROW_LEN(v)          (((v) >> 12) & 0x3fff)
#define   H1_IN_FMT(v)              (((v) >> 2) & 0xf)
#define H1_REG_ENC_CTRL0            0x040
#define   H1_CTRL0_INIT_QP(v)       (((v) >> 26) & 0x3f)
#define   H1_CTRL0_CHROMA_QP(v)     sextract32(v, 13, 5)
#define   H1_ENC_PIC_INTRA          (1u << 3)
#define   H1_ENC_MODE_H264          3
#define H1_REG_ENC_CTRL1            0x044
#define   H1_CTRL1_PPS_ID(v)        ((v) >> 24)
#define H1_REG_ENC_CTRL2            0x048
#define   H1_CTRL2_TRANS8X8         (1u << 21)
#define   H1_CTRL2_CABAC            (1u << 18)
#define H1_REG_STR_HDR_REM_MSB      0x058
#define H1_REG_STR_HDR_REM_LSB      0x05c
#define H1_REG_STR_BUF_LIMIT        0x060
#define H1_REG_QP_VAL               0x06c
#define   H1_QP_LUM(v)              ((v) >> 26)
#define H1_REG_RLC_CTRL             0x094
#define   H1_RLC_STR_OFFS(v)        (((v) >> 23) & 0x3f)
#define H1_REG_JPEG_LUMA_QUAT       0x100
#define H1_REG_JPEG_CHROMA_QUAT     0x140

typedef struct XmH1Chan {
    H264Enc h264;
    bool regs_only;         /* no SPS/PPS before the stream */
    uint32_t recon;         /* the last picture's ADDR_RECON_LUMA */
    int mbw, mbh;
    uint32_t used;          /* job number of the last use, 0: free */
} XmH1Chan;

struct XmH1State {
    SysBusDevice parent_obj;
    uint32_t max_width;
    uint32_t id;                        /* swreg0 */
    uint32_t mb_ns;                     /* encode time of a macroblock */
    QEMUTimer *timer;
    MemoryRegion iomem;
    qemu_irq irq;
    uint32_t regs[H1_REGS_SIZE / 4];
    char *dump_dir;
    uint32_t jobs;
    /*
     * One H.264 stream state per channel the library runs.  The hardware
     * has none: each job names its reference and reconstruction buffers,
     * and a channel's next job references the picture this one rebuilds.
     * The model's numbering and the SPS/PPS it codes against are per
     * stream, so a job is matched to its channel by that chain -- with the
     * main and a sub channel interleaved, one shared state coded the main
     * channel's slices against the sub channel's headers.  Channels may
     * share the buffer they reconstruct into (openxiongmai's libxmv200:
     * one spare for all of a size, which then changes places with the
     * channel's reference), so a job moves its channel on only when it
     * succeeds, and a channel whose last picture is written over is gone.
     */
    XmH1Chan chan[4];
};

/* ---- JPEG (jpeg-enc.c) ---------------------------------------------- */

/* hantro_jpeg.c: hw[i] = Q[hw_reorder[i]], Q in natural (row-major) order */
static const uint8_t hw_reorder[64] = {
     0,  8, 16, 24,  1,  9, 17, 25, 32, 40, 48, 56, 33, 41, 49, 57,
     2, 10, 18, 26,  3, 11, 19, 27, 34, 42, 50, 58, 35, 43, 51, 59,
     4, 12, 20, 28,  5, 13, 21, 29, 36, 44, 52, 60, 37, 45, 53, 61,
     6, 14, 22, 30,  7, 15, 23, 31, 38, 46, 54, 62, 39, 47, 55, 63,
};

static void xm_h1_dump(XmH1State *s, const char *ext, const uint8_t *data,
                       size_t len)
{
    g_autofree char *path = g_strdup_printf("%s/frame-%05u.%s", s->dump_dir,
                                            s->jobs, ext);
    g_autoptr(GError) err = NULL;

    if (!g_file_set_contents(path, (const char *)data, len, &err)) {
        qemu_log_mask(LOG_GUEST_ERROR, "xm-h1: cannot dump %s: %s\n", path,
                      err->message);
    }
}

static void xm_h1_dump_regs(XmH1State *s)
{
    g_autoptr(GString) out = g_string_new(NULL);
    int i;

    for (i = 0; i < 0x200 / 4; i++) {
        g_string_append_printf(out, "%03x %08x\n", i * 4, s->regs[i]);
    }
    xm_h1_dump(s, "regs", (const uint8_t *)out->str, out->len);
}

/* swreg63 advertises 1920 pixels; the stride must cover the picture so
 * every read stays inside the input copy, and stay a row's worth */
#define H1_MAX_HEIGHT_MB  (4096 / 16)

static bool xm_h1_geometry_ok(XmH1State *s, const char *what, int mbw,
                              int mbh, int stride)
{
    /* as wide as swreg63 says the synthesis is (max-width) */
    if (!mbw || !mbh || mbw > (int)(s->max_width / 16) ||
        mbh > H1_MAX_HEIGHT_MB ||
        stride < mbw * 16 || stride > 4096) {
        qemu_log_mask(LOG_GUEST_ERROR, "xm-h1: %s %dx%d MB, stride %d\n",
                      what, mbw, mbh, stride);
        return false;
    }
    return true;
}

/* Host memory for the output: the programmed limit, but never more than a
 * frame of this size can take (6 bytes a pixel covers JPEG at quality 1). */
static uint32_t xm_h1_out_cap(XmH1State *s, int mbw, int mbh)
{
    return MIN(s->regs[H1_REG_STR_BUF_LIMIT / 4],
               (uint32_t)mbw * mbh * 256 * 6 + 4096);
}

static uint32_t xm_h1_jpeg(XmH1State *s)
{
    const uint32_t ctrl = s->regs[H1_REG_ENC_CTRL / 4];
    const uint32_t img = s->regs[H1_REG_IN_IMG_CTRL / 4];
    const int mbw = H1_ENC_WIDTH_MB(ctrl), mbh = H1_ENC_HEIGHT_MB(ctrl);
    const int w = mbw * 16, h = mbh * 16;
    const int stride = H1_IN_ROW_LEN(img) ? H1_IN_ROW_LEN(img) : w;
    const int fmt = H1_IN_FMT(img);
    const int rem_bits = H1_RLC_STR_OFFS(s->regs[H1_REG_RLC_CTRL / 4]);
    const uint64_t rem = ((uint64_t)s->regs[H1_REG_STR_HDR_REM_MSB / 4] << 32) |
                         s->regs[H1_REG_STR_HDR_REM_LSB / 4];
    const int nrem = rem_bits / 8;
    uint8_t ql[64], qc[64];
    uint8_t *y, *cb, *cr, *out;
    bool overflow;
    int i;

    if (fmt != 0 && fmt != 1) {
        qemu_log_mask(LOG_UNIMP, "xm-h1: JPEG input format %d\n", fmt);
        return H1_INT_ERROR;
    }
    if (!xm_h1_geometry_ok(s, "JPEG", mbw, mbh, stride)) {
        return H1_INT_ERROR;
    }
    if (rem_bits % 8) {
        qemu_log_mask(LOG_UNIMP, "xm-h1: %d header bits, not whole bytes\n",
                      rem_bits);
    }
    for (i = 0; i < 64; i++) {
        const uint32_t lw = s->regs[H1_REG_JPEG_LUMA_QUAT / 4 + i / 4];
        const uint32_t cw = s->regs[H1_REG_JPEG_CHROMA_QUAT / 4 + i / 4];
        ql[hw_reorder[i]] = MAX(1, (lw >> (24 - 8 * (i % 4))) & 0xff);
        qc[hw_reorder[i]] = MAX(1, (cw >> (24 - 8 * (i % 4))) & 0xff);
    }

    y = g_malloc(stride * h);
    cb = g_malloc((stride / 2) * (h / 2));
    cr = g_malloc((stride / 2) * (h / 2));
    dma_memory_read(&address_space_memory, s->regs[H1_REG_ADDR_IN_PLANE_0 / 4],
                    y, stride * h, MEMTXATTRS_UNSPECIFIED);
    if (fmt == 1) {                     /* semi-planar: CbCr interleaved */
        uint8_t *uv = g_malloc(stride * (h / 2));
        dma_memory_read(&address_space_memory,
                        s->regs[H1_REG_ADDR_IN_PLANE_1 / 4], uv,
                        stride * (h / 2), MEMTXATTRS_UNSPECIFIED);
        for (i = 0; i < (stride / 2) * (h / 2); i++) {
            cb[i] = uv[2 * i];
            cr[i] = uv[2 * i + 1];
        }
        g_free(uv);
    } else {
        dma_memory_read(&address_space_memory,
                        s->regs[H1_REG_ADDR_IN_PLANE_1 / 4], cb,
                        (stride / 2) * (h / 2), MEMTXATTRS_UNSPECIFIED);
        dma_memory_read(&address_space_memory,
                        s->regs[H1_REG_ADDR_IN_PLANE_2 / 4], cr,
                        (stride / 2) * (h / 2), MEMTXATTRS_UNSPECIFIED);
    }

    const uint32_t cap = xm_h1_out_cap(s, mbw, mbh);
    out = g_malloc(MAX(cap, 16));
    for (i = 0; i < nrem && i < (int)cap; i++) {
        out[i] = rem >> (56 - 8 * i);
    }
    const size_t n = cap > (uint32_t)nrem ?
        jpeg_enc_scan(y, stride, cb, cr, stride / 2, w, h, ql, qc, true,
                      out + nrem, cap - nrem, &overflow) + nrem : 0;
    if (cap <= (uint32_t)nrem) {
        overflow = true;
    }
    if (overflow) {
        /* nothing is written: the driver sees BUFF_FULL, not a short scan */
        qemu_log_mask(LOG_GUEST_ERROR, "xm-h1: JPEG output over the %u-byte "
                      "buffer\n", (unsigned)cap);
    } else {
        dma_memory_write(&address_space_memory,
                         s->regs[H1_REG_ADDR_OUTPUT_STREAM / 4], out, n,
                         MEMTXATTRS_UNSPECIFIED);
        /* hantro_h1_jpeg_enc_done(): bytesused = STR_BUF_LIMIT / 8 */
        s->regs[H1_REG_STR_BUF_LIMIT / 4] = n * 8;
    }
    if (s->dump_dir && !overflow) {
        g_autoptr(GByteArray) f = g_byte_array_new();
        jpeg_enc_header(f, w, h, ql, qc);
        g_byte_array_append(f, out + nrem, n - nrem);
        xm_h1_dump(s, "jpg", f->data, f->len);
    }
    g_free(out);
    g_free(y);
    g_free(cb);
    g_free(cr);
    return overflow ? H1_INT_BUF_FULL : H1_INT_FRAME_RDY;
}

/* The channel this job belongs to (see XmH1State): its index, and in next
 * the state to code the picture with, which xm_h1_h264_done() keeps. */
static int xm_h1_h264_chan(XmH1State *s, int mbw, int mbh, bool idr,
                           XmH1Chan *next)
{
    const uint32_t ref = s->regs[H1_REG_ADDR_REF_LUMA / 4];
    int i, pick = -1;

    for (i = 0; i < ARRAY_SIZE(s->chan) && pick < 0; i++) {
        if (s->chan[i].used && s->chan[i].recon == ref) {
            pick = i;
        }
    }
    /* a P picture whose reference is no stream's last: the stream of its
     * size; an IDR that continues no stream starts one of its own, so two
     * channels of one size stay apart */
    for (i = 0; i < ARRAY_SIZE(s->chan) && pick < 0 && !idr; i++) {
        if (s->chan[i].used && s->chan[i].mbw == mbw &&
            s->chan[i].mbh == mbh) {
            pick = i;
        }
    }
    if (pick >= 0) {
        *next = s->chan[pick];
    } else {
        pick = 0;
        for (i = 1; i < ARRAY_SIZE(s->chan); i++) {
            if (s->chan[i].used < s->chan[pick].used) {
                pick = i;
            }
        }
        memset(next, 0, sizeof(*next));
    }
    next->recon = s->regs[H1_REG_ADDR_RECON_LUMA / 4];
    next->mbw = mbw;
    next->mbh = mbh;
    next->used = s->jobs + 1;           /* jobs counts it after the job */
    return pick;
}

/* The picture is out: the channel goes on from it, and any other whose last
 * picture was in the same buffer (a program that ended) has lost it. */
static void xm_h1_h264_done(XmH1State *s, int chan, const XmH1Chan *next)
{
    int i;

    for (i = 0; i < ARRAY_SIZE(s->chan); i++) {
        if (i != chan && s->chan[i].recon == next->recon) {
            s->chan[i].used = 0;
        }
    }
    s->chan[chan] = *next;
}

/*
 * The hardware never reads the SPS and PPS: it writes slice headers from
 * these registers, with a 16-bit frame_num and POC type 2, as the SPS of
 * Hantro's library says.  The library of the RTS3903's vendor writes the two
 * into a buffer of their own (H264EncStrmStart), so they are not in front of
 * the picture's stream.
 */
static void xm_h1_h264_from_regs(XmH1State *s, H264Enc *enc)
{
    const uint32_t ctrl0 = s->regs[H1_REG_ENC_CTRL0 / 4];
    const uint32_t ctrl2 = s->regs[H1_REG_ENC_CTRL2 / 4];

    enc->have_sps = enc->have_pps = true;
    enc->log2_max_frame_num = 16;
    enc->poc_type = 2;
    enc->pps_id = H1_CTRL1_PPS_ID(s->regs[H1_REG_ENC_CTRL1 / 4]);
    enc->pic_init_qp = H1_CTRL0_INIT_QP(ctrl0);
    enc->chroma_qp_offset = H1_CTRL0_CHROMA_QP(ctrl0);
    enc->cabac = ctrl2 & H1_CTRL2_CABAC;
    enc->transform_8x8 = ctrl2 & H1_CTRL2_TRANS8X8;
    enc->deblocking_control = true;
    memset(enc->ws4, 16, sizeof(enc->ws4));
}

static uint32_t xm_h1_h264(XmH1State *s)
{
    const uint32_t ctrl = s->regs[H1_REG_ENC_CTRL / 4];
    const uint32_t img = s->regs[H1_REG_IN_IMG_CTRL / 4];
    const int mbw = H1_ENC_WIDTH_MB(ctrl), mbh = H1_ENC_HEIGHT_MB(ctrl);
    const int stride = H1_IN_ROW_LEN(img) ? H1_IN_ROW_LEN(img) : mbw * 16;
    const bool idr = ctrl & H1_ENC_PIC_INTRA;
    const hwaddr out = s->regs[H1_REG_ADDR_OUTPUT_STREAM / 4];
    const uint32_t cap = xm_h1_out_cap(s, mbw, mbh);
    const int rem_bits = H1_RLC_STR_OFFS(s->regs[H1_REG_RLC_CTRL / 4]);
    const uint64_t rem = ((uint64_t)s->regs[H1_REG_STR_HDR_REM_MSB / 4] << 32) |
                         s->regs[H1_REG_STR_HDR_REM_LSB / 4];
    uint8_t rem_bytes[8];
    uint8_t hdr[512 + 8];
    XmH1Chan next;
    H264Enc *enc = &next.h264;
    size_t hdr_at = 512;                /* the headers' start in hdr, if any */
    int i, nrem = rem_bits / 8;
    int qp = H1_CTRL0_INIT_QP(s->regs[H1_REG_ENC_CTRL0 / 4]);
    int chan;

    if (H1_IN_FMT(img) != 1) {
        qemu_log_mask(LOG_UNIMP, "xm-h1: H.264 input format %d\n",
                      H1_IN_FMT(img));
        return H1_INT_ERROR;
    }
    if (!xm_h1_geometry_ok(s, "H.264", mbw, mbh, stride)) {
        return H1_INT_ERROR;
    }
    chan = xm_h1_h264_chan(s, mbw, mbh, idr, &next);
    if (rem_bits % 8) {
        qemu_log_mask(LOG_UNIMP, "xm-h1: %d header bits, not whole bytes\n",
                      rem_bits);
    }
    for (i = 0; i < nrem; i++) {
        rem_bytes[i] = rem >> (56 - 8 * i);
    }
    if (idr) {
        /* the SPS/PPS the library wrote, completed by the remainder */
        dma_memory_read(&address_space_memory, out - 512, hdr, 512,
                        MEMTXATTRS_UNSPECIFIED);
        memcpy(hdr + 512, rem_bytes, nrem);
        h264_enc_parse_headers(enc, hdr, 512 + nrem);
        /* the last SPS's start code: the dump of an IDR job carries the
         * headers it was coded against, so the files concatenate into a
         * stream any decoder plays even when rate control rewrites the PPS */
        for (i = 512 - 5; i >= 0; i--) {
            if (!hdr[i] && !hdr[i + 1] && hdr[i + 2] == 1 &&
                (hdr[i + 3] & 0x1f) == 7) {
                hdr_at = i > 0 && !hdr[i - 1] ? i - 1 : i;
                break;
            }
        }
    }

    if (idr && !enc->have_sps && !enc->have_pps) {
        next.regs_only = true;
    }
    if (next.regs_only) {
        xm_h1_h264_from_regs(s, enc);
        qp = H1_QP_LUM(s->regs[H1_REG_QP_VAL / 4]);
    }

    g_autofree uint8_t *y = g_malloc((size_t)stride * mbh * 16);
    g_autofree uint8_t *uv = g_malloc((size_t)stride * mbh * 8);
    dma_memory_read(&address_space_memory, s->regs[H1_REG_ADDR_IN_PLANE_0 / 4],
                    y, (size_t)stride * mbh * 16, MEMTXATTRS_UNSPECIFIED);
    dma_memory_read(&address_space_memory, s->regs[H1_REG_ADDR_IN_PLANE_1 / 4],
                    uv, (size_t)stride * mbh * 8, MEMTXATTRS_UNSPECIFIED);

    g_autofree uint8_t *buf = g_malloc(MAX(cap, 16));
    memcpy(buf, rem_bytes, MIN(nrem, (int)cap));
    size_t n = h264_enc_frame(enc, idr, qp, mbw, mbh, y, stride, uv, stride,
                              buf + nrem, cap > (uint32_t)nrem ? cap - nrem : 0);
    if (!n) {
        qemu_log_mask(LOG_UNIMP, "xm-h1: no SPS/PPS this encoder handles "
                      "(POC type 0/2, progressive) before the stream\n");
        return H1_INT_ERROR;
    }
    n += nrem;
    if (n > cap) {
        /* Hantro's library answers BUFF_FULL with a bigger buffer or a
         * skipped frame; nothing is written */
        qemu_log_mask(LOG_GUEST_ERROR, "xm-h1: H.264 output over the %u-byte "
                      "buffer\n", cap);
        return H1_INT_BUF_FULL;
    }
    dma_memory_write(&address_space_memory, out, buf, n,
                     MEMTXATTRS_UNSPECIFIED);
    if (s->dump_dir) {
        g_autofree uint8_t *file = g_malloc(512 - hdr_at + n);
        memcpy(file, hdr + hdr_at, 512 - hdr_at);
        memcpy(file + 512 - hdr_at, buf, n);
        xm_h1_dump(s, "h264", file, 512 - hdr_at + n);
    }
    s->regs[H1_REG_STR_BUF_LIMIT / 4] = n * 8;
    xm_h1_h264_done(s, chan, &next);
    return H1_INT_FRAME_RDY;
}

static void xm_h1_update_irq(XmH1State *s)
{
    const uint32_t v = s->regs[H1_REG_INTERRUPT / 4];

    qemu_set_irq(s->irq, (v & H1_INT_BIT) && !(v & H1_INT_DIS));
}

static void xm_h1_run(void *opaque)
{
    XmH1State *s = opaque;
    const uint32_t ctrl = s->regs[H1_REG_ENC_CTRL / 4];
    uint32_t status = H1_INT_ERROR;

    if (s->dump_dir) {
        xm_h1_dump_regs(s);
    }
    if (H1_ENC_MODE(ctrl) == H1_ENC_MODE_JPEG) {
        status = xm_h1_jpeg(s);
    } else if (H1_ENC_MODE(ctrl) == H1_ENC_MODE_H264) {
        status = xm_h1_h264(s);
    } else {
        qemu_log_mask(LOG_UNIMP, "xm-h1: encode mode %u\n", H1_ENC_MODE(ctrl));
    }
    s->jobs++;
    s->regs[H1_REG_ENC_CTRL / 4] &= ~H1_ENC_EN;
    s->regs[H1_REG_INTERRUPT / 4] |= status | H1_INT_BIT;
    xm_h1_update_irq(s);
}

static void xm_h1_start(XmH1State *s)
{
    const uint32_t ctrl = s->regs[H1_REG_ENC_CTRL / 4];

    if (s->mb_ns) {
        timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  (int64_t)s->mb_ns * MAX(H1_ENC_WIDTH_MB(ctrl) *
                                          H1_ENC_HEIGHT_MB(ctrl), 1));
    } else {
        xm_h1_run(s);
    }
}

static uint64_t xm_h1_read(void *opaque, hwaddr off, unsigned size)
{
    XmH1State *s = XM_H1(opaque);

    if (off == H1_SWREG0_ID) {
        return s->id;
    }
    if (off == H1_SWREG63_CFG) {
        return H1_CFG | (s->max_width & H1_CFG_MAXW);
    }
    return s->regs[off / 4];
}

static void xm_h1_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    XmH1State *s = XM_H1(opaque);

    if (off == H1_SWREG0_ID || off == H1_SWREG63_CFG) {
        return;
    }
    s->regs[off / 4] = val;
    if (off == H1_REG_INTERRUPT) {
        xm_h1_update_irq(s);
    } else if (off == H1_REG_ENC_CTRL) {
        timer_del(s->timer);            /* cleared: the job is dropped */
        if (val & H1_ENC_EN) {
            xm_h1_start(s);
        }
    }
}

static const MemoryRegionOps xm_h1_ops = {
    .read = xm_h1_read,
    .write = xm_h1_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void xm_h1_reset(DeviceState *dev)
{
    XmH1State *s = XM_H1(dev);

    timer_del(s->timer);
    memset(s->regs, 0, sizeof(s->regs));
    memset(s->chan, 0, sizeof(s->chan));
    qemu_irq_lower(s->irq);
}

static void xm_h1_init(Object *obj)
{
    XmH1State *s = XM_H1(obj);

    memory_region_init_io(&s->iomem, obj, &xm_h1_ops, s, TYPE_XM_H1,
                          H1_REGS_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, xm_h1_run, s);
}

static const Property xm_h1_props[] = {
    DEFINE_PROP_STRING("dump-dir", XmH1State, dump_dir),
    DEFINE_PROP_UINT32("max-width", XmH1State, max_width, 1920),
    DEFINE_PROP_UINT32("id", XmH1State, id, H1_ID),
    /* 0: a job is done inside the write that starts it */
    DEFINE_PROP_UINT32("mb-ns", XmH1State, mb_ns, 0),
};

static void xm_h1_class_init(ObjectClass *klass, const void *data)
{
    device_class_set_legacy_reset(DEVICE_CLASS(klass), xm_h1_reset);
    device_class_set_props(DEVICE_CLASS(klass), xm_h1_props);
}

static const TypeInfo xm_h1_info = {
    .name          = TYPE_XM_H1,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(XmH1State),
    .instance_init = xm_h1_init,
    .class_init    = xm_h1_class_init,
};

static void xm_h1_register_types(void)
{
    type_register_static(&xm_h1_info);
}

type_init(xm_h1_register_types)
