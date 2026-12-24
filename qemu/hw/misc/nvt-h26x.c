/*
 * Novatek H.26x encoder (NA51089, and NA51103 / NA51068 through
 * nvt-media's venc): the pictures.
 *
 * The vendor driver (kdrv_h26x, nvt_vdocdc: closed objects) writes every
 * parameter set and every slice header itself.  It hands the header bytes
 * to the engine through the "BSDMA" list at 0x06C -- a count, then an
 * address and length for each slice, the length's top nibble the bits
 * used in its last byte; H.265 adds one 1-byte entry past the last -- and
 * the engine streams them out ahead of the slice data it codes.  On an
 * IDR the first entry starts with the sequence header (H.264 SPS / PPS,
 * H.265 VPS / SPS / PPS), which HDAL then skips in the bitstream buffer
 * and takes from its own copy.  So whatever the picture's slice data,
 * the stream a decoder sees has the driver's parameter sets.
 *
 * With x264 / x265 (pkg-config, at build time; meson options x264 / x265)
 * the picture is coded for real: an encoder per stream is set up to match
 * the driver's parameter sets in everything slice data depends on, which
 * its own headers are checked against, and its slice data goes out under
 * a slice header that fits the driver's.  For H.264 that is the driver's
 * own header up to its deblocking syntax, the encoder made to use its QP,
 * then the encoder's deblocking (x264 has no "not across slice edges",
 * which the driver asks for in a picture of several slices: the decoder
 * must filter as the encoder did); for H.265 a header built from the
 * driver's (NAL type, POC, reference set) and the encoder's (slice type,
 * QP, SAO, deblocking, merge candidates).  An H.264 picture of several
 * slices of whole MB rows (NA51103's slice split) is coded in slices of
 * the same MBs (x264's slice_max_mbs).
 *
 * The source is NV12 at the source registers; with FUNC_CFG [10:9] 1 / 2
 * (NA51103's rotation) it is the picture turned a quarter counter-
 * clockwise / clockwise, so it is read transposed.  A compressed (SCE)
 * source, FUNC_CFG bits 2 / 3 (the drivers set both for HDAL's YUV420
 * SCE buffers, whose line offsets are 3/4 of the width), is read as the
 * plain picture it stands for: lines of 4/3 of the line offset rounded
 * down to 32 (960 pixels for 720), the chroma as many of those lines
 * below the luma as SRC_C is compressed lines below SRC_Y.  With
 * nvt_h26x_set_sce_standin() (the NA51068 and NA51103 machines, whose
 * captures and VPEs keep SCE pictures in HDAL's 3/4 buffers, and the
 * NA51089 / NA51055 ones, whose IME does) it is the
 * nvt-sce.h stand-in instead: each line at the line offsets, kept in
 * ((w + 31) & ~31) * 3 / 4 bytes, stretched back.
 *
 * Tiled H.265 (the 2880x1620 stream: a row of tile columns, a slice for
 * each, nothing filtered across) is coded a column at a time, each by an
 * x265 of the column's width, intra: a column decodes as a picture of
 * that width would, but inter prediction would reach into the next.
 *
 * The encoders run in a worker thread; the main loop reads the job and
 * writes the result.
 *
 * Pictures that refer to other than the picture before (temporal layers,
 * long-term references) are coded against the picture the driver names:
 * an encoder is rebuilt at it, or the picture coded intra by a fresh one
 * that then holds it (enc_plan).  H.265 in slices of a CTB row is coded
 * in x265's own slices, inter; in slices of several rows slice by slice,
 * intra (hevc_slices_rows).
 *
 * Otherwise -- no encoder built in, a stream the encoders cannot match
 * (other slice or tile layouts, a reference never coded into), or a
 * buffer too small -- the slice is a filler NAL unit, which decoders
 * skip.
 *
 * OSD (nvt_h26x_set_osd(): NA51103's and NA51068's engine) is blended
 * into the source before it is coded, so the reconstruction and every
 * later reference hold it, as the engine draws while it fetches.  The
 * words, from the vendor kdrv_venc (h26xEnc_wrapOsgWinCfg / _OsgInitCfg /
 * _MaskWinCfg, h26xenc_set_osg_win_param) and the open driver's
 * docs/h26x-enc.md, which writes the same:
 *   0x0A4 bit 31     ChromaAlpha: the chroma is blended too (else luma)
 *   0x400            masks: bit 3 any on, bits 4 + i mask i on, the
 *                    mosaic block [23:16] wide, [31:24] high
 *   0x404 + 36 i     mask i: [1:0] mosaic (else solid), [6:4] its palette
 *                    entry, [8:7] the area (0 inside, 1 outside, 2 the
 *                    edge), [24:16] the source's weight of 256 (the
 *                    driver writes 256 - ... for HDAL's alpha); then four
 *                    edges a x + b y + c (+4: a [15:0], b [31:16], +8:
 *                    c [29:0], all signed), inside where all are >= 0
 *   0x524 + 4 p      mask palette: Y [7:0], the first chroma byte the
 *                    source holds [15:8], the second [23:16] (the driver
 *                    swaps them with FUNC_CFG bit 17)
 *   0x600 + 36 i     OSD window i (0..7; later ones on top): +0 bit 0 on,
 *                    bit 1 colour key, [3:2] 0 graphic / 1 a solid box,
 *                    [6:4] format (0 ARGB1555, 1 ARGB8888, 2 ARGB4444,
 *                    3 RGB565, 4..6 1 / 2 / 4-bit index), bit 7 the key
 *                    compares alpha; +4 the graphic; +8 width [12:0],
 *                    height [28:16]; +12 x [12:0], y [28:16]; +16 the
 *                    alpha for a pixel's alpha bit 0 [7:0] / 1 [15:8]
 *                    (the global alpha of the other formats), the line
 *                    offset in words [31:19]; +20 the box's Cb, Y0, Cr,
 *                    Y1; +32 the colour key, B G R A
 *   0xA88..0xA90     RGB to Y / Cb / Cr: signed weights of R [7:0],
 *                    G [15:8], B [23:16] in 128ths (Cb and Cr + 128)
 *   0xA94 + 4 p      the index formats' palette, B G R A
 * The blending is the model's reading, not checked against the silicon:
 * out = (osd w + src (256 - w) + 128) >> 8, w = a + (a >> 7) for an 8-bit
 * alpha (ARGB4444 and the palette's alpha scaled by the window's), the
 * channels widened by repeating their top bits; a pair's chroma from its
 * left pixel; a mosaic block the rounded mean of its samples from the
 * picture's corner; masks before the windows.
 *
 * Registers (h26x_reg.h; h264Enc_wrapPicCfg / h265Enc_wrapSeqCfg):
 *   0x024 / 0x028  source Y / CbCr (NV12; FUNC_CFG bit 17 swaps CbCr)
 *   0x02C / 0x034  reconstruction / reference Y
 *   0x068          NAL length list
 *   0x06C          BSDMA list
 *   0x070 / 0x07C  bitstream buffer and its size
 *   0x084          source line offsets, words: Y [15:0], C [31:16]
 *   0x0A0          FUNC_CFG: bit 0 H.264; bits 2 / 3 compressed (SCE)
 *                  luma / chroma: the plain picture, see above,
 *                  [10:9] rotation (1 a quarter turn counter-clockwise,
 *                  2 clockwise: the source is the picture transposed),
 *                  bits 20 / 21 direct from IME
 *   0x0A8          the picture's width [15:0] and height [31:16]
 *   0x0B4          PIC_CFG: bit 4 reconstruction out (with rec_flag)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include "block/thread-pool.h"
#include "hw/misc/nvt-h26x.h"
#include "hw/misc/nvt-sce.h"

#ifdef NVT_H26X_X264
#include <x264.h>
#endif
#ifdef NVT_H26X_X265
/* x265.h tests macros it does not define */
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wundef"
#include <x265.h>
#pragma GCC diagnostic pop
#endif

#define R(off)              (regs[(off) / 4])

#define H26X_SRC_Y          0x024
#define H26X_SRC_C          0x028
#define H26X_REC_Y          0x02C
#define H26X_REF_Y          0x034
#define H26X_NAL_LEN_ADDR   0x068
#define H26X_BSDMA          0x06C
#define H26X_BSOUT_ADDR     0x070
#define H26X_BSOUT_SIZE     0x07C
#define H26X_SRC_LOFS       0x084
#define H26X_FUNC_CFG       0x0A0
#define H26X_SEQ_CFG        0x0A8
#define H26X_PIC_CFG        0x0B4

#define FUNC_H264           (1u << 0)
#define FUNC_SRC_SCE_Y      (1u << 2)
#define FUNC_SRC_SCE_C      (1u << 3)
#define FUNC_SRC_ROTATE     (3u << 9)
#define FUNC_SRC_CBCR_SWAP  (1u << 17)
#define FUNC_SRC_DIRECT     (3u << 20)
#define PIC_REC_OUT         (1u << 4)

/*
 * Streams followed at once, each with its encoders (an x265 for 1080p
 * takes about 55 MB, D1 13 MB, 720p 27 MB): the stock AHB80N04R-MH-V3
 * App codes nine or more at once (four 1080p mains, four D1 subs, a 720p
 * mosaic), which four slots made evict each other until each stream's
 * pictures after an IDR were filler slices.
 */
#define H26X_STREAMS        16
#define H26X_REGS           64      /* what a picture reads: 0x000..0x0FC */
#define H26X_FUNC_CFG1      0x0A4
#define FUNC1_CHROMA_ALPHA  (1u << 31)
#define OSD_BASE            0x400   /* masks, OSD windows, RGB matrix */
#define OSD_END             0xAD4   /* the palette's last word + 4 */
#define OSD_WORDS           ((OSD_END - OSD_BASE) / 4)
#define OSD_WINS            8
#define MASK_WINS           8
#define H26X_MAX_HDR        4096
#define H26X_FILLER_LEN     64

/* ---- bits ---- */

typedef struct {
    const uint8_t *p;
    size_t bits;
    size_t pos;
    bool err;
} BitReader;

static void br_init(BitReader *b, const uint8_t *p, size_t len)
{
    *b = (BitReader) { .p = p, .bits = len * 8 };
}

static uint32_t br_u(BitReader *b, unsigned n)
{
    uint32_t v = 0;

    while (n--) {
        if (b->pos >= b->bits) {
            b->err = true;
            return 0;
        }
        v = v << 1 | ((b->p[b->pos / 8] >> (7 - b->pos % 8)) & 1);
        b->pos++;
    }
    return v;
}

static void br_skip(BitReader *b, size_t n)
{
    b->pos += n;
    if (b->pos > b->bits) {
        b->err = true;
    }
}

static uint32_t br_ue(BitReader *b)
{
    unsigned lz = 0;

    while (!br_u(b, 1)) {
        if (b->err || ++lz > 31) {
            b->err = true;
            return 0;
        }
    }
    return ((1u << lz) - 1) + br_u(b, lz);
}

static int32_t br_se(BitReader *b)
{
    uint32_t k = br_ue(b);

    return k & 1 ? (int32_t)((k + 1) / 2) : -(int32_t)(k / 2);
}

/* the position of an RBSP's stop bit: its last 1 */
static size_t rbsp_stop_bit(const uint8_t *p, size_t len)
{
    while (len && !p[len - 1]) {
        len--;
    }
    if (!len) {
        return 0;
    }
    return (len - 1) * 8 + 7 - ctz32(p[len - 1]);
}

static bool br_more_rbsp(BitReader *b)
{
    return b->pos < rbsp_stop_bit(b->p, b->bits / 8);
}

typedef struct {
    GByteArray *a;
    uint32_t acc;
    unsigned have;
} BitWriter;

static void bw_u(BitWriter *w, uint32_t v, unsigned n)
{
    while (n--) {
        w->acc = w->acc << 1 | ((v >> n) & 1);
        if (++w->have == 8) {
            uint8_t c = w->acc;

            g_byte_array_append(w->a, &c, 1);
            w->acc = 0;
            w->have = 0;
        }
    }
}

static void bw_ue(BitWriter *w, uint32_t v)
{
    unsigned n = 32 - clz32(v + 1);

    bw_u(w, 0, n - 1);
    bw_u(w, v + 1, n);
}

static void bw_se(BitWriter *w, int32_t v)
{
    bw_ue(w, v > 0 ? 2 * v - 1 : -2 * v);
}

static void bw_copy(BitWriter *w, const uint8_t *p, size_t from, size_t to)
{
    for (; from < to && from % 8; from++) {
        bw_u(w, (p[from / 8] >> (7 - from % 8)) & 1, 1);
    }
    for (; from + 8 <= to; from += 8) {
        bw_u(w, p[from / 8], 8);
    }
    for (; from < to; from++) {
        bw_u(w, (p[from / 8] >> (7 - from % 8)) & 1, 1);
    }
}

/* rbsp_trailing_bits(): the stop bit, then zeros to a byte */
static void bw_trailing(BitWriter *w)
{
    bw_u(w, 1, 1);
    while (w->have) {
        bw_u(w, 0, 1);
    }
}

/* ---- NAL units ---- */

/* the payload after start code and NAL header, emulation prevention out */
static GByteArray *nal_rbsp(const uint8_t *p, size_t len)
{
    GByteArray *a = g_byte_array_sized_new(len);
    unsigned zeros = 0;
    size_t i;

    for (i = 0; i < len; i++) {
        if (zeros >= 2 && p[i] == 3) {
            zeros = 0;
            continue;
        }
        zeros = p[i] ? 0 : zeros + 1;
        g_byte_array_append(a, &p[i], 1);
    }
    return a;
}

/* append a NAL unit: start code, header, the RBSP with prevention bytes */
static void nal_put(GByteArray *out, const uint8_t *hdr, size_t hlen,
                    const uint8_t *rbsp, size_t len)
{
    static const uint8_t sc[4] = { 0, 0, 0, 1 }, epb = 3;
    unsigned zeros = 0;
    size_t i;

    g_byte_array_append(out, sc, 4);
    g_byte_array_append(out, hdr, hlen);
    for (i = 0; i < len; i++) {
        if (zeros >= 2 && rbsp[i] <= 3) {
            g_byte_array_append(out, &epb, 1);
            zeros = 0;
        }
        zeros = rbsp[i] ? 0 : zeros + 1;
        g_byte_array_append(out, &rbsp[i], 1);
    }
}

/*
 * The next NAL unit at or after *pos: its header's offset, and its end
 * (the next start code).  False when there is none.
 */
static bool nal_next(const uint8_t *p, size_t len, size_t *pos,
                     size_t *start, size_t *end)
{
    size_t i;

    for (i = *pos; i + 3 <= len; i++) {
        if (!p[i] && !p[i + 1] && p[i + 2] == 1) {
            break;
        }
    }
    if (i + 3 > len) {
        return false;
    }
    *start = i + 3;
    for (i = *start; i + 3 <= len; i++) {
        if (!p[i] && !p[i + 1] && (p[i + 2] == 1 ||
            (p[i + 2] == 0 && i + 3 < len && p[i + 3] == 1))) {
            break;
        }
    }
    *end = i + 3 <= len ? i : len;
    *pos = *end;
    return true;
}

/* ---- H.264 ---- */

typedef struct {
    bool valid, separate_planes, frame_mbs_only, poc_always_zero, scaling;
    unsigned profile, chroma_format, depth_luma, depth_chroma;
    unsigned log2_max_frame_num, poc_type, log2_max_poc_lsb;
    unsigned num_ref_frames;
    unsigned mb_w, mb_h;
} AvcSps;

typedef struct {
    bool valid, cabac, bottom_field_poc, weighted_pred, deblocking_ctrl;
    bool constrained_intra, redundant_pic_cnt, transform_8x8, scaling;
    unsigned num_ref_l0, weighted_bipred, slice_groups;
    int init_qp, chroma_qp_offset, chroma_qp_offset2;
} AvcPps;

typedef struct {
    unsigned nal_ref_idc, nal_type, first_mb, slice_type, num_ref;
    unsigned cabac_init_idc, deblock_idc;
    int qp, alpha, beta;
    size_t type_bit, type_end;  /* slice_type */
    size_t p_bit, p_end;        /* P only: reference count, list modification */
    size_t mark_bit, mark_end;  /* dec_ref_pic_marking() */
    size_t qp_bit;              /* slice_qp_delta */
    size_t db_bit;              /* where the deblocking syntax starts */
    size_t data_bit;            /* where slice_data() starts */
} AvcSlice;

static bool avc_sps_parse(AvcSps *s, const uint8_t *p, size_t len)
{
    BitReader b;
    unsigned i, n;

    br_init(&b, p, len);
    memset(s, 0, sizeof(*s));
    s->profile = br_u(&b, 8);
    br_skip(&b, 16);
    br_ue(&b);
    s->chroma_format = 1;
    switch (s->profile) {
    case 100: case 110: case 122: case 244: case 44: case 83: case 86:
    case 118: case 128: case 138: case 139: case 134: case 135:
        s->chroma_format = br_ue(&b);
        if (s->chroma_format == 3) {
            s->separate_planes = br_u(&b, 1);
        }
        s->depth_luma = br_ue(&b);
        s->depth_chroma = br_ue(&b);
        br_skip(&b, 1);
        s->scaling = br_u(&b, 1);
        if (s->scaling) {
            return false;
        }
        break;
    }
    s->log2_max_frame_num = br_ue(&b) + 4;
    s->poc_type = br_ue(&b);
    if (s->poc_type == 0) {
        s->log2_max_poc_lsb = br_ue(&b) + 4;
    } else if (s->poc_type == 1) {
        s->poc_always_zero = br_u(&b, 1);
        br_se(&b);
        br_se(&b);
        n = br_ue(&b);
        for (i = 0; i < n && !b.err; i++) {
            br_se(&b);
        }
    }
    s->num_ref_frames = br_ue(&b);
    br_skip(&b, 1);
    s->mb_w = br_ue(&b) + 1;
    s->mb_h = br_ue(&b) + 1;
    s->frame_mbs_only = br_u(&b, 1);
    if (!s->frame_mbs_only) {
        s->mb_h *= 2;
    }
    s->valid = !b.err && s->log2_max_frame_num <= 16 &&
               s->log2_max_poc_lsb <= 16;
    return s->valid;
}

static bool avc_pps_parse(AvcPps *s, const uint8_t *p, size_t len)
{
    BitReader b;

    br_init(&b, p, len);
    memset(s, 0, sizeof(*s));
    br_ue(&b);
    br_ue(&b);
    s->cabac = br_u(&b, 1);
    s->bottom_field_poc = br_u(&b, 1);
    s->slice_groups = br_ue(&b) + 1;
    s->num_ref_l0 = br_ue(&b) + 1;
    br_ue(&b);
    s->weighted_pred = br_u(&b, 1);
    s->weighted_bipred = br_u(&b, 2);
    s->init_qp = 26 + br_se(&b);
    br_se(&b);
    s->chroma_qp_offset = br_se(&b);
    s->deblocking_ctrl = br_u(&b, 1);
    s->constrained_intra = br_u(&b, 1);
    s->redundant_pic_cnt = br_u(&b, 1);
    s->chroma_qp_offset2 = s->chroma_qp_offset;
    if (br_more_rbsp(&b)) {
        s->transform_8x8 = br_u(&b, 1);
        s->scaling = br_u(&b, 1);
        if (!s->scaling) {
            s->chroma_qp_offset2 = br_se(&b);
        }
    }
    s->valid = !b.err && s->slice_groups == 1 && !s->scaling;
    return s->valid;
}

enum { AVC_P = 0, AVC_B = 1, AVC_I = 2, AVC_SP = 3, AVC_SI = 4 };

/* a slice header, from the RBSP after the NAL header */
static bool avc_slice_parse(AvcSlice *sl, const AvcSps *sps,
                            const AvcPps *pps, unsigned nal_ref_idc,
                            unsigned nal_type, const uint8_t *p, size_t len)
{
    BitReader b;
    unsigned op;

    br_init(&b, p, len);
    memset(sl, 0, sizeof(*sl));
    sl->nal_ref_idc = nal_ref_idc;
    sl->nal_type = nal_type;
    sl->first_mb = br_ue(&b);
    sl->type_bit = b.pos;
    sl->slice_type = br_ue(&b) % 5;
    sl->type_end = b.pos;
    br_ue(&b);
    if (sps->separate_planes) {
        br_skip(&b, 2);
    }
    br_skip(&b, sps->log2_max_frame_num);
    if (!sps->frame_mbs_only && br_u(&b, 1)) {
        return false;                   /* field pictures */
    }
    if (nal_type == 5) {
        br_ue(&b);
    }
    if (sps->poc_type == 0) {
        br_skip(&b, sps->log2_max_poc_lsb);
        if (pps->bottom_field_poc) {
            br_se(&b);
        }
    } else if (sps->poc_type == 1 && !sps->poc_always_zero) {
        br_se(&b);
        if (pps->bottom_field_poc) {
            br_se(&b);
        }
    }
    if (pps->redundant_pic_cnt) {
        br_ue(&b);
    }
    if (sl->slice_type != AVC_P && sl->slice_type != AVC_I) {
        return false;                   /* B, SP, SI */
    }
    sl->num_ref = sl->slice_type == AVC_P ? pps->num_ref_l0 : 0;
    sl->p_bit = b.pos;
    if (sl->slice_type == AVC_P) {
        if (br_u(&b, 1)) {
            sl->num_ref = br_ue(&b) + 1;
        }
        if (br_u(&b, 1)) {              /* ref_pic_list_modification */
            do {
                op = br_ue(&b);
                if (op < 3) {
                    br_ue(&b);
                }
            } while (op != 3 && !b.err);
        }
        if (pps->weighted_pred) {
            return false;
        }
    }
    sl->p_end = sl->mark_bit = b.pos;
    if (nal_ref_idc) {
        if (nal_type == 5) {
            br_skip(&b, 2);
        } else if (br_u(&b, 1)) {       /* adaptive_ref_pic_marking */
            while ((op = br_ue(&b)) && !b.err) {
                if (op == 1 || op == 3) {
                    br_ue(&b);
                }
                if (op == 2 || op == 3 || op == 6 || op == 4) {
                    br_ue(&b);
                }
            }
        }
    }
    sl->mark_end = b.pos;
    if (pps->cabac && sl->slice_type != AVC_I) {
        sl->cabac_init_idc = br_ue(&b);
    }
    sl->qp_bit = b.pos;
    sl->qp = pps->init_qp + br_se(&b);
    sl->db_bit = b.pos;
    if (pps->deblocking_ctrl) {
        sl->deblock_idc = br_ue(&b);
        if (sl->deblock_idc != 1) {
            sl->alpha = br_se(&b);
            sl->beta = br_se(&b);
        }
    }
    sl->data_bit = pps->cabac ? ROUND_UP(b.pos, 8) : b.pos;
    return !b.err && sl->data_bit <= len * 8;
}

/* ---- H.265 ---- */

#define HEVC_MAX_RPS        65
#define HEVC_MAX_TILE_COLS  20

typedef struct {
    bool valid, separate_planes, scaling, amp, sao, pcm, long_term, tmvp;
    bool strong_intra;
    unsigned chroma_format, width, height, depth_luma, depth_chroma;
    unsigned log2_max_poc_lsb, log2_min_cb, log2_ctb, log2_min_tb;
    unsigned log2_max_tb, depth_inter, depth_intra, num_rps;
    unsigned num_lt_sps;                /* num_long_term_ref_pics_sps */
    uint8_t rps_count[HEVC_MAX_RPS];    /* NumDeltaPocs */
} HevcSps;

typedef struct {
    bool valid, dependent_slices, output_flag, sign_hiding, cabac_init;
    bool constrained_intra, transform_skip, cu_qp_delta, slice_chroma_qp;
    bool weighted_pred, weighted_bipred, transquant_bypass, tiles;
    bool entropy_sync, lf_across_slices, deblocking_override;
    bool deblocking_disabled, scaling, lists_mod, slice_ext;
    bool tiles_uniform, lf_across_tiles;
    unsigned tile_cols, tile_rows;
    uint16_t tile_col_w[HEVC_MAX_TILE_COLS];    /* CTBs, if not uniform */
    unsigned id, extra_bits, num_ref_l0, cu_qp_delta_depth, log2_merge_level;
    int init_qp, cb_qp_offset, cr_qp_offset, beta, tc;
} HevcPps;

typedef struct {
    unsigned nal_type, tid, pps_id, address, slice_type, poc_lsb, rps_idx;
    unsigned num_ref;
    unsigned max_merge;
    bool no_output_prior, rps_from_sps, tmvp, sao_luma, sao_chroma;
    bool cabac_init, deblocking_disabled;
    int qp, beta, tc, cb_qp_offset, cr_qp_offset;
    size_t lt_bit, lt_end;      /* the long-term pictures' syntax */
    size_t data_bit;
} HevcSlice;

enum { HEVC_B = 0, HEVC_P = 1, HEVC_I = 2 };

static void hevc_ptl_skip(BitReader *b, unsigned max_sub_layers_minus1)
{
    unsigned i, prof = 0, lev = 0;

    br_skip(b, 96);                     /* general profile, tier, level */
    for (i = 0; i < max_sub_layers_minus1; i++) {
        prof |= br_u(b, 1) << i;
        lev |= br_u(b, 1) << i;
    }
    if (max_sub_layers_minus1) {
        br_skip(b, 2 * (8 - max_sub_layers_minus1));
    }
    for (i = 0; i < max_sub_layers_minus1; i++) {
        br_skip(b, (prof >> i & 1) * 88 + (lev >> i & 1) * 8);
    }
}

static unsigned ceil_log2(unsigned v)
{
    return v > 1 ? 32 - clz32(v - 1) : 0;
}

/* st_ref_pic_set(idx): the number of pictures it holds, or -1 */
static int hevc_rps_parse(BitReader *b, unsigned idx, unsigned num_sets,
                          const uint8_t *counts)
{
    unsigned i, neg, pos, ref, n = 0;

    if (idx && br_u(b, 1)) {            /* inter_ref_pic_set_prediction */
        unsigned delta_idx = idx == num_sets ? br_ue(b) + 1 : 1;

        if (delta_idx > idx) {
            return -1;
        }
        ref = idx - delta_idx;
        br_skip(b, 1);
        br_ue(b);
        for (i = 0; i <= counts[ref]; i++) {
            if (br_u(b, 1) || br_u(b, 1)) {
                n++;
            }
        }
        return b->err || n > 16 ? -1 : (int)n;
    }
    neg = br_ue(b);
    pos = br_ue(b);
    if (neg > 16 || pos > 16 || neg + pos > 16) {
        return -1;
    }
    for (i = 0; i < neg + pos; i++) {
        br_ue(b);
        br_skip(b, 1);
    }
    return b->err ? -1 : (int)(neg + pos);
}

static bool hevc_sps_parse(HevcSps *s, const uint8_t *p, size_t len)
{
    BitReader b;
    unsigned i, sub, n;
    int c;

    br_init(&b, p, len);
    memset(s, 0, sizeof(*s));
    br_skip(&b, 4);
    sub = br_u(&b, 3);
    br_skip(&b, 1);
    hevc_ptl_skip(&b, sub);
    br_ue(&b);
    s->chroma_format = br_ue(&b);
    if (s->chroma_format == 3) {
        s->separate_planes = br_u(&b, 1);
    }
    s->width = br_ue(&b);
    s->height = br_ue(&b);
    if (br_u(&b, 1)) {                  /* conformance window */
        for (i = 0; i < 4; i++) {
            br_ue(&b);
        }
    }
    s->depth_luma = br_ue(&b);
    s->depth_chroma = br_ue(&b);
    s->log2_max_poc_lsb = br_ue(&b) + 4;
    for (i = br_u(&b, 1) ? 0 : sub; i <= sub; i++) {
        br_ue(&b);
        br_ue(&b);
        br_ue(&b);
    }
    s->log2_min_cb = br_ue(&b) + 3;
    s->log2_ctb = s->log2_min_cb + br_ue(&b);
    s->log2_min_tb = br_ue(&b) + 2;
    s->log2_max_tb = s->log2_min_tb + br_ue(&b);
    s->depth_inter = br_ue(&b);
    s->depth_intra = br_ue(&b);
    s->scaling = br_u(&b, 1);
    if (s->scaling) {
        return false;
    }
    s->amp = br_u(&b, 1);
    s->sao = br_u(&b, 1);
    s->pcm = br_u(&b, 1);
    if (s->pcm) {
        return false;
    }
    s->num_rps = br_ue(&b);
    if (s->num_rps >= HEVC_MAX_RPS) {
        return false;
    }
    for (i = 0; i < s->num_rps; i++) {
        c = hevc_rps_parse(&b, i, s->num_rps, s->rps_count);
        if (c < 0) {
            return false;
        }
        s->rps_count[i] = c;
    }
    s->long_term = br_u(&b, 1);
    if (s->long_term) {
        n = br_ue(&b);
        if (n > 32) {
            return false;
        }
        s->num_lt_sps = n;
        for (i = 0; i < n && !b.err; i++) {
            br_skip(&b, s->log2_max_poc_lsb + 1);
        }
    }
    s->tmvp = br_u(&b, 1);
    s->strong_intra = br_u(&b, 1);
    s->valid = !b.err && s->log2_max_poc_lsb <= 16 && s->log2_ctb <= 6 &&
               s->width && s->height;
    return s->valid;
}

static bool hevc_pps_parse(HevcPps *s, const uint8_t *p, size_t len)
{
    BitReader b;
    unsigned i, cols, rows;

    br_init(&b, p, len);
    memset(s, 0, sizeof(*s));
    s->id = br_ue(&b);
    br_ue(&b);
    s->dependent_slices = br_u(&b, 1);
    s->output_flag = br_u(&b, 1);
    s->extra_bits = br_u(&b, 3);
    s->sign_hiding = br_u(&b, 1);
    s->cabac_init = br_u(&b, 1);
    s->num_ref_l0 = br_ue(&b) + 1;
    br_ue(&b);
    s->init_qp = 26 + br_se(&b);
    s->constrained_intra = br_u(&b, 1);
    s->transform_skip = br_u(&b, 1);
    s->cu_qp_delta = br_u(&b, 1);
    if (s->cu_qp_delta) {
        s->cu_qp_delta_depth = br_ue(&b);
    }
    s->cb_qp_offset = br_se(&b);
    s->cr_qp_offset = br_se(&b);
    s->slice_chroma_qp = br_u(&b, 1);
    s->weighted_pred = br_u(&b, 1);
    s->weighted_bipred = br_u(&b, 1);
    s->transquant_bypass = br_u(&b, 1);
    s->tiles = br_u(&b, 1);
    s->entropy_sync = br_u(&b, 1);
    if (s->tiles) {
        cols = br_ue(&b) + 1;
        rows = br_ue(&b) + 1;
        if (cols > HEVC_MAX_TILE_COLS || rows > 22) {
            return false;
        }
        s->tile_cols = cols;
        s->tile_rows = rows;
        s->tiles_uniform = br_u(&b, 1);
        if (!s->tiles_uniform) {
            for (i = 0; i + 1 < cols && !b.err; i++) {
                s->tile_col_w[i] = br_ue(&b) + 1;
            }
            for (i = 0; i + 1 < rows && !b.err; i++) {
                br_ue(&b);
            }
        }
        s->lf_across_tiles = br_u(&b, 1);
    }
    s->lf_across_slices = br_u(&b, 1);
    if (br_u(&b, 1)) {                  /* deblocking control */
        s->deblocking_override = br_u(&b, 1);
        s->deblocking_disabled = br_u(&b, 1);
        if (!s->deblocking_disabled) {
            s->beta = br_se(&b);
            s->tc = br_se(&b);
        }
    }
    s->scaling = br_u(&b, 1);
    s->lists_mod = br_u(&b, 1);
    s->log2_merge_level = br_ue(&b) + 2;
    s->slice_ext = br_u(&b, 1);
    s->valid = !b.err && !s->scaling;
    return s->valid;
}

/* a slice segment header, from the RBSP after the NAL header */
static bool hevc_slice_parse(HevcSlice *sl, const HevcSps *sps,
                             const HevcPps *pps, unsigned nal_type,
                             const uint8_t *p, size_t len)
{
    unsigned ctbs, i, n;
    bool first;
    BitReader b;

    br_init(&b, p, len);
    memset(sl, 0, sizeof(*sl));
    sl->nal_type = nal_type;
    ctbs = DIV_ROUND_UP(sps->width, 1u << sps->log2_ctb) *
           DIV_ROUND_UP(sps->height, 1u << sps->log2_ctb);
    first = br_u(&b, 1);
    if (nal_type >= 16 && nal_type <= 23) {
        sl->no_output_prior = br_u(&b, 1);
    }
    sl->pps_id = br_ue(&b);
    if (sl->pps_id != pps->id) {
        return false;                   /* not the PPS we hold */
    }
    if (!first) {
        if (pps->dependent_slices && br_u(&b, 1)) {
            return false;               /* a dependent slice segment */
        }
        sl->address = br_u(&b, ceil_log2(ctbs));
        if (!sl->address || sl->address >= ctbs) {
            return false;
        }
    }
    br_skip(&b, pps->extra_bits);
    sl->slice_type = br_ue(&b);
    if (sl->slice_type != HEVC_P && sl->slice_type != HEVC_I) {
        return false;
    }
    if (pps->output_flag) {
        br_skip(&b, 1);
    }
    if (sps->separate_planes) {
        br_skip(&b, 2);
    }
    if (nal_type != 19 && nal_type != 20) {
        sl->poc_lsb = br_u(&b, sps->log2_max_poc_lsb);
        sl->rps_from_sps = br_u(&b, 1);
        if (!sl->rps_from_sps) {
            if (hevc_rps_parse(&b, sps->num_rps, sps->num_rps,
                               sps->rps_count) < 0) {
                return false;
            }
        } else if (sps->num_rps > 1) {
            sl->rps_idx = br_u(&b, ceil_log2(sps->num_rps));
        }
        sl->lt_bit = b.pos;
        if (sps->long_term) {
            unsigned nsps = 0, npics;

            if (sps->num_lt_sps) {
                nsps = br_ue(&b);
            }
            npics = br_ue(&b);
            if (nsps > sps->num_lt_sps || npics > 16) {
                return false;
            }
            for (i = 0; i < nsps + npics && !b.err; i++) {
                if (i < nsps) {
                    br_skip(&b, ceil_log2(sps->num_lt_sps));
                } else {
                    br_skip(&b, sps->log2_max_poc_lsb + 1);
                }
                if (br_u(&b, 1)) {      /* delta_poc_msb_present_flag */
                    br_ue(&b);
                }
            }
        }
        sl->lt_end = b.pos;
        if (sps->tmvp) {
            sl->tmvp = br_u(&b, 1);
        }
    }
    if (sps->sao) {
        sl->sao_luma = br_u(&b, 1);
        if (sps->chroma_format) {
            sl->sao_chroma = br_u(&b, 1);
        }
    }
    if (sl->slice_type == HEVC_P) {
        sl->num_ref = pps->num_ref_l0;
        if (br_u(&b, 1)) {
            sl->num_ref = br_ue(&b) + 1;
        }
        if (pps->lists_mod || pps->weighted_pred) {
            return false;
        }
        if (pps->cabac_init) {
            sl->cabac_init = br_u(&b, 1);
        }
        if (sl->tmvp && sl->num_ref > 1) {
            br_ue(&b);
        }
        sl->max_merge = 5 - br_ue(&b);
    }
    sl->qp = pps->init_qp + br_se(&b);
    if (pps->slice_chroma_qp) {
        sl->cb_qp_offset = br_se(&b);
        sl->cr_qp_offset = br_se(&b);
    }
    sl->deblocking_disabled = pps->deblocking_disabled;
    sl->beta = pps->beta;
    sl->tc = pps->tc;
    if (pps->deblocking_override && br_u(&b, 1)) {
        sl->deblocking_disabled = br_u(&b, 1);
        if (!sl->deblocking_disabled) {
            sl->beta = br_se(&b);
            sl->tc = br_se(&b);
        }
    }
    if (pps->lf_across_slices &&
        (sl->sao_luma || sl->sao_chroma || !sl->deblocking_disabled)) {
        br_skip(&b, 1);
    }
    if (pps->tiles || pps->entropy_sync) {
        n = br_ue(&b);
        if (n) {
            i = br_ue(&b) + 1;
            br_skip(&b, (size_t)n * i);
        }
    }
    if (pps->slice_ext) {
        br_skip(&b, (size_t)br_ue(&b) * 8);
    }
    if (!br_u(&b, 1)) {                 /* byte_alignment() */
        return false;
    }
    sl->data_bit = ROUND_UP(b.pos, 8);
    return !b.err && ctbs && sl->data_bit <= len * 8;
}

/* ---- the streams ---- */

#define H26X_MAX_SLICES     8
#define H26X_POOL           3           /* whole-picture encoders a stream */
#define H26X_HIST           64          /* pictures remembered since the IDR */
#define H26X_HIST_SAMPLES   (24u << 20) /* their sources kept, luma samples */
#define H26X_REPLAY_SAMPLES (8u << 20)  /* a rebuild codes at most these */
#define H26X_FBS            8           /* frame buffers followed */

/*
 * A picture since the IDR, for the reference it can be: its own reference
 * (the picture before it in its chain) and frame buffer, and -- in a
 * stream whose pictures may refer to other than the picture before
 * (temporal layers, long-term references) -- its source and QP, to code
 * the chain again.
 */
typedef struct {
    int32_t id;                 /* picture number since the IDR, -1 free */
    int32_t parent;             /* the picture it refers to, -1 the IDR */
    int qp;
    uint8_t *y, *uv;            /* the source; NULL when not kept */
} H26xNode;

typedef struct {
    uint32_t key;               /* BSDMA list address: one per encoder */
    bool used;
    bool h264;
    bool broken;                /* not encoding until the next IDR */
    bool tiled;                 /* intra, an encoder per tile column / row */
    bool rows;                  /* ... per H.265 slice of whole CTB rows */
    bool rows_ok;               /* every slice at least a CTB tall (x265) */
    bool wpp;                   /* H.265, a slice a CTB row: x265's slices */
    unsigned nslices;
    bool keep;                  /* keep the pictures' sources (rebuilds) */
    bool no_tmvp;               /* H.265: no temporal MV prediction */
    int db_idc, db_alpha, db_beta;  /* H.264: the IDR's deblocking */
    /*
     * Not tiled: enc[k] (k < nenc) is a whole-picture encoder whose last
     * reference picture is at[k] (-1 none), used last at use[k].  Its
     * slice data refers to that picture.
     */
    int32_t at[H26X_POOL];
    uint32_t use[H26X_POOL];
    uint32_t uses;
    int32_t next_id;            /* the next picture's number */
    H26xNode hist[H26X_HIST];   /* by id % H26X_HIST */
    struct {
        uint32_t addr;          /* the reconstruction's luma address */
        int32_t id;             /* the picture there */
    } fb[H26X_FBS];
    GByteArray *seq;            /* the driver's parameter sets, as written */
    AvcSps asps;                /* the driver's parameter sets */
    AvcPps apps;
    HevcSps hsps;
    HevcPps hpps;
    AvcSps easps;               /* the encoder's */
    AvcPps eapps;
    HevcSps ehsps[H26X_MAX_SLICES];
    HevcPps ehpps[H26X_MAX_SLICES];
    unsigned nenc;              /* encoders: 1, or one per tile column */
    void *enc[H26X_MAX_SLICES];
    void *param[H26X_MAX_SLICES];   /* x265's, for its pictures */
    unsigned slice_mbs;         /* H.264: MBs a slice, 0 for one a picture */
    unsigned col_x[H26X_MAX_SLICES];    /* each encoder's columns */
    unsigned col_w[H26X_MAX_SLICES];
    unsigned row_y[H26X_MAX_SLICES];    /* ... and rows */
    unsigned row_h[H26X_MAX_SLICES];
    uint64_t pts[H26X_MAX_SLICES];
    unsigned w, h;              /* the coded size */
} H26xStream;

struct NvtH26x {
    H26xStream st[H26X_STREAMS];
    bool rec_flag;              /* PIC_CFG bit 4: the picture is a reference */
    bool sce_standin;           /* an SCE source is the nvt-sce.h stand-in */
    bool no_rebuild;            /* code intra rather than rebuild */
    bool osd;                   /* blend the OSD windows and masks in */
    bool fast;                  /* venc-fast: P pictures filler slices */
    unsigned victim;
    unsigned gen;               /* bumped by a reset, voiding a running job */
    bool busy;                  /* a job is with the worker */
    bool reset_pending;         /* drop the streams when it is back */
    bool dying;                 /* free everything when it is back */
    struct H26xWork *queued;    /* a picture started meanwhile */
};

static void enc_close(H26xStream *st, unsigned i)
{
    if (st->enc[i]) {
#ifdef NVT_H26X_X264
        if (st->h264) {
            x264_encoder_close(st->enc[i]);
        }
#endif
#ifdef NVT_H26X_X265
        if (!st->h264) {
            x265_encoder_close(st->enc[i]);
        }
#endif
        st->enc[i] = NULL;
    }
#ifdef NVT_H26X_X265
    if (st->param[i]) {
        x265_param_free(st->param[i]);
        st->param[i] = NULL;
    }
#endif
    st->pts[i] = 0;
    if (i < H26X_POOL) {
        st->at[i] = -1;
    }
}

/* forget the pictures since the IDR */
static void hist_clear(H26xStream *st)
{
    unsigned i;

    for (i = 0; i < H26X_HIST; i++) {
        g_free(st->hist[i].y);
        g_free(st->hist[i].uv);
        st->hist[i] = (H26xNode) { .id = -1, .parent = -1 };
    }
    memset(st->fb, 0, sizeof(st->fb));
    for (i = 0; i < H26X_FBS; i++) {
        st->fb[i].id = -1;
    }
    st->next_id = 0;
}

static void stream_close(H26xStream *st)
{
    unsigned i;

    for (i = 0; i < H26X_MAX_SLICES; i++) {
        enc_close(st, i);
    }
    st->nenc = 0;
}

static void stream_drop(H26xStream *st)
{
    stream_close(st);
    hist_clear(st);
    if (st->seq) {
        g_byte_array_free(st->seq, true);
    }
    memset(st, 0, sizeof(*st));
    hist_clear(st);
}

bool nvt_h26x_codes(bool h264)
{
#ifdef NVT_H26X_X264
    if (h264) {
        return true;
    }
#endif
#ifdef NVT_H26X_X265
    if (!h264) {
        return true;
    }
#endif
    return false;
}

NvtH26x *nvt_h26x_new(void)
{
    return g_new0(NvtH26x, 1);
}

void nvt_h26x_set_rec_flag(NvtH26x *h, bool on)
{
    h->rec_flag = on;
}

void nvt_h26x_set_sce_standin(NvtH26x *h, bool on)
{
    h->sce_standin = on;
}

void nvt_h26x_set_osd(NvtH26x *h, bool on)
{
    h->osd = on;
}

void nvt_h26x_set_rebuild(NvtH26x *h, bool on)
{
    h->no_rebuild = !on;
}

void nvt_h26x_set_fast(NvtH26x *h, bool on)
{
    h->fast = on;
}

static void drop_streams(NvtH26x *h)
{
    unsigned i;

    for (i = 0; i < H26X_STREAMS; i++) {
        stream_drop(&h->st[i]);
    }
}

static void work_free(struct H26xWork *wk);

void nvt_h26x_reset(NvtH26x *h)
{
    h->gen++;
    if (h->queued) {
        work_free(h->queued);
        h->queued = NULL;
    }
    if (h->busy) {
        h->reset_pending = true;        /* the worker has a stream */
    } else {
        drop_streams(h);
    }
}

void nvt_h26x_free(NvtH26x *h)
{
    if (!h) {
        return;
    }
    if (h->queued) {
        work_free(h->queued);
        h->queued = NULL;
    }
    if (h->busy) {
        h->gen++;
        h->dying = true;                /* freed when the job is back */
        return;
    }
    drop_streams(h);
    g_free(h);
}

static H26xStream *stream_get(NvtH26x *h, uint32_t key, bool h264)
{
    H26xStream *st;
    unsigned i;

    for (i = 0; i < H26X_STREAMS; i++) {
        if (h->st[i].used && h->st[i].key == key) {
            st = &h->st[i];
            if (st->h264 != h264) {
                stream_drop(st);
                break;
            }
            return st;
        }
    }
    for (i = 0; i < H26X_STREAMS; i++) {
        if (!h->st[i].used) {
            break;
        }
    }
    if (i == H26X_STREAMS) {
        i = h->victim++ % H26X_STREAMS;
    }
    st = &h->st[i];
    stream_drop(st);
    st->used = true;
    st->key = key;
    st->h264 = h264;
    st->broken = true;
    return st;
}

/* the main loop and the worker both report these */
static void unimp_once(const char *why)
{
    static GMutex lock;
    static GHashTable *seen;

    g_mutex_lock(&lock);
    if (!seen) {
        seen = g_hash_table_new(g_str_hash, g_str_equal);
    }
    if (!g_hash_table_contains(seen, why)) {
        g_hash_table_add(seen, (gpointer)why);
        qemu_log_mask(LOG_UNIMP, "nvt-h26x: %s; filler slices instead\n", why);
    }
    g_mutex_unlock(&lock);
}

/* ---- the encoders ---- */

typedef struct {
    const uint8_t *y, *uv;      /* NV12, Cb first, w bytes a line */
    unsigned w, h;
    bool idr;
    bool nonref;                /* nothing refers to it (x264: invalidated) */
    int qp;
} H26xPicture;

#ifdef NVT_H26X_X264
/*
 * Encoder k.  One reference (the last valid one), a DPB of two: a
 * picture nothing refers to is invalidated once coded, so the encoder's
 * reference stays the picture before it.
 */
static bool enc264_open(H26xStream *st, unsigned k)
{
    x264_param_t p;

    if (x264_param_default_preset(&p, "ultrafast", "zerolatency") < 0) {
        return false;
    }
    p.i_log_level = X264_LOG_NONE;
    p.i_width = st->w;
    p.i_height = st->h;
    p.i_csp = X264_CSP_NV12;
    p.i_threads = 1;
    p.b_sliced_threads = 0;
    p.i_slice_max_mbs = st->slice_mbs;  /* the driver's rows of MBs */
    p.i_lookahead_threads = 1;
    p.i_sync_lookahead = 0;
    p.rc.i_lookahead = 0;
    p.i_bframe = 0;
    p.i_frame_reference = 1;
    p.i_dpb_size = 2;
    p.i_keyint_max = X264_KEYINT_MAX_INFINITE;
    p.i_scenecut_threshold = 0;
    p.b_intra_refresh = 0;
    p.b_cabac = st->apps.cabac;
    p.analyse.b_transform_8x8 = st->apps.transform_8x8;
    p.analyse.i_weighted_pred = X264_WEIGHTP_NONE;
    p.analyse.b_psy = 0;
    p.analyse.i_chroma_qp_offset = st->apps.chroma_qp_offset;
    p.b_deblocking_filter = st->db_idc != 1;
    p.i_deblocking_filter_alphac0 = st->db_alpha;
    p.i_deblocking_filter_beta = st->db_beta;
    /*
     * The QP is forced each picture.  Not with constant QP: x264 clamps
     * that to the range its I / P / B offsets span around the constant.
     */
    p.rc.i_rc_method = X264_RC_CRF;
    p.rc.f_rf_constant = 26;
    p.rc.i_qp_min = 0;
    p.rc.i_qp_max = 51;
    p.rc.i_aq_mode = X264_AQ_NONE;
    p.rc.b_mb_tree = 0;
    p.b_repeat_headers = 0;
    p.b_annexb = 1;
    p.b_vfr_input = 0;
    p.i_fps_num = 30;
    p.i_fps_den = 1;
    if (x264_param_apply_profile(&p, st->asps.profile >= 100 ? "high" :
                                 st->asps.profile == 77 ? "main" :
                                 "baseline") < 0) {
        return false;
    }
    st->enc[k] = x264_encoder_open(&p);
    st->pts[k] = 0;
    return st->enc[k];
}

/* the encoder's parameter sets against the driver's */
static bool enc264_matches(H26xStream *st, unsigned k)
{
    x264_nal_t *nal;
    int n, i;
    AvcSps *sps = &st->easps;
    AvcPps *pps = &st->eapps;

    memset(sps, 0, sizeof(*sps));
    memset(pps, 0, sizeof(*pps));
    if (x264_encoder_headers(st->enc[k], &nal, &n) < 0) {
        return false;
    }
    for (i = 0; i < n; i++) {
        const uint8_t *q = nal[i].p_payload;
        size_t len = nal[i].i_payload, s, e, pos = 0;
        g_autoptr(GByteArray) rbsp = NULL;

        if (!nal_next(q, len, &pos, &s, &e) || e - s < 2) {
            continue;
        }
        rbsp = nal_rbsp(q + s + 1, e - s - 1);
        if (nal[i].i_type == NAL_SPS) {
            avc_sps_parse(sps, rbsp->data, rbsp->len);
        } else if (nal[i].i_type == NAL_PPS) {
            avc_pps_parse(pps, rbsp->data, rbsp->len);
        }
    }
    return sps->valid && pps->valid &&
           sps->chroma_format == st->asps.chroma_format &&
           sps->depth_luma == st->asps.depth_luma &&
           sps->depth_chroma == st->asps.depth_chroma &&
           sps->frame_mbs_only && st->asps.frame_mbs_only &&
           sps->mb_w == st->asps.mb_w && sps->mb_h == st->asps.mb_h &&
           pps->cabac == st->apps.cabac &&
           pps->transform_8x8 == st->apps.transform_8x8 &&
           pps->constrained_intra == st->apps.constrained_intra &&
           pps->chroma_qp_offset == st->apps.chroma_qp_offset &&
           pps->chroma_qp_offset2 == st->apps.chroma_qp_offset2 &&
           !pps->weighted_pred && !st->apps.weighted_pred;
}

static GByteArray *enc264_picture(H26xStream *st, unsigned k,
                                  const H26xPicture *pic)
{
    x264_picture_t in, out;
    x264_nal_t *nal;
    int n, i;
    GByteArray *a = NULL;

    x264_picture_init(&in);
    in.img.i_csp = X264_CSP_NV12;
    in.img.i_plane = 2;
    in.img.plane[0] = (uint8_t *)pic->y;
    in.img.plane[1] = (uint8_t *)pic->uv;
    in.img.i_stride[0] = pic->w;
    in.img.i_stride[1] = pic->w;
    in.i_type = pic->idr ? X264_TYPE_IDR : X264_TYPE_P;
    in.i_qpplus1 = pic->qp + 1;
    in.i_pts = st->pts[k]++;
    if (x264_encoder_encode(st->enc[k], &nal, &n, &in, &out) <= 0) {
        return NULL;
    }
    if (pic->nonref &&
        x264_encoder_invalidate_reference(st->enc[k], in.i_pts) < 0) {
        return NULL;
    }
    /* the picture's slices, in order, each with its start code */
    for (i = 0; i < n; i++) {
        if (nal[i].i_type == NAL_SLICE || nal[i].i_type == NAL_SLICE_IDR) {
            if (!a) {
                a = g_byte_array_new();
            }
            g_byte_array_append(a, nal[i].p_payload, nal[i].i_payload);
        }
    }
    return a;
}
#endif

#ifdef NVT_H26X_X265
/* encoder k, for a picture of w x h pixels */
static bool enc265_open(H26xStream *st, unsigned k, unsigned w, unsigned h)
{
    x265_param *p = x265_param_alloc();
    bool ok = false;

    if (!p || x265_param_default_preset(p, "ultrafast", "zerolatency") < 0) {
        goto out;
    }
    p->logLevel = X265_LOG_NONE;
    p->sourceWidth = w;
    p->sourceHeight = h;
    p->internalCsp = X265_CSP_I420;
    p->fpsNum = 30;
    p->fpsDenom = 1;
    p->frameNumThreads = 1;
    /*
     * A slice a CTB row (see hevc_slices_rows): x265's own slices, which
     * it makes only with wavefronts, which need a thread pool (one
     * thread).  x265 then holds a picture back until the next comes:
     * enc265_picture flushes each out.
     */
    p->bEnableWavefront = st->wpp;
    if (st->wpp && x265_param_parse(p, "pools", "1") < 0) {
        goto out;
    }
    p->lookaheadDepth = 0;
    p->bframes = 0;
    p->maxNumReferences = 1;
    p->maxSlices = st->wpp ? st->nslices : 1;
    p->keyframeMax = INT_MAX;
    p->keyframeMin = 1;
    p->scenecutThreshold = 0;
    p->bOpenGOP = 0;
    p->bRepeatHeaders = 0;
    p->bAnnexB = 1;
    p->bEmitInfoSEI = 0;
    p->bEmitHRDSEI = 0;
    p->decodedPictureHashSEI = 0;
    p->bEnableAccessUnitDelimiters = 0;
    p->maxCUSize = 1u << st->hsps.log2_ctb;
    p->minCUSize = 1u << st->hsps.log2_min_cb;
    p->maxTUSize = 1u << st->hsps.log2_max_tb;
    p->tuQTMaxIntraDepth = st->hsps.depth_intra + 1;
    p->tuQTMaxInterDepth = st->hsps.depth_inter + 1;
    p->bEnableAMP = st->hsps.amp;
    p->bEnableRectInter = st->hsps.amp;
    p->bEnableSignHiding = st->hpps.sign_hiding;
    p->bEnableTransformSkip = st->hpps.transform_skip;
    p->bEnableConstrainedIntra = st->hpps.constrained_intra;
    p->bEnableStrongIntraSmoothing = st->hsps.strong_intra;
    /*
     * A stream whose pictures refer to other than the picture before: no
     * temporal MV prediction, whose scaling follows the POCs x265 does
     * not have.
     */
    /*
     * x265's slices: the driver does not filter across them, which x265
     * does not follow -- neither deblocking nor SAO, the headers say so
     */
    p->bEnableSAO = st->hsps.sao && !st->wpp;
    p->bEnableTemporalMvp = st->hsps.tmvp && !st->no_tmvp;
    p->bEnableWeightedPred = 0;
    p->bEnableLoopFilter = !st->hpps.deblocking_disabled && !st->wpp;
    p->deblockingFilterBetaOffset = st->hpps.beta;
    p->deblockingFilterTCOffset = st->hpps.tc;
    p->cbQpOffset = st->hpps.cb_qp_offset;
    p->crQpOffset = st->hpps.cr_qp_offset;
    p->bLossless = 0;
    p->bCULossless = 0;
    /*
     * cu_qp_delta: x265 signals it only with adaptive quantisation on,
     * which constant QP turns off; CRF with a forced QP each picture
     * keeps it, the picture still at the forced QP.
     */
    p->rc.rateControlMode = X265_RC_CRF;
    p->rc.rfConstant = 26;
    p->rc.cuTree = 0;
    if (st->hpps.cu_qp_delta) {
        p->rc.aqMode = X265_AQ_VARIANCE;
        p->rc.aqStrength = 0.1;
        p->rc.qgSize = p->maxCUSize >> st->hpps.cu_qp_delta_depth;
    } else {
        p->rc.aqMode = X265_AQ_NONE;
    }
    st->enc[k] = x265_encoder_open(p);
    st->pts[k] = 0;
    ok = st->enc[k];
    if (ok && st->wpp) {
        /* without its thread pool x265 drops wavefronts, and the slices */
        x265_param q;

        x265_encoder_parameters(st->enc[k], &q);
        ok = q.bEnableWavefront && q.maxSlices == st->nslices;
    }
out:
    if (ok) {
        st->param[k] = p;
    } else if (p) {
        x265_param_free(p);
    }
    return ok;
}

/* encoder k's parameter sets against the driver's, for w x h pixels */
static bool enc265_matches(H26xStream *st, unsigned k, unsigned w,
                           unsigned h)
{
    const HevcSps *d = &st->hsps, *sps = &st->ehsps[k];
    const HevcPps *q = &st->hpps, *pps = &st->ehpps[k];
    x265_nal *nal;
    uint32_t n, i;

    memset(&st->ehsps[k], 0, sizeof(st->ehsps[k]));
    memset(&st->ehpps[k], 0, sizeof(st->ehpps[k]));
    if (x265_encoder_headers(st->enc[k], &nal, &n) < 0) {
        return false;
    }
    for (i = 0; i < n; i++) {
        size_t s, e, pos = 0;
        g_autoptr(GByteArray) rbsp = NULL;

        if (!nal_next(nal[i].payload, nal[i].sizeBytes, &pos, &s, &e) ||
            e - s < 3) {
            continue;
        }
        rbsp = nal_rbsp(nal[i].payload + s + 2, e - s - 2);
        if (nal[i].type == NAL_UNIT_SPS) {
            hevc_sps_parse(&st->ehsps[k], rbsp->data, rbsp->len);
        } else if (nal[i].type == NAL_UNIT_PPS) {
            hevc_pps_parse(&st->ehpps[k], rbsp->data, rbsp->len);
        }
    }
    return sps->valid && pps->valid &&
           sps->chroma_format == d->chroma_format &&
           sps->width == w && sps->height == h &&
           sps->depth_luma == d->depth_luma &&
           sps->depth_chroma == d->depth_chroma &&
           sps->log2_min_cb == d->log2_min_cb && sps->log2_ctb == d->log2_ctb &&
           sps->log2_min_tb == d->log2_min_tb &&
           sps->log2_max_tb == d->log2_max_tb &&
           sps->depth_inter == d->depth_inter &&
           sps->depth_intra == d->depth_intra &&
           sps->amp == d->amp && sps->strong_intra == d->strong_intra &&
           (!sps->sao || d->sao) && (!sps->tmvp || d->tmvp) &&
           pps->sign_hiding == q->sign_hiding &&
           pps->constrained_intra == q->constrained_intra &&
           pps->transform_skip == q->transform_skip &&
           pps->cu_qp_delta == q->cu_qp_delta &&
           (!q->cu_qp_delta ||
            pps->cu_qp_delta_depth == q->cu_qp_delta_depth) &&
           pps->cb_qp_offset == q->cb_qp_offset &&
           pps->cr_qp_offset == q->cr_qp_offset &&
           pps->transquant_bypass == q->transquant_bypass &&
           !pps->tiles &&
           (pps->entropy_sync == q->entropy_sync ||
            (st->wpp && !q->entropy_sync)) &&
           !pps->weighted_pred && !q->weighted_pred &&
           pps->log2_merge_level == q->log2_merge_level &&
           !q->lists_mod;
}

static GByteArray *enc265_picture(H26xStream *st, unsigned k,
                                  const H26xPicture *pic)
{
    x265_picture *in = x265_picture_alloc();
    x265_nal *nal;
    uint32_t n = 0, i;
    int r;
    unsigned cw = pic->w / 2, ch = pic->h / 2, x, y;
    g_autofree uint8_t *u = g_malloc(cw * ch), *v = g_malloc(cw * ch);
    GByteArray *a = NULL;

    x265_picture_init(st->param[k], in);
    for (y = 0; y < ch; y++) {
        for (x = 0; x < cw; x++) {
            u[y * cw + x] = pic->uv[y * pic->w + 2 * x];
            v[y * cw + x] = pic->uv[y * pic->w + 2 * x + 1];
        }
    }
    in->colorSpace = X265_CSP_I420;
    in->bitDepth = 8;
    in->planes[0] = (void *)pic->y;
    in->planes[1] = u;
    in->planes[2] = v;
    in->stride[0] = pic->w;
    in->stride[1] = cw;
    in->stride[2] = cw;
    in->sliceType = pic->idr ? X265_TYPE_IDR : X265_TYPE_P;
    in->forceqp = pic->qp + 1;
    in->pts = st->pts[k]++;
    r = x265_encoder_encode(st->enc[k], &nal, &n, in, NULL);
    if (!r && st->wpp) {
        r = x265_encoder_encode(st->enc[k], &nal, &n, NULL, NULL);
    }
    if (r > 0) {
        /* the picture's slices, in order, each with its start code */
        for (i = 0; i < n; i++) {
            if (nal[i].type < 32) {
                if (!a) {
                    a = g_byte_array_new();
                }
                g_byte_array_append(a, nal[i].payload, nal[i].sizeBytes);
            }
        }
    }
    x265_picture_free(in);
    return a;
}
#endif

/* ---- a picture ---- */

typedef struct {
    GByteArray *seq;            /* the sequence header, IDR only */
    GByteArray *slice[H26X_MAX_SLICES]; /* slice NAL headers, no start code */
    unsigned n;
    bool idr;
} H26xJob;

static bool nal_is_slice(bool h264, uint8_t nh)
{
    return h264 ? (nh & 0x1F) == 1 || (nh & 0x1F) == 5 : (nh >> 1) < 32;
}

/*
 * The driver's headers for a picture: an entry for each slice (H.265: and
 * one 1-byte extra), the sequence header in front of the first on an IDR.
 */
static bool job_read(const uint32_t *regs, bool h264, H26xJob *job)
{
    uint32_t list = R(H26X_BSDMA), cnt, addr, len, i;
    size_t pos, s, e, first;

    memset(job, 0, sizeof(*job));
    if (!list) {
        return false;
    }
    cnt = ldl_le_phys(&address_space_memory, list);
    job->n = h264 ? cnt : cnt - 1;
    if (!cnt || !job->n || job->n > H26X_MAX_SLICES) {
        return false;
    }
    for (i = 0; i < job->n; i++) {
        g_autofree uint8_t *hdr = NULL;

        addr = ldl_le_phys(&address_space_memory, list + 4 + 8 * i);
        len = ldl_le_phys(&address_space_memory, list + 8 + 8 * i) &
              0x0FFFFFFF;
        if (!addr || len < 6 || len > H26X_MAX_HDR) {
            return false;
        }
        hdr = g_malloc(len);
        if (dma_memory_read(&address_space_memory, addr, hdr, len,
                            MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
            return false;
        }
        /* parameter sets (first entry, IDR) up to the slice NAL */
        pos = 0;
        first = 0;
        while (nal_next(hdr, len, &pos, &s, &e)) {
            if (nal_is_slice(h264, hdr[s])) {
                first = s;
                break;
            }
        }
        if (!first || first + (h264 ? 1 : 2) >= len) {
            return false;
        }
        if (i == 0) {
            uint8_t t = h264 ? hdr[first] & 0x1F : (hdr[first] >> 1) & 0x3F;

            job->idr = h264 ? t == 5 : t == 19 || t == 20;
            /* the start code's first byte: three or four bytes before */
            s = first - 3 - (first >= 4 && !hdr[first - 4]);
            if (s) {
                job->seq = g_byte_array_new();
                g_byte_array_append(job->seq, hdr, s);
            }
        }
        job->slice[i] = g_byte_array_new();
        g_byte_array_append(job->slice[i], hdr + first, len - first);
    }
    return true;
}

static void job_free(H26xJob *job)
{
    unsigned i;

    if (job->seq) {
        g_byte_array_free(job->seq, true);
    }
    for (i = 0; i < H26X_MAX_SLICES; i++) {
        if (job->slice[i]) {
            g_byte_array_free(job->slice[i], true);
        }
    }
}

/* the driver's parameter sets for a stream, from an IDR's header */
static bool stream_learn(H26xStream *st, const GByteArray *seq)
{
    size_t pos = 0, s, e;
    unsigned type;
    bool sps = false, pps = false;

    while (nal_next(seq->data, seq->len, &pos, &s, &e)) {
        g_autoptr(GByteArray) rbsp = NULL;

        if (st->h264) {
            type = seq->data[s] & 0x1F;
            rbsp = nal_rbsp(seq->data + s + 1, e - s - 1);
            if (type == 7) {
                sps = avc_sps_parse(&st->asps, rbsp->data, rbsp->len);
            } else if (type == 8) {
                pps = avc_pps_parse(&st->apps, rbsp->data, rbsp->len);
            }
        } else {
            type = (seq->data[s] >> 1) & 0x3F;
            if (e - s < 3) {
                continue;
            }
            rbsp = nal_rbsp(seq->data + s + 2, e - s - 2);
            if (type == 33) {
                sps = hevc_sps_parse(&st->hsps, rbsp->data, rbsp->len);
            } else if (type == 34) {
                pps = hevc_pps_parse(&st->hpps, rbsp->data, rbsp->len);
            }
        }
    }
    return sps && pps;
}

/* the driver's slice header i, parsed */
static bool job_avc_slice(const H26xStream *st, const H26xJob *job,
                          unsigned i, AvcSlice *sl, GByteArray **rbsp)
{
    const uint8_t *nh = job->slice[i]->data;

    *rbsp = nal_rbsp(nh + 1, job->slice[i]->len - 1);
    return avc_slice_parse(sl, &st->asps, &st->apps, (nh[0] >> 5) & 3,
                           nh[0] & 0x1F, (*rbsp)->data, (*rbsp)->len);
}

static bool job_hevc_slice(const H26xStream *st, const H26xJob *job,
                           unsigned i, HevcSlice *sl, GByteArray **rbsp)
{
    const uint8_t *nh = job->slice[i]->data;

    *rbsp = nal_rbsp(nh + 2, job->slice[i]->len - 2);
    return hevc_slice_parse(sl, &st->hsps, &st->hpps, (nh[0] >> 1) & 0x3F,
                            (*rbsp)->data, (*rbsp)->len);
}

/* the slice QP the driver's header i gives */
static bool job_qp(const H26xStream *st, const H26xJob *job, unsigned i,
                   int *qp)
{
    g_autoptr(GByteArray) drv = NULL;

    if (st->h264) {
        AvcSlice sl;

        if (!job_avc_slice(st, job, i, &sl, &drv)) {
            return false;
        }
        *qp = sl.qp;
    } else {
        HevcSlice sl;

        if (!job_hevc_slice(st, job, i, &sl, &drv)) {
            return false;
        }
        *qp = sl.qp;
    }
    return *qp >= 0 && *qp <= 51;
}

/*
 * A tiled H.265 picture the encoders can make: one row of tile columns,
 * a driver slice for each column, starting at its first CTB, and no loop
 * filter across them -- so each column decodes as a picture of its own
 * would, and an intra-coded column from an encoder of that width fits.
 * Sets the stream's columns.
 */
static bool hevc_tiles_fit(H26xStream *st, const H26xJob *job)
{
    const HevcPps *pps = &st->hpps;
    unsigned ctb = 1u << st->hsps.log2_ctb;
    unsigned wctbs = DIV_ROUND_UP(st->hsps.width, ctb), x = 0, i;
    g_autoptr(GByteArray) drv = NULL;
    HevcSlice sl;

    if (pps->tile_rows != 1 || pps->tile_cols != job->n ||
        pps->tile_cols > H26X_MAX_SLICES || pps->lf_across_tiles ||
        pps->lf_across_slices || pps->entropy_sync) {
        return false;
    }
    for (i = 0; i < pps->tile_cols; i++) {
        unsigned w = pps->tiles_uniform ?
                     (i + 1) * wctbs / pps->tile_cols -
                     i * wctbs / pps->tile_cols :
                     i + 1 < pps->tile_cols ? pps->tile_col_w[i] :
                     wctbs - x;

        if (!w || x + w > wctbs) {
            return false;
        }
        if (!job_hevc_slice(st, job, i, &sl, &drv) || sl.address != x) {
            return false;
        }
        g_byte_array_free(g_steal_pointer(&drv), true);
        st->col_x[i] = x * ctb;
        st->col_w[i] = MIN(w * ctb, st->hsps.width - x * ctb);
        st->row_y[i] = 0;
        st->row_h[i] = st->hsps.height;
        if (st->col_w[i] & 15) {
            return false;
        }
        x += w;
    }
    return x == wctbs;
}

/* each of a tiled picture's slices starts at its own column */
static bool hevc_tiles_addressed(const H26xStream *st, const H26xJob *job)
{
    unsigned ctb = 1u << st->hsps.log2_ctb, i;
    g_autoptr(GByteArray) drv = NULL;
    HevcSlice sl;

    unsigned wctbs = DIV_ROUND_UP(st->hsps.width, ctb);

    if (job->n != st->nenc) {
        return false;
    }
    for (i = 0; i < job->n; i++) {
        if (!job_hevc_slice(st, job, i, &sl, &drv) ||
            sl.address != st->row_y[i] / ctb * wctbs + st->col_x[i] / ctb) {
            return false;
        }
        g_byte_array_free(g_steal_pointer(&drv), true);
    }
    return true;
}

/*
 * An H.264 picture's slices: the same number of MBs each but the last,
 * as x264 makes them with slice_max_mbs (the driver's slices of whole MB
 * rows are).  The MBs a slice, 0 for one slice; -1 for another layout.
 */
static int avc_slice_mbs(const H26xStream *st, const H26xJob *job)
{
    unsigned total = st->asps.mb_w * st->asps.mb_h, n = 0, i;
    g_autoptr(GByteArray) drv = NULL;
    AvcSlice sl;

    for (i = 0; i < job->n; i++) {
        if (!job_avc_slice(st, job, i, &sl, &drv)) {
            return -1;
        }
        g_byte_array_free(g_steal_pointer(&drv), true);
        if (i == 1) {
            n = sl.first_mb;
        }
        if (sl.first_mb != i * n || (i && !n)) {
            return -1;
        }
    }
    return job->n == 1 ? 0 :
           (job->n - 1) * n < total && job->n * n >= total ? (int)n : -1;
}

/*
 * An H.265 picture of several slices without tiles the encoders can make:
 * each slice whole rows of CTBs (the driver's slice split), not filtered
 * across (loop_filter_across_slices off), no wavefronts.  Sets the
 * stream's rows and how they are coded:
 *  - wpp: a slice a CTB row (the last may be shorter): one x265's slices.
 *    x265 makes several slices only with wavefronts (entropy_coding_sync),
 *    which the driver's PPS lacks -- but in a slice of one row nothing of
 *    them shows: no row starts within a slice, so neither the CABAC
 *    synchronisation nor end_of_subset_one_bit happens, and x265's slice
 *    data, inter coded, decodes as the driver's PPS says.  x265's
 *    maxSlices cuts a row a slice when there are as many slices as rows.
 *    Without deblocking and SAO, which the driver's headers then switch
 *    off: x265 would filter across the slices, the driver does not.
 *  - else (rows_ok, every slice a CTB tall at least: x265's smallest
 *    picture) a slice decodes as a picture of its rows would -- intra
 *    prediction, CABAC, deblocking and SAO stop at its edges -- and,
 *    like a tile column, gets an x265 of its own, intra (inter
 *    prediction would reach across the slices).  Also the fallback when
 *    x265 has no thread pool for wavefronts.
 */
static bool hevc_slices_rows(H26xStream *st, const H26xJob *job)
{
    unsigned ctb = 1u << st->hsps.log2_ctb;
    unsigned wctbs = DIV_ROUND_UP(st->hsps.width, ctb);
    unsigned hctbs = DIV_ROUND_UP(st->hsps.height, ctb), i, y, next;
    g_autoptr(GByteArray) drv = NULL;
    HevcSlice sl;

    if (st->hpps.lf_across_slices || st->hpps.entropy_sync ||
        job->n > H26X_MAX_SLICES) {
        return false;
    }
    for (i = 0; i < job->n; i++) {
        if (!job_hevc_slice(st, job, i, &sl, &drv)) {
            return false;
        }
        g_byte_array_free(g_steal_pointer(&drv), true);
        if (sl.address % wctbs || (i == 0) != (sl.address == 0) ||
            (i && sl.address / wctbs <= st->row_y[i - 1] / ctb)) {
            return false;
        }
        st->col_x[i] = 0;
        st->col_w[i] = st->hsps.width;
        st->row_y[i] = sl.address / wctbs * ctb;
    }
    st->rows_ok = true;
    for (i = 0; i < job->n; i++) {
        y = st->row_y[i] / ctb;
        next = i + 1 < job->n ? st->row_y[i + 1] / ctb : hctbs;
        if (next <= y || next > hctbs) {
            return false;
        }
        st->row_h[i] = MIN(next * ctb, st->hsps.height) - y * ctb;
        if (st->row_h[i] & 15) {
            return false;
        }
        st->rows_ok &= st->row_h[i] >= ctb;
    }
    st->wpp = job->n == hctbs;
    return st->wpp || st->rows_ok;
}

/*
 * Encoder k (whole pictures) or tile column k's, opened and checked
 * against the driver's parameter sets.
 */
static bool enc_open(H26xStream *st, unsigned k)
{
    enc_close(st, k);
#ifdef NVT_H26X_X264
    if (st->h264) {
        if (!enc264_open(st, k)) {
            return false;
        }
        if (!enc264_matches(st, k)) {
            unimp_once("x264 cannot match the driver's H.264 parameter sets");
            enc_close(st, k);
            return false;
        }
        return true;
    }
#endif
#ifdef NVT_H26X_X265
    if (!st->h264) {
        unsigned w = st->tiled ? st->col_w[k] : st->w;
        unsigned h = st->tiled ? st->row_h[k] : st->h;

        if (!enc265_open(st, k, w, h)) {
            enc_close(st, k);
            return false;
        }
        if (!enc265_matches(st, k, w, h)) {
            unimp_once("x265 cannot match the driver's H.265 parameter sets");
            enc_close(st, k);
            return false;
        }
        return true;
    }
#endif
    unimp_once(st->h264 ? "built without x264" : "built without x265");
    return false;
}

/*
 * Set the stream's encoders up at an IDR, in the worker; false if they
 * cannot match the driver's stream.
 */
static bool stream_open(H26xStream *st, const H26xJob *job)
{
    unsigned k, n;

    stream_close(st);
    if (st->wpp && !enc_open(st, 0)) {
        /* no wavefronts here: a slice a picture of its own, if it can be */
        unimp_once("x265 without wavefronts: slices of a CTB row coded "
                   "intra, each on its own");
        st->wpp = false;
        if (!st->rows_ok) {
            return false;
        }
        st->rows = st->tiled = true;
    }
    if (st->wpp) {
        st->nenc = 1;
        return true;
    }
    n = st->tiled ? job->n : 1;
    for (k = 0; k < n; k++) {
        st->nenc = k + 1;
        if (!enc_open(st, k)) {
            stream_close(st);
            return false;
        }
    }
    return true;
}

/*
 * A rotated source (FUNC_CFG [10:9]: 1 a quarter turn counter-clockwise,
 * 2 clockwise): the plane of the picture, dw x dh samples of px bytes
 * (CbCr: pairs), olofs bytes a line, from the source's of dh x dw, slofs
 * bytes a line.
 */
static void rotate_plane(uint8_t *out, size_t olofs, const uint8_t *src,
                         size_t slofs, unsigned dw, unsigned dh, unsigned rot,
                         unsigned px)
{
    unsigned x, y, sx, sy, k;

    for (y = 0; y < dh; y++) {
        for (x = 0; x < dw; x++) {
            sx = rot == 2 ? y : dh - 1 - y;
            sy = rot == 2 ? dw - 1 - x : x;
            for (k = 0; k < px; k++) {
                out[y * olofs + x * px + k] = src[sy * slofs + sx * px + k];
            }
        }
    }
}

/*
 * The plain line an SCE line offset stands for: 4 pixels for every 3
 * bytes, rounded down to 32 (HDAL's SCE line is 3/4 of the width rounded
 * up to 32, then to 16: 720 for 960, 272 for 352).
 */
static unsigned sce_plain_line(unsigned lofs)
{
    return (lofs * 4 / 3) & ~31u;
}

/*
 * Row r of a source plane: n plain bytes, from the plain line or (sce)
 * from its nvt-sce.h stand-in of a pw-byte line
 */
static bool read_row(hwaddr a, uint8_t *row, unsigned n, bool sce,
                     unsigned pw, bool chroma)
{
    g_autofree uint8_t *pk = NULL, *pl = NULL;

    if (!sce) {
        return dma_memory_read(&address_space_memory, a, row, n,
                               MEMTXATTRS_UNSPECIFIED) == MEMTX_OK;
    }
    pk = g_malloc(nvt_sce_line(pw) + 2);
    pl = g_malloc(pw + 2);
    if (dma_memory_read(&address_space_memory, a, pk, nvt_sce_line(pw),
                        MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
        return false;
    }
    nvt_sce_unpack(pk, pw, pl, chroma);
    memcpy(row, pl, MIN(n, pw));
    return true;
}

/* the source picture, rotated as asked, padded to the coded size */
static bool read_source(const uint32_t *regs, unsigned w, unsigned h,
                        uint8_t *y, uint8_t *uv, bool standin)
{
    uint32_t size = R(H26X_SEQ_CFG), lofs = R(H26X_SRC_LOFS);
    uint32_t func = R(H26X_FUNC_CFG);
    unsigned dw = MIN(size & 0xFFFF, w), dh = MIN(size >> 16, h);
    unsigned ylofs = (lofs & 0xFFFF) * 4, clofs = (lofs >> 16) * 4, r, x;
    unsigned rot = (func & FUNC_SRC_ROTATE) >> 9;
    unsigned sw = rot ? dh : dw, sh = rot ? dw : dh;    /* the source's */
    bool swap = func & FUNC_SRC_CBCR_SWAP;
    hwaddr src_y = R(H26X_SRC_Y), src_c = R(H26X_SRC_C);
    g_autofree uint8_t *sy = NULL, *suv = NULL;

    bool sce_y = standin && (func & FUNC_SRC_SCE_Y);
    bool sce_c = standin && (func & FUNC_SRC_SCE_C);

    if (!standin && (func & FUNC_SRC_SCE_C)) {
        /* the plain chroma: as many plain lines down as compressed ones */
        unsigned yl = func & FUNC_SRC_SCE_Y ? sce_plain_line(ylofs) : ylofs;

        if (!ylofs || src_c < src_y) {
            return false;
        }
        src_c = src_y + (src_c - src_y) / ylofs * yl;
        clofs = sce_plain_line(clofs);
    }
    if (!standin && (func & FUNC_SRC_SCE_Y)) {
        ylofs = sce_plain_line(ylofs);
    }
    if (dw < 2 || dh < 2 || (rot && ((dw | dh) & 1)) ||
        ylofs < (sce_y ? nvt_sce_line(sw) : sw) ||
        clofs < (sce_c ? nvt_sce_line(sw) : sw)) {
        return false;
    }
    if (rot) {
        /* the source, then turned into the top left of the picture */
        sy = g_malloc((size_t)sw * sh);
        suv = g_malloc((size_t)sw * sh / 2);
        for (r = 0; r < sh; r++) {
            if (!read_row(src_y + (hwaddr)r * ylofs, sy + (size_t)r * sw, sw,
                          sce_y, sw, false)) {
                return false;
            }
        }
        for (r = 0; r < sh / 2; r++) {
            if (!read_row(src_c + (hwaddr)r * clofs, suv + (size_t)r * sw, sw,
                          sce_c, sw, true)) {
                return false;
            }
        }
        rotate_plane(y, w, sy, sw, dw, dh, rot, 1);
        rotate_plane(uv, w, suv, sw, dw / 2, dh / 2, rot, 2);
    }
    for (r = 0; r < h; r++) {
        uint8_t *row = y + (size_t)r * w;

        if (r < dh) {
            if (!rot && !read_row(src_y + (hwaddr)r * ylofs, row, dw, sce_y,
                                  dw, false)) {
                return false;
            }
        } else {
            memcpy(row, row - w, w);
        }
        memset(row + dw, row[dw - 1], w - dw);
    }
    for (r = 0; r < h / 2; r++) {
        uint8_t *row = uv + (size_t)r * w;

        if (r < (dh + 1) / 2) {
            if (!rot && !read_row(src_c + (hwaddr)r * clofs, row, dw & ~1u,
                                  sce_c, dw, true)) {
                return false;
            }
        } else {
            memcpy(row, row - w, w);
        }
        for (x = dw & ~1u; x + 1 < w; x += 2) {
            row[x] = row[(dw & ~1u) - 2];
            row[x + 1] = row[(dw & ~1u) - 1];
        }
        if (swap) {
            for (x = 0; x + 1 < w; x += 2) {
                uint8_t t = row[x];

                row[x] = row[x + 1];
                row[x + 1] = t;
            }
        }
    }
    return true;
}

/*
 * The encoder's slice data under the slice header that goes out: for
 * H.264 the driver's, for H.265 one built from the driver's and the
 * encoder's.  Appends the NAL to out; false if they do not fit together.
 *
 * H.264: driver slice i over the encoder's slice at *pos in enc (each of
 * x264's slices the same MBs as the driver's).  The driver's header goes
 * out up to its deblocking syntax, then the encoder's: the decoder must
 * filter as the encoder did for its reference to be the encoder's -- x264
 * has no disable_deblocking_filter_idc 2 (slice edges left alone), which
 * the driver writes for a picture of several slices.
 */
static bool splice_avc(H26xStream *st, const H26xJob *job, unsigned i,
                       const uint8_t *enc, size_t enc_len, size_t *pos,
                       bool intra, GByteArray *out)
{
    g_autoptr(GByteArray) drv = NULL, er = NULL;
    AvcSlice ds, es;
    BitWriter w = { .a = g_byte_array_new() };
    size_t s, e, stop;
    uint8_t nh = job->slice[i]->data[0];

    if (!job_avc_slice(st, job, i, &ds, &drv) ||
        !nal_next(enc, enc_len, pos, &s, &e)) {
        goto fail;
    }
    er = nal_rbsp(enc + s + 1, e - s - 1);
    if (!avc_slice_parse(&es, &st->easps, &st->eapps, (enc[s] >> 5) & 3,
                         enc[s] & 0x1F, er->data, er->len)) {
        goto fail;
    }
    /*
     * The deblocking that goes out is x264's.  It is on where the
     * driver's is (x264 is set up from the driver's first slice), except
     * where it would change nothing, which x264 leaves off (QP plus twice
     * the smaller offset at most 15).
     */
    if ((intra ? es.slice_type != AVC_I :
                 ds.slice_type != es.slice_type ||
                 ds.num_ref != es.num_ref ||
                 ds.cabac_init_idc != es.cabac_init_idc) ||
        ds.qp != es.qp || (ds.deblock_idc == 1 && es.deblock_idc != 1) ||
        ds.first_mb != es.first_mb) {
        goto fail;
    }
    stop = rbsp_stop_bit(er->data, er->len);
    if (stop < es.data_bit) {
        goto fail;
    }
    if (intra) {
        /*
         * An I slice under the driver's P header: its fields but the
         * slice type (7: I), without the P-only syntax (reference
         * count, list modification, cabac_init_idc)
         */
        bw_copy(&w, drv->data, 0, ds.type_bit);
        bw_ue(&w, 7);
        bw_copy(&w, drv->data, ds.type_end, ds.p_bit);
        bw_copy(&w, drv->data, ds.mark_bit, ds.mark_end);
        bw_copy(&w, drv->data, ds.qp_bit, ds.db_bit);
    } else {
        /* the driver's header up to its deblocking syntax, the encoder's */
        bw_copy(&w, drv->data, 0, ds.db_bit);
    }
    if (st->apps.deblocking_ctrl) {
        bw_ue(&w, es.deblock_idc);
        if (es.deblock_idc != 1) {
            bw_se(&w, es.alpha);
            bw_se(&w, es.beta);
        }
    }
    if (st->apps.cabac) {
        while (w.have) {
            bw_u(&w, 1, 1);             /* cabac_alignment_one_bit */
        }
    }
    bw_copy(&w, er->data, es.data_bit, stop);
    bw_trailing(&w);
    nal_put(out, &nh, 1, w.a->data, w.a->len);
    g_byte_array_free(w.a, true);
    return true;
fail:
    g_byte_array_free(w.a, true);
    return false;
}

/*
 * Driver slice i with encoder k's slice data.  A tiled picture's columns
 * are intra-coded: their slices are I slices whatever the driver's type,
 * without temporal MV prediction.
 */
static bool splice_hevc(H26xStream *st, const H26xJob *job, unsigned i,
                        unsigned k, const uint8_t *enc, size_t enc_len,
                        size_t *pos, bool intra, GByteArray *out)
{
    const HevcSps *sps = &st->hsps;
    const HevcPps *pps = &st->hpps;
    g_autoptr(GByteArray) drv = NULL, er = NULL;
    HevcSlice ds, es;
    BitWriter w = { .a = g_byte_array_new() };
    size_t s, e, stop;
    const uint8_t *nh = job->slice[i]->data;
    unsigned ctbs = DIV_ROUND_UP(sps->width, 1u << sps->log2_ctb) *
                    DIV_ROUND_UP(sps->height, 1u << sps->log2_ctb);

    if (!job_hevc_slice(st, job, i, &ds, &drv) ||
        (!ds.rps_from_sps && !job->idr) ||
        !nal_next(enc, enc_len, pos, &s, &e) || e - s < 3) {
        goto fail;
    }
    er = nal_rbsp(enc + s + 2, e - s - 2);
    if (!hevc_slice_parse(&es, &st->ehsps[k], &st->ehpps[k],
                          (enc[s] >> 1) & 0x3F, er->data, er->len) ||
        (intra ? es.slice_type != HEVC_I :
                 es.slice_type != ds.slice_type) ||
        es.address != (st->tiled ? 0 : ds.address) ||
        (es.slice_type == HEVC_P && es.num_ref != 1) ||
        (es.cabac_init && !pps->cabac_init) ||
        ((es.cb_qp_offset || es.cr_qp_offset) && !pps->slice_chroma_qp) ||
        (!pps->deblocking_override &&
         (es.deblocking_disabled != pps->deblocking_disabled ||
          (!es.deblocking_disabled && (es.beta != pps->beta ||
                                       es.tc != pps->tc))))) {
        goto fail;
    }
    /* slice_segment_header() */
    bw_u(&w, i == 0, 1);
    if (ds.nal_type >= 16 && ds.nal_type <= 23) {
        bw_u(&w, ds.no_output_prior, 1);
    }
    bw_ue(&w, ds.pps_id);
    if (i) {
        if (pps->dependent_slices) {
            bw_u(&w, 0, 1);
        }
        bw_u(&w, ds.address, ceil_log2(ctbs));
    }
    bw_u(&w, 0, pps->extra_bits);
    bw_ue(&w, es.slice_type);
    if (pps->output_flag) {
        bw_u(&w, 1, 1);
    }
    if (ds.nal_type != 19 && ds.nal_type != 20) {
        bw_u(&w, ds.poc_lsb, sps->log2_max_poc_lsb);
        bw_u(&w, 1, 1);
        if (sps->num_rps > 1) {
            bw_u(&w, ds.rps_idx, ceil_log2(sps->num_rps));
        }
        /* the driver's long-term pictures */
        bw_copy(&w, drv->data, ds.lt_bit, ds.lt_end);
        if (sps->tmvp) {
            bw_u(&w, intra ? 0 : es.tmvp, 1);
        }
    }
    if (sps->sao) {
        bw_u(&w, es.sao_luma, 1);
        if (sps->chroma_format) {
            bw_u(&w, es.sao_chroma, 1);
        }
    }
    if (es.slice_type == HEVC_P) {
        bw_u(&w, pps->num_ref_l0 != 1, 1);
        if (pps->num_ref_l0 != 1) {
            bw_ue(&w, 0);
        }
        if (pps->cabac_init) {
            bw_u(&w, es.cabac_init, 1);
        }
        bw_ue(&w, 5 - es.max_merge);
    }
    bw_se(&w, es.qp - pps->init_qp);
    if (pps->slice_chroma_qp) {
        bw_se(&w, es.cb_qp_offset);
        bw_se(&w, es.cr_qp_offset);
    }
    if (pps->deblocking_override) {
        bw_u(&w, 1, 1);
        bw_u(&w, es.deblocking_disabled, 1);
        if (!es.deblocking_disabled) {
            bw_se(&w, es.beta);
            bw_se(&w, es.tc);
        }
    }
    if (pps->lf_across_slices &&
        (es.sao_luma || es.sao_chroma || !es.deblocking_disabled)) {
        bw_u(&w, 0, 1);
    }
    if (pps->tiles || pps->entropy_sync) {
        bw_ue(&w, 0);
    }
    if (pps->slice_ext) {
        bw_ue(&w, 0);
    }
    bw_trailing(&w);                    /* byte_alignment() */
    stop = rbsp_stop_bit(er->data, er->len);
    if (stop < es.data_bit) {
        goto fail;
    }
    bw_copy(&w, er->data, es.data_bit, stop);
    bw_trailing(&w);
    nal_put(out, nh, 2, w.a->data, w.a->len);
    g_byte_array_free(w.a, true);
    return true;
fail:
    g_byte_array_free(w.a, true);
    return false;
}

/* the placeholder: the sequence header, if any, then a filler NAL unit */
static void encode_filler(bool h264, const H26xJob *job, GByteArray *out)
{
    uint8_t nal[H26X_FILLER_LEN];

    if (job->seq) {
        g_byte_array_append(out, job->seq->data, job->seq->len);
    }
    memset(nal, 0xFF, sizeof(nal));
    nal[0] = 0;
    nal[1] = 0;
    nal[2] = 0;
    nal[3] = 1;
    if (h264) {
        nal[4] = 12;                    /* filler data */
    } else {
        nal[4] = 38 << 1;               /* FD_NUT */
        nal[5] = 1;
    }
    nal[H26X_FILLER_LEN - 1] = 0x80;    /* rbsp trailing bits */
    g_byte_array_append(out, nal, sizeof(nal));
}

/* ---- the work: set up in the main loop, coded in a worker ---- */

/* ---- OSD and masks (see the header) ---- */

#define OSD(off)            (osd[((off) - OSD_BASE) / 4])

static uint8_t clamp8(int v)
{
    return v < 0 ? 0 : v > 255 ? 255 : v;
}

/* blend v over *p with weight w of 256 */
static void blend(uint8_t *p, int v, int w)
{
    *p = (v * w + *p * (256 - w) + 128) >> 8;
}

/* the bytes of a graphic's row its first n pixels take */
static unsigned osd_row_bytes(unsigned type, unsigned n)
{
    return type == 1 ? 4 * n : type < 4 ? 2 * n :
           (n * (1u << (type - 4)) + 7) / 8;
}

/* a graphic pixel as 8-bit B, G, R and alpha; false if it is not there */
static bool osd_pixel(const uint8_t *row, unsigned x, unsigned type,
                      const uint32_t *osd, uint8_t bgra[4])
{
    uint32_t v, k;

    switch (type) {
    case 0:                                 /* ARGB1555 */
        v = lduw_le_p(row + 2 * x);
        bgra[0] = (v & 0x1F) << 3 | (v & 0x1F) >> 2;
        bgra[1] = (v >> 5 & 0x1F) << 3 | (v >> 5 & 0x1F) >> 2;
        bgra[2] = (v >> 10 & 0x1F) << 3 | (v >> 10 & 0x1F) >> 2;
        bgra[3] = v >> 15 ? 255 : 0;
        return true;
    case 1:                                 /* ARGB8888 */
        stl_le_p(bgra, ldl_le_p(row + 4 * x));
        return true;
    case 2:                                 /* ARGB4444 */
        v = lduw_le_p(row + 2 * x);
        bgra[0] = (v & 0xF) * 17;
        bgra[1] = (v >> 4 & 0xF) * 17;
        bgra[2] = (v >> 8 & 0xF) * 17;
        bgra[3] = (v >> 12 & 0xF) * 17;
        return true;
    case 3:                                 /* RGB565 */
        v = lduw_le_p(row + 2 * x);
        bgra[0] = (v & 0x1F) << 3 | (v & 0x1F) >> 2;
        bgra[1] = (v >> 5 & 0x3F) << 2 | (v >> 5 & 0x3F) >> 4;
        bgra[2] = (v >> 11 & 0x1F) << 3 | (v >> 11 & 0x1F) >> 2;
        bgra[3] = 255;
        return true;
    case 4: case 5: case 6: {               /* 1 / 2 / 4-bit index */
        unsigned bits = 1u << (type - 4);
        unsigned bit = x * bits;

        k = (row[bit / 8] >> (8 - bits - bit % 8)) & ((1u << bits) - 1);
        stl_le_p(bgra, OSD(0xA94 + 4 * k));
        return true;
    }
    }
    return false;
}

/* the RGB matrix's row r (0 Y, 1 Cb, 2 Cr) on a B, G, R pixel */
static uint8_t osd_rgb(const uint32_t *osd, int r, const uint8_t *bgra)
{
    uint32_t m = OSD(0xA88 + 4 * r);
    int v = (int8_t)m * bgra[2] + (int8_t)(m >> 8) * bgra[1] +
            (int8_t)(m >> 16) * bgra[0];

    return clamp8(((v + 64) >> 7) + (r ? 128 : 0));
}

static int32_t sext(uint32_t v, unsigned bits)
{
    return (int32_t)(v << (32 - bits)) >> (32 - bits);
}

/* whether (x, y) is inside mask i's four edges */
static bool mask_inside(const uint32_t *osd, unsigned i, int x, int y)
{
    hwaddr b = 0x404 + 36 * i;
    int k;

    for (k = 0; k < 4; k++) {
        uint32_t ab = OSD(b + 4 + 8 * k), c = OSD(b + 8 + 8 * k);
        int64_t v = (int64_t)sext(ab, 16) * x + (int64_t)sext(ab >> 16, 16) * y +
                    sext(c, 30);

        if (v < 0) {
            return false;
        }
    }
    return true;
}

static bool mask_hit(const uint32_t *osd, unsigned i, int x, int y)
{
    uint32_t m = OSD(0x404 + 36 * i);
    bool in = mask_inside(osd, i, x, y);

    switch (m >> 7 & 3) {
    case 0:
        return in;
    case 1:
        return !in;
    case 2:                                 /* the edge: inside, a side out */
        return in && (!mask_inside(osd, i, x - 1, y) ||
                      !mask_inside(osd, i, x + 1, y) ||
                      !mask_inside(osd, i, x, y - 1) ||
                      !mask_inside(osd, i, x, y + 1));
    }
    return false;
}

static void osd_masks(const uint32_t *osd, bool swap, bool chroma,
                      unsigned w, unsigned dw, unsigned dh,
                      uint8_t *y, uint8_t *uv)
{
    uint32_t g = OSD(0x400);
    unsigned bw = g >> 16 & 0xFF ?: 16, bh = g >> 24 ?: 16, i, px, py;

    if (!(g & 8)) {
        return;
    }
    for (i = 0; i < MASK_WINS; i++) {
        uint32_t m = OSD(0x404 + 36 * i);
        uint32_t pal = OSD(0x524 + 4 * (m >> 4 & 7));
        int keep = MIN(m >> 16 & 0x1FF, 256), cw = 256 - keep;
        bool mosaic = m & 3;
        /* the palette's chroma bytes in the source's order, NV12 here */
        uint8_t cb = swap ? pal >> 16 : pal >> 8, cr = swap ? pal >> 8 : pal >> 16;

        if (!(g & (1u << (4 + i)))) {
            continue;
        }
        for (py = 0; py < dh && !mosaic; py++) {
            for (px = 0; px < dw; px++) {
                if (!mask_hit(osd, i, px, py)) {
                    continue;
                }
                blend(&y[(size_t)py * w + px], pal & 0xFF, cw);
                if (chroma && !(px & 1) && !(py & 1)) {
                    uint8_t *c = &uv[(size_t)(py / 2) * w + px];

                    blend(&c[0], cb, cw);
                    blend(&c[1], cr, cw);
                }
            }
        }
        if (mosaic) {
            unsigned x0, y0, sx, sy;

            for (y0 = 0; y0 < dh; y0 += bh) {
                for (x0 = 0; x0 < dw; x0 += bw) {
                    unsigned x1 = MIN(x0 + bw, dw), y1 = MIN(y0 + bh, dh);
                    unsigned sum = 0, n = 0, csum[2] = { 0, 0 }, cn = 0;
                    uint8_t mean, cmean[2];

                    for (sy = y0; sy < y1; sy++) {
                        for (sx = x0; sx < x1; sx++) {
                            sum += y[(size_t)sy * w + sx];
                            n++;
                            if (!(sx & 1) && !(sy & 1)) {
                                csum[0] += uv[(size_t)(sy / 2) * w + sx];
                                csum[1] += uv[(size_t)(sy / 2) * w + sx + 1];
                                cn++;
                            }
                        }
                    }
                    mean = (sum + n / 2) / n;
                    cmean[0] = cn ? (csum[0] + cn / 2) / cn : 128;
                    cmean[1] = cn ? (csum[1] + cn / 2) / cn : 128;
                    for (sy = y0; sy < y1; sy++) {
                        for (sx = x0; sx < x1; sx++) {
                            if (!mask_hit(osd, i, sx, sy)) {
                                continue;
                            }
                            /* at the mask's weight, as a solid one */
                            blend(&y[(size_t)sy * w + sx], mean, cw);
                            if (chroma && !(sx & 1) && !(sy & 1)) {
                                blend(&uv[(size_t)(sy / 2) * w + sx],
                                      cmean[0], cw);
                                blend(&uv[(size_t)(sy / 2) * w + sx + 1],
                                      cmean[1], cw);
                            }
                        }
                    }
                }
            }
        }
    }
}

static void osd_windows(const uint32_t *osd, bool chroma, unsigned w,
                        unsigned dw, unsigned dh, uint8_t *y, uint8_t *uv)
{
    unsigned i;

    for (i = 0; i < OSD_WINS; i++) {
        hwaddr b = 0x600 + 36 * i;
        uint32_t c0 = OSD(b), wh = OSD(b + 8), xy = OSD(b + 12);
        uint32_t al = OSD(b + 16), key = OSD(b + 32);
        unsigned ww = wh & 0x1FFF, wht = wh >> 16 & 0x1FFF;
        unsigned x0 = xy & 0x1FFF, y0 = xy >> 16 & 0x1FFF;
        unsigned type = c0 >> 4 & 7, mode = c0 >> 2 & 3;
        unsigned lofs = (al >> 19) * 4, r, x;
        hwaddr gaddr = OSD(b + 4);
        g_autofree uint8_t *row = NULL;

        if (!(c0 & 1) || !ww || !wht || x0 + ww > dw || y0 + wht > dh ||
            mode > 1 || (mode == 0 && (!gaddr || !lofs || type > 6))) {
            continue;
        }
        if (mode == 0) {
            row = g_malloc(lofs);
        }
        for (r = 0; r < wht; r++) {
            if (row && dma_memory_read(&address_space_memory,
                                       gaddr + (hwaddr)r * lofs, row, lofs,
                                       MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
                /* an unreadable row of the graphic is not drawn */
                qemu_log_mask(LOG_GUEST_ERROR, "nvt-h26x: OSD window %u "
                              "row %u at 0x%" HWADDR_PRIx " unreadable\n",
                              i, r, gaddr + (hwaddr)r * lofs);
                continue;
            }
            for (x = 0; x < ww; x++) {
                unsigned px = x0 + x, py = y0 + r;
                uint8_t bgra[4], yv, cb, cr;
                int a;

                if (mode == 1) {
                    uint32_t col = OSD(b + 20);

                    yv = px & 1 ? col >> 24 : col >> 8;
                    cb = col;
                    cr = col >> 16;
                    a = al >> 8 & 0xFF;
                } else {
                    if (osd_row_bytes(type, x + 1) > lofs ||
                        !osd_pixel(row, x, type, osd, bgra)) {
                        continue;
                    }
                    if ((c0 & 2) && bgra[0] == (key & 0xFF) &&
                        bgra[1] == (key >> 8 & 0xFF) &&
                        bgra[2] == (key >> 16 & 0xFF) &&
                        (!(c0 & 0x80) || bgra[3] == key >> 24)) {
                        continue;               /* the colour key */
                    }
                    if (type == 0) {
                        a = bgra[3] ? al >> 8 & 0xFF : al & 0xFF;
                    } else {
                        a = bgra[3] * (al >> 8 & 0xFF) / 255;
                    }
                    yv = osd_rgb(osd, 0, bgra);
                    cb = osd_rgb(osd, 1, bgra);
                    cr = osd_rgb(osd, 2, bgra);
                }
                a += a >> 7;
                blend(&y[(size_t)py * w + px], yv, a);
                if (chroma && !(px & 1) && !(py & 1)) {
                    uint8_t *c = &uv[(size_t)(py / 2) * w + px];

                    blend(&c[0], cb, a);
                    blend(&c[1], cr, a);
                }
            }
        }
    }
}

/*
 * The OSD and masks over the source (NV12, w wide), in the coded
 * picture's dw x dh: masks first, then the windows.
 */
static void osd_apply(const uint32_t *osd, uint32_t func, uint32_t func1,
                      unsigned w, unsigned dw, unsigned dh,
                      uint8_t *y, uint8_t *uv)
{
    bool chroma = func1 & FUNC1_CHROMA_ALPHA;

    osd_masks(osd, func & FUNC_SRC_CBCR_SWAP, chroma, w, dw, dh, y, uv);
    osd_windows(osd, chroma, w, dw, dh, y, uv);
}

typedef struct H26xWork {
    NvtH26x *h;
    H26xStream *st;
    unsigned gen;
    uint32_t regs[H26X_REGS];   /* as they were when the picture started */
    uint32_t osd[OSD_WORDS];    /* 0x400..: OSD and masks (osd on) */
    H26xJob job;
    bool h264;
    bool open;                  /* the worker sets the encoders up first */
    uint32_t bsout, room, nal_len, size;
    uint8_t *y, *uv;            /* the source, the coded size */
    bool kept;                  /* ... which the stream's history owns */
    int qp[H26X_MAX_SLICES];
    GByteArray *enc[H26X_MAX_SLICES];   /* each encoder's slices */
    /* not tiled: the encoder, the chain it is rebuilt from first (IDR first) */
    unsigned inst;
    int32_t replay[H26X_HIST];
    unsigned nreplay;
    bool intra;                 /* coded intra by an encoder set up afresh */
    int32_t id;                 /* the picture's number since the IDR */
    bool nonref;                /* nothing refers to it */
    bool ok;
    NvtH26xDone *done;
    void *opaque;
} H26xWork;

static void work_free(struct H26xWork *wk)
{
    unsigned i;

    job_free(&wk->job);
    for (i = 0; i < H26X_MAX_SLICES; i++) {
        if (wk->enc[i]) {
            g_byte_array_free(wk->enc[i], true);
        }
    }
    if (!wk->kept) {
        g_free(wk->y);
        g_free(wk->uv);
    }
    g_free(wk);
}

/* a picture through encoder k: its slices */
static GByteArray *enc_picture(H26xStream *st, unsigned k,
                               const H26xPicture *pic)
{
#ifdef NVT_H26X_X264
    if (st->h264) {
        return enc264_picture(st, k, pic);
    }
#endif
#ifdef NVT_H26X_X265
    if (!st->h264) {
        return enc265_picture(st, k, pic);
    }
#endif
    return NULL;
}

/*
 * Encoder k rebuilt at the end of a chain of pictures: the IDR and each
 * reference after it, coded again from their sources at their QPs.  The
 * encoders are deterministic, so its reference is then, bit for bit,
 * what the decoder holds for the chain's last picture.
 */
static bool enc_rebuild(H26xStream *st, unsigned k, const int32_t *chain,
                        unsigned n)
{
    unsigned i;

    if (!enc_open(st, k)) {
        return false;
    }
    st->nenc = MAX(st->nenc, k + 1);
    for (i = 0; i < n; i++) {
        const H26xNode *nd = &st->hist[chain[i] % H26X_HIST];
        H26xPicture pic = {
            .y = nd->y, .uv = nd->uv, .w = st->w, .h = st->h,
            .idr = i == 0, .qp = nd->qp,
        };
        GByteArray *a = enc_picture(st, k, &pic);

        if (!a) {
            enc_close(st, k);
            return false;
        }
        g_byte_array_free(a, true);
        st->at[k] = chain[i];
    }
    return true;
}

/*
 * The worker: open the encoders at an IDR (or rebuild the one at the
 * picture's reference), then code the picture.
 */
static int work_encode(void *opaque)
{
    H26xWork *wk = opaque;
    H26xStream *st = wk->st;
    unsigned k, x, r;

    if (wk->open && !stream_open(st, &wk->job)) {
        return 0;
    }
    if (!st->tiled) {
        H26xPicture pic = {
            .y = wk->y, .uv = wk->uv, .w = st->w, .h = st->h,
            .idr = wk->job.idr, .nonref = wk->nonref && st->h264,
            .qp = wk->qp[0],
        };

        k = wk->inst;
        if (wk->nreplay && !enc_rebuild(st, k, wk->replay, wk->nreplay)) {
            return 0;
        }
        if (wk->intra) {
            if (!enc_open(st, k)) {
                return 0;
            }
            st->nenc = MAX(st->nenc, k + 1);
            pic.idr = true;
            pic.nonref = false;
        }
        wk->enc[0] = enc_picture(st, k, &pic);
        if (!wk->enc[0]) {
            enc_close(st, k);
            return 0;
        }
        st->use[k] = ++st->uses;
        /* x264 invalidated a picture nothing refers to: at its reference */
        if (!pic.nonref) {
            st->at[k] = wk->id;
        }
        wk->ok = true;
        return 0;
    }
    for (k = 0; k < st->nenc; k++) {
        g_autofree uint8_t *cy = NULL, *cuv = NULL;
        /* this encoder's columns / rows, an intra picture of their own */
        H26xPicture pic = {
            .w = st->col_w[k], .h = st->row_h[k], .idr = true,
            .qp = wk->qp[k],
        };
        unsigned y0 = st->row_y[k];

        x = st->col_x[k];
        cy = g_malloc((size_t)pic.w * pic.h);
        cuv = g_malloc((size_t)pic.w * pic.h / 2);
        for (r = 0; r < pic.h; r++) {
            memcpy(cy + (size_t)r * pic.w,
                   wk->y + (size_t)(y0 + r) * st->w + x, pic.w);
        }
        for (r = 0; r < pic.h / 2; r++) {
            memcpy(cuv + (size_t)r * pic.w,
                   wk->uv + (size_t)(y0 / 2 + r) * st->w + x, pic.w);
        }
        pic.y = cy;
        pic.uv = cuv;
        wk->enc[k] = enc_picture(st, k, &pic);
        if (!wk->enc[k]) {
            return 0;
        }
    }
    wk->ok = true;
    return 0;
}

/* the picture's bytes: real slices, or the placeholder */
static void work_assemble(H26xWork *wk, GByteArray *out)
{
    H26xStream *st = wk->st;
    unsigned i;
    size_t pos = 0;                     /* the next of encoder 0's slices */
    bool ok = wk->ok;

    if (ok && wk->job.seq) {
        g_byte_array_append(out, wk->job.seq->data, wk->job.seq->len);
    }
    for (i = 0; ok && i < wk->job.n; i++) {
        if (wk->h264) {
            ok = splice_avc(st, &wk->job, i, wk->enc[0]->data,
                            wk->enc[0]->len, &pos, wk->intra, out);
        } else if (st->tiled) {
            size_t tpos = 0;

            ok = splice_hevc(st, &wk->job, i, i, wk->enc[i]->data,
                             wk->enc[i]->len, &tpos, true, out);
        } else {
            ok = splice_hevc(st, &wk->job, i, wk->inst, wk->enc[0]->data,
                             wk->enc[0]->len, &pos, wk->intra, out);
        }
    }
    if (ok && !st->tiled) {
        size_t s, e;

        /* and the encoder made no more slices than the driver */
        ok = !nal_next(wk->enc[0]->data, wk->enc[0]->len, &pos, &s, &e);
    }
    if (!ok) {
        if (wk->ok) {
            unimp_once("an encoder slice that does not fit the driver's "
                       "header");
        }
        if (st) {
            st->broken = true;
        }
        g_byte_array_set_size(out, 0);
        encode_filler(wk->h264, &wk->job, out);
    }
}

/* the picture into the bitstream buffer, and its report */
static void work_finish(H26xWork *wk)
{
    g_autoptr(GByteArray) out = g_byte_array_new();
    NvtH26xResult r = { 0 };
    unsigned units;
    uint32_t le;

    work_assemble(wk, out);
    if (out->len > wk->room) {
        qemu_log_mask(LOG_GUEST_ERROR, "nvt-h26x: a %u-byte picture for a "
                      "%u-byte bitstream buffer\n", out->len, wk->room);
        if (wk->st) {
            /* the decoder will not have this picture to refer to */
            wk->st->broken = true;
        }
        r.full = true;
    } else {
        dma_memory_write(&address_space_memory, wk->bsout, out->data,
                         out->len, MEMTXATTRS_UNSPECIFIED);
        if (wk->nal_len) {
            le = cpu_to_le32(out->len);
            dma_memory_write(&address_space_memory, wk->nal_len, &le, 4,
                             MEMTXATTRS_UNSPECIFIED);
        }
        units = wk->h264 ? DIV_ROUND_UP(wk->size & 0xFFFF, 16) *
                           DIV_ROUND_UP(wk->size >> 16, 16)
                         : DIV_ROUND_UP(wk->size & 0xFFFF, 64) *
                           DIV_ROUND_UP(wk->size >> 16, 64);
        r.len = out->len;
        r.qp_sum = wk->qp[0] * units;
    }
    wk->done(wk->opaque, &r);
}

static void work_start(H26xWork *wk);

static void work_done(void *opaque, int ret)
{
    H26xWork *wk = opaque;
    NvtH26x *h = wk->h;

    h->busy = false;
    if (h->dying) {
        work_free(wk);
        drop_streams(h);
        g_free(h);
        return;
    }
    if (wk->gen == h->gen) {
        work_finish(wk);
    }
    if (h->reset_pending) {
        h->reset_pending = false;
        drop_streams(h);
    }
    work_free(wk);
    if (h->queued) {
        wk = h->queued;
        h->queued = NULL;
        work_start(wk);
    }
}

/* ---- the pictures a stream's references can be ---- */

/* the picture whose reconstruction is at addr, -1 */
static int32_t fb_find(const H26xStream *st, uint32_t addr)
{
    unsigned i;

    for (i = 0; i < H26X_FBS; i++) {
        if (st->fb[i].id >= 0 && st->fb[i].addr == addr) {
            return st->fb[i].id;
        }
    }
    return -1;
}

static void fb_set(H26xStream *st, uint32_t addr, int32_t id)
{
    unsigned i, v = 0;

    for (i = 0; i < H26X_FBS; i++) {
        if (st->fb[i].id >= 0 && st->fb[i].addr == addr) {
            break;
        }
    }
    if (i == H26X_FBS) {
        /* a free entry, else the one holding the oldest picture */
        for (i = 0; i < H26X_FBS; i++) {
            if (st->fb[i].id < 0) {
                break;
            }
            if (st->fb[i].id < st->fb[v].id) {
                v = i;
            }
        }
        i = i < H26X_FBS ? i : v;
    }
    st->fb[i].addr = addr;
    st->fb[i].id = id;
}

static bool fb_live(const H26xStream *st, int32_t id)
{
    unsigned i;

    for (i = 0; i < H26X_FBS; i++) {
        if (st->fb[i].id == id) {
            return true;
        }
    }
    return id < 0;
}

/*
 * Picture id into the history, its source kept if the stream may need it
 * (the history then owns wk's source).  Over H26X_HIST_SAMPLES the
 * oldest sources go, first those no picture in a frame buffer descends
 * from.
 */
static void hist_add(H26xStream *st, H26xWork *wk, int32_t id, int32_t parent)
{
    H26xNode *nd = &st->hist[id % H26X_HIST];
    size_t pic = (size_t)st->w * st->h, total = 0;
    bool needed[H26X_HIST] = { false };
    unsigned i, pass;
    int32_t c;

    g_free(nd->y);
    g_free(nd->uv);
    *nd = (H26xNode) { .id = id, .parent = parent, .qp = wk->qp[0] };
    if (!st->keep) {
        return;
    }
    nd->y = wk->y;
    nd->uv = wk->uv;
    wk->kept = true;
    for (i = 0; i < H26X_HIST; i++) {
        total += st->hist[i].y ? pic : 0;
    }
    if (total <= H26X_HIST_SAMPLES) {
        return;
    }
    for (i = 0; i < H26X_FBS; i++) {
        for (c = st->fb[i].id; c >= 0 && st->hist[c % H26X_HIST].id == c &&
             !needed[c % H26X_HIST]; c = st->hist[c % H26X_HIST].parent) {
            needed[c % H26X_HIST] = true;
        }
    }
    for (pass = 0; pass < 2 && total > H26X_HIST_SAMPLES; pass++) {
        while (total > H26X_HIST_SAMPLES) {
            H26xNode *old = NULL;

            for (i = 0; i < H26X_HIST; i++) {
                if (st->hist[i].y && st->hist[i].id != id &&
                    (pass || !needed[i]) &&
                    (!old || st->hist[i].id < old->id)) {
                    old = &st->hist[i];
                }
            }
            if (!old) {
                break;
            }
            g_free(old->y);
            g_free(old->uv);
            old->y = old->uv = NULL;
            total -= pic;
        }
    }
}

/*
 * The chain of references from the IDR to picture id (IDR first), if
 * every one's source is kept and coding them again stays within
 * H26X_REPLAY_SAMPLES; its length, or 0.
 */
static unsigned hist_chain(const H26xStream *st, int32_t id, int32_t *chain)
{
    unsigned n = 0, i;
    int32_t c;

    for (c = id; c >= 0; c = st->hist[c % H26X_HIST].parent) {
        const H26xNode *nd = &st->hist[c % H26X_HIST];

        if (n == H26X_HIST || nd->id != c || !nd->y ||
            (uint64_t)(n + 1) * st->w * st->h > H26X_REPLAY_SAMPLES) {
            return 0;
        }
        chain[n++] = c;
    }
    if (!n || chain[n - 1] != 0) {
        return 0;
    }
    for (i = 0; i < n / 2; i++) {
        c = chain[i];
        chain[i] = chain[n - 1 - i];
        chain[n - 1 - i] = c;
    }
    return n;
}

/*
 * An encoder to set up afresh: one not open yet, else one at a picture no
 * frame buffer holds, else the one used longest ago (not one at keep)
 */
static unsigned enc_victim(const H26xStream *st, int32_t keep)
{
    unsigned k, v = H26X_POOL;

    for (k = 0; k < H26X_POOL; k++) {
        if (!st->enc[k]) {
            return k;
        }
    }
    for (k = 0; k < H26X_POOL; k++) {
        if (st->at[k] != keep && !fb_live(st, st->at[k])) {
            return k;
        }
    }
    for (k = 0; k < H26X_POOL; k++) {
        if (st->at[k] != keep && (v == H26X_POOL || st->use[k] < st->use[v])) {
            v = k;
        }
    }
    return v == H26X_POOL ? 0 : v;
}

/*
 * The whole-picture encoder for a picture referring to picture ref (the
 * picture is in the history and the frame buffers already):
 *  - one whose reference ref is -- unless coding the picture on it would
 *    lose the only encoder at a ref that stays in a frame buffer and may
 *    be referred to again (the parameter sets allow more than the last
 *    reference; x265: any picture not reconstructed over it; x264: one
 *    reconstructed into another buffer, a picture nothing refers to
 *    being invalidated);
 *  - else one rebuilt at ref from the pictures since the IDR, while their
 *    sources are kept and the rebuild stays within its budget;
 *  - else (wk->intra) one set up afresh that codes the picture as its
 *    first, intra: an I slice under the driver's header, which decodes
 *    as the picture whatever the reference; the encoder is then at it.
 */
static void enc_plan(H26xStream *st, H26xWork *wk, int32_t ref)
{
    unsigned k, n = 0, at = 0;
    bool keep;

    wk->nreplay = 0;
    wk->intra = false;
    for (k = 0; k < st->nenc && k < H26X_POOL; k++) {
        if (st->enc[k] && st->at[k] == ref) {
            at = n++ ? at : k;
        }
    }
    /*
     * Only a stream whose parameter sets allow references other than the
     * last (st->keep) can come back to ref once a later picture is one
     */
    keep = st->keep && fb_live(st, ref) && (!st->h264 || !wk->nonref);
    if (n && (!keep || n > 1)) {
        wk->inst = at;
        return;
    }
    wk->inst = enc_victim(st, n ? ref : -1);
    wk->nreplay = wk->h->no_rebuild ? 0 : hist_chain(st, ref, wk->replay);
    if (!wk->nreplay) {
        wk->intra = true;
    }
}

/*
 * The main loop's part: the driver's headers, the stream, the source.
 * True if the picture goes to the worker.
 *
 * A stream not tiled follows its pictures as references: the frame
 * buffer each was reconstructed into (REC_Y; with rec_flag only when
 * PIC_CFG bit 4 says it is written: a picture nothing refers to, in
 * temporal layers, writes none) and the picture it referred to.  A
 * picture is coded by an encoder whose reference is the picture in the
 * frame buffer at REF_Y -- what the driver's slice header makes the
 * decoder's -- and one is rebuilt there when none is (temporal layers,
 * long-term references).  x264 invalidates a picture nothing refers to
 * once coded and stays at its reference; x265 cannot, so an x265 stream
 * of layers rebuilds an encoder for most pictures.
 */
static bool work_setup(H26xWork *wk)
{
    const uint32_t *regs = wk->regs;
    NvtH26x *h = wk->h;
    H26xStream *st;
    unsigned i;
    int32_t ref = -1;
    bool rec;

    if (!job_read(regs, wk->h264, &wk->job)) {
        unimp_once("no slice header list");
        return false;
    }
    if (R(H26X_FUNC_CFG) & FUNC_SRC_DIRECT) {
        unimp_once("a direct source");
        return false;
    }
    if ((R(H26X_FUNC_CFG) & FUNC_SRC_ROTATE) == FUNC_SRC_ROTATE) {
        unimp_once("rotation 3");
        return false;
    }
    st = wk->st = stream_get(h, R(H26X_BSDMA), wk->h264);
    if (h->fast && !wk->job.idr) {
        /* venc-fast: IDRs coded, the pictures after them filler */
        st->broken = true;
        return false;
    }
    if (wk->job.idr) {
        if (!wk->job.seq) {
            st->broken = true;
            return false;
        }
        if (!st->seq || st->seq->len != wk->job.seq->len ||
            memcmp(st->seq->data, wk->job.seq->data, wk->job.seq->len)) {
            if (st->seq) {
                g_byte_array_free(st->seq, true);
            }
            st->seq = g_byte_array_new();
            g_byte_array_append(st->seq, wk->job.seq->data,
                                wk->job.seq->len);
            stream_close(st);
            if (!stream_learn(st, st->seq)) {
                st->broken = true;
                return false;
            }
        }
        st->broken = true;              /* until the encoders are up */
        hist_clear(st);
        if (st->h264) {
            st->w = st->asps.mb_w * 16;
            st->h = st->asps.mb_h * 16;
            st->tiled = false;
            st->rows = false;
            /* x264 can rebuild a picture it invalidated: layers of two */
            st->keep = st->asps.num_ref_frames > 1;
        } else {
            st->w = st->hsps.width;
            st->h = st->hsps.height;
            st->tiled = st->hpps.tiles;
            st->rows = !st->tiled && wk->job.n > 1;
            st->wpp = false;
            st->keep = st->hsps.num_rps > 1 || st->hsps.long_term;
            st->no_tmvp = st->keep;
        }
        if (!st->w || !st->h || st->w > 8192 || st->h > 8192 ||
            (st->w | st->h) & 15) {
            return false;
        }
        if (st->tiled ? !hevc_tiles_fit(st, &wk->job) :
            st->h264 ? avc_slice_mbs(st, &wk->job) < 0 :
            st->rows && !hevc_slices_rows(st, &wk->job)) {
            unimp_once(st->tiled ? "a tile layout the encoders cannot make" :
                       "a picture of several slices");
            return false;
        }
        st->rows &= !st->wpp;
        st->tiled |= st->rows;
        st->nslices = wk->job.n;
        st->slice_mbs = st->h264 ? avc_slice_mbs(st, &wk->job) : 0;
        if (st->h264) {
            g_autoptr(GByteArray) drv = NULL;
            AvcSlice sl;

            if (!job_avc_slice(st, &wk->job, 0, &sl, &drv)) {
                return false;
            }
            st->db_idc = sl.deblock_idc;
            st->db_alpha = sl.alpha;
            st->db_beta = sl.beta;
        }
        wk->open = true;
        wk->inst = 0;
    } else if (st->broken || !st->nenc ||
               (st->tiled ? !hevc_tiles_addressed(st, &wk->job) :
                st->h264 ? avc_slice_mbs(st, &wk->job) != (int)st->slice_mbs :
                wk->job.n != st->nslices)) {
        st->broken = true;
        return false;
    } else if (!st->tiled) {
        ref = fb_find(st, R(H26X_REF_Y));
        if (ref < 0) {
            unimp_once("a reference no picture of the stream was coded "
                       "into");
            st->broken = true;
            return false;
        }
    }
    for (i = 0; i < wk->job.n; i++) {
        if (!job_qp(st, &wk->job, i, &wk->qp[i])) {
            st->broken = true;
            return false;
        }
    }
    wk->y = g_malloc((size_t)st->w * st->h);
    wk->uv = g_malloc((size_t)st->w * st->h / 2);
    if (!read_source(regs, st->w, st->h, wk->y, wk->uv, wk->h->sce_standin)) {
        st->broken = true;
        return false;
    }
    if (h->osd) {
        osd_apply(wk->osd, R(H26X_FUNC_CFG), R(H26X_FUNC_CFG1), st->w,
                  MIN(R(H26X_SEQ_CFG) & 0xFFFF, st->w),
                  MIN(R(H26X_SEQ_CFG) >> 16, st->h), wk->y, wk->uv);
    }
    if (!st->tiled) {
        rec = !h->rec_flag || (R(H26X_PIC_CFG) & PIC_REC_OUT);
        wk->id = st->next_id++;
        wk->nonref = !rec;
        hist_add(st, wk, wk->id, ref);
        if (rec) {
            fb_set(st, R(H26X_REC_Y), wk->id);
        }
        if (!wk->job.idr) {
            enc_plan(st, wk, ref);
        }
    }
    /* coming back as it should, it clears this */
    st->broken = false;
    return true;
}

/* to the worker if it can be coded, else the placeholder at once */
static void work_start(H26xWork *wk)
{
    NvtH26x *h = wk->h;

    if (work_setup(wk)) {
        h->busy = true;
        thread_pool_submit_aio(work_encode, wk, work_done, wk);
        return;
    }
    work_finish(wk);
    work_free(wk);
}

void nvt_h26x_encode(NvtH26x *h, const uint32_t *regs, NvtH26xDone *done,
                     void *opaque)
{
    H26xWork *wk = g_new0(H26xWork, 1);

    memcpy(wk->regs, regs, sizeof(wk->regs));
    if (h->osd) {
        memcpy(wk->osd, regs + OSD_BASE / 4, sizeof(wk->osd));
    }
    regs = wk->regs;
    wk->h = h;
    wk->gen = h->gen;
    wk->h264 = R(H26X_FUNC_CFG) & FUNC_H264;
    wk->bsout = R(H26X_BSOUT_ADDR);
    wk->room = R(H26X_BSOUT_SIZE);
    wk->nal_len = R(H26X_NAL_LEN_ADDR);
    wk->size = R(H26X_SEQ_CFG);
    wk->qp[0] = R(0x0B8) & 0x3F;
    wk->done = done;
    wk->opaque = opaque;
    if (h->busy) {
        /* after the one coding (a reset voids that one, not this) */
        if (h->queued) {
            qemu_log_mask(LOG_GUEST_ERROR, "nvt-h26x: a picture started "
                          "while two are pending; the older is dropped\n");
            work_free(h->queued);
        }
        h->queued = wk;
        return;
    }
    work_start(wk);
}
