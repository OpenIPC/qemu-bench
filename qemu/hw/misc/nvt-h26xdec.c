/*
 * Novatek NA51103 / NA51090 H.264 / H.265 decoder (0x2_F0600000, SPI 9).
 *
 * Driven by the HDAL's kdrv_videodec/h26xdec.ko (not stripped).  The
 * driver parses the parameter sets and slice headers itself, keeps the
 * hardware's registers in a software map and hands each job over as a
 * link list of register writes.  The 40 KiB window:
 *
 *   0x0000  the decoder core: 0x34 interrupt status, 0x3C its mask
 *           (& 0x707), 0x58 busy, 0x2000.. the register map the list fills
 *   0x1800  the auxiliary block: 0x4C the job interrupt's status (bit 0),
 *           0x48 its acknowledge (VPU_ClearInterrupt() writes 1; the line
 *           stays up until it does, and a handler run with no list in
 *           flight indexes garbage)
 *   0x3000  the link-list wrapper: 0x00 control (2 fires, 1 resets), 0x04
 *           the list's address, 0x08 bit 31 reset done, 0x18 / 0x1C the
 *           last command and value run (the job id in 0x18 [27:20];
 *           IMVQ_VDEC_LLCheckFinalJob() wants 0x1C = -16)
 *
 * List commands are two words, the first (op << 28) | (job << 20) |
 * offset, the second a value: op 0 writes the value to the register, op 8
 * waits until the register has the value's bits set, op 0xC links to the
 * list at the value, or ends the job when the value is -16.
 *
 *   0x1000  the H.264 core: 0x1000 control (bit 0 reset, which clears
 *           itself once done -- VPU_ResetHW() polls for that; bit 1 decode;
 *           bit 16 done, which the list's waits check), 0x1038 interrupt enable, 0x103C flags (bit 0 done,
 *           0x16 errors; write 1 to clear), 0x1040 / 0x1044 the picture's
 *           Y / UV, 0x1080 checksum, 0x10C4 concealed macroblocks
 *   0x1814  the BIN (CABAC) stage's control, the same three bits
 *   0x2000  the H.265 AD stage's control, 0x2800 its BIN stage's, the same
 *           three bits; the list starts AD (0xE), then BIN (6), and
 *           doEngineIsr() takes bit 16 of both as done, writing it back.
 *           0x20DC (and 0x28DC) enable the job's interrupt, which the
 *           handler turns off rather than acknowledging 0x1848.  0x211C
 *           is an error register (check_hw_error()): it must read 0.
 *           0x2094 the bitstream block, 0x2804 the size ([31:16] height),
 *           0x28B8 / 0x28BC the picture's Y / UV (packed), 0x29D0 / 0x29D4
 *           the reduced copy as 0x1894 / 0x1898.  0x1800 is 2 for H.264
 *           jobs and 0 for H.265.
 *
 * A decode reads the job's bitstream -- a whole Annex-B access unit, from
 * the {count, {address, length}...} block 0x102C points at, every piece in
 * order (a bitstream that wrapped its ring buffer comes in two); for
 * H.265, 0x2094's block points at the first slice in 512 KiB pieces, the
 * data bounded by 0x20EC (eced_max_dec_len; see nvt_hevc_prefix()) -- and,
 * built with
 * libavcodec, decodes it and writes the picture to 0x1040 (Y) and 0x1044
 * (the chroma pairs), at the strides in 0x1008 ([15:0] Y, [31:16] UV).
 * The pairs, here and in the reduced copies, are Cb Cr -- or Cr Cb with
 * yuv420-nv21=on, which the NA51068 and NA51103 machines set: HDAL's
 * YUV420 is NV21 on those chips (the NT9832x SDK's vendor_common.h), and
 * the vendor flows hand a decoded picture to the VPE with no UV swap
 * (its swap bit stays clear on a bound decoder -> VPE path, measured
 * with the stock NVR firmware) for the display, which shows the
 * capture's NV21 pictures the same way.
 * Each picture goes to the buffers of the job whose packet coded it (the
 * job's registers are kept until then): libavcodec returns pictures in
 * display order, held back for reordering, while the hardware writes a
 * job's own picture when the job ends, so a picture libavcodec holds is
 * made by replaying the packets since the last IRAP into a fresh decoder
 * and draining it. With hevc-16x2=on (the default), H.265 with a line
 * offset in 0x28C0 is written as the NA51103 hardware's 16x2 tiles
 * (nvt_h26xdec_put_tiled()), which the VPE reads as its source format 7
 * ("420HEVC"; NA51068's VPE321: 6) for the vendor firmware's
 * single-channel view; off, raster.  With
 * 0x1894 bit 0 set it also writes the reduced copy the preview windows
 * scale from (nvt_h26xdec_put_sub()): [11:8] its ratio per side, bit 12
 * compressed, Y / UV at 0x1898 / 0x189C at the line offsets of 0x18A0.
 * A compressed copy, which the VPE reads as its source format 3 (SCE),
 * is the nvt-sce.h stand-in.  One
 * decoder per picture size keeps the streams apart.  Without libavcodec
 * jobs complete with nothing written.  trace=on logs each list, every
 * access and the bitstream's head.
 *
 * check=on (the default; not on NA51090) checks every job's register
 * image against its access unit before it decodes it
 * (nvt-h26xdec-check.c: the sequence / picture words, the POC, the
 * reference tables and lists against the stream's decoded pictures, the
 * scaling matrices, the slice-related lengths).  A job whose image the
 * bitstream contradicts fails as the drivers see a failed picture: H.264
 * with 0x103C bit 2 (error) instead of bit 0 (done) and 0x1098 =
 * 0x80000000 | the window offset of the first word found wrong (bit 31 is
 * this model's); H.265 with AD's error register 0x211C = 0x80000000 |
 * that offset.  What was wrong is logged (-d guest_errors).  The picture
 * is still decoded and written.
 *
 * na51090=on is NA51090's layout (its h26xdec.ko v0.1.45): the list
 * wrapper at 0x8000; H.264 in two stages like H.265's, AD at 0x6000 and
 * BIN at 0x6800 (the list starts both, BIN last), each with its interrupt
 * enable at +0x38 and flags at +0x3C (bit 0 done, both written back to
 * clear; no 0x184C); 0x6004 the size, 0x602C the bitstream block, 0x6808
 * the strides x4, 0x6840 / 0x6844 the picture.  The reduced copy is the
 * "extra write" at 0x8040, for both codecs (nvt_h26xdec_put_extw()).
 *
 * na51068=on is NA51068's (NT98321 / NT98323, h26xdec.ko 0x00102b00 at
 * 0xFCB00000, SPI 27): the same blocks in a 16 KiB window.  Its handler
 * takes an H.264 job from the core's flags, so 0x103C & 0x1038 drive the
 * line once the job is done (0x184C is still set but not on the line:
 * the driver clears it before each job, never after).  Its reduced copy
 * is 0x1894 bit 0 on, bit 1 a quarter of the height (else half), bit 2 a
 * quarter of the width (else half), Y at 0x1898, UV at 0x189C, both at
 * the line offset in 0x18A0 [15:0].  Its H.265 list starts AD and BIN
 * together (no tiles): the job's bitstream block covers the access unit
 * from its start in 512 KiB pieces, its length in 0x20EC; the BIN stage's
 * 0x28DC enables the interrupt (0x20DC stays 0); the reduced copy is
 * 0x29D0 bit 0 on, bit 16 a quarter of the width, bit 17 of the height,
 * UV at 0x29D8, the line offset in 0x29DC [15:0].
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include "hw/misc/nvt-h26xdec-check.h"
#include "hw/misc/nvt-sce.h"

#ifdef NVT_H26XDEC_LIBAVCODEC
#include <libavcodec/avcodec.h>
#include <libavutil/frame.h>
#include <libavutil/pixfmt.h>
#endif

#define TYPE_NVT_H26XDEC "nvt-h26xdec"
OBJECT_DECLARE_SIMPLE_TYPE(NvtH26xDecState, NVT_H26XDEC)

#define DEC_SIZE            0xA000
#define CORE_INT_STS        0x0034
#define CORE_INT_MASK       0x003C
#define AUX_BASE            0x1800
#define AUX_INT_ACK         (AUX_BASE + 0x48)
#define AUX_INT_STS         (AUX_BASE + 0x4C)
#define LL_BASE             0x3000
#define LL_CTRL             0x00                /* from the list's base */
#define LL_ADDR             0x04
#define LL_RESET_STS        0x08
#define LL_LAST_CMD         0x18
#define LL_LAST_VAL         0x1C
#define LL_REGS             0x40

#define H264_CTRL           0x1000
#define H264_INT_FLG        0x103C
#define BIN_CTRL            0x1814
#define CTRL_RESET          1
#define CTRL_START          2
#define CTRL_DONE           (1u << 16)
#define H264_INT_DONE       1
#define H264_INT_ERROR      4
#define H264_ERR_STATUS     0x1098
#define HEVC_AD_ERR         0x211C
#define CHECK_FAILED        0x80000000u     /* + the offset found wrong */

#define H264_SIZE           0x1004
#define H264_STRIDE         0x1008
#define H264_BS_DESC        0x102C
#define H264_OUT_Y          0x1040
#define H264_OUT_UV         0x1044
#define SUB_CTRL            0x1894
#define SUB_Y               0x1898
#define SUB_UV              0x189C
#define SUB_STRIDE          0x18A0
#define H264_INT_EN         0x1038
#define H264_INT_MASK       0x1F
#define D68_SIZE            0x4000

#define HEVC_AD_CTRL        0x2000
#define HEVC_BS_DESC        0x2094
#define HEVC_INT_EN         0x20DC
#define HEVC_AU_LEN         0x20EC
#define HEVC_BIN_INT_EN     0x28DC
#define HEVC_SUB_UV         0x29D8
#define HEVC_SUB_STRIDE     0x29DC
#define HEVC_BIN_CTRL       0x2800
#define HEVC_SIZE           0x2804
#define HEVC_OUT_Y          0x28B8
#define HEVC_OUT_UV         0x28BC
#define HEVC_LINE_OFS       0x28C0
#define HEVC_SUB_CTRL       0x29D0
#define HEVC_SUB_Y          0x29D4

/* NA51090 (na51090=on): H.264's two stages, the list, the extra write */
#define D90_LL_BASE         0x8000
#define D90_H264_AD         0x6000
#define D90_H264_SIZE       0x6004
#define D90_H264_BS_DESC    0x602C
#define D90_H264_INT_EN     0x6038
#define D90_H264_INT_FLG    0x603C
#define D90_H264_BIN        0x6800
#define D90_H264_STRIDE     0x6808
#define D90_BIN_INT_EN      0x6838
#define D90_BIN_INT_FLG     0x683C
#define D90_H264_OUT_Y      0x6840
#define D90_H264_OUT_UV     0x6844
#define EXTW_CTRL           0x8040
#define EXTW_Y              0x8044
#define EXTW_UV             0x8048
#define EXTW_STRIDE         0x804C
#define EXTW_SCALE_INT      0x8050
#define EXTW_SCALE_Y        0x8054
#define EXTW_CMP            (1u << 2)
#define HEVC_PS_MAX         4096
#define BS_MAX              (4 * MiB)
#define DEC_CTXS            16

#define LL_OP_WRITE         0x0
#define LL_OP_WAIT          0x8
#define LL_OP_LINK          0xC

#define LL_CTRL_RESET       1
#define LL_CTRL_FIRE        2
#define LL_RESET_DONE       (1u << 31)
#define LL_FINAL            0xFFFFFFF0u
#define LL_MAX_CMDS         65536

/* Where each codec's job keeps what the model reads. */
typedef struct NvtDecRegs {
    uint32_t bs_desc, size, stride, out_y, out_uv, sub_ctrl, sub_y;
    bool hevc;
    int stride_shift;                   /* NA51090's strides are x4 */
    bool extw;                          /* the reduced copy is 0x8040's */
} NvtDecRegs;

static const NvtDecRegs nvt_h264_regs = {
    H264_BS_DESC, H264_SIZE, H264_STRIDE, H264_OUT_Y, H264_OUT_UV,
    SUB_CTRL, SUB_Y, false, 0, false,
};

/* H.265 has no stride register the model knows: its planes are packed. */
static const NvtDecRegs nvt_hevc_regs = {
    HEVC_BS_DESC, HEVC_SIZE, 0, HEVC_OUT_Y, HEVC_OUT_UV,
    HEVC_SUB_CTRL, HEVC_SUB_Y, true, 0, false,
};

static const NvtDecRegs nvt_h264_regs_90 = {
    D90_H264_BS_DESC, D90_H264_SIZE, D90_H264_STRIDE, D90_H264_OUT_Y,
    D90_H264_OUT_UV, 0, 0, false, 2, true,
};

static const NvtDecRegs nvt_hevc_regs_90 = {
    HEVC_BS_DESC, HEVC_SIZE, 0, HEVC_OUT_Y, HEVC_OUT_UV, 0, 0, true, 0,
    true,
};

#ifdef NVT_H26XDEC_LIBAVCODEC
/*
 * A job whose picture libavcodec has not returned yet: the registers it
 * was started with (where its picture goes), until the picture comes.
 */
#define DEC_PENDING         16
/*
 * The packets since the last IRAP kept for replays.  The cap bounds a
 * replay's cost; past it, until the next IRAP, a held picture still goes
 * to its own job's buffers, when libavcodec releases it (a job or more
 * late).  Streams without reordering are never held, never replayed.
 */
#define DEC_HIST_MAX        64
#define DEC_HIST_BYTES      (16 * MiB)

typedef struct NvtDecPending {
    int64_t pts;
    uint32_t *regs;                     /* snapshot, DEC_SIZE bytes */
    bool written;
} NvtDecPending;

typedef struct NvtDecPkt {
    int64_t pts;
    uint8_t *data;
    size_t len;
} NvtDecPkt;

typedef struct NvtDecCtx {
    AVCodecContext *ctx;
    uint32_t key;                       /* the job's 0x1004 or 0x2804 */
    uint32_t chan;                      /* and its bitstream block */
    bool hevc;
    uint32_t used;
    int64_t seq;                        /* pts of the next packet */
    NvtDecPending pend[DEC_PENDING];
    NvtDecPkt hist[DEC_HIST_MAX];       /* for replays, from an IRAP */
    int nhist;
    size_t hist_bytes;
    bool hist_ok;                       /* hist starts at an IRAP */
} NvtDecCtx;
#endif

struct NvtH26xDecState {
    SysBusDevice parent_obj;

#ifdef NVT_H26XDEC_LIBAVCODEC
    NvtDecCtx dec[DEC_CTXS];
    AVPacket *pkt;
    AVFrame *frame;
    uint32_t tick;
#endif

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *done;
    uint32_t regs[DEC_SIZE / 4];
    uint32_t jobs;
    bool hevc_job;                      /* the list in flight is H.265's */
    bool hevc_irq;                      /* its done, not yet taken */
    bool ll_ok;                         /* the list ran to its end */
    bool h264_job;                      /* NA51090: an H.264 job ran */
    bool h264_irq;                      /* NA51068: its done, not yet taken */
    bool trace;
    bool na51090;
    bool na51068;
    bool nv21;                          /* 4:2:0 chroma pairs Cr first */
    bool hevc_16x2;                     /* H.265 output as 16x2 tiles */
    bool check;                         /* check the register images */
    NvtDecCheck *chk;                   /* not migrated: from the IRAPs */
    uint32_t ll_base;
};

static uint32_t *reg(NvtH26xDecState *s, hwaddr off)
{
    return &s->regs[off / 4];
}

static void nvt_h26xdec_update_irq(NvtH26xDecState *s)
{
    bool aux = !s->na51068 && (*reg(s, AUX_INT_STS) & 1) != 0;
    bool flg = s->na51068 && s->h264_irq &&
        (*reg(s, H264_INT_FLG) & *reg(s, H264_INT_EN) & H264_INT_MASK);
    bool core = (*reg(s, CORE_INT_STS) & *reg(s, CORE_INT_MASK) & 0x707) != 0;
    bool hevc = s->hevc_irq && (*reg(s, HEVC_INT_EN) ||
                                (s->na51068 && *reg(s, HEVC_BIN_INT_EN)));
    bool h264 = s->na51090 &&
        ((*reg(s, D90_H264_INT_FLG) & *reg(s, D90_H264_INT_EN)) ||
         (*reg(s, D90_BIN_INT_FLG) & *reg(s, D90_BIN_INT_EN)));

    qemu_set_irq(s->irq, aux || flg || core || hevc || h264);
}

static void nvt_h26xdec_dump(NvtH26xDecState *s, const char *what, hwaddr a)
{
    uint8_t buf[32];
    char hex[sizeof(buf) * 2 + 1];
    int i;

    address_space_read(&address_space_memory, a, MEMTXATTRS_UNSPECIFIED,
                       buf, sizeof(buf));
    for (i = 0; i < sizeof(buf); i++) {
        sprintf(hex + 2 * i, "%02x", buf[i]);
    }
    qemu_log("nvt-h26xdec: job %u %s @%08" HWADDR_PRIx ": %s\n", s->jobs,
             what, a, hex);
}

/* The NAL unit type of the unit whose header starts at p. */
static int nvt_hevc_nal_type(const uint8_t *p)
{
    return (p[0] >> 1) & 0x3F;
}

/*
 * The H.265 job points at the picture's first slice, past the parameter
 * sets the driver has parsed, and gives its buffer's size rather than the
 * picture's.  The access unit is stored whole, so the units just before
 * the slice -- up to the previous picture's slice -- are this picture's
 * VPS, SPS, PPS and SEI.  Returns where they start, at most
 * HEVC_PS_MAX bytes back; the slice itself when there are none.
 */
static hwaddr nvt_hevc_prefix(hwaddr slice)
{
    uint8_t buf[HEVC_PS_MAX];
    size_t n = MIN(slice, (hwaddr)HEVC_PS_MAX);
    hwaddr start = slice;
    size_t end = n;
    ssize_t i;

    if (!n) {
        return slice;
    }
    address_space_read(&address_space_memory, slice - n,
                       MEMTXATTRS_UNSPECIFIED, buf, n);
    for (i = (ssize_t)n - 4; i >= 0; i--) {
        int t;

        if (buf[i] || buf[i + 1] || buf[i + 2] != 1 || i + 4 >= end) {
            continue;
        }
        t = nvt_hevc_nal_type(buf + i + 3);
        if (t < 32 || t > 40) {
            break;                      /* the previous picture, or junk */
        }
        start = slice - n + i;
        end = i;
    }
    return start;
}

/*
 * How much of the buffer at p is the picture: its first slice and any
 * further slices of the same picture, up to the next unit that is not.
 */
static size_t nvt_hevc_au_len(const uint8_t *p, size_t len)
{
    size_t i, first = 0;

    /* past the parameter sets and SEI an access unit may start with */
    for (i = 0; i + 4 < len; i++) {
        if (!p[i] && !p[i + 1] && p[i + 2] == 1 &&
            nvt_hevc_nal_type(p + i + 3) < 32) {
            first = i;
            break;
        }
    }
    for (i = first + 3; i + 5 < len; i++) {
        int t;

        if (p[i] || p[i + 1] || p[i + 2] != 1) {
            continue;
        }
        t = nvt_hevc_nal_type(p + i + 3);
        if (t >= 32 || (p[i + 5] & 0x80)) {
            return i;                   /* first_slice_segment_in_pic_flag */
        }
    }
    return len;
}

#ifdef NVT_H26XDEC_LIBAVCODEC
/*
 * The decoder for this stream, the least used recycled.  A stream is a
 * channel's: the driver keeps a bitstream block per channel (0x102C /
 * 0x2094 point at it), so two cameras of one size get a decoder each.
 */
static AVCodecContext *nvt_h26xdec_open(bool hevc)
{
    const AVCodec *codec = avcodec_find_decoder(hevc ? AV_CODEC_ID_HEVC :
                                                AV_CODEC_ID_H264);
    AVCodecContext *c;

    if (!codec) {
        return NULL;
    }
    c = avcodec_alloc_context3(codec);
    c->flags |= AV_CODEC_FLAG_LOW_DELAY;
    c->thread_count = 1;
    if (avcodec_open2(c, codec, NULL) < 0) {
        avcodec_free_context(&c);
        return NULL;
    }
    return c;
}

static void nvt_h26xdec_hist_clear(NvtDecCtx *d)
{
    int i;

    for (i = 0; i < d->nhist; i++) {
        g_free(d->hist[i].data);
    }
    d->nhist = 0;
    d->hist_bytes = 0;
    d->hist_ok = false;
}

static void nvt_h26xdec_ctx_clear(NvtDecCtx *d)
{
    int i;

    for (i = 0; i < DEC_PENDING; i++) {
        g_free(d->pend[i].regs);
        d->pend[i].regs = NULL;
    }
    nvt_h26xdec_hist_clear(d);
    d->seq = 0;
}

static NvtDecCtx *nvt_h26xdec_ctx(NvtH26xDecState *s, uint32_t key,
                                       uint32_t chan, bool hevc)
{
    NvtDecCtx *d = NULL;
    const AVCodec *codec;
    int i;

    for (i = 0; i < DEC_CTXS; i++) {
        if (s->dec[i].ctx && s->dec[i].key == key &&
            s->dec[i].chan == chan && s->dec[i].hevc == hevc) {
            d = &s->dec[i];
            break;
        }
        if (!d || !s->dec[i].ctx || s->dec[i].used < d->used) {
            d = &s->dec[i];
        }
    }
    d->used = ++s->tick;
    if (d->ctx && d->key == key && d->chan == chan && d->hevc == hevc) {
        return d;
    }
    avcodec_free_context(&d->ctx);
    nvt_h26xdec_ctx_clear(d);
    codec = avcodec_find_decoder(hevc ? AV_CODEC_ID_HEVC : AV_CODEC_ID_H264);
    if (!codec) {
        return NULL;
    }
    d->ctx = nvt_h26xdec_open(hevc);
    if (!d->ctx) {
        return NULL;
    }
    d->key = key;
    d->chan = chan;
    d->hevc = hevc;
    return d;
}

/*
 * H.265 on NA51103 writes 16x2 tiles: a "line" (the line offset in 0x28C0,
 * [15:0] Y, [31:16] UV) holds two picture rows, as 32-byte tiles of 16
 * bytes of the upper row then 16 of the lower, left to right; UV the same
 * with Cb/Cr pairs, UV at the driver's 0x28BC (Y + the 64-aligned width x
 * the 64-aligned height). The reader is the VPE: kflow_vpe turns the
 * buffer type (0x13) into kdrv_vpe's "420HEVC", source format 7 in 0x008
 * [12:10] (VPE321: 6); it is given the base, the aligned size (a height
 * that is a multiple of 4) and crops at even x / y, and finds the bytes
 * itself, so no driver gives away the order inside a tile: that is this
 * model's, and nvt-engine reads it back the same way (as open_h26xdec's
 * tests do).
 */
static void nvt_h26xdec_put_tiled(hwaddr base, uint32_t line_ofs,
                                  const uint8_t *const *rows, int nrows,
                                  int bytes)
{
    int tiles = (bytes + 15) / 16;
    g_autofree uint8_t *buf = g_malloc0((size_t)tiles * 32);
    int r, t;

    for (r = 0; r < nrows; r += 2) {
        for (t = 0; t < tiles; t++) {
            int n = MIN(16, bytes - 16 * t);

            memset(buf + 32 * t, 0, 32);
            memcpy(buf + 32 * t, rows[r] + 16 * t, n);
            if (r + 1 < nrows) {
                memcpy(buf + 32 * t + 16, rows[r + 1] + 16 * t, n);
            }
        }
        dma_memory_write(&address_space_memory,
                         base + (hwaddr)(r / 2) * line_ofs, buf, tiles * 32,
                         MEMTXATTRS_UNSPECIFIED);
    }
}

/*
 * The plane (of libavcodec's YUV 4:2:0: 1 U, 2 V) whose sample is the
 * first of a chroma pair: Cb, or Cr with yuv420-nv21
 */
static int nvt_h26xdec_c0(const NvtH26xDecState *s)
{
    return s->nv21 ? 2 : 1;
}

static void nvt_h26xdec_put_picture_tiled(NvtH26xDecState *s, AVFrame *f,
                                          uint32_t ofs)
{
    hwaddr y = *reg(s, HEVC_OUT_Y), uv = *reg(s, HEVC_OUT_UV);
    int w = f->width & ~1, h = f->height & ~1, r, x;
    g_autofree const uint8_t **rows = g_new(const uint8_t *, h);
    g_autofree uint8_t *c = g_malloc((size_t)w * (h / 2));
    int c0 = nvt_h26xdec_c0(s), c1 = 3 - c0;

    if (s->trace) {
        qemu_log("nvt-h26xdec: job %u picture %dx%d 16x2 -> y %08" HWADDR_PRIx
                 " uv %08" HWADDR_PRIx " line %u/%u\n", s->jobs, w, h, y, uv,
                 ofs & 0xFFFF, ofs >> 16);
    }
    for (r = 0; r < h; r++) {
        rows[r] = f->data[0] + r * f->linesize[0];
    }
    nvt_h26xdec_put_tiled(y, ofs & 0xFFFF, rows, h, w);
    for (r = 0; r < h / 2; r++) {
        uint8_t *l = c + (size_t)r * w;

        for (x = 0; x < w / 2; x++) {
            l[2 * x] = f->data[c0][r * f->linesize[c0] + x];
            l[2 * x + 1] = f->data[c1][r * f->linesize[c1] + x];
        }
        rows[r] = l;
    }
    nvt_h26xdec_put_tiled(uv, (ofs >> 16) ? (ofs >> 16) : (ofs & 0xFFFF),
                          rows, h / 2, w);
}

/* The picture to the job's buffers: Y, then the chroma pairs. */
static void nvt_h26xdec_put_picture(NvtH26xDecState *s,
                                    const NvtDecRegs *rs, AVFrame *f)
{
    int c0 = nvt_h26xdec_c0(s), c1 = 3 - c0;
    uint32_t stride = rs->stride ? *reg(s, rs->stride) : 0;
    uint32_t ys = (stride & 0xFFFF) >> rs->stride_shift;
    uint32_t cs = (stride >> 16) >> rs->stride_shift;
    hwaddr y = *reg(s, rs->out_y), uv = *reg(s, rs->out_uv);
    g_autofree uint8_t *line = NULL;
    int r, x, w = f->width, h = f->height;

    if (rs->hevc && s->hevc_16x2 && !s->na51090 && *reg(s, HEVC_LINE_OFS)) {
        nvt_h26xdec_put_picture_tiled(s, f, *reg(s, HEVC_LINE_OFS));
        return;
    }
    ys = ys ? ys : w;
    cs = cs ? cs : ys;
    if (s->trace) {
        qemu_log("nvt-h26xdec: job %u picture %dx%d -> y %08" HWADDR_PRIx
                 " uv %08" HWADDR_PRIx " stride %u/%u\n", s->jobs, w, h, y,
                 uv, ys, cs);
    }
    w = MIN(w, (int)ys);
    for (r = 0; r < h; r++) {
        dma_memory_write(&address_space_memory, y + (hwaddr)r * ys,
                         f->data[0] + r * f->linesize[0], w,
                         MEMTXATTRS_UNSPECIFIED);
    }
    line = g_malloc(w);
    for (r = 0; r < h / 2; r++) {
        for (x = 0; x < w / 2; x++) {
            line[2 * x] = f->data[c0][r * f->linesize[c0] + x];
            line[2 * x + 1] = f->data[c1][r * f->linesize[c1] + x];
        }
        dma_memory_write(&address_space_memory, uv + (hwaddr)r * cs, line,
                         w & ~1, MEMTXATTRS_UNSPECIFIED);
    }
}

/*
 * NA51068's reduced copy: nearest neighbour, Y then the chroma pairs, a
 * half or a quarter each way (0x1894 bits 2 / 1; H.265 0x29D0 bits 16 / 17).
 */
static void nvt_h26xdec_put_sub68(NvtH26xDecState *s, const NvtDecRegs *rs,
                                  AVFrame *f)
{
    int c0 = nvt_h26xdec_c0(s), c1 = 3 - c0;
    uint32_t ctrl = *reg(s, rs->sub_ctrl);
    bool hq = rs->hevc ? (ctrl >> 16) & 1 : (ctrl >> 2) & 1;
    bool vq = rs->hevc ? (ctrl >> 17) & 1 : (ctrl >> 1) & 1;
    int sw = f->width >> (hq ? 2 : 1);
    int sh = f->height >> (vq ? 2 : 1);
    hwaddr y = *reg(s, rs->sub_y);
    hwaddr uv = *reg(s, rs->hevc ? HEVC_SUB_UV : SUB_UV);
    hwaddr stride = *reg(s, rs->hevc ? HEVC_SUB_STRIDE : SUB_STRIDE) & 0xFFFF;
    g_autofree uint8_t *line = NULL;
    int r, x;

    if (!(ctrl & 1) || sw < 2 || sh < 2 || !y || stride < (hwaddr)sw) {
        return;
    }
    line = g_malloc(sw);
    for (r = 0; r < sh; r++) {
        const uint8_t *src = f->data[0] + (r * f->height / sh) * f->linesize[0];

        for (x = 0; x < sw; x++) {
            line[x] = src[x * f->width / sw];
        }
        dma_memory_write(&address_space_memory, y + r * stride, line, sw,
                         MEMTXATTRS_UNSPECIFIED);
    }
    for (r = 0; r < sh / 2; r++) {
        int sr = r * (f->height / 2) / (sh / 2);

        for (x = 0; x < sw / 2; x++) {
            int sx = x * (f->width / 2) / (sw / 2);

            line[2 * x] = f->data[c0][sr * f->linesize[c0] + sx];
            line[2 * x + 1] = f->data[c1][sr * f->linesize[c1] + sx];
        }
        dma_memory_write(&address_space_memory, uv + r * stride, line,
                         sw & ~1, MEMTXATTRS_UNSPECIFIED);
    }
}

/*
 * NA51103's reduced copy, as h26xdec.ko programs it (0x1894..0x18A0; H.265
 * 0x29D0..0x29DC the same): bit 0 on, [11:8] the ratio per side of the
 * macroblock-aligned picture (0 1/4, 1 1/2, 2 5/8, 3 3/4), bit 12
 * compressed; Y at 0x1898, UV at 0x189C, line offsets 0x18A0 [15:0] (Y)
 * and [31:16] (UV; 0: the Y one).  A compressed copy is HDAL's YUV420
 * SCE, which the VPE reads as its source format 3: stored as the
 * nvt-sce.h stand-in, the line offset the driver gives it.  Nearest
 * neighbour; the rows past the picture repeat its last one.
 */
static void nvt_h26xdec_put_sub(NvtH26xDecState *s, const NvtDecRegs *rs,
                                AVFrame *f)
{
    static const uint8_t eighths[] = { 2, 4, 5, 6 };
    int c0 = nvt_h26xdec_c0(s), c1 = 3 - c0;
    uint32_t ctrl = *reg(s, rs->sub_ctrl), code = (ctrl >> 8) & 0xF;
    hwaddr y = *reg(s, rs->sub_y), uv = *reg(s, rs->sub_y + 4);
    uint32_t ys = *reg(s, rs->sub_y + 8) & 0xFFFF;
    uint32_t cs = *reg(s, rs->sub_y + 8) >> 16;
    bool cmp = ctrl & (1u << 12);
    uint32_t aw = ROUND_UP(f->width, 16), ah = ROUND_UP(f->height, 16);
    uint32_t dw, dh, n, r, x;
    g_autofree uint8_t *line = NULL, *pk = NULL;

    if (s->na51068) {
        nvt_h26xdec_put_sub68(s, rs, f);
        return;
    }
    if (!(ctrl & 1)) {
        return;
    }
    if (code >= ARRAY_SIZE(eighths)) {
        qemu_log_mask(LOG_UNIMP, "nvt-h26xdec: reduced copy ratio code %u "
                      "not modelled\n", code);
        return;
    }
    dw = (aw * eighths[code] / 8) & ~1u;
    dh = (ah * eighths[code] / 8) & ~1u;
    n = cmp ? nvt_sce_line(dw) : dw;
    cs = cs ? cs : ys;
    if (!y || !uv || dw < 2 || dh < 2) {
        return;
    }
    if (ys < n || cs < n) {
        qemu_log_mask(LOG_GUEST_ERROR, "nvt-h26xdec: reduced copy %ux%u: "
                      "line offsets %u / %u, short of %u\n", dw, dh, ys, cs, n);
        return;
    }
    line = g_malloc(dw);
    pk = g_malloc(n + 2);
    for (r = 0; r < dh; r++) {
        uint32_t sr = MIN(r * ah / dh, (uint32_t)f->height - 1);
        const uint8_t *src = f->data[0] + sr * f->linesize[0];

        for (x = 0; x < dw; x++) {
            line[x] = src[MIN(x * aw / dw, (uint32_t)f->width - 1)];
        }
        if (cmp) {
            nvt_sce_pack(line, dw, pk, false);
        }
        dma_memory_write(&address_space_memory, y + (hwaddr)r * ys,
                         cmp ? pk : line, n, MEMTXATTRS_UNSPECIFIED);
    }
    for (r = 0; r < dh / 2; r++) {
        uint32_t sr = MIN(r * ah / dh, (uint32_t)(f->height / 2) - 1);

        for (x = 0; x < dw / 2; x++) {
            uint32_t sx = MIN(x * aw / dw, (uint32_t)(f->width / 2) - 1);

            line[2 * x] = f->data[c0][sr * f->linesize[c0] + sx];
            line[2 * x + 1] = f->data[c1][sr * f->linesize[c1] + sx];
        }
        if (cmp) {
            /* an odd stand-in line keeps its last byte: give it one */
            pk[n - 1] = 0;
            nvt_sce_pack(line, dw, pk, true);
        }
        dma_memory_write(&address_space_memory, uv + (hwaddr)r * cs,
                         cmp ? pk : line, n, MEMTXATTRS_UNSPECIFIED);
    }
}

/*
 * NA51090's reduced copy, the "extra write" at 0x8040: 0x8040 bit 0 on,
 * 0x8044 / 0x8048 its Y / UV, 0x804C the strides ([15:0] Y, [31:16] UV),
 * and the scale factors, (source - 1) / (copy - 1) in 16.16: the integer
 * parts in 0x8050 ([3:0] across, [11:8] down, for Y), the fractions in
 * 0x8054 ([15:0] across, [31:16] down).  The copy's size comes back from
 * them.  With bit 2 the hardware stores the copy compressed, in about
 * 3/4 of its width (the stride the driver gives is that); this model
 * then stores each row resampled to the stride instead, its own stand-in
 * that nvt-engine's scaler (na51090=on) stretches back.
 */
static void nvt_h26xdec_put_extw(NvtH26xDecState *s, AVFrame *f)
{
    uint32_t ctrl = *reg(s, EXTW_CTRL);
    uint32_t si = *reg(s, EXTW_SCALE_INT), sf = *reg(s, EXTW_SCALE_Y);
    uint64_t fx = ((uint64_t)(si & 0xF) << 16) | (sf & 0xFFFF);
    uint64_t fy = ((uint64_t)((si >> 8) & 0xF) << 16) | (sf >> 16);
    hwaddr y = *reg(s, EXTW_Y), uv = *reg(s, EXTW_UV);
    uint32_t ys = *reg(s, EXTW_STRIDE) & 0xFFFF;
    uint32_t cs = *reg(s, EXTW_STRIDE) >> 16;
    g_autofree uint8_t *line = NULL;
    int dw, dh, sw, r, x;

    /* a reduced copy: a factor below 1 (a copy larger than its source) is
     * not one the driver programs */
    if (!(ctrl & 1) || fx < 0x10000 || fy < 0x10000 || !y || !ys) {
        return;
    }
    dw = (((uint64_t)(f->width - 1) << 16) + fx / 2) / fx + 1;
    dh = (((uint64_t)(f->height - 1) << 16) + fy / 2) / fy + 1;
    sw = (ctrl & EXTW_CMP) ? ys : MIN(dw, (int)ys);
    sw &= ~1;
    cs = cs ? cs : ys;
    if (s->trace) {
        qemu_log("nvt-h26xdec: job %u extw %dx%d (%d stored) -> y %08"
                 HWADDR_PRIx " uv %08" HWADDR_PRIx " stride %u/%u\n",
                 s->jobs, dw, dh, sw, y, uv, ys, cs);
    }
    if (sw < 2 || dh < 2) {
        return;
    }
    line = g_malloc(sw);
    for (r = 0; r < dh; r++) {
        const uint8_t *src = f->data[0] +
            (int64_t)r * f->height / dh * f->linesize[0];

        for (x = 0; x < sw; x++) {
            line[x] = src[(int64_t)x * f->width / sw];
        }
        dma_memory_write(&address_space_memory, y + (hwaddr)r * ys, line, sw,
                         MEMTXATTRS_UNSPECIFIED);
    }
    for (r = 0; r < dh / 2; r++) {
        int64_t sr = (int64_t)r * (f->height / 2) / (dh / 2);

        for (x = 0; x < sw / 2; x++) {
            int64_t sx = (int64_t)x * (f->width / 2) / (sw / 2);

            line[2 * x] = f->data[1][sr * f->linesize[1] + sx];
            line[2 * x + 1] = f->data[2][sr * f->linesize[2] + sx];
        }
        dma_memory_write(&address_space_memory, uv + (hwaddr)r * cs, line,
                         sw, MEMTXATTRS_UNSPECIFIED);
    }
}

/* Whether the access unit starts a new sequence (IDR, or an H.265 IRAP). */
static bool nvt_h26xdec_is_irap(const uint8_t *p, size_t len, bool hevc)
{
    size_t i;

    for (i = 0; i + 4 < len; i++) {
        int t;

        if (p[i] || p[i + 1] || p[i + 2] != 1) {
            continue;
        }
        if (!hevc) {
            t = p[i + 3] & 0x1F;
            if (t == 5) {
                return true;
            }
            if (t == 1) {
                return false;
            }
        } else {
            t = nvt_hevc_nal_type(p + i + 3);
            if (t < 32) {
                return t >= 16 && t <= 23;
            }
        }
    }
    return false;
}

/* Write a picture to where the job that coded it was told to put it. */
static void nvt_h26xdec_put_job(NvtH26xDecState *s, const NvtDecRegs *rs,
                                const uint32_t *snap, AVFrame *f)
{
    g_autofree uint32_t *now = g_memdup2(s->regs, DEC_SIZE);

    /* both writers take 8-bit planar 4:2:0, as the NVR's streams */
    if (f->format != AV_PIX_FMT_YUV420P && f->format != AV_PIX_FMT_YUVJ420P) {
        return;
    }
    memcpy(s->regs, snap, DEC_SIZE);
    nvt_h26xdec_put_picture(s, rs, f);
    if (rs->extw) {
        nvt_h26xdec_put_extw(s, f);
    } else {
        nvt_h26xdec_put_sub(s, rs, f);
    }
    memcpy(s->regs, now, DEC_SIZE);
}

static NvtDecPending *nvt_h26xdec_pending(NvtDecCtx *d, int64_t pts)
{
    int i;

    for (i = 0; i < DEC_PENDING; i++) {
        if (d->pend[i].regs && d->pend[i].pts == pts) {
            return &d->pend[i];
        }
    }
    return NULL;
}

/* A frame out of libavcodec: to its job's buffers, unless already there. */
static void nvt_h26xdec_deliver(NvtH26xDecState *s, const NvtDecRegs *rs,
                                NvtDecCtx *d, AVFrame *f)
{
    int64_t pts = f->pts != AV_NOPTS_VALUE ? f->pts : f->best_effort_timestamp;
    NvtDecPending *p = nvt_h26xdec_pending(d, pts);

    if (!p) {
        return;                         /* its job is gone (recycled) */
    }
    if (!p->written) {
        nvt_h26xdec_put_job(s, rs, p->regs, f);
    }
    g_free(p->regs);
    p->regs = NULL;
}

/*
 * libavcodec holds pictures back for reordering; the hardware writes each
 * job's picture when the job ends. A held picture is produced by replaying
 * the packets since the last IRAP into a fresh decoder and draining it.
 */
static void nvt_h26xdec_replay(NvtH26xDecState *s, const NvtDecRegs *rs,
                               NvtDecCtx *d, NvtDecPending *own)
{
    AVCodecContext *c = nvt_h26xdec_open(d->hevc);
    AVPacket *pkt = av_packet_alloc();
    AVFrame *f = av_frame_alloc();
    int i, ret;

    for (i = 0; c && pkt && f && i <= d->nhist && !own->written; i++) {
        if (i < d->nhist) {
            if (av_new_packet(pkt, d->hist[i].len) < 0) {
                break;
            }
            memcpy(pkt->data, d->hist[i].data, d->hist[i].len);
            pkt->pts = d->hist[i].pts;
            ret = avcodec_send_packet(c, pkt);
            av_packet_unref(pkt);
        } else {
            ret = avcodec_send_packet(c, NULL);     /* drain */
        }
        if (ret < 0) {
            continue;
        }
        while (avcodec_receive_frame(c, f) >= 0) {
            int64_t pts = f->pts != AV_NOPTS_VALUE ? f->pts :
                          f->best_effort_timestamp;

            if (pts == own->pts && !own->written) {
                nvt_h26xdec_put_job(s, rs, own->regs, f);
                own->written = true;
            }
            av_frame_unref(f);
        }
    }
    av_frame_free(&f);
    av_packet_free(&pkt);
    avcodec_free_context(&c);
}

static void nvt_h26xdec_decode(NvtH26xDecState *s, const NvtDecRegs *rs,
                               const uint8_t *au, size_t len)
{
    NvtDecCtx *d;
    NvtDecPending *own = NULL;
    uint32_t i;
    int64_t pts;

    d = nvt_h26xdec_ctx(s, *reg(s, rs->size), *reg(s, rs->bs_desc),
                        rs->hevc);
    if (!d || av_new_packet(s->pkt, len) < 0) {
        return;
    }
    memcpy(s->pkt->data, au, len);

    /* the packets since the last IRAP, for replays */
    if (nvt_h26xdec_is_irap(s->pkt->data, len, rs->hevc)) {
        nvt_h26xdec_hist_clear(d);
        d->hist_ok = true;
    }
    pts = d->seq++;
    if (d->hist_ok) {
        if (d->nhist == DEC_HIST_MAX || d->hist_bytes + len > DEC_HIST_BYTES) {
            nvt_h26xdec_hist_clear(d);
        } else {
            d->hist[d->nhist].data = g_memdup2(s->pkt->data, len);
            d->hist[d->nhist].len = len;
            d->hist[d->nhist].pts = pts;
            d->nhist++;
            d->hist_bytes += len;
        }
    }
    /* this job's target: a free slot, or the oldest */
    for (i = 0; i < DEC_PENDING; i++) {
        if (!d->pend[i].regs) {
            own = &d->pend[i];
            break;
        }
        if (!own || d->pend[i].pts < own->pts) {
            own = &d->pend[i];
        }
    }
    g_free(own->regs);
    own->regs = g_memdup2(s->regs, DEC_SIZE);
    own->pts = pts;
    own->written = false;

    s->pkt->pts = pts;
    if (avcodec_send_packet(d->ctx, s->pkt) >= 0) {
        while (avcodec_receive_frame(d->ctx, s->frame) >= 0) {
            nvt_h26xdec_deliver(s, rs, d, s->frame);
            av_frame_unref(s->frame);
        }
    }
    av_packet_unref(s->pkt);
    if (own->regs && own->pts == pts && !own->written && d->hist_ok) {
        nvt_h26xdec_replay(s, rs, d, own);
    }
}
#endif

/*
 * The job's access unit, as the bitstream block it was given reads: the
 * block is {count, {address, length}[count]}, the pieces read in order (a
 * bitstream that wrapped its ring buffer comes in two); for H.265 on
 * NA51103 with the parameter sets in front of the first slice (see
 * nvt_hevc_prefix()) and up to the picture's last slice.  NULL when there
 * is none.
 */
static uint8_t *nvt_h26xdec_read_au(NvtH26xDecState *s, const NvtDecRegs *rs,
                                    size_t *plen)
{
    uint32_t desc[1 + 2 * 64];
    hwaddr start, first;
    size_t len = 0, pre, off;
    uint32_t n, i;
    uint8_t *au;

    address_space_read(&address_space_memory, *reg(s, rs->bs_desc),
                       MEMTXATTRS_UNSPECIFIED, desc, sizeof(desc));
    n = le32_to_cpu(desc[0]);
    n = MIN(MAX(n, 1), 64);
    for (i = 0; i < n; i++) {
        desc[1 + 2 * i] = le32_to_cpu(desc[1 + 2 * i]);
        desc[2 + 2 * i] = le32_to_cpu(desc[2 + 2 * i]);
        if (!desc[2 + 2 * i] || len + desc[2 + 2 * i] > BS_MAX) {
            break;
        }
        len += desc[2 + 2 * i];
    }
    n = i;
    if (!n) {
        return NULL;
    }
    /*
     * H.265's pieces are 512 KiB each: the data ends at eced_max_dec_len
     * (AD 0x0EC, the access unit's size as user space gave it), not at
     * whatever follows the access unit in memory
     */
    if (rs->hevc && *reg(s, HEVC_AU_LEN) &&
        *reg(s, HEVC_AU_LEN) != UINT32_MAX && *reg(s, HEVC_AU_LEN) < len) {
        size_t left = *reg(s, HEVC_AU_LEN);

        for (i = 0; i < n && left; i++) {
            desc[2 + 2 * i] = MIN(desc[2 + 2 * i], left);
            left -= desc[2 + 2 * i];
        }
        n = i;
        len = *reg(s, HEVC_AU_LEN);
    }
    first = desc[1];
    /* NA51068's block starts at the access unit: nothing before it */
    start = rs->hevc && !s->na51068 ? nvt_hevc_prefix(first) : first;
    pre = first - start;
    au = g_malloc(len + pre);
    address_space_read(&address_space_memory, start, MEMTXATTRS_UNSPECIFIED,
                       au, pre);
    for (off = pre, i = 0; i < n; i++) {
        address_space_read(&address_space_memory, desc[1 + 2 * i],
                           MEMTXATTRS_UNSPECIFIED, au + off, desc[2 + 2 * i]);
        off += desc[2 + 2 * i];
    }
    len += pre;
    if (rs->hevc) {
        len = pre + nvt_hevc_au_len(au + pre, len - pre);
    }
    if (s->trace) {
        qemu_log("nvt-h26xdec: job %u %s %u bytes at %08" HWADDR_PRIx
                 " (%u pieces)\n", s->jobs, rs->hevc ? "H.265" : "H.264",
                 (unsigned)len, start, n);
    }
    *plen = len;
    return au;
}

/*
 * A job starts: its access unit is checked against the register image
 * (nvt-h26xdec-check.c; not on NA51090, whose words differ), then
 * decoded.  Returns the offset of the first register the check found
 * wrong, 0 none.
 */
static uint32_t nvt_h26xdec_job(NvtH26xDecState *s, const NvtDecRegs *rs)
{
    size_t len = 0;
    g_autofree uint8_t *au = nvt_h26xdec_read_au(s, rs, &len);
    uint32_t bad = 0;

    if (!au) {
        return 0;
    }
    if (s->check && !s->na51090) {
        bad = rs->hevc ?
            nvt_dec_check_h265(s->chk, s->regs, au, len, s->na51068) :
            nvt_dec_check_h264(s->chk, s->regs, au, len);
    }
#ifdef NVT_H26XDEC_LIBAVCODEC
    nvt_h26xdec_decode(s, rs, au, len);
#endif
    return bad;
}

/* A register write from the list, with the effect it has on the core. */
static void nvt_h26xdec_ll_write(NvtH26xDecState *s, uint32_t off,
                                 uint32_t val)
{
    uint32_t bad;

    if (off >= DEC_SIZE) {
        qemu_log_mask(LOG_GUEST_ERROR, "nvt-h26xdec: list write to 0x%x, "
                      "outside the decoder\n", off);
        return;
    }
    if (off >= s->ll_base && off < s->ll_base + LL_REGS) {
        return;
    }
    if (s->na51090) {
        if (off == D90_H264_INT_FLG || off == D90_BIN_INT_FLG) {
            *reg(s, off) &= ~val;
            return;
        }
        if (off == D90_H264_AD || off == D90_H264_BIN) {
            if (val & CTRL_RESET) {
                *reg(s, off) = 0;
                return;
            }
        }
        if (off == D90_H264_BIN && (val & CTRL_START)) {
            *reg(s, off) = val;
            s->h264_job = true;
            if (s->trace) {
                uint32_t bs[3];

                address_space_read(&address_space_memory,
                                   *reg(s, D90_H264_BS_DESC),
                                   MEMTXATTRS_UNSPECIFIED, bs, sizeof(bs));
                qemu_log("nvt-h26xdec: job %u bs %u x %08x+%u\n", s->jobs,
                         bs[0], bs[1], bs[2]);
                nvt_h26xdec_dump(s, "bs", bs[1]);
            }
            nvt_h26xdec_job(s, &nvt_h264_regs_90);
            return;
        }
    }
    if (off == H264_INT_FLG && !s->na51090) {
        *reg(s, off) &= ~val;               /* write 1 to clear, here too */
        return;
    }
    if ((!s->na51090 && (off == H264_CTRL || off == BIN_CTRL)) ||
        off == HEVC_AD_CTRL || off == HEVC_BIN_CTRL) {
        /*
         * A reset finishes at once and leaves the block idle; it wins over
         * the start bit VPU_ResetHW()'s read-modify-write carries along.
         */
        if (val & CTRL_RESET) {
            *reg(s, off) = 0;
            return;
        }
        /* doEngineIsr() writes the status bits back to take them */
        if (off == HEVC_AD_CTRL && (val & CTRL_DONE)) {
            s->hevc_irq = false;
            nvt_h26xdec_update_irq(s);
        }
    }
    *reg(s, off) = val;
    if (off == H264_CTRL && (val & CTRL_START) && !s->na51090) {
        if (s->trace) {
            static const uint32_t regs[] = { 0x1018, 0x1024, 0x1028, 0x102C };
            int i;

            for (i = 0; i < ARRAY_SIZE(regs); i++) {
                char what[16];

                snprintf(what, sizeof(what), "[%04x]", regs[i]);
                nvt_h26xdec_dump(s, what, *reg(s, regs[i]));
            }
        }
        if (s->trace) {
            uint32_t bs[3];

            address_space_read(&address_space_memory, *reg(s, 0x102C),
                               MEMTXATTRS_UNSPECIFIED, bs, sizeof(bs));
            qemu_log("nvt-h26xdec: job %u bs %u x %08x+%u\n", s->jobs,
                     bs[0], bs[1], bs[2]);
            nvt_h26xdec_dump(s, "bs", bs[1]);
        }
        *reg(s, H264_ERR_STATUS) = 0;
        bad = nvt_h26xdec_job(s, &nvt_h264_regs);
        if (bad) {
            /* the register image contradicts the bitstream: an error */
            *reg(s, H264_ERR_STATUS) = CHECK_FAILED | bad;
            *reg(s, H264_INT_FLG) |= H264_INT_ERROR;
        } else {
            *reg(s, H264_INT_FLG) |= H264_INT_DONE;
        }
    }
    /* BIN is the last stage the H.265 list starts, its registers all set */
    if (off == HEVC_BIN_CTRL && (val & CTRL_START)) {
        s->hevc_job = true;
        *reg(s, HEVC_AD_ERR) = 0;
        bad = nvt_h26xdec_job(s, s->na51090 ? &nvt_hevc_regs_90 :
                              &nvt_hevc_regs);
        if (bad) {
            *reg(s, HEVC_AD_ERR) = CHECK_FAILED | bad;
        }
    }
}

/* Run the list; whether it reached its end. */
static bool nvt_h26xdec_run_ll(NvtH26xDecState *s)
{
    hwaddr addr = *reg(s, s->ll_base + LL_ADDR);
    uint32_t cmd[2];
    int n;

    for (n = 0; n < LL_MAX_CMDS; n++, addr += 8) {
        if (address_space_read(&address_space_memory, addr,
                               MEMTXATTRS_UNSPECIFIED, cmd, sizeof(cmd))) {
            qemu_log_mask(LOG_GUEST_ERROR, "nvt-h26xdec: list at 0x%"
                          HWADDR_PRIx " unreadable\n", addr);
            return false;
        }
        cmd[0] = le32_to_cpu(cmd[0]);
        cmd[1] = le32_to_cpu(cmd[1]);
        if (s->trace) {
            qemu_log("nvt-h26xdec: job %u ll[%d] %08x %08x\n", s->jobs, n,
                     cmd[0], cmd[1]);
        }
        *reg(s, s->ll_base + LL_LAST_CMD) = cmd[0];
        *reg(s, s->ll_base + LL_LAST_VAL) = cmd[1];
        switch (cmd[0] >> 28) {
        case LL_OP_WRITE:
            nvt_h26xdec_ll_write(s, cmd[0] & 0x7FFFC, cmd[1]);
            break;
        case LL_OP_WAIT:
            break;                          /* everything is done at once */
        case LL_OP_LINK:
            if (cmd[1] == LL_FINAL) {
                return true;
            }
            addr = (hwaddr)cmd[1] - 8;
            break;
        default:
            qemu_log_mask(LOG_UNIMP, "nvt-h26xdec: list command %08x\n",
                          cmd[0]);
            break;
        }
    }
    qemu_log_mask(LOG_GUEST_ERROR, "nvt-h26xdec: list without an end\n");
    return false;
}

static void nvt_h26xdec_done(void *opaque)
{
    NvtH26xDecState *s = opaque;

    /*
     * A list that faulted or never ended keeps its last command in
     * 0x18 / 0x1C, which IMVQ_VDEC_LLCheckFinalJob() reports as failed.
     */
    if (s->ll_ok) {
        *reg(s, s->ll_base + LL_LAST_VAL) = LL_FINAL;
    }
    if (s->hevc_job) {
        s->hevc_irq = true;
    } else if (!s->na51090) {
        *reg(s, AUX_INT_STS) |= 1;
        s->h264_irq = true;
    } else if (s->h264_job) {
        /* both stages done; H264Dec_Isr() takes bit 0 of each */
        *reg(s, D90_H264_INT_FLG) |= H264_INT_DONE;
        *reg(s, D90_BIN_INT_FLG) |= H264_INT_DONE;
    }
    nvt_h26xdec_update_irq(s);
}

static uint64_t nvt_h26xdec_read(void *opaque, hwaddr offset, unsigned size)
{
    NvtH26xDecState *s = opaque;
    uint32_t val = *reg(s, offset & ~3);

    /* Resets and decodes finish at once: the control words read done. */
    switch (offset & ~3) {
    case H264_CTRL:
    case BIN_CTRL:
    case HEVC_AD_CTRL:
    case HEVC_BIN_CTRL:
        val |= CTRL_DONE;
        break;
    case D90_H264_AD:
    case D90_H264_BIN:
        if (s->na51090) {
            val |= CTRL_DONE;
        }
        break;
    }

    if (s->trace) {
        qemu_log("nvt-h26xdec: r %04x = %08x\n", (unsigned)offset, val);
    }
    return val;
}

static void nvt_h26xdec_write(void *opaque, hwaddr offset, uint64_t value,
                              unsigned size)
{
    NvtH26xDecState *s = opaque;
    uint32_t val = value;

    offset &= ~3;
    if (s->trace) {
        qemu_log("nvt-h26xdec: w %04x = %08x\n", (unsigned)offset, val);
    }
    if (offset == s->ll_base + LL_CTRL) {
        *reg(s, offset) = val;
        if (val & LL_CTRL_RESET) {
            *reg(s, s->ll_base + LL_RESET_STS) |= LL_RESET_DONE;
        } else {
            *reg(s, s->ll_base + LL_RESET_STS) &= ~LL_RESET_DONE;
        }
        if (val & LL_CTRL_FIRE) {
            s->hevc_job = false;
            s->hevc_irq = false;
            s->h264_job = false;
            s->h264_irq = false;
            s->ll_ok = nvt_h26xdec_run_ll(s);
            s->jobs++;
            timer_mod(s->done, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      2 * SCALE_MS);
        }
        return;
    }
    if (s->na51090) {
        switch (offset) {
        case D90_H264_INT_FLG:
        case D90_BIN_INT_FLG:
        case D90_H264_AD:
        case D90_H264_BIN:
            nvt_h26xdec_ll_write(s, offset, val);
            nvt_h26xdec_update_irq(s);
            return;
        case CORE_INT_STS:
        case HEVC_AD_CTRL:
        case HEVC_BIN_CTRL:
            break;
        default:
            *reg(s, offset) = val;
            if (offset == D90_H264_INT_EN || offset == D90_BIN_INT_EN ||
                offset == HEVC_INT_EN || offset == CORE_INT_MASK) {
                nvt_h26xdec_update_irq(s);
            }
            return;
        }
    }
    switch (offset) {
    case AUX_INT_STS:
    case CORE_INT_STS:
    case H264_INT_FLG:
        *reg(s, offset) &= ~val;
        nvt_h26xdec_update_irq(s);
        return;
    case H264_CTRL:
    case BIN_CTRL:
    case HEVC_AD_CTRL:
    case HEVC_BIN_CTRL:
        nvt_h26xdec_ll_write(s, offset, val);
        return;
    }
    if (offset == AUX_INT_ACK) {
        if (val & 1) {
            *reg(s, AUX_INT_STS) &= ~1;
        }
        nvt_h26xdec_update_irq(s);
        return;
    }
    *reg(s, offset) = val;
    if (offset == CORE_INT_MASK || offset == HEVC_INT_EN ||
        offset == H264_INT_EN || offset == HEVC_BIN_INT_EN) {
        nvt_h26xdec_update_irq(s);
    }
}

static const MemoryRegionOps nvt_h26xdec_ops = {
    .read = nvt_h26xdec_read,
    .write = nvt_h26xdec_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void nvt_h26xdec_reset(DeviceState *dev)
{
    NvtH26xDecState *s = NVT_H26XDEC(dev);

    timer_del(s->done);
    memset(s->regs, 0, sizeof(s->regs));
    s->jobs = 0;
    s->hevc_job = false;
    s->hevc_irq = false;
    s->ll_ok = false;
    s->h264_job = false;
    s->h264_irq = false;
    nvt_dec_check_reset(s->chk);
    qemu_irq_lower(s->irq);
}

static void nvt_h26xdec_init(Object *obj)
{
    NvtH26xDecState *s = NVT_H26XDEC(obj);

    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    s->done = timer_new_ns(QEMU_CLOCK_VIRTUAL, nvt_h26xdec_done, s);
    s->chk = nvt_dec_check_new();
#ifdef NVT_H26XDEC_LIBAVCODEC
    s->pkt = av_packet_alloc();
    s->frame = av_frame_alloc();
#endif
}

static void nvt_h26xdec_realize(DeviceState *dev, Error **errp)
{
    NvtH26xDecState *s = NVT_H26XDEC(dev);

    s->ll_base = s->na51090 ? D90_LL_BASE : LL_BASE;
    memory_region_init_io(&s->iomem, OBJECT(dev), &nvt_h26xdec_ops, s,
                          TYPE_NVT_H26XDEC, s->na51068 ? D68_SIZE : DEC_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
}

static const Property nvt_h26xdec_properties[] = {
    DEFINE_PROP_BOOL("trace", NvtH26xDecState, trace, false),
    DEFINE_PROP_BOOL("na51090", NvtH26xDecState, na51090, false),
    DEFINE_PROP_BOOL("na51068", NvtH26xDecState, na51068, false),
    DEFINE_PROP_BOOL("yuv420-nv21", NvtH26xDecState, nv21, false),
    /* the VPE reads them as its format 7 (VPE321: 6); off: raster */
    DEFINE_PROP_BOOL("hevc-16x2", NvtH26xDecState, hevc_16x2, true),
    /* the register image against the bitstream (nvt-h26xdec-check.c) */
    DEFINE_PROP_BOOL("check", NvtH26xDecState, check, true),
};

/*
 * The libavcodec decoders are host state and are not migrated: after a
 * migration each stream's pictures resume at its next I picture, as on a
 * stream joined midway.
 */
static const VMStateDescription vmstate_nvt_h26xdec = {
    .name = TYPE_NVT_H26XDEC,
    .version_id = 3,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, NvtH26xDecState, DEC_SIZE / 4),
        VMSTATE_UINT32(jobs, NvtH26xDecState),
        VMSTATE_BOOL(hevc_job, NvtH26xDecState),
        VMSTATE_BOOL(hevc_irq, NvtH26xDecState),
        VMSTATE_BOOL(ll_ok, NvtH26xDecState),
        VMSTATE_BOOL_V(h264_job, NvtH26xDecState, 2),
        VMSTATE_BOOL_V(h264_irq, NvtH26xDecState, 3),
        VMSTATE_TIMER_PTR(done, NvtH26xDecState),
        VMSTATE_END_OF_LIST()
    },
};

/* Whether jobs decode (built with libavcodec), for the tests to ask */
static bool nvt_h26xdec_get_libavcodec(Object *obj, Error **errp)
{
#ifdef NVT_H26XDEC_LIBAVCODEC
    return true;
#else
    return false;
#endif
}

static void nvt_h26xdec_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    object_class_property_add_bool(klass, "libavcodec",
                                   nvt_h26xdec_get_libavcodec, NULL);
    /* the value in the text too: -device help prints no getter's value */
    object_class_property_set_description(klass, "libavcodec",
#ifdef NVT_H26XDEC_LIBAVCODEC
                                          "read-only, on: jobs decode");
#else
                                          "read-only, off: jobs complete "
                                          "with nothing written");
#endif

    device_class_set_legacy_reset(dc, nvt_h26xdec_reset);
    dc->realize = nvt_h26xdec_realize;
    device_class_set_props(dc, nvt_h26xdec_properties);
    dc->vmsd = &vmstate_nvt_h26xdec;
}

static const TypeInfo nvt_h26xdec_info = {
    .name           = TYPE_NVT_H26XDEC,
    .parent         = TYPE_SYS_BUS_DEVICE,
    .instance_size  = sizeof(NvtH26xDecState),
    .instance_init  = nvt_h26xdec_init,
    .class_init     = nvt_h26xdec_class_init,
};

static void nvt_h26xdec_register_types(void)
{
    type_register_static(&nvt_h26xdec_info);
}

type_init(nvt_h26xdec_register_types)
