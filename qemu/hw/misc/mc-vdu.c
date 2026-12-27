/*
 * Molchip FY01 VDU (0x24900000, SPI 79): a Chips&Media Wave511 decoder
 *
 * The host interface is the one upstream Linux drives (drivers/media/
 * platform/chips-media/wave5), here as the vendor's vdu.ko and libmpi use
 * it.  The firmware the host loads is not run: this file answers for it.
 *
 *   0x004  the core's program counter: 0 before it runs
 *   0x020 / 0x024  FIO address (bit 31 ready) and data: bus idle checks
 *   0x034, 0x038, 0x03C  clear reasons, start a command, clear interrupt
 *   0x044, 0x048, 0x04C  interrupt status, enable, reasons: bit 6 a
 *          sequence header, 8 a picture, 15 the stream buffer is empty
 *   0x050 / 0x054  reset and its status, 0x06C core start, 0x070 busy
 *   0x100  command, 0x104 its option, 0x108 success, 0x10C why not,
 *   0x110  codec [31:16] (0 HEVC, 2 AVC), instance [15:0]; from 0x114 the
 *          command's own parameters, then its results
 *   0x1E0  queue lengths, 0x1E4 / 0x1E8 instances with an empty buffer /
 *          a finished command, 0x1044 product
 *
 * Commands: INIT, WAKEUP, SLEEP, CREATE, FLUSH, DESTROY, INIT_SEQ, SET_FB,
 * DEC_PIC, QUERY (product, result, display flags, bandwidth, read pointer)
 * and UPDATE_BS.  INIT_SEQ and DEC_PIC finish "job-us" later with an
 * interrupt, one at a time: the driver's handler takes one per interrupt.
 *
 * Pictures are decoded with libavcodec, each into a frame buffer that no
 * display flag holds.  Without a free one the picture waits for a flag to
 * clear.  Compressed frame buffers hold linear NV12 (hw/misc/mc-media.h)
 * at a pitch of the coded width rounded up to 16.
 *
 * Not modelled: VP9 and the other codecs, user data, bandwidth figures,
 * rotation.  Without libavcodec no stream is recognised.  Migration does
 * not carry open streams.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qemu/units.h"
#include "hw/irq.h"
#include "hw/misc/mc-media.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#ifdef MC_VDU_LIBAVCODEC
#include <libavcodec/avcodec.h>
#include <libavutil/pixdesc.h>
#endif

#define TYPE_MC_VDU "mc-vdu"
OBJECT_DECLARE_SIMPLE_TYPE(McVduState, MC_VDU)

#define VDU_SIZE        0x4000
#define VDU_INSTS       32
#define VDU_FBS         32
#define VDU_QUEUE       32              /* decoded pictures waiting */
#define VDU_MAX_STREAM  (16 * MiB)
#define VDU_MAX_DIM     8192

#define R_PC            0x004
#define R_FIO_CTRL      0x020
#define R_FIO_DATA      0x024
#define R_REASON_CLR    0x034
#define R_HOST_INT      0x038
#define R_INT_CLR       0x03C
#define R_INT_STS       0x044
#define R_INT_EN        0x048
#define R_REASON        0x04C
#define R_RESET_STS     0x054
#define R_CORE_START    0x06C
#define R_BUSY          0x070
#define R_CMD           0x100
#define R_OPTION        0x104
#define R_SUCCESS       0x108
#define R_FAIL          0x10C
#define R_INST          0x110
#define R_QUEUE         0x1E0
#define R_BS_EMPTY      0x1E4
#define R_DONE_INST     0x1E8
#define R_PRODUCT       0x1044

#define CMD_INIT        0x0001
#define CMD_WAKEUP      0x0002
#define CMD_SLEEP       0x0004
#define CMD_CREATE      0x0008
#define CMD_FLUSH       0x0010
#define CMD_DESTROY     0x0020
#define CMD_INIT_SEQ    0x0040
#define CMD_SET_FB      0x0080
#define CMD_DEC_PIC     0x0100
#define CMD_QUERY       0x4000
#define CMD_UPDATE_BS   0x8000

#define INT_INIT_SEQ    (1u << 6)
#define INT_DEC_PIC     (1u << 8)
#define INT_BS_EMPTY    (1u << 15)

#define FAIL_QUEUE      0x0001
#define FAIL_NOT_READY  0x0800
#define ERR_NO_SEQ      0x00001000

#define BS_EXPLICIT_END (1u << 0)
#define BS_STREAM_END   (1u << 1)

#define SEQ_SIZE        (1u << 16)

#define IDX_NONE        ((uint32_t)-1)  /* decoded: no buffer; display: end */
#define IDX_SKIPPED     ((uint32_t)-2)
#define IDX_NO_DISPLAY  ((uint32_t)-3)

typedef struct {
    uint32_t w, h;                      /* coded */
    uint32_t left, right, top, bottom;  /* cropped away */
    uint32_t refs, reorder, level, profile, depth;
    uint32_t rate_num, rate_den;
} McVduSeq;

typedef struct {
    uint32_t reason;                    /* INT_x */
    bool ok;
    uint32_t error, decoded, display, change, type;
    uint32_t start, end;                /* the picture's stream */
    McVduSeq seq;
} McVduReport;

typedef struct {
    hwaddr luma, chroma, cr;
    bool on;
} McVduFb;

typedef struct {
    bool open;
    uint16_t std;
    uint32_t bs_start, bs_size, rd, wr, bs_option;
    McVduFb fbc[VDU_FBS], linear[VDU_FBS];
    uint32_t nfb, linear_ctl;
    McVduSeq fb_seq;                    /* what the buffers were made for */
    McVduSeq seq;
    uint32_t held;                      /* display flags */
    bool waiting;                       /* DEC_PIC has no free buffer */
    uint32_t starved;                   /* INT_x of a command without data */
    McVduReport report[4];              /* told, not yet asked for */
    unsigned reports;
#ifdef MC_VDU_LIBAVCODEC
    AVCodecContext *ctx;
    AVCodecParserContext *parser;
    GQueue *frames;                     /* AVFrame */
    bool drained;
#endif
} McVduInst;

typedef struct {
    int inst;
    McVduReport r;
} McVduDone;

struct McVduState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *timer;
    uint32_t regs[VDU_SIZE / 4];
    McVduInst inst[VDU_INSTS];
    GQueue *done;                       /* McVduDone, the next first */
    uint32_t job_us, product;
    bool trace;
};

#define REG(s, a) ((s)->regs[(a) / 4])

/* ---- completion ---- */

static void mc_vdu_update_irq(McVduState *s)
{
    qemu_set_irq(s->irq, REG(s, R_INT_STS) != 0);
}

static void mc_vdu_kick(McVduState *s)
{
    if (!g_queue_is_empty(s->done) && !REG(s, R_REASON) &&
        !REG(s, R_INT_STS) && !timer_pending(s->timer)) {
        timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                            (int64_t)s->job_us * SCALE_US);
    }
}

static void mc_vdu_finish(McVduState *s, int n, const McVduReport *r)
{
    McVduDone *d = g_new(McVduDone, 1);

    d->inst = n;
    d->r = *r;
    g_queue_push_tail(s->done, d);
    mc_vdu_kick(s);
}

static void mc_vdu_timer(void *opaque)
{
    McVduState *s = opaque;
    McVduDone *d;
    McVduInst *in;

    if (REG(s, R_REASON) || REG(s, R_INT_STS)) {
        return;
    }
    d = g_queue_pop_head(s->done);
    if (!d) {
        return;
    }
    in = &s->inst[d->inst];
    if (d->r.reason == INT_BS_EMPTY) {
        REG(s, R_BS_EMPTY) |= 1u << d->inst;
    } else {
        if (in->reports == ARRAY_SIZE(in->report)) {
            memmove(in->report, in->report + 1,
                    sizeof(in->report) - sizeof(in->report[0]));
            in->reports--;
        }
        in->report[in->reports++] = d->r;
        REG(s, R_DONE_INST) |= 1u << d->inst;
    }
    REG(s, R_REASON) = d->r.reason;
    REG(s, R_INT_STS) = (d->r.reason & REG(s, R_INT_EN)) != 0;
    if (!REG(s, R_INT_STS)) {
        REG(s, R_REASON) = 0;           /* nobody will clear it */
    }
    g_free(d);
    mc_vdu_update_irq(s);
    mc_vdu_kick(s);
}

static void mc_vdu_forget(McVduState *s, int n)
{
    GList *l = s->done->head;

    while (l) {
        GList *next = l->next;
        McVduDone *d = l->data;

        if (d->inst == n) {
            g_free(d);
            g_queue_delete_link(s->done, l);
        }
        l = next;
    }
}

static unsigned mc_vdu_queued(McVduState *s, int n)
{
    unsigned c = 0;

    for (GList *l = s->done->head; l; l = l->next) {
        c += n < 0 || ((McVduDone *)l->data)->inst == n;
    }
    return c;
}

/* ---- the stream ---- */

/* What lies between the pointers, padded for libavcodec; NULL: nothing. */
static uint8_t *mc_vdu_stream(McVduInst *in, size_t *len)
{
    bool wrap = in->wr < in->rd && in->bs_size;
    uint32_t first = wrap ? in->bs_start + in->bs_size - in->rd
                          : in->wr - in->rd;
    uint32_t second = wrap ? in->wr - in->bs_start : 0;
    uint8_t *b;

    *len = 0;
    if ((uint64_t)first + second > VDU_MAX_STREAM || !(first + second)) {
        return NULL;
    }
    b = g_malloc0((size_t)first + second + 64);
    if (!mc_mem_read(in->rd, b, first) ||
        (second && !mc_mem_read(in->bs_start, b + first, second))) {
        g_free(b);
        return NULL;
    }
    *len = (size_t)first + second;
    return b;
}

static uint32_t mc_vdu_advance(McVduInst *in, size_t n)
{
    uint64_t p = (uint64_t)in->rd + n;

    if (in->wr < in->rd && in->bs_size && p >= (uint64_t)in->bs_start +
                                                in->bs_size) {
        p -= in->bs_size;
    }
    return p;
}

#ifdef MC_VDU_LIBAVCODEC

static bool mc_seq_same(const McVduSeq *a, const McVduSeq *b)
{
    return a->w == b->w && a->h == b->h;
}

static AVCodecContext *mc_vdu_open(uint16_t std)
{
    const AVCodec *codec = avcodec_find_decoder(std == 0 ? AV_CODEC_ID_HEVC :
                                                std == 2 ? AV_CODEC_ID_H264 :
                                                           AV_CODEC_ID_NONE);
    AVCodecContext *ctx = codec ? avcodec_alloc_context3(codec) : NULL;

    if (ctx) {
        ctx->thread_count = 1;
        ctx->apply_cropping = 0;
        ctx->flags |= AV_CODEC_FLAG_LOW_DELAY;
        if (avcodec_open2(ctx, codec, NULL) < 0) {
            avcodec_free_context(&ctx);
        }
    }
    return ctx;
}

static void mc_vdu_frame_free(gpointer p)
{
    AVFrame *f = p;

    av_frame_free(&f);
}

static bool mc_vdu_frame_seq(AVCodecContext *ctx, const AVFrame *f,
                             McVduSeq *q)
{
    const AVPixFmtDescriptor *d = av_pix_fmt_desc_get(f->format);

    if (!d || f->width <= 0 || f->height <= 0 || f->width > VDU_MAX_DIM ||
        f->height > VDU_MAX_DIM || (d->flags & AV_PIX_FMT_FLAG_RGB) ||
        !(d->flags & AV_PIX_FMT_FLAG_PLANAR ||  d->nb_components == 1) ||
        (d->nb_components >= 3 &&
         (d->log2_chroma_w != 1 || d->log2_chroma_h != 1))) {
        return false;
    }
    *q = (McVduSeq) {
        .w = f->width, .h = f->height,
        .left = f->crop_left, .right = f->crop_right,
        .top = f->crop_top, .bottom = f->crop_bottom,
        .refs = MAX(ctx->refs, 1), .reorder = MAX(ctx->has_b_frames, 0),
        .level = MAX(ctx->level, 0), .profile = MAX(ctx->profile, 0),
        .depth = d->comp[0].depth,
        .rate_num = ctx->framerate.num > 0 ? ctx->framerate.num : UINT32_MAX,
        .rate_den = ctx->framerate.num > 0 ? ctx->framerate.den : UINT32_MAX,
    };
    return true;
}

static bool mc_vdu_send(AVCodecContext *ctx, uint8_t *b, size_t len,
                        int64_t tag)
{
    AVPacket *pkt = av_packet_alloc();
    int ret;

    if (!pkt) {
        return false;
    }
    pkt->data = b;
    pkt->size = len;
    pkt->pts = tag;
    ret = avcodec_send_packet(ctx, b ? pkt : NULL);
    av_packet_free(&pkt);
    return ret >= 0;
}

/* The sequence's facts: decode the start of the stream on the side. */
static bool mc_vdu_probe(McVduInst *in, McVduSeq *q)
{
    size_t len;
    g_autofree uint8_t *b = mc_vdu_stream(in, &len);
    AVCodecContext *ctx = b ? mc_vdu_open(in->std) : NULL;
    AVFrame *f = av_frame_alloc();
    bool ok = false;

    if (ctx && f) {
        mc_vdu_send(ctx, b, len, 0);
        mc_vdu_send(ctx, NULL, 0, 0);
        ok = avcodec_receive_frame(ctx, f) >= 0 &&
             mc_vdu_frame_seq(ctx, f, q);
    }
    av_frame_free(&f);
    avcodec_free_context(&ctx);
    return ok;
}

/* One access unit's length, or 0 when its end is not there yet. */
static size_t mc_vdu_unit(McVduInst *in, uint8_t *b, size_t len)
{
    size_t used = 0;
    uint8_t *out;
    int outlen = 0;

    if (in->bs_option & (BS_EXPLICIT_END | BS_STREAM_END)) {
        return len;
    }
    if (!in->parser) {
        in->parser = av_parser_init(in->std ? AV_CODEC_ID_H264
                                            : AV_CODEC_ID_HEVC);
    }
    while (in->parser && used < len && !outlen) {
        int n = av_parser_parse2(in->parser, in->ctx, &out, &outlen, b + used,
                                 len - used, AV_NOPTS_VALUE, AV_NOPTS_VALUE,
                                 0);
        if (n < 0) {
            break;
        }
        used += n;
        if (!n && !outlen) {
            break;
        }
    }
    av_parser_close(in->parser);        /* the next one starts at a unit */
    in->parser = NULL;
    return outlen > 0 ? MIN((size_t)outlen, len) : 0;
}

/* Take the stream in; false: more is needed first. */
static bool mc_vdu_feed(McVduInst *in, uint32_t option, uint32_t *start,
                        uint32_t *end)
{
    size_t len, unit;
    g_autofree uint8_t *b = mc_vdu_stream(in, &len);
    AVFrame *f;

    *start = *end = in->rd;
    if (!in->ctx) {
        in->ctx = mc_vdu_open(in->std);
        if (!in->ctx) {
            in->rd = in->wr;
            return true;
        }
    }
    if (b) {
        unit = mc_vdu_unit(in, b, len);
        if (!unit) {
            return false;
        }
        memset(b + unit, 0, MIN(len - unit, 64));
        *end = mc_vdu_advance(in, unit);
        if (in->drained) {
            avcodec_flush_buffers(in->ctx);
            in->drained = false;
        }
        in->ctx->skip_frame = (option & 0x3) ? AVDISCARD_NONKEY
                                             : AVDISCARD_DEFAULT;
        mc_vdu_send(in->ctx, b, unit, (int64_t)*end << 32 | *start);
        in->rd = *end;
    } else if (in->bs_option & BS_STREAM_END) {
        if (!in->drained) {
            mc_vdu_send(in->ctx, NULL, 0, 0);
            in->drained = true;
        }
    } else if (!(in->bs_option & BS_EXPLICIT_END)) {
        return false;
    }
    while ((f = av_frame_alloc())) {
        if (avcodec_receive_frame(in->ctx, f) < 0) {
            av_frame_free(&f);
            break;
        }
        if (g_queue_get_length(in->frames) >= VDU_QUEUE) {
            mc_vdu_frame_free(g_queue_pop_head(in->frames));
        }
        g_queue_push_tail(in->frames, f);
    }
    return true;
}

static void mc_vdu_plane(const AVFrame *f, int c, int y, uint8_t *out,
                         int step, int w)
{
    const AVPixFmtDescriptor *d = av_pix_fmt_desc_get(f->format);
    const AVComponentDescriptor *cd = &d->comp[c];
    const uint8_t *p;

    if (c >= d->nb_components) {
        for (int x = 0; x < w; x++) {
            out[x * step] = 128;
        }
        return;
    }
    p = f->data[cd->plane] + (ptrdiff_t)y * f->linesize[cd->plane] +
        cd->offset;
    for (int x = 0; x < w; x++) {
        out[x * step] = cd->depth > 8 ? lduw_he_p(p + x * cd->step) >>
                                        (cd->depth - 8)
                                      : p[x * cd->step];
    }
}

static void mc_vdu_store(McVduInst *in, const AVFrame *f, unsigned idx)
{
    const McVduFb *fbc = &in->fbc[idx], *lin = &in->linear[idx];
    uint32_t w = f->width, h = f->height, pitch = ROUND_UP(w, 16);
    uint32_t stride = in->linear_ctl & 0xFFFF;
    bool semi = in->linear_ctl & (1u << 16), nv21 = in->linear_ctl & (1u << 17);
    uint32_t cw = DIV_ROUND_UP(w, 2);
    g_autofree uint8_t *row = g_malloc(ROUND_UP(w, 2));

    for (uint32_t y = 0; y < h; y++) {
        mc_vdu_plane(f, 0, y, row, 1, w);
        if (fbc->on) {
            mc_mem_write(fbc->luma + (hwaddr)y * pitch, row, w);
        }
        if (lin->on) {
            mc_mem_write(lin->luma + (hwaddr)y * stride, row, w);
        }
    }
    for (uint32_t y = 0; y < DIV_ROUND_UP(h, 2); y++) {
        mc_vdu_plane(f, 1, y, row, 2, cw);
        mc_vdu_plane(f, 2, y, row + 1, 2, cw);
        if (fbc->on) {
            mc_mem_write(fbc->chroma + (hwaddr)y * pitch, row, cw * 2);
        }
        if (!lin->on) {
            continue;
        }
        if (semi) {
            mc_vdu_plane(f, nv21 ? 2 : 1, y, row, 2, cw);
            mc_vdu_plane(f, nv21 ? 1 : 2, y, row + 1, 2, cw);
            mc_mem_write(lin->chroma + (hwaddr)y * stride, row, cw * 2);
        } else {
            mc_vdu_plane(f, 1, y, row, 1, cw);
            mc_mem_write(lin->chroma + (hwaddr)y * (stride / 2), row, cw);
            mc_vdu_plane(f, 2, y, row, 1, cw);
            mc_mem_write(lin->cr + (hwaddr)y * (stride / 2), row, cw);
        }
    }
}

/* The next decoded picture, put into a buffer, as DEC_PIC's report. */
static void mc_vdu_picture(McVduInst *in, McVduReport *r)
{
    AVFrame *f = g_queue_peek_head(in->frames);
    McVduSeq q;
    unsigned i;

    in->waiting = false;
    r->reason = INT_DEC_PIC;
    r->ok = true;
    r->decoded = IDX_SKIPPED;
    r->display = in->drained ? IDX_NONE : IDX_NO_DISPLAY;
    r->seq = in->seq;
    while (f && !mc_vdu_frame_seq(in->ctx, f, &q)) {
        qemu_log_mask(LOG_UNIMP, "mc-vdu: %dx%d picture in format %d\n",
                      f->width, f->height, f->format);
        mc_vdu_frame_free(g_queue_pop_head(in->frames));
        f = g_queue_peek_head(in->frames);
    }
    if (!f) {
        return;
    }
    r->seq = in->seq = q;
    if (!mc_seq_same(&q, &in->fb_seq)) {
        r->change = SEQ_SIZE;           /* it waits for new buffers */
        r->display = IDX_NO_DISPLAY;
        return;
    }
    for (i = 0; i < in->nfb && (in->held >> i & 1); i++) {
    }
    if (i >= in->nfb) {
        in->waiting = true;
        r->decoded = IDX_NONE;
        r->display = IDX_NO_DISPLAY;
        return;
    }
    mc_vdu_store(in, f, i);
    in->held |= 1u << i;
    r->decoded = r->display = i;
    r->type = f->pict_type == AV_PICTURE_TYPE_I ? 1 :
              f->pict_type == AV_PICTURE_TYPE_B ? 4 : 2;
    if (f->pts != AV_NOPTS_VALUE) {
        r->start = f->pts;
        r->end = f->pts >> 32;
    }
    mc_vdu_frame_free(g_queue_pop_head(in->frames));
}

static void mc_vdu_flush(McVduInst *in)
{
    if (in->frames) {
        g_queue_clear_full(in->frames, mc_vdu_frame_free);
    }
    if (in->ctx) {
        avcodec_flush_buffers(in->ctx);
    }
    in->drained = false;
}

static void mc_vdu_close(McVduInst *in)
{
    if (in->frames) {
        g_queue_free_full(in->frames, mc_vdu_frame_free);
    }
    avcodec_free_context(&in->ctx);
    memset(in, 0, sizeof(*in));
}

#else /* !MC_VDU_LIBAVCODEC */

static bool mc_vdu_probe(McVduInst *in, McVduSeq *q)
{
    return false;
}

static bool mc_vdu_feed(McVduInst *in, uint32_t option, uint32_t *start,
                        uint32_t *end)
{
    size_t len;

    g_free(mc_vdu_stream(in, &len));
    *start = in->rd;
    *end = in->rd = mc_vdu_advance(in, len);
    return true;
}

static void mc_vdu_picture(McVduInst *in, McVduReport *r)
{
    r->reason = INT_DEC_PIC;
    r->error = ERR_NO_SEQ;
    r->decoded = IDX_SKIPPED;
    r->display = IDX_NO_DISPLAY;
}

static void mc_vdu_flush(McVduInst *in)
{
}

static void mc_vdu_close(McVduInst *in)
{
    memset(in, 0, sizeof(*in));
}

#endif

/* ---- commands ---- */

static void mc_vdu_run(McVduState *s, int n, uint32_t what)
{
    McVduInst *in = &s->inst[n];
    McVduReport r = { .reason = what };

    in->starved = 0;
    if (what == INT_INIT_SEQ) {
        r.start = in->rd;
        r.end = in->wr;
        r.ok = mc_vdu_probe(in, &r.seq);
        r.decoded = r.display = IDX_SKIPPED;
        if (r.ok) {
            in->seq = r.seq;
        } else if (!(in->bs_option & BS_EXPLICIT_END)) {
            goto starve;
        } else {
            r.error = ERR_NO_SEQ;
        }
    } else {
        if (!mc_vdu_feed(in, REG(s, R_OPTION), &r.start, &r.end)) {
            goto starve;
        }
        mc_vdu_picture(in, &r);
    }
    mc_vdu_finish(s, n, &r);
    return;

starve:
    in->starved = what;
    r.reason = INT_BS_EMPTY;
    mc_vdu_finish(s, n, &r);
}

static void mc_vdu_set_fb(McVduState *s, McVduInst *in)
{
    uint32_t opt = REG(s, R_OPTION), common = REG(s, 0x118);
    uint32_t first = REG(s, 0x120) >> 8 & 0xFF, last = REG(s, 0x120) & 0xFF;
    bool linear = common & (1u << 28);
    McVduFb *fb = linear ? in->linear : in->fbc;

    if (opt & (1u << 3)) {              /* the first group */
        memset(fb, 0, sizeof(in->fbc));
        if (!linear) {
            memset(in->linear, 0, sizeof(in->linear));
        }
        in->held = 0;
        in->nfb = 0;
    }
    if (linear) {
        in->linear_ctl = common;
    }
    for (uint32_t i = first; i <= last && i < VDU_FBS && i < first + 8; i++) {
        hwaddr a = 0x134 + (i - first) * 0x10;

        fb[i] = (McVduFb) { REG(s, a), REG(s, a + 4), REG(s, a + 8), true };
        in->nfb = MAX(in->nfb, i + 1);
    }
    in->fb_seq = in->seq;
}

static void mc_vdu_show_seq(McVduState *s, const McVduSeq *q, uint16_t std)
{
    REG(s, 0x120) = (q->level & 0xFF) | (q->profile & 0x1F) << 24 |
                    (std ? 0 : 1u << (12 + (q->profile & 3)));
    REG(s, 0x124) = (q->depth & 0xF) * 0x11 | 1 << 8;
    REG(s, 0x130) = q->rate_num;
    REG(s, 0x134) = q->rate_den;
    REG(s, 0x138) = q->refs + q->reorder + 1;
    REG(s, 0x13C) = q->reorder;
    REG(s, 0x14C) = q->w << 16 | q->h;
    REG(s, 0x150) = q->top << 16 | q->bottom;
    REG(s, 0x154) = q->left << 16 | q->right;
}

static bool mc_vdu_query(McVduState *s, int n)
{
    McVduInst *in = &s->inst[n];
    McVduReport r;

    switch (REG(s, R_OPTION)) {
    case 0:                             /* the product */
        REG(s, 0x118) = 0x00010000;     /* firmware */
        REG(s, 0x11C) = 0x57415645;     /* "WAVE" */
        REG(s, 0x120) = s->product;
        REG(s, 0x124) = 0;
        REG(s, 0x128) = 0;
        REG(s, 0x12C) = 0;
        REG(s, 0x130) = 0;
        REG(s, 0x134) = 0;
        REG(s, 0x138) = 0;
        REG(s, 0x140) = 0;
        return true;
    case 2:                             /* a finished command's result */
        if (!in->open || !in->reports) {
            REG(s, R_FAIL) = FAIL_NOT_READY;
            return false;
        }
        r = in->report[0];
        if (s->trace) {
            qemu_log_mask(LOG_UNIMP, "mc-vdu: inst %d %ux%u ok %d decoded %d "
                          "display %d change 0x%x\n", n, r.seq.w, r.seq.h,
                          r.ok, (int)r.decoded, (int)r.display, r.change);
        }
        in->reports--;
        memmove(in->report, in->report + 1,
                in->reports * sizeof(in->report[0]));
        for (hwaddr a = 0x118; a < 0x1E0; a += 4) {
            REG(s, a) = 0;
        }
        mc_vdu_show_seq(s, &r.seq, in->std);
        REG(s, 0x11C) = in->rd;
        REG(s, 0x144) = r.change;
        REG(s, 0x158) = r.start;
        REG(s, 0x15C) = r.end;
        REG(s, 0x160) = r.type;
        REG(s, 0x170) = r.decoded;
        REG(s, 0x174) = r.display;
        REG(s, 0x17C) = in->held;
        REG(s, 0x1D8) = r.error;
        REG(s, 0x1DC) = r.ok;
        return true;
    case 3:                             /* display flags */
        in->held = (in->held & ~REG(s, 0x11C)) | REG(s, 0x118);
        REG(s, 0x17C) = in->held;
        if (in->waiting) {
            McVduReport p = { .start = in->rd, .end = in->rd };

            mc_vdu_picture(in, &p);
            if (in->waiting) {
                break;                  /* still none */
            }
            mc_vdu_finish(s, n, &p);
        }
        return true;
    case 4:                             /* bandwidth: not counted */
        for (hwaddr a = 0x118; a <= 0x144; a += 4) {
            REG(s, a) = 0;
        }
        return true;
    case 5:
        REG(s, 0x11C) = in->rd;
        return true;
    default:
        qemu_log_mask(LOG_UNIMP, "mc-vdu: query %u\n", REG(s, R_OPTION));
        return false;
    }
    return true;
}

static void mc_vdu_command(McVduState *s)
{
    uint32_t cmd = REG(s, R_CMD);
    int n = REG(s, R_INST) & (VDU_INSTS - 1);
    McVduInst *in = &s->inst[n];
    bool ok = true;

    if (s->trace && cmd != CMD_QUERY) {
        qemu_log_mask(LOG_UNIMP, "mc-vdu: inst %d codec %u command 0x%x "
                      "option 0x%x: 0x%x 0x%x 0x%x\n", n,
                      REG(s, R_INST) >> 16, cmd, REG(s, R_OPTION),
                      REG(s, 0x118), REG(s, 0x11C), REG(s, 0x120));
    }
    REG(s, R_FAIL) = 0;
    switch (cmd) {
    case CMD_INIT:
        for (int i = 0; i < VDU_INSTS; i++) {
            mc_vdu_forget(s, i);
            mc_vdu_close(&s->inst[i]);
        }
        break;
    case CMD_WAKEUP:
    case CMD_SLEEP:
        break;
    case CMD_CREATE:
        mc_vdu_forget(s, n);
        mc_vdu_close(in);
        in->std = REG(s, R_INST) >> 16;
        ok = in->std == 0 || in->std == 2;
        if (!ok) {
            qemu_log_mask(LOG_UNIMP, "mc-vdu: codec %u\n", in->std);
            break;
        }
        in->open = true;
        in->bs_start = in->rd = in->wr = REG(s, 0x11C);
        in->bs_size = REG(s, 0x120);
#ifdef MC_VDU_LIBAVCODEC
        in->frames = g_queue_new();
#endif
        break;
    case CMD_FLUSH:
        mc_vdu_forget(s, n);
        mc_vdu_flush(in);
        in->reports = 0;
        in->waiting = false;
        in->starved = 0;
        break;
    case CMD_DESTROY:
        mc_vdu_forget(s, n);
        mc_vdu_close(in);
        break;
    case CMD_INIT_SEQ:
    case CMD_DEC_PIC:
        if (!in->open || in->waiting || in->starved) {
            REG(s, R_FAIL) = FAIL_QUEUE;
            ok = false;
            break;
        }
        in->rd = REG(s, 0x118);
        in->wr = REG(s, 0x11C);
        in->bs_option = REG(s, 0x120);
        mc_vdu_run(s, n, cmd == CMD_INIT_SEQ ? INT_INIT_SEQ : INT_DEC_PIC);
        break;
    case CMD_SET_FB:
        ok = in->open;
        if (ok) {
            mc_vdu_set_fb(s, in);
        }
        break;
    case CMD_QUERY:
        ok = mc_vdu_query(s, n);
        break;
    case CMD_UPDATE_BS:
        in->wr = REG(s, 0x11C);
        in->bs_option = REG(s, 0x120);
        if (in->open && in->starved) {
            mc_vdu_run(s, n, in->starved);
        }
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "mc-vdu: command 0x%x\n", cmd);
        ok = false;
        break;
    }
    REG(s, R_QUEUE) = mc_vdu_queued(s, n) << 16 | mc_vdu_queued(s, -1);
    REG(s, R_SUCCESS) = ok;
    REG(s, R_BUSY) = 0;
}

/* ---- registers ---- */

static uint64_t mc_vdu_read(void *opaque, hwaddr off, unsigned size)
{
    McVduState *s = opaque;

    switch (off) {
    case R_FIO_CTRL:
        return REG(s, off) | 1u << 31;
    case R_FIO_DATA:
        return 0x3F;                    /* every bus idle */
    case R_RESET_STS:
    case R_BUSY:
        return 0;
    case R_PRODUCT:
        return s->product;
    }
    return REG(s, off);
}

static void mc_vdu_write(void *opaque, hwaddr off, uint64_t val,
                         unsigned size)
{
    McVduState *s = opaque;

    switch (off) {
    case R_REASON_CLR:
        REG(s, R_REASON) &= ~val;
        mc_vdu_kick(s);
        return;
    case R_INT_CLR:
        if (val & 1) {
            REG(s, R_INT_STS) = 0;
            REG(s, R_REASON) = 0;       /* one event at a time */
            mc_vdu_update_irq(s);
            mc_vdu_kick(s);
        }
        return;
    case R_PC:
    case R_INT_STS:
    case R_REASON:
    case R_PRODUCT:
        return;
    case R_HOST_INT:
    case R_CORE_START:
        if (val & 1) {
            REG(s, R_PC) = 0x100;
            mc_vdu_command(s);
        }
        return;
    }
    REG(s, off) = val;
}

static const MemoryRegionOps mc_vdu_ops = {
    .read = mc_vdu_read,
    .write = mc_vdu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void mc_vdu_reset(DeviceState *dev)
{
    McVduState *s = MC_VDU(dev);

    for (int i = 0; i < VDU_INSTS; i++) {
        mc_vdu_forget(s, i);
        mc_vdu_close(&s->inst[i]);
    }
    timer_del(s->timer);
    memset(s->regs, 0, sizeof(s->regs));
    mc_vdu_update_irq(s);
}

static void mc_vdu_realize(DeviceState *dev, Error **errp)
{
    McVduState *s = MC_VDU(dev);

    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, mc_vdu_timer, s);
}

static void mc_vdu_init(Object *obj)
{
    McVduState *s = MC_VDU(obj);

    s->done = g_queue_new();
    memory_region_init_io(&s->iomem, obj, &mc_vdu_ops, s, TYPE_MC_VDU,
                          VDU_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static void mc_vdu_finalize(Object *obj)
{
    McVduState *s = MC_VDU(obj);

    for (int i = 0; i < VDU_INSTS; i++) {
        mc_vdu_close(&s->inst[i]);
    }
    g_queue_free_full(s->done, g_free);
}

static const Property mc_vdu_properties[] = {
    DEFINE_PROP_UINT32("job-us", McVduState, job_us, 1000),
    DEFINE_PROP_UINT32("product", McVduState, product, 0x5110),
    DEFINE_PROP_BOOL("trace", McVduState, trace, false),
};

static const VMStateDescription vmstate_mc_vdu = {
    .name = TYPE_MC_VDU,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, McVduState, VDU_SIZE / 4),
        VMSTATE_END_OF_LIST()
    },
};

/* Whether pictures are decoded (built with libavcodec), for the tests */
static bool mc_vdu_get_libavcodec(Object *obj, Error **errp)
{
#ifdef MC_VDU_LIBAVCODEC
    return true;
#else
    return false;
#endif
}

static void mc_vdu_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    object_class_property_add_bool(klass, "libavcodec",
                                   mc_vdu_get_libavcodec, NULL);
    object_class_property_set_description(klass, "libavcodec",
#ifdef MC_VDU_LIBAVCODEC
                                          "read-only, on: pictures decode");
#else
                                          "read-only, off: pictures are "
                                          "skipped, nothing written");
#endif
    dc->realize = mc_vdu_realize;
    dc->vmsd = &vmstate_mc_vdu;
    device_class_set_legacy_reset(dc, mc_vdu_reset);
    device_class_set_props(dc, mc_vdu_properties);
}

static const TypeInfo mc_vdu_info = {
    .name = TYPE_MC_VDU,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(McVduState),
    .instance_init = mc_vdu_init,
    .instance_finalize = mc_vdu_finalize,
    .class_init = mc_vdu_class_init,
};

static void mc_vdu_register_types(void)
{
    type_register_static(&mc_vdu_info);
}

type_init(mc_vdu_register_types)
