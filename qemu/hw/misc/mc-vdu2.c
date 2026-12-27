/*
 * Molchip FY10P video decoder (0x24100000, SPI 69): the slice decoder that
 * the vendor's vdu.ko drives.  FY01 has another decoder (hw/misc/mc-vdu.c).
 *
 * The driver parses the parameter sets and the slice headers, keeps the
 * DPB and builds the reference lists; the block decodes one slice's data:
 *
 *   0x000  the version; it says what the block can do.  From 0x6600200 on
 *          addresses are in 16-byte units and only "done" interrupts;
 *          0x8600100 also sets raw bit 10 once the picture is in memory
 *   0x008  3: soft reset             0x00C  [3:0] busy
 *   0x010  the interrupt status, enabled ones only     0x014  the enables
 *   0x018  clear, write 1            0x01C  the raw status: 0 done, 1 error,
 *          2 to 4 kinds of it, 5 the end of the last tile, 6 of a tile
 *   0x020  the last block decoded: x in [7:0] and 16, y in [15:8] and 17
 *          (0x6600100: y in [7:0], x in [15:8])
 *   0x028  selects what 0x070 shows: with 0xA001, [29:28] are 3 when the
 *          picture is whole.  Else the driver takes the last row of blocks
 *          of 64 for lost and puts the reference's there
 *   0x038  start                     0x044  the compressed picture's bytes
 *
 *   0x100  the slice: bit 0 H.264, [5:4] I, P, B; bit 8 a linear picture,
 *          bits 7 and 9 a compressed one
 *   0x104  width, [31:16] height
 *   0x10C  [15:0] macroblocks (coding tree blocks) in the picture
 *   0x118  H.265: [25:24] log2 of the coding tree block - 4 (3 is 8)
 *   0x140  a header's bytes / 16
 *   0x144, 0x148  the linear picture: luma, chroma (Cb Cr), lines of the
 *          width rounded up to 64
 *   0x14C, 0x150  the compressed picture: luma, two of 0x140 behind its
 *          header; chroma, one of 0x140 behind its own
 *   0x15C  motion vectors
 *   0x160  bit 31, the bytes there, 0x168 the bits of slice header before
 *          the data, 0x108 the NAL's bytes without emulation prevention
 *   0x164  bit 31, [3:0] the NAL's address, 0x16C the rest of it
 *   0x180-0x198 reference maps, 0x1000 CABAC contexts, 0x1200 POCs and
 *   weights, 0x1400 reference pictures, 0x1800 scaling lists
 *
 * The NAL is the stream's own, with emulation prevention: the driver copies
 * a whole access unit into a ring buffer and points the block at each slice
 * in it.  So this model decodes the stream rather than what the driver took
 * from it: it takes the slices of a picture until the last, the parameter
 * sets in front of the first, and gives them to libavcodec, when QEMU is
 * built with it.  Which stream a slice belongs to is told by the buffers:
 * its references are pictures of the same stream.  A picture is written
 * when its last slice is done, to that slice's addresses.
 *
 * "Compressed" pictures hold NV12 at the data's address, lines of the width
 * rounded up to 16 (hw/misc/mc-media.h).  Not modelled: 10-bit output (8
 * bits are written), the CABAC contexts the block can save, several slices
 * in a picture with tiles.  The silicon's version is not known; 0x8600100
 * is the latest the driver knows.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qemu/units.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "hw/misc/mc-media.h"
#include "migration/vmstate.h"
#ifdef MC_VDU_LIBAVCODEC
#include <libavcodec/avcodec.h>
#include <libavutil/pixdesc.h>
#endif

#define TYPE_MC_VDU2 "mc-vdu2"
OBJECT_DECLARE_SIMPLE_TYPE(McVdu2State, MC_VDU2)

#define VDU_SIZE        0x20000

#define R_VERSION       0x000
#define R_RESET         0x008
#define R_BUSY          0x00C
#define R_STATUS        0x010
#define R_ENABLE        0x014
#define R_CLEAR         0x018
#define R_RAW           0x01C
#define   INT_DONE      (1u << 0)
#define   INT_ERROR     (1u << 1)
#define   INT_WRITTEN   (1u << 10)
#define R_LAST          0x020
#define R_PROBE         0x028
#define   PROBE_WHOLE   0xA001
#define R_START         0x038
#define R_BYTES         0x044
#define R_PROBED        0x070
#define R_CFG           0x100
#define   CFG_H264      (1u << 0)
#define   CFG_LINEAR    (1u << 8)
#define   CFG_COMP      (1u << 7)
#define R_SIZE          0x104
#define R_PAYLOAD       0x108
#define R_COUNT         0x10C
#define R_FLAGS         0x118
#define R_HEADER        0x140
#define R_LIN_Y         0x144
#define R_LIN_C         0x148
#define R_COMP_Y        0x14C
#define R_COMP_C        0x150
#define R_LEN           0x160
#define R_ADDR_LOW      0x164
#define R_ADDR          0x16C
#define R_REF_Y         0x1400
#define R_REF_Y1        0x1480
#define REFS            16

#define V_FIRST         0x6600100       /* y, x swapped */
#define V_UNITS         0x6600200       /* from here, 16-byte units */
#define V_LATEST        0x8600100

#define STREAMS         64
#define BUFFERS         32
#define NAL_MAX         (8 * MiB)
#define SETS_MAX        4096            /* the parameter sets before a slice */

typedef struct {
    bool used, h264;
    uint64_t tick;
    uint32_t w, h;
    uint32_t buf[BUFFERS];              /* what it wrote to, latest first */
    uint64_t dependent;                 /* H.265 PPSes that allow it */
    GByteArray *unit;                   /* the picture's slices so far */
#ifdef MC_VDU_LIBAVCODEC
    AVCodecContext *ctx;
    AVFrame *last;                      /* the last picture begun */
#endif
} McVdu2Stream;

struct McVdu2State {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer timer;
    uint32_t regs[VDU_SIZE / 4];
    uint32_t result;                    /* raw bits when the job ends */
    McVdu2Stream stream[STREAMS];
    McVdu2Stream *cur;                  /* amid a picture */
    uint64_t tick;
    uint32_t version, job_us;
    bool trace;
};

#define REG(s, off)     ((s)->regs[(off) / 4])

static void mc_vdu2_update(McVdu2State *s)
{
    qemu_set_irq(s->irq, (REG(s, R_RAW) & REG(s, R_ENABLE)) != 0);
}

static hwaddr mc_vdu2_addr(McVdu2State *s, uint32_t off)
{
    return s->version >= V_UNITS ? (hwaddr)REG(s, off) << 4 : REG(s, off);
}

static void mc_vdu2_close(McVdu2Stream *t)
{
#ifdef MC_VDU_LIBAVCODEC
    avcodec_free_context(&t->ctx);
    av_frame_free(&t->last);
#endif
    if (t->unit) {
        g_byte_array_free(t->unit, true);
    }
    memset(t, 0, sizeof(*t));
}

#ifdef MC_VDU_LIBAVCODEC

/*
 * libavcodec gives pictures in display order, and holds some back; the
 * block writes each as it is decoded.  The buffer it asks for last while
 * it takes a packet is that packet's picture.
 */
static int mc_vdu2_get_buffer(AVCodecContext *ctx, AVFrame *f, int flags)
{
    McVdu2Stream *t = ctx->opaque;
    int ret = avcodec_default_get_buffer2(ctx, f, flags);

    if (ret >= 0) {
        av_frame_unref(t->last);
        ret = av_frame_ref(t->last, f);
    }
    return ret;
}

static bool mc_vdu2_open(McVdu2Stream *t)
{
    const AVCodec *codec = avcodec_find_decoder(t->h264 ? AV_CODEC_ID_H264
                                                        : AV_CODEC_ID_HEVC);

    if (t->ctx) {
        return true;
    }
    t->ctx = codec ? avcodec_alloc_context3(codec) : NULL;
    t->last = av_frame_alloc();
    if (!t->ctx || !t->last) {
        return false;
    }
    t->ctx->thread_count = 1;
    t->ctx->opaque = t;
    t->ctx->get_buffer2 = mc_vdu2_get_buffer;
    t->ctx->flags |= AV_CODEC_FLAG_LOW_DELAY;
    return avcodec_open2(t->ctx, codec, NULL) >= 0;
}

static void mc_vdu2_row(const AVFrame *f, int c, int y, uint8_t *out,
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

static void mc_vdu2_store(const AVFrame *f, int w, int h, hwaddr luma,
                          hwaddr chroma, int pitch)
{
    g_autofree uint8_t *row = g_malloc0(ROUND_UP(w, 2));

    w = MIN(w, f->width);
    h = MIN(h, f->height);
    for (int y = 0; y < h; y++) {
        mc_vdu2_row(f, 0, y, row, 1, w);
        mc_mem_write(luma + (hwaddr)y * pitch, row, w);
    }
    for (int y = 0; y < h / 2; y++) {
        mc_vdu2_row(f, 1, y, row, 2, w / 2);
        mc_vdu2_row(f, 2, y, row + 1, 2, w / 2);
        mc_mem_write(chroma + (hwaddr)y * pitch, row, w);
    }
}

/* The picture whose slices are in t->unit */
static bool mc_vdu2_picture(McVdu2State *s, McVdu2Stream *t)
{
    AVPacket *pkt;
    AVFrame *f;
    int ret;

    if (!mc_vdu2_open(t)) {
        return false;
    }
    pkt = av_packet_alloc();
    f = av_frame_alloc();
    if (!pkt || !f || av_new_packet(pkt, t->unit->len) < 0) {
        av_packet_free(&pkt);
        av_frame_free(&f);
        return false;
    }
    memcpy(pkt->data, t->unit->data, t->unit->len);
    av_frame_unref(t->last);
    ret = avcodec_send_packet(t->ctx, pkt);
    while (avcodec_receive_frame(t->ctx, f) >= 0) {
        av_frame_unref(f);
    }
    av_packet_free(&pkt);
    av_frame_free(&f);
    if (ret < 0 || !t->last->data[0]) {
        qemu_log_mask(LOG_GUEST_ERROR, "mc-vdu2: %s, %u bytes: cannot be "
                      "decoded\n", t->h264 ? "H.264" : "H.265", t->unit->len);
        return false;
    }
    if (REG(s, R_CFG) & CFG_LINEAR) {
        mc_vdu2_store(t->last, t->w, t->h, mc_vdu2_addr(s, R_LIN_Y),
                      mc_vdu2_addr(s, R_LIN_C), ROUND_UP(t->w, 64));
    }
    if (REG(s, R_CFG) & CFG_COMP) {
        const int pitch = ROUND_UP(t->w, 16);

        mc_vdu2_store(t->last, t->w, t->h, mc_vdu2_addr(s, R_COMP_Y),
                      mc_vdu2_addr(s, R_COMP_C), pitch);
        REG(s, R_BYTES) = pitch * t->h * 3 / 2;
    }
    return true;
}

#else

static bool mc_vdu2_picture(McVdu2State *s, McVdu2Stream *t)
{
    qemu_log_mask(LOG_UNIMP, "mc-vdu2: built without libavcodec\n");
    return true;
}

#endif

/* The next start code at or after i: its first byte, or len */
static size_t mc_vdu2_code(const uint8_t *p, size_t i, size_t len)
{
    for (; i + 3 <= len; i++) {
        if (!p[i] && !p[i + 1] && p[i + 2] == 1) {
            return i;
        }
    }
    return len;
}

static int mc_vdu2_nal(bool h264, uint8_t b)
{
    return h264 ? b & 0x1F : b >> 1 & 0x3F;
}

static bool mc_vdu2_is_slice(bool h264, uint8_t b)
{
    int t = mc_vdu2_nal(h264, b);

    return h264 ? t == 1 || t == 5 : t < 32;
}

static uint32_t mc_vdu2_bits(const uint8_t *p, size_t len, size_t *pos, int n)
{
    uint32_t v = 0;

    for (; n > 0; n--, ++*pos) {
        v = v << 1 | (*pos / 8 < len ? p[*pos / 8] >> (7 - *pos % 8) & 1 : 0);
    }
    return v;
}

static uint32_t mc_vdu2_ue(const uint8_t *p, size_t len, size_t *pos)
{
    int n = 0;

    while (n < 31 && *pos / 8 < len && !mc_vdu2_bits(p, len, pos, 1)) {
        n++;
    }
    return (1u << n) - 1 + mc_vdu2_bits(p, len, pos, n);
}

/*
 * The parameter sets (and such) in front of a slice at a.  What else is
 * before it in the ring is the end of another slice, longer than this looks
 * back, or this picture's own.
 */
static void mc_vdu2_sets(McVdu2State *s, McVdu2Stream *t, hwaddr a)
{
    g_autofree uint8_t *p = g_malloc(SETS_MAX);
    size_t i, next, from = SETS_MAX;
    uint32_t n = MIN(SETS_MAX, a & 0x7FFFFFFF);

    if (!mc_mem_read(a - n, p + SETS_MAX - n, n)) {
        return;
    }
    for (i = SETS_MAX - n; i < SETS_MAX; i = next + 3) {
        i = mc_vdu2_code(p, i, SETS_MAX);
        next = i + 3;
        if (i + 4 >= SETS_MAX) {
            break;
        }
        next = mc_vdu2_code(p, i + 3, SETS_MAX) - 3;
        if (mc_vdu2_is_slice(t->h264, p[i + 3])) {
            from = SETS_MAX;
            continue;
        }
        if (from == SETS_MAX) {
            from = i;
        }
        if (!t->h264 && mc_vdu2_nal(false, p[i + 3]) == 34) {
            size_t pos = 16;
            uint32_t pps = mc_vdu2_ue(p + i + 3, next - i, &pos) & 63;

            mc_vdu2_ue(p + i + 3, next - i, &pos);
            t->dependent = deposit64(t->dependent, pps, 1,
                                     mc_vdu2_bits(p + i + 3, next - i, &pos,
                                                  1));
        }
    }
    if (from < SETS_MAX) {
        n = SETS_MAX - from;            /* less the slice's start code */
        g_byte_array_append(t->unit, p + from, n >= 3 ? n - 3 : 0);
    }
}

static bool mc_vdu2_owns(const McVdu2Stream *t, uint32_t buf)
{
    for (int i = 0; buf && i < BUFFERS; i++) {
        if (t->buf[i] == buf) {
            return true;
        }
    }
    return false;
}

static McVdu2Stream *mc_vdu2_find(McVdu2State *s, bool intra, uint32_t buf)
{
    const uint32_t size = REG(s, R_SIZE);
    const uint32_t w = extract32(size, 0, 16), h = extract32(size, 16, 16);
    const bool h264 = REG(s, R_CFG) & CFG_H264;
    const uint32_t ref = intra ? buf : REG(s, R_REF_Y);
    McVdu2Stream *t, *old = &s->stream[0];

    for (int i = 0; i < STREAMS; i++) {
        t = &s->stream[i];
        if (t->used && t->h264 == h264 && t->w == w && t->h == h &&
            mc_vdu2_owns(t, ref)) {
            break;
        }
        if (!t->used || (old->used && t->tick < old->tick)) {
            old = t;
        }
        t = NULL;
    }
    if (!t) {
        t = old;
        mc_vdu2_close(t);
        t->used = true;
        t->h264 = h264;
        t->w = w;
        t->h = h;
        t->unit = g_byte_array_new();
    }
    t->tick = ++s->tick;
    for (int i = 0; i < STREAMS; i++) {
        for (int j = 0; &s->stream[i] != t && j < BUFFERS; j++) {
            if (s->stream[i].buf[j] == buf) {
                s->stream[i].buf[j] = 0;
            }
        }
    }
    if (!mc_vdu2_owns(t, buf)) {
        memmove(&t->buf[1], &t->buf[0], sizeof(t->buf) - sizeof(t->buf[0]));
        t->buf[0] = buf;
    }
    return t;
}

/*
 * The slice after the one of n bytes at p, where it is the same picture's:
 * its first block, or 0.  The length covers the next NAL's start code.
 */
static uint32_t mc_vdu2_next(const McVdu2Stream *t, hwaddr a,
                             const uint8_t *p, uint32_t n, uint32_t count)
{
    const bool h264 = t->h264;
    uint8_t b[64];
    size_t pos;
    uint32_t v;

    if (n >= 3 && !p[n - 3] && !p[n - 2] && p[n - 1] == 1 &&
           mc_mem_read(a + n, b, sizeof(b))) {
        if (!mc_vdu2_is_slice(h264, b[0])) {
            return 0;
        }
        if (h264) {
            pos = 8;
            return mc_vdu2_ue(b, sizeof(b), &pos);
        }
        pos = 16;
        if (mc_vdu2_bits(b, sizeof(b), &pos, 1)) {
            return 0;
        }
        if (mc_vdu2_nal(h264, b[0]) >= 16 && mc_vdu2_nal(h264, b[0]) < 24) {
            pos++;                      /* no_output_of_prior_pics_flag */
        }
        v = mc_vdu2_ue(b, sizeof(b), &pos) & 63;
        pos += t->dependent >> v & 1;   /* dependent_slice_segment_flag */
        return count < 2 ? 0 : mc_vdu2_bits(b, sizeof(b), &pos,
                                            32 - clz32(count - 1));
    }
    return 0;
}

static uint32_t mc_vdu2_slice(McVdu2State *s)
{
    static const uint8_t code[3] = { 0, 0, 1 };
    const uint32_t cfg = REG(s, R_CFG);
    const bool h264 = cfg & CFG_H264, intra = !extract32(cfg, 4, 2);
    const uint32_t len = REG(s, R_LEN) & 0x7FFFFFFF;
    const uint32_t w = extract32(REG(s, R_SIZE), 0, 16);
    const uint32_t h = extract32(REG(s, R_SIZE), 16, 16);
    uint32_t count, wb, last, unit = 16, n, buf;
    g_autofree uint8_t *p = NULL;
    McVdu2Stream *t;
    hwaddr a;
    bool ok = true;

    a = (mc_vdu2_addr(s, R_ADDR) & ~0xFull) | (REG(s, R_ADDR_LOW) & 0xF);
    if (!h264) {
        unit = extract32(REG(s, R_FLAGS), 24, 2);
        unit = unit == 3 ? 8 : 16 << unit;
    }
    wb = DIV_ROUND_UP(w, unit);
    count = wb * DIV_ROUND_UP(h, unit);
    /* the length is 1 KiB more than the NAL's, from the 16 bytes' start */
    n = len > 0x400 + (a & 0xF) ? len - 0x400 - (a & 0xF) : 0;
    n += 8;                             /* was rounded down, see below */
    if (!wb || !count || n > NAL_MAX) {
        qemu_log_mask(LOG_GUEST_ERROR, "mc-vdu2: a slice of %u bytes in %ux%u"
                      "\n", n, w, h);
        return INT_DONE | INT_ERROR;
    }
    p = g_malloc(n);
    if (!mc_mem_read(a, p, n)) {
        return INT_DONE | INT_ERROR;
    }
    /*
     * Up to the start code of the next NAL.  Behind the last one of a unit
     * there is none, only what the ring held before.
     */
    last = mc_vdu2_code(p, 0, n);
    if (last < n) {
        n = last + 3;
    } else if (REG(s, R_PAYLOAD)) {
        uint32_t left = REG(s, R_PAYLOAD), zeros = 0;

        for (last = 0; last < n && left; last++) {
            if (zeros >= 2 && p[last] == 3) {
                zeros = 0;              /* emulation prevention */
                continue;
            }
            zeros = p[last] ? 0 : zeros + 1;
            left--;
        }
        n = last;
    }

    buf = cfg & CFG_COMP ? REG(s, R_COMP_Y) : REG(s, R_LIN_Y);
    t = s->cur;
    if (!t) {
        t = s->cur = mc_vdu2_find(s, intra, buf);
        g_byte_array_set_size(t->unit, 0);
        mc_vdu2_sets(s, t, a);
    }
    g_byte_array_append(t->unit, code, sizeof(code));
    g_byte_array_append(t->unit, p, last);

    last = mc_vdu2_next(t, a, p, n, count);
    if (s->trace) {
        fprintf(stderr, "mc-vdu2: %s %ux%u cfg %08x, %u bytes at 0x%08x, NAL "
                "%d, stream %d, to %08x %08x / %08x %08x hdr %x ref %08x, "
                "next slice at %u\n", h264 ? "H.264" : "H.265", w, h, cfg, n,
                (uint32_t)a, mc_vdu2_nal(h264, p[0]), (int)(t - s->stream),
                REG(s, R_LIN_Y), REG(s, R_LIN_C), REG(s, R_COMP_Y),
                REG(s, R_COMP_C), REG(s, R_HEADER), REG(s, R_REF_Y), last);
    }
    if (!last || last >= count) {
        last = count;
        ok = mc_vdu2_picture(s, t);
        s->cur = NULL;
    }
    last--;
    if (s->version == V_FIRST) {
        REG(s, R_LAST) = (last % wb & 0xFF) << 8 | (last / wb & 0xFF);
    } else {
        REG(s, R_LAST) = (last % wb & 0xFF) | (last / wb & 0xFF) << 8 |
                         (last % wb >> 8 & 1) << 16 |
                         (last / wb >> 8 & 1) << 17;
    }
    return INT_DONE | INT_WRITTEN | (ok ? 0 : INT_ERROR);
}

static void mc_vdu2_done(void *opaque)
{
    McVdu2State *s = opaque;

    REG(s, R_BUSY) = 0;
    REG(s, R_RAW) |= s->result;
    mc_vdu2_update(s);
}

static uint64_t mc_vdu2_read(void *opaque, hwaddr off, unsigned size)
{
    McVdu2State *s = opaque;

    switch (off) {
    case R_VERSION:
        return s->version;
    case R_STATUS:
        return REG(s, R_RAW) & REG(s, R_ENABLE);
    case R_PROBED:
        return REG(s, R_PROBE) == PROBE_WHOLE ? 3u << 28 : 0;
    }
    return REG(s, off);
}

static void mc_vdu2_write(void *opaque, hwaddr off, uint64_t val,
                          unsigned size)
{
    McVdu2State *s = opaque;

    switch (off) {
    case R_VERSION:
    case R_BUSY:
    case R_STATUS:
    case R_RAW:
    case R_LAST:
    case R_BYTES:
        return;
    case R_CLEAR:
        REG(s, R_RAW) &= ~val;
        mc_vdu2_update(s);
        return;
    case R_RESET:
        timer_del(&s->timer);
        REG(s, R_BUSY) = 0;
        REG(s, R_RAW) = 0;
        s->cur = NULL;
        mc_vdu2_update(s);
        return;
    }
    REG(s, off) = val;
    if (off == R_ENABLE) {
        mc_vdu2_update(s);
    } else if (off == R_START && (val & 1) && !timer_pending(&s->timer)) {
        s->result = mc_vdu2_slice(s);
        REG(s, R_BUSY) = 1;
        timer_mod(&s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                             (int64_t)s->job_us * SCALE_US);
    }
}

static const MemoryRegionOps mc_vdu2_ops = {
    .read = mc_vdu2_read,
    .write = mc_vdu2_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void mc_vdu2_reset(DeviceState *dev)
{
    McVdu2State *s = MC_VDU2(dev);

    timer_del(&s->timer);
    memset(s->regs, 0, sizeof(s->regs));
    for (int i = 0; i < STREAMS; i++) {
        mc_vdu2_close(&s->stream[i]);
    }
    s->cur = NULL;
    s->result = 0;
    mc_vdu2_update(s);
}

static void mc_vdu2_init(Object *obj)
{
    McVdu2State *s = MC_VDU2(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &mc_vdu2_ops, s, TYPE_MC_VDU2,
                          VDU_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    timer_init_ns(&s->timer, QEMU_CLOCK_VIRTUAL, mc_vdu2_done, s);
}

static void mc_vdu2_finalize(Object *obj)
{
    McVdu2State *s = MC_VDU2(obj);

    timer_del(&s->timer);
    for (int i = 0; i < STREAMS; i++) {
        mc_vdu2_close(&s->stream[i]);
    }
}

static const Property mc_vdu2_properties[] = {
    DEFINE_PROP_UINT32("version", McVdu2State, version, V_LATEST),
    DEFINE_PROP_UINT32("job-us", McVdu2State, job_us, 1000),
    DEFINE_PROP_BOOL("trace", McVdu2State, trace, false),
};

/* libavcodec's state cannot be saved */
static const VMStateDescription vmstate_mc_vdu2 = {
    .name = TYPE_MC_VDU2,
    .unmigratable = 1,
};

/* Whether pictures are decoded (built with libavcodec), for the tests */
static bool mc_vdu2_get_libavcodec(Object *obj, Error **errp)
{
#ifdef MC_VDU_LIBAVCODEC
    return true;
#else
    return false;
#endif
}

static void mc_vdu2_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    object_class_property_add_bool(klass, "libavcodec",
                                   mc_vdu2_get_libavcodec, NULL);
    object_class_property_set_description(klass, "libavcodec",
#ifdef MC_VDU_LIBAVCODEC
                                          "read-only, on: pictures decode");
#else
                                          "read-only, off: pictures are "
                                          "skipped, nothing written");
#endif
    dc->desc = "Molchip FY10P slice decoder";
    dc->vmsd = &vmstate_mc_vdu2;
    device_class_set_legacy_reset(dc, mc_vdu2_reset);
    device_class_set_props(dc, mc_vdu2_properties);
}

static const TypeInfo mc_vdu2_info = {
    .name              = TYPE_MC_VDU2,
    .parent            = TYPE_SYS_BUS_DEVICE,
    .instance_size     = sizeof(McVdu2State),
    .instance_init     = mc_vdu2_init,
    .instance_finalize = mc_vdu2_finalize,
    .class_init        = mc_vdu2_class_init,
};

static void mc_vdu2_register_types(void)
{
    type_register_static(&mc_vdu2_info);
}

type_init(mc_vdu2_register_types)
