/*
 * Goke GK710xS DSP stand-in: enough of the media.ko <-> DSP interface for a
 * software encoder to take the place of the microcode (gk_fw_*.bin), so the
 * vendor's libadi brings video up and hands encoded frames to its caller.
 *
 * The DSP is Ambarella A5s lineage (see amb-dsp.c for the S3L): two cores
 * whose only registers the ARM touches are their code bases, a reset word,
 * and the chip id.  Everything else goes through DRAM, from a header the
 * ARM keeps at PPM + 0x1000 (phys 0xC0001000; hal.ko HAL_DSP_Init):
 *
 *   +0x00  default data (PPM + 0x180000): media.ko writes the bitstream
 *          buffer (BSB) and the frame descriptor ring at +0x20..+0x34
 *   +0x04  command buffer   {u32 seq, u32 count, count x 128-byte commands}
 *   +0x0C  message queue    16 x 256 bytes, one consumed per interrupt
 *   +0x24  default commands, executed once at boot
 *   +0x34  vdsp_info        [0], [1]: interrupt gate; [3]: acknowledged seq
 *
 * There is no doorbell.  The DSP raises IRQ 25 once a frame; the ARM's
 * handler (HAL_DSP2_Irq) takes the next message slot, and publishes the
 * next command block only once vdsp_info[3] echoes the last one's seq.  So
 * this is a heartbeat: each tick executes a new command block if there is
 * one, encodes a picture for every stream that is running, writes the
 * message and raises the interrupt.
 *
 * Frames: the BSB is one ring for every stream, and each frame is described
 * by a 32-byte entry in the descriptor ring (frame number, PTS -- 0xC0C0C0C0
 * means empty, so it goes last --, DSP address, type and size, stream id,
 * the per-start session index the ARM checks).  H.264 streams get a fresh
 * SPS + PPS + IDR each frame (hantro-h264.c), MJPEG ones a whole JPEG
 * (jpeg-enc.c).
 *
 * OSD: command 0x6007 names, per stream, up to three areas of 8-bit
 * indices into 256-entry {V, U, Y, A} colour tables in DRAM.  The DSP is
 * only given addresses and re-reads both every frame -- libadi redraws by
 * writing the memory -- so every frame blends the areas as they are then.
 *
 * The firmware itself is never run, but it has to be there: the cores are
 * OpenRISC, and both of its code sections begin with the same four vectors,
 * an l.j with an l.nop in its delay slot each.  A core let go where there are
 * none stays dead -- no interrupt, no video -- as it would on a camera whose
 * ARM failed to load or decrypt the firmware.  docs/goke-gk710x.md has the
 * protocol and where each piece of it was read.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qemu/units.h"
#include "system/dma.h"
#include "jpeg-enc.h"
#include "hantro-h264.h"

#define TYPE_GK_DSP "gk-dsp"
OBJECT_DECLARE_SIMPLE_TYPE(GkDspState, GK_DSP)

/* Register window: core A at +0 (0xA0150000), core B at +0x10000. */
#define GK_DSP_MMIO_SIZE    0x20000
#define REG_ENTRY           0x00008     /* of either core: its first code */
#define REG_B               0x10000
#define REG_B_RESET         0x10000     /* 0xF: out of reset, 0xF0: in */
#define REG_CHIP_ID0        0x10188     /* "S201", "C201", ... */
#define REG_CHIP_ID1        0x1018C     /* "7KG" */
#define REG_B_STATE         0x14000     /* HAL_DSP_Suspend polls for 2 */
#define CHIP_ID1_GK7        0x00474B37

#define DDR_BASE            0xC0000000u
#define HDR_ADDR            0xC0001000u /* PPM + 0x1000 */
#define HDR_DEFDATA         0x00
#define HDR_CMDBUF          0x04
#define HDR_MSGQ            0x0C
#define HDR_MSGQ_SIZE       0x10
#define HDR_DEFCMD          0x24
#define HDR_VDSP_INFO       0x34

/* default data: what SYS_Enable_Preview tells the DSP about its output */
#define DD_BSB              0x20
#define DD_RING             0x28
#define DD_BSB_SIZE         0x2C
#define DD_RING_SIZE        0x34

#define CMD_SIZE            128
#define CMD_MAX             31
#define MSG_SIZE            256

/* message fields media.ko reads (VENC_ENCODE_Parse_Msg, dsp2_irq) */
#define MSG_MODE            0x00        /* 0: camera */
#define MSG_COUNT           0x04
#define MSG_BSB_WP          0x18
#define MSG_PREVIEW         0x48        /* non-zero: preview started */
#define MSG_DESC_TOTAL      0x60
#define MSG_ENC_STATE       0x74
#define MSG_ENC_ACTIVE      0x78        /* u16 */
#define MSG_LIMIT           0x80        /* must be 0 */
#define MSG_STREAM_STATE    0x98        /* u8 at +2 * stream: 1 encoding */

/* command codes (bits 30..31 of an encode command carry the stream) */
#define CMD_H264_SETUP      0x1002
#define CMD_JPEG_SETUP      0x1003
#define CMD_H264_START      0x3004
#define CMD_ENC_STOP        0x3007
#define CMD_JPEG_START      0x4006
#define CMD_ENC_SIZE        0x6003
#define CMD_IDLE            0x1008      /* media.ko waits for STATE_IDLE */
#define CMD_VIDEO           0x3001      /* the sensor's picture: video again */
#define CMD_OSD             0x6007

#define STATE_IDLE          6           /* in MSG_ENC_STATE */

#define DESC_SIZE           32
#define PTS_EMPTY           0xC0C0C0C0u
#define PIC_IDR             1           /* GADI_VENC_IDR_FRAME */
#define PIC_JPEG            5           /* GADI_VENC_JPEG_FRAME */

#define STREAMS             4
#define OSD_AREAS           3
#define ENC_MAX_DIM         2560        /* the OSD's own width limit too */

typedef struct GkDspOsdArea {
    uint32_t clut, data;                /* DSP addresses */
    uint16_t pitch, x, y, w, h;
} GkDspOsdArea;

typedef struct GkDspStream {
    bool jpeg;                          /* set up as MJPEG (0x1003) */
    bool running;
    uint16_t x, y, w, h;                /* encode window (0x6003) */
    int8_t session;                     /* index of the latest start */
    uint8_t jpeg_session;               /* the index 0x1003 carried */
    uint32_t frames;
    uint8_t osd_count;
    GkDspOsdArea osd[OSD_AREAS];
} GkDspStream;

struct GkDspState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    uint32_t regs[GK_DSP_MMIO_SIZE / 4];
    QEMUTimer tick;
    qemu_irq irq_vcore;                 /* IRQ 25 */
    qemu_irq irq_vsync;                 /* IRQ 61, sensor vsync */
    qemu_irq irq_lastpix;               /* IRQ 59, last pixel */

    char *chip;
    uint32_t fps;
    char *dump_dir;
    bool debug;

    uint32_t chip_id0;
    bool booted;
    bool idle;                          /* told to stop video */
    uint32_t last_seq;
    uint32_t msg_count;                 /* messages ever written */
    uint32_t desc_idx;                  /* next descriptor */
    uint32_t desc_total;
    uint32_t bsb_off;                   /* next free byte in the BSB */
    GkDspStream st[STREAMS];
};

static uint32_t ld32(uint32_t a)
{
    uint32_t v = 0;

    dma_memory_read(&address_space_memory, a, &v, 4, MEMTXATTRS_UNSPECIFIED);
    return le32_to_cpu(v);
}

static void st32(uint32_t a, uint32_t v)
{
    v = cpu_to_le32(v);
    dma_memory_write(&address_space_memory, a, &v, 4, MEMTXATTRS_UNSPECIFIED);
}

/* A DSP address (physical & 0x3FFFFFFF) back to a physical one. */
static uint32_t phys(uint32_t dsp)
{
    return dsp | DDR_BASE;
}

static uint32_t hdr(int off)
{
    return ld32(HDR_ADDR + off);
}

/* ------------------------------------------------------------------ */
/* Commands                                                            */

static void gk_dsp_osd(GkDspState *s, GkDspStream *st, uint32_t c)
{
    uint8_t b[64];
    unsigned n, i;

    dma_memory_read(&address_space_memory, c, b, sizeof(b),
                    MEMTXATTRS_UNSPECIFIED);
    n = (b[4] & 0x2) ? (b[4] >> 2) & 3 : 0;
    st->osd_count = MIN(n, OSD_AREAS);
    for (i = 0; i < st->osd_count; i++) {
        GkDspOsdArea *a = &st->osd[i];

        a->clut  = ldl_le_p(b + 0x08 + 4 * i);
        a->data  = ldl_le_p(b + 0x14 + 4 * i);
        a->pitch = lduw_le_p(b + 0x20 + 2 * i);
        a->x     = lduw_le_p(b + 0x26 + 2 * i);
        a->y     = lduw_le_p(b + 0x2C + 2 * i);
        a->w     = lduw_le_p(b + 0x32 + 2 * i);
        a->h     = lduw_le_p(b + 0x38 + 2 * i);
        if (s->debug) {
            fprintf(stderr, "gk-dsp: osd s%td area %u %ux%u at %u,%u "
                    "pitch %u clut %08x data %08x\n", st - s->st, i,
                    a->w, a->h, a->x, a->y, a->pitch, a->clut, a->data);
        }
    }
    if (s->debug && !st->osd_count) {
        fprintf(stderr, "gk-dsp: osd s%td off\n", st - s->st);
    }
}

static void gk_dsp_emit_end(GkDspState *s, unsigned sid);

static bool gk_dsp_running(GkDspState *s)
{
    for (unsigned i = 0; i < STREAMS; i++) {
        if (s->st[i].running) {
            return true;
        }
    }
    return false;
}

static void gk_dsp_command(GkDspState *s, uint32_t c)
{
    uint32_t word = ld32(c);
    uint32_t code = word & 0xFFFF;
    unsigned sid = word >> 30;
    GkDspStream *st = &s->st[sid];

    if (s->debug) {
        fprintf(stderr, "gk-dsp: cmd %08x\n", word);
    }
    switch (code) {
    case CMD_ENC_SIZE: {
        uint32_t xy = ld32(c + 8), wh = ld32(c + 12);

        st->x = xy & 0xFFFF;
        st->y = xy >> 16;
        st->w = wh & 0xFFFF;
        st->h = wh >> 16;
        break;
    }
    case CMD_H264_SETUP:
        st->jpeg = false;
        break;
    case CMD_JPEG_SETUP:
        if (word & 0x3FFF0000) {
            break;      /* 0x1003 without a stream: a still capture */
        }
        st->jpeg = true;
        st->jpeg_session = (ld32(c + 0x20) >> 17) & 0xF;
        break;
    case CMD_H264_START:
    case CMD_JPEG_START:
        /*
         * media.ko reads the ring from its start, and counts descriptors and
         * sessions from nothing, whenever no stream was running before.
         */
        if (!gk_dsp_running(s)) {
            s->desc_idx = s->desc_total = 0;
            for (unsigned i = 0; i < STREAMS; i++) {
                s->st[i].session = -1;
            }
        }
        /* sub_240D0: -1 at first, one up at every start, 15 then 0 */
        st->session = (st->session + 1) & 0xF;
        st->running = true;
        break;
    case CMD_ENC_STOP:
        if (st->running) {
            st->running = false;
            gk_dsp_emit_end(s, sid);
        }
        break;
    case CMD_IDLE:
        s->idle = true;
        for (unsigned i = 0; i < STREAMS; i++) {
            s->st[i].running = false;
        }
        break;
    case CMD_VIDEO:
        s->idle = false;
        break;
    case CMD_OSD:
        gk_dsp_osd(s, st, c);
        break;
    default:
        break;      /* ISP, VOUT, capture set-up: nothing to model */
    }
}

/* A {seq, count, commands} block: run it unless it was run already. */
static bool gk_dsp_block(GkDspState *s, uint32_t buf, bool always)
{
    uint32_t seq = ld32(buf), n = ld32(buf + 4), i;

    if (!always && seq == s->last_seq) {
        return false;
    }
    for (i = 0; i < n && i < CMD_MAX; i++) {
        gk_dsp_command(s, buf + 8 + i * CMD_SIZE);
    }
    return true;
}

/* ------------------------------------------------------------------ */
/* Pictures                                                            */

/* 75% colour bars, BT.601 studio range, and a bright bar moving across */
static const uint8_t bar_y[8] = { 180, 162, 131, 112, 84, 65, 35, 16 };
static const uint8_t bar_u[8] = { 128, 44, 156, 72, 184, 100, 212, 128 };
static const uint8_t bar_v[8] = { 128, 142, 44, 58, 198, 212, 114, 128 };

static void gk_dsp_picture(uint8_t *y, uint8_t *u, uint8_t *v, int w, int h,
                           uint32_t frame)
{
    int mark = (int)((frame * 8) % (uint32_t)w);

    for (int r = 0; r < h; r++) {
        for (int c = 0; c < w; c++) {
            int b = c * 8 / w;

            y[r * w + c] = (c >= mark && c < mark + 8) ? 235 : bar_y[b];
        }
    }
    for (int r = 0; r < h / 2; r++) {
        for (int c = 0; c < w / 2; c++) {
            int b = 2 * c * 8 / w;

            u[r * (w / 2) + c] = bar_u[b];
            v[r * (w / 2) + c] = bar_v[b];
        }
    }
}

/* Blend a stream's OSD areas into its picture, as they are in DRAM now. */
static void gk_dsp_blend(GkDspStream *st, uint8_t *y, uint8_t *u, uint8_t *v,
                         int w, int h)
{
    for (unsigned i = 0; i < st->osd_count; i++) {
        GkDspOsdArea *a = &st->osd[i];
        uint8_t clut[256 * 4];
        g_autofree uint8_t *px = NULL;
        size_t len = (size_t)a->pitch * a->h;

        if (!a->w || !a->h || a->pitch < a->w || len > 0x100000) {
            continue;
        }
        px = g_malloc(len);
        dma_memory_read(&address_space_memory, phys(a->clut), clut,
                        sizeof(clut), MEMTXATTRS_UNSPECIFIED);
        dma_memory_read(&address_space_memory, phys(a->data), px, len,
                        MEMTXATTRS_UNSPECIFIED);
        for (int r = 0; r < a->h && a->y + r < h; r++) {
            for (int c = 0; c < a->w && a->x + c < w; c++) {
                const uint8_t *e = clut + 4 * px[r * a->pitch + c];
                int al = e[3], py = a->y + r, pc = a->x + c;
                uint8_t *dy = &y[py * w + pc];

                if (!al) {
                    continue;
                }
                *dy = (e[2] * al + *dy * (255 - al)) / 255;
                if (!(py & 1) && !(pc & 1)) {
                    uint8_t *du = &u[(py / 2) * (w / 2) + pc / 2];
                    uint8_t *dv = &v[(py / 2) * (w / 2) + pc / 2];

                    *du = (e[1] * al + *du * (255 - al)) / 255;
                    *dv = (e[0] * al + *dv * (255 - al)) / 255;
                }
            }
        }
    }
}

static const uint8_t q_luma[64] = {
    16, 11, 10, 16, 24, 40, 51, 61,     12, 12, 14, 19, 26, 58, 60, 55,
    14, 13, 16, 24, 40, 57, 69, 56,     14, 17, 22, 29, 51, 87, 80, 62,
    18, 22, 37, 56, 68, 109, 103, 77,   24, 35, 55, 64, 81, 104, 113, 92,
    49, 64, 78, 87, 103, 121, 120, 101, 72, 92, 95, 98, 112, 100, 103, 99,
};
static const uint8_t q_chroma[64] = {
    17, 18, 24, 47, 99, 99, 99, 99,     18, 21, 26, 66, 99, 99, 99, 99,
    24, 26, 56, 99, 99, 99, 99, 99,     47, 66, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,     99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,     99, 99, 99, 99, 99, 99, 99, 99,
};

/* One picture of a stream, encoded; NULL if it cannot be. */
static GByteArray *gk_dsp_encode(GkDspStream *st)
{
    int w = st->w, h = st->h;
    GByteArray *bs;

    if (w < 16 || h < 16 || w > ENC_MAX_DIM || h > ENC_MAX_DIM ||
        ((w | h) & 1)) {
        return NULL;
    }
    bs = g_byte_array_new();
    if (st->jpeg) {
        g_autofree uint8_t *y = g_malloc((size_t)w * h);
        g_autofree uint8_t *u = g_malloc((size_t)w * h / 4);
        g_autofree uint8_t *v = g_malloc((size_t)w * h / 4);
        size_t cap = (size_t)w * h * 2 + 1024;
        g_autofree uint8_t *scan = g_malloc(cap);
        bool overflow;
        size_t n;

        gk_dsp_picture(y, u, v, w, h, st->frames);
        gk_dsp_blend(st, y, u, v, w, h);
        jpeg_enc_header(bs, w, h, q_luma, q_chroma);
        n = jpeg_enc_scan(y, w, u, v, w / 2, w, h, q_luma, q_chroma, true,
                          scan, cap, &overflow);
        if (overflow) {
            g_byte_array_unref(bs);
            return NULL;
        }
        g_byte_array_append(bs, scan, n);
    } else {
        int mbw = (w + 15) / 16, mbh = (h + 15) / 16;
        int pw = mbw * 16, ph = mbh * 16;
        g_autofree uint8_t *y = g_malloc0((size_t)pw * ph);
        g_autofree uint8_t *u = g_malloc0((size_t)pw * ph / 4);
        g_autofree uint8_t *v = g_malloc0((size_t)pw * ph / 4);
        g_autofree uint8_t *uv = g_malloc((size_t)pw * ph / 2);
        size_t cap = (size_t)mbw * mbh * 512 + 256;
        g_autofree uint8_t *slice = g_malloc(cap);
        uint8_t sets[128];
        H264Enc e;
        size_t sn, n;

        gk_dsp_picture(y, u, v, pw, ph, st->frames);
        gk_dsp_blend(st, y, u, v, pw, ph);
        for (int r = 0; r < ph / 2; r++) {      /* NV12 */
            for (int c = 0; c < pw / 2; c++) {
                uv[r * pw + 2 * c] = u[r * (pw / 2) + c];
                uv[r * pw + 2 * c + 1] = v[r * (pw / 2) + c];
            }
        }
        sn = h264_enc_baseline_headers(w, h, sets);
        memset(&e, 0, sizeof(e));
        h264_enc_parse_headers(&e, sets, sn);
        g_byte_array_append(bs, sets, sn);
        n = h264_enc_frame(&e, true, 30, mbw, mbh, y, pw, uv, pw, slice, cap);
        if (n > cap) {
            g_byte_array_unref(bs);
            return NULL;
        }
        g_byte_array_append(bs, slice, n);
    }
    return bs;
}

/* ------------------------------------------------------------------ */
/* Output                                                              */

static void gk_dsp_descriptor(GkDspState *s, unsigned sid, uint32_t addr,
                              uint32_t size, int type, uint32_t pts)
{
    uint32_t dd = phys(hdr(HDR_DEFDATA));
    uint32_t ring = phys(ld32(dd + DD_RING));
    uint32_t n = ld32(dd + DD_RING_SIZE) / DESC_SIZE;
    GkDspStream *st = &s->st[sid];
    uint8_t d[DESC_SIZE] = { 0 };
    uint32_t at;

    if (!n || ring == DDR_BASE) {
        return;
    }
    at = ring + (s->desc_idx % n) * DESC_SIZE;
    stl_le_p(d + 0x00, st->frames);
    stl_le_p(d + 0x04, PTS_EMPTY);
    stl_le_p(d + 0x08, addr);
    stl_le_p(d + 0x0C, (size << 8) | type);
    d[0x10] = sid << 6;
    d[0x11] = (st->jpeg ? st->jpeg_session : st->session) & 0xF;
    dma_memory_write(&address_space_memory, at, d, sizeof(d),
                     MEMTXATTRS_UNSPECIFIED);
    st32(at + 4, pts);              /* last: the slot is full from here */
    s->desc_idx++;
    s->desc_total++;
}

/* The end-of-stream marker a stop leaves for a reader blocked on it. */
static void gk_dsp_emit_end(GkDspState *s, unsigned sid)
{
    gk_dsp_descriptor(s, sid, 0xFFFFFFFF, 0xFFFFFF, 0, 0xFFFFFFFF);
}

static void gk_dsp_emit(GkDspState *s, unsigned sid)
{
    GkDspStream *st = &s->st[sid];
    uint32_t dd = phys(hdr(HDR_DEFDATA));
    uint32_t bsb = ld32(dd + DD_BSB), size = ld32(dd + DD_BSB_SIZE);
    g_autoptr(GByteArray) bs = NULL;
    uint32_t off, first;

    if (!bsb || !size) {
        return;
    }
    bs = gk_dsp_encode(st);
    if (!bs || bs->len > size / 2 || bs->len > 0x7FFFFF) {
        return;
    }
    /* the ARM maps the BSB twice back to back: a frame may wrap */
    off = s->bsb_off % size;
    first = MIN(bs->len, size - off);
    dma_memory_write(&address_space_memory, phys(bsb) + off, bs->data, first,
                     MEMTXATTRS_UNSPECIFIED);
    if (first < bs->len) {
        dma_memory_write(&address_space_memory, phys(bsb), bs->data + first,
                         bs->len - first, MEMTXATTRS_UNSPECIFIED);
    }
    s->bsb_off = ROUND_UP(off + bs->len, 32) % size;
    gk_dsp_descriptor(s, sid, bsb + off, bs->len,
                      st->jpeg ? PIC_JPEG : PIC_IDR,
                      st->frames * (90000 / MAX(s->fps, 1)));
    if (s->dump_dir) {
        g_autofree char *path = g_strdup_printf("%s/s%u-%05u.%s", s->dump_dir,
                                                sid, st->frames,
                                                st->jpeg ? "jpg" : "h264");

        g_file_set_contents(path, (const char *)bs->data, bs->len, NULL);
    }
    st->frames++;
}

static void gk_dsp_message(GkDspState *s)
{
    uint32_t q = phys(hdr(HDR_MSGQ)), qsize = hdr(HDR_MSGQ_SIZE);
    uint32_t slots = qsize / MSG_SIZE, dd = phys(hdr(HDR_DEFDATA));
    uint8_t m[MSG_SIZE] = { 0 };
    bool any = gk_dsp_running(s);

    if (!slots || q == DDR_BASE) {
        return;
    }
    stl_le_p(m + MSG_MODE, 0);
    stl_le_p(m + MSG_COUNT, ++s->msg_count);
    stl_le_p(m + MSG_BSB_WP, ld32(dd + DD_BSB) + s->bsb_off);
    stl_le_p(m + MSG_PREVIEW, !s->idle);
    stl_le_p(m + MSG_DESC_TOTAL, s->desc_total);
    for (unsigned i = 0; i < STREAMS; i++) {
        m[MSG_STREAM_STATE + 2 * i] = s->st[i].running;
    }
    stl_le_p(m + MSG_ENC_STATE, s->idle ? STATE_IDLE : any);
    stw_le_p(m + MSG_ENC_ACTIVE, any);
    stl_le_p(m + MSG_LIMIT, 0);
    dma_memory_write(&address_space_memory,
                     q + ((s->msg_count - 1) % slots) * MSG_SIZE, m,
                     sizeof(m), MEMTXATTRS_UNSPECIFIED);
}

static void gk_dsp_tick(void *opaque)
{
    GkDspState *s = opaque;
    uint32_t cmd = phys(hdr(HDR_CMDBUF)), info = phys(hdr(HDR_VDSP_INFO));

    timer_mod(&s->tick, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              NANOSECONDS_PER_SECOND / MAX(s->fps, 1));

    if (cmd != DDR_BASE && gk_dsp_block(s, cmd, false)) {
        s->last_seq = ld32(cmd);
    }
    for (unsigned i = 0; i < STREAMS; i++) {
        if (s->st[i].running) {
            gk_dsp_emit(s, i);
        }
    }
    gk_dsp_message(s);
    if (info != DDR_BASE) {
        st32(info + 0x0C, s->last_seq);
        st32(info + 0x00, 0);
        st32(info + 0x04, 1);
    }
    qemu_irq_pulse(s->irq_vsync);
    qemu_irq_pulse(s->irq_lastpix);
    qemu_irq_pulse(s->irq_vcore);
}

#define OR1K_NOP            0x15000000u
#define OR1K_VECTORS        4

static bool gk_dsp_code_at(GkDspState *s, hwaddr core)
{
    uint32_t at = phys(s->regs[(core + REG_ENTRY) / 4]);

    for (unsigned i = 0; i < OR1K_VECTORS; i++) {
        uint32_t jump = ld32(at + 8 * i), slot = ld32(at + 8 * i + 4);

        if (!jump || jump >> 26 || slot != OR1K_NOP) {      /* l.j is 0 */
            qemu_log_mask(LOG_GUEST_ERROR, "gk-dsp: no firmware for core %c "
                          "at 0x%08x (0x%08x 0x%08x): it does not start\n",
                          core ? 'B' : 'A', at, jump, slot);
            return false;
        }
    }
    return true;
}

static void gk_dsp_boot(GkDspState *s)
{
    uint32_t def = phys(hdr(HDR_DEFCMD));

    if (!gk_dsp_code_at(s, 0) || !gk_dsp_code_at(s, REG_B)) {
        if (s->debug) {
            fprintf(stderr, "gk-dsp: no firmware, not booting\n");
        }
        return;
    }

    if (s->debug) {
        fprintf(stderr, "gk-dsp: boot, default commands %u\n",
                ld32(def + 4));
    }
    if (def != DDR_BASE) {
        gk_dsp_block(s, def, true);
    }
    s->booted = true;
    timer_mod(&s->tick, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              NANOSECONDS_PER_SECOND / MAX(s->fps, 1));
}

/* ------------------------------------------------------------------ */
/* Registers                                                           */

static uint64_t gk_dsp_read(void *opaque, hwaddr off, unsigned size)
{
    GkDspState *s = opaque;

    switch (off) {
    case REG_CHIP_ID0:
        return s->chip_id0;
    case REG_CHIP_ID1:
        return CHIP_ID1_GK7;
    case REG_B_STATE:
        return 2;
    default:
        return s->regs[off / 4];
    }
}

static void gk_dsp_write(void *opaque, hwaddr off, uint64_t val,
                         unsigned size)
{
    GkDspState *s = opaque;

    s->regs[off / 4] = val;
    if (off == REG_B_RESET) {
        if (val == 0xF && !s->booted) {
            gk_dsp_boot(s);
        } else if (val == 0xF0) {
            /*
             * Stopped: nothing encodes until the ARM starts it again, and
             * what it is shown goes with what it was drawing.  The cursors
             * stay -- the descriptor and message positions, the command
             * seq, each stream's session count: media.ko keeps its own
             * copies of all of them across a DSP restart and never resets
             * them, so they must go on where they were.
             */
            s->booted = false;
            s->idle = false;
            timer_del(&s->tick);
            for (unsigned i = 0; i < STREAMS; i++) {
                s->st[i].running = false;
                s->st[i].osd_count = 0;
            }
        }
    }
}

/* The HAL has byte and halfword accessors for every block: narrow and wide
 * accesses are merged into, or split across, the 32-bit registers. */
static const MemoryRegionOps gk_dsp_ops = {
    .read = gk_dsp_read,
    .write = gk_dsp_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 8,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static void gk_dsp_reset(DeviceState *dev)
{
    GkDspState *s = GK_DSP(dev);

    timer_del(&s->tick);
    memset(s->regs, 0, sizeof(s->regs));
    memset(s->st, 0, sizeof(s->st));
    for (unsigned i = 0; i < STREAMS; i++) {
        s->st[i].session = -1;
    }
    s->booted = false;
    s->idle = false;
    s->last_seq = 0;
    s->msg_count = 0;
    s->desc_idx = 0;
    s->desc_total = 0;
    s->bsb_off = 0;
}

static void gk_dsp_realize(DeviceState *dev, Error **errp)
{
    GkDspState *s = GK_DSP(dev);
    static const struct { const char *name; uint32_t id; } chips[] = {
        { "gk7102s",   0x31303253 },    /* "S201": id 3, gk_fw_710xs */
        { "gk7101s",   0x31303153 },    /* "S101": id 4 */
        { "gk7102c",   0x31303243 },    /* "C201": 5, or 7 with GPIO 39/40 */
    };

    s->chip_id0 = 0;
    for (unsigned i = 0; i < ARRAY_SIZE(chips); i++) {
        if (!g_strcmp0(s->chip, chips[i].name)) {
            s->chip_id0 = chips[i].id;
        }
    }
    if (!s->chip_id0) {
        error_setg(errp, "gk-dsp: chip '%s' is not gk7101s, gk7102s or "
                   "gk7102c", s->chip);
        return;
    }
    if (s->dump_dir && g_mkdir_with_parents(s->dump_dir, 0755) < 0) {
        error_setg_errno(errp, errno, "gk-dsp: dump-dir %s", s->dump_dir);
        return;
    }
    memory_region_init_io(&s->mmio, OBJECT(s), &gk_dsp_ops, s, TYPE_GK_DSP,
                          GK_DSP_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->mmio);
    sysbus_init_irq(SYS_BUS_DEVICE(s), &s->irq_vcore);
    sysbus_init_irq(SYS_BUS_DEVICE(s), &s->irq_vsync);
    sysbus_init_irq(SYS_BUS_DEVICE(s), &s->irq_lastpix);
    timer_init_ns(&s->tick, QEMU_CLOCK_VIRTUAL, gk_dsp_tick, s);
}

static const Property gk_dsp_properties[] = {
    DEFINE_PROP_STRING("chip", GkDspState, chip),
    DEFINE_PROP_UINT32("fps", GkDspState, fps, 25),
    DEFINE_PROP_STRING("dump-dir", GkDspState, dump_dir),
    DEFINE_PROP_BOOL("debug", GkDspState, debug, false),
};

static void gk_dsp_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = gk_dsp_realize;
    device_class_set_legacy_reset(dc, gk_dsp_reset);
    device_class_set_props(dc, gk_dsp_properties);
    dc->desc = "Goke GK710xS DSP stand-in (software encoder)";
}

static const TypeInfo gk_dsp_info = {
    .name          = TYPE_GK_DSP,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(GkDspState),
    .class_init    = gk_dsp_class_init,
};

static void gk_dsp_register_types(void)
{
    type_register_static(&gk_dsp_info);
}

type_init(gk_dsp_register_types)
