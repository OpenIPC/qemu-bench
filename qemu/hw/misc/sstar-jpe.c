/*
 * SigmaStar Ifado JPEG encoder (JPE), at its frame handshake.
 *
 * RIU bank 0x1237 (0x1F246E00, the DTB's "sstar,cedric-jpe"), 16-bit
 * registers on a 4-byte stride (sstar_mi.ko HalJpeIos*; register
 * indices):
 *
 *   0x00        bit 0 reg_opr_jpeg_enc_en fires a frame
 *               (HalJpeIosEncFire); [7:4] the frame index
 *   0x08..0x0B  the source picture's luma and chroma
 *   0x20        reg_jpe_g_irq_mask, 1 = masked (HalJpeIosMaskIrq)
 *   0x21        reg_jpe_g_irq_clr: the bits to clear (_HalJpeIosClearIrq)
 *   0x22        reg_jpe_g_irq_cpu, the status (HalJpeIosIsr; the SDK's
 *               E_JPE_HAL_IRQ_*): bit 0 frame done, bit 1 output buffer
 *               full, bit 2 its reset, bits 3-6 errors
 *   0x51..0x54  reg_jpeg_wr_base/end_addr: the output buffer, MIU
 *               addresses in 16-byte units, the end inclusive
 *   0x63..0x6C  read only: the frame's output start and end (16-byte
 *               units), its size, the write's end and its byte count
 *
 * The names are the Ifliegen SDK's (sgs_mi.ko's debug information,
 * hal_jpe_ios.c), whose JPE is this one.
 *
 * Its addresses go through the MIU's MMU where the die has one
 * (sstar_miu_rw_cpu), a page at a time, a page with no entry skipped:
 * infinity6c's buffers are MMA, VPA addresses.
 *
 * The driver gives the engine a whole header to copy in front of the scan
 * (0x1C), or writes the header itself and gives the scan's place alone:
 * infinity6c without its stream ring.  The scan is then coded from the
 * registers: the size at 0x01 / 0x02 less the padding of 0x0E, the
 * quantisers from the memory at 0x41 (Y, Cb, Cr, in DQT order), 4:2:2 and
 * the Annex K.3 Huffman tables, as in the header hal_jpe's driver writes.
 *
 * A fired frame completes "done-us" later.  Everything else in the bank is
 * storage.
 *
 * Copyright (c) 2026 OpenIPC.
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
#include "hw/misc/sstar-jpeg.h"
#include "hw/misc/sstar-gop.h"
#include "hw/misc/sstar-ifado-isp.h"
#include "hw/misc/sstar-riu.h"
#include "aw-vinc-logo.h"
#include "hw/misc/sstar-pattern.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_SSTAR_JPE "sstar-jpe"
OBJECT_DECLARE_SIMPLE_TYPE(SstarJpeState, SSTAR_JPE)

#define JPE_REGS            0x80
#define R_CTRL              0x00
#define CTRL_FIRE           (1u << 0)
#define CTRL_YUYV           (1u << 2)
#define CTRL_CR_FIRST       (1u << 3)
#define R_WIDTH             0x01
#define R_HEIGHT            0x02
#define R_MODE              0x03
#define MODE_NO_HANDSHAKE   (1u << 0)
#define R_SRC_Y             0x08
#define R_SRC_C             0x0A
#define R_SRC_PITCH_Y       0x0C
#define R_SRC_PITCH_C       0x0D
#define R_PADDING           0x0E        /* [3:0] right, [7:4] bottom */
#define R_SRC_MODE          0x11        /* [1:0]: 2 a ring of lines, 3 IMI */
#define SRC_RING            2
#define R_RESTART           0x1A
#define R_CMDQ_MASK         0x28
#define R_CMDQ_CLEAR        0x29
#define R_CMDQ_STATUS       0x2A
#define R_CMDQ_FORCE        0x2B
#define R_QTAB              0x40        /* bit 0, its address after */
#define R_QTAB_ADDR         0x41
#define R_CTX               0x48
#define R_FRAME_NUM         0x4A
#define R_ES_RING           0x5A        /* bit 0, the entry's address after */
#define R_ES_ENTRY          0x5B
#define R_ES_MAGIC          0x5D
#define R_DUMP              0x60        /* bit 0, its address after */
#define R_DUMP_ADDR         0x61
#define JPE_CMDQ_BUS        33
#define JPE_MAX_WAIT_US     1000
#define R_WR_BASE_LO        0x51
#define R_WR_BASE_HI        0x52
#define R_INT_MASK          0x20
#define R_INT_FORCE         0x23
#define R_INT_CLEAR         0x21
#define R_INT_STATUS        0x22
#define R_RO_OBUF_SADR      0x63        /* lo, hi */
#define R_RO_OBUF_EADR      0x65
#define R_RO_OBUF_SIZE      0x67
#define R_RO_W2MI_END       0x69
#define R_RO_WBYTE_CNT      0x6B
#define INT_BITS            0x3F
#define INT_FRAME_DONE      (1u << 0)   /* E_JPE_HAL_IRQ_FRAME_DONE */
#define INT_OBUF_FULL       (1u << 1)
#define INT_ENTRY_ERROR     (1u << 5)

#define JPE_BYTES           16          /* the placeholder frame */
#define R_HDR_CTRL          0x1C        /* [0] copy, [14:8] size - 1 */
#define R_HDR_LO            0x1D
#define R_HDR_HI            0x1E
#define R_WR_END_LO         0x53
#define R_WR_END_HI         0x54
#define HDR_MAX             2048
#define OUT_MAX             (8 * MiB)   /* a scan larger is not coded */
#define DIM_MAX             8192

struct SstarJpeState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *done;
    uint16_t regs[JPE_REGS];

    uint32_t done_us;
    bool trace;
    bool ifado;
    uint32_t frames;
    uint32_t ticket;
};

typedef struct JpeSource {
    uint8_t *y, *uv;            /* NV12 or NV21, or YUYV in y alone */
    int stride;
    bool packed, cr_first;
} JpeSource;

/*
 * A baseline JPEG scan (sstar-jpeg.h), coded with the tables of the
 * header the driver gives the engine (DQT, SOF0, DHT, SOS), of the test
 * pattern of sstar-pattern.h (the OpenIPC logo on navy, its dot) at the
 * header's size and sampling.
 */
typedef SstarJpegTables JpeTables;
typedef SstarJpegBits JpeBits;

static bool jpe_parse(const uint8_t *b, size_t n, JpeTables *t, size_t *hdr)
{
    size_t i = 2;
    int c, k;

    memset(t, 0, sizeof(*t));
    if (n < 4 || b[0] != 0xFF || b[1] != 0xD8) {
        return false;
    }
    while (i + 4 <= n) {
        const uint8_t *d = b + i + 4;
        uint8_t m;
        size_t l, dl;

        if (b[i] != 0xFF) {
            return false;
        }
        m = b[i + 1];
        l = b[i + 2] << 8 | b[i + 3];
        if (l < 2 || i + 2 + l > n) {
            return false;
        }
        dl = l - 2;

        if (m == 0xDB) {                /* DQT, 8-bit tables */
            for (k = 0; k + 65 <= (int)dl; k += 65) {
                memcpy(t->q[d[k] & 3], d + k + 1, 64);
            }
        } else if (m == 0xC0) {         /* SOF0 */
            if (dl < 6 || d[5] != 3 || dl < 6 + 3 * 3) {
                return false;
            }
            t->h = d[1] << 8 | d[2];
            t->w = d[3] << 8 | d[4];
            t->ncomp = 3;
            for (c = 0; c < t->ncomp; c++) {
                t->hs[c] = d[7 + c * 3] >> 4;
                t->vs[c] = d[7 + c * 3] & 15;
                t->tq[c] = d[8 + c * 3] & 3;
                if (t->hs[c] < 1 || t->hs[c] > 4 ||
                    t->vs[c] < 1 || t->vs[c] > 4) {
                    return false;
                }
            }
            if (t->w > DIM_MAX || t->h > DIM_MAX) {
                return false;
            }
        } else if (m == 0xC4) {         /* DHT */
            size_t o = 0;

            while (o + 17 <= dl) {
                int tc = d[o] >> 4, th = d[o] & 15;
                size_t used;

                if (tc > 1 || th > 3) {     /* baseline: DC/AC, 0-3 */
                    return false;
                }
                used = sstar_jpeg_huff_build(t, tc * 4 + th, d + o + 1,
                                             dl - o - 1);
                if (!used) {
                    return false;
                }
                o += 1 + used;
            }
        } else if (m == 0xDA) {         /* SOS: the header ends here */
            if (dl < 1 || d[0] != 3 || dl < 1 + 3 * 2) {
                return false;
            }
            for (c = 0; c < 3; c++) {
                t->td[c] = d[2 + c * 2] >> 4;
                t->ta[c] = d[2 + c * 2] & 15;
                if (t->td[c] > 3 || t->ta[c] > 3) {
                    return false;
                }
            }
            *hdr = i + 2 + l;
            return t->w > 0 && t->h > 0 && t->ncomp == 3;
        }
        i += 2 + l;
    }
    return false;
}

/* The sample of component c at (x, y), the test picture's without a source. */
static uint8_t jpe_pixel(const JpeSource *src, int c, int x, int y, int w,
                         int h, uint32_t frame)
{
    uint8_t yuv[3];

    if (src->y && src->packed) {
        const uint8_t *p = src->y + (size_t)y * src->stride + (x & ~1) * 2;

        return c ? p[1 + 2 * ((c == 2) ^ src->cr_first)] : p[(x & 1) * 2];
    }
    if (src->y) {
        return c ? src->uv[(size_t)(y / 2) * src->stride + (x & ~1) +
                           ((c == 2) ^ src->cr_first)]
                 : src->y[(size_t)y * src->stride + x];
    }

    sstar_pattern_pixel(frame, w, h, x, y, yuv);
    return yuv[c];
}

static size_t jpe_encode(const JpeTables *t, const JpeSource *src,
                         int restart, uint32_t frame, uint8_t *buf, size_t cap)
{
    JpeBits o = { .buf = buf, .cap = cap };
    int hmax = 1, vmax = 1, c, mx, my, bx, by, i, j;
    int pred[3] = { 0 }, mcu = 0;
    uint8_t px[64];

    for (c = 0; c < 3; c++) {
        hmax = MAX(hmax, t->hs[c]);
        vmax = MAX(vmax, t->vs[c]);
    }
    for (my = 0; my < DIV_ROUND_UP(t->h, 8 * vmax) && !o.full; my++) {
        for (mx = 0; mx < DIV_ROUND_UP(t->w, 8 * hmax) && !o.full; mx++) {
            if (restart && mcu && mcu % restart == 0) {
                sstar_jpeg_flush(&o);
                if (o.len + 2 > cap) {
                    return 0;
                }
                buf[o.len++] = 0xFF;
                buf[o.len++] = 0xD0 + (mcu / restart - 1) % 8;
                memset(pred, 0, sizeof(pred));
            }
            mcu++;
            for (c = 0; c < 3; c++) {
                int sx = hmax / MAX(t->hs[c], 1), sy = vmax / MAX(t->vs[c], 1);

                for (by = 0; by < t->vs[c]; by++) {
                    for (bx = 0; bx < t->hs[c]; bx++) {
                        for (i = 0; i < 8; i++) {
                            for (j = 0; j < 8; j++) {
                                int x = ((mx * t->hs[c] + bx) * 8 + j) * sx;
                                int y = ((my * t->vs[c] + by) * 8 + i) * sy;

                                px[i * 8 + j] = jpe_pixel(src, c,
                                                          MIN(x, t->w - 1),
                                                          MIN(y, t->h - 1),
                                                          t->w, t->h, frame);
                            }
                        }
                        sstar_jpeg_block(&o, t, c, px, &pred[c]);
                    }
                }
            }
        }
    }
    sstar_jpeg_flush(&o);               /* pad with ones */
    if (o.len + 2 > cap) {
        return 0;
    }
    buf[o.len++] = 0xFF;
    buf[o.len++] = 0xD9;
    return o.full ? 0 : o.len;
}

static void sstar_jpe_update_irq(SstarJpeState *s)
{
    qemu_set_irq(s->irq, !!(s->regs[R_INT_STATUS] & ~s->regs[R_INT_MASK] &
                            INT_BITS));
    sstar_cmdq_set_bus(JPE_CMDQ_BUS, s->regs[R_CMDQ_STATUS] &
                                     ~s->regs[R_CMDQ_MASK] & INT_BITS);
}

/* memory as the engine sees it, through the MIU's MMU a page at a time */
static MemTxResult jpe_mem(uint32_t miu16, void *buf, size_t len,
                           bool write)
{
    return sstar_miu_rw_cpu((uint64_t)miu16 << 4, buf, len, write);
}

static void jpe_set32(SstarJpeState *s, int reg, uint32_t v)
{
    s->regs[reg] = v & 0xFFFF;
    s->regs[reg + 1] = v >> 16;
}

static uint32_t jpe_get32(SstarJpeState *s, int reg)
{
    return s->regs[reg] | (uint32_t)s->regs[reg + 1] << 16;
}

static bool jpe_load_source(SstarJpeState *s, JpeSource *src, int w, int h)
{
    uint32_t y = jpe_get32(s, R_SRC_Y), c = jpe_get32(s, R_SRC_C);
    int py = (s->regs[R_SRC_PITCH_Y] & 0xFFF) * 16;
    int pc = (s->regs[R_SRC_PITCH_C] & 0xFFF) * 16;
    const uint8_t *ry, *ruv;
    uint32_t rs;
    int row, bytes;

    if (s->ifado && (s->regs[R_SRC_MODE] & 3) == SRC_RING &&
        sstar_ifado_scl_ring((uint64_t)y << 4, w, h, &ry, &ruv, &rs)) {
        src->stride = rs;
        src->y = g_memdup2(ry, (size_t)rs * h);
        src->uv = g_malloc((size_t)rs * ((h + 1) / 2));
        for (row = 0; row < (h + 1) / 2; row++) {
            memcpy(src->uv + (size_t)row * rs,
                   ruv + (size_t)MIN(row, MAX(h / 2, 1) - 1) * rs, rs);
        }
        return true;
    }
    src->packed = s->regs[R_CTRL] & CTRL_YUYV;
    src->cr_first = s->regs[R_CTRL] & CTRL_CR_FIRST;
    bytes = src->packed ? ROUND_UP(w, 2) * 2 : ROUND_UP(w, 2);
    py <<= src->packed;
    if (!s->ifado || !y || py < bytes ||
        (!src->packed && (!c || pc < bytes))) {
        return false;
    }
    src->stride = bytes;
    src->y = g_malloc((size_t)bytes * h);
    for (row = 0; row < h; row++) {
        sstar_miu_rw_cpu(((uint64_t)y << 4) + (uint64_t)row * py,
                         src->y + (size_t)row * bytes, bytes, false);
    }
    if (!src->packed) {
        src->uv = g_malloc((size_t)bytes * ((h + 1) / 2));
        for (row = 0; row < (h + 1) / 2; row++) {
            sstar_miu_rw_cpu(((uint64_t)c << 4) + (uint64_t)row * pc,
                             src->uv + (size_t)row * bytes, bytes, false);
        }
    }
    return true;
}

/* The tables of a scan whose header the driver writes itself. */
static bool jpe_load(SstarJpeState *s, JpeSource *src, int w, int h)
{
    if (!jpe_load_source(s, src, w, h)) {
        return false;
    }
    if (!src->packed && !src->cr_first) {
        /* Ifliegen has a plane for overlays here */
        sstar_gop_jpe(&(SstarNv12) { src->y, src->uv, src->stride,
                                     src->stride, w, h });
    }
    return true;
}

static bool jpe_reg_tables(SstarJpeState *s, JpeTables *t)
{
    int c;

    memset(t, 0, sizeof(*t));
    t->w = s->regs[R_WIDTH] - (s->regs[R_PADDING] & 15);
    t->h = s->regs[R_HEIGHT] - (s->regs[R_PADDING] >> 4 & 15);
    if (!(s->regs[R_QTAB] & 1) || t->w <= 0 || t->h <= 0 ||
        t->w > DIM_MAX || t->h > DIM_MAX) {
        return false;
    }
    if (jpe_mem(jpe_get32(s, R_QTAB_ADDR), t->q, 3 * 64, false) !=
        MEMTX_OK) {
        return false;
    }
    t->ncomp = 3;
    for (c = 0; c < 3; c++) {
        t->hs[c] = c ? 1 : 2;
        t->vs[c] = 1;
        t->tq[c] = c;
        t->td[c] = t->ta[c] = !!c;
    }
    sstar_jpeg_annex_k(t);
    return true;
}

typedef struct JpeEsRing {
    uint32_t end, magic, rd, base, wr;
} JpeEsRing;

/*
 * Write a picture into the stream ring of the entry in DRAM, from its write
 * pointer; the units used, 0 when it does not fit before the read pointer.
 */
static uint32_t jpe_ring_write(JpeEsRing *r, const uint8_t *buf, size_t len)
{
    uint32_t units = r->end - r->base + 1, n = DIV_ROUND_UP(len, 16);
    uint32_t room = (r->rd + units - r->wr) % units;
    size_t first = MIN(len, (size_t)(r->end + 1 - r->wr) * 16);

    if (n > room) {
        return 0;
    }
    jpe_mem(r->wr, (void *)buf, first, true);
    if (first < len) {
        jpe_mem(r->base, (void *)(buf + first), len - first, true);
    }
    return n;
}

static void sstar_jpe_frame_done(void *opaque)
{
    SstarJpeState *s = opaque;
    uint32_t out = jpe_get32(s, R_WR_BASE_LO), lim = jpe_get32(s, R_WR_END_LO);
    uint32_t ha = jpe_get32(s, R_HDR_LO), entry = jpe_get32(s, R_ES_ENTRY);
    size_t hlen = (((s->regs[R_HDR_CTRL] >> 8) & 0x7F) + 1) * 16;
    size_t cap = lim >= out ? ((size_t)(lim - out) + 1) * 16 : 0;
    size_t len = 0, hdr = 0;
    uint32_t end, irq = INT_FRAME_DONE;
    bool copy = s->regs[R_HDR_CTRL] & 1;
    bool ring = s->ifado && (s->regs[R_ES_RING] & 1) && entry;
    g_autofree uint8_t *buf = NULL;
    g_autofree uint8_t *sy = NULL, *suv = NULL;
    JpeSource src = { 0 };
    JpeEsRing r = { 0 };
    JpeTables t;

    if (!sstar_ifado_scl_written(s->ticket)) {
        timer_mod(s->done, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                           JPE_MAX_WAIT_US * SCALE_US);
        return;
    }
    s->ticket = 0;
    /*
     * The driver's header (SOI .. SOS) is copied in front of the scan
     * (reg_header_copy_enable), or the scan is written alone; a frame that
     * cannot be coded (a header that is not 3-component baseline up to
     * 8192x8192), or does not fit the output buffer or OUT_MAX, is the
     * end-of-image marker alone.
     */
    cap = MIN(cap, OUT_MAX);
    if (out && cap > HDR_MAX && copy && ha && hlen <= HDR_MAX) {
        buf = g_malloc(cap);
        if (jpe_mem(ha, buf, hlen, false) == MEMTX_OK &&
            jpe_parse(buf, hlen, &t, &hdr) && hdr <= hlen) {
            size_t n;

            if (jpe_load(s, &src, t.w, t.h)) {
                sy = src.y;
                suv = src.uv;
            }
            n = jpe_encode(&t, &src, s->regs[R_RESTART], s->frames,
                           buf + hlen, cap - hlen);
            len = n ? hlen + n : 0;
        }
    } else if (s->ifado && out && cap && !copy && jpe_reg_tables(s, &t)) {
        buf = g_malloc(cap);
        if (jpe_load(s, &src, t.w, t.h)) {
            sy = src.y;
            suv = src.uv;
        }
        len = jpe_encode(&t, &src, s->regs[R_RESTART], s->frames, buf, cap);
    }
    if (!len) {
        static const uint8_t eoi[JPE_BYTES] = {
            [JPE_BYTES - 2] = 0xFF, [JPE_BYTES - 1] = 0xD9,
        };

        g_free(buf);
        buf = g_memdup2(eoi, sizeof(eoi));
        len = sizeof(eoi);
        copy = false;
    }
    end = out + DIV_ROUND_UP(len, 16);
    if (ring) {
        uint32_t w[5], n;

        jpe_mem(entry, w, sizeof(w), false);
        r.end = le32_to_cpu(w[0]);
        r.magic = le32_to_cpu(w[1]);
        r.rd = le32_to_cpu(w[2]);
        r.base = le32_to_cpu(w[3]);
        r.wr = le32_to_cpu(w[4]);
        if (r.magic != jpe_get32(s, R_ES_MAGIC) || r.end <= r.base ||
            r.wr < r.base || r.wr > r.end) {
            irq = INT_ENTRY_ERROR;
        } else {
            out = r.wr;
            n = jpe_ring_write(&r, buf, len);
            if (n) {
                end = r.base + (r.wr - r.base + n - 1) %
                               (r.end - r.base + 1);
                w[4] = cpu_to_le32(end == r.end ? r.base : end + 1);
                jpe_mem(entry + 1, &w[4], 4, true);
            } else {
                irq = INT_OBUF_FULL;
            }
        }
    } else if (out) {
        jpe_mem(out, buf, len, true);
    }
    s->frames++;
    jpe_set32(s, R_RO_OBUF_SADR, out);
    jpe_set32(s, R_RO_OBUF_EADR, end);
    jpe_set32(s, R_RO_OBUF_SIZE, len);
    jpe_set32(s, R_RO_W2MI_END, end);
    jpe_set32(s, R_RO_WBYTE_CNT, len);
    if (s->ifado && (s->regs[R_DUMP] & 1)) {
        uint32_t scan = copy ? len - hlen : len;
        uint32_t d[8] = {
            cpu_to_le32(irq | (s->regs[R_CTRL] >> 4 & 15) << 16 |
                        ((len - 1) & 15) << 24),
            cpu_to_le32(out), cpu_to_le32(end), cpu_to_le32(scan),
            cpu_to_le32(scan), cpu_to_le32(0),
            cpu_to_le32(jpe_get32(s, R_SRC_Y)),
            cpu_to_le32(s->regs[R_FRAME_NUM]),
        };

        jpe_mem(jpe_get32(s, R_DUMP_ADDR), d, sizeof(d), true);
    }
    s->regs[R_INT_STATUS] |= irq;
    s->regs[R_CMDQ_STATUS] |= irq;
    if (s->trace) {
        qemu_log("sstar-jpe: irq 0x%x, %zu bytes at MIU 0x%08" PRIx64
                 "%s\n", irq, len, (uint64_t)out << 4,
                 src.y ? "" : ", test pattern");
    }
    sstar_jpe_update_irq(s);
}

static uint64_t sstar_jpe_read(void *opaque, hwaddr off, unsigned size)
{
    SstarJpeState *s = opaque;
    uint16_t v;

    if ((off & 3) >= 2) {
        return 0;
    }
    v = s->regs[(off >> 2) & (JPE_REGS - 1)];
    if (off & 1) {
        return v >> 8;
    }
    return size == 1 ? (v & 0xFF) : v;
}

static void sstar_jpe_write(void *opaque, hwaddr off, uint64_t val,
                            unsigned size)
{
    SstarJpeState *s = opaque;
    int reg = (off >> 2) & (JPE_REGS - 1);
    uint16_t mask, v;

    if ((off & 3) >= 2) {
        return;
    }
    if (size == 1) {
        mask = off & 1 ? 0xFF00 : 0x00FF;
        v = off & 1 ? (val & 0xFF) << 8 : val & 0xFF;
    } else {
        mask = 0xFFFF;
        v = val;
    }
    if (s->trace) {
        qemu_log("sstar-jpe: W reg 0x%02x = 0x%04x/0x%04x\n", reg, v, mask);
    }
    if (reg == R_INT_STATUS || (s->ifado && reg == R_CMDQ_STATUS)) {
        return;
    }
    s->regs[reg] = (s->regs[reg] & ~mask) | (v & mask);
    switch (reg) {
    case R_CTRL:
        s->regs[reg] &= ~CTRL_FIRE;
        if (v & mask & CTRL_FIRE) {
            if (s->ifado && (!(s->regs[R_MODE] & MODE_NO_HANDSHAKE) ||
                             (s->regs[R_SRC_MODE] & 3) == SRC_RING)) {
                s->ticket = sstar_ifado_scl_ticket(
                    (uint64_t)jpe_get32(s, R_SRC_Y) << 4);
            }
            timer_mod(s->done, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      (int64_t)s->done_us * 1000);
        }
        break;
    case R_INT_CLEAR:
        s->regs[R_INT_STATUS] &= ~(v & mask & INT_BITS);
        sstar_jpe_update_irq(s);
        break;
    case R_CMDQ_CLEAR:
        s->regs[R_CMDQ_STATUS] &= ~(v & mask);
        sstar_jpe_update_irq(s);
        break;
    case R_INT_FORCE:
    case R_CMDQ_FORCE:
        if (s->ifado) {
            s->regs[reg - 1] |= v & mask & INT_BITS;
        }
        sstar_jpe_update_irq(s);
        break;
    case R_CMDQ_MASK:
    case R_INT_MASK:
        sstar_jpe_update_irq(s);
        break;
    }
}

static const MemoryRegionOps sstar_jpe_ops = {
    .read = sstar_jpe_read,
    .write = sstar_jpe_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 1,
    .impl.max_access_size = 2,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static void sstar_jpe_reset(DeviceState *dev)
{
    SstarJpeState *s = SSTAR_JPE(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->regs[R_INT_MASK] = INT_BITS;
    s->regs[R_CMDQ_MASK] = INT_BITS;
    s->ticket = 0;
    timer_del(s->done);
    sstar_jpe_update_irq(s);
}

static void sstar_jpe_realize(DeviceState *dev, Error **errp)
{
    SstarJpeState *s = SSTAR_JPE(dev);

    s->done = timer_new_ns(QEMU_CLOCK_VIRTUAL, sstar_jpe_frame_done, s);
}

static void sstar_jpe_init(Object *obj)
{
    SstarJpeState *s = SSTAR_JPE(obj);

    memory_region_init_io(&s->iomem, obj, &sstar_jpe_ops, s,
                          TYPE_SSTAR_JPE, JPE_REGS * 4);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static const Property sstar_jpe_props[] = {
    DEFINE_PROP_UINT32("done-us", SstarJpeState, done_us, 2000),
    DEFINE_PROP_BOOL("ifado", SstarJpeState, ifado, false),
    DEFINE_PROP_BOOL("trace", SstarJpeState, trace, false),
};

static const VMStateDescription vmstate_sstar_jpe = {
    .name = TYPE_SSTAR_JPE,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_ARRAY(regs, SstarJpeState, JPE_REGS),
        VMSTATE_TIMER_PTR(done, SstarJpeState),
        VMSTATE_END_OF_LIST()
    }
};

static void sstar_jpe_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = sstar_jpe_realize;
    device_class_set_legacy_reset(dc, sstar_jpe_reset);
    device_class_set_props(dc, sstar_jpe_props);
    dc->vmsd = &vmstate_sstar_jpe;
}

static const TypeInfo sstar_jpe_info = {
    .name           = TYPE_SSTAR_JPE,
    .parent         = TYPE_SYS_BUS_DEVICE,
    .instance_size  = sizeof(SstarJpeState),
    .instance_init  = sstar_jpe_init,
    .class_init     = sstar_jpe_class_init,
};

static void sstar_jpe_register_types(void)
{
    type_register_static(&sstar_jpe_info);
}

type_init(sstar_jpe_register_types)
