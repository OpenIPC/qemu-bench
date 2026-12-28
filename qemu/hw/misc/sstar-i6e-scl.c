/*
 * SigmaStar infinity6e scaler output: the frames SCL writes to memory.
 *
 * mhal.ko programs the output's write DMA through the CMDQ
 * (HalSclHwSetDmaBufConfig), in the RIU's storage, so the registers are read
 * from there each frame.  Port 0, the one the encoder is bound to:
 *
 *   bank 0x1213 reg 0x08/0x09  the Y plane, four slots two registers apart
 *   bank 0x1213 reg 0x10/0x11  the C plane
 *   bank 0x1215 reg 0x54       the Y stride in bytes
 *
 * On infinity6e and infinity6b0 ("ports") ports 1 and 2 have their size in
 * registers too (scl_ports[], read off stock cameras whose mi_vpe drives them).
 * Bit 6 of a port's control register arms it for one frame.  mi_vpe queues
 * several frames' jobs at once in CMDQ engine 1; each arms its ports, waits
 * for event 0x0004, the frame's end, and disarms them, so a port is drawn
 * with the registers of its own job and never into a buffer given back.
 *
 * Addresses are MIU >> 3.  What is modelled is the frame reaching whoever
 * takes it, on the "frame" input (sstar-isp's clock): the ISP's picture
 * (sstar_iford_isp_picture()) as NV12 at the output's size by nearest
 * neighbour.  No crop, no filters.  The stride is the width, and the planes'
 * distance gives the height, to the buffer's alignment.
 *
 * Bank 0x1218 holds the interrupts (mhal.ko HalSclIrq*), a 48-bit group: mask
 * at regs 0x08-0x0A (1 masked), clear at 0x10-0x12, flags at 0x13-0x15.  Each
 * frame raises whatever is unmasked: the driver takes the frame's end from
 * these for a whole buffer (DrvSclIrqIsrHandler).  INT_IRQ_SC_TOP.
 *
 * Bound to the encoder the port is a hardware ring: slot 0's buffers hold a
 * few lines (the MIU MMU maps nothing past them, 138 lines of a 1280x720
 * port) that the scaler fills as the encoder drains them, so no frame is ever
 * in memory.  A ring therefore goes to the encoder directly
 * (sstar_i6e_scl_ring()) and memory is written only for a whole buffer.
 * infinity6b0 ("short-ring") maps nothing through an MMU, and its encoder is
 * bound to port 1: there the planes' distance tells, being less than the
 * port's height (a stock MC-J10 has 540 lines for a 1080-line frame).  The
 * port's job zeroes its registers behind it, so the ring's address is kept.
 * That goes for the JPEG channel too, which waybeam binds to the same port:
 * the JPE is given the ring's address and reads the same frame.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "hw/irq.h"
#include "hw/misc/sstar-gop.h"
#include "hw/misc/sstar-i6e-divp.h"
#include "hw/misc/sstar-i6e-scl.h"
#include "hw/misc/sstar-iford-isp.h"
#include "hw/misc/sstar-riu.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"

#define TYPE_SSTAR_I6E_SCL "sstar-i6e-scl"
OBJECT_DECLARE_SIMPLE_TYPE(SstarI6eSclState, SSTAR_I6E_SCL)

#define BANK_DMA            0x1213
#define BANK_STRIDE         0x1215
#define R_CTL               0x01
#define SCL_ARMED           0x0040
#define EV_FRAME_DONE       0x0004
#define R_Y_LO              0x08
#define R_C_LO              0x10
#define R_Y_STRIDE          0x54
#define SCL_PORTS           2       /* scl_ports[]: ports 1 and 2 */

#define IRQ_REGS            0x80
#define BANK_SC_TOP         0x1218
#define R_GOP_BIND          0x03
#define R_IRQ_MASK          0x08
#define R_IRQ_CLEAR         0x10
#define R_IRQ_FLAG          0x13
#define IRQ_WORDS           3

#define M6_BANK_WDMA        0x1220
#define M6_RT_PORTS         3
#define M6_BANK_HVSP1       0x121B
#define M6_R_DONE_RT        0x58
#define M6_R_ACT_RT         0x59
#define M6_WDMA_EN          0x8000
#define M6_WDMA_TRIG        0x0001
/*
 * A port's reg 3 (HalSclHwSetDmaConfig): 4 bytes a pixel instead of NV12, and
 * the byte that holds G, B and R.  0xA100 is ARGB8888, B first in memory.  The
 * stride is in pixels then, and the second address the first plus 16 bytes.
 */
#define M6_R_RGB            0x03
#define M6_RGB_ON           0x8000
#define M6_RGB_G(v)         ((v) >> 8 & 3)
#define M6_RGB_B(v)         ((v) >> 10 & 3)
#define M6_RGB_R(v)         ((v) >> 12 & 3)
#define M6_R_IRQ_MASK       0x40
#define M6_R_IRQ_FLAG       0x46
#define M6_R_IRQ_CLEAR      0x49
#define M6_IRQ_RT           0x0201
#define M6_R_EV_FORCE       0x21
#define M6_R_EV_FLAG        0x22
#define M6_R_EV_CLEAR       0x23
#define M6_EV_ISP_WDMA      0x0100
#define M6_CMDQ_WDMA0       0x0400      /* the CMDQ's WDMA_0_DONE */
/*
 * The flags are one set, cleared in one place; each interrupt has its own
 * masks, and reads the flags again, 0x10 registers on.  Group 2 is the device
 * fed from memory (sstar-m6-scl), as an MC-H12S unmasks them: 0xFDFF for the
 * realtime device in group 0, 0xF7FF in group 2.  The CMDQ's events are the
 * same, 4 registers apart, 0x0400 that device's.
 */
#define M6_IRQ_GROUPS       4
#define M6_IRQ_STEP         0x10
#define M6_IRQ_GROUP_DMA    2
#define M6_IRQ_DMA          0x0804
#define M6_EV_STEP          4
#define M6_EV_DMA           0x0400

#define SCL_MAX_DIM         4096
#define SCL_MMU_PAGE        (128 * KiB)
#define SCL_RING_PAGES      256

struct SstarI6eSclState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    qemu_irq irq_dma;           /* Mercury6: the memory-fed device's */
    uint16_t regs[IRQ_REGS];
    Object *isp;
    SstarRiuState *riu;
    uint32_t frames;
    bool ring;
    bool fresh;             /* the ISP's picture is this frame's */
    bool memory;            /* the last frame came from memory, not the ISP */
    bool trace;
    bool m6;
    bool ports;                 /* ports 1 and 2, armed by bit 6 */
    bool short_ring;            /* infinity6b0: a ring is a short buffer */
    uint64_t ring_ya[SCL_PORTS];    /* port 1's and 2's, 0 for none */
    int r_mask, r_flag, r_clear;
    int row_w, map_pw;
    uint8_t *row;
    uint16_t *map;          /* luma x to the picture's, then chroma's pairs */
};

static SstarI6eSclState *scl_state;

static void scl_put(uint64_t miu, const uint8_t *p, size_t len)
{
    sstar_miu_rw(miu, (void *)p, len, true);
}

static uint64_t scl_addr(SstarI6eSclState *s, int reg)
{
    return ((uint64_t)sstar_riu_get(s->riu, BANK_DMA, reg + 1) << 16 |
            sstar_riu_get(s->riu, BANK_DMA, reg)) << 3;
}

/* A 4K frame is 8 million of these divisions, so they are done once */
static void scl_map(SstarI6eSclState *s, int w, int pw)
{
    int x;

    if (s->row_w == w && s->map_pw == pw) {
        return;
    }
    g_free(s->row);
    g_free(s->map);
    s->row = g_malloc(w);
    s->map = g_new(uint16_t, 2 * w);
    s->row_w = w;
    s->map_pw = pw;
    for (x = 0; x < w; x++) {
        s->map[x] = (int64_t)x * pw / w;
        s->map[w + x] = MIN(s->map[x], pw - 2) & ~1;
    }
}

/* The ISP's picture scaled to @w x @h: into @dy and @duv, or to memory */
static void scl_draw(SstarI6eSclState *s, int w, int h, uint8_t *dy,
                     uint8_t *duv, uint64_t ya, uint64_t ca)
{
    const uint8_t *py, *puv;
    int pw, ph, x, y, sy, prev = -1;

    sstar_iford_isp_picture(s->isp, &py, &puv, &pw, &ph);
    scl_map(s, w, pw);
    for (y = 0; y < h; y++) {
        uint8_t *row = dy ? dy + (size_t)y * w : s->row;
        const uint8_t *in;

        sy = (int64_t)y * ph / h;
        in = py + (int64_t)sy * pw;
        if (sy == prev) {
            if (dy) {
                memcpy(row, row - w, w);
            }
        } else if (w == pw) {
            memcpy(row, in, w);
        } else {
            for (x = 0; x < w; x++) {
                row[x] = in[s->map[x]];
            }
        }
        prev = sy;
        if (!dy) {
            scl_put(ya + y * w, row, w);
        }
    }
    prev = -1;
    for (y = 0; y < h / 2; y++) {
        uint8_t *row = duv ? duv + (size_t)y * w : s->row;
        const uint8_t *in;

        sy = (int64_t)y * (ph / 2) / (h / 2);
        in = puv + (int64_t)sy * pw;
        if (sy == prev) {
            if (duv) {
                memcpy(row, row - w, w);
            }
        } else if (w == pw) {
            memcpy(row, in, w);
        } else {
            for (x = 0; x + 1 < w; x += 2) {
                row[x] = in[s->map[w + x]];
                row[x + 1] = in[s->map[w + x] + 1];
            }
        }
        prev = sy;
        if (!duv) {
            scl_put(ca + y * w, row, w);
        }
    }
}

/* What @port's reader gets without a buffer: the overlays are on it */
static void scl_draw_port(SstarI6eSclState *s, int port, int w, int h,
                          uint8_t *y, uint8_t *uv)
{
    scl_draw(s, w, h, y, uv, 0, 0);
    sstar_gop_port(port, &(SstarNv12) { y, uv, w, w, w & ~1, h & ~1 });
}

/*
 * The port whose ring is at @ya.  Port 1's and 2's addresses outlive their
 * jobs, so one of them can be where port 0 writes by now: it is port 0's then,
 * unless that port is off.
 */
static int scl_ring_port(SstarI6eSclState *s, uint64_t ya)
{
    int i;

    if (ya != scl_addr(s, R_Y_LO) ||
        !(sstar_riu_get(s->riu, BANK_DMA, R_CTL) & SCL_ARMED)) {
        for (i = 0; i < SCL_PORTS; i++) {
            if (ya == s->ring_ya[i]) {
                return SSTAR_GOP_PORT1 + i;
            }
        }
    }
    return SSTAR_GOP_PORT0;
}

bool sstar_i6e_scl_ring(uint64_t ya, int w, int h, uint8_t *y, uint8_t *uv)
{
    SstarI6eSclState *s = scl_state;

    /*
     * Not s->ring: the table can look whole between two frames with the
     * reader still on the ring, and for a real buffer this is the same frame.
     */
    /* 0 is no buffer, not a ring: a realtime reader's source is left at 0 */
    if (!s || !ya || (ya != scl_addr(s, R_Y_LO) && ya != s->ring_ya[0] &&
                      ya != s->ring_ya[1])) {
        return false;
    }
    /* fed from memory the buffer holds the frame, the ISP's picture is not it */
    if (s->memory) {
        return false;
    }
    scl_draw_port(s, scl_ring_port(s, ya), w, h, y, uv);
    return true;
}

bool sstar_i6e_scl_picture(int w, int h, uint8_t *y, uint8_t *uv)
{
    SstarI6eSclState *s = scl_state;

    if (!s || w < 2 || h < 2 || w > SCL_MAX_DIM || h > SCL_MAX_DIM) {
        return false;
    }
    /*
     * A frame with no buffer programmed did not advance the picture: the
     * reader the scaler feeds directly is what this frame is for.  Once a
     * frame, however many readers.
     */
    if (!s->fresh) {
        sstar_iford_isp_frame(s->isp);
        s->fresh = true;
    }
    scl_draw_port(s, SSTAR_GOP_PORT0, w, h, y, uv);
    return true;
}

static void scl_update_irq(SstarI6eSclState *s)
{
    bool level = false;
    int i;

    for (i = 0; i < IRQ_WORDS; i++) {
        level |= !!(s->regs[s->r_flag + i] & ~s->regs[s->r_mask + i]);
    }
    qemu_set_irq(s->irq, level);
    if (s->m6) {
        const uint16_t *mask = s->regs + s->r_mask +
                               M6_IRQ_GROUP_DMA * M6_IRQ_STEP;

        level = false;
        for (i = 0; i < IRQ_WORDS; i++) {
            level |= !!(s->regs[s->r_flag + i] & ~mask[i]);
        }
        qemu_set_irq(s->irq_dma, level);
    }
}

/* The scaler fed from memory (sstar-m6-media.c) wrote its frame */
static void scl_dma_done_in(void *opaque, int n, int level)
{
    SstarI6eSclState *s = opaque;
    int i;

    if (level && !s->m6) {
        s->memory = true;
        s->frames++;
        for (i = 0; i < IRQ_WORDS; i++) {
            s->regs[s->r_flag + i] |= ~s->regs[s->r_mask + i];
        }
        scl_update_irq(s);
    } else if (level) {
        s->regs[s->r_flag] |= M6_IRQ_DMA;
        s->regs[M6_R_EV_FLAG] |= M6_EV_DMA;
        scl_update_irq(s);
    }
}

/* The register that holds what @r shows: the flags have one place */
static int scl_m6_reg(SstarI6eSclState *s, int r)
{
    int g;

    for (g = 1; g < M6_IRQ_GROUPS; g++) {
        int i = r - g * M6_IRQ_STEP;

        if ((i >= s->r_flag && i < s->r_flag + IRQ_WORDS) ||
            (i >= s->r_clear && i < s->r_clear + IRQ_WORDS)) {
            return i;
        }
        i = r - g * M6_EV_STEP;
        if (i >= M6_R_EV_FORCE && i <= M6_R_EV_CLEAR) {
            return i;
        }
    }
    return r;
}

/*
 * A ring: part of the buffer has no page behind it, or wraps onto a page it
 * already used.  No register says so (0x1218 0x65 stays 3, its "off", and
 * bank 0x1215 0x53 stays 0 on this path): only the MIU MMU's table does.
 */
static bool scl_is_ring(uint64_t ya, uint64_t end)
{
    uint64_t seen[SCL_RING_PAGES];
    uint64_t a;
    int n = 0, i;

    for (a = ya & ~(SCL_MMU_PAGE - 1); a < end && n < SCL_RING_PAGES;
         a += SCL_MMU_PAGE) {
        uint64_t pa = sstar_miu_xlate(a);

        if (sstar_miu_missed(a)) {
            return true;
        }
        for (i = 0; i < n; i++) {
            if (seen[i] == pa) {
                return true;
            }
        }
        seen[n++] = pa;
    }
    return false;
}

static void scl_draw_stride(SstarI6eSclState *s, int w, int h, int stride,
                            uint64_t ya, uint64_t ca)
{
    const uint8_t *py, *puv;
    int pw, ph, x, y;

    sstar_iford_isp_picture(s->isp, &py, &puv, &pw, &ph);
    scl_map(s, w, pw);
    for (y = 0; y < h; y++) {
        const uint8_t *in = py + (int64_t)y * ph / h * pw;

        for (x = 0; x < w; x++) {
            s->row[x] = in[s->map[x]];
        }
        scl_put(ya + (uint64_t)y * stride, s->row, w);
    }
    for (y = 0; y < h / 2; y++) {
        const uint8_t *in = puv + (int64_t)y * (ph / 2) / (h / 2) * pw;

        for (x = 0; x + 1 < w; x += 2) {
            s->row[x] = in[s->map[w + x]];
            s->row[x + 1] = in[s->map[w + x] + 1];
        }
        scl_put(ca + (uint64_t)y * stride, s->row, w & ~1);
    }
}

/* The same as 4 bytes a pixel in @fmt's order, @stride in pixels */
static void scl_draw_rgb(SstarI6eSclState *s, int w, int h, int stride,
                         uint64_t to, uint16_t fmt)
{
    g_autofree uint8_t *row = g_malloc(w * 4);
    const uint8_t *py, *puv;
    int pw, ph, x, y;

    sstar_iford_isp_picture(s->isp, &py, &puv, &pw, &ph);
    scl_map(s, w, pw);
    for (y = 0; y < h; y++) {
        int sy = (int64_t)y * ph / h;
        const uint8_t *in = py + (int64_t)sy * pw;
        const uint8_t *c = puv + (int64_t)MIN(sy / 2, ph / 2 - 1) * pw;

        for (x = 0; x < w; x++) {
            uint8_t p[3] = { in[s->map[x]], c[s->map[w + x]],
                             c[s->map[w + x] + 1] };
            uint8_t *d = row + x * 4;

            sstar_yuv_to_rgb(p);
            memset(d, 0xFF, 4);                 /* alpha [assumed] */
            d[M6_RGB_R(fmt)] = p[0];
            d[M6_RGB_G(fmt)] = p[1];
            d[M6_RGB_B(fmt)] = p[2];
        }
        scl_put(to + (uint64_t)y * stride * 4, row, w * 4);
    }
}

static uint64_t m6_addr(SstarRiuState *riu, uint32_t bank, int reg)
{
    return ((uint64_t)sstar_riu_get(riu, bank, reg + 1) << 16 |
            sstar_riu_get(riu, bank, reg)) << 4;
}

static void scl_frame_m6(SstarI6eSclState *s)
{
    uint16_t done = 0, act = 0;
    int p;

    s->fresh = false;
    s->regs[M6_R_EV_FLAG] &= ~M6_EV_ISP_WDMA;
    for (p = 0; p < M6_RT_PORTS; p++) {
        uint32_t bank = M6_BANK_WDMA + p;
        uint16_t ctl = sstar_riu_get(s->riu, bank, 0x01);
        int w = sstar_riu_get(s->riu, bank, 0x04) & 0x1FFF;
        int h = sstar_riu_get(s->riu, bank, 0x05) & 0x1FFF;
        int stride = sstar_riu_get(s->riu, bank, 0x30);
        uint64_t ya = m6_addr(s->riu, bank, 0x08);
        uint64_t ca = m6_addr(s->riu, bank, 0x10);
        uint16_t rgb = sstar_riu_get(s->riu, bank, M6_R_RGB);

        if (!(ctl & M6_WDMA_EN)) {
            continue;
        }
        act |= 1 << p;
        if (!(ctl & M6_WDMA_TRIG) || w < 2 || h < 2 ||
            w > SCL_MAX_DIM || h > SCL_MAX_DIM || stride < w || !ya || !ca) {
            continue;
        }
        if (!s->fresh) {
            sstar_iford_isp_frame(s->isp);
            s->fresh = true;
        }
        if (rgb & M6_RGB_ON) {
            scl_draw_rgb(s, w, h, stride, ya, rgb);
        } else {
            scl_draw_stride(s, w, h, stride, ya, ca);
        }
        sstar_riu_set(s->riu, bank, 0x01, ctl & ~M6_WDMA_TRIG);
        done |= 1 << p;
        if (s->trace) {
            qemu_log("sstar-i6e-scl: m6 frame %u port %d %dx%d at 0x%" PRIx64
                     " 0x%" PRIx64 "\n", s->frames, p, w, h, ya, ca);
        }
    }
    sstar_riu_set(s->riu, M6_BANK_HVSP1, M6_R_DONE_RT, done);
    sstar_riu_set(s->riu, M6_BANK_HVSP1, M6_R_ACT_RT, act);
    s->frames++;
    if (done) {
        s->regs[s->r_flag] |= M6_IRQ_RT;
        s->regs[M6_R_EV_FLAG] |= M6_EV_ISP_WDMA;
        scl_update_irq(s);
        /*
         * Last: the queue goes on to the next job, which programs the next
         * buffers.  Several may be queued within one frame.
         */
        sstar_cmdq_release(M6_CMDQ_WDMA0);
    }
}

typedef struct SclPort {
    uint16_t bank;
    uint8_t ctl, y, c, w, h, stride;    /* the stride in BANK_STRIDE */
} SclPort;

static const SclPort scl_ports[SCL_PORTS] = {
    { 0x1213, 0x04, 0x50, 0x58, 0x62, 0x63, 0x58 },
    { 0x1214, 0x01, 0x08, 0x10, 0x1A, 0x1B, 0x71 },
};

static uint64_t scl_port_addr(SstarI6eSclState *s, const SclPort *p, int reg)
{
    return ((uint64_t)sstar_riu_get(s->riu, p->bank, reg + 1) << 16 |
            sstar_riu_get(s->riu, p->bank, reg)) << 3;
}

/* Port 1 or 2, if its job armed it */
static void scl_port_frame(SstarI6eSclState *s, const SclPort *p)
{
    uint64_t ya = scl_port_addr(s, p, p->y), ca = scl_port_addr(s, p, p->c);
    int w = sstar_riu_get(s->riu, p->bank, p->w) & 0x1FFF;
    int h = sstar_riu_get(s->riu, p->bank, p->h) & 0x1FFF;
    int stride = sstar_riu_get(s->riu, BANK_STRIDE, p->stride) & 0x1FFF;

    if (!(sstar_riu_get(s->riu, p->bank, p->ctl) & SCL_ARMED)) {
        return;
    }
    if (!ya || !ca || ca <= ya || w < 2 || h < 2 || w > SCL_MAX_DIM ||
        h > SCL_MAX_DIM || stride < w) {
        return;
    }
    if (!s->fresh) {
        sstar_iford_isp_frame(s->isp);
        s->fresh = true;
    }
    if (s->short_ring && ca - ya < (uint64_t)h * stride) {
        s->ring_ya[p - scl_ports] = ya;
    } else {
        /* the port has left its ring, wherever this buffer is */
        s->ring_ya[p - scl_ports] = 0;
        if (!scl_is_ring(ya, ca + (uint64_t)(h / 2) * stride)) {
            scl_draw_stride(s, w, h, stride, ya, ca);
            sstar_gop_port_mem(SSTAR_GOP_PORT1 + (p - scl_ports), ya, ca, w, h,
                               stride);
        }
    }
    if (s->trace) {
        qemu_log("sstar-i6e-scl: frame %u port %d %dx%d at 0x%" PRIx64 "\n",
                 s->frames, (int)(p - scl_ports) + 1, w, h, ya);
    }
}

static void scl_frame(SstarI6eSclState *s)
{
    uint64_t ya = scl_addr(s, R_Y_LO), ca = scl_addr(s, R_C_LO);
    int w = sstar_riu_get(s->riu, BANK_STRIDE, R_Y_STRIDE);
    uint16_t ctl = sstar_riu_get(s->riu, BANK_DMA, R_CTL);
    /* infinity6e and infinity6b0 are known to arm their ports */
    bool off = s->ports && ctl && !(ctl & SCL_ARMED);
    int h, i;

    if (s->m6) {
        scl_frame_m6(s);
        return;
    }
    s->fresh = false;
    s->memory = false;
    if (!ya || !ca || ca <= ya || !w || w > SCL_MAX_DIM || off) {
        s->ring = false;
    } else {
        h = MIN((ca - ya) / w, SCL_MAX_DIM);
        sstar_iford_isp_frame(s->isp);
        s->fresh = true;
        s->ring = scl_is_ring(ya, ca + (uint64_t)(h / 2) * w);
        if (!s->ring) {
            scl_draw(s, w, h, NULL, NULL, ya, ca);
            sstar_gop_port_mem(SSTAR_GOP_PORT0, ya, ca, w, h, w);
        }
        if (s->trace) {
            qemu_log("sstar-i6e-scl: frame %u %dx%d at 0x%" PRIx64 " 0x%" PRIx64
                     "%s\n", s->frames, w, h, ya, ca,
                     s->ring ? " ring" : "");
        }
    }
    if (s->ports) {
        for (i = 0; i < ARRAY_SIZE(scl_ports); i++) {
            scl_port_frame(s, &scl_ports[i]);
        }
        /* the job is done before the interrupt says so */
        sstar_cmdq_release(EV_FRAME_DONE);
    }
    /*
     * The scaler's interrupts follow its input, buffer or no buffer: infinity6
     * programs its first buffer only after one (mi_vpe's _MI_VPE_Isr is what
     * wakes every stage).
     */
    s->frames++;
    for (i = 0; i < IRQ_WORDS; i++) {
        s->regs[s->r_flag + i] |= ~s->regs[s->r_mask + i];
    }
    scl_update_irq(s);
}

static uint64_t scl_read(void *opaque, hwaddr off, unsigned size)
{
    SstarI6eSclState *s = opaque;
    uint16_t v;
    int r;

    if ((off & 3) >= 2) {
        return 0;
    }
    r = (off >> 2) & (IRQ_REGS - 1);
    v = s->regs[s->m6 ? scl_m6_reg(s, r) : r];
    if (off & 1) {
        return v >> 8;
    }
    return size == 1 ? (v & 0xFF) : v;
}

static void scl_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    SstarI6eSclState *s = opaque;
    int r = (off >> 2) & (IRQ_REGS - 1);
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
    if (s->m6) {
        r = scl_m6_reg(s, r);
    }
    s->regs[r] = (s->regs[r] & ~mask) | (v & mask);
    if (!s->m6 && r == R_GOP_BIND) {
        /* sstar-gop reads it from the RIU */
        sstar_riu_set(s->riu, BANK_SC_TOP, r, s->regs[r]);
    }
    if (s->m6 && r == M6_R_EV_CLEAR) {
        s->regs[M6_R_EV_FLAG] &= ~(v & mask);
        s->regs[r] = 0;
    } else if (s->m6 && r == M6_R_EV_FORCE) {
        s->regs[M6_R_EV_FLAG] |= v & mask;
        if (v & mask & M6_EV_ISP_WDMA) {
            sstar_cmdq_release(M6_CMDQ_WDMA0);
        }
    }
    if (r >= s->r_clear && r < s->r_clear + IRQ_WORDS) {
        s->regs[s->r_flag + r - s->r_clear] &= ~(v & mask);
        if (s->m6) {
            s->regs[r] = 0;
        }
    }
    scl_update_irq(s);
}

static const MemoryRegionOps scl_ops = {
    .read = scl_read,
    .write = scl_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 1,
    .impl.max_access_size = 2,
};

static void scl_frame_in(void *opaque, int n, int level)
{
    if (level) {
        scl_frame(opaque);
    }
}

static void scl_init(Object *obj)
{
    SstarI6eSclState *s = SSTAR_I6E_SCL(obj);

    qdev_init_gpio_in(DEVICE(obj), scl_frame_in, 1);
    qdev_init_gpio_in_named(DEVICE(obj), scl_dma_done_in, "dma-done", 1);
    memory_region_init_io(&s->iomem, obj, &scl_ops, s, TYPE_SSTAR_I6E_SCL,
                          IRQ_REGS * 4);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq_dma);
    scl_state = s;
}

static void scl_mask_all(SstarI6eSclState *s)
{
    int g;

    for (g = 0; g < (s->m6 ? M6_IRQ_GROUPS : 1); g++) {
        memset(s->regs + s->r_mask + g * M6_IRQ_STEP, 0xFF,
               IRQ_WORDS * sizeof(s->regs[0]));
    }
}

static void scl_realize(DeviceState *dev, Error **errp)
{
    SstarI6eSclState *s = SSTAR_I6E_SCL(dev);

    s->r_mask = s->m6 ? M6_R_IRQ_MASK : R_IRQ_MASK;
    s->r_flag = s->m6 ? M6_R_IRQ_FLAG : R_IRQ_FLAG;
    s->r_clear = s->m6 ? M6_R_IRQ_CLEAR : R_IRQ_CLEAR;
    scl_mask_all(s);
}

static const Property scl_props[] = {
    DEFINE_PROP_LINK("isp", SstarI6eSclState, isp, TYPE_OBJECT, Object *),
    DEFINE_PROP_LINK("riu", SstarI6eSclState, riu, TYPE_SSTAR_RIU,
                     SstarRiuState *),
    DEFINE_PROP_BOOL("trace", SstarI6eSclState, trace, false),
    DEFINE_PROP_BOOL("m6", SstarI6eSclState, m6, false),
    DEFINE_PROP_BOOL("ports", SstarI6eSclState, ports, false),
    DEFINE_PROP_BOOL("short-ring", SstarI6eSclState, short_ring, false),
};

static void scl_reset(DeviceState *dev)
{
    SstarI6eSclState *s = SSTAR_I6E_SCL(dev);

    memset(s->regs, 0, sizeof(s->regs));
    scl_mask_all(s);
    s->ring = false;
    memset(s->ring_ya, 0, sizeof(s->ring_ya));
    s->fresh = false;
    s->memory = false;
    s->frames = 0;
    qemu_set_irq(s->irq, 0);
    qemu_set_irq(s->irq_dma, 0);
}

static bool scl_ring_needed(void *opaque)
{
    SstarI6eSclState *s = opaque;

    return s->ring_ya[0] || s->ring_ya[1];
}

/* A ring outlives the registers of the job that named it */
static const VMStateDescription vmstate_scl_ring = {
    .name = TYPE_SSTAR_I6E_SCL "/short-ring",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = scl_ring_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT64_ARRAY(ring_ya, SstarI6eSclState, SCL_PORTS),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_scl = {
    .name = TYPE_SSTAR_I6E_SCL,
    .version_id = 2,
    .minimum_version_id = 2,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_ARRAY(regs, SstarI6eSclState, IRQ_REGS),
        VMSTATE_UINT32(frames, SstarI6eSclState),
        VMSTATE_BOOL(ring, SstarI6eSclState),
        VMSTATE_BOOL(memory, SstarI6eSclState),
        VMSTATE_END_OF_LIST()
    },
    .subsections = (const VMStateDescription * const []) {
        &vmstate_scl_ring,
        NULL
    }
};

static void scl_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    device_class_set_legacy_reset(dc, scl_reset);
    device_class_set_props(dc, scl_props);
    dc->realize = scl_realize;
    dc->vmsd = &vmstate_scl;
}

static const TypeInfo scl_info = {
    .name = TYPE_SSTAR_I6E_SCL,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SstarI6eSclState),
    .instance_init = scl_init,
    .class_init = scl_class_init,
};

static void scl_register(void)
{
    type_register_static(&scl_info);
}

type_init(scl_register)
