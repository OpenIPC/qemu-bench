/*
 * Fullhan FH885xV200 VPU (0xEC000000, IRQ 9): the scaler between the ISP
 * and the encoders, at the interface the vendor's vpu.ko programs.
 *
 * The CPU writes few registers itself: the mode (0x04), interrupt status
 * (0x08, write 1 to clear: bit 8 a frame started, bit 0 it is done) and
 * enable (0x0C), the next "package" (0xF0) and a soft reset (0x400, its
 * done bit 1 at 0x404).  Everything else -- sizes, crop and scale, output
 * addresses, strides and formats, the channel enables -- is a command list
 * in DDR the block fetches at the start of every frame: headers of {bit 31
 * more follow, bits 30:24 a word count, bits 15:0 a register index} each
 * followed by its words, the next header 8-byte aligned.  The package's
 * first command rewrites 0xF0, so the packages are a ring (one, pointing at
 * itself, for a picture up to 3072 wide).  The driver then reads them back
 * from the registers -- 0xEC must name the package that ran, the enables
 * and sizes must be what it configured -- and drops the frame otherwise.
 *
 * A frame starts when the ISP's back end does (hw/misc/fh-v200-isp.c, on
 * the "frame" line): the package is applied, bit 8 raised, and every
 * enabled channel painted from the scene (hw/misc/hisi-scene.c) the VI
 * window and the scale ask for, with the frame number as 16 squares along
 * the top; bit 0 follows once the driver has taken bit 8 (its done path
 * checks against what its start path read back).  The channels' formats:
 * NV12 (SCAN), and the tile modes majestic asks for, in the packing
 * hw/misc/fh-v200-tile.h shares with the VEU and JPEG models.  BLK, the
 * macroblock format (VO mode 0: FH865x's Longse application asks for it),
 * gives each line register the pitch of a row of macroblocks -- 16 luma
 * lines, 8 chroma -- and the VEU reads the buffer with F+0x1E8 the
 * macroblocks per row; the twin paints it as NV12 with those pitches over
 * 16 and 8, which is what its VEU and JPEG models read.  The loop
 * buffers to the VEU and JPEG (0xE7400000 / 0xE8700000, IRQ 15 / 22) take
 * a frame written into their window (fh_v200_vpu_loop_written(), from
 * FT-C203's ISP window, hw/misc/fh-v200-isp.c) as every row written; a
 * channel this VPU
 * is pointed at the loop window with (FH865x's "cirbuf_on" main stream) is
 * not painted.
 *
 * "busy" back to the ISP is up from a frame's trigger until the driver has
 * taken its done: vpu.ko's done path is what tells isp.ko the VPU is free
 * (isp_kick_off_by_vpu), and isp.ko resets the whole ISP ("Vpu Busy") when
 * it is about to hand the VPU the next frame and has not heard.  The SoC
 * finishes well inside a frame; painting here, with the guest's interrupt
 * latency, can take longer than one, so the ISP holds its next frame
 * until this line drops.
 *
 * "trace" prints every guest write to the VPU and both loop blocks to
 * stderr with the virtual time: FT-C203's isp.ko, which holds its VPU
 * driver, feeds it in a way not yet known (OpenIPC/qemu-bench#427).
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "hw/misc/hisi-scene.h"
#include "migration/vmstate.h"
#include "qapi/error.h"
#include "qom/object.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include "fh-v200-tile.h"
#include "fh-v200-pic.h"
#include "fh-v200-vpu.h"

OBJECT_DECLARE_SIMPLE_TYPE(FhV200VpuState, FH_V200_VPU)

#define VPU_SIZE        0x10000
#define LOOP_SIZE       0x100

#define R_MODE          0x004
#define R_STATUS        0x008
#define R_INTEN         0x00C
#define R_DMU0          0x014
#define R_DMU1          0x05C
#define R_EN            0x088
#define R_FMT           0x08C
#define R_VISIZE        0x094
#define R_MODE2         0x0E8
#define R_CUR           0x0EC
#define R_NEXT          0x0F0
#define R_IDLE          0x114
#define R_RESET         0x400
#define R_RESET_ST      0x404
#define R_CPY_ST        0xE600
#define R_BGM_DS        0xE020
#define R_BGM_ADDR      0xE024
#define R_BGM_STRIDE    0xE028

#define EN_BGM          (1u << 21)

#define ST_DONE         (1u << 0)
#define ST_START        (1u << 8)

#define START_NS        (50 * SCALE_US)
#define DONE_NS         (1 * SCALE_MS)

enum { IDLE, STARTED, DONE_DUE };

struct FhV200VpuState {
    SysBusDevice parent_obj;

    MemoryRegion iomem, loop_veu, loop_jpg;
    qemu_irq irq, busy, loop_irq[2];
    MemoryRegion *media_bus;    /* "media-bus": where the windows are */
    MemoryRegion win_ram[2], win_map[2];
    bool win_mapped[2], win_over[2];
    uint32_t win_base[2], win_size[2];
    uint64_t win_end[2];        /* as programmed, mapped or not */
    QEMUTimer start_timer, done_timer;
    uint32_t regs[VPU_SIZE / 4];
    uint32_t loop[2][LOOP_SIZE / 4];
    int phase;
    uint32_t frames;
    HisiSceneState *scene;
    FhV200Pic pic[4];           /* the channels', then BGM's */
    bool trace;
};

/* "trace": every guest write to stderr, with the virtual time */
static void vpu_trace(FhV200VpuState *s, const char *blk, hwaddr off,
                      uint64_t val)
{
    if (s->trace) {
        fprintf(stderr, "fh-v200-vpu %" PRId64 " us: W %s+0x%04x = 0x%08x\n",
                qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / SCALE_US, blk,
                (unsigned)off, (uint32_t)val);
    }
}

static void vpu_update(FhV200VpuState *s)
{
    qemu_set_irq(s->irq,
                 !!(s->regs[R_STATUS / 4] & s->regs[R_INTEN / 4] &
                    (ST_DONE | ST_START)));
    qemu_set_irq(s->busy, s->phase != IDLE ||
                 (s->regs[R_STATUS / 4] & ST_DONE));
}

/* Load the package at 0xF0 into the registers, as the block does. */
static void vpu_fetch(FhV200VpuState *s)
{
    hwaddr p = s->regs[R_NEXT / 4], end = p + 0x2000;
    int packets = 0;

    s->regs[R_CUR / 4] = p;
    while (p && p < end && packets++ < 256) {
        uint32_t hdr = address_space_ldl_le(&address_space_memory, p,
                                            MEMTXATTRS_UNSPECIFIED, NULL);
        uint32_t n = extract32(hdr, 24, 7), reg = extract32(hdr, 0, 16);
        uint32_t i;

        for (i = 0; i < n; i++) {
            uint32_t v = address_space_ldl_le(&address_space_memory,
                                              p + 4 + 4 * i,
                                              MEMTXATTRS_UNSPECIFIED, NULL);
            if (reg + i < VPU_SIZE / 4) {
                s->regs[reg + i] = v;
            }
        }
        if (!(hdr & (1u << 31))) {
            break;
        }
        p = ROUND_UP(p + 4 + 4 * n, 8);
    }
}

/* The VO mode of channel c, as vpu.ko's vpu_get_cur_vomode_usr() reads it */
static unsigned vpu_vomode(FhV200VpuState *s, int c)
{
    uint32_t fmt = s->regs[R_FMT / 4], m2 = s->regs[R_MODE2 / 4];

    switch (c) {
    case 0:
        if (fmt & 1) {
            return 2 + extract32(m2, 2, 2);
        }
        return (m2 & 1) ? 0 : (fmt & (1u << 19)) ? 6 : 1;
    case 1:
        if (fmt & (1u << 11)) {
            return 2 + extract32(m2, 7, 2);
        }
        return (m2 & (1u << 4)) ? 0 : 1;
    default:
        return (m2 & (1u << 5)) ? 0 : 1;
    }
}

static const int vpu_en_bit[3] = { 17, 18, 24 };
static const uint32_t vpu_out_base[3] = { 0xE034, 0xE100, 0xE300 };

/* channel c's picture for this frame (fh-v200-pic.h) */
static FhV200Pic *vpu_pic(FhV200VpuState *s, int c, int w, int h)
{
    const uint32_t *R = &s->regs[(0x1000 + 0x38 * c) / 4];
    uint32_t geom[FH_PIC_GEOM] = {
        [FH_PIC_VISIZE] = s->regs[R_VISIZE / 4],
        [FH_PIC_PHX] = R[0x14 / 4], [FH_PIC_PHY] = R[0x20 / 4],
        [FH_PIC_STX] = R[0x2C / 4], [FH_PIC_STY] = R[0x34 / 4],
    };

    return fh_v200_pic_update(&s->pic[c], s->scene, s->frames, geom, w, h);
}

static void vpu_write_tile(hwaddr ya, unsigned unit, int w, int h,
                           const uint8_t *y, const uint8_t *cb,
                           const uint8_t *cr)
{
    const int aw = ROUND_UP(w, 64), ah = ROUND_UP(h, 4);
    const unsigned stride = fh_tile_stride(unit, w);
    g_autofree uint8_t *py = g_malloc0((size_t)aw * ah);
    g_autofree uint8_t *pb = g_malloc0((size_t)aw / 2 * ah / 2);
    g_autofree uint8_t *pr = g_malloc0((size_t)aw / 2 * ah / 2);
    g_autofree uint8_t *rowbuf = g_malloc(stride);
    int r, tx;

    /* padded to whole units, edges repeated */
    for (r = 0; r < ah; r++) {
        const uint8_t *src = y + (size_t)MIN(r, h - 1) * w;

        memcpy(py + (size_t)r * aw, src, w);
        memset(py + (size_t)r * aw + w, src[w - 1], aw - w);
    }
    for (r = 0; r < ah / 2; r++) {
        const int sr = MIN(r, h / 2 - 1), cw = w / 2;

        memcpy(pb + (size_t)r * aw / 2, cb + (size_t)sr * cw, cw);
        memset(pb + (size_t)r * aw / 2 + cw, cb[sr * cw + cw - 1], aw / 2 - cw);
        memcpy(pr + (size_t)r * aw / 2, cr + (size_t)sr * cw, cw);
        memset(pr + (size_t)r * aw / 2 + cw, cr[sr * cw + cw - 1], aw / 2 - cw);
    }
    for (r = 0; r < ah / 4; r++) {
        for (tx = 0; tx < aw / 64; tx++) {
            fh_tile_pack(rowbuf + tx * unit, unit,
                         py + (size_t)r * 4 * aw + tx * 64, aw,
                         pb + (size_t)r * 2 * (aw / 2) + tx * 32,
                         pr + (size_t)r * 2 * (aw / 2) + tx * 32, aw / 2);
        }
        dma_memory_write(&address_space_memory, ya + (hwaddr)r * stride,
                         rowbuf, stride, MEMTXATTRS_UNSPECIFIED);
    }
}

/*
 * Whether a channel's output is the loop buffer's window: vpu.ko's
 * vpu_loopbuf_init_cfg() points the channel at addresses from 0xA0000000
 * (loop +0x14 / +0x18) that the loop block maps onto a ring of macroblock
 * rows in DDR (+0x1C / +0x20, sizes at +0x24), enabled by +0x40 bit 0.
 */
static bool vpu_in_loop(FhV200VpuState *s, uint32_t ya)
{
    int i;

    for (i = 0; i < 2; i++) {
        if ((s->loop[i][0x40 / 4] & 1) && ya == s->loop[i][0x14 / 4]) {
            return true;
        }
    }
    return false;
}

static void vpu_paint(FhV200VpuState *s)
{
    int c;

    for (c = 0; c < 3; c++) {
        const uint32_t *R = &s->regs[(0x1000 + 0x38 * c) / 4];
        const uint32_t *O = &s->regs[vpu_out_base[c] / 4];
        int w = extract32(R[0x08 / 4], 0, 12) + 1;
        int h = extract32(R[0x10 / 4], 0, 12) + 1;
        unsigned mode;
        const uint8_t *y, *cb, *cr;
        FhV200Pic *p;

        if (!(s->regs[R_EN / 4] & (1u << vpu_en_bit[c])) || !O[0]) {
            continue;
        }
        if (vpu_in_loop(s, O[0])) {
            qemu_log_mask(LOG_UNIMP, "fh-v200-vpu: channel %d writes the "
                          "loop buffer, not painted\n", c);
            continue;
        }
        w &= ~1;
        h &= ~1;
        if (w < 2 || h < 2) {
            continue;
        }
        mode = vpu_vomode(s, c);
        p = vpu_pic(s, c, w, h);
        y = p->y;
        cb = p->cb;
        cr = p->cr;
        if (fh_tile_unit(mode)) {
            vpu_write_tile(O[0], fh_tile_unit(mode), w, h, y, cb, cr);
        } else if (mode == 1) {
            fh_v200_write_nv12(&address_space_memory, O[0],
                               extract32(O[1], 0, 17), O[2],
                               extract32(O[3], 0, 17), w, h, y, cb, cr);
        } else if (mode == 0) {
            /* BLK: the twin's raster stand-in, pitches per line */
            fh_v200_write_nv12(&address_space_memory, O[0],
                               extract32(O[1], 0, 17) / 16, O[2],
                               extract32(O[3], 0, 17) / 8, w, h, y, cb, cr);
        } else {
            qemu_log_mask(LOG_UNIMP, "fh-v200-vpu: channel %d VO mode %u\n",
                          c, mode);
        }
    }
}

/*
 * The background model's picture (vpu.ko's vpu_pkg_bgm_enable() and
 * vpu_set_bgm_output()): with 0x88 bit 21, the VI picture's luma alone,
 * a byte a pixel, scaled down by 4, 8 or 16 (0xE020 bits 2:1 = 0, 1, 2) to
 * 0xE024, lines 0xE028 apart.  bgm.ko takes it as it is, 320 x 180 from
 * 2560 x 1440 (hw/misc/fh-v200-bgm.c).  The scaler's filter is not known;
 * the twin samples, as its channels do.
 */
static void vpu_paint_bgm(FhV200VpuState *s)
{
    static const int div[4] = { 4, 8, 16, 0 };
    const uint32_t vis = s->regs[R_VISIZE / 4];
    const int f = div[extract32(s->regs[R_BGM_DS / 4], 1, 2)];
    const hwaddr a = s->regs[R_BGM_ADDR / 4];
    const uint32_t stride = extract32(s->regs[R_BGM_STRIDE / 4], 0, 15);
    int w, h, r;
    FhV200Pic *p;

    if (!f) {
        qemu_log_mask(LOG_UNIMP, "fh-v200-vpu: BGM scale code %u\n",
                      s->regs[R_BGM_DS / 4]);
        return;
    }
    /* even, as the channels' (the picture helper's chroma is w / 2 x h / 2) */
    w = ((extract32(vis, 0, 12) + 1) / f) & ~1;
    h = ((extract32(vis, 16, 12) + 1) / f) & ~1;
    if (w < 2 || h < 2 || stride < (uint32_t)w ||
        !fh_v200_is_ram(&address_space_memory, a,
                        (hwaddr)(h - 1) * stride + w)) {
        qemu_log_mask(LOG_GUEST_ERROR, "fh-v200-vpu: BGM %dx%d at 0x%"
                      HWADDR_PRIx " stride %u not written\n", w, h, a, stride);
        return;
    }
    {
        uint32_t geom[FH_PIC_GEOM] = {
            [FH_PIC_VISIZE] = vis,
            [FH_PIC_STX] = (uint32_t)f << 20, [FH_PIC_STY] = (uint32_t)f << 20,
        };

        p = fh_v200_pic_update(&s->pic[3], s->scene, s->frames, geom, w, h);
    }
    for (r = 0; r < h; r++) {
        dma_memory_write(&address_space_memory, a + (hwaddr)r * stride,
                         p->y + (size_t)r * w, w, MEMTXATTRS_UNSPECIFIED);
    }
}

static void vpu_start(void *opaque)
{
    FhV200VpuState *s = opaque;

    vpu_fetch(s);
    if (!(s->regs[R_EN / 4] & 1)) {
        s->phase = IDLE;
        vpu_update(s);
        return;
    }
    vpu_paint(s);
    if ((s->regs[R_EN / 4] & EN_BGM) && s->regs[R_BGM_ADDR / 4]) {
        vpu_paint_bgm(s);
    }
    s->frames++;
    s->phase = STARTED;
    s->regs[R_STATUS / 4] |= ST_START;
    vpu_update(s);
}

static void vpu_done(void *opaque)
{
    FhV200VpuState *s = opaque;

    s->phase = IDLE;
    s->regs[R_STATUS / 4] |= ST_DONE;
    vpu_update(s);
}

/* the ISP's back end started a frame */
static void vpu_frame(void *opaque, int n, int level)
{
    FhV200VpuState *s = opaque;

    if (level && s->phase == IDLE && !(s->regs[R_MODE / 4] & 3)) {
        timer_mod(&s->start_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + START_NS);
        s->phase = STARTED;     /* until the start runs: no second trigger */
        vpu_update(s);
    }
}

static void vpu_soft_reset(FhV200VpuState *s)
{
    timer_del(&s->start_timer);
    timer_del(&s->done_timer);
    s->phase = IDLE;
    s->regs[R_STATUS / 4] = 0;
    vpu_update(s);
}

static uint64_t vpu_read(void *opaque, hwaddr off, unsigned size)
{
    FhV200VpuState *s = opaque;

    switch (off) {
    case R_RESET_ST:
        return 2;
    case R_IDLE:
    case R_CPY_ST:
    case R_RESET:
        return 0;
    }
    return s->regs[off / 4];
}

static void vpu_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    FhV200VpuState *s = opaque;

    vpu_trace(s, "VPU", off, val);
    switch (off) {
    case R_STATUS:
        s->regs[R_STATUS / 4] &= ~val;
        if (s->phase == STARTED && !timer_pending(&s->start_timer) &&
            !(s->regs[R_STATUS / 4] & ST_START)) {
            s->phase = DONE_DUE;
            timer_mod(&s->done_timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + DONE_NS);
        }
        vpu_update(s);
        return;
    case R_DMU0:
    case R_DMU1:
        s->regs[off / 4] = 0;
        return;
    case R_INTEN:
        s->regs[off / 4] = val;
        vpu_update(s);
        return;
    case R_RESET:
        if (val & 2) {
            vpu_soft_reset(s);
        }
        return;
    case R_MODE:
        s->regs[off / 4] = val;
        if ((val & 3) == 1 && s->phase == IDLE) {
            /* one frame from memory: painted from the scene all the same */
            timer_mod(&s->start_timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + START_NS);
            s->phase = STARTED;
            vpu_update(s);
        }
        return;
    }
    s->regs[off / 4] = val;
}

static const MemoryRegionOps vpu_ops = {
    .read = vpu_read,
    .write = vpu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

/*
 * The loop blocks: [0] to the VEU (0xE7400000, IRQ 15), [1] to the JPEG
 * engine (0xE8700000, IRQ 22).  +0x04 is the window's luma size (h-1 in
 * 27:16), +0x18 bit 31 the block on, +0x28 the window's luma address,
 * +0x60 the rows (low half) at which it interrupts, +0x14 15:8 the causes
 * (write one to clear) and +0xC4 the rows written so far: FT-C203's isp.ko
 * (vpu_handle_loopbuf_irq) takes cause bit 0, "the rows asked for are
 * written", reads +0xC4 and hands the frame to the encoder.  The twin
 * writes a frame at once (fh_v200_vpu_loop_written()), its rows all
 * written; +0x60 is in rows in the mode FT-C203 uses, and in coarser units
 * (16 or 4 rows) in the others, never more than the rows.
 */
#define LOOP_CTRL       0x18
#define LOOP_WIN_Y      0x28
#define LOOP_WIN_C      0x2C
#define LOOP_Y_SIZE     0x38
#define LOOP_C_SIZE     0x3C
#define LOOP_WIN_MAX    0x800000    /* a 2592x1944 NV12 picture fits */
#define LOOP_THRESHOLD  0x60
#define LOOP_STATUS     0x14
#define LOOP_ROWS       0xC4
#define LOOP_ST_ROWS    (1u << 8)

static void loop_update(FhV200VpuState *s, int i)
{
    qemu_set_irq(s->loop_irq[i],
                 !!(s->loop[i][LOOP_STATUS / 4] & 0xFF00));
}

/*
 * A block that is on owns its window: the media masters (the ISP window
 * and the VEU, "media-bus") see it, from its Y address (+0x28) to the end
 * of its CbCr (+0x2C + +0x3C), as RAM of its own laid over the DDR,
 * which on the chip is the ring of rows the block maps it onto; the CPU
 * still sees the DDR (on FT-C203 and the Yoosee firmware, the kernel's).
 * The twin moves a whole picture at once, more than a ring holds, so the
 * window is a picture's worth of RAM.  A block that is off maps nothing,
 * so a firmware that never turns one on (FH8626V200's open driver) keeps
 * its buffers at those addresses.
 */
static void loop_map(FhV200VpuState *s, int i)
{
    const uint32_t *L = s->loop[i];
    const uint32_t y = L[LOOP_WIN_Y / 4];
    const uint64_t end = MAX((uint64_t)y + L[LOOP_Y_SIZE / 4],
                             (uint64_t)L[LOOP_WIN_C / 4] + L[LOOP_C_SIZE / 4]);
    bool on = s->media_bus && (L[LOOP_CTRL / 4] & (1u << 31)) && y &&
              L[LOOP_WIN_C / 4] >= y && end > y;
    uint32_t size;

    /*
     * A window larger than the RAM modelled is not mapped at all, and the
     * ISP paints nothing into it (fh_v200_vpu_loop_window() says so): a
     * plane past a clipped window would land in the CPU's DDR.
     */
    s->win_over[i] = on && end - y > LOOP_WIN_MAX;
    s->win_end[i] = on ? end : 0;
    if (s->win_over[i]) {
        qemu_log_mask(LOG_GUEST_ERROR, "fh-v200-vpu: loop window %d at "
                      "0x%08x is %" PRIu64 " bytes, more than modelled\n",
                      i, y, end - y);
        on = false;
    }
    size = on ? (uint32_t)(end - y) : 0;
    if (on == s->win_mapped[i] &&
        (!on || (s->win_base[i] == y && s->win_size[i] == size))) {
        return;
    }
    memory_region_transaction_begin();
    if (s->win_mapped[i]) {
        memory_region_del_subregion(s->media_bus, &s->win_map[i]);
        object_unparent(OBJECT(&s->win_map[i]));
    }
    s->win_mapped[i] = on;
    s->win_base[i] = on ? y : 0;
    s->win_size[i] = size;
    if (on) {
        memory_region_init_alias(&s->win_map[i], OBJECT(s),
                                 i ? "fh-v200-vpu.loop-window-jpg"
                                   : "fh-v200-vpu.loop-window-veu",
                                 &s->win_ram[i], 0, size);
        memory_region_add_subregion_overlap(s->media_bus, y, &s->win_map[i],
                                            1 + i);
    }
    memory_region_transaction_commit();
}

int fh_v200_vpu_loop_window(Object *vpu, uint32_t a)
{
    FhV200VpuState *s = FH_V200_VPU(vpu);
    const uint32_t *L;
    int i;

    for (i = 0; i < 2; i++) {
        L = s->loop[i];
        if (s->win_over[i] && a >= L[LOOP_WIN_Y / 4] && a < s->win_end[i]) {
            return -1;
        }
        if (s->win_mapped[i] && a >= s->win_base[i] &&
            a - s->win_base[i] < s->win_size[i]) {
            return 1;
        }
    }
    return 0;
}

void fh_v200_vpu_loop_written(Object *vpu, uint32_t ya, int rows)
{
    FhV200VpuState *s = FH_V200_VPU(vpu);
    int i;

    for (i = 0; i < 2; i++) {
        const uint32_t *L = s->loop[i];

        if (!s->win_mapped[i] || L[LOOP_WIN_Y / 4] != ya) {
            continue;
        }
        rows = MIN(rows, (int)extract32(L[0x04 / 4], 16, 12) + 1);
        s->loop[i][LOOP_ROWS / 4] = rows;
        if (extract32(L[LOOP_THRESHOLD / 4], 0, 16) <= rows) {
            s->loop[i][LOOP_STATUS / 4] |= LOOP_ST_ROWS;
            loop_update(s, i);
        }
    }
}

static uint64_t loop_read(FhV200VpuState *s, int i, hwaddr off)
{
    return s->loop[i][off / 4];
}

static void loop_write(FhV200VpuState *s, int i, hwaddr off, uint64_t val)
{
    vpu_trace(s, i ? "LOOPJPG" : "LOOPVEU", off, val);
    switch (off) {
    case 0x0C:
        s->loop[i][off / 4] = 0;
        break;
    case LOOP_STATUS:
        s->loop[i][off / 4] &= ~(val & 0xFF00);
        loop_update(s, i);
        break;
    case LOOP_ROWS:
        break;
    default:
        s->loop[i][off / 4] = val;
        if (off == LOOP_CTRL || off == LOOP_WIN_Y || off == LOOP_WIN_C ||
            off == LOOP_Y_SIZE || off == LOOP_C_SIZE) {
            loop_map(s, i);
        }
    }
}

static uint64_t loop_veu_read(void *opaque, hwaddr off, unsigned size)
{
    return loop_read(opaque, 0, off);
}

static void loop_veu_write(void *opaque, hwaddr off, uint64_t val,
                           unsigned size)
{
    loop_write(opaque, 0, off, val);
}

static uint64_t loop_jpg_read(void *opaque, hwaddr off, unsigned size)
{
    return loop_read(opaque, 1, off);
}

static void loop_jpg_write(void *opaque, hwaddr off, uint64_t val,
                           unsigned size)
{
    loop_write(opaque, 1, off, val);
}

static const MemoryRegionOps loop_veu_ops = {
    .read = loop_veu_read,
    .write = loop_veu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static const MemoryRegionOps loop_jpg_ops = {
    .read = loop_jpg_read,
    .write = loop_jpg_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void fh_v200_vpu_reset(DeviceState *dev)
{
    FhV200VpuState *s = FH_V200_VPU(dev);

    timer_del(&s->start_timer);
    timer_del(&s->done_timer);
    memset(s->regs, 0, sizeof(s->regs));
    memset(s->loop, 0, sizeof(s->loop));
    s->phase = IDLE;
    s->frames = 0;
    vpu_update(s);
    loop_update(s, 0);
    loop_update(s, 1);
    loop_map(s, 0);
    loop_map(s, 1);
}

static void fh_v200_vpu_init(Object *obj)
{
    FhV200VpuState *s = FH_V200_VPU(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &vpu_ops, s, TYPE_FH_V200_VPU,
                          VPU_SIZE);
    memory_region_init_io(&s->loop_veu, obj, &loop_veu_ops, s,
                          "fh-v200-vpu.loop-veu", LOOP_SIZE);
    memory_region_init_io(&s->loop_jpg, obj, &loop_jpg_ops, s,
                          "fh-v200-vpu.loop-jpeg", LOOP_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_mmio(sbd, &s->loop_veu);
    sysbus_init_mmio(sbd, &s->loop_jpg);
    sysbus_init_irq(sbd, &s->irq);
    qdev_init_gpio_in_named(DEVICE(obj), vpu_frame, "frame", 1);
    qdev_init_gpio_out_named(DEVICE(obj), &s->busy, "busy", 1);
    qdev_init_gpio_out_named(DEVICE(obj), s->loop_irq, "loop-irq", 2);
    object_property_add_link(obj, "scene", TYPE_HISI_SCENE,
                             (Object **)&s->scene,
                             qdev_prop_allow_set_link_before_realize,
                             OBJ_PROP_LINK_STRONG);
}

static void fh_v200_vpu_realize(DeviceState *dev, Error **errp)
{
    FhV200VpuState *s = FH_V200_VPU(dev);

    timer_init_ns(&s->start_timer, QEMU_CLOCK_VIRTUAL, vpu_start, s);
    timer_init_ns(&s->done_timer, QEMU_CLOCK_VIRTUAL, vpu_done, s);
    if (s->media_bus &&
        (!memory_region_init_ram(&s->win_ram[0], OBJECT(dev),
                                 "fh-v200-vpu.loop-ram-veu", LOOP_WIN_MAX,
                                 errp) ||
         !memory_region_init_ram(&s->win_ram[1], OBJECT(dev),
                                 "fh-v200-vpu.loop-ram-jpg", LOOP_WIN_MAX,
                                 errp))) {
        return;
    }
}

static int fh_v200_vpu_post_load(void *opaque, int version_id)
{
    vpu_update(opaque);
    loop_update(opaque, 0);
    loop_update(opaque, 1);
    loop_map(opaque, 0);
    loop_map(opaque, 1);
    return 0;
}

static const VMStateDescription vmstate_fh_v200_vpu = {
    .name = TYPE_FH_V200_VPU,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = fh_v200_vpu_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, FhV200VpuState, VPU_SIZE / 4),
        VMSTATE_UINT32_2DARRAY(loop, FhV200VpuState, 2, LOOP_SIZE / 4),
        VMSTATE_INT32(phase, FhV200VpuState),
        VMSTATE_UINT32(frames, FhV200VpuState),
        VMSTATE_TIMER(start_timer, FhV200VpuState),
        VMSTATE_TIMER(done_timer, FhV200VpuState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property fh_v200_vpu_props[] = {
    /* every guest write to the VPU and its loop blocks, to stderr */
    DEFINE_PROP_BOOL("trace", FhV200VpuState, trace, false),
    /* the media masters' bus its loop windows are mapped on */
    DEFINE_PROP_LINK("media-bus", FhV200VpuState, media_bus,
                     TYPE_MEMORY_REGION, MemoryRegion *),
};

static void fh_v200_vpu_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = fh_v200_vpu_realize;
    dc->vmsd = &vmstate_fh_v200_vpu;
    device_class_set_legacy_reset(dc, fh_v200_vpu_reset);
    device_class_set_props(dc, fh_v200_vpu_props);
}

static const TypeInfo fh_v200_vpu_info = {
    .name           = TYPE_FH_V200_VPU,
    .parent         = TYPE_SYS_BUS_DEVICE,
    .instance_size  = sizeof(FhV200VpuState),
    .instance_init  = fh_v200_vpu_init,
    .class_init     = fh_v200_vpu_class_init,
};

static void fh_v200_vpu_register_types(void)
{
    type_register_static(&fh_v200_vpu_info);
}

type_init(fh_v200_vpu_register_types)
