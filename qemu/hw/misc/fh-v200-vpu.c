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
 * buffers to the VEU and JPEG (0xE7400000 / 0xE8700000, IRQ 15 / 22) are
 * plain registers here: a channel the driver points at the loop window
 * (FH865x's "cirbuf_on" main stream) is not painted.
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

#define TYPE_FH_V200_VPU "fh-v200-vpu"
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

#define ST_DONE         (1u << 0)
#define ST_START        (1u << 8)

#define START_NS        (50 * SCALE_US)
#define DONE_NS         (1 * SCALE_MS)
#define SCENE_MAX       2048

enum { IDLE, STARTED, DONE_DUE };

/* a channel's picture as last rendered, and what it was rendered from */
typedef struct {
    uint8_t *y, *cb, *cr;
    int w, h;
    uint32_t geom[5];           /* VI size, phase and step, x and y */
    uint32_t gen;
    double level, tint[3], wb[3];
} VpuPic;

struct FhV200VpuState {
    SysBusDevice parent_obj;

    MemoryRegion iomem, loop_veu, loop_jpg;
    qemu_irq irq, busy;
    QEMUTimer start_timer, done_timer;
    uint32_t regs[VPU_SIZE / 4];
    uint32_t loop[2][LOOP_SIZE / 4];
    int phase;
    uint32_t frames;
    HisiSceneState *scene;
    VpuPic pic[3];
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

/*
 * The picture channel c delivers, planar 4:2:0 at its output size: the
 * scene through the VI window and the scale, the frame number on top.
 */
static void vpu_render(FhV200VpuState *s, int c, int w, int h,
                       uint8_t *y, uint8_t *cb, uint8_t *cr, int rows)
{
    const uint32_t *R = &s->regs[(0x1000 + 0x38 * c) / 4];
    const int viw = extract32(s->regs[R_VISIZE / 4], 0, 12) + 1;
    const int vih = extract32(s->regs[R_VISIZE / 4], 16, 12) + 1;
    const int32_t phx = R[0x14 / 4], phy = R[0x20 / 4];
    const uint32_t stx = R[0x2C / 4], sty = R[0x34 / 4];
    const int gw = MIN(viw, SCENE_MAX), gh = MIN(vih, SCENE_MAX);
    const float *grid = s->scene && rows > h / 12 ?
                        hisi_scene_grid(s->scene, gw, gh) : NULL;
    const int sq = MAX(w / 16, 1);
    g_autofree float *row = g_new(float, (size_t)w * 3);
    g_autofree uint8_t *vu = g_malloc(w + 2);
    int ox, oy;

    for (oy = 0; oy < rows; oy++) {
        int64_t sy = ((int64_t)phy + (int64_t)oy * sty) >> 20;
        uint8_t *yl = y + (size_t)oy * w;

        sy = MIN(MAX(sy, 0), vih - 1);
        if (oy < h / 12) {
            for (ox = 0; ox < w; ox++) {
                yl[ox] = (s->frames >> (15 - MIN(ox / sq, 15))) & 1 ? 235 : 16;
            }
            memset(vu, 128, w);
        } else if (grid) {
            const float *g = grid + (size_t)(sy * gh / vih) * gw * 3;

            for (ox = 0; ox < w; ox++) {
                int64_t sx = ((int64_t)phx + (int64_t)ox * stx) >> 20;

                sx = MIN(MAX(sx, 0), viw - 1);
                memcpy(&row[ox * 3], &g[sx * gw / viw * 3], 3 * sizeof(float));
            }
            hisi_scene_display_row(s->scene, row, w, yl, vu);
        } else {
            memset(yl, 128, w);
            memset(vu, 128, w);
        }
        if (!(oy & 1)) {
            for (ox = 0; ox + 1 < w + 1 && ox / 2 < w / 2; ox += 2) {
                cr[(oy / 2) * (w / 2) + ox / 2] = vu[ox];
                cb[(oy / 2) * (w / 2) + ox / 2] = vu[ox + 1];
            }
        }
    }
}

/*
 * Channel c's picture for this frame.  Rendering the scene is most of what a
 * frame costs here (tens of ms at 2560x1440), and at the sensor's rate it
 * took QEMU's main loop from the guest and the other models; it is redone
 * only when the scene, the frame's look or the channel's geometry changes,
 * and otherwise only the frame number along the top is.
 */
static VpuPic *vpu_pic(FhV200VpuState *s, int c, int w, int h)
{
    const uint32_t *R = &s->regs[(0x1000 + 0x38 * c) / 4];
    VpuPic *p = &s->pic[c];
    uint32_t geom[5] = { s->regs[R_VISIZE / 4], R[0x14 / 4], R[0x20 / 4],
                         R[0x2C / 4], R[0x34 / 4] };
    double level = 0, tint[3] = { 0 }, wb[3] = { 0 };
    uint32_t gen = 0;
    bool fresh;

    if (s->scene) {
        level = hisi_scene_get_frame(s->scene, tint, wb);
        gen = hisi_scene_generation(s->scene);
    }
    if (!p->y || p->w != w || p->h != h) {
        g_free(p->y);
        g_free(p->cb);
        g_free(p->cr);
        p->y = g_malloc((size_t)w * h);
        p->cb = g_malloc((size_t)w * h / 4);
        p->cr = g_malloc((size_t)w * h / 4);
        p->w = w;
        p->h = h;
        fresh = true;
    } else {
        fresh = memcmp(p->geom, geom, sizeof(geom)) || p->gen != gen ||
                p->level != level || memcmp(p->tint, tint, sizeof(tint)) ||
                memcmp(p->wb, wb, sizeof(wb));
    }
    memcpy(p->geom, geom, sizeof(geom));
    p->gen = gen;
    p->level = level;
    memcpy(p->tint, tint, sizeof(tint));
    memcpy(p->wb, wb, sizeof(wb));
    vpu_render(s, c, w, h, p->y, p->cb, p->cr, fresh ? h : h / 12);
    return p;
}

static void vpu_write_nv12(hwaddr ya, uint32_t ys, hwaddr ca, uint32_t cs,
                           int w, int h, const uint8_t *y, const uint8_t *cb,
                           const uint8_t *cr)
{
    g_autofree uint8_t *line = g_malloc(w);
    int r, x;

    for (r = 0; r < h; r++) {
        dma_memory_write(&address_space_memory, ya + (hwaddr)r * ys,
                         y + (size_t)r * w, w, MEMTXATTRS_UNSPECIFIED);
    }
    for (r = 0; r < h / 2; r++) {
        for (x = 0; x < w / 2; x++) {
            line[2 * x] = cb[r * (w / 2) + x];
            line[2 * x + 1] = cr[r * (w / 2) + x];
        }
        dma_memory_write(&address_space_memory, ca + (hwaddr)r * cs, line,
                         w / 2 * 2, MEMTXATTRS_UNSPECIFIED);
    }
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
        VpuPic *p;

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
            vpu_write_nv12(O[0], extract32(O[1], 0, 17), O[2],
                           extract32(O[3], 0, 17), w, h, y, cb, cr);
        } else if (mode == 0) {
            /* BLK: the twin's raster stand-in, pitches per line */
            vpu_write_nv12(O[0], extract32(O[1], 0, 17) / 16, O[2],
                           extract32(O[3], 0, 17) / 8, w, h, y, cb, cr);
        } else {
            qemu_log_mask(LOG_UNIMP, "fh-v200-vpu: channel %d VO mode %u\n",
                          c, mode);
        }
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

/* the loop blocks: [0] to the VEU (0xE7400000), [1] to the JPEG engine */
static uint64_t loop_read(FhV200VpuState *s, int i, hwaddr off)
{
    return s->loop[i][off / 4];
}

static void loop_write(FhV200VpuState *s, int i, hwaddr off, uint64_t val)
{
    vpu_trace(s, i ? "LOOPJPG" : "LOOPVEU", off, val);
    s->loop[i][off / 4] = off == 0x0C ? 0 : val;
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
}

static int fh_v200_vpu_post_load(void *opaque, int version_id)
{
    vpu_update(opaque);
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
