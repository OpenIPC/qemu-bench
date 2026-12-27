/*
 * Fullhan FH885xV200 background model, "BGM" (0xE8606000, IRQ 14): the
 * first engine of the encoder's smart mode, at the interface the vendor's
 * bgm.ko programs it (its v1 functions: media_process.ko's chip table gives
 * this die IP version 32, and the v3 engine is FH865x's).
 *
 * bgm.ko takes the VPU's picture of every frame -- the VI picture's luma
 * over 8, 320 x 180 for 2560 x 1440 (hw/misc/fh-v200-vpu.c) -- and runs
 * the block on it against the background it keeps, a picture of the same
 * size it refreshes itself (bgm_update_bg_frm(): a copy of the newest
 * picture, more often the more moves).  The CPU writes the enable (0x00),
 * the interrupt status (0x04, write back to clear; done is bit 7) and
 * enable (0x08), the address of a register image (0x38) and the kick
 * (0x2C = 1).  The image is the tail of a 160-byte package: three command
 * headers, {0x81001802, the interrupt enable}, {0x8100180C, a flag} and
 * 0x2200180D with 34 words for 0x34..0xB8, and 0x38 points 24 bytes in.
 * In it:
 *   0x40      size: (w - 1) in 8:0, (h - 1) in 24:16
 *   0x50      thresholds, the frame difference's in 7:0 (15)
 *   0x94      the previous picture, 0x98 this one, 0x9C the background
 *   0xA4      out: the "disturb" plane, a bit a pixel
 *   0xA8      out: foreground, 2 bits a pixel from bit 0, (w + 3) / 4
 *             bytes a line (the pitch the vendor's confidence code reads
 *             it at): bit 0 "fgA", bit 1 "fgB"
 *   0xAC      out: the difference, 4 bits a pixel
 *   0xB0      out: a u32 a line, fgA's runs in its low half, fgB's in the
 *             high
 *   0xB4/0xB8 out: fgA's / fgB's runs, packed, {start, end} as u16s
 * and the block's own state (gaussians, a "static" plane), which nothing
 * else reads.  When it is done the counts are in 0xBC (foreground pixels),
 * 0xC0 (pixels off the background), 0xC4 (pixels off the previous
 * picture), 0xC8 / 0xCC (fgA's / fgB's run totals in the high halves),
 * before the interrupt: the handler reads them first.
 *
 * What the driver makes of it (bgm_data_analyze()): the share of the
 * picture that is foreground or changed picks the GOP from its "Gop-TH"
 * table and how soon the background is refreshed, and the planes go to the
 * ARC for the encoder's confidence map (hw/misc/fh-xbus.c,
 * fh-bgm-confid.h).  A kick that never finishes leaves the driver busy for
 * good and every encoded frame without a model ("Unreal Bgm" in
 * /proc/driver/enc, each costing it 100 ms).
 *
 * The vendor's engine is a set of gaussians per pixel; the twin's is a
 * threshold: fgA is a pixel more than the threshold off the background,
 * fgB fgA grown by a pixel.  That is what a still picture and a moving one
 * need to look like to the driver, not the engine's arithmetic.
 *
 * Molchip's FY01 (0x11806000, hw/misc/mc-vpu.c in front) has the block with
 * the package a word shorter -- {0x2100180E, 33 words for 0x38..0xB8} --
 * and 0x38 at its start, so the interrupt enable in it counts; and 0xB8's
 * buffer starts with the counts at 0xBC.., 0x50 bytes of them.  Which of the
 * two it is shows in the header 0x38 points at.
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
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include "system/address-spaces.h"
#include "system/dma.h"

#define TYPE_FH_V200_BGM "fh-v200-bgm"
OBJECT_DECLARE_SIMPLE_TYPE(FhV200BgmState, FH_V200_BGM)

#define BGM_SIZE        0x1000

#define R_EN            0x00
#define R_STATUS        0x04
#define R_INTEN         0x08
#define R_KICK          0x2C
#define R_IMAGE         0x38
#define R_SIZE          0x40
#define R_DIFF_TH       0x50
#define R_PREV          0x94
#define R_CUR           0x98
#define R_BKG           0x9C
#define R_DISTURB       0xA4
#define R_FG            0xA8
#define R_DIFF          0xAC
#define R_RUNCNT        0xB0
#define R_RUN0          0xB4
#define R_RUN1          0xB8
#define R_FG_NUM        0xBC
#define R_STA_DIFF      0xC0
#define R_FRM_DIFF      0xC4
#define R_RUN0_SUM      0xC8
#define R_RUN1_SUM      0xCC
#define R_STATS_END     0x104

#define ST_DONE         (1u << 7)
#define ST_ALL          0x1FFu

#define PKG_BACK        24
#define PKG_WORDS       40
#define PKG_H0          0x81001802u     /* -> 0x08 */
#define PKG_H1          0x8100180Cu     /* -> 0x30 */
#define PKG_H2          0x2200180Du     /* -> 0x34..0xB8 */

#define MC_PKG_WORDS    38
#define MC_PKG_H2       0x2100180Eu     /* -> 0x38..0xB8 */
#define MC_RUN1_HEAD    0x50

#define DONE_NS         (2 * SCALE_MS)

struct FhV200BgmState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer timer;
    uint32_t regs[BGM_SIZE / 4];
};

static void bgm_update(FhV200BgmState *s)
{
    qemu_set_irq(s->irq, !!(s->regs[R_STATUS / 4] &
                            s->regs[R_INTEN / 4] & ST_ALL));
}

static bool bgm_ram(hwaddr a, hwaddr len)
{
    MemoryRegion *mr;
    hwaddr xlat, l = len;

    if (!a) {
        return false;
    }
    RCU_READ_LOCK_GUARD();
    mr = address_space_translate(&address_space_memory, a, &xlat, &l, true,
                                 MEMTXATTRS_UNSPECIFIED);
    return memory_region_is_ram(mr) && l >= len;
}

/* Molchip's package, if that is what 0x38 points at */
static bool bgm_load_mc(FhV200BgmState *s)
{
    uint32_t w[MC_PKG_WORDS];
    int i;

    if (!bgm_ram(s->regs[R_IMAGE / 4], sizeof(w))) {
        return false;
    }
    dma_memory_read(&address_space_memory, s->regs[R_IMAGE / 4], w, sizeof(w),
                    MEMTXATTRS_UNSPECIFIED);
    for (i = 0; i < MC_PKG_WORDS; i++) {
        w[i] = le32_to_cpu(w[i]);
    }
    if (w[0] != PKG_H0 || w[2] != PKG_H1 || w[4] != MC_PKG_H2) {
        return false;
    }
    s->regs[R_INTEN / 4] = w[1];
    for (i = 6; i < MC_PKG_WORDS; i++) {
        s->regs[(R_IMAGE + 4 * (i - 5)) / 4] = w[i];
    }
    return true;
}

/* the package the image belongs to, its words where the headers say */
static bool bgm_load(FhV200BgmState *s)
{
    const hwaddr img = s->regs[R_IMAGE / 4];
    uint32_t w[PKG_WORDS];
    int i;

    if (img < PKG_BACK || !bgm_ram(img - PKG_BACK, sizeof(w))) {
        return false;
    }
    dma_memory_read(&address_space_memory, img - PKG_BACK, w, sizeof(w),
                    MEMTXATTRS_UNSPECIFIED);
    for (i = 0; i < PKG_WORDS; i++) {
        w[i] = le32_to_cpu(w[i]);
    }
    if (w[0] != PKG_H0 || w[2] != PKG_H1 || w[4] != PKG_H2) {
        return false;
    }
    /*
     * The engine starts at the image 0x38 points at: the headers before
     * it, and so their interrupt enable (0 from the v1 driver, which sets
     * 0x08 itself), are the package's, not the block's.  The image's own
     * first word is 0x38, the end of the chain.
     */
    for (i = PKG_BACK / 4 + 1; i < PKG_WORDS - 1; i++) {
        s->regs[(R_IMAGE + 4 * (i - PKG_BACK / 4)) / 4] = w[i];
    }
    return true;
}

/* one line's runs of the mask m, {start, end} as u16 pairs; their count */
static int bgm_runs(const uint8_t *m, int w, uint32_t *out)
{
    int x = 0, n = 0;

    while (x < w) {
        int x0;

        while (x < w && !m[x]) {
            x++;
        }
        if (x == w) {
            break;
        }
        x0 = x;
        while (x < w && m[x]) {
            x++;
        }
        out[n++] = cpu_to_le32(x0 | (uint32_t)(x - 1) << 16);
    }
    return n;
}

static void bgm_run(FhV200BgmState *s, hwaddr run1_head)
{
    const uint32_t *R = s->regs;
    const int w = extract32(R[R_SIZE / 4], 0, 9) + 1;
    const int h = extract32(R[R_SIZE / 4], 16, 9) + 1;
    const int th = extract32(R[R_DIFF_TH / 4], 0, 8);
    const size_t n = (size_t)w * h;
    /* packed lines: the vendor's confidence code reads the plane at w / 4 */
    const int fgp = (w + 3) / 4, dp = (w + 7) / 8;
    /* a line holds at most (w + 1) / 2 runs */
    const size_t runs = (size_t)h * ((w + 1) / 2);
    g_autofree uint8_t *cur = g_malloc(n), *prev = g_malloc(n);
    g_autofree uint8_t *bkg = g_malloc(n), *a = g_malloc0(n);
    g_autofree uint8_t *b = g_malloc0(n), *fg = g_malloc0((size_t)fgp * h);
    g_autofree uint8_t *diff = g_malloc0((n + 1) / 2);
    g_autofree uint32_t *cnt = g_new0(uint32_t, h);
    g_autofree uint32_t *r0 = g_new(uint32_t, runs);
    g_autofree uint32_t *r1 = g_new(uint32_t, runs);
    uint32_t na = 0, nd = 0, s0 = 0, s1 = 0;
    int x, y, k0 = 0, k1 = 0;

    if (!bgm_ram(R[R_CUR / 4], n) || !bgm_ram(R[R_PREV / 4], n) ||
        !bgm_ram(R[R_BKG / 4], n) || !bgm_ram(R[R_FG / 4], (hwaddr)fgp * h) ||
        !bgm_ram(R[R_RUNCNT / 4], 4 * h)) {
        qemu_log_mask(LOG_GUEST_ERROR, "fh-v200-bgm: %dx%d: a buffer is not "
                      "in RAM, nothing done\n", w, h);
        return;
    }
    dma_memory_read(&address_space_memory, R[R_CUR / 4], cur, n,
                    MEMTXATTRS_UNSPECIFIED);
    dma_memory_read(&address_space_memory, R[R_PREV / 4], prev, n,
                    MEMTXATTRS_UNSPECIFIED);
    dma_memory_read(&address_space_memory, R[R_BKG / 4], bkg, n,
                    MEMTXATTRS_UNSPECIFIED);

    for (y = 0; y < h; y++) {
        for (x = 0; x < w; x++) {
            const size_t i = (size_t)y * w + x;
            const int dp_ = abs(cur[i] - prev[i]);

            a[i] = abs(cur[i] - bkg[i]) > th;
            na += a[i];
            nd += dp_ > th;
            diff[i / 2] |= MIN(dp_ >> 4, 15) << (4 * (i & 1));
        }
    }
    for (y = 0; y < h; y++) {
        for (x = 0; x < w; x++) {
            int dy, dx;

            for (dy = -1; dy <= 1 && !b[y * w + x]; dy++) {
                for (dx = -1; dx <= 1; dx++) {
                    const int yy = y + dy, xx = x + dx;

                    if (yy >= 0 && yy < h && xx >= 0 && xx < w &&
                        a[yy * w + xx]) {
                        b[y * w + x] = 1;
                        break;
                    }
                }
            }
            fg[y * fgp + x / 4] |= (a[y * w + x] | b[y * w + x] << 1)
                                   << (2 * (x & 3));
        }
    }
    for (y = 0; y < h; y++) {
        const int c0 = bgm_runs(a + (size_t)y * w, w, r0 + k0);
        const int c1 = bgm_runs(b + (size_t)y * w, w, r1 + k1);

        cnt[y] = cpu_to_le32(c0 | (uint32_t)c1 << 16);
        k0 += c0;
        k1 += c1;
        s0 += c0;
        s1 += c1;
    }

    if (!bgm_ram(R[R_RUN0 / 4], 4 * (hwaddr)MAX(k0, 1)) ||
        !bgm_ram(R[R_RUN1 / 4], run1_head + 4 * (hwaddr)MAX(k1, 1))) {
        qemu_log_mask(LOG_GUEST_ERROR, "fh-v200-bgm: %d / %d runs do not fit "
                      "the run buffers, nothing done\n", k0, k1);
        return;
    }
    dma_memory_write(&address_space_memory, R[R_FG / 4], fg,
                     (size_t)fgp * h, MEMTXATTRS_UNSPECIFIED);
    dma_memory_write(&address_space_memory, R[R_RUNCNT / 4], cnt, 4 * h,
                     MEMTXATTRS_UNSPECIFIED);
    dma_memory_write(&address_space_memory, R[R_RUN0 / 4], r0, 4 * k0,
                     MEMTXATTRS_UNSPECIFIED);
    dma_memory_write(&address_space_memory, R[R_RUN1 / 4] + run1_head, r1,
                     4 * k1,
                     MEMTXATTRS_UNSPECIFIED);
    if (bgm_ram(R[R_DIFF / 4], (n + 1) / 2)) {
        dma_memory_write(&address_space_memory, R[R_DIFF / 4], diff,
                         (n + 1) / 2, MEMTXATTRS_UNSPECIFIED);
    }
    if (bgm_ram(R[R_DISTURB / 4], (hwaddr)dp * h)) {
        g_autofree uint8_t *z = g_malloc0((size_t)dp * h);

        dma_memory_write(&address_space_memory, R[R_DISTURB / 4], z,
                         (size_t)dp * h, MEMTXATTRS_UNSPECIFIED);
    }
    memset(&s->regs[R_FG_NUM / 4], 0, R_STATS_END - R_FG_NUM);
    s->regs[R_FG_NUM / 4] = na;
    s->regs[R_STA_DIFF / 4] = na;
    s->regs[R_FRM_DIFF / 4] = nd;
    s->regs[R_RUN0_SUM / 4] = MIN(s0, 0xFFFF) << 16;
    s->regs[R_RUN1_SUM / 4] = MIN(s1, 0xFFFF) << 16;
    if (run1_head) {
        /* all but the run totals, which come last */
        uint32_t head[MC_RUN1_HEAD / 4] = { 0 };

        head[0] = cpu_to_le32(na);
        head[1] = cpu_to_le32(na);
        head[2] = cpu_to_le32(nd);
        head[0x12] = cpu_to_le32(MIN(s0, 0xFFFF));
        head[0x13] = cpu_to_le32(MIN(s1, 0xFFFF));
        dma_memory_write(&address_space_memory, R[R_RUN1 / 4], head,
                         sizeof(head), MEMTXATTRS_UNSPECIFIED);
    }
}

static void bgm_done(void *opaque)
{
    FhV200BgmState *s = opaque;

    if (bgm_load_mc(s)) {
        bgm_run(s, MC_RUN1_HEAD);
    } else if (bgm_load(s)) {
        bgm_run(s, 0);
    } else {
        qemu_log_mask(LOG_GUEST_ERROR, "fh-v200-bgm: no package at 0x%x - %d,"
                      " done with nothing\n", s->regs[R_IMAGE / 4], PKG_BACK);
    }
    s->regs[R_STATUS / 4] |= ST_DONE;
    bgm_update(s);
}

static uint64_t bgm_read(void *opaque, hwaddr off, unsigned size)
{
    FhV200BgmState *s = opaque;

    return s->regs[off / 4];
}

static void bgm_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    FhV200BgmState *s = opaque;

    switch (off) {
    case R_STATUS:
        s->regs[R_STATUS / 4] &= ~val;
        bgm_update(s);
        return;
    case R_INTEN:
        s->regs[off / 4] = val;
        bgm_update(s);
        return;
    case R_KICK:
        if ((val & 1) && !timer_pending(&s->timer)) {
            timer_mod(&s->timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + DONE_NS);
        }
        return;
    }
    s->regs[off / 4] = val;
}

static const MemoryRegionOps bgm_ops = {
    .read = bgm_read,
    .write = bgm_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void fh_v200_bgm_reset(DeviceState *dev)
{
    FhV200BgmState *s = FH_V200_BGM(dev);

    timer_del(&s->timer);
    memset(s->regs, 0, sizeof(s->regs));
    bgm_update(s);
}

static void fh_v200_bgm_init(Object *obj)
{
    FhV200BgmState *s = FH_V200_BGM(obj);

    memory_region_init_io(&s->iomem, obj, &bgm_ops, s, TYPE_FH_V200_BGM,
                          BGM_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    timer_init_ns(&s->timer, QEMU_CLOCK_VIRTUAL, bgm_done, s);
}

static int fh_v200_bgm_post_load(void *opaque, int version_id)
{
    bgm_update(opaque);
    return 0;
}

static const VMStateDescription vmstate_fh_v200_bgm = {
    .name = TYPE_FH_V200_BGM,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = fh_v200_bgm_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, FhV200BgmState, BGM_SIZE / 4),
        VMSTATE_TIMER(timer, FhV200BgmState),
        VMSTATE_END_OF_LIST()
    }
};

static void fh_v200_bgm_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->vmsd = &vmstate_fh_v200_bgm;
    device_class_set_legacy_reset(dc, fh_v200_bgm_reset);
}

static const TypeInfo fh_v200_bgm_info = {
    .name           = TYPE_FH_V200_BGM,
    .parent         = TYPE_SYS_BUS_DEVICE,
    .instance_size  = sizeof(FhV200BgmState),
    .instance_init  = fh_v200_bgm_init,
    .class_init     = fh_v200_bgm_class_init,
};

static void fh_v200_bgm_register_types(void)
{
    type_register_static(&fh_v200_bgm_info);
}

type_init(fh_v200_bgm_register_types)
