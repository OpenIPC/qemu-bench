/*
 * Molchip FY10P background model, "BGM" version 3 (0x26200000), at the
 * interface bgm.ko programs it.  FY01 has version 1: fh-v200-bgm.c.
 *
 * 0x04 interrupt status (write back to clear, bit 8 done), 0x08 enable,
 * 0x78 = 7 starts the operators listed in 0x94 (3 bits each, 0x98 how many
 * less one).  Each takes a register list (mc-dmu.h) from 0x88, which names
 * the next operator's in turn.  The driver sets 0x7C bit 16 in the model's
 * and the motion list, whether or not another follows.
 *   0 model      0x90 size (w - 1, h - 1 << 16), 0x1108 threshold;
 *                0x1134 previous picture, 0x1138 this one, 0x113C the
 *                background; out: 0x112C disturb, 0x1130 foreground,
 *                0x1144 difference, 0x1220 / 0x1224 fgA's runs, 0x1004 /
 *                0x1228 fgB's
 *   1 filter     0x90 size, 0x2000 / 0x2004 a 3 x 3 kernel, 0x2008 in,
 *                0x200C out
 *   2 connect    0x3000 (max - 1) << 16 | (lines - 1) << 4, 0x3004 /
 *                0x3008 runs in, 0x300C out: the regions
 *   3 confidence 0x4004 19:16 the value inside a region, 23:20 on its
 *                foreground; 0x4018 foreground, 0x4020 regions, 0x402C out,
 *                a byte a pixel
 *   4 scaler     0x5000 widths, 0x5004 heights (in - 1, out - 1 << 16),
 *                0x5014 in, 0x5018 out
 *   5 motion     0x6000..: done with nothing
 *
 * Foreground is 2 bits a pixel, bit 0 "fgA", bit 1 "fgB", in lines of 8
 * bytes for every 32 pixels.  Run counts are a u16 a line, runs a {start,
 * end} pair of u16s.  fgB's counts follow 0x50 bytes of totals, which the
 * driver reads from there and not from the registers at 0x1110 and 0x1148.
 *
 * The chip's model is gaussians per pixel.  As in fh-v200-bgm.c this one is
 * a threshold against the background: fgA is a pixel off it, fgB fgA grown
 * by a pixel.  A region is four u16s here, x0 y0 x1 y1; only the
 * confidence operator reads them, and the chip's order is not known.  The
 * scaler averages and does not use the coefficients at 0x501C.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/irq.h"
#include "hw/misc/mc-dmu.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include "fh-bgm-confid.h"

#define TYPE_MC_BGM "mc-bgm"
OBJECT_DECLARE_SIMPLE_TYPE(McBgmState, MC_BGM)

#define BGM_SIZE            0x7000

#define R_STATUS            0x0004
#define R_INTEN             0x0008
#define R_KICK              0x0078
#define R_NEXT              0x0088
#define R_SIZE              0x0090
#define R_ORDER             0x0094
#define R_COUNT             0x0098
#define R_RUN1_NUM          0x1004
#define R_DIFF_TH           0x1108
#define R_FG_NUM            0x1110
#define R_DISTURB           0x112C
#define R_FG                0x1130
#define R_PREV              0x1134
#define R_CUR               0x1138
#define R_BKG               0x113C
#define R_DIFF              0x1144
#define R_STA_DIFF          0x1148
#define R_FRM_DIFF          0x114C
#define R_RUN0_SUM          0x1150
#define R_RUN1_SUM          0x1154
#define R_RUN0_NUM          0x1220
#define R_RUN0_POS          0x1224
#define R_RUN1_POS          0x1228
#define R_FLT_CFG           0x2000
#define R_FLT_IN            0x2008
#define R_FLT_OUT           0x200C
#define R_CON_CFG           0x3000
#define R_CON_NUM           0x3004
#define R_CON_POS           0x3008
#define R_CON_OUT           0x300C
#define R_CNF_CODE          0x4004
#define R_CNF_FG            0x4018
#define R_CNF_REGION        0x4020
#define R_CNF_OUT           0x402C
#define R_SCL_W             0x5000
#define R_SCL_H             0x5004
#define R_SCL_IN            0x5014
#define R_SCL_OUT           0x5018

#define ST_DONE             (1u << 8)
#define RUN1_HEAD           0x50
#define MAX_REGIONS         128
#define DONE_NS             (2 * SCALE_MS)

struct McBgmState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer timer;
    uint32_t regs[BGM_SIZE / 4];
};

#define REG(s, r)           ((s)->regs[(r) / 4])

static void mc_bgm_update(McBgmState *s)
{
    qemu_set_irq(s->irq, !!(REG(s, R_STATUS) & REG(s, R_INTEN)));
}

static uint8_t *mc_bgm_get(McBgmState *s, unsigned reg, size_t len)
{
    uint8_t *p = g_malloc0(MAX(len, 1));

    if (!REG(s, reg) ||
        dma_memory_read(&address_space_memory, REG(s, reg), p, len,
                        MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
        qemu_log_mask(LOG_GUEST_ERROR, "mc-bgm: +0x%04x = 0x%08x: not in "
                      "memory\n", reg, REG(s, reg));
        g_free(p);
        return NULL;
    }
    return p;
}

static void mc_bgm_put(McBgmState *s, unsigned reg, const void *p, size_t len)
{
    if (REG(s, reg)) {
        dma_memory_write(&address_space_memory, REG(s, reg), p, len,
                         MEMTXATTRS_UNSPECIFIED);
    }
}

static int mc_bgm_fg_pitch(int w)
{
    return DIV_ROUND_UP(w, 32) * 8;
}

/* Write the mask's runs; how many there are. */
static uint32_t mc_bgm_runs(McBgmState *s, const uint8_t *m, int w, int h,
                            uint16_t *num, unsigned pos_reg)
{
    g_autofree uint32_t *pos = g_new(uint32_t, (size_t)h * ((w + 1) / 2));
    uint32_t n = 0;

    for (int y = 0; y < h; y++, m += w) {
        uint32_t first = n;

        for (int x = 0; x < w; x++) {
            int x0 = x;

            while (x < w && m[x]) {
                x++;
            }
            if (x > x0) {
                pos[n++] = cpu_to_le32(x0 | (uint32_t)(x - 1) << 16);
            }
        }
        num[y] = cpu_to_le16(n - first);
    }
    mc_bgm_put(s, pos_reg, pos, 4 * (size_t)n);
    return n;
}

static void mc_bgm_model(McBgmState *s, int w, int h)
{
    const int th = extract32(REG(s, R_DIFF_TH), 0, 8);
    const size_t n = (size_t)w * h;
    const int fgp = mc_bgm_fg_pitch(w);
    g_autofree uint8_t *cur = mc_bgm_get(s, R_CUR, n);
    g_autofree uint8_t *prev = mc_bgm_get(s, R_PREV, n);
    g_autofree uint8_t *bkg = mc_bgm_get(s, R_BKG, n);
    g_autofree uint8_t *a = g_malloc0(n), *b = g_malloc0(n);
    g_autofree uint8_t *fg = g_malloc0((size_t)fgp * h);
    g_autofree uint8_t *diff = g_malloc0((n + 1) / 2);
    g_autofree uint8_t *run1 = g_malloc0(RUN1_HEAD + 2 * h);
    g_autofree uint16_t *run0 = g_new0(uint16_t, h);
    uint32_t na = 0, nd = 0, s0, s1;

    if (!cur || !prev || !bkg) {
        return;
    }
    for (size_t i = 0; i < n; i++) {
        int d = abs(cur[i] - prev[i]);

        a[i] = abs(cur[i] - bkg[i]) > th;
        na += a[i];
        nd += d > th;
        diff[i / 2] |= MIN(d >> 4, 15) << (4 * (i & 1));
    }
    for (int y = 0; y < h; y++) {
        for (int x = 0; x < w; x++) {
            for (int yy = MAX(y - 1, 0); yy <= MIN(y + 1, h - 1); yy++) {
                for (int xx = MAX(x - 1, 0); xx <= MIN(x + 1, w - 1); xx++) {
                    b[y * w + x] |= a[yy * w + xx];
                }
            }
            fg[y * fgp + x / 4] |= (a[y * w + x] | b[y * w + x] << 1)
                                   << (2 * (x & 3));
        }
    }
    s0 = mc_bgm_runs(s, a, w, h, run0, R_RUN0_POS);
    s1 = mc_bgm_runs(s, b, w, h, (uint16_t *)(run1 + RUN1_HEAD), R_RUN1_POS);
    stl_le_p(run1, na);
    stl_le_p(run1 + 4, na);
    stl_le_p(run1 + 8, nd);
    stl_le_p(run1 + 0x48, s0 & 0xFFFF);
    stl_le_p(run1 + 0x4C, s1 & 0xFFFF);
    mc_bgm_put(s, R_RUN0_NUM, run0, 2 * h);
    mc_bgm_put(s, R_RUN1_NUM, run1, RUN1_HEAD + 2 * h);
    mc_bgm_put(s, R_FG, fg, (size_t)fgp * h);
    mc_bgm_put(s, R_DIFF, diff, (n + 1) / 2);
    memset(fg, 0, (size_t)fgp * h);
    mc_bgm_put(s, R_DISTURB, fg, (size_t)fgp / 2 * h);
    REG(s, R_FG_NUM) = na;
    REG(s, R_STA_DIFF) = na;
    REG(s, R_FRM_DIFF) = nd;
    REG(s, R_RUN0_SUM) = s0 & 0xFFFF;
    REG(s, R_RUN1_SUM) = s1 & 0xFFFF;
}

static void mc_bgm_connect(McBgmState *s, int w)
{
    const int h = extract32(REG(s, R_CON_CFG), 4, 9) + 1;
    const int max = MIN(extract32(REG(s, R_CON_CFG), 16, 16) + 1, MAX_REGIONS);
    g_autofree uint16_t *num = (uint16_t *)mc_bgm_get(s, R_CON_NUM, 2 * h);
    g_autofree uint32_t *cnt = g_new(uint32_t, h), *pos = NULL;
    g_autofree FhBgmRect *r = NULL;
    uint16_t out[MAX_REGIONS][4];
    uint32_t total = 0;
    int n;

    if (!num) {
        return;
    }
    for (int y = 0; y < h; y++) {
        cnt[y] = le16_to_cpu(num[y]);
        total += cnt[y];
    }
    pos = (uint32_t *)mc_bgm_get(s, R_CON_POS, 4 * (size_t)total);
    if (!pos) {
        return;
    }
    for (uint32_t i = 0; i < total; i++) {
        pos[i] = le32_to_cpu(pos[i]);
    }
    n = fh_bgm_rects(cnt, pos, total, w, h, &r);
    memset(out, 0xFF, sizeof(out));
    for (int i = 0; i < MIN(n, max); i++) {
        out[i][0] = cpu_to_le16(r[i].x0);
        out[i][1] = cpu_to_le16(r[i].y0);
        out[i][2] = cpu_to_le16(r[i].x1);
        out[i][3] = cpu_to_le16(r[i].y1);
    }
    mc_bgm_put(s, R_CON_OUT, out, 8 * max);
}

static void mc_bgm_confid(McBgmState *s, int w, int h)
{
    const uint8_t in = extract32(REG(s, R_CNF_CODE), 16, 4);
    const uint8_t on = extract32(REG(s, R_CNF_CODE), 20, 4);
    const int fgp = mc_bgm_fg_pitch(w), pitch = ROUND_UP(w, 4);
    g_autofree uint8_t *fg = mc_bgm_get(s, R_CNF_FG, (size_t)fgp * h);
    g_autofree uint8_t *reg = mc_bgm_get(s, R_CNF_REGION, 8 * MAX_REGIONS);
    g_autofree uint8_t *out = g_malloc0((size_t)pitch * h);

    if (!fg || !reg) {
        return;
    }
    for (int i = 0; i < MAX_REGIONS; i++) {
        int x0 = lduw_le_p(reg + 8 * i), y0 = lduw_le_p(reg + 8 * i + 2);
        int x1 = MIN(lduw_le_p(reg + 8 * i + 4), w - 1);
        int y1 = MIN(lduw_le_p(reg + 8 * i + 6), h - 1);

        for (int y = y0; y <= y1; y++) {
            for (int x = x0; x <= x1; x++) {
                /* fgB, as the driver's own code takes for all but specks */
                bool f = fg[y * fgp + x / 4] >> (2 * (x & 3)) & 2;

                out[y * pitch + x] = f ? on : in;
            }
        }
    }
    mc_bgm_put(s, R_CNF_OUT, out, (size_t)pitch * h);
}

static void mc_bgm_scale(McBgmState *s)
{
    const int w = extract32(REG(s, R_SCL_W), 0, 11) + 1;
    const int ow = extract32(REG(s, R_SCL_W), 16, 11) + 1;
    const int h = extract32(REG(s, R_SCL_H), 0, 11) + 1;
    const int oh = extract32(REG(s, R_SCL_H), 16, 11) + 1;
    const int pitch = ROUND_UP(w, 4);
    g_autofree uint8_t *in = mc_bgm_get(s, R_SCL_IN, (size_t)pitch * h);
    g_autofree uint8_t *out = g_malloc((size_t)ow * oh);

    if (!in) {
        return;
    }
    for (int y = 0; y < oh; y++) {
        const int y0 = y * h / oh, y1 = MAX((y + 1) * h / oh, y0 + 1);

        for (int x = 0; x < ow; x++) {
            const int x0 = x * w / ow, x1 = MAX((x + 1) * w / ow, x0 + 1);
            const int n = (y1 - y0) * (x1 - x0);
            uint32_t sum = n / 2;

            for (int yy = y0; yy < y1; yy++) {
                for (int xx = x0; xx < x1; xx++) {
                    sum += in[yy * pitch + xx];
                }
            }
            out[y * ow + x] = sum / n;
        }
    }
    mc_bgm_put(s, R_SCL_OUT, out, (size_t)ow * oh);
}

static void mc_bgm_filter(McBgmState *s, int w, int h)
{
    const uint32_t cfg = REG(s, R_FLT_CFG);
    const int k[3] = {
        extract32(cfg, 2, 9), extract32(cfg, 12, 6), extract32(cfg, 20, 6)
    };
    g_autofree uint8_t *in = mc_bgm_get(s, R_FLT_IN, (size_t)w * h);
    g_autofree uint8_t *out = g_malloc((size_t)w * h);

    if (!in) {
        return;
    }
    for (int y = 0; y < h; y++) {
        for (int x = 0; x < w; x++) {
            int sum = 0;

            for (int dy = -1; dy <= 1; dy++) {
                for (int dx = -1; dx <= 1; dx++) {
                    const int yy = MIN(MAX(y + dy, 0), h - 1);
                    const int xx = MIN(MAX(x + dx, 0), w - 1);

                    sum += in[yy * w + xx] * k[abs(dy) + abs(dx)];
                }
            }
            out[y * w + x] = MIN(sum >> 8, 255);
        }
    }
    mc_bgm_put(s, R_FLT_OUT, out, (size_t)w * h);
}

static void mc_bgm_reg(void *opaque, hwaddr reg, uint32_t val)
{
    McBgmState *s = opaque;

    /* the engines' registers; not the status, enable or start */
    if (reg > R_KICK && reg < BGM_SIZE) {
        REG(s, reg) = val;
    }
}

static void mc_bgm_done(void *opaque)
{
    McBgmState *s = opaque;
    const int count = extract32(REG(s, R_COUNT), 0, 4) + 1;
    int model_w = 0;

    for (int i = 0; i < count; i++) {
        const int op = extract64(REG(s, R_ORDER), 3 * i, 3);
        int w, h;

        if (!mc_dmu_run(REG(s, R_NEXT), mc_bgm_reg, s)) {
            qemu_log_mask(LOG_GUEST_ERROR, "mc-bgm: a bad register list\n");
            break;
        }
        w = extract32(REG(s, R_SIZE), 0, 9) + 1;
        h = extract32(REG(s, R_SIZE), 16, 9) + 1;
        switch (op) {
        case 0:
            model_w = w;
            mc_bgm_model(s, w, h);
            break;
        case 1:
            mc_bgm_filter(s, w, h);
            break;
        case 2:
            mc_bgm_connect(s, model_w ? model_w : w);
            break;
        case 3:
            mc_bgm_confid(s, w, h);
            break;
        case 4:
            mc_bgm_scale(s);
            break;
        default:
            qemu_log_mask(LOG_UNIMP, "mc-bgm: operator %d\n", op);
            break;
        }
    }
    REG(s, R_STATUS) |= ST_DONE;
    mc_bgm_update(s);
}

static uint64_t mc_bgm_read(void *opaque, hwaddr off, unsigned size)
{
    return REG((McBgmState *)opaque, off);
}

static void mc_bgm_write(void *opaque, hwaddr off, uint64_t val,
                         unsigned size)
{
    McBgmState *s = opaque;

    switch (off) {
    case R_STATUS:
        REG(s, off) &= ~val;
        mc_bgm_update(s);
        return;
    case R_INTEN:
        REG(s, off) = val;
        mc_bgm_update(s);
        return;
    case R_KICK:
        if ((val & 1) && !timer_pending(&s->timer)) {
            timer_mod(&s->timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + DONE_NS);
        }
        return;
    }
    REG(s, off) = val;
}

static const MemoryRegionOps mc_bgm_ops = {
    .read = mc_bgm_read,
    .write = mc_bgm_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void mc_bgm_reset(DeviceState *dev)
{
    McBgmState *s = MC_BGM(dev);

    timer_del(&s->timer);
    memset(s->regs, 0, sizeof(s->regs));
    mc_bgm_update(s);
}

static void mc_bgm_init(Object *obj)
{
    McBgmState *s = MC_BGM(obj);

    memory_region_init_io(&s->iomem, obj, &mc_bgm_ops, s, TYPE_MC_BGM,
                          BGM_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    timer_init_ns(&s->timer, QEMU_CLOCK_VIRTUAL, mc_bgm_done, s);
}

static const VMStateDescription vmstate_mc_bgm = {
    .name = TYPE_MC_BGM,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, McBgmState, BGM_SIZE / 4),
        VMSTATE_TIMER(timer, McBgmState),
        VMSTATE_END_OF_LIST()
    }
};

static void mc_bgm_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->vmsd = &vmstate_mc_bgm;
    device_class_set_legacy_reset(dc, mc_bgm_reset);
}

static const TypeInfo mc_bgm_info = {
    .name           = TYPE_MC_BGM,
    .parent         = TYPE_SYS_BUS_DEVICE,
    .instance_size  = sizeof(McBgmState),
    .instance_init  = mc_bgm_init,
    .class_init     = mc_bgm_class_init,
};

static void mc_bgm_register_types(void)
{
    type_register_static(&mc_bgm_info);
}

type_init(mc_bgm_register_types)
