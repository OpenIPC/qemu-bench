/*
 * Grain Media GM8126 / GM8128 image signal processor (FTISP210).
 *
 * What the vendor fisp_common.ko (ISP v1.15, 2011) asks of it, read from
 * its hal_isp_* layer, which keeps its symbols:
 *
 *   0x000 function enable: bits ORed in and cleared one by one; bit 31
 *         starts the pipeline (dev_start), bit 1 is cleared with it
 *   0x008 reset: ((blocks & 0xF) << 24) | 0x10000000, then a fixed delay;
 *         nothing is polled
 *   0x200 bit 22 statistics in ping-pong buffers
 *   0x3E0 statistics ready: bit 27, bit 31; cleared by writing 0xF0000000
 *   0x3E8 interrupt status, cleared by writing back the bits handled
 *   0x3EC interrupt mask, 1 = masked; init masks 0xCFDF9111 and unmasks
 *         0x4FD81100, the statistics enables unmask bits 0, 4, 8, 12
 *   0x3F0 state machine, bits 29:24 (3 = "CU or CMI" still running)
 *
 * CMI, the command engine: three channels of register-write lists in DRAM
 * that the driver hands over instead of writing registers itself.
 *
 *   0x004 start: 0x1 / 0x10 channel 0, 0x100 / 0x1000 channel 1, 0x10000
 *         channel 2 (cmi_trigger: the first of each pair from most
 *         callers); bit 31 reads "CU not finished", bit 28 is kept
 *   0x280 / 0x288 / 0x284 channel 0 / 1 / 2 list address >> 2
 *   0x290..0x2AC statistics buffer addresses >> 2 (ids 10..17)
 *
 * An entry is two words: 0x000F0000 | register offset (bits 19:16 byte
 * enables), then the value; a word with bits 31:30 set ends the list.  A
 * list started with the first bit of its pair is applied in the vertical
 * blanking after the frame running, the other at once (or at once anyway
 * when no frame runs), and finishing raises bit 24 + channel.
 *
 * The status bits are shared by three interrupt lines:
 *
 *   misc 0x0FCF8000  bit 16 a frame (the driver's fps count), bit 17
 *                    frame start, bit 18 frame end; 22..27 errors and
 *                    events
 *   sta  0x00001111  bits 0, 4, 8 statistics ready (ping-pong), bit 12
 *                    reads 0x3E0
 *   fm   0xC0100000  bit 31 frame done, bit 30 "Frame fail", bit 20
 *                    "Up-stream DMA write overflow"
 *
 * The driver never unmasks bits 16, 17, 18 or 31, yet sleeps on 17 and 18
 * (isp_dev_wait_frame_start / _end, which every write to an AE or AWB
 * /proc file does).  Which line carries them each frame on the chip is
 * not known yet (ipctool#321 asks for the rates); here they latch and
 * raise their line whatever the mask says.  The other bits obey it.
 *
 * Frames run from the moment bit 31 of 0x000 is set, at `fps`: start at
 * the beginning of the period, end and done at 9/10 of it, with the
 * statistics that are unmasked.
 *
 * The statistics, as the vendor fisp_gm_ae.ko / fisp_gm_awb.ko read them
 * from the buffers (each a u32 sequence number, then one 12-byte record a
 * window, row by row):
 *
 *   AE   0x290 / 0x294, ping-pong from the first after a reset (0x008):
 *        the driver counts them from -1 at each interrupt; windows 0x110 start x | y << 16, 0x114
 *        size, 0x118 count; 0x100 bits 9:8 the mode, 13:10 "divide by the
 *        window's area".  Mode 1 (what ae_init asks for): the Y sum in
 *        bytes 0-2, the saturated pixels in 10-11; otherwise R, G and B
 *        sums in 0-2, 4-6, 8-10 and the pixel count in 7 | 11 << 8.
 *   AWB  0x298 / 0x29C, ping-pong likewise; windows 0x140 / 0x144 / 0x148; 0x100 bits 25:24
 *        the mode.  Mode 2 (awb_init's): 20-bit R, G and B sums over
 *        (width x height) / 2 samples in 0-2, 4-6, 8-10 (bits 19:16 in
 *        the low nibbles), the count in 10[7:4] | 11 << 4; mode 3: R/G and
 *        B/G in 1/256 at 0-1 and 2-3.
 *   hist 0x2AC, window 0x1F0 / 0x1F4: 64 bins of Y, pixel counts, from
 *        byte 4; ready is 0x3E0 bit 27 with status bit 12.
 *
 * They measure the scene in front of the camera (hisi-scene, the "scene"
 * link) through the exposure the sensor applied (the "sensor" link,
 * image_sensor_exposure(); written a frame earlier, as the OV9710 applies
 * writes at once) and the raw gains, before the colour gains: the AWB
 * divides the raw gains out and converges on colour gain x ratio = 1.
 * Raw gains 0x090 R | B << 16, 0x094 Gr | Gb << 16; colour gains 0x098
 * R | B << 16, 0x09C G; 1x = 1024 for both (the AWB's arithmetic and the
 * camera's isp_ov9710.cfg), and both read 1x from reset (assumed: the
 * driver never writes the raw ones, and the AWB divides by them).  The
 * frame's level and gains go to the scene, which capture paints.  With
 * no sensor the statistics describe a neutral grey of Y 70.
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
#include "migration/vmstate.h"
#include "qom/object.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include <math.h>
#include "hw/i2c/image-sensor.h"
#include "hw/misc/hisi-scene.h"

#define TYPE_GM_ISP210 "gm-isp210"
OBJECT_DECLARE_SIMPLE_TYPE(GmIsp210State, GM_ISP210)

#define ISP_SIZE    0x100000
#define ISP_REGS    0x10000
#define ISP_NREGS   (ISP_REGS / 4)

#define R_EN        0x000
#define R_CMI       0x004
#define R_RST       0x008
#define R_STA_RDY   0x3E0
#define R_INT       0x3E8
#define R_MASK      0x3EC
#define R_STATE     0x3F0
#define R_SENSOR_SZ 0x020
#define R_RAW_GAIN0 0x090
#define R_RAW_GAIN1 0x094
#define R_RGB_GAIN0 0x098
#define R_RGB_GAIN1 0x09C
#define R_STA_CFG   0x100
#define R_AE_WIN    0x110
#define R_AWB_WIN   0x140
#define R_HIST_WIN  0x1F0
#define R_BUF_AE    0x290
#define R_BUF_AWB   0x298
#define R_BUF_HIST  0x2AC

#define STA_AE      (1u << 0)
#define STA_AWB     (1u << 4)
#define STA_AF      (1u << 8)
#define STA_HIST    (1u << 12)
#define RDY_HIST    (1u << 27)

#define GAIN_ONE    1024.0
#define GRID_DIV    8
#define HIST_BINS   64

#define EN_RUN      (1u << 31)

#define INT_TICK    (1u << 16)
#define INT_START   (1u << 17)
#define INT_END     (1u << 18)
#define INT_DONE    (1u << 31)
#define INT_FRAME   (INT_TICK | INT_START | INT_END | INT_DONE)
#define INT_CMI(ch) (1u << (24 + (ch)))

#define CMI_NCH       3
#define CMI_MAX_CMDS  4096
#define CMI_END       0xC0000000u

static const uint32_t cmi_list_reg[CMI_NCH] = { 0x280, 0x288, 0x284 };
/* the start bits: [ch][0] in vertical blanking, [ch][1] at once */
static const uint32_t cmi_start[CMI_NCH][2] = {
    { 0x1, 0x10 }, { 0x100, 0x1000 }, { 0x10000, 0 },
};

static const uint32_t isp_line_bits[] = {
    0x0FCF8000u,    /* misc */
    0x00001111u,    /* sta */
    0xC0100000u,    /* fm */
};
#define ISP_NLINES ARRAY_SIZE(isp_line_bits)

struct GmIsp210State {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq[ISP_NLINES];
    QEMUTimer *start_timer;
    QEMUTimer *end_timer;
    uint32_t regs[ISP_NREGS];
    uint32_t fps;
    uint32_t cmi_pending;   /* channels waiting for vertical blanking */
    uint32_t pingpong;      /* bit 0 AE, bit 1 AWB: the buffer due next */
    uint64_t frames;

    Object *sensor;
    HisiSceneState *scene;
    ImageSensorExposure expo;   /* written, for the next frame */
    uint8_t *grid;              /* the frame's samples, 8-bit R G B */
    int gw, gh, fw, fh;
};

static void isp_update(GmIsp210State *s)
{
    uint32_t st = s->regs[R_INT / 4];
    uint32_t live = st & (~s->regs[R_MASK / 4] | INT_FRAME);

    for (int i = 0; i < ISP_NLINES; i++) {
        qemu_set_irq(s->irq[i], !!(live & isp_line_bits[i]));
    }
}

static int64_t isp_period_ns(GmIsp210State *s)
{
    return NANOSECONDS_PER_SECOND / (s->fps ? s->fps : 30);
}

static void isp_reg_write(GmIsp210State *s, hwaddr addr, uint32_t val);

static void isp_cmi_run(GmIsp210State *s, int ch)
{
    hwaddr a = (hwaddr)s->regs[cmi_list_reg[ch] / 4] << 2;
    int n;

    for (n = 0; n < CMI_MAX_CMDS; n++, a += 8) {
        uint32_t cmd[2];
        uint32_t off, be, old, mask = 0;

        if (dma_memory_read(&address_space_memory, a, cmd, sizeof(cmd),
                            MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
            qemu_log_mask(LOG_GUEST_ERROR, "gm-isp210: CMI%d list at 0x%"
                          HWADDR_PRIx " unreadable\n", ch, a);
            break;
        }
        cmd[0] = le32_to_cpu(cmd[0]);
        cmd[1] = le32_to_cpu(cmd[1]);
        if ((cmd[0] & CMI_END) == CMI_END) {
            break;
        }
        off = cmd[0] & 0xFFFC;
        be = (cmd[0] >> 16) & 0xF;
        if (cmd[0] & 0x3FF00003) {
            qemu_log_mask(LOG_UNIMP, "gm-isp210: CMI%d command 0x%08x\n",
                          ch, cmd[0]);
            continue;
        }
        for (int b = 0; b < 4; b++) {
            if (be & (1u << b)) {
                mask |= 0xFFu << (8 * b);
            }
        }
        if (off >= ISP_REGS || off == R_CMI || off == R_INT) {
            continue;
        }
        old = s->regs[off / 4];
        isp_reg_write(s, off, (old & ~mask) | (cmd[1] & mask));
    }
    if (n == CMI_MAX_CMDS) {
        qemu_log_mask(LOG_GUEST_ERROR, "gm-isp210: CMI%d list has no end\n",
                      ch);
    }
    s->regs[R_INT / 4] |= INT_CMI(ch);
}

static void isp_cmi_start(GmIsp210State *s, uint32_t val)
{
    bool running = s->regs[R_EN / 4] & EN_RUN;

    for (int ch = 0; ch < CMI_NCH; ch++) {
        if (cmi_start[ch][1] && (val & cmi_start[ch][1])) {
            isp_cmi_run(s, ch);
        } else if (val & cmi_start[ch][0]) {
            if (running) {
                s->cmi_pending |= 1u << ch;
            } else {
                isp_cmi_run(s, ch);
            }
        }
    }
}

static double isp_gain(uint32_t v)
{
    v &= 0xFFF;
    return v ? v / GAIN_ONE : 1.0;
}

/* The frame's samples: the scene through the exposure and the raw gains */
static void isp_sample(GmIsp210State *s)
{
    ImageSensorExposure now = { 0 }, frame;
    double tint[3] = { 0.55, 1.0, 0.7 }, light = 600, level, k[3], g[3];
    const float *refl = NULL;
    uint32_t sz = s->regs[R_SENSOR_SZ / 4];
    int i, c, n;

    s->fw = extract32(sz, 0, 12) ? extract32(sz, 0, 12) : 1280;
    s->fh = extract32(sz, 16, 12) ? extract32(sz, 16, 12) : 720;
    s->gw = DIV_ROUND_UP(s->fw, GRID_DIV);
    s->gh = DIV_ROUND_UP(s->fh, GRID_DIV);
    n = s->gw * s->gh;
    s->grid = g_renew(uint8_t, s->grid, (size_t)n * 3);

    g[0] = isp_gain(s->regs[R_RAW_GAIN0 / 4]);
    g[1] = (isp_gain(s->regs[R_RAW_GAIN1 / 4]) +
            isp_gain(s->regs[R_RAW_GAIN1 / 4] >> 16)) / 2;
    g[2] = isp_gain(s->regs[R_RAW_GAIN0 / 4] >> 16);
    if (!s->sensor) {
        memset(s->grid, 70, (size_t)n * 3);
        return;
    }
    if (s->scene) {
        hisi_scene_frame_begin(s->scene);
        light = hisi_scene_light(s->scene, tint);
        refl = hisi_scene_grid(s->scene, s->gw, s->gh);
    }
    image_sensor_exposure(s->sensor, &now);
    if (!s->expo.gain) {
        s->expo = now;  /* the first frame: what was in force before */
    }
    if (image_sensor_frame_start(s->sensor)) {
        frame = now;
    } else {
        frame = s->expo;
        s->expo = now;
    }
    level = (double)frame.lines * frame.gain / GAIN_ONE * light;
    for (c = 0; c < 3; c++) {
        k[c] = tint[c] * level / 65535.0;
    }
    if (s->scene) {
        double out[3];

        out[0] = g[0] * isp_gain(s->regs[R_RGB_GAIN0 / 4]);
        out[1] = g[1] * isp_gain(s->regs[R_RGB_GAIN1 / 4]);
        out[2] = g[2] * isp_gain(s->regs[R_RGB_GAIN0 / 4] >> 16);
        hisi_scene_set_frame_gains(s->scene, level, tint, out);
    }
    for (i = 0; i < n; i++) {
        for (c = 0; c < 3; c++) {
            double r = refl ? refl[i * 3 + c] : 0.5;
            double v = MIN(MIN(r * k[c], 1.0) * g[c], 1.0);

            s->grid[i * 3 + c] = lrint(v * 255);
        }
    }
}

/* Means of the samples inside a window; false for an empty one */
static bool isp_window(GmIsp210State *s, int x, int y, int w, int h,
                       double mean[3], double *sat)
{
    int gx0 = x / GRID_DIV, gy0 = y / GRID_DIV;
    int gx1 = DIV_ROUND_UP(x + w, GRID_DIV), gy1 = DIV_ROUND_UP(y + h, GRID_DIV);
    double sum[3] = { 0 }, nsat = 0;
    int n = 0;

    gx1 = MIN(MAX(gx1, gx0 + 1), s->gw);
    gy1 = MIN(MAX(gy1, gy0 + 1), s->gh);
    for (int gy = gy0; gy < gy1; gy++) {
        for (int gx = gx0; gx < gx1; gx++) {
            const uint8_t *p = &s->grid[(gy * s->gw + gx) * 3];

            for (int c = 0; c < 3; c++) {
                sum[c] += p[c];
            }
            nsat += (p[0] + 2 * p[1] + p[2]) / 4 >= 255;
            n++;
        }
    }
    if (!n) {
        return false;
    }
    for (int c = 0; c < 3; c++) {
        mean[c] = sum[c] / n;
    }
    *sat = nsat / n;
    return true;
}

static void isp_put24(uint8_t *p, uint32_t v)
{
    v = MIN(v, 0xFFFFFF);
    p[0] = v;
    p[1] = v >> 8;
    p[2] = v >> 16;
}

/* Write a statistics buffer: the sequence, then records [ny][nx] */
static void isp_put_buf(GmIsp210State *s, uint32_t reg, const uint8_t *rec,
                        size_t len)
{
    hwaddr a = (hwaddr)s->regs[reg / 4] << 2;
    uint32_t seq = cpu_to_le32((uint32_t)s->frames);

    if (!a) {
        return;
    }
    dma_memory_write(&address_space_memory, a + 4, rec, len,
                     MEMTXATTRS_UNSPECIFIED);
    dma_memory_write(&address_space_memory, a, &seq, 4,
                     MEMTXATTRS_UNSPECIFIED);
}

static void isp_stats_ae(GmIsp210State *s)
{
    uint32_t cfg = s->regs[R_STA_CFG / 4];
    uint32_t st = s->regs[R_AE_WIN / 4], sz = s->regs[R_AE_WIN / 4 + 1];
    uint32_t cnt = s->regs[R_AE_WIN / 4 + 2];
    int x0 = extract32(st, 0, 12), y0 = extract32(st, 16, 12);
    int w = extract32(sz, 0, 9), h = extract32(sz, 16, 9);
    int nx = extract32(cnt, 0, 6), ny = extract32(cnt, 16, 6);
    bool mode1 = extract32(cfg, 8, 2) == 1, by_area = extract32(cfg, 10, 4);
    uint32_t area = w * h;
    g_autofree uint8_t *rec = NULL;

    if (!nx || !ny || !w || !h) {
        return;
    }
    rec = g_malloc0((size_t)nx * ny * 12);
    for (int j = 0; j < ny; j++) {
        for (int i = 0; i < nx; i++) {
            uint8_t *r = &rec[(j * nx + i) * 12];
            double m[3], sat, y;

            if (!isp_window(s, x0 + i * w, y0 + j * h, w, h, m, &sat)) {
                continue;
            }
            y = (m[0] + 2 * m[1] + m[2]) / 4;
            if (mode1) {
                uint32_t nsat = by_area ? 0 : lrint(sat * area);

                isp_put24(r, lrint(by_area ? y * area
                                           : MIN(y, 254) * (area - nsat)));
                r[10] = nsat;
                r[11] = nsat >> 8;
            } else {
                for (int c = 0; c < 3; c++) {
                    isp_put24(r + 4 * c, lrint(m[c] * area));
                }
                r[7] = area;
                r[11] = area >> 8;
            }
        }
    }
    isp_put_buf(s, R_BUF_AE + 4 * (s->pingpong & 1), rec,
                (size_t)nx * ny * 12);
    s->pingpong ^= 1;
}

static void isp_stats_awb(GmIsp210State *s)
{
    uint32_t cfg = s->regs[R_STA_CFG / 4];
    uint32_t st = s->regs[R_AWB_WIN / 4], sz = s->regs[R_AWB_WIN / 4 + 1];
    uint32_t cnt = s->regs[R_AWB_WIN / 4 + 2];
    int x0 = extract32(st, 0, 12), y0 = extract32(st, 16, 12);
    int w = extract32(sz, 0, 9), h = extract32(sz, 16, 9);
    int nx = extract32(cnt, 0, 7), ny = extract32(cnt, 16, 8);
    int mode = extract32(cfg, 24, 2);
    uint32_t n = w * h / 2;
    g_autofree uint8_t *rec = NULL;

    if (!nx || !ny || !w || !h) {
        return;
    }
    rec = g_malloc0((size_t)nx * ny * 12);
    for (int j = 0; j < ny; j++) {
        for (int i = 0; i < nx; i++) {
            uint8_t *r = &rec[(j * nx + i) * 12];
            double m[3], sat;

            if (!isp_window(s, x0 + i * w, y0 + j * h, w, h, m, &sat)) {
                continue;
            }
            if (mode == 3) {
                uint32_t rg = m[1] ? lrint(m[0] * 256 / m[1]) : 0;
                uint32_t bg = m[1] ? lrint(m[2] * 256 / m[1]) : 0;

                rg = MIN(rg, 0xFFFF);
                bg = MIN(bg, 0xFFFF);
                r[0] = rg;
                r[1] = rg >> 8;
                r[2] = bg;
                r[3] = bg >> 8;
            } else {
                for (int c = 0; c < 3; c++) {
                    uint32_t v = MIN(lrint(m[c] * n), 0xFFFFF);

                    r[4 * c] = v;
                    r[4 * c + 1] = v >> 8;
                    r[4 * c + 2] = (v >> 16) & 0xF;
                }
            }
            r[10] |= (MIN(n, 0xFFF) & 0xF) << 4;
            r[11] = MIN(n, 0xFFF) >> 4;
        }
    }
    isp_put_buf(s, R_BUF_AWB + 4 * (s->pingpong >> 1 & 1), rec,
                (size_t)nx * ny * 12);
    s->pingpong ^= 2;
}

static void isp_stats_hist(GmIsp210State *s)
{
    uint32_t st = s->regs[R_HIST_WIN / 4], sz = s->regs[R_HIST_WIN / 4 + 1];
    int x0 = extract32(st, 0, 12), y0 = extract32(st, 16, 12);
    int w = extract32(sz, 0, 12), h = extract32(sz, 16, 12);
    int gx0, gy0, gx1, gy1, n = 0;
    uint32_t cells[HIST_BINS] = { 0 }, bins[HIST_BINS];

    if (!w || !h) {
        w = s->fw;
        h = s->fh;
    }
    gx0 = MIN(x0 / GRID_DIV, s->gw - 1);
    gy0 = MIN(y0 / GRID_DIV, s->gh - 1);
    gx1 = MIN(MAX(DIV_ROUND_UP(x0 + w, GRID_DIV), gx0 + 1), s->gw);
    gy1 = MIN(MAX(DIV_ROUND_UP(y0 + h, GRID_DIV), gy0 + 1), s->gh);
    for (int gy = gy0; gy < gy1; gy++) {
        for (int gx = gx0; gx < gx1; gx++) {
            const uint8_t *p = &s->grid[(gy * s->gw + gx) * 3];

            cells[((p[0] + 2 * p[1] + p[2]) / 4) >> 2]++;
            n++;
        }
    }
    for (int i = 0; i < HIST_BINS; i++) {
        bins[i] = cpu_to_le32((uint64_t)cells[i] * w * h / MAX(n, 1));
    }
    isp_put_buf(s, R_BUF_HIST, (const uint8_t *)bins, sizeof(bins));
}

static void isp_stats(GmIsp210State *s)
{
    uint32_t mask = s->regs[R_MASK / 4];

    if ((mask & (STA_AE | STA_AWB | STA_AF | STA_HIST)) ==
        (STA_AE | STA_AWB | STA_AF | STA_HIST) && !s->scene) {
        return;
    }
    isp_sample(s);
    if (!(mask & STA_AE)) {
        isp_stats_ae(s);
    }
    if (!(mask & STA_AWB)) {
        isp_stats_awb(s);
    }
    if (!(mask & STA_HIST)) {
        isp_stats_hist(s);
        s->regs[R_STA_RDY / 4] |= RDY_HIST;
        s->regs[R_INT / 4] |= STA_HIST;
    }
    s->regs[R_INT / 4] |= (STA_AE | STA_AWB | STA_AF) & ~mask;
}

static void isp_frame_start(void *opaque)
{
    GmIsp210State *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (!(s->regs[R_EN / 4] & EN_RUN)) {
        return;
    }
    s->regs[R_INT / 4] |= INT_START;
    isp_update(s);
    timer_mod(s->end_timer, now + isp_period_ns(s) * 9 / 10);
    timer_mod(s->start_timer, now + isp_period_ns(s));
}

static void isp_frame_end(void *opaque)
{
    GmIsp210State *s = opaque;
    uint32_t pending;

    if (!(s->regs[R_EN / 4] & EN_RUN)) {
        return;
    }
    s->frames++;
    pending = s->cmi_pending;
    s->cmi_pending = 0;
    for (int ch = 0; ch < CMI_NCH; ch++) {
        if (pending & (1u << ch)) {
            isp_cmi_run(s, ch);
        }
    }
    isp_stats(s);
    s->regs[R_INT / 4] |= INT_END | INT_TICK | INT_DONE;
    isp_update(s);
}

static uint64_t isp_read(void *opaque, hwaddr addr, unsigned size)
{
    GmIsp210State *s = opaque;

    if (addr >= ISP_REGS) {
        qemu_log_mask(LOG_UNIMP, "gm-isp210: read 0x%" HWADDR_PRIx "\n",
                      addr);
        return 0;
    }
    switch (addr) {
    case R_STATE:
        return 0;   /* idle: nothing runs past vertical blanking */
    case R_CMI:
        return s->regs[R_CMI / 4] & 0x10000000;   /* never busy */
    default:
        return s->regs[addr / 4];
    }
}

/*
 * A register written from the bus or from a CMI list: the enable starts
 * and stops the frames, the reset restarts the statistics' ping-pong (the
 * driver resets the ISP before it counts its buffers from the first again)
 */
static void isp_reg_write(GmIsp210State *s, hwaddr addr, uint32_t val)
{
    uint32_t was = s->regs[addr / 4], pending;

    s->regs[addr / 4] = val;
    switch (addr) {
    case R_EN:
        if ((val & EN_RUN) && !(was & EN_RUN)) {
            timer_mod(s->start_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      isp_period_ns(s));
        } else if (!(val & EN_RUN)) {
            timer_del(s->start_timer);
            timer_del(s->end_timer);
            pending = s->cmi_pending;
            s->cmi_pending = 0;
            for (int ch = 0; ch < CMI_NCH; ch++) {
                if (pending & (1u << ch)) {
                    isp_cmi_run(s, ch);
                }
            }
        }
        break;
    case R_RST:
        s->pingpong = 0;
        break;
    }
}

static void isp_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    GmIsp210State *s = opaque;

    if (addr >= ISP_REGS) {
        qemu_log_mask(LOG_UNIMP, "gm-isp210: write 0x%" HWADDR_PRIx
                      " = 0x%" PRIx64 "\n", addr, val);
        return;
    }
    switch (addr) {
    case R_INT:
    case R_STA_RDY:
        s->regs[addr / 4] &= ~(uint32_t)val;
        break;
    case R_STATE:
        break;
    case R_CMI:
        s->regs[R_CMI / 4] = val & 0x10000000;
        isp_cmi_start(s, val);
        break;
    default:
        isp_reg_write(s, addr, val);
        break;
    }
    isp_update(s);
}

static const MemoryRegionOps isp_ops = {
    .read = isp_read,
    .write = isp_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void isp_reset(DeviceState *dev)
{
    GmIsp210State *s = GM_ISP210(dev);

    timer_del(s->start_timer);
    timer_del(s->end_timer);
    memset(s->regs, 0, sizeof(s->regs));
    s->regs[R_MASK / 4] = 0xFFFFFFFF;
    s->regs[R_RAW_GAIN0 / 4] = 0x04000400;
    s->regs[R_RAW_GAIN1 / 4] = 0x04000400;
    s->regs[R_RGB_GAIN0 / 4] = 0x04000400;
    s->regs[R_RGB_GAIN1 / 4] = 0x400;
    memset(&s->expo, 0, sizeof(s->expo));
    s->cmi_pending = 0;
    s->pingpong = 0;
    s->frames = 0;
    isp_update(s);
}

static void isp_init(Object *obj)
{
    GmIsp210State *s = GM_ISP210(obj);

    /* settable after realize: the machine attaches the sensor later */
    object_property_add_link(obj, "sensor", TYPE_DEVICE, &s->sensor,
                             object_property_allow_set_link,
                             OBJ_PROP_LINK_STRONG);
    object_property_add_link(obj, "scene", TYPE_HISI_SCENE,
                             (Object **)&s->scene,
                             object_property_allow_set_link,
                             OBJ_PROP_LINK_STRONG);
}

static void isp_realize(DeviceState *dev, Error **errp)
{
    GmIsp210State *s = GM_ISP210(dev);

    memory_region_init_io(&s->iomem, OBJECT(s), &isp_ops, s, TYPE_GM_ISP210,
                          ISP_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->iomem);
    for (int i = 0; i < ISP_NLINES; i++) {
        sysbus_init_irq(SYS_BUS_DEVICE(s), &s->irq[i]);
    }
    s->start_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, isp_frame_start, s);
    s->end_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, isp_frame_end, s);
}

static const VMStateDescription vmstate_isp = {
    .name = TYPE_GM_ISP210,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, GmIsp210State, ISP_NREGS),
        VMSTATE_UINT32(cmi_pending, GmIsp210State),
        VMSTATE_UINT32(pingpong, GmIsp210State),
        VMSTATE_UINT32(expo.lines, GmIsp210State),
        VMSTATE_UINT32(expo.gain, GmIsp210State),
        VMSTATE_UINT64(frames, GmIsp210State),
        VMSTATE_TIMER_PTR(start_timer, GmIsp210State),
        VMSTATE_TIMER_PTR(end_timer, GmIsp210State),
        VMSTATE_END_OF_LIST()
    },
};

static const Property isp_props[] = {
    DEFINE_PROP_UINT32("fps", GmIsp210State, fps, 30),
};

static void isp_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = isp_realize;
    device_class_set_legacy_reset(dc, isp_reset);
    dc->vmsd = &vmstate_isp;
    device_class_set_props(dc, isp_props);
}

static const TypeInfo isp_info = {
    .name = TYPE_GM_ISP210,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(GmIsp210State),
    .instance_init = isp_init,
    .class_init = isp_class_init,
};

static void isp_register_types(void)
{
    type_register_static(&isp_info);
}

type_init(isp_register_types)
