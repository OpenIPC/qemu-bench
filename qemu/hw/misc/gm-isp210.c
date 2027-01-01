/*
 * Grain Media GM8126 / GM8128 image signal processor (FTISP210).
 *
 * What the vendor fisp_common.ko (ISP v1.15, 2011) asks of it, read from
 * its hal_isp_* layer, which keeps its symbols:
 *
 *   0x000 function enable: bits ORed in and cleared one by one; bit 31
 *         starts the pipeline (dev_start), bit 1 is cleared with it
 *   0x008 reset: ((blocks & 0xF) << 24) | 0x10000000, then a fixed delay;
 *         nothing is polled.  Bit 28 clears itself and 7:0 read the
 *         revision, 0x10 on the TV-IP862IC (0x0F000010 at rest)
 *   0x200 bit 22 statistics in ping-pong buffers
 *   0x3D0 the sensor interface's output, height - 1 << 16 | width - 1
 *   0x3D4 the size-down output, height << 16 | width
 *   0x3D8 frame counter, 15:0, counting frame starts (frame ends with bit
 *         16); writing bit 31 or stopping the ISP clears it
 *   0x3E0 statistics ready: bit 27, bit 31; cleared by writing 0xF0000000
 *   0x3E4 status: the frame and CMI events below as they happen, masked or
 *         not, until written back (write 1 to clear)
 *   0x3E8 interrupt: the unmasked events, cleared by writing back the bits
 *         handled
 *   0x3EC interrupt mask, 1 = masked, 0x000F0000 from reset; hal_isp_init
 *         masks 0xCFDF9111, dev_init unmasks 0x4FD70000 and the
 *         statistics enables unmask bits 0, 4, 8, 12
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
 *   misc 0x0FCF8000  bit 16 VSYNC (the driver's fps count), bit 17
 *                    frame start, bit 18 frame end; 22..27 errors and
 *                    events
 *   sta  0x00001111  bits 0, 4, 8 statistics ready (ping-pong), bit 12
 *                    reads 0x3E0
 *   fm   0xC0100000  bit 31 frame done, bit 30 "Frame fail", bit 20
 *                    "Up-stream DMA write overflow"
 *
 * The TV-IP862IC (ipctool#321) settles it: its mask reads 0x80088010 --
 * exactly hal_isp_init's and dev_init's words above plus the AE, AF and
 * histogram enables -- its isp_misc and isp_sta each fire three times a
 * frame (16, 17, 18; 0, 8, 12) and isp_fm never: frame done (31) stays
 * masked.  0x3E8 reads 0 there although nothing ever clears bit 31, so a
 * masked event reaches 0x3E4 and not 0x3E8; 0x3E4 reads 0xB1070000, the
 * frame, CMI 0 and AHB-idle events latched.
 *
 * Frames run from the moment bit 31 of 0x000 is set, at `fps`: VSYNC at
 * the beginning of the period, start after the vertical blanking, end and
 * done at 9/10 of it, with the statistics that are unmasked.  The chip
 * raises AE, AF and the histogram as three interrupts a frame (its
 * isp_sta counts three); here they come together, one: when each of
 * their DMAs finishes is not known.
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
 * image_sensor_exposure()) and the raw gains.  The AWB's are before the
 * colour gains: it divides the raw gains it set out again and converges on
 * raw gain x ratio = 1.  The AE's Y is after them: on a TV-IP862IC it went
 * 3.6, 5.8, 3.7 with 0x098 / 0x09C at 1x, 1.5x, 1x (OpenIPC/linux#976).
 * Where the histogram is taken is not known; here, before them.
 *
 * Written during frame n, the colour gains show in frame n + 1, the
 * OV9710's gain in n + 2 and its exposure in n + 3, in the picture and in
 * the statistics, as measured there.
 *
 * Raw gains 0x090 R | B << 16, 0x094 Gr | Gb << 16; colour gains 0x098
 * R | B << 16, 0x09C G; 1x = 1024 for both (the AWB's arithmetic and the
 * camera's isp_ov9710.cfg), and both read 1x from reset (the data sheet's
 * reset values).  The AWB's result lands in the raw R and B: the
 * TV-IP862IC reads 0x07D404A4 there, /proc/isp0/awb/info's R_Gain 1188 and
 * B_Gain 2004, with the colour gains still 1x.  The
 * frame's level and gains go to the scene, which capture paints.  With
 * no sensor the statistics describe a neutral grey of Y 70.
 *
 * Read back as the TV-IP862IC reads them: the registers the driver never
 * writes hold the data sheet's reset values (GM8125/GM8126/GM8128 Data
 * Sheet rev 0.4, table 20-2; 0x064 / 0x068, reserved there, as the camera
 * reads them).  The chroma suppression weighting (0x4900) keeps five bits
 * of each byte written, packed (0x10101010 reads 0x00084210) and repeats
 * every 0x40; the IE saturation gain (0x4A00) and CE fine tuning
 * (0x4E00) tables repeat every 0x80; past the hue rotation table's last
 * word (0x4D58) nothing is kept.  The gamma LUTs read on the chip
 * while it runs return the entries the pipeline is using, not the ones
 * addressed: every word read there is a word of the same table, so the
 * stored table, as here, is the same content.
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
#define R_SI_SIZE   0x3D0
#define R_SD_SIZE   0x3D4
#define R_FCNT      0x3D8
#define R_STA_RDY   0x3E0
#define R_STATUS    0x3E4
#define R_INT       0x3E8
#define R_MASK      0x3EC
#define R_STATE     0x3F0
#define R_SENSOR_SZ 0x020
#define R_ACT_SIZE  0x028
#define R_BLANKING  0x02C
#define R_TGT_SIZE  0x030
#define R_RAW_GAIN0 0x090
#define R_RAW_GAIN1 0x094
#define R_RGB_GAIN0 0x098
#define R_RGB_GAIN1 0x09C
#define R_STA_CFG   0x100
#define R_AF_CTRL   0x104
#define R_AE_WIN    0x110
#define R_AWB_WIN   0x140
#define R_AF_WIN    0x180
#define R_HIST_WIN  0x1F0
#define R_BUF_AE    0x290
#define R_BUF_AWB   0x298
#define R_BUF_HIST  0x2AC

#define STA_AE      (1u << 0)
#define STA_AWB     (1u << 4)
#define STA_AF      (1u << 8)
#define STA_HIST    (1u << 12)
#define RDY_HIST    (1u << 27)
#define EN_STA_AEWB (1u << 16)
#define EN_STA_AF   (1u << 17)
#define EN_STA_HSTG (1u << 18)
#define STA_EVENTS  16      /* AE 4, AWB 4, AF 7 rows, histogram 1 */

#define GAIN_ONE    1024.0
#define GRID_DIV    8
#define HIST_BINS   64

#define EN_RUN      (1u << 31)
#define RST_SW      (1u << 28)
#define ISP_REV     0x10
#define FCNT_CLR    (1u << 31)
#define FCNT_DMA    (1u << 16)

#define INT_VSYNC   (1u << 16)
#define INT_START   (1u << 17)
#define INT_END     (1u << 18)
#define INT_DONE    (1u << 31)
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
    QEMUTimer *vsync_timer;
    QEMUTimer *start_timer;
    QEMUTimer *end_timer;
    QEMUTimer *sta_timer;
    uint32_t regs[ISP_NREGS];
    uint32_t fps;
    uint32_t cmi_pending;   /* channels waiting for vertical blanking */
    uint32_t pingpong;      /* bit 0 AE, 1 AWB, 2 AF: the buffer due next */
    uint64_t frames;
    /*
     * The frame's statistics, in the order their windows end: line,
     * statistic and part (a window quarter or AF row), and how many parts
     */
    int64_t act_start, act_end;     /* the active lines, in ns */
    uint32_t sta_n, sta_i, sta_skip;
    uint16_t sta_line[STA_EVENTS];
    uint8_t sta_kind[STA_EVENTS], sta_part[STA_EVENTS], sta_parts[STA_EVENTS];
    bool sampled;                   /* the scene sampled for this frame */

    Object *sensor;
    HisiSceneState *scene;
    ImageSensorExposure expo;   /* written, for the next frame */
    uint32_t next_lines;        /* the exposure takes a frame longer */
    uint32_t rgb_gain[2];       /* the frame's 0x098 and 0x09C */
    uint8_t *grid;              /* the frame's samples, 8-bit R G B */
    uint32_t grid_len;
    int32_t gw, gh, fw, fh;
};

static void isp_update(GmIsp210State *s)
{
    uint32_t live = s->regs[R_INT / 4] & ~s->regs[R_MASK / 4];

    for (int i = 0; i < ISP_NLINES; i++) {
        qemu_set_irq(s->irq[i], !!(live & isp_line_bits[i]));
    }
}

/*
 * An event: in the interrupt word when unmasked, and the frame and CMI
 * ones in the status word as well.  The statistics' ready state is 0x3E0;
 * 0x3E4's bits 0, 4, 8, 12 are their DMAs overflowing a line, which
 * nothing here does
 */
static void isp_event(GmIsp210State *s, uint32_t bits)
{
    s->regs[R_STATUS / 4] |= bits & ~(STA_AE | STA_AWB | STA_AF | STA_HIST);
    s->regs[R_INT / 4] |= bits & ~s->regs[R_MASK / 4];
}

static void isp_count_frame(GmIsp210State *s, bool at_end)
{
    uint32_t *c = &s->regs[R_FCNT / 4];

    if (!!(*c & FCNT_DMA) == at_end) {
        *c = (*c & ~0xFFFFu) | ((*c + 1) & 0xFFFF);
    }
}

static int64_t isp_period_ns(GmIsp210State *s)
{
    return NANOSECONDS_PER_SECOND / (s->fps ? s->fps : 30);
}

static void isp_reg_write(GmIsp210State *s, hwaddr addr, uint32_t val);
static hwaddr isp_table_addr(hwaddr addr);

/* 0x4900's table keeps five bits of each byte, packed */
static uint32_t isp_pack5(uint32_t v)
{
    return (v & 0x1F) | ((v >> 3) & 0x3E0) | ((v >> 6) & 0x7C00) |
           ((v >> 9) & 0xF8000);
}

static uint32_t isp_unpack5(uint32_t v)
{
    return (v & 0x1F) | ((v << 3) & 0x1F00) | ((v << 6) & 0x1F0000) |
           ((v << 9) & 0x1F000000);
}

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
        off = isp_table_addr(cmd[0] & 0xFFFC);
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
        /* the lanes a command leaves alone keep what they hold */
        old = s->regs[off / 4];
        if (off >= 0x4900 && off < 0x4940) {
            old = isp_unpack5(old);
        }
        isp_reg_write(s, off, (old & ~mask) | (cmd[1] & mask));
    }
    if (n == CMI_MAX_CMDS) {
        qemu_log_mask(LOG_GUEST_ERROR, "gm-isp210: CMI%d list has no end\n",
                      ch);
    }
    isp_event(s, INT_CMI(ch));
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

/* The frame's colour gains */
static void isp_rgb_gain(GmIsp210State *s, double g[3])
{
    g[0] = isp_gain(s->rgb_gain[0]);
    g[1] = isp_gain(s->rgb_gain[1]);
    g[2] = isp_gain(s->rgb_gain[0] >> 16);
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
    s->grid_len = n * 3;

    g[0] = isp_gain(s->regs[R_RAW_GAIN0 / 4]);
    g[1] = (isp_gain(s->regs[R_RAW_GAIN1 / 4]) +
            isp_gain(s->regs[R_RAW_GAIN1 / 4] >> 16)) / 2;
    g[2] = isp_gain(s->regs[R_RAW_GAIN0 / 4] >> 16);
    s->rgb_gain[0] = s->regs[R_RGB_GAIN0 / 4];
    s->rgb_gain[1] = s->regs[R_RGB_GAIN1 / 4];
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
        s->next_lines = now.lines;
    }
    if (image_sensor_frame_start(s->sensor)) {
        frame = now;
    } else {
        frame = s->expo;
        frame.lines = s->next_lines;
        s->next_lines = s->expo.lines;
        s->expo = now;
    }
    level = (double)frame.lines * frame.gain / GAIN_ONE * light;
    for (c = 0; c < 3; c++) {
        k[c] = tint[c] * level / 65535.0;
    }
    if (s->scene) {
        double out[3];

        isp_rgb_gain(s, out);
        for (c = 0; c < 3; c++) {
            out[c] *= g[c];
        }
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

/* Means of the samples inside a window, times @gain; false for an empty one */
static bool isp_window(GmIsp210State *s, int x, int y, int w, int h,
                       const double gain[3], double mean[3], double *sat)
{
    int gx0 = x / GRID_DIV, gy0 = y / GRID_DIV;
    int gx1 = DIV_ROUND_UP(x + w, GRID_DIV), gy1 = DIV_ROUND_UP(y + h, GRID_DIV);
    double sum[3] = { 0 }, nsat = 0;
    int n = 0;

    gx1 = MIN(MAX(gx1, gx0 + 1), s->gw);
    gy1 = MIN(MAX(gy1, gy0 + 1), s->gh);
    for (int gy = gy0; gy < gy1; gy++) {
        for (int gx = gx0; gx < gx1; gx++) {
            const uint8_t *in = &s->grid[(gy * s->gw + gx) * 3];
            double p[3];

            for (int c = 0; c < 3; c++) {
                p[c] = MIN(in[c] * gain[c], 255);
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
    double gain[3];
    g_autofree uint8_t *rec = NULL;

    if (!nx || !ny || !w || !h) {
        return;
    }
    isp_rgb_gain(s, gain);
    rec = g_malloc0((size_t)nx * ny * 12);
    for (int j = 0; j < ny; j++) {
        for (int i = 0; i < nx; i++) {
            uint8_t *r = &rec[(j * nx + i) * 12];
            double m[3], sat, y;

            if (!isp_window(s, x0 + i * w, y0 + j * h, w, h, gain, m, &sat)) {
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
}

static void isp_stats_awb(GmIsp210State *s)
{
    uint32_t cfg = s->regs[R_STA_CFG / 4];
    uint32_t st = s->regs[R_AWB_WIN / 4], sz = s->regs[R_AWB_WIN / 4 + 1];
    uint32_t cnt = s->regs[R_AWB_WIN / 4 + 2];
    int x0 = extract32(st, 0, 12), y0 = extract32(st, 16, 12);
    int w = extract32(sz, 0, 9), h = extract32(sz, 16, 9);
    int nx = extract32(cnt, 0, 8), ny = extract32(cnt, 16, 7);
    int mode = extract32(cfg, 24, 2);
    uint32_t n = w * h / 2;
    const double unity[3] = { 1.0, 1.0, 1.0 };
    g_autofree uint8_t *rec = NULL;

    if (!nx || !ny || !w || !h) {
        return;
    }
    rec = g_malloc0((size_t)nx * ny * 12);
    for (int j = 0; j < ny; j++) {
        for (int i = 0; i < nx; i++) {
            uint8_t *r = &rec[(j * nx + i) * 12];
            double m[3], sat;

            if (!isp_window(s, x0 + i * w, y0 + j * h, w, h, unity, m, &sat)) {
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

/*
 * The statistics: each is done when the last line of its window has gone
 * by, not at the frame's end, and says so on its own (isp_sta) -- per
 * window quarter (AE, AWB) or AF row unless 0x100 / 0x104 ask for one
 * interrupt for the whole window.  The TV-IP862IC's driver asks for that,
 * with the AE window ending on line 712, AF's on 716 and the histogram's
 * on the frame's last, and counts three isp_sta interrupts a frame.  The
 * ready bits in 0x3E0 are per buffer and part; with the overwrite bit
 * clear a buffer whose bits are still set is not written again.  The
 * mask only keeps an event off the interrupt word.
 */
enum { STA_K_AE, STA_K_AWB, STA_K_AF, STA_K_HIST };

static const struct {
    uint32_t event;         /* in the interrupt word */
    int rdy;                /* first ready bit; buffer 1's follow its parts */
    int rdy_parts;          /* ready bits per buffer */
} sta_kinds[] = {
    [STA_K_AE] = { STA_AE, 0, 4 },
    [STA_K_AWB] = { STA_AWB, 8, 4 },
    [STA_K_AF] = { STA_AF, 16, 5 },
    [STA_K_HIST] = { STA_HIST, 27, 0 },
};

/* The line after which rows [0, n) of a window are done */
static uint32_t isp_win_rows_end(uint32_t y0, uint32_t h, uint32_t gap,
                                 uint32_t n)
{
    return y0 + n * h + (n ? (n - 1) * gap : 0);
}

static void isp_sta_add(GmIsp210State *s, int kind, uint32_t y0, uint32_t h,
                        uint32_t gap, uint32_t rows, int parts,
                        uint32_t lines, bool has_cols)
{
    /* a window with no rows, columns or size yields nothing */
    if (!rows || !h || !has_cols) {
        return;
    }
    parts = MIN(parts, (int)rows);
    for (int p = 0; p < parts && s->sta_n < STA_EVENTS; p++) {
        uint32_t end = isp_win_rows_end(y0, h, gap,
                                        DIV_ROUND_UP(rows * (p + 1), parts));
        int i = s->sta_n++;

        /* in line order; a later statistic on the same line after */
        while (i && s->sta_line[i - 1] > MIN(end, lines)) {
            s->sta_line[i] = s->sta_line[i - 1];
            s->sta_kind[i] = s->sta_kind[i - 1];
            s->sta_part[i] = s->sta_part[i - 1];
            s->sta_parts[i] = s->sta_parts[i - 1];
            i--;
        }
        s->sta_line[i] = MIN(end, lines);
        s->sta_kind[i] = kind;
        s->sta_part[i] = p;
        s->sta_parts[i] = parts;
    }
}

static void isp_sta_arm(GmIsp210State *s)
{
    uint32_t lines = extract32(s->regs[R_ACT_SIZE / 4], 16, 12);

    if (s->sta_i >= s->sta_n) {
        timer_del(s->sta_timer);
        return;
    }
    lines = lines ? lines : 720;
    timer_mod(s->sta_timer, s->act_start + (s->act_end - s->act_start) *
              s->sta_line[s->sta_i] / lines);
}

/* At the frame's start: which statistics end where */
static void isp_sta_plan(GmIsp210State *s)
{
    uint32_t en = s->regs[R_EN / 4], cfg = s->regs[R_STA_CFG / 4];
    uint32_t af = s->regs[R_AF_CTRL / 4];
    uint32_t lines = extract32(s->regs[R_ACT_SIZE / 4], 16, 12);
    const uint32_t *r;

    lines = lines ? lines : 720;
    s->sta_n = s->sta_i = 0;
    s->sta_skip = 0;
    s->sampled = false;
    if (en & EN_STA_AEWB) {
        r = &s->regs[R_AE_WIN / 4];
        isp_sta_add(s, STA_K_AE, extract32(r[0], 16, 12),
                    extract32(r[1], 16, 9), extract32(r[3], 16, 6),
                    extract32(r[2], 16, 6), cfg & (1u << 4) ? 1 : 4, lines,
                    extract32(r[1], 0, 9) && extract32(r[2], 0, 6));
        r = &s->regs[R_AWB_WIN / 4];
        isp_sta_add(s, STA_K_AWB, extract32(r[0], 16, 12),
                    extract32(r[1], 16, 9), extract32(r[3], 16, 6),
                    extract32(r[2], 16, 7), cfg & (1u << 20) ? 1 : 4, lines,
                    extract32(r[1], 0, 9) && extract32(r[2], 0, 8));
    }
    if (en & EN_STA_AF) {
        uint32_t rows;

        r = &s->regs[R_AF_WIN / 4];
        rows = extract32(r[2], 16, 3);
        isp_sta_add(s, STA_K_AF, extract32(r[0], 16, 12),
                    extract32(r[1], 16, 9), extract32(r[3], 16, 9), rows,
                    af & (1u << 4) ? 1 : rows, lines,
                    extract32(r[1], 0, 9) && extract32(r[2], 0, 3));
    }
    if (en & EN_STA_HSTG) {
        r = &s->regs[R_HIST_WIN / 4];
        isp_sta_add(s, STA_K_HIST, extract32(r[0], 16, 12),
                    extract32(r[1], 16, 12) ? extract32(r[1], 16, 12) : lines,
                    0, 1, 1, lines, true);
    }
    isp_sta_arm(s);
}

/* A part of a statistic done: its data, ready bits and interrupt */
static void isp_sta_part(GmIsp210State *s, int kind, int part, int parts)
{
    uint32_t cfg = s->regs[R_STA_CFG / 4];
    bool overwrite[] = {
        [STA_K_AE] = cfg & (1u << 5), [STA_K_AWB] = cfg & (1u << 21),
        [STA_K_AF] = s->regs[R_AF_CTRL / 4] & (1u << 5),
        [STA_K_HIST] = true,
    };
    int n = sta_kinds[kind].rdy_parts;
    int buf = kind == STA_K_HIST ? 0 : (s->pingpong >> kind) & 1;
    uint32_t mine = n ? ((1u << n) - 1) << (sta_kinds[kind].rdy + buf * n)
                      : 1u << sta_kinds[kind].rdy;
    bool last = part == parts - 1;

    if (!part && !overwrite[kind] && (s->regs[R_STA_RDY / 4] & mine)) {
        s->sta_skip |= 1u << kind;      /* its buffer is not read yet */
    }
    if (s->sta_skip & (1u << kind)) {
        return;
    }
    /*
     * The window's records go to its buffer before its first part is told
     * ready, from the frame's sample (isp_frame_start); the buffers swap
     * once the whole window is done. AF records are not modelled: its
     * buffer keeps what it had, as before the ready bits were
     */
    if (!part) {
        if (!s->sampled) {
            isp_sample(s);      /* a frame begun on an older model */
            s->sampled = true;
        }
        switch (kind) {
        case STA_K_AE:
            isp_stats_ae(s);
            break;
        case STA_K_AWB:
            isp_stats_awb(s);
            break;
        case STA_K_HIST:
            isp_stats_hist(s);
            break;
        }
    }
    if (last && kind != STA_K_HIST) {
        s->pingpong ^= 1u << kind;
    }
    /* a part's bit; one interrupt for the window, all of them */
    if (n && parts > 1) {
        int bits = MAX(kind == STA_K_AF ? 1 : n / parts, 1);
        int at = MIN(part * bits, n - bits);    /* AF: 5 bits, 7 rows */

        mine = ((1u << bits) - 1) << (sta_kinds[kind].rdy + buf * n + at);
    }
    s->regs[R_STA_RDY / 4] |= mine;
    isp_event(s, sta_kinds[kind].event);
}

static void isp_sta_tick(void *opaque)
{
    GmIsp210State *s = opaque;
    uint32_t line;

    if (!(s->regs[R_EN / 4] & EN_RUN) || s->sta_i >= s->sta_n) {
        return;
    }
    line = s->sta_line[s->sta_i];
    while (s->sta_i < s->sta_n && s->sta_line[s->sta_i] == line) {
        int i = s->sta_i++;

        isp_sta_part(s, s->sta_kind[i], s->sta_part[i], s->sta_parts[i]);
    }
    isp_update(s);
    isp_sta_arm(s);
}

/*
 * A frame period: VSYNC (16) at its beginning, the frame's start (17) once
 * the vertical blanking lines 0x02C [23:16] gives have gone by, its end
 * (18) at 9/10.  Three events, as the TV-IP862IC's isp_misc counts three
 * interrupts a frame; eight lines of blanking are 0.37 ms at 720p30,
 * which the emulated handler often takes VSYNC and the start in one go
 */
static void isp_vsync(void *opaque)
{
    GmIsp210State *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int64_t period = isp_period_ns(s);
    uint32_t lines = (s->regs[R_ACT_SIZE / 4] >> 16) & 0xFFF;
    uint32_t vblank = (s->regs[R_BLANKING / 4] >> 16) & 0xFF;
    int64_t lead = period * MAX(vblank, 1) / (MAX(lines, 1) + MAX(vblank, 1));

    if (!(s->regs[R_EN / 4] & EN_RUN)) {
        return;
    }
    isp_event(s, INT_VSYNC);
    isp_update(s);
    s->act_start = now + MIN(lead, period / 10);
    s->act_end = now + period * 9 / 10;
    timer_mod(s->start_timer, s->act_start);
    timer_mod(s->end_timer, s->act_end);
    timer_mod(s->vsync_timer, now + period);
}

static void isp_frame_start(void *opaque)
{
    GmIsp210State *s = opaque;

    if (!(s->regs[R_EN / 4] & EN_RUN)) {
        return;
    }
    isp_count_frame(s, false);
    isp_event(s, INT_START);
    isp_update(s);
    isp_sta_plan(s);
    /*
     * One sample a frame, as it starts: the exposure the sensor latches
     * for it, the scene's next step; every statistic the frame has reads it
     */
    if (s->sta_n || s->scene) {
        isp_sample(s);
        s->sampled = true;
    }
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
    /* statistics ending on the last line are its, and come first */
    while (s->sta_i < s->sta_n) {
        isp_sta_tick(s);
    }
    s->sampled = false;
    isp_count_frame(s, true);
    isp_event(s, INT_END | INT_DONE);
    isp_update(s);
}

/*
 * The tables that decode fewer address bits than their window: what
 * address a mirror stands for
 */
static hwaddr isp_table_addr(hwaddr addr)
{
    if (addr >= 0x4900 && addr < 0x4A00) {
        return 0x4900 | (addr & 0x3F);
    }
    if ((addr >= 0x4A00 && addr < 0x4B00) ||
        (addr >= 0x4E00 && addr < 0x4F00)) {
        return (addr & ~0xFFull) | (addr & 0x7F);
    }
    return addr;
}

static uint64_t isp_read(void *opaque, hwaddr addr, unsigned size)
{
    GmIsp210State *s = opaque;

    if (addr >= ISP_REGS) {
        qemu_log_mask(LOG_UNIMP, "gm-isp210: read 0x%" HWADDR_PRIx "\n",
                      addr);
        return 0;
    }
    addr = isp_table_addr(addr);
    switch (addr) {
    case R_STATE:
        return 0;   /* idle: nothing runs past vertical blanking */
    case R_SI_SIZE: {
        uint32_t act = s->regs[R_ACT_SIZE / 4];

        if (!s->frames || !(act & 0x0FFF0FFF)) {
            return 0;
        }
        return ((((act >> 16) & 0xFFF) - 1) << 16) | ((act & 0xFFF) - 1);
    }
    case R_SD_SIZE:
        return s->frames ? s->regs[R_TGT_SIZE / 4] & 0x0FFF0FFF : 0;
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
            timer_mod(s->vsync_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      isp_period_ns(s));
        } else if (!(val & EN_RUN)) {
            s->regs[R_FCNT / 4] &= ~0xFFFFu;
            timer_del(s->vsync_timer);
            timer_del(s->start_timer);
            timer_del(s->end_timer);
            timer_del(s->sta_timer);
            s->sta_n = s->sta_i = 0;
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
        s->regs[R_RST / 4] = (val & ~(RST_SW | 0xFF)) | ISP_REV;
        if (val & RST_SW) {
            s->pingpong = 0;
        }
        break;
    case R_FCNT:
        s->regs[R_FCNT / 4] = (val & FCNT_DMA) |
            (val & FCNT_CLR ? 0 : (was & 0xFFFF));
        break;
    case 0x4900 ... 0x493F:
        s->regs[addr / 4] = isp_pack5(val);
        break;
    case 0x4D5C ... 0x4DFF:
        /* past the hue rotation table's 0x4D58: the driver writes 0x4D5C, the
         * chip reads 0 there */
        s->regs[addr / 4] = 0;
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
    addr = isp_table_addr(addr);
    switch (addr) {
    case R_INT:
    case R_STATUS:
    case R_STA_RDY:
        s->regs[addr / 4] &= ~(uint32_t)val;
        break;
    case R_STATE:
    case R_SI_SIZE:
    case R_SD_SIZE:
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

/*
 * The data sheet's reset values (table 20-2), where they are not 0; with
 * 0x008's revision and 0x064 / 0x068, reserved there, as the TV-IP862IC
 * reads them
 */
static const struct {
    uint16_t addr;
    uint32_t val;
} isp_reset_values[] = {
    { 0x000, 0x08004000 }, { R_CMI, 0x10000000 },
    { R_RST, 0x0F000000 | ISP_REV }, { 0x00C, 0x00010000 },
    { 0x014, 0x00000002 }, { 0x03C, 0x00000005 }, { 0x04C, 0x00000003 },
    { 0x054, 0x3F3F3F3F }, { 0x064, 0x04000400 }, { 0x068, 0x04000400 },
    { 0x06C, 0x00200001 }, { 0x078, 0x00300010 }, { 0x07C, 0x00FF0001 },
    { 0x080, 0x00000001 }, { 0x084, 0x40000000 }, { 0x08C, 0x03000000 },
    { R_RAW_GAIN0, 0x04000400 }, { R_RAW_GAIN1, 0x04000400 },
    { R_RGB_GAIN0, 0x04000400 }, { R_RGB_GAIN1, 0x00000400 },
    { 0x0A0, 0x00000400 }, { 0x0A8, 0x04000000 }, { 0x0B4, 0x00000400 },
    { 0x0B8, 0x0E540200 }, { 0x0BC, 0x00000FAD }, { 0x0C0, 0x02590132 },
    { 0x0C4, 0x00000074 }, { 0x0C8, 0x0EAD0F54 }, { 0x0CC, 0x00000200 },
    { 0x0D0, 0x00200002 }, { 0x0D4, 0xFFFF0000 }, { 0x0D8, 0x00010001 },
    { 0x0E0, 0x03001901 }, { 0x0EC, 0x01000100 }, { R_STA_CFG, 0x00100010 },
    { 0x120, 0xFFFF0000 }, { 0x150, 0x0000FF00 }, { 0x170, 0x80408040 },
    { 0x174, 0x01000100 }, { 0x178, 0x00000100 }, { 0x18C, 0x00000004 },
    { 0x1E0, 0x01CC0007 }, { 0x1E4, 0x7FE00020 }, { 0x1E8, 0x00000F0B },
    { 0x1EC, 0x1CCB0909 }, { 0x200, 0x000000F5 }, { 0x204, 0x00220000 },
    { R_MASK, 0x000F0000 },
    { 0x440, 0x04000400 }, { 0x444, 0x04000400 }, { 0x448, 0x04000400 },
    { 0x44C, 0x04000400 }, { 0x450, 0x04000400 }, { 0x454, 0x04000400 },
    { 0x458, 0x04000400 }, { 0x45C, 0x04000400 },
};

static void isp_reset(DeviceState *dev)
{
    GmIsp210State *s = GM_ISP210(dev);

    timer_del(s->vsync_timer);
    timer_del(s->start_timer);
    timer_del(s->end_timer);
    timer_del(s->sta_timer);
    s->sta_n = s->sta_i = s->sta_skip = 0;
    s->sampled = false;
    memset(s->regs, 0, sizeof(s->regs));
    for (int i = 0; i < ARRAY_SIZE(isp_reset_values); i++) {
        s->regs[isp_reset_values[i].addr / 4] = isp_reset_values[i].val;
    }
    memset(&s->expo, 0, sizeof(s->expo));
    s->next_lines = 0;
    s->rgb_gain[0] = s->regs[R_RGB_GAIN0 / 4];
    s->rgb_gain[1] = s->regs[R_RGB_GAIN1 / 4];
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
    s->vsync_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, isp_vsync, s);
    s->start_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, isp_frame_start, s);
    s->end_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, isp_frame_end, s);
    s->sta_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, isp_sta_tick, s);
}

/*
 * A version 2 stream has no statistics plan: one for the frame it may be
 * in, all of it drained at the frame's end, as that model did.  Before
 * version 4 the exposure had no frame of its own, nor the colour gains
 */
static int isp_post_load(void *opaque, int version_id)
{
    GmIsp210State *s = opaque;

    if (version_id < 3 && (s->regs[R_EN / 4] & EN_RUN)) {
        isp_sta_plan(s);
        timer_del(s->sta_timer);
    }
    if (version_id < 4) {
        s->next_lines = s->expo.lines;
        s->rgb_gain[0] = s->regs[R_RGB_GAIN0 / 4];
        s->rgb_gain[1] = s->regs[R_RGB_GAIN1 / 4];
    }
    return 0;
}

static const VMStateDescription vmstate_isp = {
    .name = TYPE_GM_ISP210,
    .version_id = 4,
    .minimum_version_id = 2,
    .post_load = isp_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, GmIsp210State, ISP_NREGS),
        VMSTATE_UINT32(cmi_pending, GmIsp210State),
        VMSTATE_UINT32(pingpong, GmIsp210State),
        VMSTATE_UINT32(expo.lines, GmIsp210State),
        VMSTATE_UINT32(expo.gain, GmIsp210State),
        VMSTATE_UINT64(frames, GmIsp210State),
        VMSTATE_TIMER_PTR(vsync_timer, GmIsp210State),
        VMSTATE_TIMER_PTR(start_timer, GmIsp210State),
        VMSTATE_TIMER_PTR(end_timer, GmIsp210State),
        VMSTATE_TIMER_PTR_V(sta_timer, GmIsp210State, 3),
        VMSTATE_INT64_V(act_start, GmIsp210State, 3),
        VMSTATE_INT64_V(act_end, GmIsp210State, 3),
        VMSTATE_UINT32_V(sta_n, GmIsp210State, 3),
        VMSTATE_UINT32_V(sta_i, GmIsp210State, 3),
        VMSTATE_UINT32_V(sta_skip, GmIsp210State, 3),
        VMSTATE_UINT16_ARRAY_V(sta_line, GmIsp210State, STA_EVENTS, 3),
        VMSTATE_UINT8_ARRAY_V(sta_kind, GmIsp210State, STA_EVENTS, 3),
        VMSTATE_UINT8_ARRAY_V(sta_part, GmIsp210State, STA_EVENTS, 3),
        VMSTATE_UINT8_ARRAY_V(sta_parts, GmIsp210State, STA_EVENTS, 3),
        VMSTATE_BOOL_V(sampled, GmIsp210State, 3),
        VMSTATE_INT32_V(gw, GmIsp210State, 3),
        VMSTATE_INT32_V(gh, GmIsp210State, 3),
        VMSTATE_INT32_V(fw, GmIsp210State, 3),
        VMSTATE_INT32_V(fh, GmIsp210State, 3),
        VMSTATE_UINT32_V(grid_len, GmIsp210State, 3),
        VMSTATE_VBUFFER_ALLOC_UINT32(grid, GmIsp210State, 3, NULL, grid_len),
        VMSTATE_UINT32_V(next_lines, GmIsp210State, 4),
        VMSTATE_UINT32_ARRAY_V(rgb_gain, GmIsp210State, 2, 4),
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
