/*
 * Novatek NA51103 LCD300 display controller (0x2_F0800000, SPI 18): the
 * HDMI / VGA output path the NVR GUI draws through.
 *
 * Driven by the HDAL's kdrv_videoout/lcd310/flcd300-{common,drv}.ko and
 * kflow_videoout/lcd310/flcd300-pip.ko (not stripped), and by the vendor
 * U-Boot's boot logo.  Registers so far:
 *
 *   0x000  CTRL      bit 31 register update request: software sets it
 *                    after changing the configuration and the controller
 *                    clears it at the next frame, once it has taken the
 *                    new values.  The driver's tasklet will not program
 *                    anything while it reads high
 *                    (dev_check_regupdate_high()), so it must drop.
 *   0x004  output size: [27:16] height, [11:0] width (0x02D00500 = 720p)
 *   0x010  the input channels, 0x28 apart (see below)
 *   0x1A4  interrupt status; bit 5 frame end (bits 0x2F are the ones the
 *          driver's handler takes as "frame done")
 *   0x1A8  interrupt enable (the kernel sets bit 5)
 *   0x1AC  write 1 to clear status
 *   0x840  [27:16] vertical total, [12:0] horizontal total
 *
 * The frame-end interrupt is not optional: flcd300-pip only writes a
 * plane's new framebuffer address from its handler, so without it the
 * GUI never reaches the registers.  Frames run at 60 Hz.
 *
 * Scanout scales, places and stacks the channels (see below), through
 * channels 0 / 1's colour pipeline (CSC, YUV adjust, Y gamma) when it
 * changes something, with the hardware cursor (0x700) on top; the
 * write-back (0x53C..0x568, below) copies a frame to memory at each frame
 * end, the vendor's way to mirror the HD picture on LCD210.  trace=on logs
 * every register write (-d unimp), for working out the rest of the plane
 * layout from a running firmware.
 *
 * NA51068 (NT98321 / NT98323, 0xFDA00000, SPI 10) has the same block as
 * "LCD310"; vtc=on models what its U-Boot boot logo (the SDK's
 * common/cmd_bootlogo.c) relies on.  The picture is what the video timing
 * controller sends: blank (black) while 0x800 bit 0 (the timing
 * generator's enable) is clear, at the active size of 0x808 [15:0] by
 * 0x810 [15:0] (CTRL2 / CTRL4: sync width << 16 | active).  0x004 is
 * then only the background plane's size.  Format 2 is RGB888 in 32 bits
 * (dev_get_color_format()), opaque, the top byte ignored.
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
#include "system/qtest.h"
#include "system/runstate.h"
#include "qemu/main-loop.h"
#include "qemu/rcu.h"
#include "qemu/thread.h"
#include "ui/console.h"
#include <math.h>

#define TYPE_NVT_LCD300 "nvt-lcd300"
OBJECT_DECLARE_SIMPLE_TYPE(NvtLcd300State, NVT_LCD300)

#define LCD_SIZE            0x10000
#define LCD_CTRL            0x000
#define LCD_OUT_SIZE        0x004
#define LCD_INT_STS         0x1A4
#define LCD_INT_EN          0x1A8
#define LCD_INT_CLR         0x1AC
#define LCD_VTC_CTRL        0x800
#define LCD_VTC_HTIMING     0x808
#define LCD_VTC_VTIMING     0x810

#define VTC_EN              (1u << 0)

#define CTRL_UPDATE         (1u << 31)
#define INT_FRAME_END       (1u << 5)

#define LCD_REFRESH_NS      (NANOSECONDS_PER_SECOND / 60)
#define LCD_DEFAULT_W       1280
#define LCD_DEFAULT_H       720
#define LCD_MAX_W           3840
#define LCD_MAX_H           2160

struct NvtLcd300State {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QemuConsole *con;
    QEMUTimer *vsync;
    uint32_t regs[LCD_SIZE / 4];
    uint32_t width, height;
    bool trace;
    bool wb_fmt_logged;
    bool vtc;
    bool nv21;                  /* YUV 4:2:0 chroma pairs Cr first */

    /*
     * async: a frame's write-back on the worker thread, from a copy of the
     * registers as the frame ended.  lock guards work, done, busy_work and
     * quit; the frame end is raised when the work is back.
     */
    bool async;
    uint32_t gen;               /* a reset forgets the work out */
    NvtLcd300State *work;       /* the frame queued, or NULL */
    NvtLcd300State *done;       /* and back from the worker */
    uint32_t work_gen;
    bool inflight, busy_work, quit, started;
    QemuThread worker;
    QemuMutex lock;
    QemuCond wake, idle;
    QEMUBH *bh;
    VMChangeStateEntry *vmse;
};

static uint32_t *reg(NvtLcd300State *s, hwaddr off)
{
    return &s->regs[off / 4];
}

static void nvt_lcd300_update_irq(NvtLcd300State *s)
{
    qemu_set_irq(s->irq, (*reg(s, LCD_INT_STS) & *reg(s, LCD_INT_EN)) != 0);
}

static void nvt_lcd300_write_back(NvtLcd300State *s);
static bool nvt_lcd300_wb_on(NvtLcd300State *s);

/* the frame end once its write-back is in memory */
static void nvt_lcd300_frame_end(NvtLcd300State *s)
{
    *reg(s, LCD_INT_STS) |= INT_FRAME_END;
    nvt_lcd300_update_irq(s);
}

/* the write-back back from the worker */
static void nvt_lcd300_work_back(void *opaque)
{
    NvtLcd300State *s = opaque, *v;
    uint32_t gen;

    qemu_mutex_lock(&s->lock);
    v = s->done;
    gen = s->work_gen;
    s->done = NULL;
    qemu_mutex_unlock(&s->lock);
    if (!v) {
        return;
    }
    g_free(v);
    if (gen == s->gen && s->inflight) {
        s->inflight = false;
        nvt_lcd300_frame_end(s);
    }
}

static void *nvt_lcd300_worker(void *opaque)
{
    NvtLcd300State *s = opaque, *v;

    rcu_register_thread();      /* it reads and writes guest memory */
    qemu_mutex_lock(&s->lock);
    for (;;) {
        while (!s->quit && !s->work) {
            qemu_cond_wait(&s->wake, &s->lock);
        }
        if (s->quit) {
            break;
        }
        v = s->work;
        s->work = NULL;
        s->busy_work = true;
        qemu_mutex_unlock(&s->lock);

        nvt_lcd300_write_back(v);

        qemu_mutex_lock(&s->lock);
        s->done = v;
        s->busy_work = false;
        qemu_cond_broadcast(&s->idle);
        qemu_bh_schedule(s->bh);
    }
    qemu_mutex_unlock(&s->lock);
    rcu_unregister_thread();
    return NULL;
}

/* wait for the worker's frame, then take it back */
static void nvt_lcd300_drain(NvtLcd300State *s)
{
    if (!s->started || qemu_thread_is_self(&s->worker)) {
        return;                 /* the worker's own DMA: it cannot wait */
    }
    qemu_mutex_lock(&s->lock);
    if (s->busy_work || s->work) {
        /*
         * without the big lock: the worker's DMA may reach an I/O region
         * (a guest's address), which takes it
         */
        qemu_mutex_unlock(&s->lock);
        bql_unlock();
        qemu_mutex_lock(&s->lock);
        while (s->busy_work || s->work) {
            qemu_cond_wait(&s->idle, &s->lock);
        }
        qemu_mutex_unlock(&s->lock);
        bql_lock();
    } else {
        qemu_mutex_unlock(&s->lock);
    }
    nvt_lcd300_work_back(s);
}

static void nvt_lcd300_vm_state(void *opaque, bool running, RunState state)
{
    if (!running) {
        nvt_lcd300_drain(opaque);   /* RAM and registers saved with it */
    }
}

static void nvt_lcd300_vsync(void *opaque)
{
    NvtLcd300State *s = opaque;

    timer_mod(s->vsync, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              LCD_REFRESH_NS);
    if (!s->started || !nvt_lcd300_wb_on(s)) {
        nvt_lcd300_write_back(s);       /* the frame that ends, to memory */
        *reg(s, LCD_CTRL) &= ~CTRL_UPDATE;
        nvt_lcd300_frame_end(s);
        return;
    }
    if (s->inflight) {
        return;                         /* the last frame is still out */
    }
    /* the registers as the frame ends: the worker writes it back */
    qemu_mutex_lock(&s->lock);
    s->work = g_memdup2(s, sizeof(*s));
    s->work_gen = s->gen;
    qemu_cond_signal(&s->wake);
    qemu_mutex_unlock(&s->lock);
    s->inflight = true;
    *reg(s, LCD_CTRL) &= ~CTRL_UPDATE;
    if (qtest_enabled()) {
        nvt_lcd300_drain(s);            /* a qtest's frame ends at its time */
    }
}

/*
 * The three input channels, 0x28 apart from 0x010 (dev_channel_cfg()): +0x00 /
 * +0x04 the buffer (luma / chroma for YUV), +0x08 the part shown ([27:16]
 * height, [11:0] width), +0x0C / +0x10 its byte offset in the luma / chroma
 * buffer, +0x14 / +0x18 the bytes skipped at each line end, +0x1C the size
 * after the channel's input scaler, +0x24 control: bit 31 enable, bit 30 the
 * byte order (the SDK's channel_t fmt_swap, "0: ARGB/CbYCrY format, 1:
 * RGBA/YCbrYCr format"; both vendors' flcd300 and the open driver leave it
 * clear), [3:0] the format.  0x1E4 + 4n: the channel's position on the desktop,
 * [27:16] y, [11:0] x.  0x190: the mixer, layer l (bottom first) shows channel
 * [2l+1:2l].  As the NVR firmware sets them: channel 0 is video, YUV 4:2:0 with
 * chroma in its own plane (format 9); channel 1 the GUI framebuffer, ARGB1555
 * (format 1); channel 2 the mouse cursor (format 5: 2 bits a pixel through the
 * palette; Sofia on NA51068 uses format 6, 4 bits).  The formats, as both
 * chips' vendor flcd300 maps the HDAL's: 0 RGB565, 1 ARGB1555, 2 RGB888, 3
 * ARGB8888, 4..7 1/2/4/8 bits a pixel through the palette (the lowest bits of a
 * byte first), 8 YUV422 packed (Cb Y0 Cr Y1, the HDAL's YUV422_ONE "UYVY"; Y0
 * Cb Y1 Cr with bit 30), 9 YUV420 with chroma in its own plane (pairs Cb
 * Cr, or Cr Cb with yuv420-nv21: the NA51068 / NA51103 machines' LCD300,
 * whose channel 0 shows HDAL's YUV420, NV21 on those chips -- the NT9832x
 * SDK's vendor_common.h -- with nothing in the driver to say so: the
 * vendors' flcd300 sets no order for format 9, and the pictures it shows
 * are the VPE's copies of the capture's, which the encoders read as CrCb).
 * Bit 30 also
 * turns ARGB8888 / RGB888 into RGBA (alpha in [7:0]) and ARGB1555 into RGBA5551
 * (alpha in bit 0).  The palette RAM: 256 RGB565 entries, two a word from
 * 0xF000 (even in [15:0]); reset leaves entries 0..7 white, yellow, cyan,
 * green, magenta, red, blue, black.  Colour key, 0x150 + 8n: [23:16] G, [7:0]
 * B, and at +4 bit 31 on, [7:0] R; a channel's pixels of that colour (to RGB565
 * precision) are transparent.
 *
 * The channels are scaled (nearest pixel) to their size on the desktop
 * (0x004), placed and stacked in mixer order; the desktop is then scaled
 * to the screen (the output scaler) when the timing generator's active
 * size differs.  Blending is on/off: ARGB pixels with alpha clear are
 * transparent, the rest opaque.
 */
#define LCD_CH_BASE(n)      (0x010 + 0x28 * (n))
#define LCD_CH_ADDR0        0x00
#define LCD_CH_ADDR1        0x04
#define LCD_CH_SIZE         0x08
#define LCD_CH_Y_XY         0x0C
#define LCD_CH_CBR_XY       0x10
#define LCD_CH_Y_OFS        0x14
#define LCD_CH_CBR_OFS      0x18
#define LCD_CH_SC_SIZE      0x1C
#define LCD_CH_CTRL         0x24
#define LCD_CH_XY(n)        (0x1E4 + 4 * (n))
#define LCD_MIXER           0x190
#define LCD_CHANNELS        3
#define LCD_DESK_MAX        4096

#define CH_EN               (1u << 31)
#define CH_FMT_SWAP         (1u << 30)
#define FMT_RGB565          0
#define FMT_ARGB1555        1
#define FMT_RGB888          2
#define FMT_ARGB8888        3
#define FMT_PAL1            4
#define FMT_PAL8            7
#define FMT_YUV422          8
#define FMT_YUV420SP        9
#define LCD_CKEY(n)         (0x150 + 8 * (n))
#define LCD_PALETTE         0xF000

static const uint16_t nvt_lcd300_pal_reset[8] = {
    0xFFFF, 0xFFE0, 0x07FF, 0x07E0, 0xF81F, 0xF800, 0x001F, 0x0000,
};

static uint8_t clamp8(int v)
{
    return v < 0 ? 0 : v > 255 ? 255 : v;
}

static uint32_t yuv2rgb(int y, int u, int v)
{
    int c = y - 16;

    u -= 128;
    v -= 128;
    return 0xFF000000 |
           clamp8((298 * c + 409 * v + 128) >> 8) << 16 |
           clamp8((298 * c - 100 * u - 208 * v + 128) >> 8) << 8 |
           clamp8((298 * c + 516 * u + 128) >> 8);
}

static uint32_t expand5(uint32_t v)
{
    return v << 3 | v >> 2;
}

static uint32_t rgb565_to_argb(uint16_t p)
{
    uint32_t g = (p >> 5) & 0x3F;

    return 0xFF000000 | expand5(p >> 11) << 16 | (g << 2 | g >> 4) << 8 |
           expand5(p & 0x1F);
}

/* BT.601 limited range, the inverse of yuv2rgb() */
static uint32_t rgb2yuv(uint32_t p)
{
    int r = (p >> 16) & 0xFF, g = (p >> 8) & 0xFF, b = p & 0xFF;

    return clamp8(((66 * r + 129 * g + 25 * b + 128) >> 8) + 16) << 16 |
           clamp8(((-38 * r - 74 * g + 112 * b + 128) >> 8) + 128) << 8 |
           clamp8(((112 * r - 94 * g - 18 * b + 128) >> 8) + 128);
}

/*
 * The colour pipeline of input channels 0 and 1 (the vendor flcd300's
 * per-plane blocks: fb0 video, fb1 GUI; channel 2 has none), as the
 * vendor's dev_construct() / tasklet and opennovatek's open_flcd300-drv
 * program it:
 *
 *   0x0B0 + 0x28n  CSC, RGB to YUV: +0 in_off0 | in_off1 << 16, +4 in_off2,
 *                  +8 out_off0 | out_off1 << 16, +0xC out_off2, +0x10..+0x20
 *                  c0..c8 two a word; rows Y, Cb, Cr, columns G, B, R, in
 *                  2048ths, on 12-bit samples (8-bit << 4); bypassed for the
 *                  YUV formats
 *   0x300 + 0x14n  YUV adjust: [0] brightness on, [1] contrast on, [2]
 *                  hue / saturation on, [5:4] contrast mode, [15:8]
 *                  brightness (signed), [23:16] contrast (128 unity); +4 /
 *                  +8 hue of the six colour sectors (signed degrees, a byte
 *                  each), +0xC / +0x10 their saturation (128 unity)
 *   0x340 + 0x14n  Y gamma: 16 segment start indexes (bytes), +0x10 16
 *                  two-bit splits (a segment has 1 << split points);
 *                  0x380 + 0x40n the 32 12-bit points, two a word; 0x368
 *                  bit n on
 *   0x204 + 0x18n  contrast enhancement, 0x600..0x6E0 sharpness: storage
 *   0x814..0x838   CSC, YUV to RGB, for the screen: as the channels' (rows
 *                  G, B, R), 0x838 the clips
 *
 * What a channel's pixels go through when its blocks change something
 * (APPROXIMATE: the hardware's arithmetic is not in the vendor's code;
 * the field layouts and the identity values are EXACT): an RGB pixel to
 * YUV by the channel's CSC (BT.601 when it is not programmed), then
 * brightness (+b on 8-bit Y), contrast (Y about 128 by c / 128; mode 1
 * only below 128, 2 only above), the Y gamma (the point at the end of
 * each sub-step, straight lines between), hue and saturation (the six
 * sectors centred on BT.601's red, yellow, green, cyan, blue, magenta,
 * interpolated between neighbours: a rotation of CbCr by the hue, a gain
 * of sat / 128), back to RGB by the screen's CSC (BT.601 when not
 * programmed).  A channel whose blocks change nothing (the reset state,
 * the vendor's defaults: the gamma curve the vendor loads rounds to
 * identity on 8-bit samples) keeps its exact pixels.  Contrast
 * enhancement and sharpness are not applied.
 */
#define LCD_CH_CSC(n)       (0x0B0 + 0x28 * (n))
#define LCD_YUVADJ(n)       (0x300 + 0x14 * (n))
#define LCD_GM_IDX(n)       (0x340 + 0x14 * (n))
#define LCD_GM_LUT(n)       (0x380 + 0x40 * (n))
#define LCD_GM_EN           0x368
#define LCD_VTC_CSC         0x814
#define LCD_VTC_CSC_EN      0x838
#define LCD_IQ_CHANNELS     2

typedef struct NvtLcd300Iq {
    bool on;                            /* anything to apply */
    bool huesat;
    bool csc;                           /* the channel's CSC programmed */
    uint8_t ylut[256];
    int hue[6], sat[6];
    int16_t c[15];                      /* in_off[3], out_off[3], c0..c8 */
} NvtLcd300Iq;

static int sext16(uint32_t v)
{
    return (int16_t)v;
}

/* nine coefficients and six offsets of a CSC block; false: all zero */
static bool nvt_lcd300_csc_load(NvtLcd300State *s, hwaddr b, int16_t *c)
{
    uint32_t w[9];
    bool any = false;
    int i;

    for (i = 0; i < 9; i++) {
        w[i] = *reg(s, b + 4 * i);
        any |= i >= 4 && w[i];
    }
    c[0] = sext16(w[0]);
    c[1] = sext16(w[0] >> 16);
    c[2] = sext16(w[1]);
    c[3] = sext16(w[2]);
    c[4] = sext16(w[2] >> 16);
    c[5] = sext16(w[3]);
    for (i = 0; i < 9; i++) {
        c[6 + i] = sext16(w[4 + i / 2] >> (i & 1 ? 16 : 0));
    }
    return any;
}

/* a CSC on 8-bit samples (a, b, c in the block's column order) */
static void nvt_lcd300_csc(const int16_t *k, int a, int b, int c, int *o)
{
    int in[3] = { a * 16 + k[0], b * 16 + k[1], c * 16 + k[2] }, i;

    for (i = 0; i < 3; i++) {
        int v = ((k[6 + 3 * i] * in[0] + k[7 + 3 * i] * in[1] +
                  k[8 + 3 * i] * in[2]) >> 11) + k[3 + i];

        o[i] = clamp8((v + 8) >> 4);
    }
}

/* one 12-bit Y through the gamma of channel n */
static int nvt_lcd300_gamma(NvtLcd300State *s, int n, int y)
{
    uint32_t split = *reg(s, LCD_GM_IDX(n) + 0x10);
    int seg = y >> 8, pts = 1 << ((split >> (2 * seg)) & 3);
    int idx = (*reg(s, LCD_GM_IDX(n) + (seg & ~3)) >> (8 * (seg & 3))) & 0xFF;
    int step = 256 / pts, sub = (y & 0xFF) / step, i = idx + sub;
    int x0 = (seg << 8) + sub * step, p0, p1;

    if (i > 31) {
        i = 31;
    }
    p1 = (*reg(s, LCD_GM_LUT(n) + (i / 2) * 4) >> (i & 1 ? 16 : 0)) & 0xFFF;
    p0 = i ? (*reg(s, LCD_GM_LUT(n) + ((i - 1) / 2) * 4) >>
              ((i - 1) & 1 ? 16 : 0)) & 0xFFF : 0;
    return p0 + (p1 - p0) * (y - x0) / step;
}

/* channel n's pipeline, for one frame */
static void nvt_lcd300_iq_load(NvtLcd300State *s, int n, NvtLcd300Iq *q)
{
    uint32_t ctl = *reg(s, LCD_YUVADJ(n));
    bool gamma = *reg(s, LCD_GM_EN) & (1u << n);
    int b = (int8_t)(ctl >> 8), c = (ctl >> 16) & 0xFF, mode = (ctl >> 4) & 3;
    int y, i;

    memset(q, 0, sizeof(*q));
    if (n >= LCD_IQ_CHANNELS) {
        return;
    }
    for (y = 0; y < 256; y++) {
        int v = y * 16;

        if (ctl & 1) {
            v += b * 16;
        }
        if ((ctl & 2) && (mode == 0 || (mode == 1 && v < 2048) ||
                          (mode == 2 && v > 2048))) {
            v = 2048 + (v - 2048) * c / 128;
        }
        v = v < 0 ? 0 : v > 4095 ? 4095 : v;
        if (gamma) {
            v = nvt_lcd300_gamma(s, n, v);
        }
        q->ylut[y] = clamp8((v + 8) >> 4);
        q->on |= q->ylut[y] != y;
    }
    if (ctl & 4) {
        for (i = 0; i < 6; i++) {
            q->hue[i] = (int8_t)(*reg(s, LCD_YUVADJ(n) + 4 + (i / 4) * 4) >>
                                 (8 * (i & 3)));
            q->sat[i] = (*reg(s, LCD_YUVADJ(n) + 0xC + (i / 4) * 4) >>
                         (8 * (i & 3))) & 0xFF;
            q->huesat |= q->hue[i] || q->sat[i] != 128;
        }
        q->on |= q->huesat;
    }
    q->csc = nvt_lcd300_csc_load(s, LCD_CH_CSC(n), q->c);
}

/* hue and saturation of one CbCr pair (APPROXIMATE, above) */
static void nvt_lcd300_huesat(const NvtLcd300Iq *q, int *u, int *v)
{
    double du = *u - 128, dv = *v - 128, a, t, h, g, r, cs, sn;
    int i, j;

    if (!du && !dv) {
        return;
    }
    a = atan2(dv, du) * 180 / M_PI - 109;   /* 0 at red, 60 a sector */
    a = fmod(a + 720, 360);
    i = (int)(a / 60) % 6;
    j = (i + 1) % 6;
    t = (a - 60 * i) / 60;
    h = (q->hue[i] * (1 - t) + q->hue[j] * t) * M_PI / 180;
    g = (q->sat[i] * (1 - t) + q->sat[j] * t) / 128;
    cs = cos(h);
    sn = sin(h);
    r = du;
    du = (r * cs - dv * sn) * g;
    dv = (r * sn + dv * cs) * g;
    *u = clamp8(lround(128 + du));
    *v = clamp8(lround(128 + dv));
}

/*
 * One source line of a channel, w pixels, line sy of the part shown: as
 * 32-bit ARGB (alpha 0: transparent) in out, and as Y << 16 | Cb << 8 |
 * Cr in yuv -- a YUV format's own samples, an RGB one's through BT.601.
 * Only the nx pixels xs[] (ascending) are made: the ones the desktop's
 * scaling takes (the rest of out / yuv is left as it was).  Without rgb
 * (the write-back, which takes yuv) out only tells transparent pixels
 * (0) from the others, unless the colour key needs their RGB; a
 * transparent pixel's yuv is not made.
 */
static void nvt_lcd300_fetch(NvtLcd300State *s, int n, uint32_t fmt,
                             uint32_t w, uint32_t sy, uint8_t *tmp,
                             uint8_t *ctmp, uint32_t *out, uint32_t *yuv,
                             const NvtLcd300Iq *iq, const int16_t *cout,
                             const uint32_t *xs, uint32_t nx, bool rgb)
{
    hwaddr base = LCD_CH_BASE(n);
    bool swap = *reg(s, base + LCD_CH_CTRL) & CH_FMT_SWAP;
    hwaddr a0 = *reg(s, base + LCD_CH_ADDR0) + *reg(s, base + LCD_CH_Y_XY);
    bool native = false;
    bool ckey = *reg(s, LCD_CKEY(n) + 4) & (1u << 31);
    uint32_t i;

    rgb |= ckey;

    switch (fmt) {
    case FMT_YUV420SP: {
        uint32_t ystride = w + *reg(s, base + LCD_CH_Y_OFS);
        /* a CbCr pair per two pixels, the last one whole for an odd w */
        uint32_t cstride = ROUND_UP(w, 2) + *reg(s, base + LCD_CH_CBR_OFS);
        hwaddr a1 = *reg(s, base + LCD_CH_ADDR1) +
                    *reg(s, base + LCD_CH_CBR_XY);

        address_space_read(&address_space_memory, a0 + (hwaddr)sy * ystride,
                           MEMTXATTRS_UNSPECIFIED, tmp, w);
        address_space_read(&address_space_memory,
                           a1 + (hwaddr)(sy / 2) * cstride,
                           MEMTXATTRS_UNSPECIFIED, ctmp, ROUND_UP(w, 2));
        for (i = 0; i < nx; i++) {
            uint32_t x = xs[i];
            /* the pair Cb Cr, or Cr Cb (yuv420-nv21) */
            uint8_t u = ctmp[s->nv21 ? x | 1 : x & ~1];
            uint8_t v = ctmp[s->nv21 ? x & ~1 : x | 1];

            out[x] = rgb ? yuv2rgb(tmp[x], u, v) : 0xFF000000;
            yuv[x] = tmp[x] << 16 | u << 8 | v;
        }
        native = true;
        break;
    }
    case FMT_YUV422: {          /* packed, U Y0 V Y1 (swapped: Y0 U Y1 V) */
        uint32_t stride = w * 2 + *reg(s, base + LCD_CH_Y_OFS);
        int yo = swap ? 0 : 1, co = swap ? 1 : 0;

        address_space_read(&address_space_memory, a0 + (hwaddr)sy * stride,
                           MEMTXATTRS_UNSPECIFIED, tmp, w * 2 + 2);
        for (i = 0; i < nx; i++) {
            uint32_t x = xs[i];
            uint8_t *p = tmp + (x & ~1) * 2;
            uint8_t y = p[yo + (x & 1) * 2], u = p[co], v = p[co + 2];

            out[x] = rgb ? yuv2rgb(y, u, v) : 0xFF000000;
            yuv[x] = y << 16 | u << 8 | v;
        }
        native = true;
        break;
    }
    case FMT_RGB888:
    case FMT_ARGB8888: {
        uint32_t stride = w * 4 + *reg(s, base + LCD_CH_Y_OFS);

        address_space_read(&address_space_memory, a0 + (hwaddr)sy * stride,
                           MEMTXATTRS_UNSPECIFIED, tmp, w * 4);
        for (i = 0; i < nx; i++) {
            uint32_t x = xs[i];
            uint32_t p = ldl_le_p(tmp + x * 4);

            if (swap) {                     /* RGBA: alpha in [7:0] */
                p = p >> 8 | p << 24;
            }
            out[x] = fmt == FMT_RGB888 ? 0xFF000000 | p :
                     (p >> 24) ? 0xFF000000 | p : 0;
        }
        break;
    }
    case FMT_PAL1 ... FMT_PAL8: {             /* palette indexes, LSBs first */
        uint32_t bits = 1u << (fmt - FMT_PAL1), per = 8 / bits;
        uint32_t stride = DIV_ROUND_UP(w * bits, 8) +
                          *reg(s, base + LCD_CH_Y_OFS);

        address_space_read(&address_space_memory, a0 + (hwaddr)sy * stride,
                           MEMTXATTRS_UNSPECIFIED, tmp,
                           DIV_ROUND_UP(w * bits, 8));
        for (i = 0; i < nx; i++) {
            uint32_t x = xs[i];
            uint32_t k = (tmp[x / per] >> (x % per * bits)) & ((1u << bits) - 1);
            uint32_t word = *reg(s, LCD_PALETTE + (k >> 1) * 4);

            out[x] = rgb565_to_argb(k & 1 ? word >> 16 : word & 0xFFFF);
        }
        break;
    }
    case FMT_ARGB1555:
    case FMT_RGB565: {
        uint32_t stride = w * 2 + *reg(s, base + LCD_CH_Y_OFS);

        address_space_read(&address_space_memory, a0 + (hwaddr)sy * stride,
                           MEMTXATTRS_UNSPECIFIED, tmp, w * 2);
        for (i = 0; i < nx; i++) {
            uint32_t x = xs[i];
            uint16_t p = lduw_le_p(tmp + x * 2);

            if (swap && fmt == FMT_ARGB1555) {  /* RGBA5551 */
                p = p >> 1 | (p & 1) << 15;
            }
            if (fmt == FMT_RGB565) {
                out[x] = rgb565_to_argb(p);
            } else {
                out[x] = !(p & 0x8000) ? 0 :
                         0xFF000000 | expand5((p >> 10) & 0x1F) << 16 |
                         expand5((p >> 5) & 0x1F) << 8 | expand5(p & 0x1F);
            }
        }
        break;
    }
    default:
        memset(out, 0, w * 4);
        break;
    }
    if (!native) {
        for (i = 0; i < nx; i++) {
            uint32_t x = xs[i];

            if (!out[x]) {
                continue;
            }
            if (iq && iq->on && iq->csc) {          /* the channel's CSC */
                int o[3], p = out[x];

                nvt_lcd300_csc(iq->c, (p >> 8) & 0xFF, p & 0xFF,
                               (p >> 16) & 0xFF, o);
                yuv[x] = o[0] << 16 | o[1] << 8 | o[2];
            } else {
                yuv[x] = rgb2yuv(out[x]);
            }
        }
    }
    if (iq && iq->on) {
        for (i = 0; i < nx; i++) {
            uint32_t x = xs[i];
            int y = iq->ylut[yuv[x] >> 16], u = (yuv[x] >> 8) & 0xFF;
            int v = yuv[x] & 0xFF;

            if (!out[x]) {
                continue;
            }
            if (iq->huesat) {
                nvt_lcd300_huesat(iq, &u, &v);
            }
            yuv[x] = y << 16 | u << 8 | v;
            if (rgb) {
                if (cout) {                         /* rows G, B, R */
                    int o[3];

                    nvt_lcd300_csc(cout, y, u, v, o);
                    out[x] = 0xFF000000 | o[2] << 16 | o[0] << 8 | o[1];
                } else {
                    out[x] = yuv2rgb(y, u, v);
                }
            }
        }
    }
    /* the colour key: those pixels transparent */
    if (ckey) {
        uint32_t key = (*reg(s, LCD_CKEY(n) + 4) & 0xFF) << 16 |
                       (*reg(s, LCD_CKEY(n)) & 0xFF0000) >> 8 |
                       (*reg(s, LCD_CKEY(n)) & 0xFF);

        for (i = 0; i < nx; i++) {
            uint32_t x = xs[i];

            if (out[x] && ((out[x] ^ key) & 0xF8FCF8) == 0) {
                out[x] = 0;
            }
        }
    }
}

/*
 * The desktop, a line at a time: each channel scaled (nearest pixel) to
 * its size on the desktop, at its place, stacked in mixer order.  Lines
 * are made as the screen or the write-back asks for them, each channel
 * keeping the source line it fetched last.
 */
typedef struct NvtLcd300Ch {
    int n;
    NvtLcd300Iq iq;
    uint32_t fmt, w, h, ow, oh, px, py;
    int64_t last;                       /* the source line in line / yuv */
    uint8_t *tmp, *ctmp;
    uint32_t *line, *yuv;
    /*
     * the desktop columns it covers that are asked for, each with its
     * source pixel (pdx[k] from psx[k], k < np), and those source pixels
     * once each (xs, nx): all a line needs fetched
     */
    uint32_t *pdx, *psx, *xs;
    uint32_t np, nx;
} NvtLcd300Ch;

typedef struct NvtLcd300Desk {
    NvtLcd300Ch ch[LCD_CHANNELS];       /* bottom first */
    int nch;
    uint32_t dw, dh;
    uint32_t bg_yuv;                    /* the background (0x008 / 0x00C) */
    bool cout_on;                       /* the screen's CSC programmed */
    int16_t cout[15];
    int64_t row;                        /* the desktop line in argb / yuv */
    uint32_t *argb, *yuv;
    uint32_t *cols, ncols;              /* the columns asked for */
    bool rgb;                           /* argb wanted (the screen) */
} NvtLcd300Desk;

/* the desktop's size: 0x004, or the screen's (w x h) without one */
static void nvt_lcd300_desk_init(NvtLcd300State *s, NvtLcd300Desk *d,
                                 uint32_t w, uint32_t h)
{
    uint32_t bg = *reg(s, LCD_OUT_SIZE), mix = *reg(s, LCD_MIXER);
    uint32_t bgy = *reg(s, 0x008), bgc = *reg(s, 0x00C);
    int l;

    memset(d, 0, sizeof(*d));
    d->dw = bg & 0xFFF;
    d->dh = (bg >> 16) & 0xFFF;
    if (!d->dw || !d->dh || d->dw > LCD_DESK_MAX || d->dh > LCD_DESK_MAX) {
        d->dw = w;
        d->dh = h;
    }
    /* 12-bit samples: Y [11:0], Cb [11:0] and Cr [27:16] */
    d->bg_yuv = ((bgy & 0xFFF) >> 4) << 16 | ((bgc & 0xFFF) >> 4) << 8 |
                ((bgc >> 16) & 0xFFF) >> 4;
    d->row = -1;
    d->cout_on = nvt_lcd300_csc_load(s, LCD_VTC_CSC, d->cout);
    d->argb = g_new0(uint32_t, d->dw);
    d->yuv = g_new0(uint32_t, d->dw);
    if ((mix & 0x3F) == 0) {
        mix = 0x24;                         /* never set: in channel order */
    }
    for (l = 0; l < LCD_CHANNELS; l++) {
        int n = (mix >> (2 * l)) & 3;
        hwaddr base = LCD_CH_BASE(n);
        uint32_t ctrl = *reg(s, base + LCD_CH_CTRL);
        uint32_t sz = *reg(s, base + LCD_CH_SIZE);
        uint32_t sc = *reg(s, base + LCD_CH_SC_SIZE);
        uint32_t xy = *reg(s, LCD_CH_XY(n));
        NvtLcd300Ch *c = &d->ch[d->nch];

        if (n >= LCD_CHANNELS || !(ctrl & CH_EN) ||
            !*reg(s, base + LCD_CH_ADDR0)) {
            continue;
        }
        c->n = n;
        c->fmt = ctrl & 0xF;
        c->w = sz & 0xFFF;
        c->h = (sz >> 16) & 0xFFF;
        c->ow = sc & 0xFFF;
        c->oh = (sc >> 16) & 0xFFF;
        c->px = xy & 0xFFF;
        c->py = (xy >> 16) & 0xFFF;
        if (!c->w || !c->h) {
            continue;
        }
        if (!c->ow || !c->oh) {
            c->ow = c->w;
            c->oh = c->h;
        }
        if (c->fmt > FMT_YUV420SP) {
            qemu_log_mask(LOG_UNIMP, "nvt-lcd300: channel %d format %u\n",
                          n, c->fmt);
            continue;
        }
        nvt_lcd300_iq_load(s, n, &c->iq);
        c->last = -1;
        c->tmp = g_malloc(c->w * 4 + 4);
        c->ctmp = g_malloc(c->w + 2);
        c->line = g_new0(uint32_t, c->w);
        c->yuv = g_new0(uint32_t, c->w);
        d->nch++;
    }
}

static void nvt_lcd300_desk_free(NvtLcd300Desk *d)
{
    int i;

    for (i = 0; i < d->nch; i++) {
        g_free(d->ch[i].tmp);
        g_free(d->ch[i].ctmp);
        g_free(d->ch[i].line);
        g_free(d->ch[i].yuv);
        g_free(d->ch[i].pdx);
        g_free(d->ch[i].psx);
        g_free(d->ch[i].xs);
    }
    g_free(d->argb);
    g_free(d->yuv);
    g_free(d->cols);
}

/*
 * The desktop columns the caller samples (n of them, ascending, each below
 * d->dw): only these are composed, and of each channel only the source
 * pixels they take are fetched.  Before any nvt_lcd300_desk_row().
 */
static void nvt_lcd300_desk_cols(NvtLcd300Desk *d, uint32_t *cols,
                                 uint32_t n)
{
    int i;
    uint32_t k;

    d->cols = cols;
    d->ncols = n;
    for (i = 0; i < d->nch; i++) {
        NvtLcd300Ch *c = &d->ch[i];

        c->pdx = g_new(uint32_t, n + 1);
        c->psx = g_new(uint32_t, n + 1);
        c->xs = g_new(uint32_t, n + 1);
        c->np = c->nx = 0;
        for (k = 0; k < n; k++) {
            uint32_t dx = cols[k], sx;

            if (dx < c->px || dx - c->px >= c->ow) {
                continue;
            }
            sx = (uint64_t)(dx - c->px) * c->w / c->ow;
            c->pdx[c->np] = dx;
            c->psx[c->np++] = sx;
            if (!c->nx || c->xs[c->nx - 1] != sx) {
                c->xs[c->nx++] = sx;
            }
        }
    }
}

/* the columns base + x * from / to for x < n, ascending, once each */
static uint32_t *nvt_lcd300_cols(uint32_t base, uint32_t from, uint32_t to,
                                 uint32_t n, uint32_t *count)
{
    uint32_t *cols = g_new(uint32_t, n + 1), x, k = 0;

    for (x = 0; x < n; x++) {
        uint32_t c = base + (uint64_t)x * from / to;

        if (!k || cols[k - 1] != c) {
            cols[k++] = c;
        }
    }
    *count = k;
    return cols;
}

/* desktop line dy into d->argb (0: background) and d->yuv */
static void nvt_lcd300_desk_row(NvtLcd300State *s, NvtLcd300Desk *d,
                                uint32_t dy)
{
    uint32_t k;
    int i;

    if (d->row == dy) {
        return;
    }
    d->row = dy;
    for (k = 0; k < d->ncols; k++) {
        d->argb[d->cols[k]] = 0;
        d->yuv[d->cols[k]] = d->bg_yuv;
    }
    for (i = 0; i < d->nch; i++) {
        NvtLcd300Ch *c = &d->ch[i];
        uint32_t sy;

        if (dy < c->py || dy - c->py >= c->oh || c->px >= d->dw) {
            continue;
        }
        sy = (uint64_t)(dy - c->py) * c->h / c->oh;
        if (c->last != sy) {
            nvt_lcd300_fetch(s, c->n, c->fmt, c->w, sy, c->tmp, c->ctmp,
                             c->line, c->yuv, &c->iq,
                             d->cout_on ? d->cout : NULL, c->xs, c->nx,
                             d->rgb);
            c->last = sy;
        }
        for (k = 0; k < c->np; k++) {
            uint32_t sx = c->psx[k];

            if (c->line[sx]) {
                d->argb[c->pdx[k]] = c->line[sx];
                d->yuv[c->pdx[k]] = c->yuv[sx];
            }
        }
    }
}

/*
 * The hardware cursor (the vendor flcd300's LCD300_IOC_SET_IOCURSOR, a
 * struct fb_cursor; the SDK's test_lcd_cur): one 64x64 image at 4 bits a
 * pixel over the screen, after the output scaler (the vendor scales the
 * position by SDO0's ratio), its colours YCbCr.
 *
 *   0x700         [11:0] x, [27:16] y of the image's top left (no hot
 *                 spot), bit 30 the monitor of a twin display, bit 31 on
 *   0x704 + 4k    colour k + 1 (k 0..14): Y [23:16], Cb [15:8], Cr [7:0]
 *   0xE000        the image, 64 lines of 32 bytes, byte n of a line
 *                 pixels 2n ([3:0]) and 2n + 1 ([7:4])
 *
 * EXACT from the vendor's code; pixel 0 transparent and 1..15 colours
 * 0x704..0x73C, and the low nibble first, INFERRED (the driver swaps the
 * nibbles of fb_cursor's image, whose first pixel is in the high one).
 * Not in the write-back (APPROXIMATE).
 */
#define LCD_CURSOR          0x700
#define LCD_CURSOR_COLOR    0x704
#define LCD_CURSOR_FONT     0xE000
#define CURSOR_EN           (1u << 31)
#define CURSOR_SIZE         64

static void nvt_lcd300_cursor(NvtLcd300State *s, uint32_t *dst,
                              uint32_t w, uint32_t h, uint32_t stride)
{
    uint32_t ctl = *reg(s, LCD_CURSOR), x0 = ctl & 0xFFF;
    uint32_t y0 = (ctl >> 16) & 0xFFF, x, y;

    if (!(ctl & CURSOR_EN)) {
        return;
    }
    for (y = 0; y < CURSOR_SIZE && y0 + y < h; y++) {
        uint32_t *d = (uint32_t *)((uint8_t *)dst + (y0 + y) * stride);

        for (x = 0; x < CURSOR_SIZE && x0 + x < w; x++) {
            uint32_t word = *reg(s, LCD_CURSOR_FONT + y * 32 + (x / 8) * 4);
            uint32_t k = (word >> (4 * (x & 7))) & 0xF, c;

            if (!k) {
                continue;
            }
            c = *reg(s, LCD_CURSOR_COLOR + 4 * (k - 1));
            d[x0 + x] = yuv2rgb((c >> 16) & 0xFF, (c >> 8) & 0xFF, c & 0xFF);
        }
    }
}

/* the screen: the desktop through the output scaler (nearest pixel) */
static void nvt_lcd300_scanout(NvtLcd300State *s, uint32_t *dst,
                               uint32_t w, uint32_t h, uint32_t stride)
{
    NvtLcd300Desk d;
    uint32_t x, y, ncols, *cols;

    if (s->vtc && !(*reg(s, LCD_VTC_CTRL) & VTC_EN)) {
        for (y = 0; y < h; y++) {           /* no timing: no picture */
            memset((uint8_t *)dst + y * stride, 0, w * 4);
        }
        return;
    }
    nvt_lcd300_desk_init(s, &d, w, h);
    d.rgb = true;
    cols = nvt_lcd300_cols(0, d.dw, w, w, &ncols);
    nvt_lcd300_desk_cols(&d, cols, ncols);
    for (y = 0; y < h; y++) {
        uint32_t *o = (uint32_t *)((uint8_t *)dst + y * stride);

        nvt_lcd300_desk_row(s, &d, (uint64_t)y * d.dh / h);
        for (x = 0; x < w; x++) {
            o[x] = 0xFF000000 | d.argb[(uint64_t)x * d.dw / w];
        }
    }
    nvt_lcd300_desk_free(&d);
    nvt_lcd300_cursor(s, dst, w, h, stride);
}

/*
 * Write-back (the NA51103 SDK's write_back_t, the vendor flcd300-drv's
 * dev_output_scaler1() / dev_setting_write_back() and the register writes
 * after them; NA51068's flcd300-pip writes the same block): the picture
 * written to memory once a frame, which the vendor shows on LCD210 (the
 * CVBS output) as a copy of the HD one.
 *
 *   0x53C  control: bit 0 on; bit 4 the source: 0 the second output
 *          scaler (SDO1), 1 the screen as the timing generator sends it
 *          (VTC); [12:8] the DMA FIFO threshold (the vendors write 16);
 *          the vendors' other bits (1 the scaler's mode, 2 / 3 the DMA
 *          channel, 13, [15:14]) change nothing here
 *   0x540  [12:0] x, [28:16] y: where the picture starts in the buffer
 *   0x544  [12:0] width, [28:16] height: the buffer (the "outer" size)
 *   0x548  the buffer (Y, or the packed picture); 0x550 the CbCr plane
 *   0x558  [1:0] the format (NA51103): 0 YUV 4:2:2 packed U Y0 V Y1 (as
 *          LCD210 reads it), 1 YUV 4:2:0, Y then the chroma pairs (Cb
 *          first, Cr with yuv420-nv21, as a video channel reads them), 2
 *          compressed (SCE, not written here).  NA51068's driver never
 *          writes it: 4:2:2.
 *   0x564 / 0x568  the Y / CbCr line offsets in 32-bit words (0: the
 *          buffer's width; NA51068 has neither)
 *
 * SDO1 scales the desktop (0x508 its size; with 0x500 bit 5, the crop at
 * 0x534 [12:0] x [28:16] width, 0x538 the same for y) to 0x51C ([12:0]
 * width, [28:16] height), nearest pixel as the screen; that picture goes
 * to (x, y) of the buffer.  The VTC source is the screen at the timing's
 * active size.  Only the picture is written: the buffer around it keeps
 * what it holds.  Colours: a YUV channel's own samples, RGB ones through
 * BT.601; the background is 0x008 / 0x00C.  Chroma is the even pixel's
 * (4:2:2) and the even line's (4:2:0).  The frame is in memory when the
 * frame-end interrupt (0x1A4 bit 5) comes; the write-back FIFO error
 * (bit 6) never does.  Nothing is written while the timing generator is
 * off (0x800 bit 0).
 */
#define LCD_SDO_BYPASS      0x500
#define LCD_SDO_SRC         0x508
#define LCD_SDO1_DST        0x51C
#define LCD_SDO1_CROP_X     0x534
#define LCD_SDO1_CROP_Y     0x538
#define LCD_WB_CTRL         0x53C
#define LCD_WB_XY           0x540
#define LCD_WB_SIZE         0x544
#define LCD_WB_ADDR         0x548
#define LCD_WB_CADDR        0x550
#define LCD_WB_FMT          0x558
#define LCD_WB_LOFS         0x564
#define LCD_WB_CLOFS        0x568

#define WB_EN               (1u << 0)
#define WB_FROM_VTC         (1u << 4)
#define SDO1_CROP_EN        (1u << 5)
#define WB_FMT_YUV422       0
#define WB_FMT_YUV420       1

/*
 * a frame's write-back would write something (a format not modelled
 * writes nothing: the frame ends in the timer, which logs it once)
 */
static bool nvt_lcd300_wb_on(NvtLcd300State *s)
{
    uint32_t size = *reg(s, LCD_WB_SIZE), fmt = *reg(s, LCD_WB_FMT) & 3;

    return (*reg(s, LCD_WB_CTRL) & WB_EN) &&
           (*reg(s, LCD_VTC_CTRL) & VTC_EN) && *reg(s, LCD_WB_ADDR) &&
           (size & 0x1FFF) && ((size >> 16) & 0x1FFF) &&
           (fmt == WB_FMT_YUV422 || fmt == WB_FMT_YUV420);
}

static void nvt_lcd300_write_back(NvtLcd300State *s)
{
    uint32_t ctrl = *reg(s, LCD_WB_CTRL), fmt = *reg(s, LCD_WB_FMT) & 3;
    uint32_t size = *reg(s, LCD_WB_SIZE), xy = *reg(s, LCD_WB_XY);
    uint32_t bw = size & 0x1FFF, bh = (size >> 16) & 0x1FFF;
    uint32_t lx = xy & 0x1FFF, ty = (xy >> 16) & 0x1FFF;
    uint32_t vw = *reg(s, LCD_VTC_HTIMING) & 0xFFFF;
    uint32_t vh = *reg(s, LCD_VTC_VTIMING) & 0xFFFF;
    uint32_t cx = 0, cy = 0, cw, ch, iw, ih, nw, nh, ystride, cstride, x, y;
    uint32_t ncols, *cols;
    g_autofree uint32_t *xm = NULL;
    hwaddr a = *reg(s, LCD_WB_ADDR), ca = *reg(s, LCD_WB_CADDR);
    g_autofree uint8_t *buf = NULL;
    NvtLcd300Desk d;

    if (!(ctrl & WB_EN) || !(*reg(s, LCD_VTC_CTRL) & VTC_EN) || !a ||
        !bw || !bh) {
        return;
    }
    if (fmt != WB_FMT_YUV422 && fmt != WB_FMT_YUV420) {
        if (!s->wb_fmt_logged) {
            qemu_log_mask(LOG_UNIMP, "nvt-lcd300: write-back format %u\n",
                          fmt);
            s->wb_fmt_logged = true;
        }
        return;
    }
    if (!vw || !vh) {
        vw = LCD_DEFAULT_W;
        vh = LCD_DEFAULT_H;
    }
    nvt_lcd300_desk_init(s, &d, vw, vh);
    cw = d.dw;
    ch = d.dh;
    if (ctrl & WB_FROM_VTC) {
        iw = vw;
        ih = vh;
    } else {
        iw = *reg(s, LCD_SDO1_DST) & 0x1FFF;
        ih = (*reg(s, LCD_SDO1_DST) >> 16) & 0x1FFF;
        if (*reg(s, LCD_SDO_BYPASS) & SDO1_CROP_EN) {
            uint32_t kx = *reg(s, LCD_SDO1_CROP_X);
            uint32_t ky = *reg(s, LCD_SDO1_CROP_Y);

            cx = MIN(kx & 0x1FFF, d.dw - 1);
            cy = MIN(ky & 0x1FFF, d.dh - 1);
            cw = MIN((kx >> 16) & 0x1FFF, d.dw - cx);
            ch = MIN((ky >> 16) & 0x1FFF, d.dh - cy);
            if (!cw || !ch) {
                cw = d.dw - cx;
                ch = d.dh - cy;
            }
        }
        if (!iw || !ih) {
            iw = bw > lx ? bw - lx : 0;
            ih = bh > ty ? bh - ty : 0;
        }
    }
    /* what fits in the buffer: the picture is cut, not scaled */
    nw = lx < bw ? MIN(iw, bw - lx) : 0;
    nh = ty < bh ? MIN(ih, bh - ty) : 0;
    ystride = *reg(s, LCD_WB_LOFS) * 4;
    cstride = *reg(s, LCD_WB_CLOFS) * 4;
    if (!ystride) {
        ystride = fmt == WB_FMT_YUV422 ? bw * 2 : bw;
    }
    if (!cstride) {
        cstride = bw;
    }
    if (fmt == WB_FMT_YUV420 && !ca) {
        ca = a + (hwaddr)ystride * bh;
    }
    cols = nvt_lcd300_cols(cx, cw, iw, nw, &ncols);
    nvt_lcd300_desk_cols(&d, cols, ncols);
    xm = g_new(uint32_t, nw + 1);
    for (x = 0; x < nw; x++) {
        xm[x] = cx + (uint64_t)x * cw / iw;
    }
    buf = g_malloc(nw * 2 + 4);
    for (y = 0; y < nh; y++) {
        uint32_t oy = ty + y;

        nvt_lcd300_desk_row(s, &d, cy + (uint64_t)y * ch / ih);
        if (fmt == WB_FMT_YUV422) {
            uint32_t pair = 0;

            for (x = 0; x < nw; x++) {
                uint32_t p = d.yuv[xm[x]];

                if (!((lx + x) & 1) || !x) {
                    pair = p;
                }
                buf[x * 2] = (lx + x) & 1 ? pair & 0xFF : (pair >> 8) & 0xFF;
                buf[x * 2 + 1] = p >> 16;
            }
            address_space_write(&address_space_memory,
                                a + (hwaddr)oy * ystride + lx * 2,
                                MEMTXATTRS_UNSPECIFIED, buf, nw * 2);
            continue;
        }
        for (x = 0; x < nw; x++) {
            uint32_t p = d.yuv[xm[x]];

            buf[x] = p >> 16;
        }
        address_space_write(&address_space_memory,
                            a + (hwaddr)oy * ystride + lx,
                            MEMTXATTRS_UNSPECIFIED, buf, nw);
        if (!(oy & 1)) {               /* CbCr: the even pixels' */
            g_autofree uint8_t *c = g_malloc(nw + 2);
            uint32_t n = 0;

            for (x = (lx & 1); x < nw; x += 2) {
                uint32_t p = d.yuv[xm[x]];

                /* Cb Cr, or Cr Cb (yuv420-nv21) */
                c[n++] = (p >> (s->nv21 ? 0 : 8)) & 0xFF;
                c[n++] = (p >> (s->nv21 ? 8 : 0)) & 0xFF;
            }
            address_space_write(&address_space_memory,
                                ca + (hwaddr)(oy / 2) * cstride +
                                ((lx + 1) & ~1u),
                                MEMTXATTRS_UNSPECIFIED, c, n);
        }
    }
    nvt_lcd300_desk_free(&d);
}

static void nvt_lcd300_gfx_update(void *opaque)
{
    NvtLcd300State *s = opaque;
    DisplaySurface *surface;
    uint32_t sz = *reg(s, LCD_OUT_SIZE);
    uint32_t w = sz & 0xFFF, h = (sz >> 16) & 0xFFF;

    /* the screen: the timing generator's active size when it has one */
    if (s->vtc || (*reg(s, LCD_VTC_CTRL) & VTC_EN)) {
        uint32_t vw = *reg(s, LCD_VTC_HTIMING) & 0xFFFF;
        uint32_t vh = *reg(s, LCD_VTC_VTIMING) & 0xFFFF;

        if (vw && vh) {
            w = vw;
            h = vh;
        }
    }

    if (!w || !h || w > LCD_MAX_W || h > LCD_MAX_H) {
        w = LCD_DEFAULT_W;
        h = LCD_DEFAULT_H;
    }
    if (w != s->width || h != s->height) {
        s->width = w;
        s->height = h;
        qemu_console_resize(s->con, w, h);
    }
    surface = qemu_console_surface(s->con);
    nvt_lcd300_scanout(s, (uint32_t *)surface_data(surface), w, h,
                       surface_stride(surface));
    dpy_gfx_update_full(s->con);
}

static const GraphicHwOps nvt_lcd300_gfx_ops = {
    .gfx_update = nvt_lcd300_gfx_update,
};

static uint64_t nvt_lcd300_read(void *opaque, hwaddr offset, unsigned size)
{
    NvtLcd300State *s = opaque;

    return *reg(s, offset & ~3);
}

static void nvt_lcd300_write(void *opaque, hwaddr offset, uint64_t value,
                             unsigned size)
{
    NvtLcd300State *s = opaque;
    uint32_t val = value;

    offset &= ~3;
    if (s->trace) {
        qemu_log_mask(LOG_UNIMP, "nvt-lcd300: 0x%04x <- 0x%08x\n",
                      (unsigned)offset, val);
    }
    switch (offset) {
    case LCD_INT_STS:
        return;                             /* read-only */
    case LCD_INT_CLR:
        *reg(s, LCD_INT_STS) &= ~val;
        nvt_lcd300_update_irq(s);
        return;
    }
    *reg(s, offset) = val;
    if (offset == LCD_INT_EN) {
        nvt_lcd300_update_irq(s);
    }
}

static const MemoryRegionOps nvt_lcd300_ops = {
    .read = nvt_lcd300_read,
    .write = nvt_lcd300_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void nvt_lcd300_reset(DeviceState *dev)
{
    NvtLcd300State *s = NVT_LCD300(dev);
    int i;

    nvt_lcd300_drain(s);
    s->gen++;
    s->inflight = false;
    memset(s->regs, 0, sizeof(s->regs));
    for (i = 0; i < ARRAY_SIZE(nvt_lcd300_pal_reset); i += 2) {
        *reg(s, LCD_PALETTE + i * 2) = nvt_lcd300_pal_reset[i] |
                                       nvt_lcd300_pal_reset[i + 1] << 16;
    }
    qemu_irq_lower(s->irq);
}

static void nvt_lcd300_realize(DeviceState *dev, Error **errp)
{
    NvtLcd300State *s = NVT_LCD300(dev);

    s->width = LCD_DEFAULT_W;
    s->height = LCD_DEFAULT_H;
    s->con = graphic_console_init(dev, 0, &nvt_lcd300_gfx_ops, s);
    qemu_console_resize(s->con, s->width, s->height);
    s->vsync = timer_new_ns(QEMU_CLOCK_VIRTUAL, nvt_lcd300_vsync, s);
    timer_mod(s->vsync, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              LCD_REFRESH_NS);
    if (s->async) {
        qemu_mutex_init(&s->lock);
        qemu_cond_init(&s->wake);
        qemu_cond_init(&s->idle);
        s->bh = qemu_bh_new(nvt_lcd300_work_back, s);
        qemu_thread_create(&s->worker, "nvt-lcd300", nvt_lcd300_worker, s,
                           QEMU_THREAD_JOINABLE);
        s->vmse = qemu_add_vm_change_state_handler(nvt_lcd300_vm_state, s);
        s->started = true;
    }
}

static void nvt_lcd300_init(Object *obj)
{
    NvtLcd300State *s = NVT_LCD300(obj);

    memory_region_init_io(&s->iomem, obj, &nvt_lcd300_ops, s,
                          TYPE_NVT_LCD300, LCD_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static const Property nvt_lcd300_properties[] = {
    DEFINE_PROP_BOOL("trace", NvtLcd300State, trace, false),
    DEFINE_PROP_BOOL("vtc", NvtLcd300State, vtc, false),
    DEFINE_PROP_BOOL("yuv420-nv21", NvtLcd300State, nv21, false),
    DEFINE_PROP_BOOL("async", NvtLcd300State, async, true),
};

static const VMStateDescription vmstate_nvt_lcd300 = {
    .name = TYPE_NVT_LCD300,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, NvtLcd300State, LCD_SIZE / 4),
        VMSTATE_TIMER_PTR(vsync, NvtLcd300State),
        VMSTATE_END_OF_LIST()
    },
};

static void nvt_lcd300_unrealize(DeviceState *dev)
{
    NvtLcd300State *s = NVT_LCD300(dev);

    timer_del(s->vsync);
    if (!s->started) {
        return;
    }
    nvt_lcd300_drain(s);
    qemu_mutex_lock(&s->lock);
    s->quit = true;
    qemu_cond_signal(&s->wake);
    qemu_mutex_unlock(&s->lock);
    bql_unlock();
    qemu_thread_join(&s->worker);
    bql_lock();
    g_free(s->work);
    g_free(s->done);
    s->work = s->done = NULL;
    qemu_del_vm_change_state_handler(s->vmse);
    qemu_bh_delete(s->bh);
    qemu_cond_destroy(&s->idle);
    qemu_cond_destroy(&s->wake);
    qemu_mutex_destroy(&s->lock);
    s->started = false;
}

static void nvt_lcd300_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = nvt_lcd300_realize;
    dc->unrealize = nvt_lcd300_unrealize;
    device_class_set_legacy_reset(dc, nvt_lcd300_reset);
    device_class_set_props(dc, nvt_lcd300_properties);
    dc->vmsd = &vmstate_nvt_lcd300;
}

static const TypeInfo nvt_lcd300_info = {
    .name           = TYPE_NVT_LCD300,
    .parent         = TYPE_SYS_BUS_DEVICE,
    .instance_size  = sizeof(NvtLcd300State),
    .instance_init  = nvt_lcd300_init,
    .class_init     = nvt_lcd300_class_init,
};

static void nvt_lcd300_register_types(void)
{
    type_register_static(&nvt_lcd300_info);
}

type_init(nvt_lcd300_register_types)
