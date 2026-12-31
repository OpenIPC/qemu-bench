/*
 * Fullhan FH885xV200 ISP, at the interface the vendor's isp.ko and
 * libispcore program: the front end ISPP (0xE8400000, IRQ 7) and the
 * pipeline ISPF with its back end ISPB (0xE8500000, IRQ 8).
 *
 * No pixel is processed: what the drivers see is the frame clock.
 *   - ISPP runs at the sensor's rate while ISPP+0x10 bit 0 and ISPP+0x48
 *     bit 0 are set (Isp_PkgEnable): frame start ISPP+0x08 bit 0 -- the VD
 *     the waitVD ioctl API_ISP_Run blocks in sleeps on -- then, half a frame
 *     later and well before the next start, frame end bit 11.  isp.ko resets
 *     the whole ISP on a start without the end before it, or an end that
 *     finds the next start already pending.  The measured input
 *     DetectPicSize reads -- ISPP+0x92C width, +0x930 width x height,
 *     +0x934 / +0x938 line and frame periods - 1 -- follow the picture size
 *     in ISPP+0x8C.
 *   - The ISPF and ISPB passes run when the kernel kicks them, writing
 *     bits 1:0 = 01 to ISPF+0x08 (front end) or ISPF+0x704 (back end).  A
 *     kick applies the pass's register list in DDR -- chunks of {bit 31 more
 *     follow, bits 30:24 a count, bits 23:0 a word index} and their words;
 *     the first rewrites the list pointer, ISPF+0x50 for the front end and
 *     ISPF+0x720 for the back end, which is how isp.ko tells the blocks of a
 *     frame apart -- then raises the pass's start (ISPF+0x0C / +0x708 bit
 *     0) and its end (bit 6).  With ISPF+0x4C = 1 the two are fused and a
 *     front-end kick runs both.  With ISPF+0x48 = 1 instead ("direct", a
 *     picture the VPU takes in one block: 2560 wide does) the front end is
 *     fed by the ISPP and is never kicked: its start and end follow each
 *     ISPP frame, and the kernel kicks the back end at its end.  The ISPB's start is the VPU's frame
 *     ("vpu-frame" to hw/misc/fh-v200-vpu.c): the back end streams the
 *     picture into it.
 *   - The frame is lit as the sensor ("sensor" link) exposed it, as on
 *     the window parts below: white's level is rows x gain x the scene's
 *     light, latched at the frame's start, then the back end's digital
 *     gain (ISPF+0x728, [15:0], 0x200 = 1.0) and white balance (ISPF+0x748
 *     [31:16] R, [15:0] Gr; +0x74C [31:16] Gb, [15:0] B) as the frame's
 *     back-end register list applied them, read at the back end's start.
 *     The statistics the vendor's AE and AWB run on are measured on the
 *     scene at that exposure, before the white balance, as the ISPB orders
 *     the blocks (the global statistics' setup at 0x738 to 0x744 sits
 *     between the digital gain and the white balance):
 *       - the AE's 3 x 3, the front end's, at the frame's start: nine
 *         sums at ISPF+0x9A00, then nine counts, before the digital gain,
 *         which isp.ko copies into its statistics at each ISPF end;
 *       - the luma histogram at ISPF+0x9800: 33 bins of 64 bits, the
 *         count in [21:0] and the sum in [63:30], 12-bit values over 32
 *         even bins and the last one the clipped;
 *       - the global statistics, DMAed at the back end's end to ISPF+0x744:
 *         four planes of 0x4000 bytes (R, Gr, Gb, B), each a row-major grid
 *         of {sum, count, max, min}, the grid's columns - 1 in ISPF+0x738
 *         [20:16] and rows - 1 in [28:24];
 *       - the AWB's blocks (ISPP+0x10 bit 11, which the stock tuning sets),
 *         DMAed likewise to ISPF+0x990: per block {R, G, B, count} as
 *         16-bit means in 12.4, row-major, columns - 1 in ISPF+0x974
 *         [31:27] and rows - 1 in [15:11].
 *     The back end's are measured at its end, after its digital gain,
 *     from what the frame's start latched, so a migration loses none.
 *     With the bit clear the library reads the front end's AWB blocks at
 *     ISPP+0x364 instead, which are not modelled.  Before the sensor
 *     reports an exposure the frame is a fixed mid level with the light's
 *     tint balanced out and the statistics read black; without a sensor
 *     linked, the frame is that fixed level and nothing is written.
 * Status registers are write-1-to-clear; each IRQ is up while its status
 * is non-zero.
 *
 * isp.ko reads the order of the events from when its handler sees them, and
 * resets the whole ISP when it is not the hardware's: a frame end that finds
 * the next start already pending ("Interrupt Responce Delayed" in
 * /proc/driver/isp), a start whose pass never ended ("Pipeline not
 * complished"), or a back end kicked while the VPU still has the last frame
 * ("Vpu Busy").  On the SoC the handler runs microseconds after each edge
 * and the VPU is done well inside a frame.  Here the guest can take longer
 * than the 20 ms between a frame's end and the next start -- its handler
 * can sit at an MMIO access while the host paints a frame -- and a timer
 * that fired late landed two events in one status read, or re-armed a pass
 * end that had not fired, losing it.  The ISP was reset about six times a
 * second and one frame in six reached the encoders.  So an event waits
 * until the guest has cleared the one before it in its status register,
 * and a frame starts only once the last one is over as the guest sees it:
 * the ISPP's end, the back-end kick that follows the front end, the back
 * end, and the VPU ("vpu-busy", hw/misc/fh-v200-vpu.c).  The sensor's clock
 * goes on; a frame comes late rather than out of order.  A guest that stops
 * answering altogether (STALL_NS) gets the plain sensor clock back.
 *
 * The reset handshakes (ISPP+0x130 bit 28, ISPF+0x94 bit 0)
 * always read done.
 *
 * FT-C203 ("ft-cause"; OpenIPC/qemu-bench#427) has one ISP interrupt, SPI
 * 7, and its isp.ko reads one combined cause word at ISPP+0x04 and writes
 * what it read back to acknowledge it: bit 16 the picture start (what the
 * "wait pic_start" ioctl sleeps on), bit 17 the VPU (its vpu_hook_interrupt;
 * that kernel has no vpu.ko and the VPU no line of its own, so the VPU's
 * interrupt comes in on "vpu-irq" and its rising edge sets the bit, as
 * does the end of a frame the VPU wrote in the window), bit 0
 * the frame end (its statistics path, which wakes the "wait pic_end" ioctl:
 * without it the stock application timed out there).  As on the other
 * machines a frame waits for the guest to take the last one's events, the
 * end among them, and a pause drops an end not yet posted.  Bit 1 is not
 * modelled, and no frame end is posted in ISPP+0x08, as nothing there takes
 * one.  Its isp.ko does not touch
 * ISPP+0x10 / +0x48 either: isp_driver_start_isp() writes 5 to ISPP+0x34
 * and then its control word to ISPP+0x100, and the pause writes 0 to
 * +0x100 and 4 to +0x34, so the frame clock runs while bit 0 of both is
 * set (the stock trace passes through 5 / 0 and 4 / 0 in its reset
 * recovery before 5 / 5).  isp_core_reset() sets ISPP+0x40 bit 1 and polls
 * ISPP+0x44 bit 1, which reads done.
 *
 * FH8626V200, the FT-C203 die ("window"; OpenIPC/firmware#3149), as the
 * open fh8626-camera driver (peterheinrich-zhaw/cleanFirmwarePoC, Linux
 * 6.18) drives it without the vendor modules: the VPU in the ISPP window
 * gives channel 0 straight to DDR, and the driver takes each frame on
 * cause bit 1, ISPF END.
 *   - ISPP+0x08 is the interrupt enable (write-only), bit 1 ISPF END; the
 *     driver writes 0 before it starts and 2 after.  Bits 0, 16 and 17
 *     keep FT-C203's behaviour above, unmasked: its isp.ko never writes
 *     the register.
 *   - isp_reset() sets ISPP+0x40 bit 0, then bit 1, each polled in +0x44.
 *   - Channel 0: enable ISPP+0x30 bit 20, its 0x38-byte block at 0xF00
 *     laid out as the VPU's at 0x1000 (output size +0x08 / +0x10, phase
 *     +0x14 / +0x20, step +0x2C / +0x34), the VI window +0x04 / +0x0C
 *     (W - 1, H - 1 in the low halves), Y and CbCr at 0x1350 / 0x1354,
 *     their strides at 0x1358 (Y low half, C high).  Addresses and
 *     strides are latched at the frame's start -- the driver points the
 *     channel at the next buffer from the ISPF END handler -- and the
 *     frame is painted as NV12 at its end, before bit 1 is posted, whether
 *     or not bit 1 is enabled.
 *   - The frame is lit as the sensor ("sensor" link) exposed it: white's
 *     level is rows x gain x the scene's light, through the white balance
 *     at ISPP+0x570 and +0x574, 16 bits a site of the Bayer square (for
 *     BGGR B, G, G, R from +0x570 bit 0), 0x200 = 1.0, all as they were at
 *     the frame's start (the exposure the sensor latched then).  The
 *     driver's AE and AWB run on the NV12 itself, so they close the loop
 *     on the scene; the vendor AE (FT-C203's) on the global statistics
 *     written to ISPP+0x4EC at the frame's end.  The frame clock is the
 *     sensor's.
 *
 * "trace" prints every guest write to stderr with the virtual time, which is
 * how a driver whose sources are not to hand shows the order it programs the
 * block in.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include <math.h>
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/irq.h"
#include "hw/i2c/image-sensor.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "hw/misc/hisi-scene.h"
#include "migration/vmstate.h"
#include "qapi/error.h"
#include "qom/object.h"
#include "system/address-spaces.h"
#include "fh-v200-pic.h"
#include "fh-v200-vpu.h"

#define TYPE_FH_V200_ISP "fh-v200-isp"
OBJECT_DECLARE_SIMPLE_TYPE(FhV200IspState, FH_V200_ISP)

#define WIN_SIZE        0x100000
#define ISPP_REGS       0x4000
#define ISPF_REGS       0xA000

#define P_CAUSE         0x004       /* FT-C203: the combined cause word */
#define P_STATUS        0x008
#define P_FT_RUN        0x034       /* FT-C203: 5 start, 4 pause */
#define P_FT_RST        0x040       /* FT-C203: bit 1 the core reset */
#define P_FT_RST_ACK    0x044       /* FT-C203: bit 1 it is done */
#define P_FT_CTRL       0x100       /* FT-C203: the control word, 0 paused */
#define P_WIN_VPU       0x030       /* window: bit 20 + c channel c on */
#define P_WIN_CHN       0xF00       /* window: channel 0's block */
#define P_WIN_BAYER     0x028       /* window: [4:3] the Bayer format */
#define P_WB_BG         0x570       /* window: WB of sites 0 and 1 */
#define P_WB_GR         0x574       /* window: WB of sites 2 and 3 */
#define P_WIN_Y         0x1350
#define P_WIN_C         0x1354
#define P_WIN_STRIDE    0x1358      /* Y [15:0], C [31:16] */
#define WIN_NCH         3           /* window: channels c at bit 20 + c */
/*
 * Channel 2 is RGB888 only (isp.ko's capability 0x20, VOMODE 5): one
 * plane of 32-bit pixels at 0x1368, its line stride in 0x136C [31:16]
 * (vpu_set_chn_addr / vpu_set_chn_stride), no chroma address -- what
 * FH8626V200's stock application gives its person detector.
 */
#define WIN_RGB_CHN     2
#define P_WIN_RGB_ADDR  0x1368
#define P_WIN_RGB_STRIDE 0x136C
#define WIN_CHN_STEP    0x38        /* their blocks, from P_WIN_CHN */
#define WIN_BUF_STEP    0xC         /* their buffers, from P_WIN_Y */
/*
 * window: a loop buffer's window, the addresses a channel is pointed at
 * when the VEU takes it in rows instead of from DDR (FT-C203's 1920x1080
 * main stream: Y at 0xA0000000, CbCr at 0xA01FE000; the Yoosee
 * firmware's 2304x1296 one at the same Y).  The DDR there is the
 * kernel's; the VPU's loop block ("loop-vpu") that is on for the window
 * maps it onto RAM of its own on "media-bus" (hw/misc/fh-v200-vpu.c), so
 * the channel is written through that bus and the block told.
 */
#define P_RUN           0x010
#define P_INPUT         0x048
#define P_PICSIZE       0x08C
#define P_RST_ACK       0x130
#define P_MEAS_W        0x92C
#define P_MEAS_WH       0x930
#define P_MEAS_HTS      0x934
#define P_MEAS_FRM      0x938

#define F_KICK          0x008
#define F_STATUS        0x00C
#define F_ENABLE        0x014
#define F_DIRECT        0x048
#define F_FUSED         0x04C
#define F_LIST_A        0x050
#define F_RST_ACK       0x094
#define B_KICK          0x704
#define B_STATUS        0x708
#define B_ENABLE        0x710
#define B_LIST          0x720

/* FH885xV200's ISPB: the look and its statistics (see the top) */
#define F_DGAIN         0x728
#define F_GSTAT_CFG     0x738
#define F_GSTAT_ADDR    0x744
#define F_WB_RG         0x748
#define F_WB_GB         0x74C
#define F_AWB_CFG       0x974
#define F_AWB_ADDR      0x990
#define F_DEHAZE_ADDR   0x100C
#define F_HIST          0x9800
#define F_AE3           0x9A00
#define P_AWB_SEL       0x010       /* bit 11: the ISPB's AWB blocks */
#define GSTAT_PLANE     0x4000
#define GSTAT_BYTES     (4 * GSTAT_PLANE)
#define AWB_BYTES       0x2000
#define HIST_BINS       33
/* the scene is measured on a grid of this many cells a side */
#define STAT_CELLS      48

#define ST_START        (1u << 0)
#define P_ST_END        (1u << 11)
#define F_ST_END        (1u << 6)
#define CAUSE_END       (1u << 0)
#define CAUSE_FEND      (1u << 1)   /* window: ISPF END */
#define CAUSE_START     (1u << 16)
#define CAUSE_VPU       (1u << 17)

#define PASS_START_NS   (100 * SCALE_US)
#define PASS_NS         (4 * SCALE_MS)
/* how soon an event that had to wait for the guest looks again */
#define RETRY_NS        (200 * SCALE_US)
/*
 * A frame held this long means the guest has stopped answering (its IRQ
 * off, the driver gone): the model goes back to the sensor's clock, as the
 * silicon would, until the guest has caught up with everything again.
 */
#define STALL_NS        (10 * NANOSECONDS_PER_SECOND)

struct FhV200IspState {
    SysBusDevice parent_obj;

    MemoryRegion ispp_mr, ispf_mr;
    MemoryRegion *media_bus;    /* "media-bus": what the VPU writes into */
    AddressSpace media_as, *as;
    Object *loop_vpu;           /* "loop-vpu": the loop window's blocks */
    qemu_irq irq_p, irq_f, vpu_frame;
    QEMUTimer frame_timer, end_timer;
    QEMUTimer f_start, f_end, b_start, b_end;
    uint32_t ispp[ISPP_REGS / 4];
    uint32_t ispf[ISPF_REGS / 4];
    bool running;
    bool vpu_busy;              /* the VPU has the last frame still */
    bool stalled;               /* the guest stopped answering: no holds */
    int64_t frame_due;          /* the sensor's clock, never re-based */
    int64_t held_since;         /* a frame start waiting on the guest */
    int64_t kick_due;           /* direct: the front end ended, no back-end
                                 * kick yet -- since when, else 0 */
    HisiSceneState *scene;
    bool vpu_irq;               /* FT-C203: the VPU's line, as last seen */
    bool vpu_cause;             /* FT-C203: its rising edge, not yet taken */
    bool end_cause;             /* FT-C203: a frame end, not yet taken */
    bool fend_cause;            /* window: ISPF END, not yet taken */
    uint32_t int_en;            /* window: ISPP+0x08 */
    bool win_on[WIN_NCH];       /* window: each channel, latched at start */
    uint32_t win_y[WIN_NCH], win_c[WIN_NCH];
    uint32_t win_ys[WIN_NCH], win_cs[WIN_NCH];  /* their strides, likewise */
    uint32_t win_frames;
    uint32_t expo_lines, expo_gain;     /* window: the sensor, last frame */
    /* window: what lights the frame under way, latched at its start */
    uint32_t look_lines, look_gain, look_light, look_r, look_b;
    uint32_t look_bg, look_gr;
    FhV200Pic win_pic[WIN_NCH];
    Object *sensor;

    uint32_t fps;
    bool ft_cause;
    bool window;
    bool trace;
};

static void isp_update(FhV200IspState *s)
{
    if (s->ft_cause) {
        qemu_set_irq(s->irq_p, (s->ispp[P_STATUS / 4] & ST_START) ||
                               s->vpu_cause || s->end_cause ||
                               s->fend_cause);
    } else {
        qemu_set_irq(s->irq_p, !!s->ispp[P_STATUS / 4]);
    }
    qemu_set_irq(s->irq_f,
                 !!(s->ispf[F_STATUS / 4] | s->ispf[B_STATUS / 4]));
}

static int64_t isp_now(void)
{
    return qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
}

static int64_t isp_period(FhV200IspState *s)
{
    int64_t ns = s->window ? image_sensor_frame_ns(s->sensor) : 0;

    return ns > 0 ? ns : NANOSECONDS_PER_SECOND / MAX(s->fps, 1);
}

static bool isp_on(FhV200IspState *s)
{
    if (s->ft_cause) {
        return (s->ispp[P_FT_RUN / 4] & 1) && (s->ispp[P_FT_CTRL / 4] & 1);
    }
    return (s->ispp[P_RUN / 4] & 1) && (s->ispp[P_INPUT / 4] & 1);
}

/* fire T again shortly when BUSY: the guest has not taken the last event */
static bool isp_hold(FhV200IspState *s, QEMUTimer *t, bool busy)
{
    if (busy && !s->stalled) {
        timer_mod(t, isp_now() + RETRY_NS);
    }
    return busy;
}

static bool isp_direct(FhV200IspState *s)
{
    return (s->ispf[F_DIRECT / 4] & 1) && s->ispf[F_FUSED / 4] != 1 &&
           (s->ispf[F_ENABLE / 4] & 1);
}

/* the last frame is not over, as the guest sees it: the ISPP, the back end
 * the kernel kicked and the VPU it hands the picture to */
static bool isp_frame_busy(FhV200IspState *s)
{
    if (timer_pending(&s->end_timer) || s->ispp[P_STATUS / 4] ||
        timer_pending(&s->b_start) || timer_pending(&s->b_end) ||
        s->ispf[B_STATUS / 4] || s->vpu_busy) {
        return true;
    }
    /* FT-C203: an end the guest has not taken yet, or two would be one */
    if (s->ft_cause && (s->end_cause || s->fend_cause)) {
        return true;
    }
    /*
     * isp.ko kicks the back end at the end of its front-end handler, which
     * cleared the status first; on the SoC that is microseconds, here the
     * handler can sit at an MMIO access while the host paints a frame.
     */
    if (s->kick_due) {
        return true;
    }
    return isp_direct(s) && (timer_pending(&s->f_start) ||
                             timer_pending(&s->f_end) ||
                             s->ispf[F_STATUS / 4]);
}

/* the picture the sensor delivers: ISPP+0x8C, (W - 1) | (H - 1) << 16 */
static void isp_size(FhV200IspState *s, uint32_t *w, uint32_t *h)
{
    uint32_t v = s->ispp[P_PICSIZE / 4];

    *w = v ? extract32(v, 0, 16) + 1 : 2560;
    *h = v ? extract32(v, 16, 16) + 1 : 1440;
}

static void isp_measure(FhV200IspState *s)
{
    uint32_t w, h, hts, vts;

    isp_size(s, &w, &h);
    hts = w + w / 8;
    vts = h + 16;
    s->ispp[P_MEAS_W / 4] = w;
    s->ispp[P_MEAS_WH / 4] = w * h;
    s->ispp[P_MEAS_HTS / 4] = hts - 1;
    s->ispp[P_MEAS_FRM / 4] = hts * vts - 1;
}

/*
 * window: at a frame's start, channel 0's buffer and strides, and what
 * lights the frame -- the exposure the sensor latched for it (on a part
 * without frame timing, what it said during the frame before, when the
 * write landed), the scene's light and the white balance in the ISP.
 * Kept as the frame's own, so the picture painted at its end (and a
 * migration in between) does not take later values.
 */
static void isp_expose(FhV200IspState *s, double tint[3])
{
    ImageSensorExposure e = { 0 };

    hisi_scene_frame_begin(s->scene);
    s->look_light = hisi_scene_light(s->scene, tint);
    s->look_r = lround(tint[0] * 1000);
    s->look_b = lround(tint[2] * 1000);
    if (image_sensor_frame_start(s->sensor)) {
        image_sensor_exposure(s->sensor, &e);
        s->look_lines = e.lines;
        s->look_gain = e.gain;
    } else {
        image_sensor_exposure(s->sensor, &e);
        s->look_lines = s->expo_lines ?: e.lines;
        s->look_gain = s->expo_lines ? s->expo_gain : e.gain;
    }
    s->expo_lines = e.lines;
    s->expo_gain = e.gain;
}

static void isp_window_start(FhV200IspState *s)
{
    double tint[3];
    int c;

    for (c = 0; c < WIN_NCH; c++) {
        const uint32_t *B = &s->ispp[(P_WIN_Y + c * WIN_BUF_STEP) / 4];
        uint32_t stride = B[(P_WIN_STRIDE - P_WIN_Y) / 4];

        s->win_on[c] = s->ispp[P_WIN_VPU / 4] & (1u << (20 + c));
        if (c == WIN_RGB_CHN) {
            s->win_y[c] = s->ispp[P_WIN_RGB_ADDR / 4];
            s->win_c[c] = 0;
            s->win_ys[c] = extract32(s->ispp[P_WIN_RGB_STRIDE / 4], 16, 16);
            s->win_cs[c] = 0;
            continue;
        }
        s->win_y[c] = B[0];
        s->win_c[c] = B[(P_WIN_C - P_WIN_Y) / 4];
        s->win_ys[c] = extract32(stride, 0, 16);
        s->win_cs[c] = extract32(stride, 16, 16);
    }
    if (!s->scene) {
        return;
    }
    isp_expose(s, tint);
    s->look_bg = s->ispp[P_WB_BG / 4];
    s->look_gr = s->ispp[P_WB_GR / 4];
}

/* window: the frame's look, as latched at its start, to the scene */
static void isp_window_stats(FhV200IspState *s, double level,
                             const double tint[3]);

/* the 2 x 2 site of R, Gr, Gb and B, by the Bayer format in ISPP+0x28 */
static const uint8_t *isp_window_sites(FhV200IspState *s)
{
    static const uint8_t site[4][4] = {
        { 0, 1, 2, 3 }, { 1, 0, 3, 2 }, { 3, 2, 1, 0 }, { 2, 3, 0, 1 },
    };

    return site[extract32(s->ispp[P_WIN_BAYER / 4], 3, 2)];
}

static void isp_window_look(FhV200IspState *s)
{
    double tint[3] = { s->look_r / 1000.0, 1.0, s->look_b / 1000.0 };
    const uint8_t *site = isp_window_sites(s);
    const uint32_t wb[4] = { extract32(s->look_bg, 0, 16),
                             extract32(s->look_bg, 16, 16),
                             extract32(s->look_gr, 0, 16),
                             extract32(s->look_gr, 16, 16) };
    double g[3] = { wb[site[0]], wb[site[1]], wb[site[3]] };
    double level = 32768;
    int c;

    for (c = 0; c < 3; c++) {
        g[c] = g[c] ? g[c] / 0x200 : 1.0;
    }
    if (s->look_lines) {
        level = (double)s->look_lines * (s->look_gain ?: 1024) / 1024 *
                s->look_light;
    }
    hisi_scene_set_frame_gains(s->scene, level, tint, g);
    isp_window_stats(s, level, tint);
}

/*
 * window: the global statistics, DMAed at the frame's end to the address
 * in ISPP+0x4EC (FT-C203's ispp_set_stat_addr(): +0x2030 into each
 * 0x60C8-byte stat buffer): a plane of 0x1000 bytes for each site of the
 * 2 x 2 Bayer square, 16 x 16 windows of {sum, cnt, max, min} each (the
 * vendor's isp_core_get_globe_stat() makes the SDK's GLOBE_STAT of them),
 * raw 10-bit before the white balance, as measured on an FH8626V200
 * (OpenIPC/openfullhan#14); here on the scene at the exposure the frame is
 * lit with.
 * The vendor AE runs on these; with nothing there it saw black and
 * opened up to the slowest shutter it has.
 */
#define P_GLB_ADDR      0x4EC
#define GLB_N           16
#define GLB_CNT         256     /* pixels of a channel in a window */
#define GLB_PLANE       0x1000

static void isp_window_stats(FhV200IspState *s, double level,
                             const double tint[3])
{
    const uint32_t a = s->ispp[P_GLB_ADDR / 4];
    const uint8_t *site = isp_window_sites(s);
    const float *refl;
    uint32_t *out;
    int i, c;

    if (!a || !s->scene ||
        !fh_v200_is_ram(&address_space_memory, a, GLB_N * GLB_N * 64)) {
        return;
    }
    refl = hisi_scene_grid(s->scene, GLB_N, GLB_N);
    out = g_new(uint32_t, GLB_N * GLB_N * 16);
    for (i = 0; i < GLB_N * GLB_N; i++) {
        for (c = 0; c < 4; c++) {
            const int k = c == 0 ? 0 : c == 3 ? 2 : 1;     /* R, G, G, B */
            /* before the white balance: the raw Bayer channel */
            double v = refl[i * 3 + k] * tint[k] * level / 16;
            uint32_t raw = (uint32_t)MIN(MAX(v, 0), 4095) >> 2;
            uint32_t *w = &out[site[c] * GLB_PLANE / 4 + i * 4];

            w[0] = cpu_to_le32(raw * GLB_CNT);
            w[1] = cpu_to_le32(GLB_CNT);
            w[2] = cpu_to_le32(raw);
            w[3] = cpu_to_le32(raw);
        }
    }
    dma_memory_write(&address_space_memory, a, out,
                     GLB_N * GLB_N * 64, MEMTXATTRS_UNSPECIFIED);
    g_free(out);
}

/*
 * FH885xV200: one cell's raw Bayer values, R, Gr, Gb, B, 12-bit, before the
 * white balance: clipped at the sensor's full scale, then times the digital
 * gain `dg` and clipped again
 */
static void isp_cell_raw(const float *rgb, const double tint[3],
                         double level, double dg, double raw[4])
{
    int c;

    for (c = 0; c < 4; c++) {
        const int k = c == 0 ? 0 : c == 3 ? 2 : 1;
        double v = MIN(rgb[k] * tint[k] * level / 16, 4095);

        raw[c] = MIN(MAX(v * dg, 0), 4095);
    }
}

/* each channel's mean, maximum and minimum over cells [x0, x1) x [y0, y1) */
static void isp_cells_raw(const float *refl, int x0, int x1, int y0, int y1,
                          const double tint[3], double level, double dg,
                          double mean[4], double max[4], double min[4])
{
    int x, y, c, n = 0;

    for (c = 0; c < 4; c++) {
        mean[c] = 0;
        max[c] = 0;
        min[c] = 4095;
    }
    x1 = MAX(x1, x0 + 1);
    y1 = MAX(y1, y0 + 1);
    for (y = y0; y < y1; y++) {
        for (x = x0; x < x1; x++) {
            double r[4];

            isp_cell_raw(&refl[(y * STAT_CELLS + x) * 3], tint, level, dg, r);
            for (c = 0; c < 4; c++) {
                mean[c] += r[c];
                max[c] = MAX(max[c], r[c]);
                min[c] = MIN(min[c], r[c]);
            }
            n++;
        }
    }
    for (c = 0; c < 4; c++) {
        mean[c] /= n;
    }
}

/* a grid's extent along one axis, as columns or rows - 1 in its setup */
static int isp_grid_n(uint32_t v, int shift)
{
    return extract32(v, shift, 5) + 1;
}

/*
 * FH885xV200: white's raw level for the frame under way, from what was
 * latched at its start (the look_* fields, migrated), and the light's
 * tint; 0 when the sensor said no exposure
 */
static double isp_v200_level(FhV200IspState *s, double tint[3])
{
    tint[0] = s->look_r / 1000.0;
    tint[1] = 1.0;
    tint[2] = s->look_b / 1000.0;
    if (!s->sensor || !s->look_lines) {
        return 0;
    }
    return (double)s->look_lines * (s->look_gain ?: 1024) / 1024 *
           s->look_light;
}

/* the ISPB's digital gain, 1.0 = none, as its register list left it */
static double isp_v200_dgain(FhV200IspState *s)
{
    const double dg = extract32(s->ispf[F_DGAIN / 4], 0, 16);

    return dg ? dg / 0x200 : 1.0;
}

/*
 * FH885xV200: the picture the VPU paints, with the back end's digital gain
 * and white balance as this frame's register list applied them -- set at
 * the back end's start, before the VPU is told to take the frame
 */
static void isp_v200_paint(FhV200IspState *s)
{
    const uint32_t rg = s->ispf[F_WB_RG / 4], gb = s->ispf[F_WB_GB / 4];
    double tint[3], wb[3], g[3], level, dg;
    int c;

    if (!s->scene || !s->sensor) {
        return;
    }
    level = isp_v200_level(s, tint);
    if (!level) {
        /* not exposing yet: balanced, as without a sensor */
        hisi_scene_set_frame(s->scene, 32768, tint,
                             tint[0] > 0 ? tint[1] / tint[0] : 1,
                             tint[2] > 0 ? tint[1] / tint[2] : 1);
        return;
    }
    dg = isp_v200_dgain(s);
    wb[0] = extract32(rg, 16, 16);
    wb[1] = (extract32(rg, 0, 16) + extract32(gb, 16, 16)) / 2.0;
    wb[2] = extract32(gb, 0, 16);
    for (c = 0; c < 3; c++) {
        g[c] = (wb[c] ? wb[c] / 0x200 : 1.0) * dg;
    }
    hisi_scene_set_frame_gains(s->scene, level, tint, g);
}

/*
 * FH885xV200, at the frame's start: what lights it, latched, and the
 * front end's AE 3 x 3, which isp.ko copies at the front end's end -- on
 * the luma (the four sites' mean), before the back end's digital gain.  An
 * unexposed frame reads zero, not the last frame's.  False without a
 * sensor, which leaves the frame to the fixed look below.
 */
static bool isp_v200_start(FhV200IspState *s)
{
    double tint[3], level, mean[4], mx[4], mn[4];
    uint32_t w, h, *ae = &s->ispf[F_AE3 / 4];
    const float *refl;
    int i;

    if (!s->sensor) {
        return false;
    }
    isp_expose(s, tint);
    isp_v200_paint(s);
    level = isp_v200_level(s, tint);
    if (!level) {
        memset(ae, 0, 18 * sizeof(*ae));
        return true;
    }
    isp_size(s, &w, &h);
    refl = hisi_scene_grid(s->scene, STAT_CELLS, STAT_CELLS);
    for (i = 0; i < 9; i++) {
        const int x = i % 3, y = i / 3;
        const double n = (double)w * h / 4 / 9;

        isp_cells_raw(refl, x * STAT_CELLS / 3, (x + 1) * STAT_CELLS / 3,
                      y * STAT_CELLS / 3, (y + 1) * STAT_CELLS / 3,
                      tint, level, 1.0, mean, mx, mn);
        ae[i] = lround((mean[0] + mean[1] + mean[2] + mean[3]) / 4 * n);
        ae[9 + i] = lround(n);
    }
    return true;
}

/*
 * FH885xV200, at the back end's end: the back end's statistics of the frame
 * it ran, on its digital gain and grids as its register list left them --
 * the histogram into its registers, the global statistics and the AWB's
 * blocks into the buffers isp.ko has pointed it at -- all before the end
 * interrupt that has isp.ko read them.  Measured here from what the
 * frame's start latched, so nothing pending is lost across a migration.
 * An unexposed frame measures black.
 */
static void isp_v200_stats_out(FhV200IspState *s)
{
    const uint32_t ga = s->ispf[F_GSTAT_ADDR / 4];
    const uint32_t aa = s->ispf[F_AWB_ADDR / 4];
    const bool awb_on = s->ispp[P_AWB_SEL / 4] & (1u << 11);
    uint64_t hc[HIST_BINS] = { 0 }, hs[HIST_BINS] = { 0 };
    double tint[3], level, dg, px, mean[4], mx[4], mn[4];
    g_autofree uint8_t *gstat = NULL, *awb = NULL;
    const float *refl = NULL;
    uint32_t w, h, *gs;
    int nc, nr, i, j, c;

    if (!s->sensor || s->window) {
        return;
    }
    level = isp_v200_level(s, tint);
    dg = isp_v200_dgain(s);
    isp_size(s, &w, &h);
    px = (double)w * h;
    if (level && s->scene) {
        refl = hisi_scene_grid(s->scene, STAT_CELLS, STAT_CELLS);
    }

    /* the histogram: 32 even bins of the 12-bit luma, the last the clipped */
    for (i = 0; refl && i < STAT_CELLS * STAT_CELLS; i++) {
        double r[4], y;
        int bin;

        isp_cell_raw(&refl[i * 3], tint, level, dg, r);
        y = (r[0] + r[1] + r[2] + r[3]) / 4;
        bin = y >= 4095 ? HIST_BINS - 1 : (int)(y * (HIST_BINS - 1) / 4096);
        hc[bin]++;
        hs[bin] += lround(y);
    }
    for (i = 0; i < HIST_BINS; i++) {
        /*
         * Each cell stands for its share of the picture's pixels.  A count
         * past the field's 22 bits is capped, and its sum with it, so the
         * two still describe the same pixels.
         */
        const double k = px / (STAT_CELLS * STAT_CELLS);
        const double n = hc[i] * k, cap = MIN(n, 0x3FFFFF);
        const double sum = n > 0 ? hs[i] * k * cap / n : 0;
        uint64_t v = (uint64_t)llround(cap) | (uint64_t)llround(sum) << 30;

        s->ispf[F_HIST / 4 + 2 * i] = (uint32_t)v;
        s->ispf[F_HIST / 4 + 2 * i + 1] = v >> 32;
    }

    /* the global statistics: four planes of {sum, count, max, min} */
    gstat = g_malloc0(GSTAT_BYTES);
    gs = (uint32_t *)gstat;
    nc = isp_grid_n(s->ispf[F_GSTAT_CFG / 4], 16);
    nr = isp_grid_n(s->ispf[F_GSTAT_CFG / 4], 24);
    for (j = 0; refl && j < nr; j++) {
        for (i = 0; i < nc && (j * nc + i) * 16 < GSTAT_PLANE; i++) {
            const uint32_t n = MAX(lround(px / 4 / (nc * nr)), 1);

            isp_cells_raw(refl, i * STAT_CELLS / nc, (i + 1) * STAT_CELLS / nc,
                          j * STAT_CELLS / nr, (j + 1) * STAT_CELLS / nr,
                          tint, level, dg, mean, mx, mn);
            for (c = 0; c < 4; c++) {
                uint32_t *e = &gs[(c * GSTAT_PLANE + (j * nc + i) * 16) / 4];

                e[0] = cpu_to_le32(lround(mean[c] * n));
                e[1] = cpu_to_le32(n);
                e[2] = cpu_to_le32(lround(mx[c]));
                e[3] = cpu_to_le32(lround(mn[c]));
            }
        }
    }
    if (ga && fh_v200_is_ram(&address_space_memory, ga, GSTAT_BYTES)) {
        dma_memory_write(&address_space_memory, ga, gstat, GSTAT_BYTES,
                         MEMTXATTRS_UNSPECIFIED);
    }

    /* the AWB's blocks: {R, G, B, count}, 16-bit means in 12.4 */
    if (!awb_on || !aa || !fh_v200_is_ram(&address_space_memory, aa,
                                          AWB_BYTES)) {
        return;
    }
    awb = g_malloc0(AWB_BYTES);
    nc = isp_grid_n(s->ispf[F_AWB_CFG / 4], 27);
    nr = isp_grid_n(s->ispf[F_AWB_CFG / 4], 11);
    for (j = 0; refl && j < nr; j++) {
        for (i = 0; i < nc && (j * nc + i) * 8 < AWB_BYTES; i++) {
            uint16_t *e = (uint16_t *)&awb[(j * nc + i) * 8];

            isp_cells_raw(refl, i * STAT_CELLS / nc, (i + 1) * STAT_CELLS / nc,
                          j * STAT_CELLS / nr, (j + 1) * STAT_CELLS / nr,
                          tint, level, dg, mean, mx, mn);
            e[0] = cpu_to_le16(MIN(lround(mean[0] * 16), 0xFFFF));
            e[1] = cpu_to_le16(MIN(lround((mean[1] + mean[2]) * 8), 0xFFFF));
            e[2] = cpu_to_le16(MIN(lround(mean[3] * 16), 0xFFFF));
            e[3] = cpu_to_le16(MIN(lround(px / 4 / (nc * nr)), 0xFFFF));
        }
    }
    dma_memory_write(&address_space_memory, aa, awb, AWB_BYTES,
                     MEMTXATTRS_UNSPECIFIED);
}

/*
 * window: whether a channel's buffer is in a loop block's window (1), in
 * one too large to model (-1), or neither (0)
 */
static int isp_window_loop(FhV200IspState *s, uint32_t a)
{
    return s->loop_vpu ? fh_v200_vpu_loop_window(s->loop_vpu, a) : 0;
}

/*
 * window: each channel's frame to the buffer latched at its start, as
 * NV12.  The VPU writes whether or not its interrupt is enabled.  A
 * channel pointed at the loop window is the loop buffer's to hand the VEU:
 * it is written through "media-bus", where the window is RAM of its own
 * (the CPU's DDR there is the kernel's), and the VPU's loop block
 * ("loop-vpu") is told its rows are written, once they are; without a
 * media bus it is not written.
 */
static void isp_window_paint(FhV200IspState *s)
{
    bool looked = false;
    int c;

    for (c = 0; c < WIN_NCH; c++) {
        const uint32_t *R = &s->ispp[(P_WIN_CHN + c * WIN_CHN_STEP) / 4];
        uint32_t geom[FH_PIC_GEOM] = {
            [FH_PIC_VISIZE] = extract32(R[0x04 / 4], 0, 12) |
                              extract32(R[0x0C / 4], 0, 12) << 16,
            [FH_PIC_PHX] = R[0x14 / 4], [FH_PIC_PHY] = R[0x20 / 4],
            [FH_PIC_STX] = R[0x2C / 4], [FH_PIC_STY] = R[0x34 / 4],
        };
        int w = (extract32(R[0x08 / 4], 0, 12) + 1) & ~1;
        int h = (extract32(R[0x10 / 4], 0, 12) + 1) & ~1;
        FhV200Pic *p;

        if (!s->win_on[c] || !s->win_y[c] || w < 2 || h < 2) {
            continue;
        }
        if (c == WIN_RGB_CHN) {
            /* the detector's plane: never the loop buffer's */
            if (isp_window_loop(s, s->win_y[c])) {
                continue;
            }
            if (s->scene && !looked) {
                isp_window_look(s);
                looked = true;
            }
            p = fh_v200_pic_update(&s->win_pic[c], s->scene, s->win_frames,
                                   geom, w, h);
            fh_v200_write_rgb32(s->as, s->win_y[c], s->win_ys[c] ?: w * 4,
                                w, h, p->y, p->cb, p->cr);
            continue;
        }
        if (isp_window_loop(s, s->win_y[c]) < 0 ||
            isp_window_loop(s, s->win_c[c]) < 0 ||
            ((isp_window_loop(s, s->win_y[c]) ||
              isp_window_loop(s, s->win_c[c])) && !s->media_bus)) {
            continue;           /* not DDR: nothing to paint it into */
        }
        if (s->scene && !looked) {
            isp_window_look(s);
            looked = true;
        }
        p = fh_v200_pic_update(&s->win_pic[c], s->scene, s->win_frames, geom,
                               w, h);
        if (fh_v200_write_nv12(s->as, s->win_y[c], s->win_ys[c] ?: w,
                               s->win_c[c], s->win_cs[c] ?: w, w, h,
                               p->y, p->cb, p->cr) &&
            isp_window_loop(s, s->win_y[c]) > 0) {
            /* the loop buffer's: every row written, for its loop block */
            fh_v200_vpu_loop_written(s->loop_vpu, s->win_y[c], h);
        }
    }
    s->win_frames++;
}

static void isp_frame(void *opaque)
{
    FhV200IspState *s = opaque;

    if (!isp_on(s)) {
        s->running = false;
        return;
    }
    if (!isp_frame_busy(s)) {
        s->stalled = false;
    } else if (!s->stalled) {
        if (!s->held_since) {
            s->held_since = isp_now();
        }
        if (isp_now() - s->held_since < STALL_NS) {
            timer_mod(&s->frame_timer, isp_now() + RETRY_NS);
            return;
        }
        s->stalled = true;
        s->kick_due = 0;
    }
    s->held_since = 0;
    if (s->window) {
        isp_window_start(s);
    } else if (s->scene && !isp_v200_start(s)) {
        double tint[3];

        /* the light's own tint, balanced out as a settled AWB would */
        hisi_scene_frame_begin(s->scene);
        hisi_scene_light(s->scene, tint);
        hisi_scene_set_frame(s->scene, 32768, tint,
                             tint[0] > 0 ? tint[1] / tint[0] : 1,
                             tint[2] > 0 ? tint[1] / tint[2] : 1);
    }
    isp_measure(s);
    s->ispp[P_STATUS / 4] |= ST_START;
    isp_update(s);
    if (isp_direct(s)) {
        /* direct: the front end runs on the ISPP's picture */
        timer_mod(&s->f_start, isp_now() + SCALE_MS);
        timer_mod(&s->f_end, isp_now() + isp_period(s) / 3);
    }
    timer_mod(&s->end_timer, isp_now() + isp_period(s) / 2);
    s->frame_due += isp_period(s);
    if (s->frame_due < isp_now()) {
        s->frame_due = isp_now() + isp_period(s);   /* far behind: resync */
    }
    timer_mod(&s->frame_timer, s->frame_due);
}

static void isp_frame_end(void *opaque)
{
    FhV200IspState *s = opaque;

    if (isp_hold(s, &s->end_timer, s->ispp[P_STATUS / 4] & ST_START)) {
        return;
    }
    if (s->ft_cause) {
        /* a pause between the start and the end ends nothing */
        if (isp_on(s)) {
            s->end_cause = true;
            if (s->window) {
                isp_window_paint(s);
                s->fend_cause = s->int_en & CAUSE_FEND;
                /*
                 * The VPU in the window has done its frame: cause bit 17,
                 * which FT-C203's isp.ko takes to vpu_hook_interrupt (the
                 * frame's hand-off, the loop buffer's next write).
                 */
                if (s->ft_cause &&
                    (s->win_on[0] || s->win_on[1] || s->win_on[2])) {
                    s->vpu_cause = true;
                }
            }
            isp_update(s);
        }
        return;
    }
    s->ispp[P_STATUS / 4] |= P_ST_END;
    isp_update(s);
}

static void isp_maybe_run(FhV200IspState *s)
{
    if (isp_on(s) && !s->running) {
        s->running = true;
        s->frame_due = isp_now() + isp_period(s);
        timer_mod(&s->frame_timer, s->frame_due);
    }
}

/*
 * The statistics' DMA targets, which isp.ko points at the next buffer by
 * MMIO at every back end's end (ispb_set_stat_addr(): the global
 * statistics at ISPF+0x744, the AWB's blocks at +0x990 and the dehaze
 * statistics at +0x100C, three addresses into each 82480-byte buffer).
 * The back end's register list spans them too, but with the values the
 * library wrote at setup, which never change: applied, they sent every
 * frame's statistics into one buffer of the three, and the AE read black
 * from the other two.  The silicon's AE works, so the list does not move
 * them.  The dehaze statistics are not modelled; their address is kept for
 * the same reason, so it reads what isp.ko last wrote.
 */
static bool isp_list_skips(uint32_t idx)
{
    return idx == F_GSTAT_ADDR / 4 || idx == F_AWB_ADDR / 4 ||
           idx == F_DEHAZE_ADDR / 4;
}

/* a pass's register list in DDR, applied into the ISPF registers */
static void isp_apply_list(FhV200IspState *s, hwaddr p)
{
    hwaddr end = p + 0x1000;
    int chunks = 0;

    while (p && p < end && chunks++ < 128) {
        uint32_t hdr = address_space_ldl_le(&address_space_memory, p,
                                            MEMTXATTRS_UNSPECIFIED, NULL);
        uint32_t n = extract32(hdr, 24, 7), idx = extract32(hdr, 0, 24);
        uint32_t i;

        for (i = 0; i < n; i++) {
            uint32_t v = address_space_ldl_le(&address_space_memory,
                                              p + 4 + 4 * i,
                                              MEMTXATTRS_UNSPECIFIED, NULL);
            if (idx + i < ISPF_REGS / 4 && !isp_list_skips(idx + i)) {
                s->ispf[idx + i] = v;
            }
        }
        if (!(hdr & (1u << 31))) {
            break;
        }
        p = ROUND_UP(p + 4 + 4 * n, 8);
    }
}

static void isp_f_start(void *opaque)
{
    FhV200IspState *s = opaque;

    if (isp_hold(s, &s->f_start, s->ispf[F_STATUS / 4])) {
        return;
    }
    s->ispf[F_STATUS / 4] |= ST_START;
    isp_update(s);
    if (!timer_pending(&s->f_end)) {
        timer_mod(&s->f_end, isp_now() + PASS_NS);
    }
}

static void isp_f_end(void *opaque)
{
    FhV200IspState *s = opaque;

    if (isp_hold(s, &s->f_end, timer_pending(&s->f_start) ||
                               (s->ispf[F_STATUS / 4] & ST_START))) {
        return;
    }
    s->ispf[F_STATUS / 4] |= F_ST_END;
    if (isp_direct(s)) {
        s->kick_due = isp_now();
    }
    isp_update(s);
}

static void isp_b_start(void *opaque)
{
    FhV200IspState *s = opaque;

    if (isp_hold(s, &s->b_start, timer_pending(&s->b_end) ||
                                  s->ispf[B_STATUS / 4])) {
        return;
    }
    s->ispf[B_STATUS / 4] |= ST_START;
    isp_update(s);
    if (!s->window) {
        isp_v200_paint(s);
    }
    qemu_irq_pulse(s->vpu_frame);
    timer_mod(&s->b_end, isp_now() + PASS_NS);
}

static void isp_b_end(void *opaque)
{
    FhV200IspState *s = opaque;

    if (isp_hold(s, &s->b_end, s->ispf[B_STATUS / 4] & ST_START)) {
        return;
    }
    s->ispf[B_STATUS / 4] |= F_ST_END;
    isp_v200_stats_out(s);
    isp_update(s);
}

static void isp_kick_front(FhV200IspState *s)
{
    bool fused = s->ispf[F_FUSED / 4] == 1;

    isp_apply_list(s, s->ispf[F_LIST_A / 4]);
    timer_mod(&s->f_start, isp_now() + PASS_START_NS);
    if (fused) {
        isp_apply_list(s, s->ispf[B_LIST / 4]);
        timer_mod(&s->b_start, isp_now() + 2 * PASS_START_NS);
    }
}

static void isp_kick_back(FhV200IspState *s)
{
    isp_apply_list(s, s->ispf[B_LIST / 4]);
    timer_mod(&s->b_start, isp_now() + PASS_START_NS);
}

static uint64_t ispp_read(void *opaque, hwaddr off, unsigned size)
{
    FhV200IspState *s = opaque;

    if (off >= ISPP_REGS) {
        return 0;
    }
    if (off == P_RST_ACK) {
        return s->ispp[off / 4] | (1u << 28);
    }
    if (off == P_CAUSE && s->ft_cause) {
        return (s->ispp[P_STATUS / 4] & ST_START ? CAUSE_START : 0) |
               (s->vpu_cause ? CAUSE_VPU : 0) |
               (s->fend_cause ? CAUSE_FEND : 0) |
               (s->end_cause ? CAUSE_END : 0);
    }
    if (off == P_FT_RST_ACK && s->ft_cause) {
        /* each reset request (bit 1 FT-C203's core, bit 0 too) is done */
        return s->ispp[off / 4] | (s->ispp[P_FT_RST / 4] & 3);
    }
    if (off == P_STATUS && s->window) {
        return 0;               /* the enables read as nothing */
    }
    return s->ispp[off / 4];
}

static void isp_trace(FhV200IspState *s, const char *blk, hwaddr off,
                      uint64_t val)
{
    if (s->trace) {
        fprintf(stderr, "fh-v200-isp %" PRId64 " us: W %s+0x%04x = 0x%08x\n",
                isp_now() / SCALE_US, blk, (unsigned)off, (uint32_t)val);
    }
}

static void ispp_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    FhV200IspState *s = opaque;

    isp_trace(s, "ISPP", off, val);
    if (off >= ISPP_REGS) {
        return;
    }
    if (off == P_CAUSE && s->ft_cause) {
        if (val & CAUSE_START) {
            s->ispp[P_STATUS / 4] &= ~ST_START;
        }
        if (val & CAUSE_VPU) {
            s->vpu_cause = false;
        }
        if (val & CAUSE_END) {
            s->end_cause = false;
        }
        if (val & CAUSE_FEND) {
            s->fend_cause = false;
        }
        isp_update(s);
        return;
    }
    if (off == P_STATUS && s->window) {
        s->int_en = val;
        return;
    }
    switch (off) {
    case P_STATUS:
        s->ispp[off / 4] &= ~val;
        isp_update(s);
        return;
    case P_MEAS_W:
    case P_MEAS_WH:
    case P_MEAS_HTS:
    case P_MEAS_FRM:
        return;
    }
    s->ispp[off / 4] = val;
    if (s->ft_cause && (off == P_FT_RUN || off == P_FT_CTRL) && !isp_on(s)) {
        /*
         * The pause ends the frame under way: an end still waiting for
         * its start to be taken is not posted after a resume.  Causes
         * already posted stay for the guest to take.
         */
        timer_del(&s->end_timer);
    }
    if (s->ft_cause ? off == P_FT_RUN || off == P_FT_CTRL
                    : off == P_RUN || off == P_INPUT) {
        isp_maybe_run(s);
    }
}

static uint64_t ispf_read(void *opaque, hwaddr off, unsigned size)
{
    FhV200IspState *s = opaque;

    if (off >= ISPF_REGS) {
        return 0;
    }
    if (off == F_RST_ACK) {
        return s->ispf[off / 4] | 1;
    }
    return s->ispf[off / 4];
}

static void ispf_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    FhV200IspState *s = opaque;

    isp_trace(s, "ISPF", off, val);
    if (off >= ISPF_REGS) {
        return;
    }
    switch (off) {
    case F_STATUS:
    case B_STATUS:
        s->ispf[off / 4] &= ~val;
        isp_update(s);
        return;
    }
    s->ispf[off / 4] = val;
    if (off == B_KICK && (val & 3) == 1) {
        s->kick_due = 0;
    }
    if (off == F_KICK && (val & 3) == 1 && (s->ispf[F_ENABLE / 4] & 1)) {
        isp_kick_front(s);
    } else if (off == B_KICK && (val & 3) == 1 &&
               (s->ispf[B_ENABLE / 4] & 1)) {
        isp_kick_back(s);
    }
}

static const MemoryRegionOps ispp_ops = {
    .read = ispp_read,
    .write = ispp_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static const MemoryRegionOps ispf_ops = {
    .read = ispf_read,
    .write = ispf_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void fh_v200_isp_reset(DeviceState *dev)
{
    FhV200IspState *s = FH_V200_ISP(dev);

    timer_del(&s->frame_timer);
    timer_del(&s->end_timer);
    timer_del(&s->f_start);
    timer_del(&s->f_end);
    timer_del(&s->b_start);
    timer_del(&s->b_end);
    memset(s->ispp, 0, sizeof(s->ispp));
    memset(s->ispf, 0, sizeof(s->ispf));
    s->running = false;
    s->held_since = 0;
    s->kick_due = 0;
    s->vpu_cause = false;
    s->end_cause = false;
    s->fend_cause = false;
    s->int_en = 0;
    memset(s->win_on, 0, sizeof(s->win_on));
    memset(s->win_y, 0, sizeof(s->win_y));
    memset(s->win_c, 0, sizeof(s->win_c));
    memset(s->win_ys, 0, sizeof(s->win_ys));
    memset(s->win_cs, 0, sizeof(s->win_cs));
    s->win_frames = 0;
    s->expo_lines = s->expo_gain = 0;
    s->look_lines = s->look_gain = s->look_light = 0;
    s->look_r = s->look_b = s->look_bg = s->look_gr = 0;
    s->stalled = false;
    isp_update(s);
}

static void isp_vpu_busy(void *opaque, int n, int level)
{
    FH_V200_ISP(opaque)->vpu_busy = level;
}

/* FT-C203: the VPU's interrupt, latched as cause bit 17 on its rising edge */
static void isp_vpu_irq(void *opaque, int n, int level)
{
    FhV200IspState *s = opaque;

    if (level && !s->vpu_irq) {
        s->vpu_cause = true;
    }
    s->vpu_irq = level;
    isp_update(s);
}

static void fh_v200_isp_init(Object *obj)
{
    FhV200IspState *s = FH_V200_ISP(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->ispp_mr, obj, &ispp_ops, s, "fh-v200-isp.ispp",
                          WIN_SIZE);
    memory_region_init_io(&s->ispf_mr, obj, &ispf_ops, s, "fh-v200-isp.ispf",
                          WIN_SIZE);
    sysbus_init_mmio(sbd, &s->ispp_mr);
    sysbus_init_mmio(sbd, &s->ispf_mr);
    sysbus_init_irq(sbd, &s->irq_p);
    sysbus_init_irq(sbd, &s->irq_f);
    qdev_init_gpio_out_named(DEVICE(obj), &s->vpu_frame, "vpu-frame", 1);
    object_property_add_link(obj, "loop-vpu", TYPE_FH_V200_VPU,
                             &s->loop_vpu,
                             qdev_prop_allow_set_link_before_realize,
                             OBJ_PROP_LINK_STRONG);
    qdev_init_gpio_in_named(DEVICE(obj), isp_vpu_busy, "vpu-busy", 1);
    qdev_init_gpio_in_named(DEVICE(obj), isp_vpu_irq, "vpu-irq", 1);
    object_property_add_link(obj, "scene", TYPE_HISI_SCENE,
                             (Object **)&s->scene,
                             qdev_prop_allow_set_link_before_realize,
                             OBJ_PROP_LINK_STRONG);
    /* the sensor, which the machine creates after the ISP */
    object_property_add_link(obj, "sensor", TYPE_DEVICE, &s->sensor,
                             object_property_allow_set_link,
                             OBJ_PROP_LINK_STRONG);
    object_property_add_link(obj, "media-bus", TYPE_MEMORY_REGION,
                             (Object **)&s->media_bus,
                             qdev_prop_allow_set_link_before_realize,
                             OBJ_PROP_LINK_STRONG);
}

static void fh_v200_isp_realize(DeviceState *dev, Error **errp)
{
    FhV200IspState *s = FH_V200_ISP(dev);

    timer_init_ns(&s->frame_timer, QEMU_CLOCK_VIRTUAL, isp_frame, s);
    timer_init_ns(&s->end_timer, QEMU_CLOCK_VIRTUAL, isp_frame_end, s);
    timer_init_ns(&s->f_start, QEMU_CLOCK_VIRTUAL, isp_f_start, s);
    timer_init_ns(&s->f_end, QEMU_CLOCK_VIRTUAL, isp_f_end, s);
    timer_init_ns(&s->b_start, QEMU_CLOCK_VIRTUAL, isp_b_start, s);
    timer_init_ns(&s->b_end, QEMU_CLOCK_VIRTUAL, isp_b_end, s);
    if (s->media_bus) {
        address_space_init(&s->media_as, s->media_bus, "fh-v200-isp.media");
        s->as = &s->media_as;
    } else {
        s->as = &address_space_memory;
    }
}

static const Property fh_v200_isp_props[] = {
    DEFINE_PROP_UINT32("fps", FhV200IspState, fps, 25),
    /* FT-C203's one interrupt and combined cause word at ISPP+0x04 */
    DEFINE_PROP_BOOL("ft-cause", FhV200IspState, ft_cause, false),
    /* FH8626V200: the VPU in the ISPP window, ISPF END on cause bit 1 */
    DEFINE_PROP_BOOL("window", FhV200IspState, window, false),
    /* every guest write to stderr */
    DEFINE_PROP_BOOL("trace", FhV200IspState, trace, false),
};

static int fh_v200_isp_post_load(void *opaque, int version_id)
{
    isp_update(opaque);
    return 0;
}

static const VMStateDescription vmstate_fh_v200_isp = {
    .name = TYPE_FH_V200_ISP,
    .version_id = 6,
    .minimum_version_id = 2,
    .post_load = fh_v200_isp_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(ispp, FhV200IspState, ISPP_REGS / 4),
        VMSTATE_UINT32_ARRAY(ispf, FhV200IspState, ISPF_REGS / 4),
        VMSTATE_BOOL(running, FhV200IspState),
        VMSTATE_INT64(frame_due, FhV200IspState),
        VMSTATE_INT64(held_since, FhV200IspState),
        VMSTATE_INT64(kick_due, FhV200IspState),
        VMSTATE_BOOL(vpu_busy, FhV200IspState),
        VMSTATE_BOOL(stalled, FhV200IspState),
        VMSTATE_BOOL_V(vpu_irq, FhV200IspState, 3),
        VMSTATE_BOOL_V(vpu_cause, FhV200IspState, 3),
        VMSTATE_BOOL_V(end_cause, FhV200IspState, 4),
        VMSTATE_BOOL_V(fend_cause, FhV200IspState, 5),
        VMSTATE_UINT32_V(int_en, FhV200IspState, 5),
        VMSTATE_BOOL_V(win_on[0], FhV200IspState, 5),
        VMSTATE_UINT32_V(win_y[0], FhV200IspState, 5),
        VMSTATE_UINT32_V(win_c[0], FhV200IspState, 5),
        VMSTATE_UINT32_V(win_frames, FhV200IspState, 5),
        VMSTATE_UINT32_V(expo_lines, FhV200IspState, 5),
        VMSTATE_UINT32_V(expo_gain, FhV200IspState, 5),
        VMSTATE_UINT32_V(win_ys[0], FhV200IspState, 5),
        VMSTATE_UINT32_V(win_cs[0], FhV200IspState, 5),
        VMSTATE_UINT32_V(look_lines, FhV200IspState, 5),
        VMSTATE_UINT32_V(look_gain, FhV200IspState, 5),
        VMSTATE_UINT32_V(look_light, FhV200IspState, 5),
        VMSTATE_UINT32_V(look_r, FhV200IspState, 5),
        VMSTATE_UINT32_V(look_b, FhV200IspState, 5),
        VMSTATE_UINT32_V(look_bg, FhV200IspState, 5),
        VMSTATE_UINT32_V(look_gr, FhV200IspState, 5),
        VMSTATE_TIMER(frame_timer, FhV200IspState),
        VMSTATE_TIMER(end_timer, FhV200IspState),
        VMSTATE_TIMER(f_start, FhV200IspState),
        VMSTATE_TIMER(f_end, FhV200IspState),
        VMSTATE_TIMER(b_start, FhV200IspState),
        VMSTATE_TIMER(b_end, FhV200IspState),
        /* version 6: the window channels after channel 0 */
        VMSTATE_BOOL_V(win_on[1], FhV200IspState, 6),
        VMSTATE_UINT32_V(win_y[1], FhV200IspState, 6),
        VMSTATE_UINT32_V(win_c[1], FhV200IspState, 6),
        VMSTATE_UINT32_V(win_ys[1], FhV200IspState, 6),
        VMSTATE_UINT32_V(win_cs[1], FhV200IspState, 6),
        VMSTATE_BOOL_V(win_on[2], FhV200IspState, 6),
        VMSTATE_UINT32_V(win_y[2], FhV200IspState, 6),
        VMSTATE_UINT32_V(win_c[2], FhV200IspState, 6),
        VMSTATE_UINT32_V(win_ys[2], FhV200IspState, 6),
        VMSTATE_UINT32_V(win_cs[2], FhV200IspState, 6),
        VMSTATE_END_OF_LIST()
    }
};

static void fh_v200_isp_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = fh_v200_isp_realize;
    dc->vmsd = &vmstate_fh_v200_isp;
    device_class_set_legacy_reset(dc, fh_v200_isp_reset);
    device_class_set_props(dc, fh_v200_isp_props);
}

static const TypeInfo fh_v200_isp_info = {
    .name           = TYPE_FH_V200_ISP,
    .parent         = TYPE_SYS_BUS_DEVICE,
    .instance_size  = sizeof(FhV200IspState),
    .instance_init  = fh_v200_isp_init,
    .class_init     = fh_v200_isp_class_init,
};

static void fh_v200_isp_register_types(void)
{
    type_register_static(&fh_v200_isp_info);
}

type_init(fh_v200_isp_register_types)
