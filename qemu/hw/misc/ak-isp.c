/*
 * Anyka ISP2 (0x20000000, interrupt 1) of the AK3918EV200 and of the
 * AnyCloud39EV300 parts (AK3916/AK3918/AK3919EV300): the frames, not the
 * image processing.
 *
 * The register contract is the ISP2 core the OpenIPC kernel builds from the
 * SDK sources (drivers/media/platform/soc_camera/plat-anyka/ak39_isp2.c and
 * ak39_isp2_reg.h), driven on EV200 by the ak-cam capture bridge
 * (drivers/media/platform/anyka/ak-cam.c) and on EV300 by the soc_camera
 * host ak_camera.c.  The two parts are one core with three differences
 * that matter here, which the driver keeps under CONFIG_CPU_AK3918EV200
 * (ev300=on selects the other side):
 *
 *                  EV200                       EV300
 *   buffer         GEN_CTRL 15..18 main,       interrupt-enable 31..28 main,
 *   enables        21..24 sub, counting up     27..24 sub, 23..20 channel 3,
 *                                              counting DOWN (bit 31 is
 *                                              buffer 1: low_4bits_revert())
 *   register       3424 bytes: block 4 at      3540 bytes: block 4 at 3188,
 *   table          3152, block 5 at 3292       block 5 at 3396 (EV300 has a
 *                                              third output channel, so
 *                                              blocks 1, 4, 5 are larger)
 *   channel        block 4 words 31 / 33,      block 4 words 48 / 50,
 *   sizes          12-bit width and height     13-bit width and height
 *
 * The AK3918EV330's core is the EV300's with a longer table (ev330=on,
 * ak_isp_ev330 below: 3728 bytes, block 4 at 3280, block 5 at 3488), and
 * on both a table load sets STATUS bit 15 (REG_DMA_DONE), which OpenIPC's
 * newer driver waits for before it starts capture.
 *
 * MMIO:
 *
 *   +0x00 GEN_CTRL   bit 20 ISP_ENABLE starts and stops capture; bits 10 / 11
 *                    MAIN_UV_MODE / SUB_UV_MODE (below); EV200: the buffer
 *                    enables
 *   +0x04 CSI_ERR_CHECK_1  EV200's sensor window, width 0..13, height 14..27
 *   +0x10 STATUS     bit 0 FRAME_ALL_DONE, 1 MAIN_FRAME_DONE, 2
 *                    SUB_FRAME_DONE (write 1 to clear); bits 22..23 the
 *                    buffer the main channel writes next, 20..21 the sub's
 *                    (0 = buffer 1 on both parts: the driver compares them
 *                    with its own buffer index); bit 14 ISP_UNDER_WORKING
 *   +0x14 interrupt enables, the STATUS bit numbers; EV300: the buffer
 *                    enables above them
 *   +0x18 DMA_REG_ADDR  the register table in DRAM (below)
 *   +0x1C REG_UPDATE    bits 0..2 (re)load the table; EV300 keeps MIPI
 *                    line-end settings in 24..31
 *
 * Most of the ISP's configuration is not in MMIO at all but in that register
 * table, which the core fetches by DMA when REG_UPDATE is written.  The model
 * fetches the whole table at every REG_UPDATE write, whatever the mode bit
 * (ALL / MOST / LEAST), but for the AE zone weights, which only a MODE_ALL
 * load (bit 0) takes, as an EV200 showed (OpenIPC/linux#392): what else the
 * core leaves out in the smaller modes is not known, and the driver
 * programs every word this model reads before a MODE_ALL load.  A table written but never loaded is not seen.  The words
 * it reads are the ones that say where a frame comes from and goes to:
 *
 *   block 1 word 0 / 1    the crop (CUT) window on the sensor frame: x 0..12,
 *                         y 16..28; width 0..12, height 16..28
 *   block 5 words 25..30  buffer 1: main Y, U, V; sub Y, U, V
 *   block 1 words 31..48  buffers 2..4: main Y (31..33), U (34..36), V
 *                         (37..39); sub Y (40..42), U (43..45), V (46..48)
 *   block 4 (above)       main / sub output size
 *   block 4 word 34 / 51  frame control, a byte per channel (main, sub,
 *                         channel 3)
 *
 * Every frame period, while ISP_ENABLE is set, the core takes the crop window
 * out of the sensor's frame, scales it to each channel's size, writes the
 * main picture into the buffer it is on (if that buffer is enabled) and the
 * sub picture beside it (if its enable is set too), raises FRAME_ALL_DONE,
 * and moves on to the next enabled buffer, which it reports in STATUS.  That
 * is the order ak_isp_irq_work() expects: it takes the buffer it predicted
 * as the finished one and reads STATUS for the next.
 *
 * Chroma follows the channel's UV_MODE bit in GEN_CTRL.  Clear: I420, the
 * three planes at the Y, U and V addresses (what the EV200 driver programs).
 * Set: NV12, one plane of interleaved U, V at the U address, and the V
 * address is not used (what the EV300 driver programs, 0x7 << MAIN_UV_MODE,
 * "uv planar" in its comment).  The EV200 driver's own comment is the
 * evidence for which way round the bit goes: with it set, the encoder took
 * the frame's interleaved chroma as two planes.  The EV300 driver puts the U
 * address at Y + w * h, so a main frame is exactly w * h * 3 / 2 bytes of
 * NV12, as a PE3020-W captured it (OpenIPC/builder#234: 1920 x 1080 NV12,
 * 3,110,400 bytes).  Whether the core can also write V first (NV21) is not
 * known; CSI_ERR_CHECK_1's UV_SWITCH is not modelled.
 *
 * What the model does not forgive, because the driver gives silicon no
 * choice either:
 *  - the crop window.  The release EV300 host (ak_camera.c) sets it only
 *    from VIDIOC_S_CROP; nothing at open, S_FMT or STREAMON writes it, so
 *    unless the application crops, block 1 words 0 / 1 are the zeroes
 *    isp2_module_init() cleared the table to.  The PE3020-W gave a usable
 *    picture only after "explicit full-frame input crop" was added to its
 *    kernel.  What the core writes from an empty window is not known; the
 *    model writes nothing (the buffers keep whatever was in them) but the
 *    frame still completes, and logs a guest error.  A window that reaches
 *    past the sensor's frame reads black there; also a guess.
 *  - the sub channel.  It is written whenever its enable is set, at the
 *    address and size the table holds.  The EV300 host sets every sub
 *    enable with its main one, puts the sub picture right after the main
 *    one (+ w * h * 3 / 2, outside the V4L2 buffer it sized), and takes the
 *    sub size only from VIDIOC_S_PARM (raw_data {1, width, height}).
 *    Without that S_PARM the size is 0 and nothing is written.
 *  - the sensor.  On EV300 the frame is the sensor's output window, read
 *    from its registers (the tuning's register list writes it).  A sensor
 *    that has not been set up, or is held in reset, sends no frames, and the
 *    ISP raises no interrupts.  EV200 keeps its older fallbacks (the
 *    CSI window, then the crop window), because its SC1345 model reports
 *    none.
 *
 * The light (OpenIPC/majestic#420).  The OpenIPC kernels run the 3A
 * themselves (ak39_isp2_3a.c) on the statistics the core writes beside each
 * frame, at the address the table gives that buffer (block 5 word 31 on
 * EV200 / 34 on EV300 for buffer 1, block 1 words 49..51 / 58..60 for 2..4).
 * The model writes the part AE reads, _get_raw_hist(): words 0..255 a
 * histogram of the raw green level (0..255, linear) and word 256 the sum of
 * the levels, so sum / count is the mean AE meters.  The level is the
 * test pattern's (or the recording's) reflectance, decoded from its BT.601
 * gamma, lit as the sensor's exposure says:
 *
 *     level = 255 x reflectance x light / 100 x rows / VTS x gain
 *
 * so white at a whole frame's rows and 1x is full scale at "light" 100,
 * and at "light" 1 AE has to find 100x.  "light" is a percentage that can
 * be changed while the guest runs (qom-set /machine/isp light 2),
 * which is how a test covers the lens.  The picture is lit the same way:
 * its luma is that level put back through the gamma, so a dark scene is a
 * dark picture and AE brightening it shows.  A sensor model that reports
 * no exposure leaves the picture as it was and the statistics at the
 * pattern's own levels.  Where the table carries an RGB gamma (config
 * memory block 2), the picture's luma is that curve of the lit level,
 * green's curve, so the tuning's look and majestic's HLG curve
 * (OpenIPC/majestic#419) both show; the Y gamma after it is not applied.
 * The white balance gains and the YUV effect are applied to the picture
 * (ak_isp_wb_frame(), ak_isp_effect_row()) -- the sensor has a daylight
 * colour response, which "wb-r" / "wb-b" balance -- and the statistics carry the
 * zone-weighted raw histogram, the RGB and Y histograms and AWB sums
 * (ak_isp_write_stats()).  The ISP's own digital gain (which the driver
 * folds into the black level's gains) is not applied: the model has no
 * black level to scale.  The AF and 3D-NR motion statistics are not
 * written.
 *
 * The EV200's sub channel is at most 640 pixels wide (its scaler's line
 * buffer): wider, and the core completes no more frames, as the V3089-V2 did
 * (OpenIPC/majestic#424).
 *
 * Not modelled: the image processing itself, the 3D-NR reference reads and
 * writes, channel 3
 * (EV300's driver turns it off with a frame-control byte of 0; anything else
 * is logged as unimplemented), the MIPI receiver (frames flow whatever the
 * D-PHY at 0x20400000 is set to), the scaler's limits, and frame-control
 * bytes other than 0 (channel off) and 0xFF (every frame), whose meaning is
 * not known: they are logged and treated as 0xFF.  ISP_UNDER_WORKING reads
 * 0, as frames are written at once.
 *
 * The picture is a test pattern on the sensor's frame -- colour bars, a
 * moving block, a frame counter strip -- so that an encoder downstream has
 * something to code, a decoded stream can be checked frame by frame, and a
 * wrong crop or scale shows.
 *
 * The IR-cut filter (OpenIPC/majestic#468), on GPIO inputs the machine
 * wires to the board's pads (anyka.c, "ircut-gpios"), with "ircut-commit"
 * on the GPIO block's "commit", on which the pads are judged together.  It
 * comes in two kinds:
 *
 *  - a coil bridge: "ircut" 0 and 1 are its two sides.  A side driven high
 *    while the other is low swings the filter: input 0 takes it out of the
 *    light path (night, majestic's irCutPin1), input 1 puts it back (day,
 *    irCutPin2).  Both low is the brake and both high moves nothing; a coil
 *    kept energised for longer than "ircut-max-ms" (400, majestic's own
 *    pulse ceiling) is logged as a guest error, as on a board it would cook.
 *  - one pad ("ircut-single"), input 0: held high, the filter is out and
 *    stays out; low, a spring brings it back.  So a pulse is two clicks and
 *    leaves the filter where it was, which is what the A03AK2H1N_JW_SC1345's
 *    owner heard on GPIO 42.  Majestic drives it with irCutPin1 alone,
 *    holding the level.  Holding is what this kind is for: no watchdog.
 *
 * The filter starts in.  A reset leaves a bridge's filter where it is (the
 * coil only brakes), but lets go of a single pad, and the spring brings that
 * filter back in, as a reboot does on such a board.  "ircut" says the
 * board has one at all: only then does a closed filter leave its slight
 * green on neutral surfaces (AK_ISP_IN_CAST).
 *
 * With the filter out, the scene's near-infrared reaches the sensor through
 * all three dyes, and the daylight colour matrix makes of it a magenta cast
 * on everything: measured on cameras, green is the valley channel in
 * essentially every pixel with the filter open and in a few percent with it
 * closed, and that is what majestic's WebUI pin hunt looks for.  The model
 * folds it into the white balance stage (ak_isp_wb_frame()): the colour is
 * mostly washed out and a magenta proportional to the luma is put in its
 * place.  The statistics the 3A read do not see it, so AWB does not chase
 * it away.  QOM: "ircut-pos" ("in" / "out", read-only) and "ircut-pulses",
 * the number of coil actuations that moved or held the filter.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include <math.h>
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "qemu/bitops.h"
#include "qapi/error.h"
#include "qemu/timer.h"
#include "hw/irq.h"
#include "hw/sysbus.h"
#include "hw/qdev-properties.h"
#include "hw/i2c/image-sensor.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include "system/dma.h"
#include "system/address-spaces.h"
#include "hw/misc/xm-regtrace.h"

#define TYPE_AK_ISP "ak-isp"
OBJECT_DECLARE_SIMPLE_TYPE(AkIspState, AK_ISP)

#define AK_ISP_SIZE         0x20000
#define AK_ISP_NREGS        0x40

#define REG_GEN_CTRL        0x00
#define   GEN_MAIN_UV_MODE  (1u << 10)
#define   GEN_SUB_UV_MODE   (1u << 11)
#define   GEN_ISP_ENABLE    (1u << 20)
#define   GEN_MAIN_EN_SHIFT 15            /* EV200 */
#define   GEN_SUB_EN_SHIFT  21            /* EV200 */
#define REG_CSI_CHECK1      0x04
#define REG_STATUS          0x10
#define   ST_FRAME_ALL_DONE (1u << 0)
#define   ST_MAIN_DONE      (1u << 1)
#define   ST_SUB_DONE       (1u << 2)
#define   ST_UNDER_WORKING  (1u << 14)
#define   ST_SUB_ID_SHIFT   20
#define   ST_MAIN_ID_SHIFT  22
#define REG_INTEN           0x14
#define   INTEN_MAIN_SHIFT  28            /* EV300 */
#define   INTEN_SUB_SHIFT   24            /* EV300 */
#define REG_DMA_TABLE       0x18
#define REG_UPDATE          0x1C
#define   UPDATE_LOAD       0x7u
#define   UPDATE_MIPI       0xFF000000u   /* EV300 */

/*
 * aspen=on: the AK3918EV300L / AV100 ISP (vi0 at 0x21200000, its vendor
 * ak_isp.ko, isp_drv_lib V0.2.30), and the MIPI CSI-2 receiver at
 * 0x20400000 as a second MMIO region.  What it adds to the ISP2 contract
 * above, read from that module and checked against it running here:
 *
 *   GEN_CTRL  bit 20 capture; bit 13 continuous (clear: one frame each
 *             time bit 20 is written, which the core then clears); bit 17
 *             the input of a dual-sensor host
 *   STATUS    bit 16 the frame reached the target line, when the driver
 *             reads which slot each channel is writing (23:22 main, 21:20
 *             sub, 19:18 channel 3), then bit 0 frame end with 1 / 2 the
 *             main / sub done; bit 15 a table load finished (polled)
 *   0x1C      bits 2..0 load the table and clear themselves; 22:10 the
 *             target line, kept
 *   0x404     the slots armed: main 4..7, sub 12..15, channel 3 20..23; the
 *             core clears a slot's bit when it has filled it, and the driver
 *             counts a frame whose bit is still set as not done
 *   0x408 / 0x410 / 0x418  bit 29: main / sub / channel 3 written (the
 *             driver sets it as it configures the channel: 0x04000000 off,
 *             0x24000000 on)
 *   table     block 5 at 0xE28 (the slot 0 addresses, words 25..30 as on
 *             EV300); the main / sub output size at 0x140 / 0x14C as
 *             (w - 1) | (h - 1) << 16; each slot's statistics address
 *             (block 5 word 34, block 1 words 58..60), where the core
 *             writes the AE / AWB statistics of the frame it fills
 *             (ak_isp_write_stats()), lit by "light" as on the ISP2
 *
 * The MIPI receiver: +0x04 block enable, +0x100 1 = stream on, +0x104 the
 * controller state (bit 31 running), +0x40 bit 9 the reset done the error
 * recovery waits for without a timeout, +0x48 / +0x58 error status (write 1
 * to clear).  Frames need it enabled and streaming.
 *
 * Two sensors behind a MIPI switch (ak_isp multi_cis_switch=1: the
 * AK3918EV300L V380 dual-lens board, OpenIPC/firmware#3312) share that one
 * receiver; the board's switch, on "switch-sel" (GPIO 17 in its device
 * tree), picks whose lanes reach it: low "sensor", high "sensor1".  The
 * core then runs one frame per capture start, from whichever sensor the
 * switch selects at that moment.  The second sensor's bars run the other
 * way, so a frame says which lens it came from (QOM "lens-frames0" /
 * "lens-frames1" count them).
 */
#define AK_ISP_PREGS        (0x80 / 4)    /* aspen 0x400..0x47C */
#define REG_PP_BUF_EN       0x404
#define REG_PP_MAIN_CFG     0x408
#define REG_PP_SUB_CFG      0x410
#define   PP_CHN_ON         (1u << 29)
#define GEN_CONTINUOUS      (1u << 13)
#define ST_TABLE_LOADED     (1u << 15)
#define ST_TARGET_LINE      (1u << 16)
#define ST_ID_MASK          (0x3Fu << 18)
#define UPDATE_KEEP_A       (0x1FFFu << 10)
#define AK_MIPI_SIZE        0x1000
#define AK_MIPI_NREGS       (0x200 / 4)
#define MIPI_ENABLE         0x04
#define MIPI_RESET          0x40
#define   MIPI_RESET_DONE   (1u << 9)
#define MIPI_ERR1           0x48
#define MIPI_ERR2           0x58
#define MIPI_STREAM         0x100
#define MIPI_STATE          0x104
#define TBL_A_MAIN_SIZE     0x140
#define TBL_A_SUB_SIZE      0x14C

#define TBL_MAX             0x1198        /* aspen; EV300 3540 */
#define TBL_MAX_V6          3540          /* what versions 2..6 carry */
#define TBL_EV330           (3540 + 92 + 96)  /* ak_isp_ev330's */
QEMU_BUILD_BUG_ON(TBL_EV330 > TBL_MAX);
#define MAX_W               4096
#define MAX_H               4096

/* isp2_module_init()'s layout of the register table, per part */
typedef struct AkIspLayout {
    uint32_t tbl_size;
    uint32_t blk3, blk4, blk5;  /* block 1 is at 0 on both */
    uint32_t r3_effect;         /* block 3 word: the YUV effect's first */
    uint32_t r3_tnr_rows;       /* block 3 word: [31] 24 rows of blocks */
    uint32_t main_dst, sub_dst; /* block 4 words */
    uint32_t dst_bits;
    uint32_t frame_ctrl;        /* block 4 word */
    uint32_t r5_enable;         /* block 5 word: [25] mirror, [26] flip */
    uint32_t r5_stat;           /* block 5 word: buffer 1's statistics */
    uint32_t r1_stat;           /* block 1 words: buffers 2..4's */
    /*
     * The statistics record's RGB and Y histograms and AWB zones, in words
     * from its start (ak_isp_write_stats()); 0: the ISP2's, packed, its AWB
     * zones after a 3D-NR block whose rows the table says.
     */
    uint32_t st_rgb, st_y, st_awb;
    /*
     * The OSD (ak_isp_vpp_set_*_osd_*): block 4 words of the colour table
     * (12, from osd_ctab) and of each output's regions (3 words a region,
     * from osd_main / osd_sub); none on a layout with osd_regions 0.
     */
    uint32_t osd_ctab, osd_main, osd_sub, osd_regions;
    uint32_t st_w1c;            /* STATUS bits a 1 clears */
    uint32_t irq_mask;          /* interrupt-enable bits that are enables */
} AkIspLayout;

/* the slot ids are state, and so is ISP_UNDER_WORKING (14) */
static const AkIspLayout ak_isp_aspen = {
    .tbl_size = TBL_MAX, .blk5 = 0xE28,
    .r5_stat = 34, .r1_stat = 58,
    .st_rgb = 258, .st_y = 516, .st_awb = 1166,
    .st_w1c = ~(ST_ID_MASK | ST_UNDER_WORKING), .irq_mask = 0xFFFFFFFF,
};

static const AkIspLayout ak_isp_ev200 = {
    .tbl_size = 3424, .blk3 = 3152 - 168, .blk4 = 3152, .blk5 = 3292,
    .r3_effect = 40, .r3_tnr_rows = 20,
    .main_dst = 31, .sub_dst = 33, .dst_bits = 12, .frame_ctrl = 34,
    .r5_enable = 32, .r5_stat = 31, .r1_stat = 49,
    .osd_ctab = 11, .osd_main = 24, .osd_sub = 27, .osd_regions = 1,
    .st_w1c = 0xFFFF, .irq_mask = 0xFFFF,
};

/* ISP_UNDER_WORKING (14) is a state, not an event */
static const AkIspLayout ak_isp_ev300 = {
    .tbl_size = 3540, .blk3 = 3188 - 168, .blk4 = 3188, .blk5 = 3396,
    .r3_effect = 40, .r3_tnr_rows = 20,
    .main_dst = 48, .sub_dst = 50, .dst_bits = 13, .frame_ctrl = 51,
    .r5_enable = 35, .r5_stat = 34, .r1_stat = 58,
    .osd_ctab = 16, .osd_main = 29, .osd_sub = 38, .osd_regions = 3,
    .st_w1c = 0x3FFFF & ~(1u << 14), .irq_mask = 0xFFFFF,
};

/*
 * The AK3918EV330's core ("H3B"): the EV300's, with 92 more bytes in block 3
 * and 96 at the end of block 5, so blocks 4 and 5 move by 92 and the table
 * is 3728 bytes; the YUV effect is one word later in block 3 (after FCS),
 * the 3D-NR's row count flag in word 16, and channel 3 has no buffers.
 * Read off the EV330 support in OpenIPC/linux (#932, from the vendor's
 * isp_ev33x.a: isp2_module_init()'s sizes, _set_fcs_attr() and
 * ak_isp_vp_set_effect_attr()'s words); an EV300 table on it puts other
 * words where the buffer addresses are.
 */
static const AkIspLayout ak_isp_ev330 = {
    .tbl_size = TBL_EV330, .blk3 = 3188 - 168, .blk4 = 3188 + 92,
    .blk5 = 3396 + 92, .r3_effect = 41, .r3_tnr_rows = 16,
    .main_dst = 48, .sub_dst = 50, .dst_bits = 13, .frame_ctrl = 51,
    .r5_enable = 35, .r5_stat = 34, .r1_stat = 58,
    .osd_ctab = 16, .osd_main = 29, .osd_sub = 38, .osd_regions = 3,
    .st_w1c = 0x3FFFF & ~(1u << 14), .irq_mask = 0xFFFFF,
};

struct AkIspState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *timer;

    uint32_t regs[AK_ISP_NREGS];
    uint8_t table[TBL_MAX];     /* as last loaded by REG_UPDATE */
    uint32_t cur;               /* the buffer the core writes next, 0..3 */
    uint32_t frames;

    const AkIspLayout *l;
    uint32_t fps;
    bool ev300;
    DeviceState *sensor;
    bool warned_crop, warned_sensor, warned_ctrl, warned_ch3, warned_sub;
    /*
     * "stuck-busy", fault injection (qom-set while the guest runs, not
     * migrated): STATUS bit 14, ISP_UNDER_WORKING, reads set, as for a core
     * that never finishes the frame it is writing. The driver's capture stop
     * waits 200 ms for that bit to clear.
     */
    bool stuck_busy;

    /* aspen (above) */
    bool aspen;
    bool ev330;                 /* the AK3918EV330's table (ak_isp_ev330) */
    uint32_t pregs[AK_ISP_PREGS];
    MemoryRegion mipi_mem;
    uint32_t mipi[AK_MIPI_NREGS];
    DeviceState *sensor0;       /* "sensor", kept while s->sensor is the lens */
    DeviceState *sensor1;
    bool sel;                   /* switch-sel: the second sensor's lanes */
    uint32_t lens;              /* the lens of the frame in progress */
    uint32_t lens_frames[2];
    bool in_frame;              /* the target line is reported, the end not */

    /* "light", the scene's, in percent (above); set while the guest runs */
    uint32_t light;
    double lit;                 /* this frame's light x exposure, 1 = full */
    bool exposed;               /* the sensor reported its exposure */
    bool shaped;                /* exposed, or a gamma in the table: ylut[] */
    uint8_t ylut[256];          /* pattern luma -> the luma it is lit to */
    double ykeep[256];          /* how much colour that luma keeps */
    double lin[256];            /* pattern luma -> reflectance */
    double rgb_lin[256];        /* full-range R, G or B -> linear */
    bool wb_on;                 /* the WB gains do not balance the sensor */
    uint32_t wb_r, wb_b;        /* "wb-r" / "wb-b": the gains that do */
    int32_t wb_m[3][3];         /* the WB stage on YUV, 4096 = 1 */
    int32_t wb_lut[3][3][256];  /* wb_m[c][j] times each code of input j */

    /* the IR-cut filter (above): coil inputs, position, actuations */
    bool ircut_level[2];        /* the inputs as ak-gpio last set them */
    bool ircut_seen[2];         /* ... as the bridge last acted on them */
    bool ircut_out;             /* out of the light path: IR reaches the sensor */
    bool ircut_single;          /* "ircut-single": one pad and a spring */
    bool ircut_fitted;          /* "ircut": the board has a filter (above) */
    bool ircut_single_was;      /* ircut_single where the state was saved */
    int32_t wb_bias[3];         /* added to Y, Cb, Cr after wb_m, in codes */
    uint32_t ircut_pulses;
    uint32_t ircut_max_ms;
    int64_t ircut_since_ns;     /* when the energised coil was switched on */
    QEMUTimer *ircut_timer;

    /* source=: a Y4M recording played in place of the test pattern */
    char *source;
    /*
     * "play" was used: the source it chose is migrated ("" the pattern),
     * in play_mig (NUL included, play_mig_len bytes), so a destination
     * started with another source= or none resumes this one
     */
    bool played;
    char *play_mig;
    uint32_t play_mig_len;
    FILE *src_f;
    long src_first;             /* offset of the first FRAME */
    uint32_t src_w, src_h;
    uint8_t *src_pic;           /* the current frame, I420 */
    uint32_t src_index;         /* its number in the recording */
    bool src_ok;

    /* the frame being written: per sensor column, then one row */
    uint8_t bar_of[MAX_W];
    uint8_t ramp_of[MAX_W];
    uint8_t cell_on[MAX_W];
    uint16_t xmap[MAX_W];
    uint16_t src_col[MAX_W];    /* sensor column -> the recording's */
    uint8_t src[3][MAX_W];
    uint8_t row[MAX_W];
};

static void ak_isp_update_irq(AkIspState *s)
{
    uint32_t pending = s->regs[REG_STATUS / 4] & s->regs[REG_INTEN / 4] &
                       s->l->irq_mask & s->l->st_w1c;

    qemu_set_irq(s->irq, pending != 0);
}

static uint32_t tbl_word(AkIspState *s, uint32_t byte_off)
{
    return ldl_le_p(s->table + byte_off);
}

static void ak_isp_load_table(AkIspState *s)
{
    hwaddr base = s->regs[REG_DMA_TABLE / 4];

    if (!base) {
        qemu_log_mask(LOG_GUEST_ERROR, "ak-isp: REG_UPDATE with no table "
                      "address\n");
        return;
    }
    dma_memory_read(&address_space_memory, base, s->table, s->l->tbl_size,
                    MEMTXATTRS_UNSPECIFIED);
}

/* EV300 numbers its buffer enables from the top: bit 3 is buffer 1 */
static uint32_t rev4(uint32_t v)
{
    return ((v & 1) << 3) | ((v & 2) << 1) | ((v & 4) >> 1) | ((v & 8) >> 3);
}

static uint32_t main_enables(AkIspState *s)
{
    if (s->aspen) {
        return (s->pregs[(REG_PP_BUF_EN - 0x400) / 4] >> 4) & 0xF;
    }
    if (s->ev300) {
        return rev4((s->regs[REG_INTEN / 4] >> INTEN_MAIN_SHIFT) & 0xF);
    }
    return (s->regs[REG_GEN_CTRL / 4] >> GEN_MAIN_EN_SHIFT) & 0xF;
}

static uint32_t sub_enables(AkIspState *s)
{
    if (s->aspen) {
        return (s->pregs[(REG_PP_BUF_EN - 0x400) / 4] >> 12) & 0xF;
    }
    if (s->ev300) {
        return rev4((s->regs[REG_INTEN / 4] >> INTEN_SUB_SHIFT) & 0xF);
    }
    return (s->regs[REG_GEN_CTRL / 4] >> GEN_SUB_EN_SHIFT) & 0xF;
}

typedef struct {
    uint32_t y, u, v;
} AkIspPlanes;

static void buffer_planes(AkIspState *s, unsigned buf, bool sub,
                          AkIspPlanes *p)
{
    if (buf == 0) {
        uint32_t w = s->l->blk5 + (sub ? 28 : 25) * 4;

        p->y = tbl_word(s, w);
        p->u = tbl_word(s, w + 4);
        p->v = tbl_word(s, w + 8);
    } else {
        unsigned k = buf - 1;

        p->y = tbl_word(s, ((sub ? 40 : 31) + k) * 4);
        p->u = tbl_word(s, ((sub ? 43 : 34) + k) * 4);
        p->v = tbl_word(s, ((sub ? 46 : 37) + k) * 4);
    }
}

static void channel_size(AkIspState *s, bool sub, uint32_t *w, uint32_t *h)
{
    uint32_t bits = s->l->dst_bits;

    if (s->aspen) {
        uint32_t v = tbl_word(s, sub ? TBL_A_SUB_SIZE : TBL_A_MAIN_SIZE);

        *w = v ? (v & 0xFFF) + 1 : 0;
        *h = v ? ((v >> 16) & 0xFFF) + 1 : 0;
        return;
    }
    uint32_t v = tbl_word(s, s->l->blk4 +
                             (sub ? s->l->sub_dst : s->l->main_dst) * 4);

    *w = v & ((1u << bits) - 1);
    *h = (v >> bits) & ((1u << bits) - 1);
    if (!s->ev300 && !sub && (!*w || !*h)) {
        /* EV200, no scaler set up: the sensor's window */
        v = s->regs[REG_CSI_CHECK1 / 4];
        *w = v & 0x3FFF;
        *h = (v >> 14) & 0x3FFF;
    }
}

/* The sensor's frame: false if no frame comes */
static bool sensor_frame(AkIspState *s, uint32_t *fw, uint32_t *fh)
{
    ImageSensorExposure e;

    if (image_sensor_exposure(OBJECT(s->sensor), &e) && e.width &&
        e.height) {
        *fw = e.width;
        *fh = e.height;
    } else if (s->ev300 || s->aspen) {
        if (!s->warned_sensor) {
            qemu_log_mask(LOG_GUEST_ERROR, "ak-isp: capture is on and the "
                          "sensor sends no frames (not set up, or held in "
                          "reset)\n");
            s->warned_sensor = true;
        }
        return false;
    } else {
        uint32_t v = s->regs[REG_CSI_CHECK1 / 4];
        uint32_t cut0 = tbl_word(s, 0), cut1 = tbl_word(s, 4);

        *fw = v & 0x3FFF;
        *fh = (v >> 14) & 0x3FFF;
        if (!*fw || !*fh) {
            /* a frame that ends where the crop window does */
            *fw = (cut0 & 0x1FFF) + (cut1 & 0x1FFF);
            *fh = ((cut0 >> 16) & 0x1FFF) + ((cut1 >> 16) & 0x1FFF);
        }
    }
    *fw = MIN(*fw, MAX_W);
    *fh = MIN(*fh, MAX_H);
    return *fw && *fh;
}

/* BT.601 limited range, the order of SMPTE bars */
static const uint8_t bars[8][3] = {
    { 180, 128, 128 }, { 168, 44, 136 }, { 145, 147, 44 }, { 133, 63, 52 },
    { 63, 193, 204 },  { 51, 109, 212 }, { 28, 212, 120 }, { 16, 128, 128 },
};

/*
 * Bars over the top two thirds of the sensor frame, a ramp below; a block
 * that crosses it once every 64 frames; and the frame counter as sixteen
 * black or white cells along the bottom, so a decoded frame names itself.
 */
/*
 * source=FILE: a YUV4MPEG2 recording, 4:2:0 (the C420* tags, or none), read
 * one frame per ISP frame and looped, in place of the test pattern -- so
 * the encoder downstream codes a real camera's scene, its noise and its
 * motion, and the stream's sizes and rate control can be compared with the
 * camera it was recorded on. `ffmpeg -i rec.mp4 -pix_fmt yuv420p rec.y4m`
 * makes one.
 */
static bool source_open(AkIspState *s, Error **errp)
{
    char hdr[256], *tok;

    s->src_f = fopen(s->source, "rb");
    if (!s->src_f) {
        error_setg_errno(errp, errno, "ak-isp: source %s", s->source);
        return false;
    }
    if (!fgets(hdr, sizeof(hdr), s->src_f) ||
        strncmp(hdr, "YUV4MPEG2 ", 10)) {
        error_setg(errp, "ak-isp: source %s is not YUV4MPEG2", s->source);
        return false;
    }
    for (tok = strtok(hdr + 10, " \n"); tok; tok = strtok(NULL, " \n")) {
        if (tok[0] == 'W') {
            s->src_w = atoi(tok + 1);
        } else if (tok[0] == 'H') {
            s->src_h = atoi(tok + 1);
        } else if (tok[0] == 'C' && strncmp(tok, "C420", 4)) {
            error_setg(errp, "ak-isp: source %s is %s, not 4:2:0",
                       s->source, tok);
            return false;
        }
    }
    if (!s->src_w || !s->src_h || s->src_w > 4096 || s->src_h > 4096 ||
        (s->src_w | s->src_h) & 1) {
        error_setg(errp, "ak-isp: source %s is %ux%u", s->source,
                   s->src_w, s->src_h);
        return false;
    }
    s->src_first = ftell(s->src_f);
    s->src_pic = g_malloc((size_t)s->src_w * s->src_h * 3 / 2);
    return true;
}

/* The next frame of the recording, from the start again after the last */
static void source_next(AkIspState *s)
{
    size_t n = (size_t)s->src_w * s->src_h * 3 / 2;
    char line[128];

    for (int tries = 0; tries < 2; tries++) {
        if (fgets(line, sizeof(line), s->src_f) &&
            !strncmp(line, "FRAME", 5) &&
            fread(s->src_pic, 1, n, s->src_f) == n) {
            s->src_ok = true;
            s->src_index++;
            return;
        }
        fseek(s->src_f, s->src_first, SEEK_SET);
        s->src_index = 0;
    }
    qemu_log_mask(LOG_GUEST_ERROR, "ak-isp: source %s has no frames\n",
                  s->source);
    s->src_ok = false;
}

static void pattern_prepare(AkIspState *s, uint32_t fw)
{
    if (s->src_f) {
        source_next(s);
    }
    for (uint32_t x = 0; s->src_ok && x < fw; x++) {
        s->src_col[x] = (uint64_t)x * s->src_w / fw;
    }
    for (uint32_t x = 0; x < fw; x++) {
        s->bar_of[x] = s->lens ? 7 - x * 8 / fw : x * 8 / fw;
        s->ramp_of[x] = 16 + x * 219 / fw;
        s->cell_on[x] = (s->frames >> (15 - x * 16 / fw)) & 1;
    }
}

/*
 * Which band of the test pattern sensor row @sy is in: rows of one band come
 * out the same, columns and all (the moving block is the same columns on
 * each of its rows), so a picture computes one row per band and writes it
 * again for the rest.  A recording's band is its own row (5 + that row): a
 * recording stretched taller than it is gives runs of sensor rows that are
 * the same row of it, and a 960x540 one played at 1080p took 44 ms a frame
 * computed row by row, past the 40 ms a frame has, which left the guest
 * nothing.  The tests mirror pattern_row()'s, in its order.
 */
static int pattern_band(AkIspState *s, uint32_t sy, uint32_t fw, uint32_t fh)
{
    uint32_t by = fh / 3;

    if (sy >= fh) {
        return 0;                       /* past the frame: black */
    }
    if (s->src_ok) {
        return 5 + (int)((uint64_t)sy * s->src_h / fh);
    }
    if (sy >= fh - fh / 16) {
        return 1;                       /* the cells */
    }
    if (sy >= by && sy < by + fh / 6) {
        return 2;                       /* bars, and the block on them */
    }
    return sy < fh * 2 / 3 ? 3 : 4;     /* bars; the ramp */
}

/* Sensor row @sy, columns xmap[0..n), into src[] */
static void pattern_row(AkIspState *s, uint32_t sy, uint32_t fw, uint32_t fh,
                        uint32_t n, unsigned step)
{
    uint32_t bx = (s->frames % 64) * (fw - fw / 8) / 63;
    uint32_t by = fh / 3;
    bool block_row = sy >= by && sy < by + fh / 6;
    const uint8_t *sy_y = NULL, *sy_u = NULL, *sy_v = NULL;

    if (s->src_ok && sy < fh) {
        /* the recording's row, stretched over the sensor frame */
        uint32_t py = (uint64_t)sy * s->src_h / fh;
        const uint8_t *u = s->src_pic + s->src_w * s->src_h;

        sy_y = s->src_pic + py * s->src_w;
        sy_u = u + (py / 2) * (s->src_w / 2);
        sy_v = u + (s->src_w / 2) * (s->src_h / 2) + (py / 2) * (s->src_w / 2);
    }

    for (uint32_t i = 0; i < n; i++) {
        uint32_t x = s->xmap[i * step];
        uint8_t yuv[3];

        if (x >= fw || sy >= fh) {
            /* the crop window reaches past the frame: black (a guess) */
            yuv[0] = 16;
            yuv[1] = yuv[2] = 128;
        } else if (sy_y) {
            uint32_t px = s->src_col[x];

            yuv[0] = sy_y[px];
            yuv[1] = sy_u[px / 2];
            yuv[2] = sy_v[px / 2];
        } else if (sy >= fh - fh / 16) {
            yuv[0] = s->cell_on[x] ? 235 : 16;
            yuv[1] = yuv[2] = 128;
        } else if (block_row && x >= bx && x < bx + fw / 8) {
            yuv[0] = 235;
            yuv[1] = 90;
            yuv[2] = 240;
        } else if (sy < fh * 2 / 3) {
            memcpy(yuv, bars[s->bar_of[x]], 3);
        } else {
            yuv[0] = s->ramp_of[x];
            yuv[1] = yuv[2] = 128;
        }
        s->src[0][i] = yuv[0];
        s->src[1][i] = yuv[1];
        s->src[2][i] = yuv[2];
    }
}

/* BT.601 limited-range luma to reflectance, and back, at gamma 2.2 */
static void ak_isp_lin_init(AkIspState *s)
{
    for (int y = 0; y < 256; y++) {
        double v = (y - 16) / 219.0;

        s->lin[y] = v <= 0 ? 0 : v >= 1 ? 1 : pow(v, 2.2);
        s->rgb_lin[y] = pow(y / 255.0, 2.2);
    }
}

/* This frame's exposure, from the sensor's registers, and the luma table */
/*
 * The ISP's RGB gamma (OpenIPC/majestic#419): 129 nodes over the stage's
 * linear input, 10 bits out, of which the driver writes nodes 1..128 into
 * config memory block 2 as r | g << 10 | b << 20 (ak_isp_vp_set_rgb_gamma_
 * attr(); node 0 is black). Block 2 follows register blocks 1 and 2 and
 * config block 1 (512 bytes) in the table. The picture is luma, so green's
 * curve is the one applied. False when the table holds none (nothing
 * written there yet), and the picture keeps the pattern's own gamma.
 */
static bool ak_isp_gamma(AkIspState *s, uint16_t lut[129])
{
    uint32_t off = (s->ev300 ? 272 : 236) + 208 + 512;
    bool any = false;

    /* the EV300L table's layout past the buffers is not read: no gamma */
    if (s->aspen) {
        return false;
    }

    lut[0] = 0;
    for (int i = 1; i < 129; i++) {
        lut[i] = (tbl_word(s, off + (i - 1) * 4) >> 10) & 0x3FF;
        any |= lut[i] != 0;
    }
    return any;
}

/* This frame's exposure, from the sensor's registers, and the luma table */
static void ak_isp_light_frame(AkIspState *s)
{
    ImageSensorExposure e;
    uint32_t frame;
    uint16_t lut[129];
    bool gamma = ak_isp_gamma(s, lut);

    s->exposed = s->sensor &&
                 image_sensor_exposure(OBJECT(s->sensor), &e) && e.lines;
    s->shaped = s->exposed || gamma;
    s->lit = 1;
    if (s->exposed) {
        frame = e.vts ? e.vts : (e.height ? e.height : e.lines);
        s->lit = s->light / 100.0 * MIN(e.lines, frame) / frame *
                 (e.gain ? e.gain : 1024) / 1024.0;
    }
    for (int y = 0; y < 256; y++) {
        double v = MIN(s->lin[y] * s->lit, 1.0), out;

        if (gamma) {
            double p = v * 128;
            int i = MIN((int)p, 127);

            out = (lut[i] + (lut[i + 1] - lut[i]) * (p - i)) / 1023.0;
        } else if (s->exposed) {
            out = pow(v, 1 / 2.2);
        } else {
            s->ylut[y] = y;
            continue;
        }
        s->ylut[y] = 16 + lround(219 * MIN(MAX(out, 0.0), 1.0));
    }
    for (int y = 0; y < 256; y++) {
        s->ykeep[y] = y > 16 ? MIN((s->ylut[y] - 16) / (double)(y - 16), 1.0)
                             : 0;
    }
}

/*
 * The YUV effect (OpenIPC/majestic#423, #442), ak_isp_vp_set_effect_attr()'s
 * yuv_reg_41 / 42: register block 3 (the 168 bytes before block 4) words 40
 * and 41.  Y gain y_a in 7:0 and offset y_b in 15:8, chroma gain uv_a in
 * 24:16 (9 bits, signed) and uv_b in word 41's 8:0, gains 64 = 1x:
 *
 *     Y'  = Y x y_a / 64 + y_b
 *     Cb' = (uv_a x Cb + uv_b x Cr) / 64      (Cb, Cr about 128)
 *     Cr' = (uv_a x Cr - uv_b x Cb) / 64
 *
 * so uv_a and uv_b are a scaled rotation of the chroma plane: s cos t and
 * s sin t turn the hue by -t and keep its saturation x s.  That is what an
 * AK3918EV200 measured on /image.jpg (OpenIPC/majestic#442: (32, 55), 64 at
 * 60 degrees, moved the hue from +59.1 to -0.4 degrees and left the
 * saturation at 29.8 against 30.2; (0, 0) gave grey).  A tuning's night
 * style takes the chroma away with uv_a 0, which is how an infrared night
 * is grey.  An empty word is a table no tuning has filled, and leaves the
 * picture alone (a uv_a of 0 there would grey everything).
 */
static void ak_isp_effect_row(AkIspState *s, uint32_t n, bool chroma)
{
    if (s->aspen) {
        return;                 /* nor the YUV effect */
    }
    uint32_t w40 = tbl_word(s, s->l->blk3 + s->l->r3_effect * 4);
    uint32_t w41 = tbl_word(s, s->l->blk3 + (s->l->r3_effect + 1) * 4);
    int ya = w40 & 0xFF, yb = (int8_t)(w40 >> 8);
    int uva = sextract32(w40, 16, 9), uvb = sextract32(w41, 0, 9);

    if (!w40) {
        return;
    }
    for (uint32_t i = 0; i < n; i++) {
        s->src[0][i] = MIN(MAX(s->src[0][i] * ya / 64 + yb, 0), 255);
        if (chroma) {
            int cb = s->src[1][i] - 128, cr = s->src[2][i] - 128;
            int ncb = 128 + (uva * cb + uvb * cr) / 64;
            int ncr = 128 + (uva * cr - uvb * cb) / 64;

            s->src[1][i] = MIN(MAX(ncb, 0), 255);
            s->src[2][i] = MIN(MAX(ncr, 0), 255);
        }
    }
}

/* BT.601 limited range YUV to full-range RGB, in integers */
static void yuv_to_rgb(int y, int cb, int cr, int rgb[3])
{
    int c = 298 * (y - 16) + 128, d = cb - 128, e = cr - 128;

    rgb[0] = MIN(MAX((c + 409 * e) >> 8, 0), 255);
    rgb[1] = MIN(MAX((c - 100 * d - 208 * e) >> 8, 0), 255);
    rgb[2] = MIN(MAX((c + 516 * d) >> 8, 0), 255);
}

/*
 * The white balance gains (OpenIPC/majestic#443), ak_isp_updata_wb_gain():
 * register block 5 words 22 / 23, R in 22's 11:0, G in its 27:16, B in
 * 23's 11:0, 256 = 1x.  The driver writes them every AWB period, from
 * AK_ISP_SET_MWB in manual mode (wb_type 0) and from its AWB otherwise.
 *
 * The sensor has a colour response: its raw red and blue are weaker than
 * its green under daylight, by the gains "wb-r" and "wb-b" (256 = 1x) that
 * balance them -- 413 and 310 by default, the daylight gains the EV200
 * nightly's SC1345 tuning clamps its AWB to (AK_ISP_AWB_EX_ATTR), and of
 * the order an AK3918EV200 settled on in daylight (527, 256, 475).  With a
 * neutral sensor the driver's AWB found 1x and its colour-temperature
 * clamp pushed that up to 413 / 310, which tinted every picture.  So the
 * picture is the pattern's colour x gain / balance on linear light: the
 * balancing gains leave it as it is, (600, 256, 256) makes grey red, and 1x
 * each takes its red away, as on a daylight sensor.  A table with no gains
 * written leaves the colour alone.  The offsets in 23 / 24 are not applied.
 *
 * The pattern's gamma is a power law, so a gain k on linear light is k ^
 * (1 / 2.2) on the gamma-coded R, G and B, and the whole stage is one 3 x 3
 * matrix on YUV (to RGB, scaled, back), applied in 12-bit fixed point: a
 * 1080p picture at 25 fps through per-pixel floating point starved the
 * guest.  What that gives up is the clipping of a channel pushed past
 * white before it goes back to YUV.
 */
#define AK_ISP_IR_KEEP  0.04
/*
 * What the infrared does to the picture.  It reaches the sensor from
 * everything -- foliage and dark cloth reflect it strongly -- so the frame
 * comes up: the luma is lifted (IR_LIFT codes, the highlights compressed by
 * IR_LUMA so white does not clip) and a magenta goes on everything, a little
 * more with the luma (IR_CAST) on a floor (IR_TINT), over what little of the
 * scene's own colour is left (IR_KEEP: at 0.15 the yellow, cyan and green bars
 * kept a channel below green).  Black comes out about (61, 36, 65), the 75%
 * white bar (187, 148, 193), full white (229, 186, 236): lit, nothing clipped,
 * green the valley everywhere, and a magenta excess of 0.22 or more -- the
 * WebUI's filter test calls a frame open at gmin 0.90 and mex25 0.15.  A first version scaled the luma
 * DOWN with a strong cast; the dark bars of the test pattern then fell under
 * the lit floor and only 0.52 of the frame was a picture, where an open
 * filter in daylight leaves a camera 0.99 -- and the WebUI's pin search
 * refuses a frame under 0.5 as nothing to judge.
 */
#define AK_ISP_IR_LUMA  0.62
#define AK_ISP_IR_LIFT  40
#define AK_ISP_IR_CAST  0.03
#define AK_ISP_IR_TINT  9
/*
 * The filter in, the daylight colour matrix leaves a neutral surface a shade
 * green rather than exactly grey: measured on cameras, green is the smallest
 * channel in a few percent of the pixels with the filter closed.  An exactly
 * neutral test pattern ties R, G and B instead, and the WebUI's search counts
 * a tie as green-lowest, so its closed-filter baseline read 0.74 and an open
 * filter cleared its 0.25 threshold by a hair or not at all.  So Cb and Cr
 * go a little negative, a code at least and more with the luma: invisible,
 * and green leads on every grey.
 */
#define AK_ISP_IN_CAST  0.02
#define AK_ISP_IN_BIAS  (-1)

static void ak_isp_wb_frame(AkIspState *s)
{
    static const double to_rgb[3][3] = {
        { 1.164, 0, 1.596 }, { 1.164, -0.392, -0.813 }, { 1.164, 2.017, 0 },
    };
    static const double to_yuv[3][3] = {
        { 0.257, 0.504, 0.098 }, { -0.148, -0.291, 0.439 },
        { 0.439, -0.368, -0.071 },
    };

    if (s->aspen) {
        s->wb_on = false;       /* nor the white balance */
        return;
    }
    uint32_t w22 = tbl_word(s, s->l->blk5 + 22 * 4);
    uint32_t w23 = tbl_word(s, s->l->blk5 + 23 * 4);
    uint32_t g[3] = { w22 & 0xFFF, (w22 >> 16) & 0xFFF, w23 & 0xFFF };
    double k[3] = { g[0] / (double)MAX(s->wb_r, 1), g[1] / 256.0,
                    g[2] / (double)MAX(s->wb_b, 1) };

    /*
     * Within 2% of the balance is the balance: the driver's AWB settles a
     * code or two either side of it (412 / 309 on the EV300 twin), a shift
     * no picture measurement here can see, and leaving the stage off then
     * keeps a 1080p frame from paying for it.
     */
    bool balance = (g[0] | g[1] | g[2]) &&
               (abs((int)g[0] - (int)s->wb_r) * 50 > (int)s->wb_r ||
                abs((int)g[1] - 256) * 50 > 256 ||
                abs((int)g[2] - (int)s->wb_b) * 50 > (int)s->wb_b);
    /*
     * The filter out (above): keep IR_KEEP of the chroma and add a magenta
     * of IR_CAST times the luma (Y - 16) to Cb and Cr, both positive, which
     * leaves green the smallest of R, G and B wherever there is light; the
     * luma is IR_LUMA of what it was, lifted by IR_LIFT (wb_bias).
     */
    static const double ir[3][3] = {
        { AK_ISP_IR_LUMA, 0, 0 },
        { AK_ISP_IR_CAST, AK_ISP_IR_KEEP, 0 },
        { AK_ISP_IR_CAST, 0, AK_ISP_IR_KEEP },
    };
    double wb[3][3];

    bool in_cast = s->ircut_fitted && !s->ircut_out;
    double in[3][3] = {
        { 1, 0, 0 },
        { -AK_ISP_IN_CAST, 1, 0 },
        { -AK_ISP_IN_CAST, 0, 1 },
    };

    s->wb_on = balance || s->ircut_out || in_cast;
    s->wb_bias[0] = s->ircut_out ? AK_ISP_IR_LIFT : 0;
    s->wb_bias[1] = s->wb_bias[2] = s->ircut_out ? AK_ISP_IR_TINT
                                  : in_cast ? AK_ISP_IN_BIAS : 0;
    if (!s->wb_on) {
        return;
    }
    if (!balance) {
        k[0] = k[1] = k[2] = 1;
    }
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            double m = 0;

            for (int c = 0; c < 3; c++) {
                m += to_yuv[i][c] * pow(k[c], 1 / 2.2) * to_rgb[c][j];
            }
            wb[i][j] = m;
        }
    }
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            double m = wb[i][j];

            if (s->ircut_out || in_cast) {
                m = 0;
                for (int c = 0; c < 3; c++) {
                    m += (s->ircut_out ? ir[i][c] : in[i][c]) * wb[c][j];
                }
            }
            s->wb_m[i][j] = lround(m * 4096);
        }
    }
    /*
     * The same products by table: at 1080p the multiplies took about half
     * of a host core, and the main loop, saturated, starved the guest's
     * encoder (majestic: "no encoder interrupt for 3 s").
     */
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            int base = j ? 128 : 16;

            for (int v = 0; v < 256; v++) {
                s->wb_lut[i][j][v] = s->wb_m[i][j] * (v - base);
            }
        }
    }
}

static void ak_isp_wb_row(AkIspState *s, uint32_t n, bool chroma)
{
    static const int base[3] = { 16, 128, 128 };
    int planes = chroma ? 3 : 1;     /* a luma row keeps only Y */

    if (!s->wb_on) {
        return;
    }
    for (uint32_t i = 0; i < n; i++) {
        uint8_t y = s->src[0][i], u = s->src[1][i], v = s->src[2][i];

        for (int c = 0; c < planes; c++) {
            const int32_t (*l)[256] = s->wb_lut[c];
            int o = base[c] + s->wb_bias[c] +
                    ((l[0][y] + l[1][u] + l[2][v] + 2048) >> 12);

            s->src[c][i] = MIN(MAX(o, 0), 255);
        }
    }
}

/* Light the luma (and so the chroma's strength) of src[] for @n pixels */
static void ak_isp_light_row(AkIspState *s, uint32_t n, bool chroma)
{
    if (!s->shaped) {
        return;
    }
    for (uint32_t i = 0; i < n; i++) {
        uint8_t y = s->src[0][i], ly = s->ylut[y];

        if (chroma) {
            /* the colour fades with the light, as it does through a CCM */
            double k = s->ykeep[y];

            s->src[1][i] = 128 + lround((s->src[1][i] - 128) * k);
            s->src[2][i] = 128 + lround((s->src[2][i] - 128) * k);
        }
        s->src[0][i] = ly;
    }
}

/*
 * The statistics of buffer @buf (above), in 32-bit words as the driver
 * reads them (ak39_isp2_3a.c):
 *
 *   0..255, 256      raw green histogram, sum of the levels (AE meters it)
 *   257..512, 513    RGB histogram, sum (AE's overexposure suppression)
 *   514..769, 770    Y histogram of the picture, sum (AK_ISP_GET_Y_HIST_STAT)
 *   771..            3D-NR motion, 16 words a row: 16 rows, or 24 on EV300
 *                    when block 3 word 20 bit 31 says so -- not written
 *   then 5 AF words (not written) and 10 AWB colour temperature zones of
 *                    R, G, B and pixel count
 *
 * Sampled at every fourth pixel of every fourth row of the sensor frame for
 * the raw histogram, and every eighth of every eighth for the rest, which
 * kept a 1080p frame at 25 fps from costing the guest its timing.  What
 * the core counts is not known; the means are what the 3A read, and a
 * sample has the same means.
 *
 * The raw histogram is weighted by the AE zone weights (OpenIPC/majestic
 * #443), an 8 x 16 grid over the frame, 4 bits each, that
 * ak_isp_vp_set_zone_weight() writes into register block 2 words 3..18:
 * column j in word 3 + j, row i in its bits 4i + 3..4i.  A sample counts
 * as many times as its zone's weight, so a zone of 0 is not metered: on an
 * EV200, weights 15 on the left six columns and 0 elsewhere moved AE's
 * average from 60 to 49.  A table with no weight set at all meters every
 * zone alike.  What silicon does with one is not known, and the driver
 * never loads one: every tuning carries weights, and a table that is all
 * zero is what the qtests and a driver that has not set them yet load.
 *
 * Everything here is taken on the crop (CUT) window, the part of the
 * sensor's frame the core goes on to process, with the 8 x 16 zones laid
 * over that window.
 *
 * The RGB histogram is a guess at what it counts: the brightest of R, G
 * and B, linear.  The Y histogram is the main
 * picture's luma as written, the light, the gamma and the YUV effect
 * applied.
 *
 * AWB: which colour temperature window a pixel falls in is not modelled:
 * every sample the pattern holds as grey (chroma within 12 of 128),
 * neither black nor clipped, is counted in all ten zones with its linear
 * raw R, G and B (10 bits), red and blue as weak as the sensor's response
 * (ak_isp_wb_frame()), each sample counted as the 64 pixels it stands for:
 * the driver's AWB stays put below its tuning's pixel count, and a count of
 * samples kept the EV300 twin's at its seed gains.  So the driver's grey
 * world finds the gains that balance the sensor, and auto white balance
 * leaves a grey scene grey.
 *
 * aspen (the oQo ICF001's AV100 vendor ak_isp.ko, isp_drv_lib V0.2.43, read
 * off its _get_raw_hist(), _get_rgb_hist(), _get_yuv_hist(), _get_3dnr_stat(),
 * _get_af_stat(), _get_awb_stat_result() and _isp_vo_set_stat_addr(); the
 * V0.2.30 an EV300L / AV100 owner dump carries reads the histograms and the
 * AWB zones at the same offsets): the
 * same blocks, each started on an 8-byte boundary -- raw histogram at word
 * 0 and its sum at 256, RGB at 258 / 514, Y at 516 / 772, 3D-NR 24 rows of
 * 16 words at 774, AF at 1158, the ten AWB zones (R, G, B, count) at 1166,
 * then 24 x 32 AWB blocks of R, G, B (not written: what they count is not
 * known).  That is the layout of a raw sensor; with bit 2 of the driver's
 * input flags set (no raw: the Y histogram at word 0, no AWB) it is not
 * modelled.  Slot 0's address is register block 5 word 34 with bits 31:30
 * the driver keeps, DDR put back as for the OSD; slots 1..3 block 1 words
 * 58..60, as on the EV300.  The zone weights and the input crop are not
 * read on this part: every zone is metered alike, over the whole frame.
 */
static void ak_isp_write_stats(AkIspState *s, unsigned buf, uint32_t fw,
                               uint32_t fh)
{
    uint32_t raw[257] = { 0 }, rgbh[257] = { 0 }, yh[257] = { 0 };
    uint64_t awb[4] = { 0 };
    uint8_t wgt[8][16];
    uint8_t out[257 * 4];
    uint32_t blk2 = s->ev300 ? 272 : 236;
    uint32_t md_rows = s->ev300 &&
                       (tbl_word(s, s->l->blk3 + s->l->r3_tnr_rows * 4) >> 31) ?
                       24 : 16;
    bool any = false;
    hwaddr a = buf == 0 ?
        tbl_word(s, s->l->blk5 + s->l->r5_stat * 4) :
        tbl_word(s, (s->l->r1_stat + buf - 1) * 4);
    uint32_t st_rgb = s->l->st_rgb ? s->l->st_rgb : 257;
    uint32_t st_y = s->l->st_y ? s->l->st_y : 514;
    uint32_t st_awb = s->l->st_awb ? s->l->st_awb : 771 + md_rows * 16 + 5;

    if (s->aspen && buf == 0) {
        /* _isp_vo_set_stat_addr() keeps bits 31:30: DDR is put back */
        a = a & 0x3FFFFFFF ? (a & 0x3FFFFFFF) | 0x80000000 : 0;
    }
    if (!a) {
        return;
    }
    for (int j = 0; j < 16 && !s->aspen; j++) {
        uint32_t w = tbl_word(s, blk2 + (3 + j) * 4);

        for (int i = 0; i < 8; i++) {
            wgt[i][j] = (w >> (4 * i)) & 0xF;
            any |= wgt[i][j] != 0;
        }
    }
    if (!any) {
        memset(wgt, 1, sizeof(wgt));
    }
    /* the crop window; an empty one (no picture either) meters the frame */
    uint32_t cut0 = tbl_word(s, 0), cut1 = tbl_word(s, 4);
    uint32_t cx = cut0 & 0x1FFF, cy = (cut0 >> 16) & 0x1FFF;
    uint32_t cw = MIN(cut1 & 0x1FFF, MAX_W), ch = (cut1 >> 16) & 0x1FFF;

    /* aspen: the input crop's packing is not read (write_picture()) */
    if (!cw || !ch || s->aspen) {
        cx = cy = 0;
        cw = MIN(fw, MAX_W);
        ch = fh;
    }
    for (uint32_t x = 0; x < cw; x++) {
        s->xmap[x] = cx + x;
    }
    for (uint32_t y = 0; y < ch; y += 4) {
        uint32_t zr = (uint64_t)y * 8 / ch;

        pattern_row(s, cy + y, fw, fh, cw / 4, 4);
        for (uint32_t i = 0; i < cw / 4; i++) {
            double lit = s->exposed ? s->lit : 1;
            uint32_t v = MIN(lround(255 * s->lin[s->src[0][i]] * lit), 255);
            uint32_t k = wgt[zr][(uint64_t)i * 4 * 16 / cw];
            int rgb[3];

            raw[v] += k;
            raw[256] += v * k;
            if ((y | (i * 4)) & 4) {
                continue;       /* the rest on every 8th pixel and row */
            }

            yuv_to_rgb(s->src[0][i], s->src[1][i], s->src[2][i], rgb);
            if (abs(s->src[1][i] - 128) <= 12 &&
                abs(s->src[2][i] - 128) <= 12) {
                double l[3];

                for (int c = 0; c < 3; c++) {
                    l[c] = MIN(s->rgb_lin[rgb[c]] * lit, 1.0);
                }
                /* the sensor's raw: red and blue weaker (ak_isp_wb_frame()) */
                l[0] *= 256.0 / MAX(s->wb_r, 1);
                l[2] *= 256.0 / MAX(s->wb_b, 1);
                if (l[1] > 0.02 && l[0] < 0.98 && l[1] < 0.98 &&
                    l[2] < 0.98) {
                    /* a sample stands for the 8 x 8 pixels around it:
                     * the driver holds the count against its tuning's
                     * total_cnt_thresh, so it has to be in pixels */
                    for (int c = 0; c < 3; c++) {
                        awb[c] += 64 * (uint32_t)(1023 * l[c] + 0.5);
                    }
                    awb[3] += 64;
                }
            }
            uint32_t m = MAX(rgb[0], MAX(rgb[1], rgb[2]));
            m = MIN((uint32_t)(255 * s->rgb_lin[m] * lit + 0.5), 255);
            rgbh[m]++;
            rgbh[256] += m;
        }
        if (y & 4) {
            continue;
        }
        /* the picture's luma, as write_picture() makes it */
        ak_isp_wb_row(s, cw / 4, false);
        ak_isp_light_row(s, cw / 4, false);
        ak_isp_effect_row(s, cw / 4, false);
        for (uint32_t i = 0; i < cw / 4; i += 2) {
            yh[s->src[0][i]]++;
            yh[256] += s->src[0][i];
        }
    }
    for (int i = 0; i < 257; i++) {
        stl_le_p(out + i * 4, raw[i]);
    }
    dma_memory_write(&address_space_memory, a, out, sizeof(out),
                     MEMTXATTRS_UNSPECIFIED);
    for (int i = 0; i < 257; i++) {
        stl_le_p(out + i * 4, rgbh[i]);
    }
    dma_memory_write(&address_space_memory, a + st_rgb * 4, out, sizeof(out),
                     MEMTXATTRS_UNSPECIFIED);
    for (int i = 0; i < 257; i++) {
        stl_le_p(out + i * 4, yh[i]);
    }
    dma_memory_write(&address_space_memory, a + st_y * 4, out, sizeof(out),
                     MEMTXATTRS_UNSPECIFIED);
    for (int z = 0; z < 10; z++) {
        for (int c = 0; c < 4; c++) {
            stl_le_p(out + (z * 4 + c) * 4, MIN(awb[c], UINT32_MAX));
        }
    }
    dma_memory_write(&address_space_memory, a + st_awb * 4, out, 40 * 4,
                     MEMTXATTRS_UNSPECIFIED);
}

static void put_row(hwaddr a, const uint8_t *data, uint32_t n)
{
    dma_memory_write(&address_space_memory, a, data, n,
                     MEMTXATTRS_UNSPECIFIED);
}

/*
 * One channel's picture: the crop window of the sensor frame, scaled to
 * w x h (nearest neighbour), into the planes @p.
 */
static void write_picture(AkIspState *s, const AkIspPlanes *p, bool nv12,
                          uint32_t w, uint32_t h, uint32_t fw, uint32_t fh)
{
    uint32_t cut0 = tbl_word(s, 0), cut1 = tbl_word(s, 4);
    uint32_t cx = cut0 & 0x1FFF, cy = (cut0 >> 16) & 0x1FFF;
    uint32_t cw = cut1 & 0x1FFF, ch = (cut1 >> 16) & 0x1FFF;

    if (s->aspen) {
        /* the sensor's whole frame: the input crop's packing is not read */
        cx = cy = 0;
        cw = fw;
        ch = fh;
    }
    /*
     * HFILP_EN / VFILP_EN (ak_isp_set_flip_mirror): the picture is
     * mirrored and / or flipped. Applied here to the crop window as it is
     * written out, which for the full-frame window every driver programs
     * is the same as mirroring the sensor frame; whether silicon mirrors
     * before or after a narrower crop is not known.
     */
    uint32_t r5 = tbl_word(s, s->l->blk5 + s->l->r5_enable * 4);
    bool hflip = r5 & (1u << 25), vflip = r5 & (1u << 26);

    if (!p->y) {
        return;
    }
    for (uint32_t x = 0; x < w; x++) {
        s->xmap[x] = cx + (uint64_t)(hflip ? w - 1 - x : x) * cw / w;
    }
    /*
     * The stages after the pattern are the same for every row of a frame,
     * so a row in the band of the one before is the same row: src[] still
     * holds it.  At 1080p computing every row took half of a host core on
     * QEMU's main loop, which starved the guest on a busy host.
     */
    int band = -2;

    for (uint32_t y = 0; y < h; y++) {
        uint32_t sy = cy + (uint64_t)(vflip ? h - 1 - y : y) * ch / h;
        int b = pattern_band(s, sy, fw, fh);

        if (b < 0 || b != band) {
            pattern_row(s, sy, fw, fh, w, 1);
            ak_isp_wb_row(s, w, false);
            ak_isp_light_row(s, w, false);
            ak_isp_effect_row(s, w, false);
            band = b;
        }
        put_row(p->y + (hwaddr)y * w, s->src[0], w);
    }
    if (!p->u || (!nv12 && !p->v)) {
        return;
    }
    band = -2;
    for (uint32_t y = 0; y < h / 2; y++) {
        uint32_t ry = vflip ? h / 2 - 1 - y : y;
        uint32_t sy = cy + (uint64_t)ry * 2 * ch / h;
        int b = pattern_band(s, sy, fw, fh);
        bool again = b >= 0 && b == band;

        if (!again) {
            pattern_row(s, sy, fw, fh, w / 2, 2);
            ak_isp_wb_row(s, w / 2, true);
            ak_isp_light_row(s, w / 2, true);
            ak_isp_effect_row(s, w / 2, true);
            band = b;
        }
        if (nv12) {
            if (!again) {
                for (uint32_t x = 0; x < w / 2; x++) {
                    s->row[2 * x] = s->src[1][x];
                    s->row[2 * x + 1] = s->src[2][x];
                }
            }
            put_row(p->u + (hwaddr)y * w, s->row, w / 2 * 2);
        } else {
            put_row(p->u + (hwaddr)y * (w / 2), s->src[1], w / 2);
            put_row(p->v + (hwaddr)y * (w / 2), s->src[2], w / 2);
        }
    }
}

/* Frame control byte @ch: whether that channel writes this frame */
static bool channel_on(AkIspState *s, unsigned ch)
{
    if (s->aspen) {
        hwaddr r = ch ? REG_PP_SUB_CFG : REG_PP_MAIN_CFG;

        return s->pregs[(r - 0x400) / 4] & PP_CHN_ON;
    }
    uint32_t b = (tbl_word(s, s->l->blk4 + s->l->frame_ctrl * 4) >> (8 * ch))
                 & 0xFF;

    if (b != 0 && b != 0xFF && !s->warned_ctrl) {
        qemu_log_mask(LOG_UNIMP, "ak-isp: frame control 0x%02x for channel "
                      "%u (only 0 and 0xFF are modelled)\n", b, ch + 1);
        s->warned_ctrl = true;
    }
    return b != 0;
}

/* Write channel @sub of buffer @buf; false if nothing was written */
/*
 * The OSD: a region of 4-bit colour indices the core reads by DMA and blends
 * into the picture it has just written, as the AK3918 programmer's guide
 * gives the same block (OSD color check table, OSD1_*): index 0 is
 * transparent whatever its table entry, 1..15 are {Y, U, V} from a 16-entry
 * table, and each region has one 4-bit transparency, 0 "all covered".
 *
 * Block 4, per region, three words: the bitmap's address; the start x
 * (0..12) and y (13..25); the end x and y, inclusive, and the transparency
 * (28..31). The table is 12 words: for entries 4g..4g+3, a word of V bytes,
 * one of U, one of Y, entry 4g + k in byte k. The enable is EV200's block 5
 * bits 22 (main) and 23 (sub), and on EV300 / EV330 bit 31 of the address
 * word, which there holds a 30-bit DDR address (0x80000000 put back).
 *
 * Pixel 2n of a row is the low nibble of byte n, pixel 2n + 1 the high one,
 * as Anyka's own OSD sample packs them (ak_osd_sample.c). Chroma takes the
 * index of the top-left pixel of each 2x2 block. Transparency t mixes the
 * colour with the picture as (16 - t) / 16 of the colour: what silicon does
 * between 0 and 15 is not known.
 */
static void ak_isp_osd(AkIspState *s, const AkIspPlanes *p, bool nv12,
                       uint32_t w, uint32_t h, bool sub, unsigned r)
{
    uint32_t base = s->l->blk4 + ((sub ? s->l->osd_sub : s->l->osd_main) +
                                  3 * r) * 4;
    uint32_t a0 = tbl_word(s, base), w1 = tbl_word(s, base + 4);
    uint32_t w2 = tbl_word(s, base + 8);
    uint32_t addr, x0, y0, x1, y1, t, rw, bytes;
    uint8_t yv[16], uv[16], vv[16];
    uint8_t bm[MAX_W / 2], row[MAX_W];

    if (s->ev300) {
        if (!(a0 & (1u << 31))) {
            return;
        }
        /*
         * bit 31 is the enable, so the address is 30 bits: DDR (at
         * 0x80000000) is put back, as on the EV300L / AV100 (ak_isp_osd_aspen)
         */
        addr = (a0 & 0x3FFFFFFF) | 0x80000000;
    } else {
        uint32_t r5 = tbl_word(s, s->l->blk5 + s->l->r5_enable * 4);

        if (!(r5 & (1u << (sub ? 23 : 22)))) {
            return;
        }
        addr = a0;
    }
    x0 = w1 & 0x1FFF;
    y0 = (w1 >> 13) & 0x1FFF;
    x1 = w2 & 0x1FFF;
    y1 = (w2 >> 13) & 0x1FFF;
    t = w2 >> 28;
    if (!addr || x1 < x0 || y1 < y0) {
        return;
    }
    rw = x1 - x0 + 1;
    if (rw > MAX_W) {
        qemu_log_mask(LOG_GUEST_ERROR, "ak-isp: %s OSD region %u is %u "
                      "wide, more than modelled\n", sub ? "sub" : "main",
                      r, rw);
        return;
    }
    bytes = (rw + 1) / 2;
    for (unsigned i = 0; i < 16; i++) {
        uint32_t g = s->l->blk4 + (s->l->osd_ctab + 3 * (i / 4)) * 4;
        unsigned sh = 8 * (i % 4);

        vv[i] = tbl_word(s, g) >> sh;
        uv[i] = tbl_word(s, g + 4) >> sh;
        yv[i] = tbl_word(s, g + 8) >> sh;
    }

    for (uint32_t y = y0; y <= y1 && y < h; y++) {
        uint32_t n = MIN(x1 + 1, w) - MIN(x0, w);

        if (!n) {
            break;
        }
        dma_memory_read(&address_space_memory,
                        addr + (hwaddr)(y - y0) * bytes, bm, bytes,
                        MEMTXATTRS_UNSPECIFIED);
        dma_memory_read(&address_space_memory,
                        p->y + (hwaddr)y * w + x0, row, n,
                        MEMTXATTRS_UNSPECIFIED);
        for (uint32_t i = 0; i < n; i++) {
            unsigned k = (bm[i / 2] >> (4 * (i & 1))) & 0xF;

            if (k) {
                row[i] = (yv[k] * (16 - t) + row[i] * t) / 16;
            }
        }
        dma_memory_write(&address_space_memory, p->y + (hwaddr)y * w + x0,
                         row, n, MEMTXATTRS_UNSPECIFIED);

        /*
         * Chroma: the 2x2 blocks write_picture() emits (w / 2 by h / 2),
         * each coloured from its top-left pixel when that pixel is in the
         * region. The blocks are the frame's, so an odd x0 starts at the
         * next one, and the bitmap is indexed from x0.
         */
        if ((y & 1) || y / 2 >= h / 2 || !p->u || (!nv12 && !p->v)) {
            continue;
        }
        uint32_t c0 = (x0 + 1) / 2;                 /* first block inside */
        uint32_t c1 = MIN(x1 / 2, w / 2 - 1);       /* last, inclusive */

        if (w < 2 || c0 > c1) {
            continue;
        }
        for (unsigned c = 0; c < (nv12 ? 1u : 2u); c++) {
            uint32_t m = nv12 ? 2 * (c1 - c0 + 1) : c1 - c0 + 1;
            hwaddr pa = nv12 ? p->u + (hwaddr)(y / 2) * w + 2 * c0
                             : (c ? p->v : p->u) + (hwaddr)(y / 2) * (w / 2)
                               + c0;

            dma_memory_read(&address_space_memory, pa, row, m,
                            MEMTXATTRS_UNSPECIFIED);
            for (uint32_t i = 0; i < m; i++) {
                uint32_t cb = c0 + (nv12 ? i / 2 : i);
                uint32_t px = 2 * cb - x0;          /* in the bitmap */
                unsigned k = (bm[px / 2] >> (4 * (px & 1))) & 0xF;
                uint8_t col = nv12 ? ((i & 1) ? vv[k] : uv[k])
                                   : (c ? vv[k] : uv[k]);

                if (k) {
                    row[i] = (col * (16 - t) + row[i] * t) / 16;
                }
            }
            dma_memory_write(&address_space_memory, pa, row, m,
                             MEMTXATTRS_UNSPECIFIED);
        }
    }
}

/*
 * aspen's OSD (OpenIPC/majestic#511), as the AK3918EV300L / AV100 vendor
 * ak_isp.ko programs it (ak_isp_vpp_set_*_channel_osd_*, applied from its
 * frame interrupt into the register table): four regions on each of main and
 * sub, each its own bit depth, from one 16-entry colour table.
 *
 *   0xD88 + 4k   colour k: A << 24 | Y << 16 | U << 8 | V, as the vendor
 *                libmpi_osd builds it (alpha 0xFF on its visible entries,
 *                entry 0 all zero)
 *   0xDD8 / 0xDDC  main strides, bytes - 1: regions 0 / 2 in 11:0, 1 / 3 in
 *                27:16; 0xDE0 / 0xDE4 the sub's
 *   0xDE8 + 8r   main region r start: x 12:0, y 25:13
 *   0xDEC + 8r   its end, inclusive: x 12:0, y 25:13, depth 29:28 (0 1 bit,
 *                1 2 bits, 2 4 bits a pixel), mode 31:30 (0 off; the vendor
 *                draws with 2, colour)
 *   0xE08 + 8r / 0xE0C + 8r  the sub's regions
 *   0xFF8 + 4r   main region r's bitmap address, bits 31:30 stripped (so DDR
 *                at 0x80000000 is put back); 0x1008 + 4r the sub's
 *
 * A pixel's colour is mixed with the picture by its alpha byte, a / 255 of
 * the colour: the vendor's entries are 0 or 0xFF, and what silicon does in
 * between is not known. Pixel 2n of a row is the low nibble at 4 bits, as
 * the vendor packs it; at 1 and 2 bits the lowest bits are taken to be the
 * leftmost pixel. Mode 1 ("mono") is drawn as mode 2. Chroma takes the
 * top-left pixel of each 2x2 block, as ak_isp_osd() does.
 */
#define AS_OSD_CTAB     0xD88
#define AS_OSD_STRIDE   0xDD8
#define AS_OSD_MAIN     0xDE8
#define AS_OSD_SUB      0xE08
#define AS_OSD_ADDR     0xFF8
#define AS_OSD_SUB_ADDR 0x1008

static unsigned aspen_osd_px(const uint8_t *row, uint32_t i, unsigned bpp)
{
    uint32_t bit = i * bpp;

    return (row[bit / 8] >> (bit % 8)) & ((1u << bpp) - 1);
}

static void ak_isp_osd_aspen(AkIspState *s, const AkIspPlanes *p, uint32_t w,
                             uint32_t h, bool sub, unsigned r)
{
    uint32_t w0 = tbl_word(s, (sub ? AS_OSD_SUB : AS_OSD_MAIN) + 8 * r);
    uint32_t w1 = tbl_word(s, (sub ? AS_OSD_SUB : AS_OSD_MAIN) + 8 * r + 4);
    uint32_t sw = tbl_word(s, AS_OSD_STRIDE + (sub ? 8 : 0) + 4 * (r / 2));
    uint32_t addr = tbl_word(s, (sub ? AS_OSD_SUB_ADDR : AS_OSD_ADDR) + 4 * r);
    uint32_t x0 = w0 & 0x1FFF, y0 = (w0 >> 13) & 0x1FFF;
    uint32_t x1 = w1 & 0x1FFF, y1 = (w1 >> 13) & 0x1FFF;
    unsigned depth = (w1 >> 28) & 3, mode = w1 >> 30;
    unsigned bpp = depth == 2 ? 4 : depth == 1 ? 2 : 1;
    uint32_t stride = (((r & 1) ? sw >> 16 : sw) & 0xFFF) + 1;
    uint8_t yv[16], uv[16], vv[16], av[16];
    uint8_t bm[MAX_W / 2], row[MAX_W];

    if (!mode || !addr || x1 < x0 || y1 < y0 || depth == 3) {
        return;
    }
    if (addr < 0x40000000) {
        addr += 0x80000000;         /* the DDR the driver's mask took off */
    }
    if (x1 - x0 + 1 > MAX_W || stride > sizeof(bm)) {
        qemu_log_mask(LOG_GUEST_ERROR, "ak-isp: %s OSD region %u (%u wide, "
                      "stride %u) is larger than modelled\n",
                      sub ? "sub" : "main", r, x1 - x0 + 1, stride);
        return;
    }
    for (unsigned k = 0; k < 16; k++) {
        uint32_t c = tbl_word(s, AS_OSD_CTAB + 4 * k);

        av[k] = c >> 24;
        yv[k] = c >> 16;
        uv[k] = c >> 8;
        vv[k] = c;
    }
    for (uint32_t y = y0; y <= y1 && y < h; y++) {
        uint32_t n = MIN(x1 + 1, w) - MIN(x0, w);

        if (!n) {
            break;
        }
        dma_memory_read(&address_space_memory,
                        addr + (hwaddr)(y - y0) * stride, bm, stride,
                        MEMTXATTRS_UNSPECIFIED);
        dma_memory_read(&address_space_memory, p->y + (hwaddr)y * w + x0,
                        row, n, MEMTXATTRS_UNSPECIFIED);
        for (uint32_t i = 0; i < n; i++) {
            unsigned k = aspen_osd_px(bm, i, bpp);

            row[i] = (yv[k] * av[k] + row[i] * (255 - av[k])) / 255;
        }
        dma_memory_write(&address_space_memory, p->y + (hwaddr)y * w + x0,
                         row, n, MEMTXATTRS_UNSPECIFIED);

        /* chroma, NV12 (aspen writes it interleaved), from the top-left
         * pixel of each 2x2 block inside the region */
        if ((y & 1) || y / 2 >= h / 2 || !p->u || w < 2) {
            continue;
        }
        uint32_t c0 = (x0 + 1) / 2, c1 = MIN(x1 / 2, w / 2 - 1);

        if (c0 > c1) {
            continue;
        }
        uint32_t m = 2 * (c1 - c0 + 1);
        hwaddr pa = p->u + (hwaddr)(y / 2) * w + 2 * c0;

        dma_memory_read(&address_space_memory, pa, row, m,
                        MEMTXATTRS_UNSPECIFIED);
        for (uint32_t i = 0; i < m; i++) {
            unsigned k = aspen_osd_px(bm, 2 * (c0 + i / 2) - x0, bpp);
            uint8_t col = (i & 1) ? vv[k] : uv[k];

            row[i] = (col * av[k] + row[i] * (255 - av[k])) / 255;
        }
        dma_memory_write(&address_space_memory, pa, row, m,
                         MEMTXATTRS_UNSPECIFIED);
    }
}

static bool write_channel(AkIspState *s, unsigned buf, bool sub,
                          uint32_t fw, uint32_t fh)
{
    uint32_t cut1 = tbl_word(s, 4);
    uint32_t w, h;
    AkIspPlanes p;

    if (!channel_on(s, sub)) {
        return false;
    }
    channel_size(s, sub, &w, &h);
    if (!w || !h) {
        return false;
    }
    if (w > MAX_W || h > MAX_H) {
        qemu_log_mask(LOG_GUEST_ERROR, "ak-isp: %s channel %ux%u is "
                      "larger than modelled\n", sub ? "sub" : "main", w, h);
        return false;
    }
    if (!s->aspen && (!(cut1 & 0x1FFF) || !((cut1 >> 16) & 0x1FFF))) {
        if (!s->warned_crop) {
            qemu_log_mask(LOG_GUEST_ERROR, "ak-isp: the crop window is "
                          "empty (block 1 word 1 = 0x%08x): nothing is "
                          "written\n", cut1);
            s->warned_crop = true;
        }
        return false;
    }
    buffer_planes(s, buf, sub, &p);
    write_picture(s, &p, s->aspen || (s->regs[REG_GEN_CTRL / 4] &
                         (sub ? GEN_SUB_UV_MODE : GEN_MAIN_UV_MODE)),
                  w, h, fw, fh);
    /* no picture written, as write_picture() skips it: nothing to draw on */
    for (unsigned r = 0; s->aspen && p.y && r < 4; r++) {
        ak_isp_osd_aspen(s, &p, w, h, sub, r);
    }
    for (unsigned r = 0; p.y && r < s->l->osd_regions; r++) {
        ak_isp_osd(s, &p, s->aspen || (s->regs[REG_GEN_CTRL / 4] &
                          (sub ? GEN_SUB_UV_MODE : GEN_MAIN_UV_MODE)),
                   w, h, sub, r);
    }
    return true;
}

static int next_enabled(uint32_t en, uint32_t from)
{
    for (int i = 1; i <= 4; i++) {
        uint32_t b = (from + i) % 4;

        if (en & (1u << b)) {
            return b;
        }
    }
    return -1;
}

static int64_t frame_ns(AkIspState *s)
{
    return NANOSECONDS_PER_SECOND / (s->fps ? s->fps : 15);
}

static void ak_isp_frame(void *opaque)
{
    AkIspState *s = opaque;
    uint32_t main_en = main_enables(s);
    uint32_t status = 0;
    uint32_t fw, fh;

    if (!(s->regs[REG_GEN_CTRL / 4] & GEN_ISP_ENABLE)) {
        return;
    }
    timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                        frame_ns(s));
    if (!sensor_frame(s, &fw, &fh)) {
        return;
    }

    if (!(main_en & (1u << s->cur))) {
        /* the buffer it is on was taken away: move on, write nothing */
        int n = next_enabled(main_en, s->cur);

        if (n < 0) {
            return;
        }
        s->cur = n;
    }

    /*
     * EV200: the sub channel's scaler line buffer is 640 pixels.  A wider
     * sub picture (enabled for this buffer) is not scaled: the core stops
     * completing frames, and stays so (OpenIPC/majestic#424: 800x448 on a
     * V3089-V2 stalled the ISP until a reboot; the stock libplat_vi refuses
     * a sub channel wider than 640).
     */
    if (!s->ev300 && !s->aspen && (sub_enables(s) & (1u << s->cur)) &&
        channel_on(s, 1)) {
        uint32_t sw, sh;

        channel_size(s, true, &sw, &sh);
        if (sw > 640) {
            if (!s->warned_sub) {
                qemu_log_mask(LOG_GUEST_ERROR, "ak-isp: EV200 sub channel "
                              "%ux%u is wider than its 640-pixel scaler: no "
                              "frames\n", sw, sh);
                s->warned_sub = true;
            }
            return;
        }
    }
    pattern_prepare(s, fw);
    ak_isp_light_frame(s);
    ak_isp_wb_frame(s);
    if (write_channel(s, s->cur, false, fw, fh)) {
        status |= ST_MAIN_DONE;
        ak_isp_write_stats(s, s->cur, fw, fh);
    }
    if ((sub_enables(s) & (1u << s->cur)) &&
        write_channel(s, s->cur, true, fw, fh)) {
        status |= ST_SUB_DONE;
    }
    if (s->ev300 && !s->warned_ch3 && channel_on(s, 2)) {
        qemu_log_mask(LOG_UNIMP, "ak-isp: channel 3 is not modelled\n");
        s->warned_ch3 = true;
    }
    s->frames++;
    /*
     * The picture is drawn on QEMU's main loop, where silicon draws it
     * beside the CPU: one that took longer than the frame left the next
     * frame due at once, and frames back to back held the main loop and
     * left the guest no time at all (majestic: "no encoder interrupt for
     * 3 s" while the encoder had been given nothing).  Half a frame is
     * the guest's after each, at the cost of the frame rate on a host
     * that cannot keep up.
     */
    {
        int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

        if (timer_expire_time_ns(s->timer) < now + frame_ns(s) / 2) {
            timer_mod(s->timer, now + frame_ns(s) / 2);
        }
    }

    int n = next_enabled(main_en, s->cur);
    if (n >= 0) {
        s->cur = n;
    }
    s->regs[REG_STATUS / 4] &= ~((3u << ST_MAIN_ID_SHIFT) |
                                 (3u << ST_SUB_ID_SHIFT));
    s->regs[REG_STATUS / 4] |= status | ST_FRAME_ALL_DONE |
                               (s->cur << ST_MAIN_ID_SHIFT) |
                               (s->cur << ST_SUB_ID_SHIFT);
    ak_isp_update_irq(s);
}

/* The lens whose lanes reach the receiver: the switch picks it */
static DeviceState *aspen_lens(AkIspState *s, uint32_t *lens)
{
    *lens = s->sensor1 && s->sel ? 1 : 0;
    return *lens ? s->sensor1 : s->sensor0;
}

static bool aspen_mipi_on(AkIspState *s)
{
    return (s->mipi[MIPI_ENABLE / 4] & 1) && s->mipi[MIPI_STREAM / 4] == 1;
}

/* The selected sensor's frame period, as its registers set it */
static int64_t aspen_frame_ns(AkIspState *s)
{
    int64_t ns = s->sensor ? image_sensor_frame_ns(OBJECT(s->sensor)) : 0;

    return ns > 0 ? ns : frame_ns(s);
}

/*
 * A frame in two steps, as the driver takes it: at the target line the
 * slot each channel writes (STATUS 23:18, bit 16), at the end the picture
 * in that slot, its 0x404 bit cleared and bit 0.  In one-shot mode the
 * core then stops (GEN_CTRL bit 20 clear) until the next capture start.
 */
static void ak_isp_aspen_frame(void *opaque)
{
    AkIspState *s = opaque;
    uint32_t *st = &s->regs[REG_STATUS / 4];
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint32_t fw, fh, done = 0;
    int n;

    if (!(s->regs[REG_GEN_CTRL / 4] & GEN_ISP_ENABLE)) {
        s->in_frame = false;
        return;
    }
    if (!s->in_frame) {
        s->sensor = aspen_lens(s, &s->lens);
        /* the registers written for this frame take effect at its start */
        if (s->sensor) {
            image_sensor_frame_start(OBJECT(s->sensor));
        }
        if (!s->sensor || !aspen_mipi_on(s) ||
            !image_sensor_streaming(OBJECT(s->sensor)) ||
            !sensor_frame(s, &fw, &fh)) {
            /* nothing on the lanes: look again a frame later */
            timer_mod(s->timer, now + frame_ns(s));
            return;
        }
        n = main_enables(s) & (1u << s->cur) ? (int)s->cur
                                              : next_enabled(main_enables(s),
                                                             s->cur);
        if (n < 0) {
            /* no slot armed: this frame is dropped */
            timer_mod(s->timer, now + aspen_frame_ns(s));
            return;
        }
        s->cur = n;
        *st = (*st & ~ST_ID_MASK) | ST_TARGET_LINE |
              (s->cur << ST_MAIN_ID_SHIFT) | (s->cur << ST_SUB_ID_SHIFT) |
              (s->cur << 18);
        s->in_frame = true;
        ak_isp_update_irq(s);
        timer_mod(s->timer, now + aspen_frame_ns(s) / 8);
        return;
    }
    s->in_frame = false;
    /*
     * A lens reset or unclocked since the target line sends the rest of no
     * frame: no frame end, and the core looks for one again a frame later.
     */
    if (!image_sensor_streaming(OBJECT(s->sensor))) {
        timer_mod(s->timer, now + frame_ns(s));
        return;
    }
    if (sensor_frame(s, &fw, &fh)) {
        pattern_prepare(s, fw);
        ak_isp_light_frame(s);
        ak_isp_wb_frame(s);
        if ((main_enables(s) & (1u << s->cur)) &&
            write_channel(s, s->cur, false, fw, fh)) {
            done |= ST_MAIN_DONE;
            s->pregs[(REG_PP_BUF_EN - 0x400) / 4] &= ~(1u << (4 + s->cur));
            ak_isp_write_stats(s, s->cur, fw, fh);
        }
        if ((sub_enables(s) & (1u << s->cur)) &&
            write_channel(s, s->cur, true, fw, fh)) {
            done |= ST_SUB_DONE;
            s->pregs[(REG_PP_BUF_EN - 0x400) / 4] &= ~(1u << (12 + s->cur));
        }
    }
    s->frames++;
    s->lens_frames[s->lens]++;
    *st |= done | ST_FRAME_ALL_DONE;
    if (s->regs[REG_GEN_CTRL / 4] & GEN_CONTINUOUS) {
        n = next_enabled(main_enables(s), s->cur);
        if (n >= 0) {
            s->cur = n;
        }
        /* and half a frame is the guest's, as in ak_isp_frame() */
        timer_mod(s->timer, MAX(now + aspen_frame_ns(s) * 7 / 8,
                                qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                                aspen_frame_ns(s) / 2));
    } else {
        s->regs[REG_GEN_CTRL / 4] &= ~GEN_ISP_ENABLE;
    }
    ak_isp_update_irq(s);
}

/* GEN_CTRL bit 20: capture, or in one-shot mode one frame */
static void ak_isp_aspen_start(AkIspState *s, uint32_t old, uint32_t val)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (!(val & GEN_ISP_ENABLE)) {
        timer_del(s->timer);
        s->in_frame = false;
        return;
    }
    if ((old & GEN_ISP_ENABLE) && (val & GEN_CONTINUOUS)) {
        return;
    }
    if (timer_pending(s->timer)) {
        return;
    }
    if (val & GEN_CONTINUOUS) {
        int n = next_enabled(main_enables(s), 3);

        s->cur = n < 0 ? 0 : n;
    }
    s->warned_sensor = false;
    /* the next frame the sensor starts */
    timer_mod(s->timer, now + aspen_frame_ns(s) / 2);
}

static uint64_t ak_isp_read(void *opaque, hwaddr off, unsigned size)
{
    AkIspState *s = opaque;

    if (off == REG_STATUS && s->stuck_busy) {
        return s->regs[off / 4] | ST_UNDER_WORKING;
    }
    if (s->aspen && off >= 0x400 && off < 0x400 + AK_ISP_PREGS * 4) {
        return s->pregs[(off - 0x400) / 4];
    }
    if (off / 4 < AK_ISP_NREGS) {
        return s->regs[off / 4];
    }
    return 0;
}

static void ak_isp_start(AkIspState *s)
{
    /* ak_isp_vi_start_capturing(): the first enabled buffer */
    int n = next_enabled(main_enables(s), 3);

    s->cur = n < 0 ? 0 : n;
    s->warned_crop = s->warned_sensor = false;
    timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                        frame_ns(s));
}

static void ak_isp_write(void *opaque, hwaddr off, uint64_t val,
                         unsigned size)
{
    AkIspState *s = opaque;
    uint32_t old;

    if (s->aspen) {
        xm_regtrace("ak-isp", off, val);
        if (off >= 0x400 && off < 0x400 + AK_ISP_PREGS * 4) {
            s->pregs[(off - 0x400) / 4] = val;
            return;
        }
    }
    if (off / 4 >= AK_ISP_NREGS) {
        return;
    }
    old = s->regs[off / 4];

    switch (off) {
    case REG_STATUS:
        s->regs[REG_STATUS / 4] &= ~(val & s->l->st_w1c);
        ak_isp_update_irq(s);
        return;
    case REG_INTEN:
        s->regs[off / 4] = val;
        ak_isp_update_irq(s);
        return;
    case REG_GEN_CTRL:
        s->regs[off / 4] = val;
        if (s->aspen) {
            ak_isp_aspen_start(s, old, val);
            return;
        }
        if ((val & GEN_ISP_ENABLE) && !(old & GEN_ISP_ENABLE)) {
            ak_isp_start(s);
        } else if (!(val & GEN_ISP_ENABLE)) {
            timer_del(s->timer);
        }
        return;
    case REG_UPDATE:
        if (s->aspen) {
            if (val & UPDATE_LOAD) {
                ak_isp_load_table(s);
                s->regs[REG_STATUS / 4] |= ST_TABLE_LOADED;
            }
            s->regs[off / 4] = val & UPDATE_KEEP_A;
            ak_isp_update_irq(s);
            return;
        }
        if (val & UPDATE_LOAD) {
            /*
             * The AE zone weights (register block 2 words 3..18) are
             * fetched by a MODE_ALL load (bit 0) only: an AK3918EV200
             * kept metering with the old weights after AK_ISP_SET_WEIGHT
             * until something asked for a whole-table load
             * (OpenIPC/linux#392).  The rest of what the smaller loads
             * leave out is not known, and they fetch everything else.
             */
            uint32_t zw = s->ev300 ? 272 : 236;
            uint8_t keep[16 * 4];

            memcpy(keep, s->table + zw + 3 * 4, sizeof(keep));
            ak_isp_load_table(s);
            if (!(val & 1)) {
                memcpy(s->table + zw + 3 * 4, keep, sizeof(keep));
            }
            /*
             * REG_DMA_DONE (STATUS bit 15, its enable bit 15 too): the
             * fetch is done, at once here.  OpenIPC's EV300 / EV330 driver
             * waits for it after a MODE_ALL load before it starts capture
             * (isp2_wait_regtable(), OpenIPC/linux#932)
             */
            if (s->ev300) {
                s->regs[REG_STATUS / 4] |= ST_TABLE_LOADED;
                ak_isp_update_irq(s);
            }
        }
        /* the load bits clear themselves; EV300's MIPI fields stay */
        s->regs[off / 4] = s->ev300 ? val & UPDATE_MIPI : 0;
        return;
    default:
        s->regs[off / 4] = val;
        return;
    }
}

static const MemoryRegionOps ak_isp_ops = {
    .read = ak_isp_read,
    .write = ak_isp_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static uint64_t ak_mipi_read(void *opaque, hwaddr off, unsigned size)
{
    AkIspState *s = opaque;
    uint32_t v = off / 4 < AK_MIPI_NREGS ? s->mipi[off / 4] : 0;

    switch (off) {
    case MIPI_RESET:
        return v | MIPI_RESET_DONE;
    case MIPI_STATE:
        /* running, ready, StreamData, ProtData */
        return aspen_mipi_on(s) ? 1u << 31 | 1u << 8 | 3u << 4 | 3u : 0;
    }
    return v;
}

static void ak_mipi_write(void *opaque, hwaddr off, uint64_t val,
                          unsigned size)
{
    AkIspState *s = opaque;

    xm_regtrace("ak-mipi", off, val);
    if (off / 4 >= AK_MIPI_NREGS) {
        return;
    }
    if (off == MIPI_ERR1 || off == MIPI_ERR2) {
        s->mipi[off / 4] &= ~val;
    } else {
        s->mipi[off / 4] = val;
    }
}

static const MemoryRegionOps ak_mipi_ops = {
    .read = ak_mipi_read,
    .write = ak_mipi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/* The board's MIPI switch: high, the second sensor's lanes */
static void ak_isp_switch_sel(void *opaque, int n, int level)
{
    AkIspState *s = opaque;

    if (s->sel != !!level) {
        xm_regtrace("ak-isp-sel", 0, level);
    }
    s->sel = level;
}

static void ak_isp_reset(DeviceState *dev)
{
    AkIspState *s = AK_ISP(dev);

    timer_del(s->timer);
    /*
     * The filter is a part that moves, not a register: a reset leaves it
     * where it was, as a reboot does on a board, and only the coil's
     * watchdog stops (ak-gpio's reset brings the pads up as inputs).
     */
    timer_del(s->ircut_timer);
    memset(s->regs, 0, sizeof(s->regs));
    memset(s->table, 0, sizeof(s->table));
    s->cur = 0;
    s->frames = 0;
    memset(s->pregs, 0, sizeof(s->pregs));
    memset(s->mipi, 0, sizeof(s->mipi));
    memset(s->lens_frames, 0, sizeof(s->lens_frames));
    s->lens = 0;
    s->in_frame = false;
    if (s->aspen) {
        s->sensor = s->sensor0;
    }
    qemu_set_irq(s->irq, 0);
}

static void ak_isp_ircut_tick(void *opaque)
{
    AkIspState *s = opaque;

    qemu_log_mask(LOG_GUEST_ERROR, "ak-isp: IR-cut coil %s energised for "
                  "more than %u ms: on a board it would burn\n",
                  s->ircut_level[0] ? "0 (out)" : "1 (in)", s->ircut_max_ms);
}

static void ak_isp_ircut_log(AkIspState *s, int64_t now)
{
    qemu_log_mask(LOG_UNIMP, "ak-isp: IR-cut %s after a %" PRId64
                  " ms pulse\n", s->ircut_out ? "out" : "in",
                  (now - s->ircut_since_ns) / SCALE_MS);
}

/*
 * The bridge acts on both inputs together, when ak-gpio has set every line
 * of a write ("ircut-commit", wired to its "commit"): ak-gpio raises its
 * lines one at a time, so a write taking both pads from high to low passes
 * through "one high, one low" on the way, a pulse the silicon -- both bits
 * in one register -- never makes.  Judged then and there, so successive
 * writes are each a state of their own however close together they come,
 * and nothing is left pending between them.
 */
static void ak_isp_ircut_commit(void *opaque, int n, int level)
{
    AkIspState *s = opaque;
    bool was = s->ircut_seen[0] != s->ircut_seen[1];
    bool now = s->ircut_level[0] != s->ircut_level[1];
    int64_t t = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (!level || (s->ircut_level[0] == s->ircut_seen[0] &&
                   s->ircut_level[1] == s->ircut_seen[1])) {
        return;
    }
    if (s->ircut_single) {
        /* one pad: high holds the filter out, low lets the spring back */
        s->ircut_seen[0] = s->ircut_level[0];
        if (s->ircut_level[0]) {
            s->ircut_out = true;
            s->ircut_pulses++;
            s->ircut_since_ns = t;
        } else {
            s->ircut_out = false;
            qemu_log_mask(LOG_UNIMP, "ak-isp: IR-cut in after %" PRId64
                          " ms held out\n", (t - s->ircut_since_ns) / SCALE_MS);
        }
        return;
    }
    s->ircut_seen[0] = s->ircut_level[0];
    s->ircut_seen[1] = s->ircut_level[1];
    timer_del(s->ircut_timer);
    if (was) {
        ak_isp_ircut_log(s, t);     /* braked, or turned straight round */
    }
    if (now) {
        /* one side high, the other low: the coil carries current */
        s->ircut_out = s->ircut_level[0];
        s->ircut_pulses++;
        s->ircut_since_ns = t;
        if (s->ircut_max_ms) {
            timer_mod(s->ircut_timer,
                      t + s->ircut_max_ms * (int64_t)SCALE_MS);
        }
    }
}

/* "ircut" input @n went to @level: 0 takes the filter out, 1 puts it in */
static void ak_isp_ircut_set(void *opaque, int n, int level)
{
    AkIspState *s = opaque;

    s->ircut_level[n] = !!level;    /* acted on at the commit */
}

static char *ak_isp_get_ircut_pos(Object *obj, Error **errp)
{
    return g_strdup(AK_ISP(obj)->ircut_out ? "out" : "in");
}

static bool ak_isp_get_stuck_busy(Object *obj, Error **errp)
{
    return AK_ISP(obj)->stuck_busy;
}

static void ak_isp_set_stuck_busy(Object *obj, bool value, Error **errp)
{
    AK_ISP(obj)->stuck_busy = value;
}

/*
 * Not qdev properties: they are set while the guest runs (and by -global).
 * "light" is the scene's light in percent (above).
 */
static char *ak_isp_get_play(Object *obj, Error **errp)
{
    return g_strdup(AK_ISP(obj)->src_f ? AK_ISP(obj)->source : "");
}

/*
 * "play" (qom-set while the guest runs): a recording, as source= takes
 * one, played from the next frame on in place of what the ISP had; "" goes
 * back to the test pattern.  For a check that needs a scene the pattern
 * does not have (vertical motion: ingenic-avpu's L2 window) in a run whose
 * other checks read the pattern.
 */
/* source= becomes value ("" the test pattern); false: the old one stays */
static bool ak_isp_switch_source(AkIspState *s, const char *value,
                                 Error **errp)
{
    FILE *old_f = s->src_f;
    uint8_t *old_pic = s->src_pic;
    char *old_source = s->source;
    long old_first = s->src_first;
    uint32_t old_w = s->src_w, old_h = s->src_h;

    s->src_f = NULL;
    s->src_pic = NULL;
    s->source = g_strdup(value);
    s->src_w = s->src_h = 0;
    if (*value && !source_open(s, errp)) {
        if (s->src_f) {
            fclose(s->src_f);
        }
        g_free(s->src_pic);
        g_free(s->source);
        s->src_f = old_f;
        s->src_pic = old_pic;
        s->source = old_source;
        s->src_first = old_first;
        s->src_w = old_w;
        s->src_h = old_h;
        return false;
    }
    if (old_f) {
        fclose(old_f);
    }
    g_free(old_pic);
    g_free(old_source);
    return true;
}

/*
 * "play" (qom-set while the guest runs): a recording, as source= takes
 * one, played from the next frame on in place of what the ISP had; "" goes
 * back to the test pattern.  For a check that needs a scene the pattern
 * does not have (vertical motion: ingenic-avpu's L2 window) in a run whose
 * other checks read the pattern.
 */
static void ak_isp_set_play(Object *obj, const char *value, Error **errp)
{
    AkIspState *s = AK_ISP(obj);

    if (!ak_isp_switch_source(s, value, errp)) {
        return;
    }
    s->played = true;
    s->src_ok = false;
    s->src_index = 0;
}

static void ak_isp_init(Object *obj)
{
    AkIspState *s = AK_ISP(obj);

    object_property_add_bool(obj, "stuck-busy", ak_isp_get_stuck_busy,
                             ak_isp_set_stuck_busy);
    s->light = 100;
    object_property_add_uint32_ptr(obj, "light", &s->light,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_str(obj, "ircut-pos", ak_isp_get_ircut_pos, NULL);
    object_property_add_uint32_ptr(obj, "ircut-pulses", &s->ircut_pulses,
                                   OBJ_PROP_FLAG_READ);
    qdev_init_gpio_in_named(DEVICE(obj), ak_isp_ircut_set, "ircut", 2);
    qdev_init_gpio_in_named(DEVICE(obj), ak_isp_ircut_commit,
                            "ircut-commit", 1);
    qdev_init_gpio_in_named(DEVICE(obj), ak_isp_switch_sel, "switch-sel", 1);
    object_property_add_uint32_ptr(obj, "lens-frames0", &s->lens_frames[0],
                                   OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "lens-frames1", &s->lens_frames[1],
                                   OBJ_PROP_FLAG_READ);
    object_property_add_str(obj, "play", ak_isp_get_play, ak_isp_set_play);
    ak_isp_lin_init(s);
}

static void ak_isp_realize(DeviceState *dev, Error **errp)
{
    AkIspState *s = AK_ISP(dev);

    s->l = s->aspen ? &ak_isp_aspen : s->ev330 ? &ak_isp_ev330 :
           s->ev300 ? &ak_isp_ev300 : &ak_isp_ev200;
    if (s->ev330) {
        s->ev300 = true;        /* the EV300's core, in all but the table */
    }
    s->sensor0 = s->sensor;
    memory_region_init_io(&s->iomem, OBJECT(s), &ak_isp_ops, s, TYPE_AK_ISP,
                          AK_ISP_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(s), &s->irq);
    if (s->aspen) {
        memory_region_init_io(&s->mipi_mem, OBJECT(s), &ak_mipi_ops, s,
                              "ak-mipi", AK_MIPI_SIZE);
        sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->mipi_mem);
    }
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                            s->aspen ? ak_isp_aspen_frame : ak_isp_frame, s);
    s->ircut_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, ak_isp_ircut_tick, s);
    if (s->source && *s->source && !source_open(s, errp)) {
        if (s->src_f) {
            fclose(s->src_f);
            s->src_f = NULL;
        }
        return;
    }
}

static void ak_isp_unrealize(DeviceState *dev)
{
    AkIspState *s = AK_ISP(dev);

    timer_free(s->timer);
    timer_free(s->ircut_timer);
    if (s->src_f) {
        fclose(s->src_f);
    }
    g_free(s->src_pic);
    g_free(s->play_mig);
    s->play_mig = NULL;
}

static int ak_isp_pre_save(void *opaque)
{
    AkIspState *s = opaque;

    s->ircut_single_was = s->ircut_single;
    if (s->played) {
        g_free(s->play_mig);
        s->play_mig = g_strdup(s->src_f && s->source ? s->source : "");
        s->play_mig_len = strlen(s->play_mig) + 1;
    }
    return 0;
}

/* A migrated source= picks the recording up where the source VM was */
static int ak_isp_post_load(void *opaque, int version_id)
{
    AkIspState *s = opaque;
    uint32_t want = s->src_index;

    /* a frame past its target line ends on the lens it started on */
    if (s->aspen) {
        s->sensor = s->lens && s->sensor1 ? s->sensor1 : s->sensor0;
    }

    /*
     * The filter's levels, position and watchdog mean different things on a
     * bridge and on one pad: state saved with the one cannot be run with
     * the other.  Before version 6 there was only the bridge (on EV200,
     * ircut-gpios=42:41 restores such a state).
     */
    if (version_id < 6) {
        s->ircut_single_was = false;
    }
    if (s->ircut_fitted && s->ircut_single_was != s->ircut_single) {
        error_report("ak-isp: the state was saved with the IR-cut filter %s, "
                     "this machine has it %s: set ircut-gpios to match",
                     s->ircut_single_was ? "on one pad" : "on a coil bridge",
                     s->ircut_single ? "on one pad" : "on a coil bridge");
        return -EINVAL;
    }

    if (!s->src_f) {
        return 0;
    }
    fseek(s->src_f, s->src_first, SEEK_SET);
    s->src_index = 0;
    s->src_ok = false;
    while (s->src_index < want) {
        uint32_t before = s->src_index;

        source_next(s);
        if (!s->src_ok || s->src_index <= before) {
            break;      /* a shorter recording here: it went round */
        }
    }
    return 0;
}

static bool ak_isp_aspen_needed(void *opaque)
{
    return ((AkIspState *)opaque)->aspen;
}

static const VMStateDescription ak_isp_vmstate_aspen = {
    .name = TYPE_AK_ISP "/aspen",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = ak_isp_aspen_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_SUB_ARRAY(table, AkIspState, TBL_MAX_V6,
                                TBL_MAX - TBL_MAX_V6),
        VMSTATE_UINT32_ARRAY(pregs, AkIspState, AK_ISP_PREGS),
        VMSTATE_UINT32_ARRAY(mipi, AkIspState, AK_MIPI_NREGS),
        VMSTATE_BOOL(sel, AkIspState),
        VMSTATE_UINT32(lens, AkIspState),
        VMSTATE_UINT32_ARRAY(lens_frames, AkIspState, 2),
        VMSTATE_BOOL(in_frame, AkIspState),
        VMSTATE_END_OF_LIST()
    },
};

static bool ak_isp_ev330_needed(void *opaque)
{
    return ((AkIspState *)opaque)->ev330;
}

/* the EV330's table runs past the 3540 bytes versions 2..6 carry */
static const VMStateDescription ak_isp_vmstate_ev330 = {
    .name = TYPE_AK_ISP "/ev330",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = ak_isp_ev330_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_SUB_ARRAY(table, AkIspState, TBL_MAX_V6,
                                TBL_EV330 - TBL_MAX_V6),
        VMSTATE_END_OF_LIST()
    },
};

static bool ak_isp_play_needed(void *opaque)
{
    return ((AkIspState *)opaque)->played;
}

/* before the parent's post_load, which seeks to the migrated frame */
static int ak_isp_play_post_load(void *opaque, int version_id)
{
    AkIspState *s = opaque;
    Error *err = NULL;

    if (!s->play_mig || !s->play_mig_len ||
        s->play_mig[s->play_mig_len - 1]) {
        error_report("ak-isp: the migrated play source is malformed");
        return -EINVAL;
    }
    if (!ak_isp_switch_source(s, s->play_mig, &err)) {
        error_reportf_err(err, "ak-isp: the source played on the source VM, "
                          "'%s', does not open here: ", s->play_mig);
        return -EINVAL;
    }
    s->played = true;
    return 0;
}

static const VMStateDescription ak_isp_vmstate_play = {
    .name = TYPE_AK_ISP "/play",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = ak_isp_play_needed,
    .post_load = ak_isp_play_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(play_mig_len, AkIspState),
        VMSTATE_VBUFFER_ALLOC_UINT32(play_mig, AkIspState, 0, NULL,
                                     play_mig_len),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription ak_isp_vmstate = {
    .name = TYPE_AK_ISP,
    .version_id = 6,
    .minimum_version_id = 2,
    .pre_save = ak_isp_pre_save,
    .post_load = ak_isp_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, AkIspState, AK_ISP_NREGS),
        VMSTATE_UINT8_SUB_ARRAY(table, AkIspState, 0, TBL_MAX_V6),
        VMSTATE_UINT32(cur, AkIspState),
        VMSTATE_UINT32(frames, AkIspState),
        VMSTATE_TIMER_PTR(timer, AkIspState),
        VMSTATE_UINT32_V(src_index, AkIspState, 3),
        VMSTATE_UINT32_V(light, AkIspState, 4),
        VMSTATE_BOOL_ARRAY_V(ircut_level, AkIspState, 2, 5),
        VMSTATE_BOOL_ARRAY_V(ircut_seen, AkIspState, 2, 5),
        VMSTATE_BOOL_V(ircut_out, AkIspState, 5),
        VMSTATE_UINT32_V(ircut_pulses, AkIspState, 5),
        VMSTATE_INT64_V(ircut_since_ns, AkIspState, 5),
        VMSTATE_TIMER_PTR_V(ircut_timer, AkIspState, 5),
        VMSTATE_BOOL_V(ircut_single_was, AkIspState, 6),
        VMSTATE_END_OF_LIST()
    },
    .subsections = (const VMStateDescription * const []) {
        &ak_isp_vmstate_aspen,
        &ak_isp_vmstate_ev330,
        &ak_isp_vmstate_play,
        NULL
    },
};

static const Property ak_isp_props[] = {
    DEFINE_PROP_UINT32("fps", AkIspState, fps, 15),
    DEFINE_PROP_UINT32("wb-r", AkIspState, wb_r, 413),
    DEFINE_PROP_UINT32("wb-b", AkIspState, wb_b, 310),
    DEFINE_PROP_UINT32("ircut-max-ms", AkIspState, ircut_max_ms, 400),
    DEFINE_PROP_BOOL("ircut-single", AkIspState, ircut_single, false),
    DEFINE_PROP_BOOL("ircut", AkIspState, ircut_fitted, false),
    DEFINE_PROP_BOOL("ev300", AkIspState, ev300, false),
    DEFINE_PROP_BOOL("aspen", AkIspState, aspen, false),
    DEFINE_PROP_BOOL("ev330", AkIspState, ev330, false),
    DEFINE_PROP_LINK("sensor1", AkIspState, sensor1, TYPE_DEVICE,
                     DeviceState *),
    DEFINE_PROP_STRING("source", AkIspState, source),
    DEFINE_PROP_LINK("sensor", AkIspState, sensor, TYPE_DEVICE,
                     DeviceState *),
};

static void ak_isp_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = ak_isp_realize;
    dc->unrealize = ak_isp_unrealize;
    dc->vmsd = &ak_isp_vmstate;
    device_class_set_legacy_reset(dc, ak_isp_reset);
    device_class_set_props(dc, ak_isp_props);
}

static const TypeInfo ak_isp_info = {
    .name          = TYPE_AK_ISP,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(AkIspState),
    .instance_init = ak_isp_init,
    .class_init    = ak_isp_class_init,
};

static void ak_isp_register_types(void)
{
    type_register_static(&ak_isp_info);
}

type_init(ak_isp_register_types)
