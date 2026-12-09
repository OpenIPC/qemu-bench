/*
 * Novatek NA51103 (NT98331) VCAP316 video capture ("nvt,vcap316",
 * 0x2_F0700000 / 0xF0700000 in AArch32, SPI 4), as the vendor's
 * vcap316_common.ko and OpenIPC's open_vcap316 drive it: the register file,
 * the sync-timer tick that is its interrupt, the timestamp timer, and the
 * link-list (LLI) engine that captures a frame per path, and the capture
 * pipeline of each path (crop, privacy masks, scaler, target crop, border,
 * DMA) and the motion detection, on a test-pattern camera.
 *
 *   0x00000 + ch*0x240  per-channel registers (16 channels, 4 paths each):
 *            +0x000 SUBCH halfword a path (bit 1 run, 11 YUV420, 12 no DMA)
 *            +0x018 DMA_W halfword a path (line width in pixels)
 *            +0x190 TC_X / TC_Y a path (x/y start [11:0], end [27:16])
 *            +0x1B0 DMA_ADDR0, ADDR1, SKIP (bytes after a line), UVOFS
 *            +0x230 LL_CUR / +0x238 LL_NEXT halfword a path (slot*8)
 *   0x06000  VI ports (VI_CH_CFG bit 4 progressive, VI_CH_SIZE w/h)
 *   0x06400  GCTRL0: bit 3 holds the timers
 *   0x06404  GCTRL1: bit 24 capture enable, 28 single fire (reads 0),
 *            bits 8..10 DMA stop requests (answered in 0x6618 bits 2/10/18)
 *   0x06408  channel enable, a bit a channel
 *   0x06410  path stop, 4 bits a channel (cancels the frame in flight)
 *   0x06458  timestamp divider: 0x6704 counts at 12 MHz / (n + 1)
 *   0x0645C  timestamp preset
 *   0x06468  sync divider: a tick (0x664C bit 16) every (n + 1) / 12 MHz
 *   0x06500  status masks 0x6500..0x655C, 1 = masked; SPI 4 = any
 *            flag 0x6600..0x665C & ~its mask
 *   0x06600  status flags, write 1 to clear (0x6600..0x667C, 0x6718);
 *            those from 0x6660 have no mask and raise no interrupt
 *            0x663C bit ch: a frame of channel ch ended
 *   0x10000  LLI SRAM: 0xE00 slots {DATA, CTRL}; CTRL [31:29] opcode
 *            (0 NULL, 1 STATUS0, 2 UPDATE, 3 STATUS1, 4 NEXT_LLI,
 *            5 NEXT_CMD), [28:24] channel, [23:20] byte enables or
 *            [23:22] path, [19:0] register offset or [16:0] target
 *
 * VI timing: each channel runs at its input's rate -- an interlaced VI
 * channel (VI_CH_CFG bit 4 clear) of 240 / 480 lines is NTSC (30 frames,
 * 60 fields), of 288 / 576 lines PAL (25 / 50); otherwise the rate of the
 * AHD camera's format (the receiver's fps), or the "fps" property.  An
 * interlaced channel captures field by field: at each field the paths with
 * a frame in flight get that field's lines (field 0 to ADDR0, field 1 to
 * ADDR1; a path whose ADDR1 is ADDR0 takes field 0 only), and the frame
 * ends with the second field.  At a frame end, for each enabled channel,
 * the frames in flight complete -- their STATUS0 / STATUS1 slots are
 * overwritten (ready, frame counter, measured size; the timestamp; the
 * channel and path) and 0x663C bit ch is set -- and then every path loads
 * its next frame: the commands run from LL_NEXT (LL_CUR set to it) up to a
 * NEXT_LLI, which becomes LL_NEXT, or a NULL, which parks the path (its
 * masked write of 0 to the SUBCH halfword stops it).  SUBCH bit 8
 * (compressed, SCE) with 4:2:0 writes the nvt-sce.h stand-in (both
 * chips): the picture's width w is the target crop's (and the border),
 * each line kept in ((w + 31) & ~31) * 3 / 4 bytes, the lines DMA_W +
 * SKIP apart (the driver's compressed line, (w / 32) * 24, and HDAL's
 * SCE line offset), the CbCr lines at UVOFS -- inside the buffer HDAL
 * sizes at 3/4 of the plain picture; nvt-engine's VPEs and OSG and
 * nvt-h26x read it back.  (Written plain, NA51103's NVR live views and
 * main streams ran a quarter of a picture into the next buffer of the
 * pool.)  A 4:2:2 SCE output is written plain.
 *
 * The camera: Y = (x + y) & 0xFF at camera pixel x, frame line y (field f
 * of an interlaced input is lines 2r + f).  On a channel with motion
 * detection on (0x6438 bit ch) a 32x32 white square (Y 0xEB) moves 32
 * pixels right each frame (x = 16 + (n % 8) * 32, y = 16, n the frame
 * counter).  The chroma marks the path: Cb = 0x40 + camera * 8 + p * 2,
 * Cr = n & 0xFF.  The VI's horizontal pre-scale (VI_CH_CFG [17:16]: 2:1
 * average, 2:1 skip, 4:1 skip; [18] DS2, 2:1 skip more) takes the camera's
 * pixels to the VI_CH_SIZE width.
 *
 * With picture=FILE (an 8-bit P6 PPM) every camera shows that still scene
 * instead: the camera's frame is the picture scaled to the VI_CH_SIZE
 * width and the frame's lines (nearest pixel), in YUV by full-range
 * BT.601, chroma included; the square is not drawn.  With picture-alt=FILE
 * (the same size) and picture-period=N the cameras show picture for N
 * seconds of virtual time, then picture-alt for N, and so on: people
 * coming and going for the boards' detectors (motion detection sees the
 * change).
 *
 * A path (SUBCH bit 1, bit 12 clear) then writes, per field:
 *   - the source crop SC (+0x68 x / width, +0x6C y / height a path, field
 *     lines; 0 sizes: the whole picture);
 *   - the privacy masks (+0x28 + w * 8, 8 windows, NA51068 16): MASK_X
 *     [11:0] x start, [14:12] palette colour, [27:16] x end; MASK_Y [11:0]
 *     y start (field lines), [14:12] alpha 0..7 = 0, 25, 37.5, 50, 62.5,
 *     75, 87.5, 100 % of the colour, [27:16] y end, [31:28] the paths it is
 *     drawn in; in the source's coordinates, in window order, an x end of 0
 *     an empty window;
 *   - the scaler SD (+0x88 a path, 0x20 apart): from the crop to SD_OUT
 *     (+0x08 a path, w / h), SUBCH bit 0 or an SD_OUT of 0 bypassing it; a
 *     symmetric 7-tap low-pass c0 c1 c2 c3 c2 c1 c0 of SD_HCOEF / SD_VCOEF
 *     (10-bit signed, normalised by their sum), then linear interpolation
 *     at x * SD_STEP / 4096 (4.12, horizontal [15:0], vertical [31:16]);
 *     SD_CTRL, SD_DIV and SD_AVG are not used;
 *   - the target crop TC of the scaled picture (TC_Y [31:30] 2 / 3: to
 *     16..235 / 0..255 range), the border extension around it (below) and
 *     the DMA: YUV422 UYVY (or YUV420 semi-planar, Y then the chroma
 *     pairs at UVOFS, a row of them from a field's even luma rows),
 *     DMA_W pixels a line, SKIP bytes after each.  The pairs are CbCr
 *     (NV12), or with yuv420-nv21=on CrCb (NV21): the NA51068 / NA51103
 *     machines set it, HDAL's YUV420 on those chips being NV21 (NT9832x
 *     SDK vendor_common.h: VENDOR_COMMON_PXLFMT_YUV420_TYPE is
 *     VENDOR_YUV420SP_TYPE_NV21, "'HD_VIDEO_PXLFMT_YUV420' type in this
 *     platform"), which the capture writes as it is: the drivers set the
 *     H.26x encoder's SourceCbCrIv (CrCb) and the JPEG codec's source
 *     uv swap for the pictures it captures, and NUE2's NV21 input mode
 *     for the VPE's copies of them, with no swap anywhere in between.
 *
 * Border extension (SUBCH bit 14): EXT_V (C+0x200 + p*8: [2:0] palette
 * colour, [23:16] top, [31:24] bottom lines a field) and EXT_H (+4: left,
 * right pixels) put the palette colour around the picture; DMA_W is then
 * the whole width, the target crop the picture's lines.
 *
 * Motion detection, for a channel with 0x6438 bit ch set, at each frame
 * end, on the field 0x14C [1:0] picks (0 / 1 field 0, 2 field 1, 3 every
 * second frame), over the region C+0x138 (x / y start) / C+0x13C (MB size,
 * x_num - 1, y_num - 1).  For each MB, at the level its LVL entry
 * (C+0x1F4: 64-byte rows, 2 bits a MB) selects, with that level's
 * parameters (C+0x150 + level * 0x10):
 *   - bit 1 (difference event): every period-th MD frame (0x144 [11:8],
 *     0 as 1; the bits hold in between), the mean absolute difference
 *     from the MD frame of the update before (x 16: the sum x DxDy, 0x140
 *     [15:0], / 512) above GM_MD2 (+C [17:6]);
 *   - bit 0 (learning event): the MB's mean luma against a mixture of up
 *     to three Gaussians (Zivkovic's adaptive mixture, see md_mog():
 *     alpha +0 [14:0] and one minus alpha [30:16], TB +4 [5:1] and TG
 *     [15:11] the squared Mahalanobis thresholds of background and of a
 *     component taking the sample, TBG 0x140 [30:16] the background
 *     ratio, prune +4 [31:16] (alpha x CT x 32), sigma [10:6] a new
 *     component's deviation, the initial weight +C [31:18]), foreground
 *     when no background component is within TB of it and it is at
 *     least the luma difference threshold (+8 [7:0]) from the nearest;
 *     or its texture (mean absolute neighbour difference) against the
 *     texture model when it differs by more than the texture difference
 *     (+8 [26:16]), the larger is above the texture threshold (+8
 *     [31:27], +C [5:0]) and min * 128 < ratio (+8 [15:8]) * max.  With
 *     model update (+4 [0]) a foreground MB's models do not learn.  The
 *     GAU record (C+0x1F0, 32 bytes a MB): [0] components, [2 + 6k]
 *     component k's weight (Q15), mean x 16, variance x 16; [20] texture
 *     x 16; [22] / [24] foreground / background frames; [28] frames.
 *     When more than the scene-change share (0x144 [31:24] / 256) of the
 *     MBs is foreground, every model starts again: scene change, STATUS1
 *     bit 17, 0x6628.
 *   - Tamper (vcap_tamper(), 0x144 [16] the type, 0x148 the thresholds):
 *     intensity-based, the MBs whose mean is under 0x148 [23:16];
 *     edge-based, those whose edge strength (the luma differences from
 *     the means of the MBs to the right and below) is under [7:0]; at
 *     least the window threshold ([31:24] / [15:8], in 128ths of the
 *     region; over 128 off) of them: tamper, STATUS1 bit 18, 0x662C.  The
 *     camera's ramp has edges (16 + 16 a 16-pixel MB); a covered or
 *     fogged camera (the "cover" / "fog" properties, a bit a camera, set
 *     at any time: black, flat Y 0x80) has none.
 * The events go to EVT (C+0x1F8, 64-byte rows), active low: a 0 bit is
 * the event, 1 none (the vendor's user-space reader, vendor_md_get_result()
 * in libvendor_cv, the App's libhdal and Sofia, returns the inverted bit
 * of the event type: bit 0 learning-based, bit 1 difference-based; MBs
 * past the region read 1).  The GAU trailer word
 * (C+0x1F0 + MBs * 32) counts the MD frames; STATUS1 gets bits 13, 16 and
 * 21 (MD DMA done, MD done, MD ran) and 0x6630 / 0x6634 bit ch are set.  A
 * 0x643C bit restarts it (no previous frame, every model new).
 *
 * NA51068 (NT98321/NT98323, "nvt,vcap316" at 0xF9D00000, SPI 5) has the
 * same block with another per-channel layout; the property na51068=on
 * selects it: channels 0x280 apart, 16 mask windows (0x28..0xA7) moving
 * every block from the source crop on up by 0x40 (TC C+0x1D0, DMA
 * C+0x1F0, MD region C+0x178, MD DMA C+0x230, EXT C+0x240), LL_CUR /
 * LL_NEXT at C+0x260 / C+0x268, a 0x18000 window and the LLI SRAM to its
 * end.  Offsets below and in the code are NA51103's; ch_off() maps them.
 *
 * Register behaviour: OpenIPC opennovatek drivers/na51103/docs/vcap316-hw.md
 * (NA51068: drivers/na51068/docs/vcap316-68.md).
 *
 * Video source (the "ahd" links ahd, ahd1 .. ahd3: xm-ahd receivers such as
 * nvp6158, chip 0 .. 3 of the board; the nt98331 and nt98321 / nt98323
 * machines set them).  VI v (channels 4v .. 4v + 3) has two ports: port
 * 0 takes the BT.656 pad XCAP x its input mux selects, port 1 that pad or
 * the second pad of its pair (below).  The VI's TDM mode (VI_CTRL [2:0])
 * says which port and time slot a channel is (vcap_camera()): bypass and
 * 4-channel mux, slot ch % 4 of port 0; 2CH_DUALEDGE, ch 4v of port 0's
 * rising edge (slot 0) and 4v + 2 of port 1 latching the falling one
 * (slot 1) -- the rising one again unless port 1 runs on its own clock;
 * 2CH_MUX, 4v / 4v + 2 slots 0 / 1 of port 0; the two-port modes,
 * channels 4v + 2 / + 3 from port 1's slots.  The channel is then the
 * camera that the receiver port wired to that pad sends in that slot, as
 * the receiver's driver programmed its port (nvp6158: bank 1 0xC0 + 2 *
 * port; tp2830: 0xF6 + port, 0x50 + port).
 * The camera's Cb is 0x40 + (chip * 4 + camera) * 8 + p * 2.  A channel
 * whose slot carries no camera, or whose VI has no pad, captures black
 * (Y 0x10, Cb / Cr 0x80) -- the frames still complete, so the driver's job
 * flow runs.  Without a link every channel is its own camera.
 *
 *   - The wiring is the "xcap" property, a byte a pad (x * 8): chip << 4 |
 *     receiver port, 0xFF for a pad without one.  Default 0x03020100:
 *     chip 0's port n on XCAP n.  The machines set their boards'.
 *   - The input mux: NA51103 takes XCAP v for VI v (its 0x6208 words are
 *     not modelled: port 1 is taken to be on its own clock, and a BT.1120
 *     VI to have its high byte).  NA51068 selects it in TOP (the
 *     "top-mux" address, TOP 0xC0, a nibble a VI: the kernel's
 *     pinmux_config_vcapint, which the driver sets from HOST_INIT's
 *     vi_src): 0 the VI's own XCAP v, 1 XCAP 0 for VI 2 and XCAP 1 for VI
 *     3, 2 .. 4 a BT.1120 pair (XCAP 0 + 1 for VI 0 / 1, 2 + 3 for VI 2 /
 *     3; port 0 its first pad).  Without top-mux (and on NA51103) VI v
 *     reads XCAP v.
 *   - Port 1 on NA51068: VCAP 0x647C byte v, as vcap_plat_vi_init sets it
 *     per VI mode (vcap_plat_set_vi_clk_src / _data_src): bits 1 and 6 its
 *     own clock (else port 0's), bits 2 and 5 the pair's high byte (only
 *     5: its own pad on its own clock, the vendor's BT.656; neither: port
 *     0's data).  A BT.1120 channel (VI_CH_CFG [2:0] 1, or 7 dual edge)
 *     needs the high byte -- without it, black -- and a source on the
 *     pair: the AHD receivers send BT.656 (black); without a link, the
 *     pattern.  0x6478 and the other 0x647C bits (clock delay, invert,
 *     data swap) are pad timing: stored, no effect.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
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
#include "system/qtest.h"
#include "system/runstate.h"
#include "qemu/main-loop.h"
#include "qemu/queue.h"
#include "qemu/thread.h"
#include "qemu/rcu.h"
#include "hw/arm/xiongmai.h"
#include "hw/misc/nvt-sce.h"

#define TYPE_NVT_VCAP316 "nvt-vcap316"
OBJECT_DECLARE_SIMPLE_TYPE(NvtVcap316State, NVT_VCAP316)

#define VCAP_SIZE           0x1A000
#define VCAP_REGS           0x17000     /* what the driver maps */
#define VCAP_REGS_68        0x18000     /* NA51068: the DT window */
#define VCAP_CHS            16
#define VCAP_PATHS          4
#define VCAP_AHDS           4       /* receivers, 4 channels each */
#define VCAP_XCAPS          4       /* BT.656 pads */
#define CH_STRIDE           0x240
#define CH_STRIDE_68        0x280
#define CH(ch, off)         ch_off(s, ch, off)

#define VI_CTRL(vi)         (0x6000 + (vi) * 0x28)
#define VI_CH_CFG(ch)       (0x6000 + ((ch) / 4) * 0x28 + 0x08 + ((ch) % 4) * 8)
#define VI_INMUX            0x647C      /* NA51068: a byte a VI */
#define INMUX_P1_CLK        0x42        /* port 1 on its own clock */
#define INMUX_P1_HI8        0x24        /* port 1 the pair's high byte */
#define VI_CH_SIZE(ch)      (VI_CH_CFG(ch) + 4)
#define GCTRL0              0x6400
#define GCTRL0_TIMER_HOLD   (1u << 3)
#define GCTRL1              0x6404
#define GCTRL1_DMA_STOP     (7u << 8)
#define GCTRL1_CAPTURE      (1u << 24)
#define GCTRL1_SINGLE_FIRE  (1u << 28)
#define CH_EN               0x6408
#define PATH_STOP0          0x6410
#define PATH_STOP1          0x6414
#define TS_DIV              0x6458
#define TS_PRESET           0x645C
#define SYNC_DIV            0x6468
#define MASK_BASE           0x6500
#define FLAG_BASE           0x6600
#define FLAG_END            0x667C
#define FLAG_IRQ_END        0x665C      /* the last flag with a mask */
#define FLAG_DMA            0x6618
#define FLAG_DMA_STOPPED    0x00040404
#define FLAG_FRAME_END      0x663C
#define FLAG_SYNC           0x664C
#define FLAG_SYNC_TICK      (1u << 16)
#define FLAG_6718           0x6718
#define TS_NOW              0x6704
#define CH_2ND_EN           0x6734
#define HW_CAPABILITY       0x67DC
#define MD_EN               0x6438
#define MD_RESET            0x643C
#define FLAG_MD_TAMPER      0x662C
#define FLAG_MD_DONE        0x6630
#define FLAG_MD_DMA_DONE    0x6634
#define MD_PARAM_140        0x140       /* DxDy [15:0], TBG */
#define MD_PARAM_144        0x144       /* period, tamper type, scene change */
#define MD_OUT_MODE         0x14C
#define MD_LEVEL(l)         (0x150 + (l) * 0x10)
#define MD_GAU_REC          32
#define OBJ_SZ              32          /* the moving square */
#define MD_PARAM_148        0x148       /* tamper thresholds */
#define FLAG_MD_SCENE       0x6628
#define MD_STS_SCENE        (1u << 17)  /* STATUS1: scene change */
#define MD_STS_TAMPER       (1u << 18)  /* STATUS1: tamper */
#define SCENE_COVER         1           /* a covered lens: black */
#define SCENE_FOG           2           /* a fogged lens: no detail */
#define OBJ_Y               0xEB
#define LLI_BASE            0x10000

#define OP_NULL             0
#define OP_STATUS0          1
#define OP_UPDATE           2
#define OP_STATUS1          3
#define OP_NEXT_LLI         4
#define OP_NEXT_CMD         5

#define SUBCH_BYPASS        (1u << 0)
#define SUBCH_RUN           (1u << 1)
#define SUBCH_SCE           (1u << 8)
#define SUBCH_YUV420        (1u << 11)
#define SUBCH_NO_DMA        (1u << 12)
#define SUBCH_EXT           (1u << 14)

#define TCLK_HZ             12000000ULL
#define MAX_CMDS            1024        /* a list longer than this is a loop */

typedef struct VcapViTick {
    NvtVcap316State *s;
    int ch;
} VcapViTick;

typedef struct VcapWork VcapWork;

struct NvtVcap316State {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *tick;            /* the sync timer */
    QEMUTimer *vi_tick[VCAP_CHS];   /* a channel's fields / frames */
    QEMUTimer *frame;           /* version 1's frame timer: loaded, unused */
    VcapViTick vt[VCAP_CHS];
    uint32_t fps;
    uint32_t cover, fog;        /* cameras covered / fogged, a bit each */
    char *picture, *picture_alt;    /* still scenes instead of the ramp */
    uint32_t picture_period;    /* seconds a scene, picture-alt set */
    uint8_t *pics[2];           /* their Y, Cb, Cr planes, pic_w x pic_h */
    uint32_t pic_w, pic_h;
    uint32_t md_ppic[VCAP_CHS];     /* the reference frame's scene */
    bool na51068;               /* NA51068's per-channel layout */
    bool nv21;                  /* 4:2:0 chroma Cr first (yuv420-nv21) */
    uint32_t regs_size;         /* the window: registers, LLI SRAM to its end */
    Object *ahd[VCAP_AHDS];     /* the video sources (chip 0 .. 3), or NULL */
    uint32_t xcap;              /* XCAP x: chip << 4 | port (byte x), 0xFF */
    uint64_t top_mux;           /* NA51068: TOP's VI source word, 0 none */
    uint32_t md_prev[VCAP_CHS];     /* the previous MD frame + 1, 0 none */
    uint32_t md_cam[VCAP_CHS];      /* its camera + 2 (1 no video) */
    uint32_t md_seq[VCAP_CHS];      /* MD frames, for output mode 3 */
    uint32_t md_ran[VCAP_CHS];      /* MD ran at this frame end */
    uint32_t md_sts[VCAP_CHS];      /* its scene change / tamper bits */
    uint32_t md_dseq[VCAP_CHS];     /* MD frames since the restart */
    uint32_t md_pscene[VCAP_CHS];   /* the reference frame's camera state */
    uint32_t field[VCAP_CHS];       /* interlaced: the field coming next */
    struct VcapMdCache *md_cache[VCAP_CHS]; /* not migrated: rebuilt */
    /* picture= and the pattern's luma; a path's, a field each */
    struct VcapPicCache *pic_cache[VCAP_CHS * VCAP_PATHS * 2];
    uint32_t regs[VCAP_SIZE / 4];
    uint32_t ts_base;           /* 0x6704 at ts_base_ns */
    int64_t ts_base_ns;
    uint32_t frame_cnt[VCAP_CHS];
    /* the frame each path has in flight, as loaded */
    uint32_t busy[VCAP_CHS * VCAP_PATHS];
    uint32_t s0[VCAP_CHS * VCAP_PATHS], s1[VCAP_CHS * VCAP_PATHS];
    uint32_t subch[VCAP_CHS * VCAP_PATHS];
    uint32_t addr0[VCAP_CHS * VCAP_PATHS], addr1[VCAP_CHS * VCAP_PATHS];
    uint32_t skip[VCAP_CHS * VCAP_PATHS], uvofs[VCAP_CHS * VCAP_PATHS];
    uint32_t width[VCAP_CHS * VCAP_PATHS], height[VCAP_CHS * VCAP_PATHS];
    uint32_t ext_l[VCAP_CHS * VCAP_PATHS], ext_r[VCAP_CHS * VCAP_PATHS];
    uint32_t ext_t[VCAP_CHS * VCAP_PATHS], ext_b[VCAP_CHS * VCAP_PATHS];
    uint32_t ext_c[VCAP_CHS * VCAP_PATHS];

    /*
     * async: a field's pixel work on the worker thread.  lock guards todo,
     * done, busy_work and quit; the picture caches belong to the worker
     * while it runs (reset and VM stop wait for it first).
     */
    bool async;
    uint32_t gen;                   /* a reset forgets work of other gens */
    uint32_t inflight[VCAP_CHS];    /* fields submitted, not taken back */
    QemuThread worker;
    QemuMutex lock;
    QemuCond wake, idle;
    QSIMPLEQ_HEAD(, VcapWork) todo;
    QSIMPLEQ_HEAD(, VcapWork) done;
    bool busy_work, quit, started;
    QEMUBH *bh;
    VMChangeStateEntry *vmse;
};

/* a channel register, given by its NA51103 offset, in this chip's layout */
static hwaddr ch_off(NvtVcap316State *s, int ch, hwaddr off)
{
    if (!s->na51068) {
        return ch * CH_STRIDE + off;
    }
    if (off >= 0x230 && off < 0x240) {
        off += 0x30;            /* LL_CUR / LL_NEXT */
    } else if (off >= 0x68) {
        off += 0x40;            /* after the 8 more mask windows */
    }
    return ch * CH_STRIDE_68 + off;
}

static uint32_t *reg(NvtVcap316State *s, hwaddr off)
{
    return &s->regs[off / 4];
}

static uint32_t half(NvtVcap316State *s, hwaddr off)
{
    return (*reg(s, off & ~3) >> ((off & 2) * 8)) & 0xFFFF;
}

static void set_half(NvtVcap316State *s, hwaddr off, uint32_t v)
{
    uint32_t sh = (off & 2) * 8, *r = reg(s, off & ~3);

    *r = (*r & ~(0xFFFFu << sh)) | (v & 0xFFFF) << sh;
}

static uint32_t ts_now(NvtVcap316State *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint64_t per_ns = (*reg(s, TS_DIV) + 1ULL) * NANOSECONDS_PER_SECOND / TCLK_HZ;

    if (*reg(s, GCTRL0) & GCTRL0_TIMER_HOLD || !per_ns) {
        return s->ts_base;
    }
    return s->ts_base + (now - s->ts_base_ns) / per_ns;
}

static void vcap_update_irq(NvtVcap316State *s)
{
    uint32_t pending = 0;
    hwaddr i;

    /*
     * 24 masks pair with the flags 0x6600..0x665C (vendor
     * vcap_dev_set_reg_default masks exactly 0x6500..0x655C).  The words
     * above -- measure done, 0x6668 / 0x666C which the vendor LLI update
     * lists set, the LL id -- are polled only: taken as sources with the
     * unwritten 0x6560.. masks they held SPI 4 high for good.
     */
    for (i = 0; i <= FLAG_IRQ_END - FLAG_BASE; i += 4) {
        pending |= *reg(s, FLAG_BASE + i) & ~*reg(s, MASK_BASE + i);
    }
    qemu_set_irq(s->irq, pending != 0);
}

/* ---- the sync tick ---- */

static void vcap_tick_arm(NvtVcap316State *s)
{
    uint32_t div = *reg(s, SYNC_DIV);

    if (*reg(s, GCTRL0) & GCTRL0_TIMER_HOLD || !div) {
        timer_del(s->tick);
        return;
    }
    timer_mod(s->tick, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              (div + 1ULL) * NANOSECONDS_PER_SECOND / TCLK_HZ);
}

static void vcap_tick(void *opaque)
{
    NvtVcap316State *s = opaque;

    *reg(s, FLAG_SYNC) |= FLAG_SYNC_TICK;
    vcap_update_irq(s);
    vcap_tick_arm(s);
}

/* ---- the LLI engine ---- */

/* reg = (reg & ~M) | (data & M), M from the byte enables */
static void masked_write(NvtVcap316State *s, uint32_t off, uint32_t be,
                         uint32_t data)
{
    uint32_t m = 0;
    int i;

    off &= ~3;
    if (off >= s->regs_size) {
        qemu_log_mask(LOG_GUEST_ERROR, "nvt-vcap316: LLI write to 0x%x\n",
                      off);
        return;
    }
    for (i = 0; i < 4; i++) {
        if (be & (1u << i)) {
            m |= 0xFFu << (8 * i);
        }
    }
    *reg(s, off) = (*reg(s, off) & ~m) | (data & m);
}

static void put_line(hwaddr a, const uint8_t *buf, uint32_t n)
{
    dma_memory_write(&address_space_memory, a, buf, n,
                     MEMTXATTRS_UNSPECIFIED);
}

static bool md_on(NvtVcap316State *s, int ch)
{
    return *reg(s, MD_EN) & (1u << ch);
}

static uint32_t vi_cfg(NvtVcap316State *s, int ch)
{
    return *reg(s, VI_CH_CFG(ch));
}

static bool vi_prog(NvtVcap316State *s, int ch)
{
    return vi_cfg(s, ch) & (1u << 4);
}

/* ---- the camera ---- */

static uint32_t obj_x(uint32_t n)
{
    return 16 + (n % 8) * OBJ_SZ;
}

/* camera pixel (x, frame line y) of frame n; obj: the square is in it */
static uint8_t cam_y(bool obj, uint32_t n, uint32_t x, uint32_t y)
{
    if (obj && x >= obj_x(n) && x < obj_x(n) + OBJ_SZ && y >= 16 &&
        y < 16 + OBJ_SZ) {
        return OBJ_Y;
    }
    return (x + y) & 0xFF;
}

/* what one channel's VI receives this frame */
typedef struct VcapSrc {
    uint32_t cfg;               /* VI_CH_CFG */
    uint32_t n;                 /* the frame counter */
    int cam;                    /* chip * 4 + camera, -1 no video */
    int scene;                  /* 0, SCENE_COVER, SCENE_FOG */
    bool obj;                   /* the moving square (MD on) */
    bool prog;
    const uint8_t *pic;         /* picture=: the scene's planes, or NULL */
    uint32_t pic_w, pic_h;
    uint32_t pic_i;             /* which scene (0 picture, 1 picture-alt) */
    uint32_t vw, fh;            /* the VI's width and the frame's lines */
    uint32_t size;              /* VI_CH_SIZE as the field ended */
    const uint32_t *xmap;       /* VI pixel -> scene column (vw) */
    const uint32_t *ymap;       /* frame line -> scene row offset (fh) */
} VcapSrc;

/* the scene's pixel for VI pixel x, frame line y */
static size_t vi_pic_at(const VcapSrc *v, uint32_t x, uint32_t y)
{
    return v->ymap[MIN(y, v->fh - 1)] + v->xmap[MIN(x, v->vw - 1)];
}

/* VI pixel x (after the horizontal pre-scale) of frame line y */
static uint8_t vi_y(const VcapSrc *v, bool obj, uint32_t n, uint32_t x,
                    uint32_t y)
{
    uint32_t hs = (v->cfg >> 16) & 3;
    uint32_t fac = (hs == 0 ? 1 : hs == 3 ? 4 : 2) *
                   (v->cfg & (1u << 18) ? 2 : 1);

    if (v->cam < 0 || v->scene == SCENE_COVER) {
        return 0x10;
    }
    if (v->scene == SCENE_FOG) {
        return 0x80;
    }
    if (v->pic) {
        return v->pic[vi_pic_at(v, x, y)];
    }
    if (hs == 1) {              /* 2:1 average (after any DS2 skip) */
        return (cam_y(obj, n, x * fac, y) +
                cam_y(obj, n, x * fac + fac / 2, y) + 1) / 2;
    }
    return cam_y(obj, n, x * fac, y);
}

/* the frame line of field row r */
static uint32_t frame_line(const VcapSrc *v, int f, uint32_t r)
{
    return v->prog ? r : r * 2 + f;
}

/* ---- motion detection ---- */

/*
 * The background model of an MB (the GAU record, 32 bytes): up to three
 * Gaussians of its mean luma, by weight, the largest first, and a model
 * of its texture.
 *   [0] components (0: none), [2 + 6k] component k: weight (Q15), mean x
 *   16, variance x 16; [20] texture x 16; [22] / [24] foreground /
 *   background frames; [28] frames
 */
#define MD_COMPS            3

typedef struct MdComp {
    uint16_t w, mean, var;
} MdComp;

typedef struct MdGau {
    uint16_t n;
    MdComp c[MD_COMPS];
    uint16_t tex;
    uint16_t fg, bg;
    uint32_t frames;
} MdGau;

static void gau_get(const uint8_t *b, MdGau *g)
{
    int k;

    g->n = MIN(lduw_le_p(b), MD_COMPS);
    for (k = 0; k < MD_COMPS; k++) {
        g->c[k].w = lduw_le_p(b + 2 + 6 * k);
        g->c[k].mean = lduw_le_p(b + 4 + 6 * k);
        g->c[k].var = lduw_le_p(b + 6 + 6 * k);
    }
    g->tex = lduw_le_p(b + 20);
    g->fg = lduw_le_p(b + 22);
    g->bg = lduw_le_p(b + 24);
    g->frames = ldl_le_p(b + 28);
}

static void gau_put(uint8_t *b, const MdGau *g)
{
    int k;

    memset(b, 0, MD_GAU_REC);
    stw_le_p(b, g->n);
    for (k = 0; k < MD_COMPS; k++) {
        stw_le_p(b + 2 + 6 * k, g->c[k].w);
        stw_le_p(b + 4 + 6 * k, g->c[k].mean);
        stw_le_p(b + 6 + 6 * k, g->c[k].var);
    }
    stw_le_p(b + 20, g->tex);
    stw_le_p(b + 22, g->fg);
    stw_le_p(b + 24, g->bg);
    stl_le_p(b + 28, g->frames);
}

/* a level's parameters (the MD_*_PARAM fields of vcap_md.c) */
typedef struct MdLevel {
    uint32_t alpha, oma, update, tb, sigma, tg, prune;
    uint32_t luma, ratio, tdiff, tthr, md2, weight;
} MdLevel;

static void md_level(NvtVcap316State *s, int ch, int l, MdLevel *m)
{
    uint32_t w0 = *reg(s, CH(ch, MD_LEVEL(l)));
    uint32_t w1 = *reg(s, CH(ch, MD_LEVEL(l) + 4));
    uint32_t w2 = *reg(s, CH(ch, MD_LEVEL(l) + 8));
    uint32_t w3 = *reg(s, CH(ch, MD_LEVEL(l) + 12));

    m->alpha = w0 & 0x7FFF;
    m->oma = (w0 >> 16) & 0x7FFF;
    m->update = w1 & 1;
    m->tb = (w1 >> 1) & 0x1F;
    m->sigma = (w1 >> 6) & 0x1F;
    m->tg = (w1 >> 11) & 0x1F;
    m->prune = w1 >> 16;
    m->luma = w2 & 0xFF;
    m->ratio = (w2 >> 8) & 0xFF;
    m->tdiff = (w2 >> 16) & 0x7FF;
    m->tthr = (w2 >> 27) | (w3 & 0x3F) << 5;
    m->md2 = (w3 >> 6) & 0xFFF;
    m->weight = w3 >> 18;
}

static void md_sort(MdGau *g)
{
    int i, j;

    for (i = 1; i < g->n; i++) {
        for (j = i; j > 0 && g->c[j].w > g->c[j - 1].w; j--) {
            MdComp t = g->c[j];

            g->c[j] = g->c[j - 1];
            g->c[j - 1] = t;
        }
    }
}

static void md_normalise(MdGau *g)
{
    uint32_t sum = 0;
    int k;

    for (k = 0; k < g->n; k++) {
        sum += g->c[k].w;
    }
    for (k = 0; sum && k < g->n; k++) {
        g->c[k].w = MIN((uint64_t)g->c[k].w * 32768 / sum, 32768);
    }
}

/*
 * The mixture of an MB's mean x (x 16) for one frame, as Zivkovic's
 * adaptive mixture: each component decays by one minus alpha and loses
 * prune / 32 (prune = alpha x CT x 32, Q15 x 32); the first component
 * (by weight) whose squared Mahalanobis distance is under TG takes the
 * sample (its weight + alpha, mean and variance move by alpha / weight);
 * the sample is background when a component it is within TB of comes
 * while the weights before it are under TBG (the background ratio, Q15);
 * a sample no component takes starts one (its weight the initial weight,
 * its variance sigma^2), in place of the lightest when all three are in
 * use; a component whose weight runs out goes.  Variances stay within
 * [4, 5 sigma^2].  Returns whether x is foreground; *near: how far it is
 * from the nearest background component (x 16).
 */
static bool md_mog(MdGau *g, const MdLevel *m, uint32_t tbg, uint32_t x,
                   uint32_t *near)
{
    uint64_t var0 = (uint64_t)m->sigma * m->sigma * 16;
    uint64_t vmax = MAX(5 * var0, 64), vmin = 4 * 16;
    uint32_t oma = m->oma ? m->oma : 32768 - m->alpha;
    uint32_t total = 0, decay = (m->prune + 16) / 32;
    bool fit = false, bg = false;
    int k, n = 0;

    *near = UINT32_MAX;
    for (k = 0; k < g->n; k++) {
        MdComp c = g->c[k];
        int64_t d = (int64_t)x - c.mean;
        uint64_t d2 = d * d, var256 = (uint64_t)MAX(c.var, 1) * 16;
        int64_t w = (int64_t)c.w * oma / 32768 - decay;

        if (total < tbg) {
            *near = MIN(*near, (uint32_t)ABS(d));
            if (d2 < (uint64_t)m->tb * var256) {
                bg = true;
            }
        }
        if (!fit && d2 < (uint64_t)m->tg * var256) {
            int64_t v;

            fit = true;
            w += m->alpha;
            w = MAX(w, 1);
            c.mean = c.mean + d * m->alpha / w;
            v = (int64_t)c.var + ((int64_t)(d2 / 16) - c.var) * m->alpha / w;
            c.var = MIN(MAX(v, (int64_t)vmin), (int64_t)MIN(vmax, 0xFFFF));
        }
        total += c.w;
        if (w > 0) {
            c.w = MIN(w, 32768);
            g->c[n++] = c;
        }
    }
    g->n = n;
    if (!fit) {
        k = g->n < MD_COMPS ? g->n++ : MD_COMPS - 1;
        g->c[k].w = g->n == 1 ? 32768 : MAX(m->weight, 1);
        g->c[k].mean = x;
        g->c[k].var = MIN(var0, 0xFFFF);
    }
    md_normalise(g);
    md_sort(g);
    return !bg;
}

/* the learning-based event of an MB, and its model's update */
static bool md_learn(MdGau *g, const MdLevel *m, uint32_t tbg,
                     uint32_t mean, uint32_t tex)
{
    uint32_t dt = tex > g->tex ? tex - g->tex : g->tex - tex;
    uint32_t tmax = MAX(tex, g->tex), tmin = MIN(tex, g->tex), near;
    bool first = !g->n, fg;
    MdGau old = *g;

    fg = md_mog(g, m, tbg, mean, &near) && near / 16 >= m->luma;
    if (first) {
        g->tex = tex;
        g->frames = 1;
        return false;
    }
    fg |= tmax / 16 > m->tthr && dt / 16 > m->tdiff &&
          (uint64_t)tmin * 128 < (uint64_t)m->ratio * tmax;
    if (fg && m->update) {
        /* model update: the models learn from background MBs only */
        uint32_t f = g->frames;

        *g = old;
        g->frames = f;
    } else {
        g->tex += ((int64_t)tex - g->tex) * (int64_t)m->alpha / 32768;
    }
    if (fg) {
        g->fg = MIN(g->fg + 1, 0xFFFF);
    } else {
        g->bg = MIN(g->bg + 1, 0xFFFF);
    }
    g->frames++;
    return fg;
}

/*
 * The square-free picture's MB statistics (mean x 16, texture x 16) of a
 * region, which only change with the camera, the VI or the region: the
 * square touches a few MBs a frame, only those are computed from pixels.
 */
typedef struct VcapMdCache {
    uint32_t key[12];
    uint32_t *mean, *tex;
} VcapMdCache;

static void md_cache_free(VcapMdCache **c)
{
    if (*c) {
        g_free((*c)->mean);
        g_free((*c)->tex);
        g_free(*c);
        *c = NULL;
    }
}

/*
 * An MB's sums of frame n (the square in it if obj), against frame pn of
 * pv (its square if pobj), NULL none
 */
static void md_mb_sums(const VcapSrc *v, bool obj, uint32_t n,
                       const VcapSrc *pv, bool pobj, uint32_t pn, int f,
                       uint32_t px0, uint32_t py0, uint32_t sz,
                       uint64_t *sum, uint64_t *tex, uint64_t *sad)
{
    uint8_t cur[32 * 32];
    uint32_t i, j;

    *sum = *tex = *sad = 0;
    for (j = 0; j < sz; j++) {
        uint32_t fl = frame_line(v, f, py0 + j);

        for (i = 0; i < sz; i++) {
            uint8_t c = vi_y(v, obj, n, px0 + i, fl);

            cur[j * sz + i] = c;
            *sum += c;
            if (pv) {
                *sad += ABS(c - vi_y(pv, pobj, pn, px0 + i, fl));
            }
        }
    }
    for (j = 0; j < sz; j++) {
        for (i = 0; i < sz; i++) {
            uint8_t c = cur[j * sz + i];

            if (i + 1 < sz) {
                *tex += ABS(c - cur[j * sz + i + 1]);
            }
            if (j + 1 < sz) {
                *tex += ABS(c - cur[(j + 1) * sz + i]);
            }
        }
    }
}

/* does the MB at VI (px0, field row py0) see the square of frame n */
static bool md_mb_obj(const VcapSrc *v, uint32_t n, int f, uint32_t px0,
                      uint32_t py0, uint32_t sz)
{
    uint32_t hs = (v->cfg >> 16) & 3;
    uint32_t fac = (hs == 0 ? 1 : hs == 3 ? 4 : 2) *
                   (v->cfg & (1u << 18) ? 2 : 1);
    uint32_t cx0 = px0 * fac, cx1 = (px0 + sz) * fac + fac;
    uint32_t fy0 = frame_line(v, f, py0), fy1 = frame_line(v, f, py0 + sz - 1);

    return cx0 < obj_x(n) + OBJ_SZ && cx1 > obj_x(n) && fy0 < 16 + OBJ_SZ &&
           fy1 >= 16;
}

static uint32_t md_map_get(const uint8_t *map, uint32_t x, uint32_t y)
{
    return map[y * 64 + x / 4] >> ((x % 4) * 2) & 3;
}

/*
 * Tamper detection over an MD frame's MB means (x 16), as 0x144 [16] and
 * 0x148 set it: intensity-based, an MB is dark when its mean is under the
 * average threshold (0x148 [23:16]); edge-based, it has no edges when its
 * edge strength -- the luma differences between its mean and its right
 * and lower neighbours' -- is under the edge threshold ([7:0]).  Tamper
 * when such MBs are at least the window threshold ([31:24] / [15:8]) in
 * 128ths of the region; over 128 turns it off.
 */
static bool vcap_tamper(uint32_t td, uint32_t p144, const uint32_t *means,
                        uint32_t xn, uint32_t yn)
{
    bool intensity = p144 & (1u << 16);
    uint32_t thr = intensity ? (td >> 16) & 0xFF : td & 0xFF;
    uint32_t win = intensity ? td >> 24 : (td >> 8) & 0xFF;
    uint32_t x, y, cnt = 0;

    if (win > 128 || !xn || !yn) {
        return false;
    }
    for (y = 0; y < yn; y++) {
        for (x = 0; x < xn; x++) {
            int32_t m = means[y * xn + x], v;

            if (intensity) {
                v = m / 16;
            } else {
                int32_t r = means[y * xn + (x + 1 < xn ? x + 1 : x ? x - 1 : x)];
                int32_t d = means[(y + 1 < yn ? y + 1 : y ? y - 1 : y) * xn + x];

                v = (ABS(r - m) + ABS(d - m)) / 16;
            }
            cnt += (uint32_t)v < thr;
        }
    }
    return cnt && (uint64_t)cnt * 128 >= (uint64_t)win * xn * yn;
}

/* a channel's MD frame (see the header); false when it does not run */
static bool vcap_md_frame(NvtVcap316State *s, int ch, const VcapSrc *v)
{
    uint32_t start = *reg(s, CH(ch, 0x138)), mb = *reg(s, CH(ch, 0x13C));
    uint32_t xs = start & 0xFFF, ys = (start >> 16) & 0xFFF, sz = mb & 0x3F;
    uint32_t xn = MIN(((mb >> 16) & 0xFF) + 1, 256), yn = ((mb >> 24) & 0xFF) + 1;
    uint32_t mode = *reg(s, CH(ch, MD_OUT_MODE)) & 3;
    uint32_t p140 = *reg(s, CH(ch, MD_PARAM_140));
    uint32_t p144 = *reg(s, CH(ch, MD_PARAM_144));
    uint32_t td = *reg(s, CH(ch, MD_PARAM_148));
    uint32_t dxdy = p140 & 0xFFFF, tbg = (p140 >> 16) & 0x7FFF;
    uint32_t period = MAX((p144 >> 8) & 0xF, 1), scene = p144 >> 24;
    hwaddr evt = *reg(s, CH(ch, 0x1F8)) & ~0xF, gau = *reg(s, CH(ch, 0x1F0)) & ~0xF;
    hwaddr lvla = *reg(s, CH(ch, 0x1F4)) & ~0xF;
    uint32_t n = v->n, pn = s->md_prev[ch] - 1, x, y, i, fg_n = 0, cnt;
    int f = mode == 2 && !v->prog ? 1 : 0;
    bool prev, upd, reset = false;
    g_autofree uint8_t *model = NULL, *lvl = NULL;
    g_autofree uint32_t *means = NULL;
    uint8_t row[64];
    MdLevel lv[4];
    VcapMdCache *mc;
    uint32_t key[12];
    VcapSrc pv = *v;
    bool obj = v->obj && !v->scene, pobj, full;

    s->md_sts[ch] = 0;
    if (*reg(s, MD_RESET) & (1u << ch)) {
        *reg(s, MD_RESET) &= ~(1u << ch);
        s->md_prev[ch] = 0;
        s->md_dseq[ch] = 0;
        reset = true;
    }
    if (mode == 3 && (s->md_seq[ch]++ & 1)) {
        return false;           /* "skip next" */
    }
    if ((sz != 16 && sz != 32) || !evt) {
        return false;
    }
    /* the difference-based events: every period-th MD frame, against
     * the one before them */
    upd = s->md_dseq[ch]++ % period == 0;
    prev = s->md_prev[ch] && s->md_cam[ch] == (uint32_t)(v->cam + 2);
    /* the reference frame: its own camera state (covered, fogged) */
    pv.scene = s->md_pscene[ch];
    if (v->pic) {
        pv.pic_i = s->md_ppic[ch] & 1;
        pv.pic = s->pics[pv.pic_i];
    }
    pobj = v->obj && !pv.scene;
    full = prev && (pv.scene != v->scene || pv.pic_i != v->pic_i);
    if (!dxdy) {
        dxdy = 8192 / (sz * sz);
    }
    for (i = 0; i < 4; i++) {
        md_level(s, ch, i, &lv[i]);
    }
    model = g_malloc0((size_t)xn * yn * MD_GAU_REC);
    if (gau && !reset) {
        dma_memory_read(&address_space_memory, gau, model,
                        (size_t)xn * yn * MD_GAU_REC, MEMTXATTRS_UNSPECIFIED);
    }
    lvl = g_malloc0((size_t)yn * 64);
    if (lvla) {
        dma_memory_read(&address_space_memory, lvla, lvl, (size_t)yn * 64,
                        MEMTXATTRS_UNSPECIFIED);
    }
    means = g_new(uint32_t, xn * yn);
    /* the square-free statistics, for the MBs the square does not touch */
    key[0] = v->cfg;
    key[1] = v->cam + 2;
    key[2] = start;
    key[3] = mb;
    key[4] = f;
    key[5] = dxdy;
    key[6] = v->prog;
    key[7] = xn;
    key[8] = yn;
    key[9] = v->scene | v->pic_i << 8;
    key[10] = v->pic ? v->vw : 0;       /* the scene's sampling */
    key[11] = v->pic ? v->fh : 0;
    mc = s->md_cache[ch];
    if (!mc || memcmp(mc->key, key, sizeof(key))) {
        md_cache_free(&s->md_cache[ch]);
        mc = s->md_cache[ch] = g_new0(VcapMdCache, 1);
        memcpy(mc->key, key, sizeof(key));
        mc->mean = g_new(uint32_t, xn * yn);
        mc->tex = g_new(uint32_t, xn * yn);
        for (y = 0; y < yn; y++) {
            for (x = 0; x < xn; x++) {
                uint64_t sum, tex, sad;

                md_mb_sums(v, false, n, NULL, false, 0, f, xs + x * sz,
                           ys + y * sz, sz, &sum, &tex, &sad);
                mc->mean[y * xn + x] = sum * 16 * dxdy >> 13;
                mc->tex[y * xn + x] = tex * 16 * dxdy >> 13;
            }
        }
    }
    for (y = 0; y < yn; y++) {
        memset(row, 0, sizeof(row));
        if (!upd) {
            /* the difference events hold until the next update */
            dma_memory_read(&address_space_memory, evt + y * 64, row, 64,
                            MEMTXATTRS_UNSPECIFIED);
            for (i = 0; i < 64; i++) {
                row[i] = ~row[i] & 0xAA;    /* active low: events high */
            }
        }
        for (x = 0; x < xn; x++) {
            uint64_t sad = 0, sum, tex;
            uint32_t l = md_map_get(lvl, x, y), mean, texq;
            uint32_t px0 = xs + x * sz, py0 = ys + y * sz;
            MdGau g;

            if (full || (obj && md_mb_obj(v, n, f, px0, py0, sz)) ||
                (prev && pobj && md_mb_obj(v, pn, f, px0, py0, sz))) {
                md_mb_sums(v, obj, n, prev ? &pv : NULL, pobj, pn, f, px0,
                           py0, sz, &sum, &tex, &sad);
                mean = sum * 16 * dxdy >> 13;
                texq = tex * 16 * dxdy >> 13;
            } else {
                mean = mc->mean[y * xn + x];
                texq = mc->tex[y * xn + x];
            }
            means[y * xn + x] = mean;
            gau_get(model + (y * xn + x) * MD_GAU_REC, &g);
            if (md_learn(&g, &lv[l], tbg, mean, texq)) {
                row[x / 4] |= 1 << ((x % 4) * 2);
                fg_n++;
            }
            gau_put(model + (y * xn + x) * MD_GAU_REC, &g);
            if (upd) {
                row[x / 4] &= ~(2 << ((x % 4) * 2));
                /* the mean absolute difference, x 16, over GM_MD2 */
                if (prev && (sad * 16 * dxdy >> 13) > lv[l].md2) {
                    row[x / 4] |= 2 << ((x % 4) * 2);
                }
            }
        }
        /* an event is a 0 bit (vendor_md_get_result() reads !bit) */
        for (i = 0; i < 64; i++) {
            row[i] = ~row[i];
        }
        dma_memory_write(&address_space_memory, evt + y * 64, row, 64,
                         MEMTXATTRS_UNSPECIFIED);
    }
    if ((uint64_t)fg_n * 256 > (uint64_t)scene * xn * yn) {
        memset(model, 0, (size_t)xn * yn * MD_GAU_REC);   /* a new scene */
        s->md_sts[ch] |= MD_STS_SCENE;
        *reg(s, FLAG_MD_SCENE) |= 1u << ch;
    }
    if (vcap_tamper(td, p144, means, xn, yn)) {
        s->md_sts[ch] |= MD_STS_TAMPER;
        *reg(s, FLAG_MD_TAMPER) |= 1u << ch;
    }
    if (gau) {
        dma_memory_write(&address_space_memory, gau, model,
                         (size_t)xn * yn * MD_GAU_REC, MEMTXATTRS_UNSPECIFIED);
        cnt = cpu_to_le32(n);
        dma_memory_write(&address_space_memory, gau + xn * yn * MD_GAU_REC,
                         &cnt, 4, MEMTXATTRS_UNSPECIFIED);
    }
    if (upd) {
        s->md_prev[ch] = n + 1;
        s->md_pscene[ch] = v->scene;
        s->md_ppic[ch] = v->pic_i;
    }
    s->md_cam[ch] = v->cam + 2;
    *reg(s, FLAG_MD_DONE) |= 1u << ch;
    *reg(s, FLAG_MD_DMA_DONE) |= 1u << ch;
    return true;
}

/* ---- a path's picture ---- */

typedef struct Pic {
    uint32_t w, h;
    uint8_t *p[3];              /* Y, Cb, Cr, a byte a pixel */
} Pic;

static void pic_alloc(Pic *pc, uint32_t w, uint32_t h)
{
    int k;

    pc->w = w;
    pc->h = h;
    for (k = 0; k < 3; k++) {
        pc->p[k] = g_malloc((size_t)w * h);
    }
}

static void pic_free(Pic *pc)
{
    int k;

    for (k = 0; k < 3; k++) {
        g_free(pc->p[k]);
        pc->p[k] = NULL;
    }
}

/* 0..7: 0, 25, 37.5, 50, 62.5, 75, 87.5, 100 % of the mask colour */
static const uint8_t mask_eighths[8] = { 0, 2, 3, 4, 5, 6, 7, 8 };

/* the source crop of field f with the path's masks drawn */
static void vcap_render(NvtVcap316State *s, int ch, int p, const VcapSrc *v,
                        int f, uint32_t scx, uint32_t scy, Pic *pc,
                        uint8_t cb, uint8_t cr)
{
    int nwin = s->na51068 ? 16 : 8, w, k;
    uint32_t x, y;

    for (y = 0; y < pc->h; y++) {
        uint32_t fl = frame_line(v, f, scy + y);

        for (x = 0; x < pc->w; x++) {
            pc->p[0][y * pc->w + x] = vi_y(v, v->obj, v->n, scx + x, fl);
        }
    }
    if (v->pic && v->cam >= 0 && !v->scene) {
        size_t plane = (size_t)v->pic_w * v->pic_h;

        for (y = 0; y < pc->h; y++) {
            uint32_t fl = frame_line(v, f, scy + y);

            for (x = 0; x < pc->w; x++) {
                size_t o = vi_pic_at(v, scx + x, fl);

                pc->p[1][y * pc->w + x] = v->pic[plane + o];
                pc->p[2][y * pc->w + x] = v->pic[2 * plane + o];
            }
        }
    } else {
        memset(pc->p[1], cb, (size_t)pc->w * pc->h);
        memset(pc->p[2], cr, (size_t)pc->w * pc->h);
    }
    for (w = 0; w < nwin; w++) {
        hwaddr m = ch * (s->na51068 ? CH_STRIDE_68 : CH_STRIDE) + 0x28 + w * 8;
        uint32_t mx = *reg(s, m), my = *reg(s, m + 4);
        uint32_t x0 = mx & 0xFFF, x1 = (mx >> 16) & 0xFFF;
        uint32_t y0 = my & 0xFFF, y1 = (my >> 16) & 0xFFF;
        uint32_t pal = *reg(s, 0x6300 + ((mx >> 12) & 7) * 4);
        uint32_t a = mask_eighths[(my >> 12) & 7];
        uint8_t col[3] = { pal, pal >> 8, pal >> 16 };

        if (!(my >> 28 & (1u << p)) || !x1 || x1 < x0 || y1 < y0) {
            continue;
        }
        for (y = MAX(y0, scy); y <= y1 && y < scy + pc->h; y++) {
            for (x = MAX(x0, scx); x <= x1 && x < scx + pc->w; x++) {
                size_t o = (size_t)(y - scy) * pc->w + (x - scx);

                for (k = 0; k < 3; k++) {
                    pc->p[k][o] = (pc->p[k][o] * (8 - a) + col[k] * a + 4) / 8;
                }
            }
        }
    }
}

/* two 10-bit signed coefficients a word: c0 c1 / c2 c3 */
static void sd_coefs(uint32_t w0, uint32_t w1, int c[4])
{
    c[0] = sextract32(w0, 0, 10);
    c[1] = sextract32(w0, 16, 10);
    c[2] = sextract32(w1, 0, 10);
    c[3] = sextract32(w1, 16, 10);
}

/* the 7-tap low-pass c0 c1 c2 c3 c2 c1 c0 at i of a line, edges repeated */
static int sd_lpf(const int *c, int sum, const uint8_t *line, size_t stride,
                  int i, int n)
{
    int j, acc = 0;

    if (sum <= 0) {
        return line[(size_t)i * stride];
    }
    for (j = -3; j <= 3; j++) {
        int k = MIN(MAX(i + j, 0), n - 1);

        acc += c[3 - ABS(j)] * line[(size_t)k * stride];
    }
    return (acc + sum / 2) / sum;
}

static uint8_t clip8(int v)
{
    return v < 0 ? 0 : v > 255 ? 255 : v;
}

/*
 * Scale a plane of the crop (cw x chh) to the picture: picture pixel
 * (x, y) is scaled pixel (tx + x, ty + y), at x * hstep / 4096 of the crop.
 */
static void sd_plane(const uint8_t *src, uint32_t cw, uint32_t chh,
                     uint8_t *dst, uint32_t pw, uint32_t ph, uint32_t tx,
                     uint32_t ty, uint32_t ow, uint32_t oh, uint32_t hstep,
                     uint32_t vstep, const int *hc, const int *vc)
{
    int hs = 2 * (hc[0] + hc[1] + hc[2]) + hc[3];
    int vs = 2 * (vc[0] + vc[1] + vc[2]) + vc[3];
    size_t n = (size_t)cw * chh;
    g_autofree int *lp = NULL;
    g_autofree uint8_t *hb = NULL;
    uint32_t x, y;

    /*
     * A flat plane (a channel without video, a covered or fogged lens, the
     * chroma of the pattern) comes out as it went in: the low-pass of equal
     * pixels is that pixel (its taps sum to its divisor) and so is the
     * interpolation between two of them. Not filtered, to keep a capture of
     * several such channels from filling the main loop.
     */
    if (n && !memcmp(src, src + 1, n - 1)) {
        memset(dst, src[0], (size_t)pw * ph);
        return;
    }
    lp = g_new(int, cw);
    hb = g_malloc((size_t)pw * chh);
    for (y = 0; y < chh; y++) {
        const uint8_t *line = src + (size_t)y * cw;

        for (x = 0; x < cw; x++) {
            lp[x] = sd_lpf(hc, hs, line, 1, x, cw);
        }
        for (x = 0; x < pw; x++) {
            uint64_t pos = (uint64_t)MIN(tx + x, ow - 1) * hstep;
            uint32_t i = MIN(pos >> 12, cw - 1), fr = pos & 0xFFF;
            uint32_t i1 = MIN(i + 1, cw - 1);

            hb[(size_t)y * pw + x] =
                clip8((lp[i] * (4096 - fr) + lp[i1] * fr + 2048) >> 12);
        }
    }
    for (y = 0; y < ph; y++) {
        uint64_t pos = (uint64_t)MIN(ty + y, oh - 1) * vstep;
        uint32_t i = MIN(pos >> 12, chh - 1), fr = pos & 0xFFF;
        uint32_t i1 = MIN(i + 1, chh - 1);

        for (x = 0; x < pw; x++) {
            int a = sd_lpf(vc, vs, hb + x, pw, i, chh);
            int b = sd_lpf(vc, vs, hb + x, pw, i1, chh);

            dst[(size_t)y * pw + x] =
                clip8((a * (4096 - fr) + b * fr + 2048) >> 12);
        }
    }
}

/*
 * The picture path p writes for field f, pw x ph (DMA_W less the border,
 * the target crop's lines): crop, masks, scaler, target crop, range.
 */
/*
 * A path's picture is the same frame after frame for a still scene
 * (picture=), and so is its luma for the test pattern without the square
 * (only the pattern's flat chroma, the frame counter, changes): it is
 * made again only when the scene or a register it depends on changes.
 * Each field of a path has its own; a path the cache is not for drops its
 * own; past PIC_CACHE_BYTES of cached planes a new picture is made each
 * time.
 */
#define PIC_KEY_WORDS       64      /* 27 + 16 mask windows * 2 */
#define PIC_CACHE_BYTES     (256u << 20)

typedef struct VcapPicCache {
    uint32_t key[PIC_KEY_WORDS];
    Pic pc;
} VcapPicCache;

static VcapPicCache **pic_cache_slot(NvtVcap316State *s, int i, int f)
{
    return &s->pic_cache[i * 2 + (f & 1)];
}

static void pic_cache_drop(VcapPicCache **c)
{
    if (*c) {
        pic_free(&(*c)->pc);
        g_free(*c);
        *c = NULL;
    }
}

/* the bytes of the planes the caches hold */
static size_t pic_cache_bytes(NvtVcap316State *s)
{
    size_t n = 0;
    int i, k;

    for (i = 0; i < ARRAY_SIZE(s->pic_cache); i++) {
        for (k = 0; s->pic_cache[i] && k < 3; k++) {
            if (s->pic_cache[i]->pc.p[k]) {
                n += (size_t)s->pic_cache[i]->pc.w * s->pic_cache[i]->pc.h;
            }
        }
    }
    return n;
}

static void pic_cache_key(NvtVcap316State *s, int ch, int p, int i,
                          const VcapSrc *v, int f, uint32_t pw, uint32_t ph,
                          uint32_t *key)
{
    hwaddr cb = ch * (s->na51068 ? CH_STRIDE_68 : CH_STRIDE);
    int nwin = s->na51068 ? 16 : 8, w, n = 0;

    memset(key, 0, PIC_KEY_WORDS * 4);
    key[n++] = v->pic_i;
    key[n++] = f;
    key[n++] = pw;
    key[n++] = ph;
    key[n++] = v->cfg;
    key[n++] = v->prog;
    key[n++] = v->vw;
    key[n++] = v->fh;
    key[n++] = s->subch[i];
    key[n++] = *reg(s, CH(ch, 0x68 + p * 8));
    key[n++] = *reg(s, CH(ch, 0x6C + p * 8));
    key[n++] = *reg(s, CH(ch, 0x08 + p * 4));
    key[n++] = *reg(s, CH(ch, 0x8C + p * 0x20));
    key[n++] = *reg(s, CH(ch, 0x98 + p * 0x20));
    key[n++] = *reg(s, CH(ch, 0x9C + p * 0x20));
    key[n++] = *reg(s, CH(ch, 0xA0 + p * 0x20));
    key[n++] = *reg(s, CH(ch, 0xA4 + p * 0x20));
    key[n++] = *reg(s, CH(ch, 0x190 + p * 8));
    key[n++] = *reg(s, CH(ch, 0x194 + p * 8));
    for (w = 0; w < 8; w++) {
        key[n++] = *reg(s, 0x6300 + w * 4);
    }
    for (w = 0; w < nwin; w++) {
        assert(n + 2 <= PIC_KEY_WORDS);
        key[n++] = *reg(s, cb + 0x28 + w * 8);
        key[n++] = *reg(s, cb + 0x2C + w * 8);
    }
}

static bool vcap_picture_make(NvtVcap316State *s, int ch, int p, int i,
                              const VcapSrc *v, int f, uint8_t cb, uint8_t cr,
                              uint32_t pw, uint32_t ph, Pic *out);

/* a privacy mask drawn on path p (it colours the chroma too) */
static bool vcap_path_masked(NvtVcap316State *s, int ch, int p)
{
    int nwin = s->na51068 ? 16 : 8, w;

    for (w = 0; w < nwin; w++) {
        hwaddr m = ch * (s->na51068 ? CH_STRIDE_68 : CH_STRIDE) + 0x28 + w * 8;
        uint32_t mx = *reg(s, m), my = *reg(s, m + 4);
        uint32_t x0 = mx & 0xFFF, x1 = (mx >> 16) & 0xFFF;
        uint32_t y0 = my & 0xFFF, y1 = (my >> 16) & 0xFFF;

        if ((my >> 28 & (1u << p)) && x1 && x1 >= x0 && y1 >= y0) {
            return true;
        }
    }
    return false;
}

/* a flat chroma value through the target crop's range conversion */
static uint8_t vcap_range(uint32_t tcy, int k, int c)
{
    uint32_t range = tcy >> 30;

    if (range == 2) {
        c = 16 + (c * (k ? 224 : 219) + 127) / 255;
    } else if (range == 3) {
        c = k ? (c - 128) * 255 / 224 + 128 : (c - 16) * 255 / 219;
    }
    return clip8(c);
}

static bool vcap_picture(NvtVcap316State *s, int ch, int p, int i,
                         const VcapSrc *v, int f, uint8_t cb, uint8_t cr,
                         uint32_t pw, uint32_t ph, Pic *out)
{
    uint32_t key[PIC_KEY_WORDS];
    VcapPicCache **slot = pic_cache_slot(s, i, f), *c = *slot;
    bool pattern = !v->pic;
    int k;

    if (v->cam < 0 || v->scene ||
        (pattern && (v->obj || vcap_path_masked(s, ch, p)))) {
        pic_cache_drop(slot);
        return vcap_picture_make(s, ch, p, i, v, f, cb, cr, pw, ph, out);
    }
    pic_cache_key(s, ch, p, i, v, f, pw, ph, key);
    if (pattern) {
        key[0] = UINT32_MAX;
    }
    if (!c || memcmp(c->key, key, sizeof(key))) {
        pic_cache_drop(slot);
        if (pic_cache_bytes(s) + (size_t)pw * ph * (pattern ? 1 : 3) >
            PIC_CACHE_BYTES) {
            return vcap_picture_make(s, ch, p, i, v, f, cb, cr, pw, ph, out);
        }
        c = g_new0(VcapPicCache, 1);
        if (!vcap_picture_make(s, ch, p, i, v, f, cb, cr, pw, ph, &c->pc)) {
            g_free(c);
            return false;
        }
        if (pattern) {
            /* the pattern's luma is all it gives again */
            g_free(c->pc.p[1]);
            g_free(c->pc.p[2]);
            c->pc.p[1] = c->pc.p[2] = NULL;
        }
        memcpy(c->key, key, sizeof(key));
        *slot = c;
    }
    pic_alloc(out, pw, ph);
    for (k = 0; k < 3; k++) {
        if (pattern && k) {
            /* the pattern's chroma: flat, this frame's */
            memset(out->p[k], vcap_range(*reg(s, CH(ch, 0x194 + p * 8)), k,
                                         k == 1 ? cb : cr), (size_t)pw * ph);
        } else {
            memcpy(out->p[k], c->pc.p[k], (size_t)pw * ph);
        }
    }
    return true;
}

static bool vcap_picture_make(NvtVcap316State *s, int ch, int p, int i,
                              const VcapSrc *v, int f, uint8_t cb, uint8_t cr,
                              uint32_t pw, uint32_t ph, Pic *out)
{
    uint32_t scxr = *reg(s, CH(ch, 0x68 + p * 8));
    uint32_t scyr = *reg(s, CH(ch, 0x6C + p * 8));
    uint32_t sdo = *reg(s, CH(ch, 0x08 + p * 4));
    uint32_t step = *reg(s, CH(ch, 0x8C + p * 0x20));
    uint32_t tcx = *reg(s, CH(ch, 0x190 + p * 8));
    uint32_t tcy = *reg(s, CH(ch, 0x194 + p * 8));
    uint32_t scx = scxr & 0xFFFF, scw = scxr >> 16;
    uint32_t scy = scyr & 0xFFFF, sch = scyr >> 16;
    uint32_t ow = sdo & 0xFFFF, oh = sdo >> 16;
    uint32_t tx = tcx & 0xFFF, ty = tcy & 0xFFF, x, y, k, range = tcy >> 30;
    int hc[4], vc[4];
    Pic crop;

    if (!scw || !sch) {
        /* no source crop programmed: the picture from the origin */
        scx = scy = 0;
        scw = ow ? ow : MAX(((tcx >> 16) & 0xFFF) + 1, tx + pw);
        sch = oh ? oh : MAX(((tcy >> 16) & 0xFFF) + 1, ty + ph);
    }
    if (!ow || !oh || (s->subch[i] & SUBCH_BYPASS)) {
        ow = scw;
        oh = sch;
    }
    if (scw > 8192 || sch > 4096 || ow > 8192 || oh > 4096) {
        qemu_log_mask(LOG_GUEST_ERROR, "nvt-vcap316: ch%d p%d: crop %ux%u "
                      "to %ux%u\n", ch, p, scw, sch, ow, oh);
        return false;
    }
    pic_alloc(&crop, scw, sch);
    vcap_render(s, ch, p, v, f, scx, scy, &crop, cb, cr);
    pic_alloc(out, pw, ph);
    if (ow == scw && oh == sch) {
        for (k = 0; k < 3; k++) {
            for (y = 0; y < ph; y++) {
                for (x = 0; x < pw; x++) {
                    out->p[k][y * pw + x] =
                        crop.p[k][(size_t)MIN(ty + y, sch - 1) * scw +
                                  MIN(tx + x, scw - 1)];
                }
            }
        }
    } else {
        uint32_t hstep = step & 0xFFFF, vstep = step >> 16;

        if (!hstep) {
            hstep = ow > 1 ? (scw - 1) * 4096 / (ow - 1) : 0x1000;
        }
        if (!vstep) {
            vstep = oh > 1 ? (sch - 1) * 4096 / (oh - 1) : 0x1000;
        }
        sd_coefs(*reg(s, CH(ch, 0x98 + p * 0x20)),
                 *reg(s, CH(ch, 0x9C + p * 0x20)), hc);
        sd_coefs(*reg(s, CH(ch, 0xA0 + p * 0x20)),
                 *reg(s, CH(ch, 0xA4 + p * 0x20)), vc);
        for (k = 0; k < 3; k++) {
            sd_plane(crop.p[k], scw, sch, out->p[k], pw, ph, tx, ty, ow, oh,
                     hstep, vstep, hc, vc);
        }
    }
    pic_free(&crop);
    if (range >= 2) {
        for (k = 0; k < 3; k++) {
            for (x = 0; x < pw * ph; x++) {
                int c = out->p[k][x];

                if (range == 2) {       /* to 16..235 (16..240 chroma) */
                    c = 16 + (c * (k ? 224 : 219) + 127) / 255;
                } else {                /* to 0..255 */
                    c = k ? (c - 128) * 255 / 224 + 128 : (c - 16) * 255 / 219;
                }
                out->p[k][x] = clip8(c);
            }
        }
    }
    return true;
}

/* field f of a path's frame into DDR, the border around the picture */
static void vcap_write_field(NvtVcap316State *s, int ch, int p, int i,
                             const VcapSrc *v, int f)
{
    uint32_t w = s->width[i], h = s->height[i], skip = s->skip[i];
    uint32_t lw = w;            /* a line's bytes in DDR before the skip */
    bool yuv420 = s->subch[i] & SUBCH_YUV420;
    bool sce = yuv420 && (s->subch[i] & SUBCH_SCE);
    bool novid = v->cam < 0 || v->scene;
    uint8_t cb = novid ? 0x80 : 0x40 + v->cam * 8 + p * 2;
    uint8_t cr = novid ? 0x80 : v->n;
    uint32_t pal = *reg(s, 0x6300 + (s->ext_c[i] & 7) * 4);
    uint32_t el = s->ext_l[i], et = s->ext_t[i], pw, ph;
    hwaddr a = f ? s->addr1[i] : s->addr0[i];
    g_autofree uint8_t *buf = NULL, *pk = NULL;
    uint32_t x, y;
    Pic pc;

    if (sce) {
        /*
         * DMA_W is the compressed line ((w / 32) * 24): the picture's
         * width is the target crop's and the border's; its lines go out
         * in the nvt-sce.h stand-in, DMA_W + SKIP apart
         */
        uint32_t tcx = *reg(s, CH(ch, 0x190 + p * 8));

        w = ((tcx >> 16) & 0xFFF) - (tcx & 0xFFF) + 1 + s->ext_l[i] +
            s->ext_r[i];
        pk = g_malloc(nvt_sce_line(MIN(w, 8192)) + 2);
    }
    if (!w || !h || w > 8192 || h > 4096 || s->ext_l[i] + s->ext_r[i] >= w ||
        s->ext_t[i] + s->ext_b[i] >= h) {
        qemu_log_mask(LOG_GUEST_ERROR, "nvt-vcap316: ch%d p%d: %ux%u\n",
                      ch, p, w, h);
        return;
    }
    pw = w - el - s->ext_r[i];
    ph = h - et - s->ext_b[i];
    if (!vcap_picture(s, ch, p, i, v, f, cb, cr, pw, ph, &pc)) {
        return;
    }

/* picture or border: component k of pixel (x, y) of the line */
#define BORDER(x, y) ((x) < el || (x) >= el + pw || (y) < et || (y) >= et + ph)
#define PX(k, x, y) (BORDER(x, y) ? (uint8_t)(pal >> (8 * (k))) : \
                     pc.p[k][((y) - et) * pw + (x) - el])

    /* an odd width: the last 4:2:2 pair is built whole, w * 2 bytes go out */
    buf = g_malloc((w + 1) * 2);
    for (y = 0; y < h; y++) {
        if (yuv420) {
            for (x = 0; x < w; x++) {
                buf[x] = PX(0, x, y);
            }
            if (sce) {
                nvt_sce_pack(buf, w, pk, false);
                put_line(a, pk, nvt_sce_line(w));
                a += lw + skip;
                continue;
            }
            put_line(a, buf, w);
            a += w + skip;
            continue;
        }
        for (x = 0; x < w; x += 2) {
            buf[x * 2] = PX(1, x, y);
            buf[x * 2 + 1] = PX(0, x, y);
            buf[x * 2 + 2] = PX(2, x, y);
            buf[x * 2 + 3] = PX(0, x + 1, y);
        }
        put_line(a, buf, w * 2);
        a += w * 2 + skip;
    }
    /*
     * The chroma: a line for two of the field's, at its Y start + UVOFS,
     * the pairs in the chip's order (yuv420-nv21: Cr first)
     */
    a = (f ? s->addr1[i] : s->addr0[i]) + s->uvofs[i];
    for (y = 0; yuv420 && y < h / 2; y++) {
        for (x = 0; x < w; x += 2) {
            buf[x] = PX(s->nv21 ? 2 : 1, x, y * 2);
            buf[x + 1] = PX(s->nv21 ? 1 : 2, x, y * 2);
        }
        if (sce) {
            nvt_sce_pack(buf, w, pk, true);
            put_line(a, pk, nvt_sce_line(w));
            a += lw + skip;
            continue;
        }
        put_line(a, buf, w);
        a += w + skip;
    }
#undef PX
#undef BORDER
    pic_free(&pc);
}

/*
 * The pads VI vi reads (see "Video source"): *p0 its port 0's, *hi the
 * second pad of its BT.1120 pair (the high byte: XCAP 1 for VI 0 / 1,
 * XCAP 3 for VI 2 / 3); -1 none.
 */
static void vcap_vi_pads(NvtVcap316State *s, int vi, int *p0, int *hi)
{
    uint32_t sel;

    *p0 = vi;
    *hi = (vi & 2) | 1;
    if (!s->na51068 || !s->top_mux) {
        return;
    }
    sel = address_space_ldl_le(&address_space_memory, s->top_mux,
                               MEMTXATTRS_UNSPECIFIED, NULL) >> (vi * 4) & 0xF;
    switch (sel) {
    case 0:
        break;
    case 1:
        *p0 = vi >= 2 ? vi - 2 : -1;    /* VI 2 from XCAP 0, VI 3 from 1 */
        break;
    case 2 ... 4:
        *p0 = vi & 2;                   /* a BT.1120 pair */
        break;
    default:
        *p0 = -1;
    }
}

/*
 * The camera on channel ch (see "Video source"): chip * 4 + its camera,
 * -1 none; *rx its receiver, NULL without one.
 */
static int vcap_camera(NvtVcap316State *s, int ch, Object **rx)
{
    int vi = ch / 4, sub = ch % 4, p0, hi, pad, slot, chip, cam;
    uint32_t tdm = *reg(s, VI_CTRL(vi)) & 7, fmt = vi_cfg(s, ch) & 7;
    uint32_t mux = (*reg(s, VI_INMUX) >> (vi * 8)) & 0xFF;
    /* port 1's clock and data: NA51103's 0x6208 is not modelled */
    bool clk2 = !s->na51068 || (mux & INMUX_P1_CLK) == INMUX_P1_CLK;
    bool bt1120 = fmt == 1 || fmt == 7;     /* single / dual edge */
    bool hi8 = s->na51068 ? (mux & INMUX_P1_HI8) == INMUX_P1_HI8 : bt1120;
    bool p1 = sub >= 2 && (tdm == 2 || tdm >= 4);
    uint8_t w;
    Object *ahd;

    *rx = NULL;
    if (bt1120 && !hi8) {
        return -1;                      /* BT.1120 without its high byte */
    }
    if (!s->ahd[0]) {
        return ch;
    }
    if (bt1120) {
        return -1;                      /* the receivers send BT.656 */
    }
    vcap_vi_pads(s, vi, &p0, &hi);
    switch (tdm) {
    case 2:                             /* P1 the falling edge, on clock 2 */
        slot = sub >= 2 && clk2 ? 1 : 0;
        break;
    case 3:                             /* channels 0 and 2 from port 0 */
        slot = sub >= 2;
        break;
    case 4:
        slot = 0;
        break;
    case 5:
        slot = sub & 1;
        break;
    case 6:
        slot = sub >= 2 ? sub - 2 : 0;
        break;
    case 7:
        slot = sub < 2 ? sub : 0;
        break;
    default:                            /* bypass, 4-channel mux */
        slot = sub;
        break;
    }
    pad = p1 && hi8 ? hi : p0;
    if (pad < 0) {
        return -1;
    }
    w = s->xcap >> (pad * 8);
    chip = w >> 4;
    ahd = w == 0xFF || chip >= VCAP_AHDS ? NULL : s->ahd[chip];
    if (!ahd) {
        return -1;
    }
    cam = XM_AHD_GET_CLASS(ahd)->camera(ahd, w & 0xF, slot);
    *rx = ahd;
    return cam < 0 ? -1 : chip * 4 + cam;
}

/* the camera's state: covered (black), fogged (flat grey) or neither */
static int vcap_scene(NvtVcap316State *s, int cam)
{
    if (cam < 0 || cam >= 32) {
        return 0;
    }
    if (s->cover & (1u << cam)) {
        return SCENE_COVER;
    }
    return s->fog & (1u << cam) ? SCENE_FOG : 0;
}

/* the channel's frame rate: its input's standard (see "VI timing") */
static uint32_t vcap_fps(NvtVcap316State *s, int ch)
{
    uint32_t h = (*reg(s, VI_CH_SIZE(ch)) >> 16) & 0x1FFF;
    Object *rx;
    int fps;

    if (!vi_prog(s, ch)) {
        if (h == 240 || h == 480) {
            return 30;
        }
        if (h == 288 || h == 576) {
            return 25;
        }
    }
    if (vcap_camera(s, ch, &rx) >= 0 && rx && XM_AHD_GET_CLASS(rx)->fps) {
        fps = XM_AHD_GET_CLASS(rx)->fps(rx);
        if (fps > 0) {
            return fps;
        }
    }
    return s->fps ? s->fps : 25;
}

static void lli_slot_write(NvtVcap316State *s, uint32_t addr, uint32_t data,
                           uint32_t ctrl)
{
    if (addr >= LLI_BASE && addr + 8 <= s->regs_size) {
        *reg(s, addr) = data;
        *reg(s, addr + 4) = ctrl;
    }
}

/* the status words of the frame v describes (as its last field ended) */
static void vcap_complete(NvtVcap316State *s, int ch, int p, const VcapSrc *v)
{
    int i = ch * VCAP_PATHS + p;
    uint32_t size = v->size;
    bool prog = v->prog;

    if (s->s0[i]) {
        lli_slot_write(s, s->s0[i],
                       1 | (prog ? 1u << 5 : 0) | (s->frame_cnt[ch] << 16),
                       OP_STATUS0 << 29 | ch << 24 | p << 22 | (size & 0x1FFF));
    }
    if (s->s1[i]) {
        lli_slot_write(s, s->s1[i], ts_now(s),
                       OP_STATUS1 << 29 | ch << 24 | p << 22 | 1u << 14 |
                       1u << 15 | ((size >> 16) & 0x1FFF) |
                       (s->md_ran[ch] ? (1u << 13 | 1u << 16 | 1u << 21 |
                                         s->md_sts[ch]) : 0));
    }
    *reg(s, FLAG_FRAME_END) |= 1u << ch;
}

/* run the path's list from LL_NEXT: the next frame, or park */
static void vcap_load(NvtVcap316State *s, int ch, int p)
{
    int i = ch * VCAP_PATHS + p, n;
    uint32_t start = half(s, CH(ch, 0x238 + p * 2)) & 0xFFF8;
    uint32_t addr = LLI_BASE + start, tc_x, tc_y;

    set_half(s, CH(ch, 0x230 + p * 2), start);
    s->busy[i] = 0;
    s->s0[i] = s->s1[i] = 0;
    for (n = 0; n < MAX_CMDS; n++) {
        uint32_t data, ctrl, op;

        if (addr < LLI_BASE || addr + 8 > s->regs_size) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "nvt-vcap316: ch%d p%d: LLI at 0x%x\n", ch, p, addr);
            return;
        }
        data = *reg(s, addr);
        ctrl = *reg(s, addr + 4);
        op = ctrl >> 29;
        switch (op) {
        case OP_NULL:
            /* parked: the masked write of 0 stops the path */
            masked_write(s, ctrl & 0xFFFFF, (ctrl >> 20) & 0xF, data);
            return;
        case OP_STATUS0:
            s->s0[i] = addr;
            break;
        case OP_STATUS1:
            s->s1[i] = addr;
            break;
        case OP_UPDATE:
            masked_write(s, ctrl & 0xFFFFF, (ctrl >> 20) & 0xF, data);
            break;
        case OP_NEXT_CMD:
            addr = ctrl & 0x1FFFF;
            continue;
        case OP_NEXT_LLI:
            set_half(s, CH(ch, 0x238 + p * 2), ctrl & 0xFFF8);
            s->subch[i] = half(s, CH(ch, p * 2));
            s->busy[i] = (s->subch[i] & SUBCH_RUN) != 0;
            s->addr0[i] = *reg(s, CH(ch, 0x1B0 + p * 0x10));
            s->addr1[i] = *reg(s, CH(ch, 0x1B4 + p * 0x10));
            s->skip[i] = *reg(s, CH(ch, 0x1B8 + p * 0x10));
            s->uvofs[i] = *reg(s, CH(ch, 0x1BC + p * 0x10));
            s->width[i] = half(s, CH(ch, 0x18 + p * 2));
            tc_x = *reg(s, CH(ch, 0x190 + p * 8));
            tc_y = *reg(s, CH(ch, 0x194 + p * 8));
            if (!s->width[i]) {
                s->width[i] = ((tc_x >> 16) & 0xFFF) - (tc_x & 0xFFF) + 1;
            }
            s->height[i] = ((tc_y >> 16) & 0xFFF) - (tc_y & 0xFFF) + 1;
            s->ext_l[i] = s->ext_r[i] = s->ext_t[i] = s->ext_b[i] = 0;
            s->ext_c[i] = 0;
            if (s->subch[i] & SUBCH_EXT) {
                uint32_t ev = *reg(s, CH(ch, 0x200 + p * 8));
                uint32_t eh = *reg(s, CH(ch, 0x204 + p * 8));

                s->ext_c[i] = ev & 7;
                s->ext_t[i] = (ev >> 16) & 0xFF;
                s->ext_b[i] = ev >> 24;
                s->ext_l[i] = eh & 0xFFFF;
                s->ext_r[i] = eh >> 16;
                s->height[i] += s->ext_t[i] + s->ext_b[i];
            }
            return;
        default:
            qemu_log_mask(LOG_GUEST_ERROR,
                          "nvt-vcap316: ch%d p%d: LLI opcode %u at 0x%x\n",
                          ch, p, op, addr);
            return;
        }
        addr += 8;
    }
    qemu_log_mask(LOG_GUEST_ERROR, "nvt-vcap316: ch%d p%d: LLI loops\n",
                  ch, p);
}

static void vcap_vi_arm(NvtVcap316State *s, int ch)
{
    uint32_t fields = vi_prog(s, ch) ? 1 : 2;

    timer_mod(s->vi_tick[ch], qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              NANOSECONDS_PER_SECOND / (vcap_fps(s, ch) * fields));
}

/*
 * A field's pixel work: the paths' lines into DDR, from a copy of the
 * registers and path state as the field ended (view), on the worker or
 * in the field's timer.
 */
struct VcapWork {
    QSIMPLEQ_ENTRY(VcapWork) next;
    NvtVcap316State *view;
    VcapSrc v;
    int ch, f;
    uint32_t paths;             /* a bit a path written */
    bool end;                   /* the frame ends: complete it when back */
    uint32_t gen;
    uint32_t *xmap, *ymap;      /* the picture source's maps (v's) */
};

static void vcap_work_run(NvtVcap316State *s, VcapWork *w)
{
    NvtVcap316State *view = w->view;
    int p, i;

    /* the picture caches are the device's: the worker keeps them */
    if (view != s) {
        qemu_mutex_lock(&s->lock);
        memcpy(view->pic_cache, s->pic_cache, sizeof(s->pic_cache));
        qemu_mutex_unlock(&s->lock);
    }
    for (p = 0; p < VCAP_PATHS; p++) {
        i = w->ch * VCAP_PATHS + p;
        if (w->paths & (1u << p)) {
            vcap_write_field(view, w->ch, p, i, &w->v, w->f);
        }
    }
    if (view != s) {
        qemu_mutex_lock(&s->lock);
        memcpy(s->pic_cache, view->pic_cache, sizeof(s->pic_cache));
        qemu_mutex_unlock(&s->lock);
    }
}

/* the frame end once its fields are written */
static void vcap_frame_end(NvtVcap316State *s, int ch, const VcapSrc *v)
{
    bool done = false;
    int p;

    s->md_ran[ch] = md_on(s, ch) && vcap_md_frame(s, ch, v);
    for (p = 0; p < VCAP_PATHS; p++) {
        if (s->busy[ch * VCAP_PATHS + p]) {
            vcap_complete(s, ch, p, v);
            done = true;
        }
    }
    for (p = 0; p < VCAP_PATHS; p++) {
        vcap_load(s, ch, p);
    }
    if (done || md_on(s, ch)) {
        s->frame_cnt[ch]++;
    }
    vcap_update_irq(s);
}

static void vcap_work_free(VcapWork *w)
{
    g_free(w->view);
    g_free(w->xmap);
    g_free(w->ymap);
    g_free(w);
}

/* the work back, in order: frame ends of this generation complete */
static void vcap_work_back(void *opaque)
{
    NvtVcap316State *s = opaque;
    VcapWork *w;

    for (;;) {
        qemu_mutex_lock(&s->lock);
        w = QSIMPLEQ_FIRST(&s->done);
        if (w) {
            QSIMPLEQ_REMOVE_HEAD(&s->done, next);
        }
        qemu_mutex_unlock(&s->lock);
        if (!w) {
            return;
        }
        if (w->gen == s->gen) {
            s->inflight[w->ch]--;
            if (w->end) {
                vcap_frame_end(s, w->ch, &w->v);
            }
        }
        vcap_work_free(w);
    }
}

static void *vcap_worker(void *opaque)
{
    NvtVcap316State *s = opaque;
    VcapWork *w;

    rcu_register_thread();      /* its DMA writes read the memory map */
    qemu_mutex_lock(&s->lock);
    for (;;) {
        while (!s->quit && QSIMPLEQ_EMPTY(&s->todo)) {
            qemu_cond_wait(&s->wake, &s->lock);
        }
        if (s->quit) {
            break;
        }
        w = QSIMPLEQ_FIRST(&s->todo);
        QSIMPLEQ_REMOVE_HEAD(&s->todo, next);
        s->busy_work = true;
        qemu_mutex_unlock(&s->lock);

        vcap_work_run(s, w);

        qemu_mutex_lock(&s->lock);
        QSIMPLEQ_INSERT_TAIL(&s->done, w, next);
        s->busy_work = false;
        qemu_cond_broadcast(&s->idle);
        qemu_bh_schedule(s->bh);
    }
    qemu_mutex_unlock(&s->lock);
    rcu_unregister_thread();
    return NULL;
}

/* wait for the worker to finish what it has, then take it back */
/*
 * Wait until the worker is done with its field (all: and with those
 * queued), without the big lock: its DMA may reach an I/O region (a
 * guest's address), which takes it.
 */
static void vcap_wait_worker(NvtVcap316State *s, bool all)
{
    if (!s->started || qemu_thread_is_self(&s->worker)) {
        /* the worker's own DMA into these registers: it cannot wait */
        return;
    }
    qemu_mutex_lock(&s->lock);
    if (s->busy_work || (all && !QSIMPLEQ_EMPTY(&s->todo))) {
        qemu_mutex_unlock(&s->lock);
        bql_unlock();
        qemu_mutex_lock(&s->lock);
        while (s->busy_work || (all && !QSIMPLEQ_EMPTY(&s->todo))) {
            qemu_cond_wait(&s->idle, &s->lock);
        }
        qemu_mutex_unlock(&s->lock);
        bql_lock();
    } else {
        qemu_mutex_unlock(&s->lock);
    }
}

static void vcap_drain(NvtVcap316State *s)
{
    if (!s->started || qemu_thread_is_self(&s->worker)) {
        return;
    }
    vcap_wait_worker(s, true);
    vcap_work_back(s);
}

static void vcap_vm_state(void *opaque, bool running, RunState state)
{
    if (!running) {
        vcap_drain(opaque);     /* RAM and registers saved with the work */
    }
}

/* a field (interlaced) or frame of channel ch ends */
static void vcap_vi_tick(void *opaque)
{
    VcapViTick *t = opaque;
    NvtVcap316State *s = t->s;
    int ch = t->ch, p, i, f;
    bool end;
    Object *rx;
    VcapWork *w;

    if (!(*reg(s, GCTRL1) & GCTRL1_CAPTURE) || !(*reg(s, CH_EN) & (1u << ch))) {
        s->field[ch] = 0;
        vcap_vi_arm(s, ch);
        return;
    }
    if (s->inflight[ch]) {
        /* the last frame's work is still out: this one is not captured */
        vcap_vi_arm(s, ch);
        return;
    }
    w = g_new0(VcapWork, 1);
    w->ch = ch;
    w->gen = s->gen;
    w->v.cfg = vi_cfg(s, ch);
    w->v.prog = vi_prog(s, ch);
    w->v.size = *reg(s, VI_CH_SIZE(ch));
    w->v.n = s->frame_cnt[ch];
    w->v.cam = vcap_camera(s, ch, &rx);
    w->v.scene = vcap_scene(s, w->v.cam);
    w->v.obj = md_on(s, ch) && w->v.cam >= 0;
    f = w->v.prog ? 0 : s->field[ch] & 1;
    if (s->pics[0]) {
        uint32_t size = *reg(s, VI_CH_SIZE(ch)), h = (size >> 16) & 0x1FFF;
        uint32_t k;

        if (s->pics[1] && s->picture_period) {
            /* the scene at the frame's first field: both fields show it */
            int64_t t0 = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) -
                         (f ? NANOSECONDS_PER_SECOND / (vcap_fps(s, ch) * 2)
                            : 0);

            w->v.pic_i = (MAX(t0, 0) / (NANOSECONDS_PER_SECOND *
                                         (int64_t)s->picture_period)) & 1;
        }
        w->v.pic = s->pics[w->v.pic_i];
        w->v.pic_w = s->pic_w;
        w->v.pic_h = s->pic_h;
        w->v.vw = MAX(size & 0x1FFF, 1u);
        w->v.fh = MAX(w->v.prog ? h : 2 * h, 1u);
        w->xmap = g_new(uint32_t, w->v.vw);
        w->ymap = g_new(uint32_t, w->v.fh);
        for (k = 0; k < w->v.vw; k++) {
            w->xmap[k] = MIN((uint64_t)k * s->pic_w / w->v.vw, s->pic_w - 1);
        }
        for (k = 0; k < w->v.fh; k++) {
            w->ymap[k] = MIN((uint64_t)k * s->pic_h / w->v.fh,
                             s->pic_h - 1) * s->pic_w;
        }
        w->v.xmap = w->xmap;
        w->v.ymap = w->ymap;
    }
    w->f = f;
    end = w->v.prog || f == 1;
    w->end = end;
    for (p = 0; p < VCAP_PATHS; p++) {
        i = ch * VCAP_PATHS + p;
        if (!s->busy[i] || !(s->subch[i] & SUBCH_RUN) ||
            (s->subch[i] & SUBCH_NO_DMA)) {
            continue;
        }
        /* a field job (ADDR1 = ADDR0) takes the first field only */
        if (w->v.prog || f == 0 || s->addr1[i] != s->addr0[i]) {
            w->paths |= 1u << p;
        }
    }
    s->field[ch] = end ? 0 : 1;
    if (!s->async || !w->paths) {
        /* in the timer, as the field ends */
        w->view = s;
        if (w->paths) {
            vcap_work_run(s, w);
        }
        if (end) {
            vcap_frame_end(s, ch, &w->v);
        }
        w->view = NULL;
        vcap_work_free(w);
        vcap_vi_arm(s, ch);
        return;
    }
    s->inflight[ch]++;
    qemu_mutex_lock(&s->lock);
    w->view = g_memdup2(s, sizeof(*s));     /* the worker's fields too */
    QSIMPLEQ_INSERT_TAIL(&s->todo, w, next);
    qemu_cond_signal(&s->wake);
    qemu_mutex_unlock(&s->lock);
    if (qtest_enabled()) {
        /* a qtest steps the clock: the frame ends at its time */
        vcap_drain(s);
    }
    vcap_vi_arm(s, ch);
}

/* ---- registers ---- */

static uint64_t nvt_vcap316_read(void *opaque, hwaddr off, unsigned size)
{
    NvtVcap316State *s = opaque;
    uint32_t v;

    if (off >= s->regs_size) {
        return 0;
    }
    switch (off & ~3) {
    case GCTRL1:
        v = *reg(s, GCTRL1) & ~GCTRL1_SINGLE_FIRE;
        break;
    case TS_NOW:
        v = ts_now(s);
        break;
    case FLAG_SYNC:
        v = *reg(s, FLAG_SYNC) | 0xFF;      /* demux sync ready */
        break;
    case CH_2ND_EN:
        v = 0;
        break;
    case HW_CAPABILITY:
        /*
         * [23:20] 4 VIs, [12:8] 8 (NA51068: 16) mask windows, [7:4] the
         * paths that scale, a bit each: all four, [3:0] 4 scalers.  The
         * vendor vcap316_common's vcap_dev_config_hw_capability keeps
         * [7:4] and its LLI tasklet refuses a path's job whose output
         * size differs from its input ("ch#%d-p%d not support scalling")
         * unless the path's bit is set: with 0x4 there (path 2 only) the
         * stock AHB80N04R-MH-V3 App's p0 / p1 got no frames.
         */
        v = s->na51068 ? 0x004010F4 : 0x004008F4;
        break;
    default:
        v = *reg(s, off & ~3);
        break;
    }
    return extract32(v, (off & 3) * 8, size * 8);
}

static bool is_w1c(hwaddr off)
{
    return (off >= FLAG_BASE && off <= FLAG_END) || off == FLAG_6718;
}

static void nvt_vcap316_write(void *opaque, hwaddr off, uint64_t val,
                              unsigned size)
{
    NvtVcap316State *s = opaque;
    hwaddr w = off & ~3;
    uint32_t sh = (off & 3) * 8, m = size == 4 ? ~0u : ((1u << (size * 8)) - 1) << sh;
    uint32_t v = (uint32_t)val << sh, old, ts;
    int ch, p;

    if (off >= s->regs_size) {
        return;
    }
    /* the timestamp so far, by the hold and divider before this write */
    ts = ts_now(s);
    old = *reg(s, w);
    if (is_w1c(w)) {
        *reg(s, w) &= ~(v & m);
        vcap_update_irq(s);
        return;
    }
    *reg(s, w) = (old & ~m) | (v & m);
    switch (w) {
    case GCTRL0:
    case SYNC_DIV:
        if (w == GCTRL0 && ((old ^ *reg(s, w)) & GCTRL0_TIMER_HOLD)) {
            /* the timestamp timer stops and restarts with the hold */
            s->ts_base = ts;
            s->ts_base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        }
        vcap_tick_arm(s);
        break;
    case GCTRL1:
        if (*reg(s, w) & GCTRL1_DMA_STOP) {
            /* stopped: the fields out are written first, nothing after */
            vcap_drain(s);
            *reg(s, FLAG_DMA) |= FLAG_DMA_STOPPED;
        }
        *reg(s, w) &= ~GCTRL1_SINGLE_FIRE;
        break;
    case TS_PRESET:
        s->ts_base = *reg(s, w);
        s->ts_base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        break;
    case TS_DIV:
        s->ts_base = ts;
        s->ts_base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        break;
    case PATH_STOP0:
    case PATH_STOP1:
        /*
         * a stopped path drops the frame it has in flight: its fields
         * queued are not written, the one on the worker is waited for
         */
        if (s->started) {
            VcapWork *q;

            qemu_mutex_lock(&s->lock);
            QSIMPLEQ_FOREACH(q, &s->todo, next) {
                if (q->ch >= (w - PATH_STOP0) * 2 &&
                    q->ch < (w - PATH_STOP0) * 2 + 8) {
                    q->paths &= ~(*reg(s, w) >> ((q->ch % 8) * 4) & 0xF);
                }
            }
            qemu_mutex_unlock(&s->lock);
            vcap_wait_worker(s, false);
        }
        for (ch = (w - PATH_STOP0) * 2; ch < (w - PATH_STOP0) * 2 + 8; ch++) {
            for (p = 0; p < VCAP_PATHS; p++) {
                if (*reg(s, w) & (1u << ((ch % 8) * 4 + p))) {
                    s->busy[ch * VCAP_PATHS + p] = 0;
                }
            }
        }
        break;
    default:
        if (w >= MASK_BASE && w < FLAG_BASE) {
            vcap_update_irq(s);
        }
        break;
    }
}

static const MemoryRegionOps nvt_vcap316_ops = {
    .read = nvt_vcap316_read,
    .write = nvt_vcap316_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

static void nvt_vcap316_reset(DeviceState *dev)
{
    NvtVcap316State *s = NVT_VCAP316(dev);
    int ch;

    vcap_drain(s);
    s->gen++;
    memset(s->inflight, 0, sizeof(s->inflight));
    timer_del(s->tick);
    memset(s->regs, 0, sizeof(s->regs));
    memset(s->busy, 0, sizeof(s->busy));
    memset(s->frame_cnt, 0, sizeof(s->frame_cnt));
    memset(s->md_prev, 0, sizeof(s->md_prev));
    memset(s->md_cam, 0, sizeof(s->md_cam));
    memset(s->md_seq, 0, sizeof(s->md_seq));
    memset(s->md_ran, 0, sizeof(s->md_ran));
    memset(s->md_sts, 0, sizeof(s->md_sts));
    memset(s->md_dseq, 0, sizeof(s->md_dseq));
    memset(s->md_pscene, 0, sizeof(s->md_pscene));
    memset(s->md_ppic, 0, sizeof(s->md_ppic));
    memset(s->field, 0, sizeof(s->field));
    for (ch = 0; ch < VCAP_CHS; ch++) {
        md_cache_free(&s->md_cache[ch]);
    }
    for (ch = 0; ch < ARRAY_SIZE(s->pic_cache); ch++) {
        pic_cache_drop(&s->pic_cache[ch]);
    }
    s->ts_base = 0;
    s->ts_base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    qemu_irq_lower(s->irq);
    for (ch = 0; ch < VCAP_CHS; ch++) {
        vcap_vi_arm(s, ch);
    }
}

/* a version 1 stream's frame timer: the channels have their own now */
static void vcap_frame_v1(void *opaque)
{
}

static void nvt_vcap316_init(Object *obj)
{
    NvtVcap316State *s = NVT_VCAP316(obj);

    int ch;

    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    /* settable at any time (qom-set), so a running camera can be covered */
    object_property_add_uint32_ptr(obj, "cover", &s->cover,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "fog", &s->fog,
                                   OBJ_PROP_FLAG_READWRITE);

    s->tick = timer_new_ns(QEMU_CLOCK_VIRTUAL, vcap_tick, s);
    s->frame = timer_new_ns(QEMU_CLOCK_VIRTUAL, vcap_frame_v1, s);
    for (ch = 0; ch < VCAP_CHS; ch++) {
        s->vt[ch] = (VcapViTick){ s, ch };
        s->vi_tick[ch] = timer_new_ns(QEMU_CLOCK_VIRTUAL, vcap_vi_tick,
                                      &s->vt[ch]);
    }
}

/*
 * A P6 header ("P6", width, height, maxval, '#' comments to the line's
 * end between them, one white-space byte before the raster): the raster's
 * offset in *at.
 */
static bool pnm_header(const char *d, gsize len, gsize *at, unsigned *w,
                       unsigned *h, unsigned *max)
{
    unsigned *val[3] = { w, h, max };
    gsize i = 2;
    int k;

    if (len < 2 || d[0] != 'P' || d[1] != '6') {
        return false;
    }
    for (k = 0; k < 3; k++) {
        uint64_t n = 0;

        for (;;) {
            if (i < len && d[i] == '#') {
                while (i < len && d[i] != '\n' && d[i] != '\r') {
                    i++;
                }
            } else if (i < len && g_ascii_isspace(d[i])) {
                i++;
            } else {
                break;
            }
        }
        if (i >= len || !g_ascii_isdigit(d[i])) {
            return false;
        }
        while (i < len && g_ascii_isdigit(d[i]) && n <= 65536) {
            n = n * 10 + (d[i++] - '0');
        }
        if (n > 65536) {
            return false;
        }
        *val[k] = n;
    }
    if (i >= len || !g_ascii_isspace(d[i])) {
        return false;
    }
    *at = i + 1;
    return true;
}

/*
 * A P6 PPM (8-bit: maxval up to 255, scaled to 255) as Y, Cb, Cr planes,
 * full-range BT.601 (once); one size
 */
static bool vcap_pic_load(NvtVcap316State *s, const char *path,
                          uint8_t **planes, Error **errp)
{
    g_autofree char *data = NULL;
    gsize len, at = 0;
    unsigned w, h, max;
    size_t plane, o;
    const uint8_t *rgb;
    uint8_t *pl;

    if (!g_file_get_contents(path, &data, &len, NULL) ||
        !pnm_header(data, len, &at, &w, &h, &max) ||
        !max || max > 255 || !w || !h || w > 8192 || h > 8192 ||
        at + (gsize)w * h * 3 > len) {
        error_setg(errp, "nvt-vcap316: picture %s is not an 8-bit P6 PPM",
                   path);
        return false;
    }
    if (s->pics[0] && (w != s->pic_w || h != s->pic_h)) {
        error_setg(errp, "nvt-vcap316: picture %s is not %ux%u", path,
                   s->pic_w, s->pic_h);
        return false;
    }
    s->pic_w = w;
    s->pic_h = h;
    plane = (size_t)w * h;
    rgb = (const uint8_t *)data + at;
    pl = g_malloc(plane * 3);
    for (o = 0; o < plane; o++) {
        int r = MIN(rgb[3 * o], max) * 255 / max;
        int g = MIN(rgb[3 * o + 1], max) * 255 / max;
        int b = MIN(rgb[3 * o + 2], max) * 255 / max;

        pl[o] = (77 * r + 150 * g + 29 * b + 128) >> 8;
        pl[plane + o] = MIN(MAX(((-43 * r - 85 * g + 128 * b + 128) >> 8) +
                                128, 0), 255);
        pl[2 * plane + o] = MIN(MAX(((128 * r - 107 * g - 21 * b + 128) >> 8) +
                                    128, 0), 255);
    }
    *planes = pl;
    return true;
}

static void nvt_vcap316_realize(DeviceState *dev, Error **errp)
{
    NvtVcap316State *s = NVT_VCAP316(dev);

    if (s->picture_alt && !s->picture) {
        error_setg(errp, "nvt-vcap316: picture-alt without picture");
        return;
    }
    if ((s->picture && !vcap_pic_load(s, s->picture, &s->pics[0], errp)) ||
        (s->picture_alt &&
         !vcap_pic_load(s, s->picture_alt, &s->pics[1], errp))) {
        return;
    }

    /* NA51103 decodes the 0x1A000 DT window and uses 0x17000 of it */
    s->regs_size = s->na51068 ? VCAP_REGS_68 : VCAP_REGS;
    memory_region_init_io(&s->iomem, OBJECT(dev), &nvt_vcap316_ops, s,
                          TYPE_NVT_VCAP316,
                          s->na51068 ? VCAP_REGS_68 : VCAP_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    if (s->async) {
        qemu_mutex_init(&s->lock);
        qemu_cond_init(&s->wake);
        qemu_cond_init(&s->idle);
        QSIMPLEQ_INIT(&s->todo);
        QSIMPLEQ_INIT(&s->done);
        s->bh = qemu_bh_new(vcap_work_back, s);
        qemu_thread_create(&s->worker, "nvt-vcap", vcap_worker, s,
                           QEMU_THREAD_JOINABLE);
        s->vmse = qemu_add_vm_change_state_handler(vcap_vm_state, s);
        s->started = true;
    }
}

static void nvt_vcap316_unrealize(DeviceState *dev)
{
    NvtVcap316State *s = NVT_VCAP316(dev);
    VcapWork *w;
    int ch;

    for (ch = 0; ch < VCAP_CHS; ch++) {
        timer_del(s->vi_tick[ch]);
    }
    if (!s->started) {
        return;
    }
    vcap_drain(s);
    qemu_mutex_lock(&s->lock);
    s->quit = true;
    qemu_cond_signal(&s->wake);
    qemu_mutex_unlock(&s->lock);
    bql_unlock();
    qemu_thread_join(&s->worker);
    bql_lock();
    while ((w = QSIMPLEQ_FIRST(&s->done))) {
        QSIMPLEQ_REMOVE_HEAD(&s->done, next);
        vcap_work_free(w);
    }
    qemu_del_vm_change_state_handler(s->vmse);
    qemu_bh_delete(s->bh);
    qemu_cond_destroy(&s->idle);
    qemu_cond_destroy(&s->wake);
    qemu_mutex_destroy(&s->lock);
    s->started = false;
}

static const Property nvt_vcap316_props[] = {
    DEFINE_PROP_UINT32("fps", NvtVcap316State, fps, 25),
    DEFINE_PROP_STRING("picture", NvtVcap316State, picture),
    DEFINE_PROP_STRING("picture-alt", NvtVcap316State, picture_alt),
    DEFINE_PROP_UINT32("picture-period", NvtVcap316State, picture_period, 0),
    DEFINE_PROP_BOOL("na51068", NvtVcap316State, na51068, false),
    DEFINE_PROP_BOOL("yuv420-nv21", NvtVcap316State, nv21, false),
    DEFINE_PROP_LINK("ahd", NvtVcap316State, ahd[0], TYPE_XM_AHD, Object *),
    DEFINE_PROP_LINK("ahd1", NvtVcap316State, ahd[1], TYPE_XM_AHD, Object *),
    DEFINE_PROP_LINK("ahd2", NvtVcap316State, ahd[2], TYPE_XM_AHD, Object *),
    DEFINE_PROP_LINK("ahd3", NvtVcap316State, ahd[3], TYPE_XM_AHD, Object *),
    DEFINE_PROP_UINT32("xcap", NvtVcap316State, xcap, 0x03020100),
    DEFINE_PROP_UINT64("top-mux", NvtVcap316State, top_mux, 0),
    DEFINE_PROP_BOOL("async", NvtVcap316State, async, true),
};

#define VCAP_PATH_ARRAY(f) \
    VMSTATE_UINT32_ARRAY(f, NvtVcap316State, VCAP_CHS * VCAP_PATHS)

/*
 * The channels' own timers and field / MD state (this model's VI timing):
 * a subsection, sent while capture is on, so that a version 1 stream
 * still loads (its channels then run from where reset put them).
 */
static bool vcap_vi_needed(void *opaque)
{
    NvtVcap316State *s = opaque;

    return *reg(s, GCTRL1) & GCTRL1_CAPTURE;
}

static const VMStateDescription vmstate_nvt_vcap316_vi = {
    .name = TYPE_NVT_VCAP316 "/vi",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = vcap_vi_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(md_cam, NvtVcap316State, VCAP_CHS),
        VMSTATE_UINT32_ARRAY(md_seq, NvtVcap316State, VCAP_CHS),
        VMSTATE_UINT32_ARRAY(md_ran, NvtVcap316State, VCAP_CHS),
        VMSTATE_UINT32_ARRAY(field, NvtVcap316State, VCAP_CHS),
        VMSTATE_TIMER_PTR_ARRAY(vi_tick, NvtVcap316State, VCAP_CHS),
        VMSTATE_END_OF_LIST()
    }
};

/* the MD frame's state (time period, scene change and tamper bits) */
static const VMStateDescription vmstate_nvt_vcap316_md = {
    .name = TYPE_NVT_VCAP316 "/md",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = vcap_vi_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(md_sts, NvtVcap316State, VCAP_CHS),
        VMSTATE_UINT32_ARRAY(md_dseq, NvtVcap316State, VCAP_CHS),
        VMSTATE_UINT32_ARRAY(md_pscene, NvtVcap316State, VCAP_CHS),
        VMSTATE_UINT32(cover, NvtVcap316State),
        VMSTATE_UINT32(fog, NvtVcap316State),
        VMSTATE_END_OF_LIST()
    }
};

/* the MD reference frame's scene, with picture-alt */
static bool vcap_pic_needed(void *opaque)
{
    NvtVcap316State *s = opaque;

    return vcap_vi_needed(s) && s->pics[1];
}

static const VMStateDescription vmstate_nvt_vcap316_pic = {
    .name = TYPE_NVT_VCAP316 "/pic",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = vcap_pic_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(md_ppic, NvtVcap316State, VCAP_CHS),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_nvt_vcap316 = {
    .name = TYPE_NVT_VCAP316,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, NvtVcap316State, VCAP_SIZE / 4),
        VMSTATE_UINT32(ts_base, NvtVcap316State),
        VMSTATE_INT64(ts_base_ns, NvtVcap316State),
        VMSTATE_UINT32_ARRAY(frame_cnt, NvtVcap316State, VCAP_CHS),
        VMSTATE_UINT32_ARRAY(md_prev, NvtVcap316State, VCAP_CHS),
        VCAP_PATH_ARRAY(busy),
        VCAP_PATH_ARRAY(s0),
        VCAP_PATH_ARRAY(s1),
        VCAP_PATH_ARRAY(subch),
        VCAP_PATH_ARRAY(addr0),
        VCAP_PATH_ARRAY(addr1),
        VCAP_PATH_ARRAY(skip),
        VCAP_PATH_ARRAY(uvofs),
        VCAP_PATH_ARRAY(width),
        VCAP_PATH_ARRAY(height),
        VCAP_PATH_ARRAY(ext_l),
        VCAP_PATH_ARRAY(ext_r),
        VCAP_PATH_ARRAY(ext_t),
        VCAP_PATH_ARRAY(ext_b),
        VCAP_PATH_ARRAY(ext_c),
        VMSTATE_TIMER_PTR(tick, NvtVcap316State),
        VMSTATE_TIMER_PTR(frame, NvtVcap316State),
        VMSTATE_END_OF_LIST()
    },
    .subsections = (const VMStateDescription * const []) {
        &vmstate_nvt_vcap316_vi,
        &vmstate_nvt_vcap316_md,
        &vmstate_nvt_vcap316_pic,
        NULL
    }
};

static void nvt_vcap316_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, nvt_vcap316_reset);
    device_class_set_props(dc, nvt_vcap316_props);
    dc->realize = nvt_vcap316_realize;
    dc->unrealize = nvt_vcap316_unrealize;
    dc->vmsd = &vmstate_nvt_vcap316;
}

static const TypeInfo nvt_vcap316_info = {
    .name = TYPE_NVT_VCAP316,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(NvtVcap316State),
    .instance_init = nvt_vcap316_init,
    .class_init = nvt_vcap316_class_init,
};

static void nvt_vcap316_register_types(void)
{
    type_register_static(&nvt_vcap316_info);
}

type_init(nvt_vcap316_register_types)
