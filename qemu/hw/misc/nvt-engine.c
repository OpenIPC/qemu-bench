/*
 * Novatek HDAL media engine stand-in: a register file that completes jobs.
 *
 * NA51103's media blocks (the VPE scaler, the OSG, and the HDAL engines
 * like them) are run by the HDAL's kdrv_* modules the same way: they
 * program a job -- registers, or a link list of register writes in DDR --
 * set a fire bit in a control register, and sleep until the engine's
 * interrupt reports
 * the job done in a write-1-to-clear status register.  A job that never
 * completes stalls the HDAL's job manager (em_putjob times out after 3 s)
 * and it panics the whole media stack.
 *
 * The model keeps every register as written and, when a write to fire-reg
 * sets a bit of fire-mask, clears those bits after delay-us and sets
 * done-bits in sts-reg, raising the line while sts & en is non-zero
 * (en-reg; all ones when en-reg is 0).  single-reg / single-mask is a
 * second fire bit that starts one job from the registers (the OSG's GLB
 * FIRE, the AGE's CTRL start), completed the same way.  The engine's own
 * registers, offsets and bits come from the machine, per engine, from its
 * kdrv module.
 *
 * With ll-reg set, a fire with a bit of ll-fire-mask first runs the link
 * list whose 40-bit address is at ll-reg (low word) and ll-hi-reg (bits
 * 39:32; ll-reg + 4 unless set -- the OSG's is 0x340).  The list is what
 * the engine would otherwise be programmed with -- the interrupt enable
 * included -- as 64-bit commands, low word first
 * (vpe_drv_ll_write_reg() and friends):
 *
 *   hi[31:28] = 8   register write: hi[12:0] offset (ll-off-mask; the
 *                   OSG's [11:0], its byte enables in [15:12]), lo the value
 *   hi[31:28] = 2   run the job programmed so far, then continue at
 *                   hi[15:0]:lo[31:8], lo[3:0] the job id
 *   hi[31:28] = 0   run the job programmed so far and end the list, lo[3:0]
 *                   the job id
 *
 * A list is a run of jobs: the VPE puts each column of a picture wider
 * than one column in a segment of its own, with its own column registers
 * and a "next" after it (kdrv_vpe's vpe_drv_flow_proc() /
 * vpe_drv_ll_add_next_cmd(), the next command 16-byte aligned), and links
 * the jobs of a group with "next" too (vpe_drv_ll_link_blk()); the SSCA
 * does the same with the stripes of a wide picture (ssca_drv_ll_*).  So
 * an engine that does pixel work does it at every "next" and at the end.
 *
 * ll-hi-shift moves bits 39:32 within ll-hi-reg (SSCA keeps bits 35:32 in
 * 0xA8 [31:28], beside other settings: shift 28, four bits).
 *
 * ll-format 2 is the OSG's list (osg_drv_ll_write_reg(),
 * osg_drv_ll_fire_cmd(), osg_drv_ll_fire_rot_cmd(),
 * osg_drv_ll_fire_null_cmd()): its jobs follow each other in the list
 * with no address in between, so
 *
 *   hi[31:28] = 8   register write, as above
 *   hi[31:28] = 2   end of a job: run it, go on with the next command
 *   hi[31:28] = 3   a rotated graphic's rotation pass (then a 2)
 *   hi[31:28] = 0   end of the list, lo[3:0] the table index
 *
 * ll-format 1 is the AGE's list instead, hi[31:24] the operation:
 *
 *   hi[31:24] = 1   register write: hi[15:0] the word offset, lo the value
 *   hi[31:24] = 6   continue at lo
 *   hi[31:24] = 7   (an engine event to wait for; nothing to wait for here)
 *   hi = lo = 0     end of the list
 *
 * ll-active-reg, when set, reads 1 once a list has run (the AGE's 0x410,
 * which its interrupt handler takes as list mode) and 0 after a single
 * fire.
 *
 * trace=on logs every list command (hi, lo), for working out an engine's
 * registers from a running firmware.
 *
 * yuv420-nv21=on (the NA51068 and NA51103 machines' engines; not
 * NA51090's): the chip's 4:2:0 semi-planar pictures hold their chroma
 * pairs Cr first (NV21), as HDAL's YUV420 is on those chips (NT9832x SDK
 * vendor_common.h: VENDOR_COMMON_PXLFMT_YUV420_TYPE is
 * VENDOR_YUV420SP_TYPE_NV21).  The VPE's and VPE321's sources, outputs
 * and TMNR references, the OSG's 4:2:0 targets and the DEI's 4:2:0
 * destinations then read and write Cr at the even byte, Cb at the odd
 * one; a palette or mask colour's Cb and Cr go to their places.  The UV
 * swap bits (VPE / VPE321 0x008 [24] source, [25] / [26] TMNR reference
 * read / write) swap that order -- the order the flows ask them for, a
 * picture of the other order (vendor_videoproc.h
 * VENDOR_VIDEOPROC_FLAG_UV_SWAP: "uv swap when vproc getting yuv from
 * decoder").  Off, every 4:2:0 picture is NV12 (Cb first).  4:2:2 is
 * always Cb Y0 Cr Y1; the SSCA's and the AGE's formats name their order.
 *
 * work= picks the pixel work a job does, from the engine's registers:
 *
 * work=age: the AGE's status (kdrv_age's age_eng_isr_hw_reg()).  In list
 * mode the handler reads 0x404: bit 0 "cmd mode busy" (then it does
 * nothing), bit 1 "op code error"; with bit 0 clear the list is over and
 * its jobs complete (age_drv_ctl_isr_cb_ll() returns early, the jobs left
 * pending, when the value it is given has bit 0 set).  In single mode it
 * reads 0x004, whose bit 9 set means the engine is still busy.  Nothing
 * is ever written back, so the model raises the line at the end of a job
 * with 0x404 / 0x004 reading 0 -- done, no error -- and lowers it when
 * either is read.  0x404 bit 0 / 0x004 bit 9 read 1 while a job runs.
 * A job (the CTRL = 1 in its list, or a single fire) draws (the open
 * drivers' docs/gfx2d.md, "AGE", from the vendor's recorded lists):
 *
 *   0x080  source 1: [19] as it is, or [21] and [0] through the flip /
 *          rotation [18:16]: 0, 90, 180, 270 degrees clockwise, 4..7
 *          the same then mirrored top to bottom (the stock App's
 *          ROTATE_90 / 180 / 270 are 1 / 2 / 3, MIRRORY 4, MIRRORX 6);
 *          [20] source 2 is a picture; 0x0C0 [2] source 2 is the
 *          pattern colour 0x0E0 (ARGB, bytes reversed)
 *   0x0A4  source 1's size, 0x0A8 the destination's when there is no
 *          source 1, [15:0] width - 1, [31:16] height - 1
 *   0x018 / 0x01C / 0x020 [15:0]  source 1's unpack words, which tell
 *          its layout: ARGB8888, ARGB1555, RGBA5551 (the 1-bit alpha's
 *          values for bit 0 / 1 in 0x020 [31:24] / [23:16]), 24-bit
 *          (BGR, RGB, YUV), YUV + an alpha plane, Y + UV 4:2:0, Y8,
 *          UYVY, three planes; 0x060.. source 2's
 *   0x134..0x140  the destination's pack words, the same layouts
 *   0x038.. / 0x044.. / 0x14C..  the planes' addresses; line offsets
 *          0x054 / 0x058 / 0x05C / 0x158 / 0x15C, bits 19:16 in 0x15C
 *          [31:16] and 0x160
 *   0x024.. / 0x06C.. / 0x120..  the colour blocks: source 1's and
 *          source 2's raw channels to the working colours, and those to
 *          the destination's raw channels (a permutation, or YUV <-> RGB)
 *   0x104  the Porter-Duff factors of source 1 over source 2
 *
 * work=ssca: the SSCA's scaling (docs/gfx2d.md of the open drivers;
 * ssca_eng_set_*_buf_reg(), NA51068's ssca_reg.h), nearest neighbour:
 *
 *   0x004  [3:0] input format, [7:4] output format: 0 Y8, 1 VYUY, 2 UYVY,
 *          3 YUYV, 4 YVYU (4:2:2 packed), 5 / 6 4:2:0 semi-planar UV / VU,
 *          7 ARGB8888, 8 ARGB1555 (ARGB only to the same format); [13]
 *          integral image (not done)
 *   0x020  input [10:0] width, [28:16] height; 0x028 [19:0] its line
 *          offset, [31:28] address bits 35:32; 0x02C its address, 0x09C
 *          its UV (0x098 [31:28] bits 35:32)
 *   0x030  first sample, [8:0] integer and [31:16] fraction of a pixel
 *   0x034  [0] / [1] horizontal / vertical up, [6:2] / [11:7] the down
 *          rates; 0x038 [15:0] / [31:16] the factors: one output pixel is
 *          factor / 65536 input pixels up, (rate + 1) + factor / 65536 down
 *   0x064  output [12:0] width, [28:16] height; 0x070 [19:0] line offset,
 *          [31:28] address bits 35:32; 0x074 its address, 0x0A4 its UV
 *          (0x0A0 [31:28] bits 35:32)
 *   uv-follows=on (NA51068's SSCA, which has no UV address registers):
 *          each 4:2:0 UV plane follows its Y plane, at address + line
 *          offset * height
 *
 * work=osg: the OSG's drawing (docs/osg.md; osg_drv_eng_gen_*): raster
 * targets (GLB [15:14] 0; an SCE 4:2:0 target, GLB [11], is drawn through
 * the nvt-sce.h stand-in the capture / VPE / encoder models keep SCE
 * pictures in, nvt-vpe-pix.c.inc's PIC_SCE) and
 * macroblock-scan ones ([15:14] 1..3, nvt-vpe-pix.c.inc's PIC_MB: YUV420
 * MB, and YUV422 MB as packed pairs in 16x16-pixel tiles): GLB [13] a
 * 4:2:0 semi-planar target (Cb first, or Cr with yuv420-nv21),
 * else 4:2:2 packed Cb Y0 Cr Y1; TAR1 0x010 the target, TAR2 0x014
 * [12:0] its width, TAR0 0x00C [12:0] its height; GRA1 0x01C [12:0] /
 * [28:16] the window's width / height at DSP0 0x020 [12:0] / [28:16];
 * DSP1 0x024 [6:4] the foreground alpha step (0..6 eighths, 7 opaque).
 * GLB [8:7] the operation:
 *   1 mask: MSK 0x028 [7:0] Cb, [15:8] Y0, [23:16] Cr, [31:24] Y1; DSP1
 *     [16] hollow with a [18:17] 2 / 4 / 6 / 8-pixel border
 *   0 graphic: GRA0 0x018 the picture (lines packed, a 1/2/4-bit line
 *     rounded up to a byte), GLB [28:26] its format: 0 ARGB1555 (A set:
 *     the foreground step, clear: DSP1 [2:0] the background one), 1
 *     ARGB8888, 2 / 3 / 4 1 / 2 / 4 bits a pixel (the lowest bits of a
 *     byte first) through PAL0..15 0x300.. (B G R A bytes), these three
 *     with their own 8-bit alpha; GLB [23] the colour key CKEY 0x060 (B G
 *     R A bytes; [2] compares alpha too) takes its pixels out; RGB to
 *     YCbCr through CST0..2 0x040.. (signed 8-bit weights / 128, Cb and Cr
 *     + 128); a 4:2:0 / 4:2:2 target's chroma from each pair's even pixel
 *     (on the even line); on an MB target ROT_MODE [15:14] 3 / 2 turns
 *     it 90 / 270 degrees (gh wide, gw high at DSP0): the rotation pass
 *     (GLB [4] with FIRE, or the list's 0x3) writes it turned into the
 *     ROT work buffer 0x050 (16x16 blocks, nvt_osg_rot_pass()) and the
 *     blend that follows draws from there
 *   2 mosaic: blocks of 8 << DSP1 [21:20] from the window's corner, each
 *     its samples' rounded average inside the window
 * The masks follow kdrv_osg exactly; the graphic's alpha and chroma
 * sampling, the mosaic's averaging, the 4:2:2 MB layout, the 90 / 270
 * directions and the work buffer's layout are this model's reading, not
 * checked against the silicon.
 *
 * scaler=on (work=vpe) makes a job also do the VPE's pixel work, kdrv_vpe's
 * register layout (vpe_eng_set_*_buf_reg(); the open driver's
 * docs/vpe.md):
 *
 *   0x008  [12:10] source format: 0 the job fills (the NVR's "clear
 *          window" jobs; the open driver's fill jobs program 0 and no
 *          source), else an NV12 picture is scaled (3 YUV420 SCE, the
 *          capture's nvt-sce.h stand-in; 7 the decoder's 16x2 H.265
 *          tiles); [5:4] rotation, [27] / [28] V / H flip
 *   0x010  source size, [13:0] width -- also the line offset -- and
 *          [29:16] height; UV follows Y at width x height
 *   0x01C  the processed part, [28:16] width, [13:0] height, from row
 *          0x020 [12:0]; ignored unless inside 0x010, since the NVR's
 *          preview jobs leave it as an earlier job set it
 *   0x308  source Y; 0x30C [3:0] its bits 35:32
 *   0x800  the column: [11:0] its width, [28:16] its x in the source
 *   0x360 + 8 r   output r's frame (UV after Y), +4 [3:0] bits 35:32
 *   0x500 + 0x80 r  output r: +0x00 [0] on (when no output has it set, as
 *          in the NVR's lists, output 0 is used, NV12), [13:11] format (0
 *          packed 4:2:2, 2 NV12, 3 / 4 SCE in the nvt-sce.h stand-in,
 *          5 NV12 in 16x2 tiles), [18:16] the background
 *          palette entry (0x260 + 4 n: [7:0] Y, [15:8] Cb, [23:16] Cr);
 *          +0x08 [13:0] the scaled height; +0x0C the frame, [13:0] width
 *          (the line offset), [29:16] height; +0x10 [12:0] the window's y;
 *          +0x14 / +0x58 the result region in the window (y, height /
 *          [10:0] x, [27:16] width; 0: all of it): where the scaled
 *          picture goes in it (the vendor kdrv_vpe scales to the region,
 *          open_kdrv_vpe to the window, the region all of it), written
 *          only there; +0x18 / +0x5C a hole in the window not written
 *          (same layout); +0x1C / +0x60 the scaler's input crop in the
 *          column's part (0: all of it); +0x50 [11:0] the column's
 *          scaled width; +0x54 [12:0] its window's x in the frame,
 *          [27:16] its width; +0x10 [29:16] the window's height
 *
 * So a crop is the column's x and width, the processed part's y and
 * height, and the outputs' input crops; a column job writes its part of
 * the window.  As on VPE321 the engine sees the whole source turned
 * (0x008 [5:4]: 2 clockwise, 3 counter-clockwise) and flipped, and all of
 * these are in that picture: kdrv_vpe's vpe_eng_column_sca_config gives
 * an H flip's crop x as W - (x + w), a V flip's y as H - (y + h), a
 * turned crop in the turned picture, and plans the columns there left to
 * right, so a flipped job of several columns is the mirror as a whole.
 * The model scales by nearest neighbour.  The
 * column's part first goes through the blocks 0x004
 * enables (nvt-vpe-pix.c.inc: [3] sharpening, [4] MRNR, [5] TMNR,
 * [15:8] the privacy masks, in the engine picture's coordinates) and the
 * range conversion of 0x008 [21:20]; each output's crop of it is then
 * scaled and range-converted by the output's control [9:8].  A 4:2:2
 * source (also format 0) is not distinguished from a fill job.
 *
 * The NVR's preview windows read the decoder's reduced copies, and its
 * single-channel view the decoder's full pictures (nvt-h26xdec); both
 * have their UV right after Y.  The destinations are the LCD300's video
 * frames.
 *
 * work=vpe321: NA51068's VPE321 (vpe321_drv.ko; the open driver's
 * vpe321_regs.c, from the vendor's register-definition tables).  Every
 * "next" and the end run one job:
 *
 *   0x004  [26:24] columns - 1, [5] motion detection, [6] the default
 *          bitmap mask;  0x008 [12:10] source format (0 packed 4:2:2 Cb
 *          Y0 Cr Y1, 1 the same in macroblock scan, 4 NV12, 5 YUV420 MB,
 *          6 the H.265 decoder's 16x2 tiles), [8] SCE, [5:4] rotation,
 *          [24] UV swap, [27] / [28] V / H flip, [23] md_clr
 *   0x010  source [12:0] width (the line offset), [28:16] height;
 *          0x01C [12:0] processed height from row 0x020 [12:0]; 0x304 the
 *          source (UV after Y at width x height)
 *   0x800 + 0x20 k  column k: [12:0] width, [28:16] x in the source
 *   0x260 + 4 n  palette n: [7:0] Y, [15:8] Cb, [23:16] Cr
 *   output r at 0x500 + 0x80 r (0xC00 + 0x80 (r - 2) for r >= 2):
 *          +0x00 [0] on, [2] crop, [11] NV12 (else packed 4:2:2), [13:12]
 *          copies, [18:16] background entry; +0x04 per copy [d] SCE,
 *          [9:8 + 2 d] tiles (1: macroblock scan, YUV420 MB or YUV422
 *          MB); +0x08 [12:0] scaled
 *          height; +0x0C frame [12:0] width (line offset), [28:16]
 *          height; +0x10 window y / height; +0x14 result y / height in it;
 *          +0x18 hole y / height; +0x1C crop y / height
 *   its column k at 0x600 + 0x100 r + 0x20 k (0xD00 + ... for r >= 2):
 *          +0x00 [12:0] scaled width; +0x04 window x / width; +0x08
 *          result x / width; +0x0C hole x / width; +0x10 crop [11:0] x /
 *          [28:16] width; +0x14 [12:0] / [28:16] the scaled columns kept,
 *          [31] none
 *   0x340 + 0xC r + 4 d  copy d of output r
 *
 * The engine sees the source turned (0x008 [5:4]) and flipped, and the
 * processed rows, the columns and the crops are in that picture (as
 * vpe321_drv computes them).  Column k's part of it goes through the
 * blocks 0x004 enables (nvt-vpe-pix.c.inc: [1] edge smoothing, [2]
 * sharpening, [3] MRNR, [4] TMNR in their pipe order 0x3C0, [15:8] the
 * privacy masks with the bitmap ones) and 0x008 [21:20]'s range
 * conversion, and with [5] motion detection reads it (v321_md_col());
 * its crop is then
 * scaled to the scaled width and height by nearest neighbour; the kept
 * scaled columns go to the result region, the rest of the window takes
 * the background entry, the hole is not written.  An SCE (4:2:0) source
 * is read, and an SCE copy written, in the nvt-sce.h stand-in that
 * nvt-vcap316 writes for its SCE outputs and nvt-h26x reads: lines at
 * HDAL's SCE line offset, each kept resampled in 3/4 of its width, the
 * CbCr lines after the luma ones.  A copy in macroblock scan (YUV420 MB, what
 * NA51068's JPEG encoder reads: NV12 with the luma in tiles of 16x16 and
 * the CbCr in tiles of 16x8 bytes, raster order; YUV422 MB) is written
 * so; tiles value 2 / 3 and the H.264 decoder's format 7 are not
 * modelled; the phase (+0x00 [30:16]) is ignored.
 *
 * async=on (the default) runs the VPE's jobs (work=vpe, NA51103's layout)
 * off the vCPUs and the big lock.  The fire takes the list's register
 * writes at once, as before, and keeps a copy of the registers at each
 * job of it ("next" / end, or the single fire); a worker thread of the
 * engine's own then does the pixel work of the copies, one fire after
 * the other in the order they came, reading and writing guest RAM as the
 * synchronous model did (the worker never takes the big lock for RAM).
 * The fire completes -- fire bits clear, done-bits set, the line up --
 * at delay-us after the fire, as before, or when its work is back if
 * that is later: kdrv_vpe (vendor and open) waits for the interrupt and
 * times a job out only after seconds.  Under qtest the virtual clock
 * moves only when the test says so; a job still running at its deadline
 * is then waited for there, so a test sees the same bytes after the
 * same clock_step as with async=off, which does the work in the
 * register write as before.  A reset forgets fires not yet done; a stop
 * of the VM (savevm, migration) waits for the worker and completes what
 * it did, so the RAM and the registers saved hold it.
 *
 * na51090=on is NA51090's kdrv_vpe, done as before from the list's final
 * registers: the window's width in 0x604 [28:16]
 * and its x in 0x604 [11:0], its y in 0x510 [12:0], 14-bit sizes, and
 * 0x30C / 0x364 bits 35:32 of the addresses (both UVs follow their Ys);
 * 0x550 / 0x508 / 0x50C as NA51103, 0x800 [15:0] the source stride.
 * Source formats 3 and 6 are its compressed ones, the decoder's reduced
 * copies: nvt-h26xdec's stand-in, rows resampled to the stride the driver
 * sizes them to, ((width + 31) & ~31) * 3 / 4, 16-aligned.
 *
 * work=dei: NA51103's DEI (kdrv_dei) and NA51068's DEI321 (kdrv_dei321),
 * one register file: the deinterlace -- weave, motion-adaptive, bob -- and
 * TMNR, see nvt_dei_job().
 *
 * The DEI has no interrupt enable: neither its vendor driver nor the open
 * one writes one (dei_eng_*: CTRL 0x000, STATUS 0x01C, 0x180 and 0x200
 * directly, the rest through the list; nothing at 0x00C..0x018), so its
 * line follows the status alone.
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
#include "system/qtest.h"
#include "system/runstate.h"
#include "qemu/thread.h"
#include "qemu/main-loop.h"
#include "qemu/queue.h"
#include "qemu/rcu.h"

#define TYPE_NVT_ENGINE "nvt-engine"
OBJECT_DECLARE_SIMPLE_TYPE(NvtEngineState, NVT_ENGINE)

enum {
    WORK_NONE,
    WORK_VPE,
    WORK_SSCA,
    WORK_OSG,
    WORK_AGE,
    WORK_VPE321,
    WORK_DEI,
};

typedef struct NvtEngineWork NvtEngineWork;

struct NvtEngineState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *timer;
    uint8_t *regs;              /* size bytes, 32-bit registers */
    int work_kind;
    bool age_irq;               /* work=age: a job ended, not yet read */
    bool osg_rot_valid;         /* work=osg: ROT holds this job's graphic */

    /* properties */
    char *name;
    char *work;
    uint32_t size;
    uint32_t fire_reg;
    uint32_t fire_mask;
    uint32_t single_reg;
    uint32_t single_mask;
    uint32_t sts_reg;
    uint32_t en_reg;
    uint32_t done_bits;
    uint32_t delay_us;
    uint32_t ll_reg;
    uint32_t ll_hi_reg;
    uint32_t ll_off_mask;
    uint32_t ll_hi_shift;
    uint32_t ll_format;
    uint32_t ll_active_reg;
    uint32_t ll_fire_mask;
    bool trace;
    bool scaler;
    bool na51090;
    bool uv_follows;
    bool nv21;                  /* 4:2:0 chroma pairs Cr first (NV21) */
    bool async;                 /* work=vpe: jobs on the worker thread */
    uint32_t threads;           /* VPE filters: bands of rows at once */
    uint32_t jobs;

    /*
     * async: the worker and its queues.  lock guards todo, done, busy and
     * quit; the rest belongs to the main loop (the big lock).
     */
    QemuThread thread;
    QemuMutex lock;
    QemuCond wake;              /* todo has work, or quit */
    QemuCond idle;              /* a fire's work is done */
    QSIMPLEQ_HEAD(, NvtEngineWork) todo;
    QSIMPLEQ_HEAD(, NvtEngineWork) done;
    QSIMPLEQ_HEAD(, NvtEngineWork) fires;   /* not complete yet, in order */
    bool busy;                  /* the worker is doing a fire's work */
    bool quit;
    QEMUBH *bh;                 /* done has work: take it back */
    NvtEngineWork *collect;     /* the fire being taken, or NULL */
    uint32_t nfires;            /* on fires */
    uint32_t gen;               /* a reset forgets fires of other gens */
    VMChangeStateEntry *vmse;
};

#define LL_OP_END           0x0
#define LL_OP_NEXT          0x2
#define LL_OP_ROT           0x3
#define LL_OP_WRITE         0x8
#define LL_MAX_CMDS         65536

/* the AGE's status registers (work=age) */
#define AGE_STS             0x004       /* single mode: [9] busy */
#define AGE_STS_BUSY        0x200
#define AGE_LL_STS          0x404       /* list mode: [0] busy, [1] op error */
#define AGE_LL_BUSY         0x1

static uint32_t *reg(NvtEngineState *s, hwaddr off)
{
    return (uint32_t *)(s->regs + off);
}

static uint32_t rd(NvtEngineState *s, hwaddr off)
{
    return off + 4 <= s->size ? *reg(s, off) : 0;
}

static void nvt_engine_update_irq(NvtEngineState *s)
{
    uint32_t en = s->en_reg ? *reg(s, s->en_reg) : UINT32_MAX;

    if (s->work_kind == WORK_AGE) {
        qemu_set_irq(s->irq, s->age_irq);
        return;
    }
    qemu_set_irq(s->irq, (*reg(s, s->sts_reg) & en) != 0);
}

static void nvt_engine_done(void *opaque)
{
    NvtEngineState *s = opaque;

    *reg(s, s->fire_reg) &= ~s->fire_mask;
    if (s->single_mask) {
        *reg(s, s->single_reg) &= ~s->single_mask;
    }
    if (s->work_kind == WORK_AGE) {
        /* done, no op code error: what age_eng_isr_hw_reg() completes */
        *reg(s, AGE_LL_STS) &= ~(AGE_LL_BUSY | 0x2);
        *reg(s, AGE_STS) &= ~(AGE_STS_BUSY | 0x11);
        s->age_irq = true;
    } else {
        *reg(s, s->sts_reg) |= s->done_bits;
    }
    nvt_engine_update_irq(s);
}

/* ---- guest memory helpers ---- */

static void mem_read(hwaddr a, void *buf, size_t len)
{
    address_space_read(&address_space_memory, a, MEMTXATTRS_UNSPECIFIED,
                       buf, len);
}

static void mem_write(hwaddr a, const void *buf, size_t len)
{
    address_space_write(&address_space_memory, a, MEMTXATTRS_UNSPECIFIED,
                        buf, len);
}

#include "hw/misc/nvt-sce.h"
#include "hw/misc/nvt-rows.h"
#include "nvt-vpe-pix.c.inc"

/*
 * A column's processed part of the source as the engine sees it: the
 * whole source turned (0x008 [5:4]: 2 clockwise, 3 counter-clockwise)
 * and flipped (0x008 [27] / [28]) -- both drivers give the processed
 * rows, the columns and the crops in that picture (vpe321_drv; kdrv_vpe's
 * vpe_eng_column_sca_config: an H flip's crop x is W - (x + w), the
 * columns are planned in the mirrored frame, left to right) -- rows
 * [py, py + b->h), columns [px, px + b->w).
 */
static void vpe_read_turned(const VpePic *sp, int rot, bool hf, bool vf,
                           uint32_t px, uint32_t py, VpeBuf *b)
{
    uint32_t x0, y0, x1, y1, i, j, x, y;
    VpeBuf t;

    if (!rot && !hf && !vf) {
        vpe_pic_read(sp, px, py, b);
        return;
    }
    vpe_unmap(rot, hf, vf, sp->stride, sp->h, px, py, &x0, &y0);
    vpe_unmap(rot, hf, vf, sp->stride, sp->h, px + b->w - 1, py + b->h - 1,
              &x1, &y1);
    if (x0 > x1) {
        x = x0, x0 = x1, x1 = x;
    }
    if (y0 > y1) {
        y = y0, y0 = y1, y1 = y;
    }
    if (!vpe_buf_alloc(&t, x1 - x0 + 1, y1 - y0 + 1)) {
        return;
    }
    vpe_pic_read(sp, x0, y0, &t);
    for (j = 0; j < b->h; j++) {
        for (i = 0; i < b->w; i++) {
            vpe_unmap(rot, hf, vf, sp->stride, sp->h, px + i, py + j, &x, &y);
            VB(b, 0, i, j) = VB(&t, 0, x - x0, y - y0);
            VB(b, 1, i, j) = VB(&t, 1, x - x0, y - y0);
            VB(b, 2, i, j) = VB(&t, 2, x - x0, y - y0);
        }
    }
    vpe_buf_free(&t);
}


/* ---- VPE (NA51103's kdrv_vpe layout) ---- */

/* a rectangle within [0, w) x [0, h), or all of it when empty or outside */
static void sub_rect(uint32_t *x, uint32_t *y, uint32_t *w, uint32_t *h,
                     uint32_t fw, uint32_t fh)
{
    if (!*w || !*h || *x + *w > fw || *y + *h > fh) {
        *x = *y = 0;
        *w = fw;
        *h = fh;
    }
}

static bool in_rect(uint32_t x, uint32_t y, uint32_t rx, uint32_t ry,
                    uint32_t rw, uint32_t rh)
{
    return x >= rx && x < rx + rw && y >= ry && y < ry + rh;
}

/*
 * Output r of one VPE job (one column): the column's processed part of
 * the source, b (NULL for a fill job), cropped by the output's scaler
 * crop, turned and flipped (0x008 [5:4], [27], [28]), scaled into the
 * column's part of the window.  The frame's format is the control's
 * [13:11]: 0 packed 4:2:2, 2 NV12, 3 / 4 SCE (in the nvt-sce.h stand-in,
 * as the capture model keeps them), 5 NV12 in 16x2 tiles ("420HEVC",
 * the H.265 decoder's layout); the NVR's lists, which turn no output on
 * (implicit is set), are NV12.
 */
static void nvt_vpe_out(NvtEngineState *s, int r, const VpeBuf *b,
                        bool implicit)
{
    hwaddr o = 0x500 + 0x80 * r;
    uint32_t ctrl = rd(s, o);
    uint32_t fw = rd(s, o + 0x0C) & 0x3FFF;
    uint32_t fh = (rd(s, o + 0x0C) >> 16) & 0x3FFF;
    uint32_t dw = rd(s, o + 0x50) & 0xFFF, dh = rd(s, o + 0x08) & 0x3FFF;
    uint32_t wx = (rd(s, o + 0x54) & 0x1FFF) & ~1u;
    uint32_t wy = rd(s, o + 0x10) & 0x1FFF;
    uint32_t rx = rd(s, o + 0x58) & 0x7FF, rw = (rd(s, o + 0x58) >> 16) & 0xFFF;
    uint32_t ry = rd(s, o + 0x14) & 0x1FFF;
    uint32_t rh = (rd(s, o + 0x14) >> 16) & 0x3FFF;
    uint32_t px = rd(s, o + 0x5C) & 0x7FF, pw = (rd(s, o + 0x5C) >> 16) & 0xFFF;
    uint32_t py = rd(s, o + 0x18) & 0x1FFF;
    uint32_t ph = (rd(s, o + 0x18) >> 16) & 0x3FFF;
    uint32_t kx = rd(s, o + 0x60) & 0x7FF, kw = (rd(s, o + 0x60) >> 16) & 0xFFF;
    uint32_t ky = rd(s, o + 0x1C) & 0x1FFF;
    uint32_t kh = (rd(s, o + 0x1C) >> 16) & 0x3FFF;
    uint32_t fmt = implicit ? 2 : (ctrl >> 11) & 7;
    /* 3 / 4 (YUV420 SCE, Y SCE): the nvt-sce.h stand-in, as read */
    VpePic dp = { .base = rd(s, 0x360 + 8 * r) |
                          ((hwaddr)(rd(s, 0x364 + 8 * r) & 0xF) << 32),
                  .stride = fw, .h = fh, .nv12 = fmt != 0, .crcb = s->nv21,
                  .tiles = fmt == 5 ? PIC_T16X2 :
                           fmt == 3 || fmt == 4 ? PIC_SCE : PIC_RASTER };
    uint32_t bg = rd(s, 0x260 + 4 * ((ctrl >> 16) & 7));
    uint32_t x, y;
    g_autofree uint8_t *yv = NULL, *cv = NULL;
    g_autofree bool *keep = NULL, *ckeep = NULL;
    uint8_t lut[2][256];

    uint32_t ww = (rd(s, o + 0x54) >> 16) & 0xFFF;
    uint32_t wh = (rd(s, o + 0x10) >> 16) & 0x3FFF;

    if (!dw) {
        dw = ww;
    }
    ww = ww ? ww : dw;
    wh = wh ? wh : dh;
    if (!dw || !dh || !fw || !fh || !dp.base || wx + ww > fw || wy + wh > fh) {
        return;
    }
    if (fmt == 1 || fmt > 5) {
        qemu_log_mask(LOG_UNIMP, "%s: output %d format %u not modelled\n",
                      s->name, r, fmt);
        return;
    }
    /*
     * The result region is where in the window the scaled picture goes:
     * the vendor kdrv_vpe scales to it (0x550 = its width) and places it
     * by it (a 960-wide pattern at x 960 of a 1920 window); open_kdrv_vpe
     * scales to the window and leaves the region the whole of it.  The
     * picture is written only inside the region, the hole (window
     * coordinates too) left alone.
     */
    sub_rect(&rx, &ry, &rw, &rh, ww, wh);
    rw = MIN(rw, dw);
    rh = MIN(rh, dh);
    if (!pw || !ph) {
        px = py = pw = ph = 0;
    }
    if (b) {
        /* the scaler's input crop, within the column's part */
        sub_rect(&kx, &ky, &kw, &kh, b->w, b->h);
    }
    vpe_drt_lut((ctrl >> 8) & 3, lut);
    yv = g_malloc(dw + 2);
    cv = g_malloc(dw + 2);
    keep = g_malloc0(dw + 2);
    ckeep = g_malloc0(dw + 2);
    for (y = 0; y < rh; y++) {
        for (x = 0; x < rw; x++) {
            /*
             * a pair's chroma from its even pixel, which keeps it: the
             * pairs and the byte's plane go by the column in the picture
             * (the region may start at an odd one)
             */
            uint32_t xa = wx + rx + x;
            uint32_t xe = MAX(xa & ~1u, wx + rx) - (wx + rx);
            int cp = vpe_pic_cplane(&dp, xa);

            keep[x] = in_rect(rx + x, ry + y, px, py, pw, ph);
            ckeep[x] = in_rect(rx + xe, ry + y, px, py, pw, ph);
            if (!b) {
                yv[x] = bg & 0xFF;
                cv[x] = (bg >> (8 * cp)) & 0xFF;
                continue;
            }
            yv[x] = lut[0][VB(b, 0, kx + x * kw / dw, ky + y * kh / dh)];
            cv[x] = lut[1][VB(b, cp, kx + xe * kw / dw, ky + y * kh / dh)];
        }
        vpe_put_row(&dp, wy + ry + y, wx + rx, wx + rx + rw, yv, cv, keep,
                    ckeep);
    }
}

/*
 * One VPE job, or one column of it: the column's part of the source
 * (UV after Y), through the pre-scaler blocks, then every output it has
 * on.
 */
static void nvt_vpe_job(NvtEngineState *s)
{
    uint32_t sw = rd(s, 0x010) & 0x3FFF, sh = (rd(s, 0x010) >> 16) & 0x3FFF;
    uint32_t cw = rd(s, 0x800) & 0xFFF, cx = (rd(s, 0x800) >> 16) & 0x1FFF;
    uint32_t ch = rd(s, 0x01C) & 0x3FFF, cy = rd(s, 0x020) & 0x1FFF;
    hwaddr sy = rd(s, 0x308) | ((hwaddr)(rd(s, 0x30C) & 0xF) << 32);
    uint32_t g8 = rd(s, 0x008), sfmt = (g8 >> 10) & 7, rot = (g8 >> 4) & 3;
    bool vflip = g8 & (1u << 27), hflip = g8 & (1u << 28);
    uint32_t vw, vh, x0 = cx, w0 = cw, y0 = 0, h0;
    /*
     * 4 NV12 (the decoder's reduced copies), 7 the decoder's 16x2 H.265
     * tiles, 3 kdrv_vpe's YUV420 SCE: the capture's compressed outputs
     * (the NVRs' live view), nvt-vcap316's nvt-sce.h stand-in
     */
    VpePic src = { .base = sy, .stride = sw, .h = sh, .nv12 = true,
                   .uvswap = g8 & (1u << 24), .crcb = s->nv21,
                   .tiles = sfmt == 7 ? PIC_T16X2 :
                            sfmt == 3 ? PIC_SCE : PIC_RASTER };
    VpeBuf b = { 0 };
    bool any = false, fill = !sfmt;
    int r;

    if (rot == 1) {
        qemu_log_mask(LOG_UNIMP, "%s: rotation 1 not modelled\n", s->name);
        rot = 0;
    }
    /* the engine's picture: the source turned and flipped */
    vw = rot >= 2 ? sh : sw;
    vh = rot >= 2 ? sw : sh;
    h0 = vh;
    /* the column across, the processed part down: inside the picture */
    sub_rect(&x0, &y0, &w0, &h0, vw, vh);
    if (ch && cy + ch <= vh) {
        y0 = cy;
        h0 = ch;
    }
    for (r = 0; r < 4; r++) {
        any |= rd(s, 0x500 + 0x80 * r) & 1;
    }
    if (!fill) {
        if (!sw || !sh || !sy) {
            return;
        }
        if (!vpe_buf_alloc(&b, w0, h0)) {
            qemu_log_mask(LOG_UNIMP, "%s: a %ux%u part of the source is "
                          "more than the model takes\n", s->name, w0, h0);
            return;
        }
        vpe_read_turned(&src, rot, hflip, vflip, x0, y0, &b);
        vpe_prescale(s, &b, &src, x0, y0, false, 0);
    }
    for (r = 0; r < 4; r++) {
        if (any ? !(rd(s, 0x500 + 0x80 * r) & 1) : r != 0) {
            continue;
        }
        nvt_vpe_out(s, r, fill ? NULL : &b, !any);
    }
    vpe_buf_free(&b);
}

/* ---- SSCA ---- */

/* bytes per pixel of the SSCA's formats; 0: two planes, 1 byte for Y */
static int ssca_bpp(uint32_t fmt)
{
    static const int8_t bpp[] = { 1, 2, 2, 2, 2, 1, 1, 4, 2 };

    return fmt < ARRAY_SIZE(bpp) ? bpp[fmt] : -1;
}

/* byte positions of Y0, U, Y1, V in a 4:2:2 packed pair */
static const uint8_t ssca_422[5][4] = {
    [1] = { 1, 2, 3, 0 },       /* VYUY */
    [2] = { 1, 0, 3, 2 },       /* UYVY */
    [3] = { 0, 1, 2, 3 },       /* YUYV */
    [4] = { 0, 3, 2, 1 },       /* YVYU */
};

static void ssca_get(uint32_t fmt, const uint8_t *row, const uint8_t *uvrow,
                     uint32_t x, uint8_t *yuv)
{
    if (fmt == 0) {
        yuv[0] = row[x];
        yuv[1] = yuv[2] = 0x80;
    } else if (fmt <= 4) {
        const uint8_t *p = row + (x & ~1u) * 2, *k = ssca_422[fmt];

        yuv[0] = p[x & 1 ? k[2] : k[0]];
        yuv[1] = p[k[1]];
        yuv[2] = p[k[3]];
    } else {
        yuv[0] = row[x];
        yuv[1] = uvrow[(x & ~1u) + (fmt == 6)];
        yuv[2] = uvrow[(x & ~1u) + (fmt == 5)];
    }
}

static void ssca_put(uint32_t fmt, uint8_t *row, uint8_t *uvrow, uint32_t x,
                     const uint8_t *yuv)
{
    if (fmt == 0) {
        row[x] = yuv[0];
    } else if (fmt <= 4) {
        uint8_t *p = row + (x & ~1u) * 2;
        const uint8_t *k = ssca_422[fmt];

        p[x & 1 ? k[2] : k[0]] = yuv[0];
        if (!(x & 1)) {             /* a pair's chroma: its first pixel's */
            p[k[1]] = yuv[1];
            p[k[3]] = yuv[2];
        }
    } else {
        row[x] = yuv[0];
        if (uvrow && !(x & 1)) {
            uvrow[(x & ~1u) + (fmt == 6)] = yuv[1];
            uvrow[(x & ~1u) + (fmt == 5)] = yuv[2];
        }
    }
}

/* one SSCA job, or one stripe of it */
static void nvt_ssca_job(NvtEngineState *s)
{
    uint32_t cfg = rd(s, 0x004), ifmt = cfg & 0xF, ofmt = (cfg >> 4) & 0xF;
    uint32_t iw = rd(s, 0x020) & 0x7FF, ih = (rd(s, 0x020) >> 16) & 0x1FFF;
    uint32_t ow = rd(s, 0x064) & 0x1FFF, oh = (rd(s, 0x064) >> 16) & 0x1FFF;
    uint32_t ilofs = rd(s, 0x028) & 0xFFFFF, olofs = rd(s, 0x070) & 0xFFFFF;
    hwaddr ia = rd(s, 0x02C) | ((hwaddr)(rd(s, 0x028) >> 28) << 32);
    hwaddr iuv = rd(s, 0x09C) | ((hwaddr)(rd(s, 0x098) >> 28) << 32);
    hwaddr oa = rd(s, 0x074) | ((hwaddr)(rd(s, 0x070) >> 28) << 32);
    hwaddr ouv = rd(s, 0x0A4) | ((hwaddr)(rd(s, 0x0A0) >> 28) << 32);
    uint32_t sc = rd(s, 0x034), sf = rd(s, 0x038), init = rd(s, 0x030);
    uint64_t hstep = (sc & 1 ? 0 : (uint64_t)(((sc >> 2) & 0x1F) + 1) << 16) +
                     (sf & 0xFFFF);
    uint64_t vstep = (sc & 2 ? 0 : (uint64_t)(((sc >> 7) & 0x1F) + 1) << 16) +
                     (sf >> 16);
    uint64_t x0 = ((uint64_t)(init & 0x1FF) << 16) | (init >> 16);
    int ib = ssca_bpp(ifmt), ob = ssca_bpp(ofmt);
    bool argb = ifmt >= 7 || ofmt >= 7;
    g_autofree uint8_t *irow = NULL, *iuvrow = NULL, *orow = NULL;
    g_autofree uint8_t *ouvrow = NULL;
    uint32_t x, y;

    if (cfg & (1u << 13)) {
        return;                 /* integral image: not done */
    }
    if (s->uv_follows) {
        /* NA51068: no UV address registers, the planes follow the Ys */
        iuv = ia + (hwaddr)ilofs * ih;
        ouv = oa + (hwaddr)olofs * oh;
    }
    if (ib < 0 || ob < 0 || (argb && ifmt != ofmt) ||
        (ifmt == 0 && ofmt != 0)) {
        qemu_log_mask(LOG_UNIMP, "%s: formats %u -> %u\n", s->name, ifmt,
                      ofmt);
        return;
    }
    if (!iw || !ih || !ow || !oh || !ia || !oa ||
        ilofs < iw * ib || olofs < ow * ob ||
        (ifmt >= 5 && ifmt <= 6 && !iuv) ||
        (ofmt >= 5 && ofmt <= 6 && !ouv)) {
        return;
    }
    /*
     * An odd width's last pixel still takes its whole 4:2:2 pair (up to
     * 2 bytes past w * 2) or 4:2:0 CbCr pair (1 past w): room for them;
     * only the line's w * bpp bytes come from and go to memory.
     */
    irow = g_malloc0(ilofs + 4);
    iuvrow = g_malloc0(ilofs + 4);
    orow = g_malloc0(olofs + 4);
    ouvrow = g_malloc0(olofs + 4);
    for (y = 0; y < oh; y++) {
        uint32_t sy = MIN((uint64_t)y * vstep >> 16, ih - 1);
        bool uvline = ofmt >= 5 && ofmt <= 6 && !(y & 1);

        mem_read(ia + (hwaddr)sy * ilofs, irow, iw * ib);
        if (ifmt >= 5 && ifmt <= 6) {
            mem_read(iuv + (hwaddr)(sy / 2) * ilofs, iuvrow, iw & ~1u);
        }
        if (uvline) {
            mem_read(ouv + (hwaddr)(y / 2) * olofs, ouvrow, ow & ~1u);
        }
        for (x = 0; x < ow; x++) {
            uint32_t sx = MIN((x0 + x * hstep) >> 16, iw - 1);
            uint8_t yuv[3];

            if (argb) {
                memcpy(orow + x * ob, irow + sx * ib, ob);
                continue;
            }
            ssca_get(ifmt, irow, iuvrow, sx, yuv);
            ssca_put(ofmt, orow, uvline ? ouvrow : NULL, x, yuv);
        }
        mem_write(oa + (hwaddr)y * olofs, orow, ow * ob);
        if (uvline) {
            mem_write(ouv + (hwaddr)(y / 2) * olofs, ouvrow, ow & ~1u);
        }
    }
}

/* ---- OSG ---- */

#define OSG_GLB             0x000
#define OSG_TAR0            0x00C
#define OSG_TAR1            0x010
#define OSG_TAR2            0x014
#define OSG_GRA0            0x018
#define OSG_GRA1            0x01C
#define OSG_DSP0            0x020
#define OSG_DSP1            0x024
#define OSG_MSK             0x028
#define OSG_CST(n)          (0x040 + 4 * (n))
#define OSG_ROT             0x050
#define OSG_CKEY            0x060
#define OSG_PAL(n)          (0x300 + 4 * (n))
#define OSG_ADDR_H          0x344

#define OSG_GLB_KEY_ALPHA   (1u << 2)
#define OSG_GLB_GRAPH_ROT   (1u << 4)
#define OSG_GLB_SCE         (1u << 11)
#define OSG_GLB_IMG_420     (1u << 13)
#define OSG_GLB_KEY_EN      (1u << 23)

static uint8_t osg_blend(uint8_t pix, uint8_t col, uint32_t alpha)
{
    uint32_t a = alpha >= 7 ? 8 : alpha;

    return (col * a + pix * (8 - a)) / 8;
}

/* col over pix with weight w / 256 (eighths: osg_blend()'s result) */
static uint8_t osg_mix(uint8_t pix, uint8_t col, uint32_t w)
{
    return (col * w + pix * (256 - w)) >> 8;
}

/* a 3-bit alpha step (DSP1) as a weight: n eighths, 7 opaque */
static uint32_t osg_step(uint32_t a)
{
    return a >= 7 ? 256 : a * 32;
}

/*
 * The target: 4:2:0 semi-planar (Cb first; Cr with yuv420-nv21) or 4:2:2
 * Cb Y0 Cr Y1, raster
 * or in macroblock scan (GLB [15:14] non-zero: nvt-vpe-pix.c.inc's
 * PIC_MB, the layout of the VPE321's MB copies and NA51068's JPEG
 * source).  rot is [15:14]: 2 a graphic turned 270 degrees (counter-
 * clockwise), 3 90 (clockwise).
 */
typedef struct OsgTarget {
    VpePic p;
    uint32_t tw, th;
    bool i420;
    uint32_t rot;
} OsgTarget;

/* a whole row of the luma / packed plane (0) or of the CbCr plane (1) */
static void osg_row(const OsgTarget *o, int plane, uint32_t row, uint8_t *buf,
                    bool write)
{
    pic_row_io(&o->p, plane, row, 0, plane || o->i420 ? o->tw : 2 * o->tw,
               buf, write);
}

static bool osg_target(NvtEngineState *s, uint32_t glb, OsgTarget *o)
{
    o->tw = rd(s, OSG_TAR2) & 0x1FFF;
    o->th = rd(s, OSG_TAR0) & 0x1FFF;
    o->i420 = glb & OSG_GLB_IMG_420;
    o->rot = (glb >> 14) & 3;
    /*
     * An SCE (compressed) 4:2:0 target is drawn through the nvt-sce.h
     * stand-in the capture, VPEs and encoders keep SCE pictures in (its
     * TAR0 / TAR2 line offset fields, the compressed lines', not used:
     * the stand-in's line offset follows from the width).
     */
    o->p = (VpePic) {
        .base = rd(s, OSG_TAR1) | ((hwaddr)(rd(s, OSG_ADDR_H) & 0xF) << 32),
        .stride = o->tw, .h = o->th, .nv12 = o->i420, .crcb = s->nv21,
        .tiles = o->rot ? PIC_MB :
                 o->i420 && (glb & OSG_GLB_SCE) ? PIC_SCE : PIC_RASTER,
    };
    if (o->rot && ((o->tw | o->th) & 15)) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: an MB target of %ux%u is not "
                      "16-aligned\n", s->name, o->tw, o->th);
        return false;
    }
    return o->p.base && o->tw && o->th;
}

/* one OSG mask on a raster target */
static void nvt_osg_mask(NvtEngineState *s, const OsgTarget *o)
{
    uint32_t dsp1 = rd(s, OSG_DSP1), msk = rd(s, OSG_MSK);
    uint32_t tw = o->tw, th = o->th;
    uint32_t mw = rd(s, OSG_GRA1) & 0x1FFF;
    uint32_t mh = (rd(s, OSG_GRA1) >> 16) & 0x1FFF;
    uint32_t mx = rd(s, OSG_DSP0) & 0x1FFF;
    uint32_t my = (rd(s, OSG_DSP0) >> 16) & 0x1FFF;
    uint32_t alpha = (dsp1 >> 4) & 7, border = 2 * (((dsp1 >> 17) & 3) + 1);
    bool hollow = dsp1 & (1u << 16), i420 = o->i420;
    uint8_t cb = msk, y0 = msk >> 8, cr = msk >> 16, y1 = msk >> 24;
    uint32_t stride = i420 ? tw : 2 * tw, x, y;
    g_autofree uint8_t *line = NULL;

    if (!mw || !mh || mx >= tw || my >= th) {
        return;
    }
    mw = MIN(mw, tw - mx);
    mh = MIN(mh, th - my);
    /* an odd tw's last 4:2:2 pair reaches 2 bytes past the stride */
    line = g_malloc0(stride + 4);
    for (y = my; y < my + mh; y++) {
        bool edge_row = y < my + border || y >= my + mh - border;

        osg_row(o, 0, y, line, false);
        for (x = mx; x < mx + mw; x++) {
            uint8_t *p = i420 ? &line[x] : &line[(x & ~1u) * 2];

            if (hollow && !edge_row && x >= mx + border &&
                x < mx + mw - border) {
                continue;
            }
            if (i420) {
                *p = osg_blend(*p, x & 1 ? y1 : y0, alpha);
                continue;
            }
            p[x & 1 ? 3 : 1] = osg_blend(p[x & 1 ? 3 : 1], x & 1 ? y1 : y0,
                                         alpha);
            if (!(x & 1) || x == mx) {
                p[0] = osg_blend(p[0], cb, alpha);
                p[2] = osg_blend(p[2], cr, alpha);
            }
        }
        osg_row(o, 0, y, line, true);
        if (i420 && !(y & 1)) {
            osg_row(o, 1, y / 2, line, false);
            for (x = mx & ~1u; x < mx + mw; x += 2) {
                if (hollow && !edge_row && x >= mx + border &&
                    x + 1 < mx + mw - border) {
                    continue;
                }
                line[x] = osg_blend(line[x], o->p.crcb ? cr : cb, alpha);
                if (x + 1 < tw) {
                    line[x + 1] = osg_blend(line[x + 1], o->p.crcb ? cb : cr,
                                            alpha);
                }
            }
            osg_row(o, 1, y / 2, line, true);
        }
    }
}

static int osg_sat(int v)
{
    return v < 0 ? 0 : v > 255 ? 255 : v;
}

/*
 * A graphic's pixel: R, G, B as 8 bits, its weight over the target (0
 * transparent .. 256 opaque) -- ARGB1555 takes the foreground alpha step
 * where its A bit is set and the background one where it is clear,
 * ARGB8888 and the palette formats their own 8-bit alpha -- and whether
 * the colour key takes it out (GLB bit 23; bit 2 compares alpha too).
 * Keys compare at the source's precision (5 bits a channel for ARGB1555).
 */
typedef struct OsgPixel {
    uint8_t r, g, b;
    uint32_t w;
} OsgPixel;

static const uint8_t osg_bpp[5] = { 16, 32, 1, 2, 4 };     /* bits a pixel */

/* pixel x of a graphic's line: a 16 / 32-bit value or a palette index */
static uint32_t osg_raw(const uint8_t *line, uint32_t type, uint32_t x)
{
    uint32_t bits, per;

    if (type == 0) {
        return lduw_le_p(line + x * 2);
    }
    if (type == 1) {
        return ldl_le_p(line + x * 4);
    }
    bits = 1u << (type - 2);                /* 1 / 2 / 4 bits, LSBs first */
    per = 8 / bits;
    return (line[x / per] >> (x % per * bits)) & ((1u << bits) - 1);
}

static void osg_decode(NvtEngineState *s, uint32_t glb, uint32_t type,
                       uint32_t raw, OsgPixel *px)
{
    uint32_t dsp1 = rd(s, OSG_DSP1), key = rd(s, OSG_CKEY);
    uint32_t fg = osg_step((dsp1 >> 4) & 7), bg = osg_step(dsp1 & 7);
    bool key_en = glb & OSG_GLB_KEY_EN, key_alpha = glb & OSG_GLB_KEY_ALPHA;
    uint32_t argb, a8;
    bool keyed;

    if (type == 0) {                        /* ARGB1555 */
        uint32_t r5 = (raw >> 10) & 0x1F, g5 = (raw >> 5) & 0x1F;
        uint32_t b5 = raw & 0x1F, a1 = (raw >> 15) & 1;

        px->r = r5 << 3 | r5 >> 2;
        px->g = g5 << 3 | g5 >> 2;
        px->b = b5 << 3 | b5 >> 2;
        px->w = a1 ? fg : bg;
        keyed = r5 == ((key >> 19) & 0x1F) && g5 == ((key >> 11) & 0x1F) &&
                b5 == ((key >> 3) & 0x1F) && (!key_alpha || a1 == (key >> 31));
    } else {
        argb = type == 1 ? raw : rd(s, OSG_PAL(raw & 15));
        a8 = argb >> 24;
        px->r = argb >> 16;
        px->g = argb >> 8;
        px->b = argb;
        px->w = a8 + (a8 >> 7);
        keyed = ((argb ^ key) & (key_alpha ? 0xFFFFFFFF : 0xFFFFFF)) == 0;
    }
    if (key_en && keyed) {
        px->w = 0;
    }
}

/* RGB to Y, Cb, Cr through CST0..2 (signed 8-bit weights / 128) */
static void osg_rgb2yuv(NvtEngineState *s, const OsgPixel *p, uint8_t *yuv)
{
    int i;

    for (i = 0; i < 3; i++) {
        uint32_t c = rd(s, OSG_CST(i));
        int v = (int8_t)c * p->r + (int8_t)(c >> 8) * p->g +
                (int8_t)(c >> 16) * p->b;

        yuv[i] = osg_sat(((v + 64) >> 7) + (i ? 128 : 0));
    }
}

/* the graphic: GRA0 (8-byte aligned), GRA1 [12:0] x [28:16], GLB format */
typedef struct OsgGraph {
    hwaddr g;
    uint32_t type, gw, gh, sstride;
} OsgGraph;

static bool osg_graph_src(NvtEngineState *s, uint32_t glb, OsgGraph *gr)
{
    gr->type = (glb >> 26) & 7;
    gr->gw = rd(s, OSG_GRA1) & 0x1FFF;
    gr->gh = (rd(s, OSG_GRA1) >> 16) & 0x1FFF;
    gr->g = (rd(s, OSG_GRA0) & ~7u) | ((hwaddr)(rd(s, OSG_ADDR_H) & 0xF) << 32);
    if (gr->type > 4 || !gr->g || !gr->gw || !gr->gh) {
        return false;
    }
    gr->sstride = DIV_ROUND_UP(gr->gw * osg_bpp[gr->type], 8);
    return true;
}

/*
 * Pixel (u, v) of the graphic as drawn -- turned by rot (3: 90 degrees
 * clockwise, 2: 270, the picture gh wide and gw high) -- is pixel (x, y)
 * of the graphic.
 */
static void osg_unturn(uint32_t rot, uint32_t gw, uint32_t gh, uint32_t u,
                       uint32_t v, uint32_t *x, uint32_t *y)
{
    switch (rot) {
    case 3:
        *x = v;
        *y = gh - 1 - u;
        break;
    case 2:
        *x = gw - 1 - v;
        *y = u;
        break;
    default:
        *x = u;
        *y = v;
        break;
    }
}

/*
 * The rotation work buffer (ROT 0x050) as this model fills it: the drawn
 * (turned) graphic in 16x16 blocks of 256 pixels, raster order, each
 * block's rows one after another; a pixel 2 bytes (ARGB1555), 4
 * (ARGB8888) or its palette index in a byte -- within the 512 / 1024 /
 * 256..1024 bytes a block kdrv_osg allocates (osg_drv_uti_cal_rot_buf_size).
 */
static uint32_t osg_rot_bpe(uint32_t type)
{
    return type == 0 ? 2 : type == 1 ? 4 : 1;
}

static hwaddr osg_rot_off(uint32_t type, uint32_t dw, uint32_t u, uint32_t v)
{
    uint32_t bx = DIV_ROUND_UP(dw, 16);

    return ((hwaddr)(v / 16) * bx + u / 16) * 256 * osg_rot_bpe(type) +
           ((v % 16) * 16 + u % 16) * osg_rot_bpe(type);
}

/* the whole graphic's lines, for turning it (NULL if too big) */
static uint8_t *osg_graph_load(const OsgGraph *gr)
{
    size_t n = (size_t)gr->sstride * gr->gh;
    uint8_t *buf = n <= (64u << 20) ? g_try_malloc(n) : NULL;

    if (buf) {
        mem_read(gr->g, buf, n);
    }
    return buf;
}

/*
 * The rotation pass (GLB [4] with FIRE, or the list's 0x3 command): the
 * graphic turned by the target's ROT_MODE into the work buffer, which the
 * blend pass that follows draws from.  NA51103's kdrv_osg runs it for a
 * turned graphic, NA51068's for every graphic on an MB target.
 */
static void nvt_osg_rot_pass(NvtEngineState *s)
{
    uint32_t glb = rd(s, OSG_GLB), rot = (glb >> 14) & 3, dw, dh, u, v, x, y;
    hwaddr wb = (rd(s, OSG_ROT) & ~7u) |
                ((hwaddr)(rd(s, OSG_ADDR_H) & 0xF) << 32);
    g_autofree uint8_t *src = NULL, *blk = NULL;
    OsgGraph gr;

    s->osg_rot_valid = false;
    if (((glb >> 7) & 3) != 0 || !rot || !wb || !osg_graph_src(s, glb, &gr)) {
        return;
    }
    src = osg_graph_load(&gr);
    if (!src) {
        return;
    }
    dw = rot >= 2 ? gr.gh : gr.gw;
    dh = rot >= 2 ? gr.gw : gr.gh;
    blk = g_malloc(4);
    for (v = 0; v < dh; v++) {
        for (u = 0; u < dw; u++) {
            uint32_t raw, bpe = osg_rot_bpe(gr.type);

            osg_unturn(rot, gr.gw, gr.gh, u, v, &x, &y);
            raw = osg_raw(src + (size_t)y * gr.sstride, gr.type, x);
            stl_le_p(blk, raw);
            mem_write(wb + osg_rot_off(gr.type, dw, u, v), blk, bpe);
        }
    }
    s->osg_rot_valid = true;
}

/*
 * One OSG graphic: drawn from the rotation pass's work buffer when one
 * ran for it, else from GRA0 (turned by ROT_MODE 2 / 3 all the same).
 */
static void nvt_osg_graph(NvtEngineState *s, uint32_t glb, const OsgTarget *o)
{
    uint32_t tw = o->tw, th = o->th, rot = o->rot >= 2 ? o->rot : 0;
    uint32_t gx = rd(s, OSG_DSP0) & 0x1FFF;
    uint32_t gy = (rd(s, OSG_DSP0) >> 16) & 0x1FFF;
    hwaddr wb = (rd(s, OSG_ROT) & ~7u) |
                ((hwaddr)(rd(s, OSG_ADDR_H) & 0xF) << 32);
    uint32_t stride = o->i420 ? tw : 2 * tw, dw, dh, w, h, x, y, u, v;
    bool from_wb = s->osg_rot_valid && o->rot && wb;
    g_autofree uint8_t *src = NULL, *line = NULL, *cline = NULL;
    g_autofree OsgPixel *px = NULL;
    OsgGraph gr;

    s->osg_rot_valid = false;
    if (!osg_graph_src(s, glb, &gr)) {
        return;
    }
    dw = rot ? gr.gh : gr.gw;
    dh = rot ? gr.gw : gr.gh;
    if (gx >= tw || gy >= th) {
        return;
    }
    w = MIN(dw, tw - gx);
    h = MIN(dh, th - gy);
    if (rot && !from_wb) {
        src = osg_graph_load(&gr);
        if (!src) {
            return;
        }
    } else if (!from_wb) {
        src = g_malloc(gr.sstride);
    }
    px = g_new(OsgPixel, dw);
    line = g_malloc0(stride + 4);
    cline = g_malloc0(tw + 2);
    for (v = 0; v < h; v++) {
        uint32_t ty = gy + v;
        bool crow = o->i420 && !(ty & 1);

        if (from_wb) {
            uint8_t b4[4] = { 0 };

            for (u = 0; u < w; u++) {
                mem_read(wb + osg_rot_off(gr.type, dw, u, v), b4,
                         osg_rot_bpe(gr.type));
                osg_decode(s, glb, gr.type,
                           gr.type == 0 ? lduw_le_p(b4) :
                           gr.type == 1 ? ldl_le_p(b4) : b4[0], &px[u]);
            }
        } else if (rot) {
            for (u = 0; u < w; u++) {
                osg_unturn(rot, gr.gw, gr.gh, u, v, &x, &y);
                osg_decode(s, glb, gr.type,
                           osg_raw(src + (size_t)y * gr.sstride, gr.type, x),
                           &px[u]);
            }
        } else {
            mem_read(gr.g + (hwaddr)v * gr.sstride, src, gr.sstride);
            for (u = 0; u < w; u++) {
                osg_decode(s, glb, gr.type, osg_raw(src, gr.type, u), &px[u]);
            }
        }
        osg_row(o, 0, ty, line, false);
        if (crow) {
            osg_row(o, 1, ty / 2, cline, false);
        }
        for (x = 0; x < w; x++) {
            uint32_t tx = gx + x;
            uint8_t yuv[3];

            if (!px[x].w) {
                continue;
            }
            osg_rgb2yuv(s, &px[x], yuv);
            if (o->i420) {
                line[tx] = osg_mix(line[tx], yuv[0], px[x].w);
                /*
                 * the chroma from the pair's even pixel on the even line,
                 * the pair in the target's order
                 */
                if (crow && !(tx & 1) && tx + 1 < tw) {
                    cline[tx] = osg_mix(cline[tx],
                                        yuv[vpe_pic_cplane(&o->p, 0)],
                                        px[x].w);
                    cline[tx + 1] = osg_mix(cline[tx + 1],
                                            yuv[vpe_pic_cplane(&o->p, 1)],
                                            px[x].w);
                }
                continue;
            }
            line[(tx & ~1u) * 2 + (tx & 1 ? 3 : 1)] =
                osg_mix(line[(tx & ~1u) * 2 + (tx & 1 ? 3 : 1)], yuv[0],
                        px[x].w);
            if (!(tx & 1)) {
                uint8_t *p = &line[tx * 2];

                p[0] = osg_mix(p[0], yuv[1], px[x].w);
                p[2] = osg_mix(p[2], yuv[2], px[x].w);
            }
        }
        osg_row(o, 0, ty, line, true);
        if (crow) {
            osg_row(o, 1, ty / 2, cline, true);
        }
    }
}

/*
 * One OSG mosaic strip on a raster target: blocks of 8 << DSP1 [21:20]
 * pixels from the window's top left corner, each the average (rounded)
 * of its samples inside the window -- Y over its pixels, Cb and Cr over
 * its chroma samples -- blended at the foreground alpha step.
 */
static void nvt_osg_mosaic(NvtEngineState *s, const OsgTarget *o)
{
    uint32_t dsp1 = rd(s, OSG_DSP1), tw = o->tw, th = o->th;
    uint32_t blk = 8u << ((dsp1 >> 20) & 3), alpha = (dsp1 >> 4) & 7;
    uint32_t mw = rd(s, OSG_GRA1) & 0x1FFF;
    uint32_t mh = (rd(s, OSG_GRA1) >> 16) & 0x1FFF;
    uint32_t mx = rd(s, OSG_DSP0) & 0x1FFF;
    uint32_t my = (rd(s, OSG_DSP0) >> 16) & 0x1FFF;
    uint32_t stride = o->i420 ? tw : 2 * tw, by, bx, x, y;
    g_autofree uint8_t *band = NULL, *cband = NULL;

    if (!mw || !mh || mx >= tw || my >= th) {
        return;
    }
    mw = MIN(mw, tw - mx);
    mh = MIN(mh, th - my);
    band = g_malloc0((size_t)blk * (stride + 4));
    cband = g_malloc0((size_t)blk * (tw + 2));
    for (by = my; by < my + mh; by += blk) {
        uint32_t bh = MIN(blk, my + mh - by);
        /* 4:2:0 chroma lines whose even line is in the band */
        uint32_t c0 = (by + 1) / 2, c1 = (by + bh + 1) / 2;
        for (y = 0; y < bh; y++) {
            osg_row(o, 0, by + y, band + y * stride, false);
        }
        if (o->i420) {
            for (y = c0; y < c1; y++) {
                osg_row(o, 1, y, cband + (y - c0) * tw, false);
            }
        }
        for (bx = mx; bx < mx + mw; bx += blk) {
            uint32_t bw = MIN(blk, mx + mw - bx);
            uint32_t sy = 0, ny = 0, sb = 0, sr = 0, nc = 0;
            uint8_t ay, ab, ar;

            for (y = 0; y < bh; y++) {
                for (x = bx; x < bx + bw; x++) {
                    sy += o->i420 ? band[y * stride + x] :
                          band[y * stride + (x & ~1u) * 2 + (x & 1 ? 3 : 1)];
                    ny++;
                    if (!o->i420 && !(x & 1)) {
                        sb += band[y * stride + x * 2];
                        sr += band[y * stride + x * 2 + 2];
                        nc++;
                    }
                }
            }
            if (o->i420) {
                for (y = c0; y < c1; y++) {
                    for (x = bx & ~1u; x < bx + bw && x + 1 < tw; x += 2) {
                        sb += cband[(y - c0) * tw + x];
                        sr += cband[(y - c0) * tw + x + 1];
                        nc++;
                    }
                }
            }
            ay = (sy + ny / 2) / ny;
            ab = nc ? (sb + nc / 2) / nc : 128;
            ar = nc ? (sr + nc / 2) / nc : 128;
            for (y = 0; y < bh; y++) {
                for (x = bx; x < bx + bw; x++) {
                    uint8_t *p = o->i420 ? &band[y * stride + x] :
                                 &band[y * stride + (x & ~1u) * 2 +
                                       (x & 1 ? 3 : 1)];

                    *p = osg_blend(*p, ay, alpha);
                    if (!o->i420 && !(x & 1)) {
                        band[y * stride + x * 2] =
                            osg_blend(band[y * stride + x * 2], ab, alpha);
                        band[y * stride + x * 2 + 2] =
                            osg_blend(band[y * stride + x * 2 + 2], ar, alpha);
                    }
                }
            }
            if (o->i420) {
                for (y = c0; y < c1; y++) {
                    for (x = bx & ~1u; x < bx + bw && x + 1 < tw; x += 2) {
                        uint8_t *c = &cband[(y - c0) * tw + x];

                        c[0] = osg_blend(c[0], ab, alpha);
                        c[1] = osg_blend(c[1], ar, alpha);
                    }
                }
            }
        }
        for (y = 0; y < bh; y++) {
            osg_row(o, 0, by + y, band + y * stride, true);
        }
        if (o->i420) {
            for (y = c0; y < c1; y++) {
                osg_row(o, 1, y, cband + (y - c0) * tw, true);
            }
        }
    }
}

/*
 * One OSG job (GLB [8:7]: 0 graphic, 1 mask, 2 mosaic); a single fire
 * with GLB [4] is the rotation pass.
 */
static void nvt_osg_job(NvtEngineState *s)
{
    uint32_t glb = rd(s, OSG_GLB), op = (glb >> 7) & 3;
    OsgTarget o;

    if (glb & OSG_GLB_GRAPH_ROT) {
        nvt_osg_rot_pass(s);
        return;
    }
    if (op > 2 || !osg_target(s, glb, &o)) {
        s->osg_rot_valid = false;
        return;
    }
    switch (op) {
    case 0:
        nvt_osg_graph(s, glb, &o);
        break;
    case 1:
        nvt_osg_mask(s, &o);
        break;
    case 2:
        nvt_osg_mosaic(s, &o);
        break;
    }
    s->osg_rot_valid = false;
}

/* ---- AGE ---- */

/*
 * The AGE's picture layouts, told apart by the unpack words (0x018 /
 * 0x01C, source 2's 0x060 / 0x064) and the pack words (0x134..0x140) the
 * driver writes for each format (the open drivers' docs/gfx2d.md, "AGE",
 * from the vendor's recorded lists).  A layout says where the three raw
 * channels and the alpha sit; which colour each raw channel is, the
 * input and output colour blocks say.  RGB and BGR, and YUV, share a
 * layout and differ only in those blocks.
 */
enum {
    AGE_L_NONE,
    AGE_L_ARGB8888,
    AGE_L_ARGB1555,
    AGE_L_RGBA5551,
    AGE_L_P24,              /* BGR, RGB, YUV: 3 bytes */
    AGE_L_R_G_B,            /* three planes */
    AGE_L_P24_A,            /* YUV_A: 3 bytes, then an alpha plane */
    AGE_L_SP420,            /* Y_UV_420, Y_VU_420 */
    AGE_L_Y8,
    AGE_L_UYVY,             /* source only */
};

static const struct {
    uint32_t w0, w1, w2;    /* unpack 0x018, 0x01C, 0x020 [15:0] */
    int layout;
} age_unpack[] = {
    { 0x30000301, 0x77770000, 0x00FF, AGE_L_ARGB8888 },
    { 0x10000301, 0x04440A00, 0x40FF, AGE_L_ARGB1555 },
    { 0x10000301, 0x04440A00, 0x43FF, AGE_L_RGBA5551 },
    { 0x20000301, 0x07770F00, 0x20FF, AGE_L_P24 },
    { 0x01211107, 0x07770900, 0x20FF, AGE_L_R_G_B },
    { 0x20012203, 0x77770300, 0x00FF, AGE_L_P24_A },
    { 0x00012233, 0x07770D01, 0x20FF, AGE_L_SP420 },
    { 0x00000301, 0x00070500, 0x20FF, AGE_L_Y8 },
    { 0x10000311, 0x077700C0, 0x20FF, AGE_L_UYVY },
};

static const struct {
    uint32_t w0, w1, w2, w3;    /* pack 0x134..0x140 */
    int layout;
} age_pack[] = {
    { 0x00000000, 0x00081018, 0x00000301, 0, AGE_L_ARGB8888 },
    { 0x00033370, 0x00050A0F, 0x00000101, 0, AGE_L_ARGB1555 },
    { 0x00073333, 0x0001060B, 0x00000101, 0, AGE_L_RGBA5551 },
    { 0xFF100000, 0x00081018, 0x00000201, 0, AGE_L_P24 },
    { 0xFF100000, 0x00081018, 0x02100007, 0x21, AGE_L_R_G_B },
    { 0x00000000, 0x00081018, 0x00100203, 1, AGE_L_P24_A },
    { 0xFF100000, 0x00081018, 0x00101003, 0x3001, AGE_L_SP420 },
    { 0xFF100000, 0x00080808, 0x00000001, 0, AGE_L_Y8 },
};

static int age_in_layout(NvtEngineState *s, hwaddr base)
{
    uint32_t w2 = rd(s, base + 8) & 0xFFFF;
    unsigned i;

    for (i = 0; i < ARRAY_SIZE(age_unpack); i++) {
        if (rd(s, base) == age_unpack[i].w0 &&
            rd(s, base + 4) == age_unpack[i].w1 && w2 == age_unpack[i].w2) {
            return age_unpack[i].layout;
        }
    }
    return AGE_L_NONE;
}

static int age_out_layout(NvtEngineState *s)
{
    unsigned i;

    for (i = 0; i < ARRAY_SIZE(age_pack); i++) {
        if (rd(s, 0x134) == age_pack[i].w0 && rd(s, 0x138) == age_pack[i].w1 &&
            rd(s, 0x13C) == age_pack[i].w2 && rd(s, 0x140) == age_pack[i].w3) {
            return age_pack[i].layout;
        }
    }
    return AGE_L_NONE;
}

/*
 * A colour block (5 words): three rows of three 10-bit magnitudes in
 * 1/256, row r in word r, column c at [10c + 9:10c]; the sign of row r,
 * column c is bit 3r + c of the fourth word.  Each row has a 9-bit offset
 * magnitude, added after the matrix: row 0 in the fourth word's [31:23],
 * rows 1 and 2 in the fifth's [15:7] and [31:23] (the open drivers'
 * docs/gfx2d.md: the vendor's YUV -> RGB blocks carry 179 / 135 / 226,
 * 225 / 133 / 279, 248 / 77 / 288 for its three types, R and B
 * subtracted and G added; RGB -> YUV 128, 128 and 0 or 16 on Y, all
 * added).  The offset of row r is subtracted when bit 10 + r of the
 * fourth word is set -- the 0x1400 of every YUV -> RGB block, rows R and
 * B; the model's reading of where those signs sit.
 */
typedef struct {
    int32_t m[3][3];
    int32_t off[3];
} AgeCsc;

static void age_csc(NvtEngineState *s, hwaddr base, AgeCsc *c)
{
    uint32_t w3 = rd(s, base + 12), w4 = rd(s, base + 16);
    uint32_t mag[3] = { w3 >> 23, (w4 >> 7) & 0x1FF, w4 >> 23 };
    int r, k;

    for (r = 0; r < 3; r++) {
        for (k = 0; k < 3; k++) {
            int32_t v = (rd(s, base + 4 * r) >> (10 * k)) & 0x3FF;

            c->m[r][k] = w3 & (1u << (3 * r + k)) ? -v : v;
        }
        c->off[r] = w3 & (1u << (10 + r)) ? -(int32_t)mag[r] : mag[r];
    }
}

static uint8_t clamp8(int32_t v)
{
    return v < 0 ? 0 : v > 255 ? 255 : v;
}

static void age_apply(const AgeCsc *c, const uint8_t *in, uint8_t *out)
{
    int r, k;

    for (r = 0; r < 3; r++) {
        int32_t sum = 0;

        for (k = 0; k < 3; k++) {
            sum += c->m[r][k] * in[k];
        }
        out[r] = clamp8(((sum + 128) >> 8) + c->off[r]);
    }
}

typedef struct {
    int layout;
    hwaddr addr[3];
    uint32_t lofs[3];
    uint8_t a1[2];          /* the 1-bit alpha's values, for bit 0 / 1 */
} AgePic;

static uint8_t age_x5(uint32_t v)
{
    v &= 0x1F;
    return v << 3 | v >> 2;
}

/* raw channels 0..2 and alpha of pixel (x, y) */
static void age_get(const AgePic *p, uint32_t x, uint32_t y, uint8_t *px)
{
    uint8_t b[4] = { 0 };
    uint32_t v;

    px[3] = 0xFF;
    switch (p->layout) {
    case AGE_L_ARGB8888:
        mem_read(p->addr[0] + (hwaddr)y * p->lofs[0] + 4 * x, b, 4);
        px[0] = b[2], px[1] = b[1], px[2] = b[0], px[3] = b[3];
        break;
    case AGE_L_ARGB1555:
    case AGE_L_RGBA5551:
        mem_read(p->addr[0] + (hwaddr)y * p->lofs[0] + 2 * x, b, 2);
        v = b[0] | b[1] << 8;
        if (p->layout == AGE_L_ARGB1555) {
            px[0] = age_x5(v >> 10), px[1] = age_x5(v >> 5), px[2] = age_x5(v);
            px[3] = p->a1[v >> 15];
        } else {
            px[0] = age_x5(v >> 11), px[1] = age_x5(v >> 6);
            px[2] = age_x5(v >> 1);
            px[3] = p->a1[v & 1];
        }
        break;
    case AGE_L_P24:
    case AGE_L_P24_A:
        mem_read(p->addr[0] + (hwaddr)y * p->lofs[0] + 3 * x, b, 3);
        px[0] = b[2], px[1] = b[1], px[2] = b[0];
        if (p->layout == AGE_L_P24_A) {
            mem_read(p->addr[1] + (hwaddr)y * p->lofs[1] + x, &px[3], 1);
        }
        break;
    case AGE_L_R_G_B:
        mem_read(p->addr[0] + (hwaddr)y * p->lofs[0] + x, &px[2], 1);
        mem_read(p->addr[1] + (hwaddr)y * p->lofs[1] + x, &px[1], 1);
        mem_read(p->addr[2] + (hwaddr)y * p->lofs[2] + x, &px[0], 1);
        break;
    case AGE_L_SP420:
        mem_read(p->addr[0] + (hwaddr)y * p->lofs[0] + x, &px[2], 1);
        mem_read(p->addr[1] + (hwaddr)(y / 2) * p->lofs[1] + (x & ~1u), b, 2);
        px[1] = b[0], px[0] = b[1];
        break;
    case AGE_L_Y8:
        mem_read(p->addr[0] + (hwaddr)y * p->lofs[0] + x, &px[0], 1);
        px[1] = px[2] = 0x80;
        break;
    case AGE_L_UYVY:
        mem_read(p->addr[0] + (hwaddr)y * p->lofs[0] + 2 * (x & ~1u), b, 4);
        px[0] = b[x & 1 ? 3 : 1], px[1] = b[0], px[2] = b[2];
        break;
    }
}

/* store pixel (x, y); a 4:2:0 picture's chroma comes from even x, y */
static void age_put(const AgePic *p, uint32_t x, uint32_t y,
                    const uint8_t *px)
{
    uint8_t b[4];
    uint32_t v;

    switch (p->layout) {
    case AGE_L_ARGB8888:
        b[0] = px[2], b[1] = px[1], b[2] = px[0], b[3] = px[3];
        mem_write(p->addr[0] + (hwaddr)y * p->lofs[0] + 4 * x, b, 4);
        break;
    case AGE_L_ARGB1555:
        v = (px[3] >= 0x80) << 15 | (px[0] >> 3) << 10 | (px[1] >> 3) << 5 |
            px[2] >> 3;
        b[0] = v, b[1] = v >> 8;
        mem_write(p->addr[0] + (hwaddr)y * p->lofs[0] + 2 * x, b, 2);
        break;
    case AGE_L_RGBA5551:
        v = (px[0] >> 3) << 11 | (px[1] >> 3) << 6 | (px[2] >> 3) << 1 |
            (px[3] >= 0x80);
        b[0] = v, b[1] = v >> 8;
        mem_write(p->addr[0] + (hwaddr)y * p->lofs[0] + 2 * x, b, 2);
        break;
    case AGE_L_P24:
    case AGE_L_P24_A:
        b[0] = px[2], b[1] = px[1], b[2] = px[0];
        mem_write(p->addr[0] + (hwaddr)y * p->lofs[0] + 3 * x, b, 3);
        if (p->layout == AGE_L_P24_A) {
            mem_write(p->addr[1] + (hwaddr)y * p->lofs[1] + x, &px[3], 1);
        }
        break;
    case AGE_L_R_G_B:
        mem_write(p->addr[0] + (hwaddr)y * p->lofs[0] + x, &px[2], 1);
        mem_write(p->addr[1] + (hwaddr)y * p->lofs[1] + x, &px[1], 1);
        mem_write(p->addr[2] + (hwaddr)y * p->lofs[2] + x, &px[0], 1);
        break;
    case AGE_L_SP420:
        mem_write(p->addr[0] + (hwaddr)y * p->lofs[0] + x, &px[2], 1);
        if (!(x & 1) && !(y & 1)) {
            b[0] = px[1], b[1] = px[0];
            mem_write(p->addr[1] + (hwaddr)(y / 2) * p->lofs[1] + x, b, 2);
        }
        break;
    case AGE_L_Y8:
        mem_write(p->addr[0] + (hwaddr)y * p->lofs[0] + x, &px[0], 1);
        break;
    }
}

/*
 * A Porter-Duff factor of 0x104, in 1/255: the colour codes ([31:24],
 * source 1's factor in the high nibble, source 2's in the low) are
 * 0 zero, 1 one, 4 / 5 source 1's alpha / one minus it, 6 / 7 source 2's;
 * the alpha codes ([15:8]) the same with 2 / 3 and 4 / 5.
 */
static uint32_t age_factor(uint32_t code, bool alpha, uint32_t as, uint32_t ad)
{
    if (alpha && code >= 2) {
        code += 2;
    }
    switch (code) {
    case 1:
        return 255;
    case 4:
        return as;
    case 5:
        return 255 - as;
    case 6:
        return ad;
    case 7:
        return 255 - ad;
    default:
        return 0;
    }
}

static void age_pic(NvtEngineState *s, AgePic *p, int layout, hwaddr addr,
                    const uint32_t *lofs, const uint32_t *hi)
{
    int i;

    p->layout = layout;
    for (i = 0; i < 3; i++) {
        p->addr[i] = rd(s, addr + 4 * i);
        p->lofs[i] = (lofs[i] & 0xFFFF) | (hi[i] & 0xF) << 16;
    }
}

/*
 * One AGE job (the open drivers' docs/gfx2d.md, "AGE"; kdrv_age's
 * age_program()): source 1 (0x080 [19] as it is, [21] and [0] through
 * the flip / rotation of [18:16]) and source 2 (a picture, 0x080 [20], or
 * the pattern colour, 0x0C0 [2]) blended by 0x104 into the destination.
 */
static void nvt_age_job(NvtEngineState *s)
{
    uint32_t flow = rd(s, 0x080), bl = rd(s, 0x104);
    bool src1 = flow & ((1u << 19) | (1u << 21));
    bool rot = (flow & (1u << 21)) && (flow & 1);
    bool pic2 = flow & (1u << 20), pat = rd(s, 0x0C0) & 4;
    uint32_t mode = rot ? (flow >> 16) & 7 : 0;
    uint32_t sw = (rd(s, 0x0A4) & 0xFFFF) + 1;
    uint32_t sh = (rd(s, 0x0A4) >> 16) + 1;
    uint32_t dw = (rd(s, 0x0A8) & 0xFFFF) + 1;
    uint32_t dh = (rd(s, 0x0A8) >> 16) + 1;
    uint32_t pc = bswap32(rd(s, 0x0E0));        /* 0xAARRGGBB */
    uint32_t l1[3] = { rd(s, 0x054), rd(s, 0x054) >> 16, rd(s, 0x058) };
    uint32_t l2[3] = { rd(s, 0x058) >> 16, rd(s, 0x05C), rd(s, 0x05C) >> 16 };
    uint32_t ld[3] = { rd(s, 0x158), rd(s, 0x158) >> 16, rd(s, 0x15C) };
    uint32_t h1[3] = { rd(s, 0x15C) >> 16, rd(s, 0x15C) >> 20,
                       rd(s, 0x15C) >> 24 };
    uint32_t h2[3] = { rd(s, 0x15C) >> 28, rd(s, 0x160), rd(s, 0x160) >> 4 };
    uint32_t hd[3] = { rd(s, 0x160) >> 8, rd(s, 0x160) >> 12,
                       rd(s, 0x160) >> 16 };
    AgePic p1, p2, pd;
    AgeCsc c1, c2, co;
    uint32_t x, y, dx, dy;
    g_autofree uint8_t *s2 = NULL;

    age_pic(s, &p1, src1 ? age_in_layout(s, 0x018) : AGE_L_NONE, 0x038,
            l1, h1);
    p1.a1[0] = rd(s, 0x020) >> 24;
    p1.a1[1] = rd(s, 0x020) >> 16;
    age_pic(s, &p2, pic2 ? age_in_layout(s, 0x060) : AGE_L_NONE, 0x044,
            l2, h2);
    p2.a1[0] = rd(s, 0x068) >> 24;
    p2.a1[1] = rd(s, 0x068) >> 16;
    age_pic(s, &pd, age_out_layout(s), 0x14C, ld, hd);
    if ((src1 && p1.layout == AGE_L_NONE) ||
        (pic2 && p2.layout == AGE_L_NONE) || pd.layout == AGE_L_NONE) {
        qemu_log_mask(LOG_UNIMP, "%s: a picture layout the model does not "
                      "know (0x018 %08x, 0x060 %08x, 0x134 %08x)\n", s->name,
                      rd(s, 0x018), rd(s, 0x060), rd(s, 0x134));
        return;
    }
    if (src1) {
        dw = mode & 1 ? sh : sw;        /* 90 / 270 degrees: h x w */
        dh = mode & 1 ? sw : sh;
    }
    if (!pd.addr[0] || (uint64_t)dw * dh > 4096 * 4096) {
        return;
    }
    age_csc(s, 0x024, &c1);
    age_csc(s, 0x06C, &c2);
    age_csc(s, 0x120, &co);
    /*
     * Source 2 as it is before the job writes: HDAL's blended copies
     * (hd_gfx_copy with alpha) name the destination as source 2, and a
     * 4:2:0 destination's chroma pair written for one pixel must not be
     * read back as source 2 by the others of its 2x2 block, blended a
     * second time.  The engine reads ahead of its writes.
     */
    if (pic2) {
        s2 = g_malloc((size_t)dw * dh * 4);
        for (dy = 0; dy < dh; dy++) {
            for (dx = 0; dx < dw; dx++) {
                uint8_t *q = s2 + ((size_t)dy * dw + dx) * 4;

                memset(q, 0, 4);
                age_get(&p2, dx, dy, q);
            }
        }
    }
    for (dy = 0; dy < dh; dy++) {
        for (dx = 0; dx < dw; dx++) {
            uint8_t raw[4] = { 0 }, cs[3] = { 0 }, cd[3] = { 0 }, out[4];
            uint32_t as = 0, ad = 0, k, fs, fd;

            if (src1) {
                /* the source pixel landing at (dx, dy): modes 4..7
                 * mirror the rotated picture top to bottom */
                uint32_t ry = mode & 4 ? dh - 1 - dy : dy;

                switch (mode & 3) {
                case 0:
                    x = dx, y = ry;
                    break;
                case 1:                         /* 90 degrees clockwise */
                    x = ry, y = sh - 1 - dx;
                    break;
                case 2:
                    x = sw - 1 - dx, y = sh - 1 - ry;
                    break;
                default:                        /* 270 */
                    x = sw - 1 - ry, y = dx;
                    break;
                }
                age_get(&p1, x, y, raw);
                age_apply(&c1, raw, cs);
                as = raw[3];
            }
            if (pic2) {
                memcpy(raw, s2 + ((size_t)dy * dw + dx) * 4, 4);
                age_apply(&c2, raw, cd);
                ad = raw[3];
            } else if (pat) {
                cd[0] = pc >> 16, cd[1] = pc >> 8, cd[2] = pc;
                ad = pc >> 24;
            }
            for (k = 0; k < 4; k++) {
                bool a = k == 3;
                uint32_t f = a ? bl >> 8 : bl >> 24;
                uint32_t vs = a ? as : cs[k], vd = a ? ad : cd[k];

                fs = age_factor((f >> 4) & 0xF, a, as, ad);
                fd = age_factor(f & 0xF, a, as, ad);
                out[k] = MIN((vs * fs + vd * fd + 127) / 255, 255);
            }
            age_apply(&co, out, raw);
            raw[3] = out[3];
            age_put(&pd, dx, dy, raw);
        }
    }
}

/* ---- VPE321 (NA51068's vpe321_drv layout; work=vpe321) ---- */

#define V321_FMT_422        0       /* packed Cb Y0 Cr Y1 */
#define V321_FMT_422_MB     1       /* the same in macroblock scan */
#define V321_FMT_420        4       /* Y, then UV interleaved */
#define V321_FMT_420_MB     5       /* the same in macroblock scan */
#define V321_FMT_HEVC       6       /* NV12 in the H.265 decoder's 16x2 tiles */
#define V321_FMT_MCP100     7       /* the H.264 decoder's own (not modelled) */

/* field f of a register: lsb, width */
static uint32_t fld(NvtEngineState *s, hwaddr off, int lsb, int width)
{
    return (rd(s, off) >> lsb) & ((1u << width) - 1);
}

static hwaddr v321_res_base(int r)
{
    return r < 2 ? 0x500 + 0x80 * r : 0xC00 + 0x80 * (r - 2);
}

static hwaddr v321_rcol_base(int r, int k)
{
    return (r < 2 ? 0x600 + 0x100 * r : 0xD00 + 0x100 * (r - 2)) + 0x20 * k;
}

/*
 * VPE321 motion detection (0x004 [5]; kflow_vpe's md_data_transform_process
 * programs it, see docs/novatek.md): the processed picture in windows of
 * 16 or 32 pixels (0x280 [31]), md_win_width_num (0x024 [23:16]) across
 * and md_win_y_num (0x028 [23:16]) rows of them from md_win_y (0x028
 * [12:0]); column k holds md_win_x_num of them (0x80C + 0x20 k [23:16])
 * from md_win_x ([11:0], in the column's processed part).
 *
 * The maps -- events (md_evt_dp_addr[0] 0x324, a copy at [1] 0x328 with
 * md_evt_duplicate 0x004 [17:16] = 2) and levels (md_lv_addr 0x334) --
 * are kflow's: per column a block of 32 bytes x md_win_y_num, column c at
 * c * 32 * rows, a row's 32 bytes 2 bits a window (16 to a little-endian
 * word, the lowest first).  A window's level (0..3, written by kflow from
 * the level "vplane") picks its parameters md_lv[l] (0x28C + 0x10 l).
 * The event bits are 1 when the window matches its background -- bit 0
 * by the background model (the "learning" event), bit 1 by the
 * luma / texture difference -- and 0 on an event, which is how the
 * vendor's library reads them (vendor_md_get_result inverts the bit);
 * window row r goes to row slot r + 1 (both vendor readers take row r
 * from min(r + 1, rows - 1)), slot 0 repeats row 0.
 *
 * The model per window (approximate; the statistics buffer, 32 bytes a
 * window at md_star 0x32C, written to md_staw 0x330, is the model's own:
 * a tag, the background's mean luma and texture x 16): m the mean luma,
 * t the mean |dx| + |dy|.  First (no tag) or with md_clr (0x008 [23])
 * the background is the window as it is, no event.  Else the difference
 * event is |m - mean| * 4 > lum_diff_th, or |t - tex| * 4 > tex_diff_th
 * where the larger texture is at least tex_th / 4; the learning event
 * |m - mean| * 4 > gm_md2_th.  The background learns on md2_upd_on jobs
 * (0x284 [1]; every model_update one too): mean = (mean * one_min_alpha +
 * m * alpha) / 32768, the texture alike.  Tamper (0x400 [8]):
 * md_tamper_type (0x284 [16]) 0, more than md_tamper_edg_th % of the
 * windows lost their texture (from at least md_tamper_edg_tex / 4 to
 * below it); 1, more than md_tamper_avg_th % are darker than
 * md_tamper_avg_tex.  Scene change (0x400 [9]): more than
 * md_scene_change_th (0x284 [31:24]) % of the windows have a difference
 * event.
 */
#define V321_MD_TAG         0x3144444Du         /* "MDD1" */

typedef struct V321Md {
    uint32_t n, diff, lost, dark;
    bool learned;
} V321Md;

static void v321_md_map_put(hwaddr base, uint32_t rows, uint32_t col,
                            uint32_t slot, uint32_t i, uint32_t v)
{
    hwaddr a = base + ((hwaddr)col * rows + slot) * 32 + (i / 16) * 4;
    uint8_t w[4];
    uint32_t word;

    mem_read(a, w, 4);
    word = ldl_le_p(w);
    word = (word & ~(3u << (2 * (i % 16)))) | (v & 3) << (2 * (i % 16));
    stl_le_p(w, word);
    mem_write(a, w, 4);
}

static uint32_t v321_md_map_get(hwaddr base, uint32_t rows, uint32_t col,
                                uint32_t slot, uint32_t i)
{
    uint8_t w[4];

    if (!base) {
        return 0;
    }
    mem_read(base + ((hwaddr)col * rows + slot) * 32 + (i / 16) * 4, w, 4);
    return (ldl_le_p(w) >> (2 * (i % 16))) & 3;
}

static void v321_md_col(NvtEngineState *s, uint32_t k, const VpeBuf *b,
                        uint32_t col_x, V321Md *acc)
{
    uint32_t win = (rd(s, 0x280) >> 31) ? 32 : 16;
    uint32_t wn = fld(s, 0x024, 16, 8), rows = fld(s, 0x028, 16, 8);
    uint32_t wy0 = fld(s, 0x028, 0, 13), mx = fld(s, 0x80C + 0x20 * k, 0, 12);
    uint32_t mn = fld(s, 0x80C + 0x20 * k, 16, 8);
    uint32_t col0 = fld(s, 0x800, 16, 13), upd = rd(s, 0x284) & 2;
    uint32_t dup = fld(s, 0x004, 16, 2);
    bool clr = rd(s, 0x008) & (1u << 23);
    hwaddr evt0 = rd(s, 0x324), evt1 = rd(s, 0x328), star = rd(s, 0x32C);
    hwaddr staw = rd(s, 0x330), lv = rd(s, 0x334);
    uint32_t i, j, x, y;

    if (!rows || !mn || k > 7) {
        return;
    }
    for (j = 0; j < rows; j++) {
        for (i = 0; i < mn && i < 128; i++) {
            uint32_t wx = mx + i * win, wy = wy0 + j * win;
            uint32_t g = (col_x - col0 + wx) / win, l, sumy = 0, sumt = 0, n;
            hwaddr lb = 0x28C + 0x10 * (l = v321_md_map_get(lv, rows, k, j, i));
            uint32_t alpha = rd(s, lb) & 0x7FFF;
            uint32_t oma = (rd(s, lb) >> 16) & 0x7FFF;
            uint32_t lum_th = rd(s, lb + 8) & 0xFF;
            uint32_t tex_dth = (rd(s, lb + 8) >> 8) & 0x7FF;
            uint32_t gm_th = rd(s, lb + 0xC) & 0xFFF;
            uint32_t tex_th = (rd(s, lb + 0xC) >> 16) & 0x7FF;
            bool mupd = rd(s, lb + 4) & 1;
            uint8_t rec[32];
            uint32_t m16, t16, mean, tex, ev = 3;

            if (wx + win > b->w || wy + win > b->h || g >= wn) {
                continue;
            }
            for (y = wy; y < wy + win; y++) {
                for (x = wx; x < wx + win; x++) {
                    int c = VB(b, 0, x, y);

                    sumy += c;
                    sumt += abs(px_at(b->c[0], b->w, b->h, x + 1, y) - c) +
                            abs(px_at(b->c[0], b->w, b->h, x, y + 1) - c);
                }
            }
            n = win * win;
            m16 = (sumy * 16 + n / 2) / n;
            t16 = (sumt * 16 + n / 2) / n;
            memset(rec, 0, sizeof(rec));
            if (star) {
                mem_read(star + ((hwaddr)j * wn + g) * 32, rec, 32);
            }
            mean = ldl_le_p(rec + 4);
            tex = ldl_le_p(rec + 8);
            if (clr || ldl_le_p(rec) != V321_MD_TAG) {
                mean = m16;
                tex = t16;
            } else {
                uint32_t dm = abs((int)m16 - (int)mean);
                uint32_t dt = abs((int)t16 - (int)tex);
                bool diff = dm / 4 > lum_th ||
                            (dt / 4 > tex_dth &&
                             MAX(t16, tex) * 4 >= tex_th * 16);

                if (diff) {
                    ev &= ~2u;
                    acc->diff++;
                }
                if (dm / 4 > gm_th) {
                    ev &= ~1u;
                }
                if (tex * 4 >= (rd(s, 0x288) & 0xFF) * 16 &&
                    t16 * 4 < (rd(s, 0x288) & 0xFF) * 16) {
                    acc->lost++;
                }
                if (m16 < ((rd(s, 0x288) >> 16) & 0xFF) * 16) {
                    acc->dark++;
                }
                acc->n++;
                acc->learned = true;
                if (upd || mupd) {
                    mean = (uint32_t)(((uint64_t)mean * oma +
                                       (uint64_t)m16 * alpha) / 32768);
                    tex = (uint32_t)(((uint64_t)tex * oma +
                                      (uint64_t)t16 * alpha) / 32768);
                }
            }
            stl_le_p(rec, V321_MD_TAG);
            stl_le_p(rec + 4, mean);
            stl_le_p(rec + 8, tex);
            stl_le_p(rec + 12, l);
            if (staw) {
                mem_write(staw + ((hwaddr)j * wn + g) * 32, rec, 32);
            }
            if (evt0) {
                if (j + 1 < rows) {
                    v321_md_map_put(evt0, rows, k, j + 1, i, ev);
                }
                if (!j) {
                    v321_md_map_put(evt0, rows, k, 0, i, ev);
                }
            }
            if (evt1 && dup == 2) {
                if (j + 1 < rows) {
                    v321_md_map_put(evt1, rows, k, j + 1, i, ev);
                }
                if (!j) {
                    v321_md_map_put(evt1, rows, k, 0, i, ev);
                }
            }
        }
    }
}

/* the frame's tamper and scene-change status: 0x400 [8] / [9] */
static void v321_md_end(NvtEngineState *s, const V321Md *acc)
{
    uint32_t c4 = rd(s, 0x284), c8 = rd(s, 0x288), *sts = reg(s, 0x400);
    bool tamper = false, scene = false;

    *sts &= ~0x300u;
    if (!acc->learned || !acc->n) {
        return;
    }
    if (c4 & (1u << 16)) {
        tamper = acc->dark * 100 > (c8 >> 24) * acc->n;
    } else {
        tamper = acc->lost * 100 > ((c8 >> 8) & 0xFF) * acc->n;
    }
    scene = acc->diff * 100 > (c4 >> 24) * acc->n;
    *sts |= (tamper ? 0x100 : 0) | (scene ? 0x200 : 0);
}

/*
 * One job, column by column: column k reads the processed part of the
 * (turned and flipped) source -- columns [proc_x, proc_x + proc_width)
 * (0x800 + 0x20 k), rows from 0x020 (0x01C high) -- runs the pre-scaler
 * blocks on it, then for every enabled output scales it (or the output's
 * crop of it) to the column's scaled width (+0x00 of the output's column
 * block) and the output's scaled height (+0x08), and writes the scaled
 * columns [tc_x, tc_x + tc_width) (+0x14) at the window's x + the result
 * x (+0x04, +0x08), rows of the result region (+0x10, +0x14). The rest of
 * the window part takes the background palette entry; the hole (+0x18,
 * +0x0C) is not written.  An output's range conversion ([9:8]) applies
 * to the scaled pixels.
 */
static void nvt_vpe321_job(NvtEngineState *s)
{
    uint32_t g8 = rd(s, 0x008);
    uint32_t fmt = (g8 >> 10) & 7, sced = (g8 >> 8) & 1, rot = (g8 >> 4) & 3;
    bool vflip = g8 & (1u << 27), hflip = g8 & (1u << 28);
    uint32_t sw = fld(s, 0x010, 0, 13), sh = fld(s, 0x010, 16, 13);
    uint32_t ph = fld(s, 0x01C, 0, 13), py = fld(s, 0x020, 0, 13);
    uint32_t ncol = fld(s, 0x004, 24, 3) + 1, k;
    uint32_t vw = rot >= 2 ? sh : sw, vh = rot >= 2 ? sw : sh;
    VpePic sp = { .base = rd(s, 0x304), .stride = sw, .h = sh,
                  .nv12 = fmt >= V321_FMT_420, .uvswap = g8 & (1u << 24),
                  .crcb = s->nv21,
                  .tiles = fmt == V321_FMT_422_MB || fmt == V321_FMT_420_MB ?
                           PIC_MB : fmt == V321_FMT_HEVC ? PIC_T16X2 :
                           sced && fmt == V321_FMT_420 ? PIC_SCE :
                           PIC_RASTER };
    bool any = false, md = rd(s, 0x004) & 0x20;
    V321Md mdacc = { 0 };
    int r;

    /*
     * SCE (0x008 [8], the capture's compressed output, SUBCH bit 8; the
     * DVRs' live view takes it) is nvt-vcap316's nvt-sce.h stand-in.
     * Formats 1 / 5 are 4:2:2 / 4:2:0 in macroblock scan, 6 the H.265
     * decoder's 16x2 tiles (nvt-h26xdec writes them so on NA51068).
     */
    if (fmt == 2 || fmt == 3 || fmt == V321_FMT_MCP100) {
        qemu_log_mask(LOG_UNIMP, "%s: source format %u not modelled\n",
                      s->name, fmt);
        return;
    }
    if (rot == 1) {
        qemu_log_mask(LOG_UNIMP, "%s: rotation 1 not modelled\n", s->name);
        rot = 0;
    }
    for (r = 0; r < 4; r++) {
        any |= rd(s, v321_res_base(r)) & 1;
    }
    for (k = 0; any && k < ncol; k++) {
        uint32_t pw = fld(s, 0x800 + 0x20 * k, 0, 13);
        uint32_t px = fld(s, 0x800 + 0x20 * k, 16, 13);
        VpeBuf b;

        if (!sp.base || !pw || !ph || px + pw > vw || py + ph > vh) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: column %u (%u, %u) %ux%u "
                          "outside the %ux%u source\n", s->name, k, px, py,
                          pw, ph, vw, vh);
            continue;
        }
        if (!vpe_buf_alloc(&b, pw, ph)) {
            qemu_log_mask(LOG_UNIMP, "%s: a %ux%u column is more than the "
                          "model takes\n", s->name, pw, ph);
            continue;
        }
        vpe_read_turned(&sp, rot, hflip, vflip, px, py, &b);
        if (md) {
            v321_md_col(s, k, &b, px, &mdacc);
        }
        vpe_prescale(s, &b, &sp, px, py, true, k);
        for (r = 0; r < 4; r++) {
            hwaddr rb = v321_res_base(r), cb = v321_rcol_base(r, k);
            uint32_t ctl = rd(s, rb), dfmt = rd(s, rb + 4);
            uint32_t dw = fld(s, rb + 0x0C, 0, 13), dh = fld(s, rb + 0x0C, 16, 13);
            uint32_t oy = fld(s, rb + 0x10, 0, 13), oh = fld(s, rb + 0x10, 16, 13);
            uint32_t ry = fld(s, rb + 0x14, 0, 13), rh = fld(s, rb + 0x14, 16, 13);
            uint32_t hy = fld(s, rb + 0x18, 0, 13), hh = fld(s, rb + 0x18, 16, 13);
            uint32_t cy = fld(s, rb + 0x1C, 0, 12), chh = fld(s, rb + 0x1C, 16, 13);
            uint32_t sca_h = fld(s, rb + 0x08, 0, 13);
            uint32_t scw = fld(s, cb, 0, 13);
            uint32_t ox = fld(s, cb + 4, 0, 13), ow = fld(s, cb + 4, 16, 13);
            uint32_t rx = fld(s, cb + 8, 0, 13), rw = fld(s, cb + 8, 16, 13);
            uint32_t hx = fld(s, cb + 0x0C, 0, 13), hw = fld(s, cb + 0x0C, 16, 13);
            uint32_t cx = fld(s, cb + 0x10, 0, 12), cw = fld(s, cb + 0x10, 16, 13);
            uint32_t tx = fld(s, cb + 0x14, 0, 13), tw = fld(s, cb + 0x14, 16, 13);
            bool skip = rd(s, cb + 0x14) & (1u << 31);
            bool crop = ctl & 4, nv12 = ctl & (1u << 11);
            uint32_t pal = rd(s, 0x260 + 4 * ((ctl >> 16) & 7));
            uint32_t ndup = (ctl >> 12) & 3, d, y;
            uint32_t x0 = 0, w0 = pw, y0 = 0, h0 = ph;
            uint8_t lut[2][256];
            g_autofree uint8_t *yv = NULL, *cv = NULL;
            g_autofree bool *keep = NULL;

            if (!(ctl & 1) || !ow || !scw || !sca_h) {
                continue;
            }
            if (crop && cw && chh) {
                x0 = cx;
                w0 = cw;
                y0 = cy;
                h0 = chh;
            }
            if (!w0 || !h0 || x0 + w0 > pw || y0 + h0 > ph) {
                qemu_log_mask(LOG_GUEST_ERROR, "%s: output %d column %u "
                              "reads outside the source\n", s->name, r, k);
                continue;
            }
            vpe_drt_lut((ctl >> 8) & 3, lut);
            yv = g_malloc(ow + 2);
            cv = g_malloc(ow + 2);
            keep = g_malloc0(ow + 2);
            for (d = 0; d < MAX(ndup, 1) && d < 3; d++) {
                hwaddr dst = rd(s, 0x340 + 0xC * r + 4 * d);
                uint32_t tiles = (dfmt >> (8 + 2 * d)) & 3;
                VpePic dp = { .base = dst, .stride = dw, .h = dh,
                              .nv12 = nv12, .crcb = s->nv21,
                              .tiles = tiles == 1 ? PIC_MB :
                                       nv12 && ((dfmt >> d) & 1) ? PIC_SCE :
                                       PIC_RASTER };

                /*
                 * An SCE copy (dfmt bit d, 4:2:0) is written in the
                 * nvt-sce.h stand-in, as an SCE source is read;
                 * [9:8 + 2 d] 1 is macroblock scan (YUV420 MB, or YUV422
                 * MB without [11]), 16-aligned
                 */
                if (tiles > 1 || (tiles && ((dw | dh) & 15))) {
                    qemu_log_mask(LOG_UNIMP, "%s: output %d.%u tiles %u "
                                  "(%ux%u) not modelled\n", s->name, r, d,
                                  tiles, dw, dh);
                    continue;
                }
                if (!dst || !dw || !dh) {
                    continue;
                }
                for (y = 0; y < oh && oy + y < dh; y++) {
                    bool in_r = y >= ry && y < ry + rh && !skip;
                    uint32_t x, sy = 0;

                    if (in_r) {
                        sy = y0 + (uint64_t)(y - ry) * h0 / sca_h;
                        sy = MIN(sy, y0 + h0 - 1);
                    }
                    for (x = 0; x < ow; x++) {
                        bool in_x = x >= rx && x < rx + rw;
                        bool odd = (ox + x) & 1;
                        uint32_t u, sx;

                        keep[x] = hw && hh && x >= hx && x < hx + hw &&
                                  y >= hy && y < hy + hh;
                        if (!in_r || !in_x) {
                            yv[x] = pal & 0xFF;
                            cv[x] = (pal >> (8 * vpe_pic_cplane(&dp, odd)))
                                    & 0xFF;
                            continue;
                        }
                        u = tx + (x - rx);
                        if (tw && u >= tx + tw) {
                            u = tx + tw - 1;
                        }
                        sx = x0 + (uint64_t)u * w0 / scw;
                        sx = MIN(sx, x0 + w0 - 1);
                        yv[x] = lut[0][VB(&b, 0, sx, sy)];
                        /* Cb or Cr by the output's x */
                        cv[x] = lut[1][VB(&b, vpe_pic_cplane(&dp, odd), sx,
                                          sy)];
                    }
                    vpe_put_row(&dp, oy + y, ox, ox + ow, yv, cv, keep,
                                NULL);
                }
            }
        }
        vpe_buf_free(&b);
    }
    if (md) {
        v321_md_end(s, &mdacc);
    }
}

/* ---- DEI / DEI321 (kdrv_dei, kdrv_dei321: one register file, work=dei) ---- */

/*
 * The deinterlacer, as dei_drv / dei321_drv program it (the open drivers'
 * docs/dei.md, docs/dei321.md):
 *
 *   0x004  [0] TMNR, [1] spatial DI, [2] temporal DI, [3] / [4]
 *          destination channel 0 / 1
 *   0x008  [0] TMNR result to the write reference, [3:2] source / [5:4]
 *          reference type (0 the fields in two planes, 1 interleaved
 *          lines), [8] a 4:2:0 destination; [1] / [7:6] compressed / MB
 *          destinations are not drawn
 *   0x070  TMNR [7:0] / [15:8] / [23:16] Y / Cb / Cr variance, [27:24] k
 *   0x0A4  the motion detectors [9:0], [16] all motion, [17] all static
 *   0x0A8  [15:8] strong motion threshold, [23:16] motion threshold
 *   0x0B4  [15:8] the ELA low threshold
 *   0x110 / 0x118  source buffer width [12:0], window x / y (field rows)
 *   0x11C / 0x124, 0x128 / 0x130  read / write reference, the same
 *   0x134 / 0x138 / 0x13C  destination buffer w / h, window w / h, x / y
 *   0x150 + 4 n  DMA address n (NA51103: bits 35:32 at 0x1D0 + 4 n): 0 / 1
 *          source top / bottom field, 2 / 3 read reference, 4 / 5 write
 *          reference, 10 / 11 destination channel 0 / 1
 *
 * Pixels are 4:2:2 packed (Cb Y Cr Y); a 4:2:0 destination is Y then the
 * chroma pairs at buffer w * h, CbCr or (yuv420-nv21) CrCb.  Destination
 * row 2k is the top field's row k, row 2k + 1 the bottom field's row k (a
 * weave) unless that pixel moves: then
 * it is interpolated from the top rows k and k + 1, along the edge (ELA:
 * of the three directions -1, 0, +1 the closest pair, the vertical one
 * while its difference is at most the ELA low threshold) with spatial DI
 * on, vertically with temporal DI alone; the chroma of a moving pair
 * vertically.  A pixel moves when all motion is set; never when all
 * static is, neither DI is on, or no detector is enabled; otherwise when
 * its comb (|bottom - the top rows' mean| - |their difference| / 2)
 * exceeds the motion threshold -- or, with temporal DI and a read
 * reference, when the bottom pixel or the top one above differ from the
 * reference's by more than it (or the comb exceeds the strong threshold,
 * with the strong-motion detector [3] on).
 *
 * TMNR (0x004 [0], with a read reference): each source byte moves toward
 * the reference's by d * k / (k + 1) * (var - |d|) / var, d their
 * difference, while |d| is under its channel's variance; with 0x008 [0] the filtered
 * fields are written to the write reference.  GMM, PMMB, colour key, FCS,
 * DPR and the boundary rows are not modelled.
 */
#define DEI_ROWS_MAX    2048

static hwaddr dei_addr(NvtEngineState *s, int n)
{
    return rd(s, 0x150 + 4 * n) | (hwaddr)(rd(s, 0x1D0 + 4 * n) & 0xF) << 32;
}

typedef struct DeiWin {
    uint32_t bw, x, y;          /* buffer width, window x, y (field rows) */
    uint32_t type;              /* 0 two planes, 1 interleaved lines */
    hwaddr top, bot;
} DeiWin;

static void dei_win(NvtEngineState *s, DeiWin *d, uint32_t bufr, uint32_t xyr,
                    int a0, uint32_t type)
{
    d->bw = rd(s, bufr) & 0x1FFF;
    d->x = rd(s, xyr) & 0x1FFF;
    d->y = (rd(s, xyr) >> 16) & 0x1FFF;
    d->type = type;
    d->top = dei_addr(s, a0);
    d->bot = dei_addr(s, a0 + 1);
}

/* field f's row r of a window, w pixels: 2 w bytes */
static hwaddr dei_row(const DeiWin *d, int f, uint32_t r)
{
    uint32_t stride = d->type == 1 ? d->bw * 4 : d->bw * 2;

    return (f ? d->bot : d->top) + (hwaddr)(d->y + r) * stride + d->x * 2;
}

static void dei_fields(const DeiWin *d, uint32_t w, uint32_t n, uint8_t *t,
                       uint8_t *b)
{
    uint32_t r;

    for (r = 0; r < n; r++) {
        mem_read(dei_row(d, 0, r), t + (size_t)r * w * 2, w * 2);
        mem_read(dei_row(d, 1, r), b + (size_t)r * w * 2, w * 2);
    }
}

/* TMNR of one field's bytes against the reference's */
static void dei_tmnr(NvtEngineState *s, uint8_t *cur, const uint8_t *ref,
                     size_t n)
{
    uint32_t v = rd(s, 0x070), k = (v >> 24) & 0xF;
    size_t i;

    for (i = 0; i < n; i++) {
        int thr = i & 1 ? v & 0xFF : i & 2 ? (v >> 16) & 0xFF : (v >> 8) & 0xFF;
        int d = ref[i] - cur[i], ad = ABS(d);

        if (thr && ad < thr) {
            cur[i] += d * (int)k * (thr - ad) / (thr * ((int)k + 1));
        }
    }
}

static uint8_t dei_px(const uint8_t *row, uint32_t w, int x, int c)
{
    x = MIN(MAX(x, 0), (int)w - 1);
    return row[x * 2 + c];
}

/* the luma of a moving pixel x of the missing row between u and d */
static uint8_t dei_interp(const uint8_t *u, const uint8_t *d, uint32_t w,
                          int x, bool ela, int ela_l)
{
    int best = 0, bd, k;

    bd = ABS(dei_px(u, w, x, 1) - dei_px(d, w, x, 1));
    if (ela && bd > ela_l) {
        for (k = -1; k <= 1; k += 2) {
            int diff = ABS(dei_px(u, w, x - k, 1) - dei_px(d, w, x + k, 1));

            if (diff < bd) {
                bd = diff;
                best = k;
            }
        }
    }
    return (dei_px(u, w, x - best, 1) + dei_px(d, w, x + best, 1) + 1) / 2;
}

/*
 * Row row of the destination from a 4:2:2 line (Cb Y Cr Y): as it is, or
 * 4:2:0, the chroma pairs of the even rows in the chip's order (crcb: Cr
 * first)
 */
static void dei_put(hwaddr dst, uint32_t dbw, uint32_t dbh, uint32_t dx,
                    uint32_t row, const uint8_t *line, uint32_t w,
                    bool yuv420, bool crcb, uint8_t *tmp)
{
    uint32_t i;

    if (!yuv420) {
        mem_write(dst + ((hwaddr)row * dbw + dx) * 2, line, w * 2);
        return;
    }
    for (i = 0; i < w; i++) {
        tmp[i] = line[i * 2 + 1];
    }
    mem_write(dst + (hwaddr)row * dbw + dx, tmp, w);
    if (!(row & 1)) {
        /* Cr first, an odd width's last pair has no Cr: not written */
        uint32_t cw = crcb ? w & ~1u : w;

        for (i = 0; i < cw; i++) {
            /* Cb, Cr (crcb: Cr, Cb) */
            tmp[i] = line[(i & ~1u) * 2 + ((i & 1) ^ crcb) * 2];
        }
        mem_write(dst + (hwaddr)dbw * dbh + (hwaddr)(row / 2) * dbw +
                  (dx & ~1u), tmp, cw);
    }
}

static void nvt_dei_job(NvtEngineState *s)
{
    uint32_t glb = rd(s, 0x004), fmt = rd(s, 0x008), die = rd(s, 0x0A4);
    uint32_t dbw = rd(s, 0x134) & 0x1FFF, dbh = (rd(s, 0x134) >> 16) & 0x1FFF;
    uint32_t w = rd(s, 0x138) & 0x1FFF, h = (rd(s, 0x138) >> 16) & 0x1FFF;
    uint32_t dx = rd(s, 0x13C) & 0x1FFF, dy = (rd(s, 0x13C) >> 16) & 0x1FFF;
    int md_th = (rd(s, 0x0A8) >> 16) & 0xFF, smd_th = (rd(s, 0x0A8) >> 8) & 0xFF;
    int ela_l = (rd(s, 0x0B4) >> 8) & 0xFF;
    bool spdi = glb & 2, tmndi = glb & 4, yuv420 = fmt & 0x100;
    bool bob = !(die & (1u << 17)) && (spdi || tmndi) && (die & (1u << 16));
    bool weave = !bob && (!(spdi || tmndi) || (die & (1u << 17)) ||
                          !(die & 0x3FF));
    uint32_t n = (h + 1) / 2, r, x, c;
    g_autofree uint8_t *t = NULL, *b = NULL, *rt = NULL, *rb = NULL;
    g_autofree uint8_t *line = NULL, *tmp = NULL;
    hwaddr dst[2] = { dei_addr(s, 10), dei_addr(s, 11) };
    bool ref, mv[2] = { false, false };
    DeiWin src, rr, rw;

    if (fmt & 0xC2 || !(glb & 0x18)) {
        return;                 /* compressed / MB destinations: not drawn */
    }
    if (!w || !h || w > 4096 || n > DEI_ROWS_MAX || dx + w > dbw ||
        dy + h > dbh) {
        return;
    }
    dei_win(s, &src, 0x110, 0x118, 0, (fmt >> 2) & 3);
    dei_win(s, &rr, 0x11C, 0x124, 2, (fmt >> 4) & 3);
    dei_win(s, &rw, 0x128, 0x130, 4, (fmt >> 4) & 3);
    t = g_malloc((size_t)n * w * 2);
    b = g_malloc((size_t)n * w * 2);
    dei_fields(&src, w, n, t, b);
    ref = (glb & 0x5) && rr.top && rr.bot && rr.bw;
    if (ref) {
        rt = g_malloc((size_t)n * w * 2);
        rb = g_malloc((size_t)n * w * 2);
        dei_fields(&rr, w, n, rt, rb);
    }
    if ((glb & 1) && ref) {
        dei_tmnr(s, t, rt, (size_t)n * w * 2);
        dei_tmnr(s, b, rb, (size_t)n * w * 2);
        if ((fmt & 1) && rw.top && rw.bot && rw.bw) {
            for (r = 0; r < n; r++) {
                mem_write(dei_row(&rw, 0, r), t + (size_t)r * w * 2, w * 2);
                mem_write(dei_row(&rw, 1, r), b + (size_t)r * w * 2, w * 2);
            }
        }
    }
    line = g_malloc(w * 2 + 4);
    tmp = g_malloc(w + 2);
    for (r = 0; r < h; r++) {
        uint32_t k = r / 2;
        const uint8_t *u = t + (size_t)k * w * 2;
        const uint8_t *d = t + (size_t)MIN(k + 1, n - 1) * w * 2;
        const uint8_t *bo = b + (size_t)k * w * 2;

        if (!(r & 1) || weave) {
            memcpy(line, r & 1 ? bo : u, w * 2);
        } else {
            for (x = 0; x < w; x += 2) {
                mv[0] = mv[1] = false;
                for (c = 0; c < 2 && x + c < w; c++) {
                    int i = (x + c) * 2 + 1;
                    int comb = ABS(bo[i] - (u[i] + d[i] + 1) / 2) -
                               ABS(u[i] - d[i]) / 2;

                    if (bob) {
                        mv[c] = true;
                    } else if (tmndi && ref) {
                        mv[c] = ABS(bo[i] - rb[(size_t)k * w * 2 + i]) > md_th ||
                                ABS(u[i] - rt[(size_t)k * w * 2 + i]) > md_th ||
                                ((die & 8) && comb > smd_th);
                    } else {
                        mv[c] = comb > md_th;
                    }
                    line[i] = mv[c] ? dei_interp(u, d, w, x + c, spdi, ela_l)
                                    : bo[i];
                }
                /* the pair's Cb and Cr */
                for (c = 0; c < 4 && x * 2 + c < w * 2; c += 2) {
                    int i = x * 2 + c;

                    line[i] = mv[0] || mv[1] ? (u[i] + d[i] + 1) / 2 : bo[i];
                }
            }
        }
        for (c = 0; c < 2; c++) {
            if (glb & (0x8 << c)) {
                dei_put(dst[c], dbw, dbh, dx, dy + r, line, w, yuv420, s->nv21,
                        tmp);
            }
        }
    }
}

/* ---- asynchronous VPE jobs (async=on) ---- */

/*
 * One fire's work: a copy of the registers at each of its jobs, and the
 * engine as the pixel work reads it (its settings -- name, size, NV21 --
 * copied at the fire, its regs pointer set to each copy in turn).  It is
 * on the main loop's list of fires from the fire until it completes, and
 * meanwhile on the worker's todo, then done queue.
 */
struct NvtEngineWork {
    QSIMPLEQ_ENTRY(NvtEngineWork) next;         /* todo / done */
    QSIMPLEQ_ENTRY(NvtEngineWork) fire_next;    /* fires */
    uint32_t gen;
    bool back;                  /* the work is done (main loop) */
    int64_t deadline;           /* QEMU_CLOCK_VIRTUAL: done at the earliest */
    GPtrArray *jobs;            /* register copies, s->size bytes each */
    NvtEngineState view;
};

static bool nvt_engine_is_async(NvtEngineState *s)
{
    return s->async && s->work_kind == WORK_VPE && !s->na51090;
}

static void nvt_engine_work_free(NvtEngineWork *w)
{
    g_ptr_array_free(w->jobs, true);
    g_free(w);
}

static void *nvt_engine_worker(void *opaque)
{
    NvtEngineState *s = opaque;
    NvtEngineWork *w;
    guint i;

    rcu_register_thread();              /* it reads and writes guest RAM */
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
        s->busy = true;
        qemu_mutex_unlock(&s->lock);

        for (i = 0; i < w->jobs->len; i++) {
            w->view.regs = g_ptr_array_index(w->jobs, i);
            nvt_vpe_job(&w->view);
        }
        w->view.regs = NULL;
        g_ptr_array_set_size(w->jobs, 0);   /* the copies: done with */

        qemu_mutex_lock(&s->lock);
        QSIMPLEQ_INSERT_TAIL(&s->done, w, next);
        s->busy = false;
        qemu_cond_broadcast(&s->idle);
        qemu_bh_schedule(s->bh);
    }
    qemu_mutex_unlock(&s->lock);
    rcu_unregister_thread();
    return NULL;
}

/*
 * Complete the fires, in order, whose work is back and whose time has
 * come; then wait for the next one's time if its work is back too (else
 * its return calls this again; under qtest its time is when it is
 * waited for, see nvt_engine_timer).
 */
static void nvt_engine_complete(NvtEngineState *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    NvtEngineWork *w;
    bool any = false;

    while ((w = QSIMPLEQ_FIRST(&s->fires)) && w->back && now >= w->deadline) {
        QSIMPLEQ_REMOVE_HEAD(&s->fires, fire_next);
        s->nfires--;
        nvt_engine_work_free(w);
        any = true;
    }
    if (any && !w) {
        nvt_engine_done(s);
    } else if (any) {
        /* a later fire is still out: done, but the engine stays busy */
        *reg(s, s->sts_reg) |= s->done_bits;
        nvt_engine_update_irq(s);
    }
    if (w && (w->back || qtest_enabled())) {
        timer_mod(s->timer, w->deadline);
    }
}

/* the main loop: the work the worker has done */
static void nvt_engine_work_back(void *opaque)
{
    NvtEngineState *s = opaque;
    QSIMPLEQ_HEAD(, NvtEngineWork) done = QSIMPLEQ_HEAD_INITIALIZER(done);
    NvtEngineWork *w;

    qemu_mutex_lock(&s->lock);
    QSIMPLEQ_CONCAT(&done, &s->done);
    qemu_mutex_unlock(&s->lock);
    while ((w = QSIMPLEQ_FIRST(&done))) {
        QSIMPLEQ_REMOVE_HEAD(&done, next);
        if (w->gen != s->gen) {
            nvt_engine_work_free(w);    /* a fire from before a reset */
        } else {
            w->back = true;
        }
    }
    nvt_engine_complete(s);
}

/* wait, without the big lock, until the worker has done all it was given */
static void nvt_engine_work_drain(NvtEngineState *s)
{
    bql_unlock();
    qemu_mutex_lock(&s->lock);
    while (s->busy || !QSIMPLEQ_EMPTY(&s->todo)) {
        qemu_cond_wait(&s->idle, &s->lock);
    }
    qemu_mutex_unlock(&s->lock);
    bql_lock();
    nvt_engine_work_back(s);
}

static void nvt_engine_timer(void *opaque)
{
    NvtEngineState *s = opaque;
    NvtEngineWork *w = QSIMPLEQ_FIRST(&s->fires);

    if (!nvt_engine_is_async(s) || !w) {
        nvt_engine_done(s);
        return;
    }
    if (!w->back && qtest_enabled()) {
        nvt_engine_work_drain(s);       /* the test's clock: done in time */
        return;
    }
    nvt_engine_complete(s);
}

/*
 * At most VPE_ASYNC_FIRES fires out at once (a fire beyond waits for the
 * worker, without the big lock) and VPE_ASYNC_JOBS register copies a fire
 * (a list's jobs beyond are not run): host memory for the copies stays
 * under 4 MiB a fire, 64 MiB in all.
 */
#define VPE_ASYNC_FIRES     16
#define VPE_ASYNC_JOBS      1024

/* a fire: the jobs its list (or the single fire) programs, then the work */
static void nvt_engine_work_begin(NvtEngineState *s)
{
    NvtEngineWork *w = g_new0(NvtEngineWork, 1);

    w->jobs = g_ptr_array_new_with_free_func(g_free);
    s->collect = w;
}

static void nvt_engine_work_submit(NvtEngineState *s)
{
    NvtEngineWork *w = s->collect;

    s->collect = NULL;
    s->jobs++;
    w->gen = s->gen;
    w->deadline = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  (int64_t)s->delay_us * SCALE_US;
    QSIMPLEQ_INSERT_TAIL(&s->fires, w, fire_next);
    s->nfires++;
    if (QSIMPLEQ_FIRST(&s->fires) == w) {
        timer_mod(s->timer, w->deadline);
    }
    qemu_mutex_lock(&s->lock);
    w->view = *s;               /* the settings; the worker's fields as well */
    w->view.regs = NULL;
    QSIMPLEQ_INSERT_TAIL(&s->todo, w, next);
    qemu_cond_signal(&s->wake);
    qemu_mutex_unlock(&s->lock);
    if (s->nfires > VPE_ASYNC_FIRES && !qemu_thread_is_self(&s->thread)) {
        /*
         * a backlog (kdrv_vpe waits for each fire): let the worker catch
         * up -- unless this is the worker's own DMA into the registers.
         * The fire is on both lists first, so the order holds.
         */
        nvt_engine_work_drain(s);
    }
}

/* a reset: fires not yet done are forgotten (work out comes back to none) */
static void nvt_engine_work_reset(NvtEngineState *s)
{
    NvtEngineWork *w;

    if (!s->bh) {
        return;
    }
    s->gen++;
    qemu_mutex_lock(&s->lock);
    while ((w = QSIMPLEQ_FIRST(&s->todo))) {
        QSIMPLEQ_REMOVE_HEAD(&s->todo, next);
        w->back = true;                 /* not the worker's any more */
    }
    /*
     * off the fire list before the big lock is let go: the ones still the
     * worker's (busy, done) are freed when back, by their generation
     */
    while ((w = QSIMPLEQ_FIRST(&s->fires))) {
        QSIMPLEQ_REMOVE_HEAD(&s->fires, fire_next);
        if (w->back) {
            nvt_engine_work_free(w);
        }
    }
    s->nfires = 0;
    if (s->busy && !qemu_thread_is_self(&s->thread)) {
        /* the fire the worker is on writes guest RAM: wait for it */
        qemu_mutex_unlock(&s->lock);
        bql_unlock();
        qemu_mutex_lock(&s->lock);
        while (s->busy) {
            qemu_cond_wait(&s->idle, &s->lock);
        }
        qemu_mutex_unlock(&s->lock);
        bql_lock();
    } else {
        qemu_mutex_unlock(&s->lock);
    }
}

static void nvt_engine_vm_state(void *opaque, bool running, RunState state)
{
    NvtEngineState *s = opaque;

    if (!running) {
        nvt_engine_work_drain(s);
    }
}

/*
 * Saving: the fires' work is in RAM (the VM stop drained the worker), but
 * the stream has one timer, not the list of fires: they complete now.
 */
static int nvt_engine_pre_save(void *opaque)
{
    NvtEngineState *s = opaque;
    NvtEngineWork *w;
    bool any = false;

    if (!s->bh) {
        return 0;
    }
    nvt_engine_work_back(s);
    while ((w = QSIMPLEQ_FIRST(&s->fires)) && w->back) {
        QSIMPLEQ_REMOVE_HEAD(&s->fires, fire_next);
        s->nfires--;
        nvt_engine_work_free(w);
        any = true;
    }
    if (any && !w) {
        timer_del(s->timer);
        nvt_engine_done(s);
    }
    return 0;
}

/* the job a list or a single fire has programmed */
static void nvt_engine_job(NvtEngineState *s)
{
    switch (s->work_kind) {
    case WORK_VPE:
        if (s->collect && s->collect->jobs->len >= VPE_ASYNC_JOBS) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: over %u jobs in a fire, the "
                          "rest not run\n", s->name, VPE_ASYNC_JOBS);
        } else if (s->collect) {
            g_ptr_array_add(s->collect->jobs, g_memdup2(s->regs, s->size));
        } else if (!s->na51090) {
            nvt_vpe_job(s);
        }
        break;
    case WORK_SSCA:
        nvt_ssca_job(s);
        break;
    case WORK_OSG:
        nvt_osg_job(s);
        break;
    case WORK_AGE:
        nvt_age_job(s);
        break;
    case WORK_VPE321:
        nvt_vpe321_job(s);
        break;
    case WORK_DEI:
        nvt_dei_job(s);
        break;
    }
}

/* Apply a list's register writes; a list that loops or faults just ends. */
static void nvt_engine_run_ll(NvtEngineState *s)
{
    uint32_t hi = s->ll_hi_reg ? s->ll_hi_reg : s->ll_reg + 4;
    hwaddr addr = ((hwaddr)((*reg(s, hi) >> s->ll_hi_shift) & 0xFF) << 32) |
                  *reg(s, s->ll_reg);
    uint32_t cmd[2], off;
    int n;

    for (n = 0; n < LL_MAX_CMDS; n++, addr += 8) {
        if (address_space_read(&address_space_memory, addr,
                               MEMTXATTRS_UNSPECIFIED, cmd, sizeof(cmd))) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: link list at 0x%" HWADDR_PRIx
                          " unreadable\n", s->name, addr);
            return;
        }
        cmd[0] = le32_to_cpu(cmd[0]);
        cmd[1] = le32_to_cpu(cmd[1]);
        if (s->trace) {
            qemu_log("%s: job %u ll %08x %08x\n", s->name, s->jobs, cmd[1],
                     cmd[0]);
        }
        if (s->ll_format == 1) {
            switch (cmd[1] >> 24) {
            case 0x01:
                off = (cmd[1] & 0xFFFF) * 4;
                if (off < s->size && off != s->fire_reg &&
                    off != s->sts_reg) {
                    *reg(s, off) = cmd[0];
                    if (off == s->single_reg && (cmd[0] & s->single_mask)) {
                        nvt_engine_job(s);          /* the AGE's CTRL = 1 */
                    }
                }
                continue;
            case 0x06:
                addr = (hwaddr)cmd[0] - 8;
                continue;
            case 0x07:
                continue;
            case 0x00:
                if (!cmd[0]) {
                    return;
                }
                continue;
            default:
                qemu_log_mask(LOG_UNIMP, "%s: link list command "
                              "0x%08x%08x\n", s->name, cmd[1], cmd[0]);
                continue;
            }
        }
        switch (cmd[1] >> 28) {
        case LL_OP_WRITE:
            off = cmd[1] & s->ll_off_mask;
            if (off < s->size && off != s->fire_reg && off != s->sts_reg) {
                *reg(s, off) = cmd[0];
            }
            break;
        case LL_OP_NEXT:
            nvt_engine_job(s);
            if (s->ll_format != 2) {
                addr = (((hwaddr)(cmd[1] & 0xFFFF) << 24) | (cmd[0] >> 8)) - 8;
            }
            break;
        case LL_OP_END:
            if (s->ll_format != 2) {
                nvt_engine_job(s);
            }
            return;
        default:
            if (s->ll_format == 2 && cmd[1] >> 28 == LL_OP_ROT) {
                if (s->work_kind == WORK_OSG) {
                    nvt_osg_rot_pass(s);    /* the OSG's rotation pass */
                }
                break;
            }
            qemu_log_mask(LOG_UNIMP, "%s: link list command 0x%08x%08x\n",
                          s->name, cmd[1], cmd[0]);
            break;
        }
    }
}

/*
 * NA51090's VPE (na51090=on), from the list's final registers, as the
 * model did it before NA51103's layout was known (see the header).
 */
static void nvt_engine_scale_na51090(NvtEngineState *s)
{
    uint32_t sw = *reg(s, 0x010) & 0xFFF, sh = (*reg(s, 0x010) >> 16) & 0xFFF;
    uint32_t cw = *reg(s, 0x01C) >> 16, ch = *reg(s, 0x01C) & 0xFFFF;
    uint32_t ss = *reg(s, 0x800) & 0xFFFF;
    uint32_t fw = *reg(s, 0x50C) & 0xFFF, fh = (*reg(s, 0x50C) >> 16) & 0xFFF;
    uint32_t dw = *reg(s, 0x550) & 0xFFF, dh = *reg(s, 0x508) & 0xFFF;
    hwaddr sy = *reg(s, 0x308), suv = *reg(s, 0x30C);
    uint32_t wx = *reg(s, 0x554) & 0xFFFF, wy = *reg(s, 0x510) & 0xFFFF;
    hwaddr dy = *reg(s, 0x360), duv = *reg(s, 0x364);
    g_autofree uint8_t *src = NULL, *line = NULL;
    uint32_t fmt = (*reg(s, 0x008) >> 10) & 7;
    uint32_t r, x, sw0, ps;

    if (s->na51090) {
        /*
         * NA51090's kdrv_vpe: 14-bit sizes; 0x30C and 0x364 hold bits
         * 35:32 of the addresses, the UVs follow their Ys; the first
         * column's 0x604 has the window's width ([28:16]) and x
         * ([11:0]), 0x510 [12:0] its y.
         */
        sw = *reg(s, 0x010) & 0x3FFF;
        sh = (*reg(s, 0x010) >> 16) & 0x3FFF;
        fw = *reg(s, 0x50C) & 0x3FFF;
        fh = (*reg(s, 0x50C) >> 16) & 0x3FFF;
        dw = (*reg(s, 0x604) >> 16) & 0x1FFF;
        dh = *reg(s, 0x508) & 0x3FFF;
        wx = *reg(s, 0x604) & 0xFFF;
        wy = *reg(s, 0x510) & 0x1FFF;
        sy |= (hwaddr)(suv & 0xF) << 32;
        dy |= (hwaddr)(duv & 0xF) << 32;
        suv = duv = 0;
    }
    ss = ss ? ss : sw;
    sw0 = sw;
    /*
     * NA51090's formats 3 and 6 are the compressed ones (the decoder's
     * reduced copies): nvt-h26xdec stores its stand-in for them, each row
     * resampled to the stride the driver sizes them to, 3/4 of the width.
     */
    ps = 0;
    if (s->na51090 && (fmt == 3 || fmt == 6)) {
        ps = ((((sw + 31) & ~31u) * 3 / 4) + 15) & ~15u;
        ss = ps;
    }
    wx &= ~1;                           /* on a chroma pair */
    if (!dw || !dh || !fw || !fh || !dy || wx + dw > fw || wy + dh > fh) {
        return;
    }
    duv = (duv ? duv : dy + (hwaddr)fw * fh) + (hwaddr)(wy / 2) * fw + wx;
    dy += (hwaddr)wy * fw + wx;
    if (!(*reg(s, 0x008) & 0x1C00)) {
        uint32_t bg = *reg(s, 0x260);

        line = g_malloc(dw + 1);
        memset(line, bg & 0xFF, dw);
        for (r = 0; r < dh; r++) {
            address_space_write(&address_space_memory, dy + (hwaddr)r * fw,
                                MEMTXATTRS_UNSPECIFIED, line, dw);
        }
        for (x = 0; x + 1 < dw; x += 2) {
            line[x] = (bg >> 8) & 0xFF;
            line[x + 1] = (bg >> 16) & 0xFF;
        }
        for (r = 0; r < dh / 2; r++) {
            address_space_write(&address_space_memory, duv + (hwaddr)r * fw,
                                MEMTXATTRS_UNSPECIFIED, line, dw & ~1);
        }
        return;
    }
    if (!sw || !sh || !sy || (!ps && ss < sw) || (ps && sw0 < 2)) {
        return;
    }
    suv = suv ? suv : sy + (hwaddr)ss * sh;
    if (cw && ch && cw <= sw && ch <= sh) {
        sw = cw;
        sh = ch & ~1;
    }
    src = g_malloc((size_t)ss * sh);
    line = g_malloc(dw + 1);

    address_space_read(&address_space_memory, sy, MEMTXATTRS_UNSPECIFIED,
                       src, (size_t)ss * sh);
    for (r = 0; r < dh; r++) {
        const uint8_t *row = src + (size_t)(r * sh / dh) * ss;

        for (x = 0; x < dw; x++) {
            uint32_t sx = x * sw / dw;

            line[x] = row[ps ? sx * ps / sw0 : sx];
        }
        address_space_write(&address_space_memory, dy + (hwaddr)r * fw,
                            MEMTXATTRS_UNSPECIFIED, line, dw);
    }
    address_space_read(&address_space_memory, suv, MEMTXATTRS_UNSPECIFIED,
                       src, (size_t)ss * (sh / 2));
    for (r = 0; r < dh / 2; r++) {
        const uint8_t *row = src + (size_t)(r * (sh / 2) / (dh / 2)) * ss;

        for (x = 0; x < dw / 2; x++) {
            uint32_t sx = x * (sw / 2) / (dw / 2);

            sx = (ps ? sx * (ps / 2) / (sw0 / 2) : sx) * 2;

            line[2 * x] = row[sx];
            line[2 * x + 1] = row[sx + 1];
        }
        address_space_write(&address_space_memory, duv + (hwaddr)r * fw,
                            MEMTXATTRS_UNSPECIFIED, line, dw & ~1);
    }
}

static uint64_t nvt_engine_read(void *opaque, hwaddr offset, unsigned size)
{
    NvtEngineState *s = opaque;
    uint32_t v = *reg(s, offset & ~3);

    if (s->work_kind == WORK_AGE && s->age_irq &&
        ((offset & ~3) == AGE_LL_STS || (offset & ~3) == AGE_STS)) {
        s->age_irq = false;             /* the handler's read takes it */
        nvt_engine_update_irq(s);
    }
    return v;
}

static void nvt_engine_start(NvtEngineState *s)
{
    s->jobs++;
    timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              (int64_t)s->delay_us * SCALE_US);
}

static void nvt_engine_write(void *opaque, hwaddr offset, uint64_t value,
                             unsigned size)
{
    NvtEngineState *s = opaque;
    uint32_t val = value;
    bool list;

    offset &= ~3;
    if (offset == s->sts_reg && s->work_kind != WORK_AGE) {
        *reg(s, offset) &= ~val;
        nvt_engine_update_irq(s);
        return;
    }
    *reg(s, offset) = val;
    if (offset == s->fire_reg && (val & s->fire_mask)) {
        list = s->ll_reg && (val & s->ll_fire_mask);
        if (s->work_kind == WORK_AGE) {
            *reg(s, list ? AGE_LL_STS : AGE_STS) |=
                list ? AGE_LL_BUSY : AGE_STS_BUSY;
        }
        if (nvt_engine_is_async(s)) {
            nvt_engine_work_begin(s);
        }
        if (list) {
            nvt_engine_run_ll(s);
            if (s->ll_active_reg) {
                *reg(s, s->ll_active_reg) = 1;
            }
        } else {
            nvt_engine_job(s);          /* the VPE's CTRL bit 30 */
        }
        if (s->work_kind == WORK_VPE && s->na51090) {
            nvt_engine_scale_na51090(s);
        }
        if (s->collect) {
            nvt_engine_work_submit(s);
        } else {
            nvt_engine_start(s);
        }
    } else if (s->single_mask && offset == s->single_reg &&
               (val & s->single_mask)) {
        if (s->work_kind == WORK_AGE) {
            *reg(s, AGE_STS) |= AGE_STS_BUSY;
        }
        if (s->ll_active_reg) {
            *reg(s, s->ll_active_reg) = 0;
        }
        nvt_engine_job(s);
        nvt_engine_start(s);
    } else if (offset == s->en_reg) {
        nvt_engine_update_irq(s);
    }
}

static const MemoryRegionOps nvt_engine_ops = {
    .read = nvt_engine_read,
    .write = nvt_engine_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void nvt_engine_reset(DeviceState *dev)
{
    NvtEngineState *s = NVT_ENGINE(dev);

    timer_del(s->timer);
    nvt_engine_work_reset(s);
    memset(s->regs, 0, s->size);
    s->age_irq = false;
    s->osg_rot_valid = false;
    qemu_irq_lower(s->irq);
}

static void nvt_engine_realize(DeviceState *dev, Error **errp)
{
    NvtEngineState *s = NVT_ENGINE(dev);
    static const char *const kinds[] = {
        [WORK_VPE] = "vpe", [WORK_SSCA] = "ssca", [WORK_OSG] = "osg",
        [WORK_AGE] = "age", [WORK_VPE321] = "vpe321", [WORK_DEI] = "dei",
    };
    int k;

    if (!s->size || s->size & 3 || s->fire_reg >= s->size ||
        s->sts_reg >= s->size || s->en_reg >= s->size ||
        s->single_reg >= s->size ||
        s->ll_reg + 8 > s->size || s->ll_hi_reg + 4 > s->size ||
        !s->fire_mask || !s->done_bits) {
        error_setg(errp, "nvt-engine: bad register layout");
        return;
    }
    s->work_kind = s->scaler ? WORK_VPE : WORK_NONE;
    if (s->work && *s->work) {
        for (k = WORK_VPE; k < ARRAY_SIZE(kinds); k++) {
            if (!strcmp(s->work, kinds[k])) {
                s->work_kind = k;
                break;
            }
        }
        if (k == ARRAY_SIZE(kinds)) {
            error_setg(errp, "nvt-engine: work=%s: vpe, ssca, osg, age, vpe321 or dei",
                       s->work);
            return;
        }
    }
    if (s->work_kind == WORK_AGE && s->size <= AGE_LL_STS) {
        error_setg(errp, "nvt-engine: work=age needs 0x404");
        return;
    }
    s->regs = g_malloc0(s->size);
    memory_region_init_io(&s->iomem, OBJECT(dev), &nvt_engine_ops, s,
                          s->name ? s->name : TYPE_NVT_ENGINE, s->size);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, nvt_engine_timer, s);
    if (nvt_engine_is_async(s)) {
        qemu_mutex_init(&s->lock);
        qemu_cond_init(&s->wake);
        qemu_cond_init(&s->idle);
        QSIMPLEQ_INIT(&s->todo);
        QSIMPLEQ_INIT(&s->done);
        QSIMPLEQ_INIT(&s->fires);
        s->bh = qemu_bh_new(nvt_engine_work_back, s);
        s->vmse = qemu_add_vm_change_state_handler(nvt_engine_vm_state, s);
        qemu_thread_create(&s->thread, s->name ? s->name : TYPE_NVT_ENGINE,
                           nvt_engine_worker, s, QEMU_THREAD_JOINABLE);
    }
}

static void nvt_engine_unrealize(DeviceState *dev)
{
    NvtEngineState *s = NVT_ENGINE(dev);

    if (s->bh) {
        qemu_mutex_lock(&s->lock);
        s->quit = true;
        qemu_cond_signal(&s->wake);
        qemu_mutex_unlock(&s->lock);
        qemu_thread_join(&s->thread);
        nvt_engine_work_reset(s);
        nvt_engine_work_back(s);        /* frees what came back */
        qemu_del_vm_change_state_handler(s->vmse);
        qemu_bh_delete(s->bh);
        s->bh = NULL;
    }
    timer_free(s->timer);
    g_free(s->regs);
}

static void nvt_engine_init(Object *obj)
{
    NvtEngineState *s = NVT_ENGINE(obj);

    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static const Property nvt_engine_properties[] = {
    DEFINE_PROP_STRING("name", NvtEngineState, name),
    DEFINE_PROP_STRING("work", NvtEngineState, work),
    DEFINE_PROP_UINT32("size", NvtEngineState, size, 0x1000),
    DEFINE_PROP_UINT32("fire-reg", NvtEngineState, fire_reg, 0),
    DEFINE_PROP_UINT32("fire-mask", NvtEngineState, fire_mask, 0),
    DEFINE_PROP_UINT32("single-reg", NvtEngineState, single_reg, 0),
    DEFINE_PROP_UINT32("single-mask", NvtEngineState, single_mask, 0),
    DEFINE_PROP_UINT32("sts-reg", NvtEngineState, sts_reg, 0),
    DEFINE_PROP_UINT32("en-reg", NvtEngineState, en_reg, 0),
    DEFINE_PROP_UINT32("done-bits", NvtEngineState, done_bits, 0),
    DEFINE_PROP_UINT32("delay-us", NvtEngineState, delay_us, 1000),
    DEFINE_PROP_UINT32("ll-reg", NvtEngineState, ll_reg, 0),
    DEFINE_PROP_UINT32("ll-fire-mask", NvtEngineState, ll_fire_mask, 0),
    DEFINE_PROP_UINT32("ll-hi-reg", NvtEngineState, ll_hi_reg, 0),
    DEFINE_PROP_UINT32("ll-off-mask", NvtEngineState, ll_off_mask, 0x1FFC),
    DEFINE_PROP_UINT32("ll-hi-shift", NvtEngineState, ll_hi_shift, 0),
    DEFINE_PROP_UINT32("ll-format", NvtEngineState, ll_format, 0),
    DEFINE_PROP_UINT32("ll-active-reg", NvtEngineState, ll_active_reg, 0),
    DEFINE_PROP_BOOL("trace", NvtEngineState, trace, false),
    DEFINE_PROP_BOOL("scaler", NvtEngineState, scaler, false),
    DEFINE_PROP_BOOL("na51090", NvtEngineState, na51090, false),
    DEFINE_PROP_BOOL("uv-follows", NvtEngineState, uv_follows, false),
    DEFINE_PROP_BOOL("yuv420-nv21", NvtEngineState, nv21, false),
    DEFINE_PROP_BOOL("async", NvtEngineState, async, true),
    DEFINE_PROP_UINT32("threads", NvtEngineState, threads, 4),
};

static const VMStateDescription vmstate_nvt_engine = {
    .name = TYPE_NVT_ENGINE,
    .version_id = 3,
    .minimum_version_id = 1,
    .pre_save = nvt_engine_pre_save,
    .fields = (const VMStateField[]) {
        VMSTATE_VBUFFER_UINT32(regs, NvtEngineState, 1, NULL, size),
        VMSTATE_TIMER_PTR(timer, NvtEngineState),
        VMSTATE_BOOL_V(age_irq, NvtEngineState, 2),
        VMSTATE_BOOL_V(osg_rot_valid, NvtEngineState, 3),
        VMSTATE_END_OF_LIST()
    },
};

static void nvt_engine_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = nvt_engine_realize;
    dc->unrealize = nvt_engine_unrealize;
    device_class_set_legacy_reset(dc, nvt_engine_reset);
    device_class_set_props(dc, nvt_engine_properties);
    dc->vmsd = &vmstate_nvt_engine;
}

static const TypeInfo nvt_engine_info = {
    .name           = TYPE_NVT_ENGINE,
    .parent         = TYPE_SYS_BUS_DEVICE,
    .instance_size  = sizeof(NvtEngineState),
    .instance_init  = nvt_engine_init,
    .class_init     = nvt_engine_class_init,
};

static void nvt_engine_register_types(void)
{
    type_register_static(&nvt_engine_info);
}

type_init(nvt_engine_register_types)
