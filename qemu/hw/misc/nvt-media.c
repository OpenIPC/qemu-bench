/*
 * Novatek NA51089 HDAL media engines: the register blocks the HDAL's
 * kdrv_* modules drive -- video capture (SIE, TGE, CSI, LVDS, sensor PHY),
 * the IPP chain (IFE, DCE, IPE, IME), 2D graphics and ISE, the H.26x and
 * JPEG codecs, the serial interface SIF and the DDR arbiter's protection
 * window.  Audio (EAC, DAI) is nvt-audio.
 *
 * One device type serves them all: an "engine" property picks the
 * engine's entry in the table below, which says how its registers behave
 * beyond plain storage -- reset bits that clear themselves, status the
 * driver polls, the start bit whose work is done at once and raises the
 * engine's interrupt.  The engines that compute -- SIE, IME, graphics,
 * ISE, H.26x, JPEG -- do so in nvt-pixel.c, nvt-gfx.c and nvt-h26x.c; the
 * rest accept their setup and report each job finished, which is what
 * the drivers and the HDAL flows wait for (docs/novatek.md).
 *
 * "trace" logs every access, for working out what an engine's driver
 * expects: -global nvt-media.trace=on, or per instance.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qemu/units.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qapi/error.h"
#include "block/thread-pool.h"
#include "qom/object.h"
#include "system/dma.h"
#include "hw/misc/nvt-ai.h"
#include "hw/misc/nvt-gfx.h"
#include "hw/misc/nvt-md.h"
#include "hw/misc/nvt-ive.h"
#include "hw/misc/nvt-h26x.h"
#include "hw/misc/nvt-pixel.h"
#include "hw/misc/nvt-sce.h"
#include "jpeg-dec.h"

#define TYPE_NVT_MEDIA "nvt-media"
OBJECT_DECLARE_SIMPLE_TYPE(NvtMediaState, NVT_MEDIA)

#define NVT_MEDIA_MAX_IRQS  3

typedef struct NvtMediaEngine NvtMediaEngine;
typedef struct NvtAiWork NvtAiWork;

struct NvtMediaState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq[NVT_MEDIA_MAX_IRQS];
    uint32_t *regs;
    char *engine_name;
    uint32_t size;
    bool h26x_rebuild;          /* nvt-h26x: rebuild encoders at a reference */
    bool venc_fast;             /* nvt-h26x: P pictures filler slices */
    bool sce_standin;           /* nvt-h26x: SCE sources are nvt-sce.h's */
    bool nv21;                  /* jpg68: 4:2:0 chroma pairs Cr first */
    char *picture, *picture_alt;    /* SIE: still scenes, not the pattern */
    uint32_t picture_period;    /* seconds a scene, picture-alt set */
    NvtPixelScene scenes[2];    /* their RGB pictures, loaded in realize */
    uint32_t scene;             /* the one the current frame shows */
    bool trace;
    uint32_t wmask;             /* the byte lanes the current write covers */
    char *ai_dump;              /* AI: a directory to dump jobs and RAM to */
    uint32_t ai_dump_ram;       /* AI: the RAM the dump snapshots */
    const NvtMediaEngine *engine;
    QEMUTimer *timer;           /* frame / job timing, for engines that run */
    uint32_t phase;             /* where in its frame or job the engine is */
    uint32_t ll_addr;           /* IPP: the linked list being worked through */
    uint32_t ll_hi;             /* IPP: its address bits 35:32 (NA51103 CNN) */
    bool ll_update;             /* IPP: the current write is a list's */
    uint32_t frames;            /* SIE: frames captured, for the pattern */
    uint32_t direct_out;        /* direct mode: outputs this frame goes to */
    bool direct_frame;          /* direct mode: had this frame's start */
    NvtMediaState *ipp_src;     /* IME: the IFE whose input it finishes */
    uint8_t jpg_q[128];         /* JPEG: luma / chroma quantisation, zig-zag */
    uint32_t jpg_lut;           /* JPEG: the LUT port's select / address */
    /* JPEG decode: the LUT's symbol (select 8), base index (4), mincode (2) */
    uint32_t jpg_huff[256];
    uint32_t jpg_dbase[16];
    uint32_t jpg_dmin[16];
    /*
     * H.26x: its streams' encoders, host state that is not migrated --
     * after a migration each stream codes filler slices until its next
     * IDR, when a new encoder takes over.
     */
    NvtH26x *h26x;
    /*
     * AI: the job on a worker thread, and -- migrated, so the destination
     * runs it again -- whether one is running, the registers it started
     * with and the list position it reached.
     */
    NvtAiWork *ai_work;
    uint32_t ai_pending;
    uint32_t ive_done;          /* IVE: jobs run, frame ends still to raise */
    uint32_t *ai_regs;
    uint32_t ai_res;
    /* venc: the job a list is at, and where its report goes */
    uint32_t venc_id;
    uint32_t venc_dump_off;
    uint32_t venc_dump_cnt;
    uint32_t venc_dump_dst;
    uint32_t venc_bslen;
    bool venc_coding;
    uint32_t venc_end;          /* the job's end command, read with op 2 */
    uint32_t venc_next;         /* and its next list, 0: none */
    /* jpg68: the bits the driver put through the VLC before a frame */
    uint8_t jpg68_hdr[1024];
    uint32_t jpg68_hdr_bits;
    uint32_t jpg68_skip;        /* decode: header bits skipped through the VLC */
};

/*
 * What an engine does past storage.  'write' sees the new value before it
 * is stored and returns what to store; 'read' may compute a register.
 */
struct NvtMediaEngine {
    const char *name;
    uint64_t (*write)(NvtMediaState *s, hwaddr off, uint64_t val);
    bool (*read)(NvtMediaState *s, hwaddr off, uint64_t *val);
    void (*reset)(NvtMediaState *s);
    void (*timer)(NvtMediaState *s);
    void (*update_irq)(NvtMediaState *s);
    const void *opaque;         /* the engine's own constants */
};

static uint32_t *reg(NvtMediaState *s, hwaddr off)
{
    return &s->regs[off / 4];
}

static void nvt_media_update_irq(NvtMediaState *s)
{
    if (s->engine->update_irq) {
        s->engine->update_irq(s);
    }
}

/*
 * SIE, the sensor interface (kdrv_builtin/sie/sie_reg.h): R0 control --
 * bit 0 reset, bit 1 load (shadow registers take effect; clears itself),
 * bit 2 ACT_EN, the engine capturing, bit 24 DMA channel disable, bit 25
 * DMA channel idle; R8 interrupt enables, RC status (write 1 to clear):
 * VD bit 0, line break points 1..3 bits 1..3, active / crop window start
 * bits 4 / 5, DRAM output 0..5 end bits 7..12, active / crop end bits
 * 16 / 17.  While capturing, a frame comes every 1/30 s in three steps, as
 * the sensor's lines would arrive: VD and the window starts, the break
 * points half way, then the window ends and the DRAM outputs' ends.
 * An output in single mode (RA4 bits 28..30) writes one frame, and its
 * single-enable bit then clears: that is how ctl_sie knows the buffer is
 * complete and hands it on.  Nothing reaches DRAM.
 */
#define SIE_CTRL            0x00
#define SIE_INTE            0x08
#define SIE_INTS            0x0C
#define SIE_CROP_SIZE       0x2C
#define SIE_OUT0_ADDR       0x5C
#define SIE_OUT0_CFG        0x60
#define SIE_DRAM            0xA4
#define SIE_DRAM_SINGLE     (7u << 28)
#define SIE_CTRL_RST        (1u << 0)
#define SIE_CTRL_LOAD       (1u << 1)
#define SIE_CTRL_ACT_EN     (1u << 2)
#define SIE_CTRL_DMA_DIS    (1u << 24)
#define SIE_CTRL_DMA_IDLE   (1u << 25)
#define SIE_INT_START       (0x1u | 0x30)               /* VD, ACT/CRP start */
#define SIE_INT_BP          0xEu                        /* BP1..3 */
#define SIE_INT_END         (0x1F80u | 0x30000)         /* DRAM out, ends */
#define SIE_FRAME_NS        (NANOSECONDS_PER_SECOND / 30)

static void sie_update_irq(NvtMediaState *s)
{
    qemu_set_irq(s->irq[0], !!(*reg(s, SIE_INTS) & *reg(s, SIE_INTE)));
}

static uint64_t sie_write(NvtMediaState *s, hwaddr off, uint64_t val)
{
    uint32_t old = *reg(s, off);

    switch (off) {
    case SIE_CTRL:
        if ((val & SIE_CTRL_ACT_EN) && !(old & SIE_CTRL_ACT_EN)) {
            s->phase = 0;
            timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      SIE_FRAME_NS / 3);
        } else if (!(val & SIE_CTRL_ACT_EN)) {
            timer_del(s->timer);
        }
        return val & ~(SIE_CTRL_RST | SIE_CTRL_LOAD);
    case SIE_INTS:
        val = old & ~(val & s->wmask);
        *reg(s, off) = val;
        sie_update_irq(s);
        return val;
    }
    return val;
}

static bool sie_read(NvtMediaState *s, hwaddr off, uint64_t *val)
{
    if (off == SIE_CTRL) {
        *val |= SIE_CTRL_DMA_IDLE;
        return true;
    }
    return false;
}

static const unsigned raw_bits[4] = { 8, 10, 12, 16 };

/* the SIE's picture= scene for this frame, or NULL for the test pattern */
static const NvtPixelScene *sie_scene(NvtMediaState *s)
{
    return s->scenes[s->scene].rgb ? &s->scenes[s->scene] : NULL;
}

/*
 * The sensor's frame, as the SIE writes it to DRAM output 0: the test
 * pattern (nvt-pixel.c) or the picture= scene at the crop size, packed as
 * OUT0_CFG [17:16] says (8 / 10 / 12 / 16 bits), OUT0_CFG [15:2] bytes a
 * line apart.
 */
static void sie_write_raw(NvtMediaState *s)
{
    uint32_t size = *reg(s, SIE_CROP_SIZE), cfg = *reg(s, SIE_OUT0_CFG);
    uint32_t w = size & 0xFFFF, h = size >> 16, lofs = cfg & 0xFFFC;
    unsigned bits = raw_bits[(cfg >> 16) & 3];
    hwaddr addr = *reg(s, SIE_OUT0_ADDR) & ~3u;
    size_t line = nvt_pixel_packed_size(w, bits);
    const NvtPixelScene *scene = sie_scene(s);
    g_autofree uint16_t *px = NULL;
    g_autofree uint8_t *packed = NULL;
    uint32_t y;

    if (!addr || !w || !h || w > 8192 || h > 8192 || lofs < line) {
        return;
    }
    px = g_new(uint16_t, w);
    packed = g_malloc(line);
    for (y = 0; y < h; y++) {
        if (scene) {
            nvt_pixel_scene_line(scene, px, w, h, y);
        } else {
            nvt_pixel_pattern_line(px, w, h, y, s->frames);
        }
        nvt_pixel_pack(packed, px, w, bits);
        dma_memory_write(&address_space_memory, addr + (hwaddr)y * lofs,
                         packed, line, MEMTXATTRS_UNSPECIFIED);
    }
}

static void ipp_direct_frame(NvtMediaState *sie, bool end);

static void sie_frame(NvtMediaState *s)
{
    static const uint32_t step[3] = {
        SIE_INT_START, SIE_INT_BP, SIE_INT_END,
    };

    if (s->phase == 0) {
        if (s->scenes[1].rgb && s->picture_period) {
            s->scene = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) /
                       (NANOSECONDS_PER_SECOND * s->picture_period) & 1;
        }
        ipp_direct_frame(s, false);
    } else if (s->phase == 2) {
        sie_write_raw(s);
        ipp_direct_frame(s, true);
        s->frames++;
        *reg(s, SIE_DRAM) &= ~SIE_DRAM_SINGLE;
    }
    *reg(s, SIE_INTS) |= step[s->phase];
    s->phase = (s->phase + 1) % 3;
    sie_update_irq(s);
    timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              SIE_FRAME_NS / 3);
}

/*
 * The IPP engines -- IFE, DCE, IPE, IME (kdrv_videoprocess, each
 * engine's eng/include/<engine>_eng_int_reg.h) -- as kdrv_ipp drives
 * them, in linked-list mode.  It writes a list of commands to DRAM, its
 * address to the engine, and fires it (control bit 28).  A command is 64
 * bits, its type in [63:61] (kdrv_ipp_int_util.h KDRV_IPP_LL_CMD):
 *
 *   4 UPD     write [31:0] to register [43:32], bytes [47:44]
 *   2 NXTUPD  go on reading at [39:8]
 *   1 NXTLL   this job is set up; the next list is at [39:8]
 *   0 NULL    the last job is set up; the list ends
 *
 * The updates go through the engine's own registers -- they include its
 * interrupt enables.  Each job is a frame: some 1 ms after the fire (and
 * after each job) the engine has run it and raises frame and job end,
 * and list end with the last.  IME, the graphics engine and ISE do the
 * job's work as it completes (ime_write_yuv, nvt-gfx.c); the others move
 * no pixels.  Status is write 1 to clear; the interrupt is status &
 * enable.
 */
typedef struct {
    hwaddr inte;
    hwaddr ints;
    hwaddr ll_addr;             /* the list's address register */
    uint32_t job_end;           /* status bits a finished job raises */
    uint32_t ll_end;            /* and the list's end */
    uint32_t self_clear;        /* control bits done as soon as written */
    uint32_t trig;              /* control bit of a single, list-less job */
    uint32_t trig_end;          /* and its status */
    uint32_t ll_err;            /* status of a broken list, 0: list end */
    hwaddr ll_base;             /* the base bit-59 updates add, 0: none */
    hwaddr idle;                /* reads with bit 15 set (engine idle) */
    uint32_t idle_bits;         /* the idle bits there, 0: bit 15 */
    hwaddr ll_hi;               /* the list's address bits 35:32, 0: none */
} NvtIppParams;

#define IPP_CTRL            0x00
#define IPP_CTRL_RST        (1u << 0)
#define IPP_CTRL_START      (1u << 1)
#define IPP_CTRL_LOADS      (0xFu << 2)  /* 2..5 */
#define IPP_LL_FIRE         (1u << 28)
#define IME_DEND_CFG        0x58        /* direct mode, below */
#define IME_DEND_STS        0x5C
#define IPP_JOB_NS          (1000 * 1000)
#define IME_PHASE_CHAIN     2           /* a register-started frame runs */

/*
 * IPE fetches its gamma LUTs from DRAM on its own when control [9:8] is
 * written 1 ([11:10] say which of them); the driver waits, untimed, for
 * gamma in end (kdrv_ipe.h KDRV_IPE_INTERRUPT_GAMMA_IN_END).  No LUT is
 * applied here, so the load is over as soon as it is asked for.
 */
#define IPE_CTRL_DMA_IN     (3u << 8)
#define IPE_CTRL_GAMMA_LOAD (1u << 8)
#define IPE_INT_GAMMA_IN_END (1u << 5)

#define IPP_LL_MAX_CMDS     4096
#define IPP_CMD_UPD         4
#define IPP_UPD_BASE        (1ull << 59)    /* AI: value + list base */
#define IPP_UPD_FIRE        (1ull << 60)    /* AI: the job's last update */
#define IPP_CMD_NXTUPD      2
#define IPP_CMD_NXTLL       1
#define IPP_CMD_NULL        0

/*
 * frame start / end and job end; list end; ...  IFE's reset (bit 0) clears
 * itself: ife_clr() polls for that with no timeout.
 */
static const NvtIppParams ipp_ife = { 0x08, 0x0C, 0x50, 0x41, 0x08, 1u << 0 };
static const NvtIppParams ipp_dce = { 0x08, 0x0C, 0x1C, 0x803, 0x100 };
static const NvtIppParams ipp_ipe = { 0x50, 0x54, 0x1C, 0x20A, 0x100 };
static const NvtIppParams ipp_ime = { 0x18, 0x1C, 0x14, 0xA0000008, 0x1 };
/*
 * IFE2, NA51055's second filter engine, DRAM in: control bit 1 runs a job
 * set up in the registers.  Interrupt enables, status and list address
 * are where ISE has them, the status bits IME's (frame end 31, job end 3,
 * list end 0).  No pixels are filtered.  Reset (bit 0) stays as written,
 * unlike IFE's: the driver writes 1, then 0, and polls nothing.
 */
static const NvtIppParams ipp_ife2 = {
    0x08, 0x0C, 0x2C, 1u << 31 | 1u << 3, 0x1, 0, 1u << 1, 1u << 31,
};
/*
 * ISE, the scaling engine (kdrv_gfx2d/kdrv_ise/eng/include/
 * ise_eng_int_reg.h): list address at 0x2C, list end status bit 0, frame
 * end bit 31; control bit 1 runs a single job.
 */
static const NvtIppParams ipp_ise = {
    0x08, 0x0C, 0x2C, 1u << 31, 0x1, 0, 1u << 1, 1u << 31, 1u << 1,
};

/*
 * The 2D graphics engine (kdrv_gfx2d/kdrv_grph: graphic_reg.h, grph_ll.h)
 * takes the same lists: list address at 0xD0; a finished list raises list
 * end (status bit 1).  Control bit 0 runs a single job instead, done in
 * status bit 0.  DMA idle (bit 4) is what an abort ends with -- graph_isr
 * reports it as one -- so neither raises it.  Software reset (bit 1) and
 * list terminate (bit 29) take effect at once.
 */
static const NvtIppParams ipp_grph = {
    0x08, 0x0C, 0xD0, 0x00, 0x02, (1u << 1) | (1u << 29), 1u << 0, 0x01,
    1u << 2,
};

/*
 * The AI engines (kdrv_ai: cnn_reg.h, nue_reg.h, nue2_reg.h), in the
 * "ai" node's order NUE, NUE2, CNN (NA51055: NUE, NUE2, CNN2, CNN1, the
 * two CNNs alike).  Control bit 0 resets, bit 1 runs a
 * job set up in the registers (done: status bit 0), bit 28 fires a list
 * (job end bit 10, list end bit 8, a broken list bit 9).  Lists start at
 * the address register; an update with bit 59 adds the list base
 * register to its value, one with bit 60 is the job's last and fires it.
 * Bit 15 of the DMA-disable register reads idle.
 */
static const NvtIppParams ipp_nue = {
    0x038, 0x03C, 0x024, 1u << 10, 1u << 8, 1u << 0, 1u << 1, 1u << 0,
    1u << 9, 0x1CC, 0x1AC,
};
static const NvtIppParams ipp_nue2 = {
    0x03C, 0x040, 0x014, 1u << 10, 1u << 8, 1u << 0, 1u << 1, 1u << 0,
    1u << 9, 0x09C, 0x098,
};
static const NvtIppParams ipp_cnn = {
    0x008, 0x00C, 0x040, 1u << 10, 1u << 8, 1u << 0, 1u << 1, 1u << 0,
    1u << 9, 0x204, 0x1FC,
};

/*
 * NA51103's engines (its kdrv_ai 01.04's cnn_* / nue_* / nue2_* register
 * accesses; docs/novatek.md, "NA51103 AI engines"): NUE as NA51089's;
 * the CNN's DMA-disable / idle moved to 0x214, idle bit 16; NUE2 the
 * NT98533 generation, idle 0x0F0 bit 31.  Their work: nvt-ai.c's NA51103
 * variants.
 */
static const NvtIppParams ipp_nue_103 = {
    0x038, 0x03C, 0x024, 1u << 10, 1u << 8, 1u << 0, 1u << 1, 1u << 0,
    1u << 9, 0x1CC, 0x1AC,
};
static const NvtIppParams ipp_nue2_103 = {
    0x03C, 0x040, 0x014, 1u << 10, 1u << 8, 1u << 0, 1u << 1, 1u << 0,
    1u << 9, 0x09C, 0x0F0, 1u << 31,
};
static const NvtIppParams ipp_cnn_103 = {
    0x008, 0x00C, 0x040, 1u << 10, 1u << 8, 1u << 0, 1u << 1, 1u << 0,
    1u << 9, 0x204, 0x214, 1u << 16, 0x254,    /* SAILL [3:0] */
};

/*
 * MDBC, motion detection (kdrv_md: mdbc_reg.h): control bit 0 resets --
 * a running job and the status go, the interrupt enables (written before
 * it) stay -- bit 1 runs a frame (done: status bit 0, which
 * kdrv_md waits for with no timeout), bit 28 fires a list (job end bit 7,
 * list end bit 4, a broken list bit 5); status is write 1 to clear.  The
 * work is nvt-md.c's.  Bit 15 of the DMA-disable register reads idle.
 */
static const NvtIppParams ipp_md = {
    0x008, 0x00C, 0x030, 1u << 0 | 1u << 7, 1u << 4, 1u << 0, 1u << 1,
    1u << 0, 1u << 5, 0, 0x110,
};

/*
 * IVE, the intelligent video engine (kdrv_ive: ive_reg.h): control bit 0
 * resets, bit 1 runs a job, bit 28 fires a list (job end bit 10, list
 * end bit 8, a broken list bit 9); frame end is status bit 0, which every
 * sample waits for with no timeout.  kdrv_ive sets bit 1 and never clears
 * it, so a job clears it.  The work is nvt-ive.c's, done as START is
 * written, with the registers the job started with; its frame end comes
 * some 1 ms later, as a silicon job's would, and a second job started
 * meanwhile gets its own, 1 ms after the first.  Bit 31 of 0x68 reads
 * idle.
 */
static const NvtIppParams ipp_ive = {
    0x004, 0x008, 0x060, 1u << 0 | 1u << 10, 1u << 8, 1u << 0, 1u << 1,
    1u << 0, 1u << 9, 0, 0x068,
};

static bool ive_read(NvtMediaState *s, hwaddr off, uint64_t *val)
{
    if (off == 0x068) {
        *val |= 1u << 31;
        return true;
    }
    return false;
}

static bool ai_read(NvtMediaState *s, hwaddr off, uint64_t *val)
{
    const NvtIppParams *p = s->engine->opaque;

    if (off == p->idle) {
        *val |= p->idle_bits ? p->idle_bits : 1u << 15;
        return true;
    }
    return false;
}

static void ipp_update_irq(NvtMediaState *s)
{
    const NvtIppParams *p = s->engine->opaque;

    qemu_set_irq(s->irq[0], !!(*reg(s, p->ints) & *reg(s, p->inte)));
}

static NvtMediaState *ipp_chain_frame(NvtMediaState *s, bool end);

static uint64_t ipp_write(NvtMediaState *s, hwaddr off, uint64_t val)
{
    const NvtIppParams *p = s->engine->opaque;
    /*
     * The control bits a write sets, from the bytes it wrote only. A narrow
     * write carries the register's other bytes along as they read, and a
     * trigger bit some engines keep set after a job would otherwise start
     * that job again.
     */
    uint32_t set = val & s->wmask;

    if (p == &ipp_md && (off == 0x060 || off == 0x074 || off == 0x078)) {
        /* read-only: LUM_DIFF, FRM_ID [19:12], RND [30:16] */
        uint32_t ro = off == 0x060 ? 0x0FFFFFFF :
                      off == 0x074 ? 0x000FF000 : 0x7FFF0000;

        return (val & ~ro) | (*reg(s, off) & ro);
    }
    if (off == IPP_CTRL && p == &ipp_ive && (set & 1)) {
        /* reset: the jobs' frame ends still to come and the status go */
        timer_del(s->timer);
        s->ive_done = 0;
        *reg(s, p->ints) = 0;
        return val & ~(1u | p->trig | IPP_LL_FIRE);
    }
    if (off == IPP_CTRL && p == &ipp_ive && (set & p->trig)) {
        nvt_ive_run(s->regs);
        if (!s->ive_done++) {
            timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      IPP_JOB_NS);
        }
        return val & ~p->trig;
    }
    if (p == &ipp_ive && (off == 0x054 || off == 0x058)) {
        return *reg(s, off);                /* the IRV counters */
    }
    if (off == IPP_CTRL && p == &ipp_md && (set & 1)) {
        /* MDBC reset: the job and its status go, the enables stay */
        timer_del(s->timer);
        *reg(s, p->ints) = 0;
        return val & ~(1u | p->trig | IPP_LL_FIRE);
    }
    if (off == IPP_CTRL && p == &ipp_ipe &&
        (set & IPE_CTRL_DMA_IN) == IPE_CTRL_GAMMA_LOAD) {
        *reg(s, p->ints) |= IPE_INT_GAMMA_IN_END;
    }
    /* a list's START belongs to its job: only the CPU's begins a frame */
    if (off == IPP_CTRL && p == &ipp_dce && !s->ll_update &&
        (set & (IPP_CTRL_START | IPP_CTRL_LOADS | IPP_CTRL_RST |
                IPP_LL_FIRE)) == IPP_CTRL_START) {
        NvtMediaState *ime = ipp_chain_frame(s, false);

        if (ime) {
            ime->phase = IME_PHASE_CHAIN;
            timer_mod(ime->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      IPP_JOB_NS);
        }
    }
    if (off == IPP_CTRL && p == &ipp_ime && !(val & IPP_CTRL_START) &&
        s->phase == IME_PHASE_CHAIN) {
        timer_del(s->timer);            /* stopped: the frame gets no end */
        s->phase = 0;
    }
    if (off == IPP_CTRL) {
        if (set & IPP_LL_FIRE) {
            s->ll_addr = *reg(s, p->ll_addr);
            s->ll_hi = p->ll_hi ? *reg(s, p->ll_hi) & 0xF : 0;
            s->phase = 0;
            timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      IPP_JOB_NS);
        } else if (set & p->trig) {
            s->phase = 1;
            timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      IPP_JOB_NS);
        }
        return val & ~(IPP_LL_FIRE | p->self_clear);
    }
    if (off == p->ints || (p == &ipp_ime && off == IME_DEND_STS)) {
        return *reg(s, off) & ~(val & s->wmask);
    }
    return val;
}

static void nvt_media_write(void *opaque, hwaddr off, uint64_t val,
                            unsigned size);

typedef enum {
    IPP_LL_NEXT,                /* a job set up, another follows */
    IPP_LL_LAST,                /* the last job set up */
    IPP_LL_END,                 /* the list ends with no job left */
    IPP_LL_BROKEN,              /* unreadable, malformed or endless */
} IppLlResult;

/* Apply one list's updates up to the end of its job. */
static IppLlResult ipp_run_job(NvtMediaState *s)
{
    const NvtIppParams *p = s->engine->opaque;
    hwaddr hi = (hwaddr)s->ll_hi << 32, addr = hi | s->ll_addr;
    uint64_t cmd;
    uint32_t off, mask, i, val;
    bool upd = false;
    int n;

    for (n = 0; n < IPP_LL_MAX_CMDS; n++, addr += 8) {
        if (dma_memory_read(&address_space_memory, addr, &cmd, 8,
                            MEMTXATTRS_UNSPECIFIED)) {
            qemu_log_mask(LOG_GUEST_ERROR, "nvt-media %s: linked list at "
                          "0x%" HWADDR_PRIx " unreadable\n",
                          s->engine_name, addr);
            return IPP_LL_BROKEN;
        }
        cmd = le64_to_cpu(cmd);
        switch (cmd >> 61) {
        case IPP_CMD_UPD:
            off = (cmd >> 32) & 0xFFC;
            if (off >= s->size) {
                break;
            }
            for (mask = 0, i = 0; i < 4; i++) {
                if (cmd & (1ull << (44 + i))) {
                    mask |= 0xFFu << (8 * i);
                }
            }
            val = cmd;
            if ((cmd & IPP_UPD_BASE) && p->ll_base) {
                val += *reg(s, p->ll_base);
            }
            s->ll_update = true;
            nvt_media_write(s, off, (*reg(s, off) & ~mask) | (val & mask), 4);
            s->ll_update = false;
            upd = true;
            if ((cmd & IPP_UPD_FIRE) && p->ll_base) {
                s->ll_addr = addr + 8;  /* the job's last: run it, go on */
                s->ll_hi = (addr + 8) >> 32;
                return IPP_LL_NEXT;
            }
            break;
        case IPP_CMD_NXTUPD:
            addr = (hi | ((cmd >> 8) & 0xFFFFFFFF)) - 8;
            break;
        case IPP_CMD_NXTLL:
            s->ll_addr = (cmd >> 8) & 0xFFFFFFFF;
            return IPP_LL_NEXT;
        case IPP_CMD_NULL:
            /* an AI list's jobs end in fired updates: none may be left */
            return upd || !p->ll_base ? IPP_LL_LAST : IPP_LL_END;
        default:
            qemu_log_mask(LOG_GUEST_ERROR, "nvt-media %s: linked list "
                          "command 0x%016" PRIx64 "\n", s->engine_name, cmd);
            return IPP_LL_BROKEN;
        }
    }
    qemu_log_mask(LOG_GUEST_ERROR, "nvt-media %s: linked list without an "
                  "end\n", s->engine_name);
    return IPP_LL_BROKEN;
}

/*
 * IME's output paths 1..3 (ime_eng_int_reg.h): enable bits 2..4 of
 * function control 0 (0x04), then per path the output size, the Y / UV
 * line offsets and the Y / UV addresses.
 */
static const struct {
    hwaddr size, ylofs, uvlofs, ya, uva;
} ime_path[3] = {
    { 0x084, 0x08C, 0x090, 0x094, 0x098 },
    { 0x10C, 0x114, 0x118, 0x11C, 0x120 },
    { 0x18C, 0x194, 0x198, 0x19C, 0x1A0 },
};

#define IME_FUNC0           0x04

/*
 * One path: the Bayer frame as YUV 4:2:0 semi-planar at its size.  Line
 * offsets shorter than the width mean a compressed output (NVX2: 1920
 * bytes for 2560 pixels), written as the nvt-sce.h stand-in the H.26x
 * encoder reads such a source as.  Both planes are compressed or neither:
 * NT98528's driver has one enable for path 1 (function control 0 bit 26).
 * NA51089's is not known to be that bit, so the line offsets decide.
 */
static void ime_write_path(NvtMediaState *s, int n, const uint16_t *bayer,
                           uint32_t iw, uint32_t ih)
{
    uint32_t osz = *reg(s, ime_path[n].size), ow = osz & 0xFFFF;
    uint32_t oh = osz >> 16, cw, y;
    uint32_t ylofs = *reg(s, ime_path[n].ylofs) & 0xFFFFC;
    uint32_t uvlofs = *reg(s, ime_path[n].uvlofs) & 0xFFFFC;
    hwaddr ya = *reg(s, ime_path[n].ya) & ~3u;
    hwaddr uva = *reg(s, ime_path[n].uva) & ~3u;
    bool sce = ylofs < ow && uvlofs < ow;
    uint32_t len = sce ? nvt_sce_line(ow) : ow;
    g_autofree uint8_t *yp = NULL, *uvp = NULL, *pk = NULL;

    if (!ya || !uva || ow < 2 || oh < 2 || ow > 8192 || oh > 8192 ||
        ylofs < len || uvlofs < len) {
        return;
    }
    pk = sce ? g_malloc0(len) : NULL;
    /* chroma for odd sizes rounds up; only the guest's extent goes back */
    cw = (ow + 1) & ~1u;
    yp = g_malloc0((size_t)ow * oh);
    uvp = g_malloc0((size_t)cw * ((oh + 1) / 2));
    nvt_pixel_bayer_to_nv12(bayer, iw, iw, ih, yp, ow, uvp, cw, ow, oh);
    for (y = 0; y < oh; y++) {
        const uint8_t *row = yp + (size_t)y * ow;

        if (sce) {
            nvt_sce_pack(row, ow, pk, false);
            row = pk;
        }
        dma_memory_write(&address_space_memory, ya + (hwaddr)y * ylofs,
                         row, len, MEMTXATTRS_UNSPECIFIED);
    }
    for (y = 0; y < oh / 2; y++) {
        const uint8_t *row = uvp + (size_t)y * cw;

        if (sce) {
            nvt_sce_pack(row, ow, pk, true);
            row = pk;
        }
        dma_memory_write(&address_space_memory, uva + (hwaddr)y * uvlofs,
                         row, len, MEMTXATTRS_UNSPECIFIED);
    }
}

/*
 * The IPP chain's pixels, done when IME finishes a frame: the RAW frame
 * at IFE's input size (0x20) becomes YUV at each enabled IME output
 * path, demosaiced 2x2, BT.601, scaled to the path's size.  DCE's and
 * IPE's corrections are not applied.  In linked-list mode the frame is
 * the one IFE was pointed at in DRAM (input address 0x30, line offset
 * 0x34, sample depth CTRL1 [6:5]).  Lines shorter than the packed samples
 * mean compressed RAW, whose coding is not known and which the SIE does
 * not write: the test pattern stands in for it.  In direct mode (sie !=
 * NULL) it is the sensor's, which never reaches DRAM: the SIE's pattern
 * for this frame, and only the paths the frame was given a buffer for
 * (direct_out bits 6..8, below) are written.
 */
static void ime_write_yuv(NvtMediaState *s, NvtMediaState *sie)
{
    NvtMediaState *ife = s->ipp_src;
    uint32_t isz, iw, ih, ilofs, y, func = *reg(s, IME_FUNC0);
    unsigned bits;
    hwaddr in;
    g_autofree uint16_t *bayer = NULL;
    g_autofree uint8_t *packed = NULL;
    size_t line;
    int n;

    if (sie) {
        func &= (s->direct_out >> 6 & 7) << 2;
    }
    if (!ife || !(func & (7u << 2))) {
        return;
    }
    isz = *reg(ife, 0x20);
    iw = isz & 0xFFFF;
    ih = isz >> 16;
    if (iw < 2 || ih < 2 || iw > 8192 || ih > 8192) {
        return;
    }
    bayer = g_new(uint16_t, (size_t)iw * ih);
    if (sie) {
        const NvtPixelScene *scene = sie_scene(sie);

        for (y = 0; y < ih; y++) {
            if (scene) {
                nvt_pixel_scene_line(scene, bayer + (size_t)y * iw, iw, ih, y);
            } else {
                nvt_pixel_pattern_line(bayer + (size_t)y * iw, iw, ih, y,
                                       sie->frames);
            }
        }
    } else {
        ilofs = *reg(ife, 0x34) & 0xFFFC;
        bits = raw_bits[(*reg(ife, 0x04) >> 5) & 3];
        in = *reg(ife, 0x30) & ~3u;
        line = nvt_pixel_packed_size(iw, bits);
        if (!in) {
            return;
        }
        packed = g_malloc(line);
        for (y = 0; y < ih; y++) {
            if (ilofs < line) {
                nvt_pixel_pattern_line(bayer + (size_t)y * iw, iw, ih, y,
                                       s->frames);
                continue;
            }
            dma_memory_read(&address_space_memory, in + (hwaddr)y * ilofs,
                            packed, line, MEMTXATTRS_UNSPECIFIED);
            nvt_pixel_unpack(bayer + (size_t)y * iw, packed, iw, bits);
        }
    }
    for (n = 0; n < 3; n++) {
        if (func & (1u << (2 + n))) {
            ime_write_path(s, n, bayer, iw, ih);
        }
    }
}

/*
 * Direct mode (kdrv_ipp's "direct func", what a vdocap bound straight to
 * a vdoprc gets): the sensor's lines go from the SIE through IFE, DCE,
 * IPE and IME without a stop in DRAM, so the chain runs at the sensor's
 * pace and there are no jobs or lists.  kdrv_ipp sets each engine up
 * through its registers, picks the mode (IFE / DCE / IPE mode field 2,
 * IME's source bit clear) and sets START (control bit 1), which stays
 * set; from then on each SIE frame is a frame of theirs, and they
 * report it: DCE, IPE and IME a frame start, all four a frame end, where
 * IME has written its outputs.  The chain is direct only while IFE is:
 * a list-driven chain can leave IME started with its source bit clear,
 * and the SIE's frames must not reach it then.  The load bits (2..5)
 * take effect as they are written and read back as written: the
 * registers have no shadow here, so a setup written during one frame is
 * the next frame end's.
 *
 * The DRAM outputs are in single mode (the single-output register's mode
 * bit): kdrv_ipp sets an output's single-enable bit when it has a buffer
 * for the coming frame, and the engine takes the bits at the frame's
 * start and clears them.  ctl_ipp_direct_get_single_out() reads IME's
 * back after the start and drops the frame while any is still set
 * ("single out not load").  DCE's and IPE's are taken the same way,
 * though only IME's outputs are written.
 *
 * IME also says which frames' outputs reached DRAM: kdrv_ipp gives each
 * frame a number, WBIT (0x58 [8:4], with bit 0 the enable), and reads
 * the DRAM-end status (0x5C, write 1 to clear) for that bit once the
 * frame has ended.
 */
typedef struct {
    const char *name;
    hwaddr mode;                /* the register with the mode field */
    uint32_t mode_mask, mode_direct;
    uint32_t frm_start, frm_end;
    hwaddr single;              /* the single-output register, 0: none */
    uint32_t single_mask, single_mode;
} NvtIppDirect;

static const NvtIppDirect ipp_direct[] = {
    { "ife", 0x04, 3, 2, 0,        1u << 0 },
    { "dce", 0x04, 3, 2, 1u << 0,  1u << 1,  0x18, 0x003, 1u << 4 },
    { "ipe", 0x04, 3, 2, 1u << 3,  1u << 1,  0x0C, 0x00F, 1u << 4 },
    { "ime", 0x04, 1, 0, 1u << 29, 1u << 31, 0x0C, 0x7FF, 1u << 31 },
};

/* The engine d names when it is started and in direct mode, else NULL. */
static NvtMediaState *ipp_direct_engine(Object *board, const NvtIppDirect *d)
{
    Object *obj = object_resolve_path_component(board, d->name);
    NvtMediaState *e = obj ? NVT_MEDIA(obj) : NULL;

    if (!e || !(*reg(e, IPP_CTRL) & IPP_CTRL_START) ||
        (*reg(e, d->mode) & d->mode_mask) != d->mode_direct) {
        return NULL;
    }
    return e;
}

/*
 * The third way kdrv_ipp runs the chain: IFE takes a frame from DRAM (mode
 * 1) and hands it down, and for every frame each engine gets its load bits
 * and then START written to its control register -- no list, no SIE.  The
 * driver starts DCE last, so its START begins the frame: all engines
 * report the start at once and the end, with IME's outputs written, some
 * 1 ms later (on IME's timer).  The driver clears the load bits as it
 * sets START, while its load writes carry the old START along, which is
 * how the two differ.  An engine with a list still to run is list-driven,
 * and no frame starts over it.
 *
 * Unlike in direct mode, IME's single-output enables stay and its DRAM-end
 * status is not set: NT98528's kdf_ipp reads the enables back in its direct
 * path only, and its IME driver does not use the DRAM-end registers.
 *
 * s is the engine that starts (DCE) or ends (IME) the frame.  Returns IME,
 * or NULL when the chain is not set up this way.
 */
static NvtMediaState *ipp_chain_frame(NvtMediaState *s, bool end)
{
    Object *board = OBJECT(s)->parent;
    NvtMediaState *e[ARRAY_SIZE(ipp_direct)], *ime;
    int i;

    for (i = 0; i < ARRAY_SIZE(ipp_direct); i++) {
        Object *obj = object_resolve_path_component(board, ipp_direct[i].name);

        e[i] = obj ? NVT_MEDIA(obj) : NULL;
        /* s's own START is only being written at the frame's start */
        if (!e[i] || (e[i] != s && !(*reg(e[i], IPP_CTRL) & IPP_CTRL_START))) {
            return NULL;
        }
        if (!end && !e[i]->phase && timer_pending(e[i]->timer)) {
            return NULL;                    /* a list is queued */
        }
    }
    ime = e[ARRAY_SIZE(ipp_direct) - 1];
    if ((*reg(e[0], 0x04) & 3) != 1 || (*reg(ime, IME_FUNC0) & 1)) {
        return NULL;            /* IFE not from DRAM to DCE, or IME from DRAM */
    }
    if (end) {
        ime_write_yuv(ime, NULL);
        ime->frames++;
    }
    for (i = 0; i < ARRAY_SIZE(ipp_direct); i++) {
        const NvtIppParams *p = e[i]->engine->opaque;

        *reg(e[i], p->ints) |= end ? ipp_direct[i].frm_end :
                                     ipp_direct[i].frm_start;
        ipp_update_irq(e[i]);
    }
    return ime;
}

static void ipp_direct_frame(NvtMediaState *sie, bool end)
{
    Object *board = OBJECT(sie)->parent;
    int i;

    if (strcmp(sie->engine_name, "sie")) {
        return;                 /* SIE 1 feeds the chain */
    }
    if (!ipp_direct_engine(board, &ipp_direct[0])) {
        return;                 /* IFE is not in direct mode */
    }
    for (i = 0; i < ARRAY_SIZE(ipp_direct); i++) {
        const NvtIppDirect *d = &ipp_direct[i];
        NvtMediaState *e = ipp_direct_engine(board, d);
        const NvtIppParams *p;

        if (!end) {
            /*
             * Whether an engine takes part is settled at the frame's start:
             * one switched into direct mode during a frame gets no end for
             * it, nor IME's outputs from a latch set for an earlier frame.
             */
            Object *obj = object_resolve_path_component(board, d->name);

            if (obj) {
                NVT_MEDIA(obj)->direct_frame = e != NULL;
            }
        }
        if (!e || (end && !e->direct_frame)) {
            continue;
        }
        if (end) {
            e->direct_frame = false;
        }
        p = e->engine->opaque;
        if (!end && d->single) {
            e->direct_out = d->single_mask;
            if (*reg(e, d->single) & d->single_mode) {
                e->direct_out &= *reg(e, d->single);
                *reg(e, d->single) &= ~d->single_mask;
            }
            if (p == &ipp_ime) {
                /* the frame's WBIT, above the outputs' eleven bits */
                e->direct_out |= (*reg(e, IME_DEND_CFG) & 0x1F1) << 16;
            }
        }
        if (end && p == &ipp_ime) {
            ime_write_yuv(e, sie);
            /* DRAM end only for a frame some output was written for */
            if ((e->direct_out & (1u << 16)) && (e->direct_out & 0x7FF)) {
                *reg(e, IME_DEND_STS) |= 1u << (e->direct_out >> 20 & 0x1F);
            }
        }
        *reg(e, p->ints) |= end ? d->frm_end : d->frm_start;
        ipp_update_irq(e);
    }
}


/* A job is set up: the engines that compute do its work. */
/*
 * A debugging aid for the AI engines (-global nvt-media.ai-dump=DIR):
 * each job's registers, in the order the jobs run, appended to DIR/jobs.bin
 * as records of "AIJB", the engine (0 NUE, 1 NUE2, 2 CNN), a sequence
 * number and the register count, then the registers, all 32-bit LE; and
 * snapshots of the guest's RAM at the first CNN job, DIR/ram.bin, at the
 * first NUE job, DIR/ram-nue.bin, and at each NUE softmax, DIR/ram-smN.bin
 * (N its sequence number).
 */
static void ai_dump_job(NvtMediaState *s, uint32_t engine)
{
    static uint32_t next_seq;
    static bool ram_done[3];
    uint32_t seq = next_seq++;
    g_autofree char *path = g_build_filename(s->ai_dump, "jobs.bin", NULL);
    uint32_t hdr[4] = {
        cpu_to_le32(0x424a4941), cpu_to_le32(engine), cpu_to_le32(seq),
        cpu_to_le32(s->size / 4),
    };
    FILE *f;
    uint32_t i, v;

    bool softmax = engine == 0 && (s->regs[1] & 7) == 6;

    if ((engine != 1 && !ram_done[engine]) || softmax) {
        g_autofree char *name = softmax ? g_strdup_printf("ram-sm%u.bin", seq) :
                                g_strdup(engine ? "ram.bin" : "ram-nue.bin");
        g_autofree char *rp = g_build_filename(s->ai_dump, name, NULL);
        g_autofree uint8_t *ram = g_malloc(s->ai_dump_ram);

        ram_done[engine] = true;
        dma_memory_read(&address_space_memory, 0, ram, s->ai_dump_ram,
                        MEMTXATTRS_UNSPECIFIED);
        if (!g_file_set_contents(rp, (const char *)ram, s->ai_dump_ram,
                                 NULL)) {
            qemu_log_mask(LOG_GUEST_ERROR, "nvt-media: cannot write %s\n", rp);
        }
    }
    f = fopen(path, "ab");
    if (!f) {
        qemu_log_mask(LOG_GUEST_ERROR, "nvt-media: cannot write %s\n", path);
        return;
    }
    fwrite(hdr, sizeof(hdr), 1, f);
    for (i = 0; i < s->size / 4; i++) {
        v = cpu_to_le32(s->regs[i]);
        fwrite(&v, 4, 1, f);
    }
    fclose(f);
}

static void ipp_job_work(NvtMediaState *s)
{
    if (s->engine->opaque == &ipp_ime) {
        ime_write_yuv(s, NULL);
    } else if (s->engine->opaque == &ipp_grph) {
        nvt_gfx_grph_run(s->regs);
    } else if (s->engine->opaque == &ipp_ise) {
        nvt_gfx_ise_run(s->regs);
    } else if (s->engine->opaque == &ipp_md) {
        nvt_md_run(s->regs);
    } else if (s->engine->opaque == &ipp_ive) {
        nvt_ive_run(s->regs);
    }
}

/* a job's done: a single job's trigger bit drops, a list goes on */
static void ipp_job_finish(NvtMediaState *s, bool single, IppLlResult res)
{
    const NvtIppParams *p = s->engine->opaque;

    if (single) {
        *reg(s, IPP_CTRL) &= ~p->trig;
        *reg(s, p->ints) |= p->trig_end;
        ipp_update_irq(s);
        return;
    }
    *reg(s, p->ints) |= p->job_end | (res == IPP_LL_NEXT ? 0 : p->ll_end);
    ipp_update_irq(s);
    if (res == IPP_LL_NEXT) {
        timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  IPP_JOB_NS);
    }
}

/*
 * The AI engines' jobs take up to a few hundred milliseconds of host time
 * (a CNN layer), so they run on a worker thread with a copy of the
 * registers.  The work logs its writes; the job is done, and its writes
 * land, when the work comes back to the main loop.  A reset or a load
 * detaches the work, which then comes back to nothing.
 */
typedef void NvtAiRun(const uint32_t *regs, NvtAiWrites *w);

struct NvtAiWork {
    NvtMediaState *s;           /* NULL once detached */
    NvtAiRun *run;
    NvtAiWrites *wl;
    bool single;
    IppLlResult res;
    uint32_t regs[];
};

static NvtAiRun *ai_engine_run(NvtMediaState *s)
{
    if (s->engine->opaque == &ipp_nue || s->engine->opaque == &ipp_nue_103) {
        return nvt_ai_nue_run;
    } else if (s->engine->opaque == &ipp_nue2) {
        return nvt_ai_nue2_run;
    } else if (s->engine->opaque == &ipp_cnn) {
        return nvt_ai_cnn_run;
    } else if (s->engine->opaque == &ipp_nue2_103) {
        return nvt_ai_nue2_run_na51103;
    } else if (s->engine->opaque == &ipp_cnn_103) {
        return nvt_ai_cnn_run_na51103;
    }
    return NULL;
}

static int ai_work_run(void *opaque)
{
    NvtAiWork *wk = opaque;

    wk->run(wk->regs, wk->wl);
    return 0;
}

static void ai_work_done(void *opaque, int ret)
{
    NvtAiWork *wk = opaque;
    NvtMediaState *s = wk->s;

    if (s) {
        s->ai_work = NULL;
        s->ai_pending = 0;
        nvt_ai_writes_commit(wk->wl);
        ipp_job_finish(s, wk->single, wk->res);
    }
    nvt_ai_writes_free(wk->wl);
    g_free(wk);
}

static void ai_job_detach(NvtMediaState *s)
{
    if (s->ai_work) {
        s->ai_work->s = NULL;
        s->ai_work = NULL;
    }
}

/* the engine's number in an ai-dump: 0 NUE, 1 NUE2, 2 CNN */
static uint32_t wk_engine_index(NvtMediaState *s)
{
    const void *p = s->engine->opaque;

    return p == &ipp_nue || p == &ipp_nue_103 ? 0 :
           p == &ipp_nue2 || p == &ipp_nue2_103 ? 1 : 2;
}

/* the job the registers in ai_regs describe */
static void ai_job_start(NvtMediaState *s, bool single, IppLlResult res)
{
    NvtAiWork *wk = g_malloc0(sizeof(*wk) + s->size);

    if (s->ai_dump) {
        ai_dump_job(s, wk_engine_index(s));
    }
    wk->s = s;
    wk->run = ai_engine_run(s);
    wk->wl = nvt_ai_writes_new();
    wk->single = single;
    wk->res = res;
    memcpy(wk->regs, s->ai_regs, s->size);
    s->ai_work = wk;
    s->ai_pending = 1;
    s->ai_res = res;
    thread_pool_submit_aio(ai_work_run, wk, ai_work_done, wk);
}

static void ipp_job_done(NvtMediaState *s)
{
    const NvtIppParams *p = s->engine->opaque;
    bool ai = ai_engine_run(s);
    IppLlResult res;

    if (p == &ipp_ime && s->phase == IME_PHASE_CHAIN) {
        s->phase = 0;
        ipp_chain_frame(s, true);
        return;
    }
    if (p == &ipp_ive && s->ive_done) {
        /* a job already run: its frame end, then the next one's */
        *reg(s, p->ints) |= p->trig_end;
        ipp_update_irq(s);
        if (--s->ive_done) {
            timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      IPP_JOB_NS);
        }
        return;
    }

    if (ai && s->ai_work) {
        /* started again while a job is on the worker: once it is back */
        timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  IPP_JOB_NS);
        return;
    }
    if (s->phase) {
        /* a single job: its trigger bit drops when it is done */
        if (ai) {
            memcpy(s->ai_regs, s->regs, s->size);
            ai_job_start(s, true, IPP_LL_LAST);
            return;
        }
        ipp_job_work(s);
        ipp_job_finish(s, true, IPP_LL_LAST);
        return;
    }
    res = ipp_run_job(s);
    if (res == IPP_LL_BROKEN) {
        /* no work done; the list error, where the engine has one */
        *reg(s, p->ints) |= p->ll_err ? p->ll_err : p->job_end | p->ll_end;
        ipp_update_irq(s);
        return;
    }
    if (res == IPP_LL_END) {
        *reg(s, p->ints) |= p->ll_end;
        ipp_update_irq(s);
        return;
    }
    if (ai) {
        memcpy(s->ai_regs, s->regs, s->size);
        ai_job_start(s, false, res);
        return;
    }
    ipp_job_work(s);
    ipp_job_finish(s, false, res);
}

/*
 * The H.26x codec (kdrv_videocodec/vpu/inc/h26x_reg.h, h26x.h): CTRL at
 * 0x000 -- bit 4 software reset, bit 8 start, bit 12 busy, bit 27 DMA
 * channel disable -- INT_FLAG at 0x004 (write 1 to clear), INT_EN at
 * 0x01C.  Flags: picture finish bit 0, bitstream DMA bit 4, error bit 8,
 * bitstream buffer full bit 12, reset finish bit 28, DMA channel disable
 * finish bit 30.  The interrupt is INT_FLAG & INT_EN.
 */
#define H26X_CTRL           0x000
#define H26X_INT_FLAG       0x004
#define H26X_INT_EN         0x01C
#define H26X_CTRL_SWRST     (1u << 4)
#define H26X_CTRL_START     (1u << 8)
#define H26X_CTRL_DMA_DIS   (1u << 27)
#define H26X_INT_FINISH     (1u << 0)
#define H26X_INT_BSOUT_FULL (1u << 12)
#define H26X_INT_SWRST      (1u << 28)
#define H26X_INT_DMA_DIS    (1u << 30)

static void h26x_update_irq(NvtMediaState *s)
{
    qemu_set_irq(s->irq[0],
                 !!(*reg(s, H26X_INT_FLAG) & *reg(s, H26X_INT_EN)));
}

static uint64_t h26x_write(NvtMediaState *s, hwaddr off, uint64_t val)
{
    switch (off) {
    case H26X_CTRL:
        if (val & H26X_CTRL_SWRST) {
            *reg(s, H26X_INT_FLAG) |= H26X_INT_SWRST;
        }
        if ((val & H26X_CTRL_DMA_DIS) &&
            !(*reg(s, off) & H26X_CTRL_DMA_DIS)) {
            *reg(s, H26X_INT_FLAG) |= H26X_INT_DMA_DIS;
        }
        if (val & H26X_CTRL_START) {
            timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      IPP_JOB_NS);
        }
        return val & ~(H26X_CTRL_SWRST | H26X_CTRL_START);
    case H26X_INT_FLAG:
        return *reg(s, off) & ~(val & s->wmask);
    }
    return val;
}

#define H26X_REPORT         0x250   /* CHK_REPORT[], H26XREPORT order */
#define H26X_RPT_BS_LEN     6
#define H26X_RPT_RRC_BITS   10
#define H26X_RPT_QP_SUM     19

/*
 * A picture (nvt-h26x.c): coded for real when an encoder can match the
 * driver's stream, in a worker thread, else a filler slice at once.  The
 * report gives its length and QP; a picture the bitstream buffer cannot
 * take raises buffer full instead of finish.
 */
static void h26x_finish(void *opaque, const NvtH26xResult *r)
{
    NvtMediaState *s = opaque;

    *reg(s, H26X_REPORT + 4 * H26X_RPT_BS_LEN) = r->len;
    *reg(s, H26X_REPORT + 4 * H26X_RPT_RRC_BITS) = r->len * 8;
    *reg(s, H26X_REPORT + 4 * H26X_RPT_QP_SUM) = r->qp_sum;
    *reg(s, H26X_INT_FLAG) |= r->full ? H26X_INT_BSOUT_FULL : H26X_INT_FINISH;
    h26x_update_irq(s);
}

static void h26x_done(NvtMediaState *s)
{
    nvt_h26x_encode(s->h26x, s->regs, h26x_finish, s);
}

static void h26x_reset(NvtMediaState *s)
{
    nvt_h26x_reset(s->h26x);
}

/*
 * NA51103 / NA51090's H.26x encoder (kdrv_venc.ko, as decompiled): a later
 * revision of the engine above.  Its picture registers are the same --
 * the driver's image of them goes in at 0x020 (h26x_setEncDirectRegSet,
 * h26xEnc_wrapLLCmd), so source, reconstruction, bitstream, NAL list,
 * FUNC_CFG and size sit where nvt-h26x.c reads them -- but the rest moved:
 *
 *   0x000 CTRL     bit 4 software reset, bit 8 start, bit 12 busy
 *   0x004 INT      picture finish bit 0, buffer full bit 12, reset done
 *                  bit 28; write 1 to clear
 *   0x010 / 0x014  the link list's address, [7:0] its job count
 *   0x018          [15:0] the job the engine is at
 *   0x020 INT_EN   the image's first word
 *   0xD00 / 0xD08  debug select [15:8], and with 0 there the bitstream
 *                  pointer: the length coded plus the DRAM burst (128
 *                  bytes with CTRL bit 16, else 256), h26xEnc_getBsLen
 *   0xD14          the report, NA51089's H26XREPORT order (length at +0x18)
 *
 * The driver runs it from link lists by default (h26x_enc_link_list 1, up
 * to two jobs a list).  A command word is op [31:28], job id [27:20],
 * register offset / 4 [19:8], count [7:0]:
 *   0  a job starts
 *   1  the next count words go to the registers from the offset
 *   2  the count registers from the offset go to the address in the next
 *      word -- the report, after the picture
 *   F  the job ends; the next word is the next job's list, or 0
 * A picture is coded at its job's op 2 (or op F without one); after the
 * last job (or a full buffer) INT is raised.  Without a list (0x010 0) a
 * start codes the registers as written.
 *
 * The vendor driver puts a job's report over the end of its own list: the
 * op 2 word, its address and the F command and its next list are report
 * words 4..7 (the report address is the op 2 word's minus 0x10).  The
 * engine has them by then; the model reads the commands after an op 2
 * through the F and its next word before the report goes out, and ends
 * the job with those.  Read afterwards, the report's length made a job
 * start and the walk went on through other lists, coding their stale jobs
 * over their reports ("bitstream overflow: size -267386880").
 */
#define VENC_LL_ADDR        0x010
#define VENC_LL_JOBS        0x014
#define VENC_CUR_JOB        0x018
#define VENC_INT_EN         0x020
#define VENC_DBG_SEL        0xD00
#define VENC_DBG2           0xD08
#define VENC_REPORT         0xD14
#define VENC_LL_MAX         4096            /* commands a list may take */

static void venc_update_irq(NvtMediaState *s)
{
    qemu_set_irq(s->irq[0],
                 !!(*reg(s, H26X_INT_FLAG) & *reg(s, VENC_INT_EN)));
}

static uint32_t venc_ld(uint32_t addr)
{
    uint32_t v = 0;

    dma_memory_read(&address_space_memory, addr, &v, 4,
                    MEMTXATTRS_UNSPECIFIED);
    return le32_to_cpu(v);
}

static void venc_code(NvtMediaState *s);

/* a job's F: the next job's list if the count has one */
static void venc_job_end(NvtMediaState *s, uint32_t next)
{
    *reg(s, VENC_CUR_JOB) = s->venc_id;
    s->ll_addr = s->phase > 1 ? next : 0;
    s->phase = s->phase ? s->phase - 1 : 0;
}

/* at a job's op 2: its end command and next list, before the report */
static void venc_fetch_end(NvtMediaState *s)
{
    s->venc_end = venc_ld(s->ll_addr);
    s->venc_next = s->venc_end >> 28 == 0xF ? venc_ld(s->ll_addr + 4) : 0;
}

/*
 * Work through the list from ll_addr until a picture is to be coded (it
 * goes on from venc_finish) or the list ends.
 */
static void venc_run(NvtMediaState *s)
{
    int n;

    for (n = 0; n < VENC_LL_MAX && s->ll_addr; n++) {
        uint32_t cmd = venc_ld(s->ll_addr);
        uint32_t off = ((cmd >> 8) & 0xFFF) * 4, cnt = cmd & 0xFF, i;

        switch (cmd >> 28) {
        case 0x0:
            s->venc_id = (cmd >> 20) & 0xFF;
            s->venc_dump_cnt = 0;
            s->venc_coding = false;
            s->ll_addr += 4;
            break;
        case 0x1:
            for (i = 0; i < cnt; i++) {
                uint32_t o = off + 4 * i;

                if (o >= 0x020 && o < s->size) {
                    *reg(s, o) = venc_ld(s->ll_addr + 4 + 4 * i);
                }
            }
            s->ll_addr += 4 + 4 * cnt;
            break;
        case 0x2:
            s->venc_dump_off = off;
            s->venc_dump_cnt = cnt;
            s->venc_dump_dst = venc_ld(s->ll_addr + 4);
            s->ll_addr += 8;
            if (!s->venc_coding) {
                venc_fetch_end(s);
                venc_code(s);
                return;
            }
            break;
        case 0xF:
            if (!s->venc_coding) {
                venc_code(s);
                return;
            }
            venc_job_end(s, venc_ld(s->ll_addr + 4));
            break;
        default:
            qemu_log_mask(LOG_GUEST_ERROR, "nvt-media venc: list command "
                          "0x%08x at 0x%x\n", cmd, s->ll_addr);
            s->ll_addr = 0;
            break;
        }
    }
    s->ll_addr = 0;
    *reg(s, H26X_INT_FLAG) |= H26X_INT_FINISH;
    venc_update_irq(s);
}

static void venc_finish(void *opaque, const NvtH26xResult *r)
{
    NvtMediaState *s = opaque;
    uint32_t i;

    *reg(s, VENC_REPORT + 4 * H26X_RPT_BS_LEN) = r->len;
    *reg(s, VENC_REPORT + 4 * H26X_RPT_RRC_BITS) = r->len * 8;
    *reg(s, VENC_REPORT + 4 * H26X_RPT_QP_SUM) = r->qp_sum;
    s->venc_bslen = r->len;
    if (r->full) {
        s->ll_addr = 0;
        *reg(s, H26X_INT_FLAG) |= H26X_INT_BSOUT_FULL;
        venc_update_irq(s);
        return;
    }
    if (!s->ll_addr) {                  /* direct */
        *reg(s, H26X_INT_FLAG) |= H26X_INT_FINISH;
        venc_update_irq(s);
        return;
    }
    for (i = 0; i < s->venc_dump_cnt; i++) {
        uint32_t o = s->venc_dump_off + 4 * i;
        uint32_t v = cpu_to_le32(o < s->size ? *reg(s, o) : 0);

        dma_memory_write(&address_space_memory, s->venc_dump_dst + 4 * i, &v,
                         4, MEMTXATTRS_UNSPECIFIED);
    }
    if (s->venc_dump_cnt && s->venc_end >> 28 == 0xF) {
        /* the job ends as its list had it before the report */
        venc_job_end(s, s->venc_next);
        if (!s->ll_addr) {
            *reg(s, H26X_INT_FLAG) |= H26X_INT_FINISH;
            venc_update_irq(s);
            return;
        }
    }
    venc_run(s);
}

static void venc_code(NvtMediaState *s)
{
    s->venc_coding = true;
    nvt_h26x_encode(s->h26x, s->regs, venc_finish, s);
}

static uint64_t venc_write(NvtMediaState *s, hwaddr off, uint64_t val)
{
    switch (off) {
    case H26X_CTRL:
        if (val & H26X_CTRL_SWRST) {
            *reg(s, H26X_INT_FLAG) |= H26X_INT_SWRST;
        }
        if (val & H26X_CTRL_START) {
            timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      IPP_JOB_NS);
        }
        return val & ~(H26X_CTRL_SWRST | H26X_CTRL_START);
    case H26X_INT_FLAG:
        return *reg(s, off) & ~(val & s->wmask);
    }
    return val;
}

static bool venc_read(NvtMediaState *s, hwaddr off, uint64_t *val)
{
    if (off == VENC_DBG2 && !(*reg(s, VENC_DBG_SEL) & 0xFF00)) {
        *val = s->venc_bslen +
               (*reg(s, H26X_CTRL) & (1u << 16) ? 0x80 : 0x100);
        return true;
    }
    return false;
}

static void venc_done(NvtMediaState *s)
{
    uint32_t ll = *reg(s, VENC_LL_ADDR);

    if (ll) {
        s->ll_addr = ll;
        s->phase = *reg(s, VENC_LL_JOBS) & 0xFF;
        *reg(s, VENC_LL_ADDR) = 0;      /* a later direct start has none */
        venc_run(s);
    } else {
        s->venc_dump_cnt = 0;
        venc_code(s);
    }
}

/*
 * The JPEG codec (kdrv_videocodec/jpeg/include/jpeg_reg.h): CTRL at 0x00 --
 * bit 0 act (start a frame), bit 3 software reset (clears itself), bit 4
 * DMA abort, bit 5 DMA idle -- INT_EN / INT_STA at 0x18 / 0x1C (frame end
 * bit 0; write 1 to clear), the bitstream buffer at 0x40 / 0x44 and the
 * length coded at 0x4C, the MCU count at 0x2C.  A frame encodes as a flat
 * grey picture: every block "DC difference 0, end of block" in the
 * standard (Annex K) Huffman codes, four luma and two chroma blocks per
 * 4:2:0 MCU, then EOI after the software's header -- a valid JPEG of the
 * frame's size, if not of its pixels.  With CFG bit 0 set a start decodes
 * instead (jpg_decode, below).
 */
#define JPG_CTRL            0x00
#define JPG_CFG             0x04
#define JPG_RSTR            0x0C
#define JPG_INT_EN          0x18
#define JPG_INT_STA         0x1C
#define JPG_LUT             0x10
#define JPG_LUT_DATA        0x14
#define JPG_DATA_SIZE       0x28
#define JPG_MCU             0x2C
#define JPG_Y_ADDR          0x54
#define JPG_UV_ADDR         0x58
#define JPG_Y_LOFS          0x60
#define JPG_UV_LOFS         0x64
#define JPG_BS_STADR        0x40
#define JPG_BS_BUFLEN       0x44
#define JPG_BS_CURADR       0x48
#define JPG_BS_CODECLEN     0x4C
#define JPG_CFG_UV_SWAP     (1u << 19)
#define JPG_CTRL_ACT        (1u << 0)
#define JPG_CTRL_SRST       (1u << 3)
#define JPG_CTRL_ABORT      (1u << 4)
#define JPG_CTRL_DMA_IDLE   (1u << 5)
#define JPG_INT_FRAME_END   (1u << 0)
#define JPG_INT_DEC_ERR     (1u << 2)
#define JPG_INT_BUF_END     (1u << 3)
#define JPG_INT_ABORT_DONE  (1u << 5)

static void jpg_update_irq(NvtMediaState *s)
{
    qemu_set_irq(s->irq[0],
                 !!(*reg(s, JPG_INT_STA) & *reg(s, JPG_INT_EN)));
}

static uint64_t jpg_write(NvtMediaState *s, hwaddr off, uint64_t val)
{
    switch (off) {
    case JPG_CTRL:
        if (val & JPG_CTRL_ABORT) {
            timer_del(s->timer);
            *reg(s, JPG_INT_STA) |= JPG_INT_ABORT_DONE;
            val &= ~JPG_CTRL_ACT;
        } else if ((val & JPG_CTRL_ACT) && !(*reg(s, off) & JPG_CTRL_ACT)) {
            timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      IPP_JOB_NS);
        }
        return val & ~(JPG_CTRL_SRST | JPG_CTRL_ABORT);
    case JPG_INT_STA:
        return *reg(s, off) & ~(val & s->wmask);
    case JPG_LUT:
        s->jpg_lut = val;
        return val;
    case JPG_LUT_DATA: {
        uint32_t a = s->jpg_lut & 0x3FF, *t = NULL;

        /* table 1: the quantisation, luma then chroma, 4 bytes a word */
        switch ((s->jpg_lut >> 12) & 0xF) {
        case 1:
            if (a < 32) {
                uint8_t *q = s->jpg_q + 4 * a;

                stl_le_p(q, (ldl_le_p(q) & ~s->wmask) | (val & s->wmask));
            }
            break;
        case 2:
            t = a < 16 ? &s->jpg_dmin[a] : NULL;
            break;
        case 4:
            t = a < 16 ? &s->jpg_dbase[a] : NULL;
            break;
        case 8:
            t = a < 256 ? &s->jpg_huff[a] : NULL;
            break;
        }
        if (t) {
            *t = (*t & ~s->wmask) | (val & s->wmask);
        }
        if (s->jpg_lut & (1u << 16)) {      /* auto-increment */
            s->jpg_lut = (s->jpg_lut & ~0x3FFu) | ((s->jpg_lut + 1) & 0x3FF);
        }
        return val;
    }
    }
    return val;
}

static bool jpg_read(NvtMediaState *s, hwaddr off, uint64_t *val)
{
    if (off == JPG_CTRL) {
        *val |= JPG_CTRL_DMA_IDLE;
        return true;
    }
    return false;
}

/*
 * A frame: MCU columns / rows in DATA_SIZE [12:0] / [28:16] and the MCU
 * count, each stored minus one; the 4:2:0 picture at Y / UV (line
 * offsets minus one; CFG bit 19: CrCb).  It is encoded with the
 * quantisation the driver loaded and the standard Huffman tables; with no
 * picture to read, every block is coded flat grey ("DC difference 0, end
 * of block": 4 bytes an MCU).  Either way the scan ends in EOI after the software's header.
 */
static size_t jpg_encode(NvtMediaState *s, uint8_t *buf, size_t room)
{
    uint32_t sz = *reg(s, JPG_DATA_SIZE);
    uint32_t mw = (sz & 0x1FFF) + 1, mh = ((sz >> 16) & 0x1FFF) + 1;
    uint32_t ylofs = (*reg(s, JPG_Y_LOFS) & 0xFFFF) + 1;
    uint32_t uvlofs = (*reg(s, JPG_UV_LOFS) & 0xFFFF) + 1;
    hwaddr ya = *reg(s, JPG_Y_ADDR), uva = *reg(s, JPG_UV_ADDR);
    uint32_t w = mw * 16, h = mh * 16, r;
    g_autofree uint8_t *yp = NULL, *uvp = NULL;

    if (!ya || !uva || mw > 512 || mh > 512 || ylofs < w || uvlofs < w) {
        static const uint8_t grey[4] = { 0x28, 0xA2, 0x8A, 0x00 };
        uint32_t mcus = (*reg(s, JPG_MCU) & 0x3FFFFFF) + 1, i;

        if ((uint64_t)mcus * 4 + 2 > room) {
            return 0;
        }
        for (i = 0; i < mcus; i++) {
            memcpy(buf + 4 * i, grey, 4);
        }
        buf[4 * mcus] = 0xFF;
        buf[4 * mcus + 1] = 0xD9;
        return 4 * mcus + 2;
    }
    yp = g_malloc((size_t)w * h);
    uvp = g_malloc((size_t)w * h / 2);
    for (r = 0; r < h; r++) {
        dma_memory_read(&address_space_memory, ya + (hwaddr)r * ylofs,
                        yp + (size_t)r * w, w, MEMTXATTRS_UNSPECIFIED);
    }
    for (r = 0; r < h / 2; r++) {
        dma_memory_read(&address_space_memory, uva + (hwaddr)r * uvlofs,
                        uvp + (size_t)r * w, w, MEMTXATTRS_UNSPECIFIED);
    }
    if (*reg(s, JPG_CFG) & JPG_CFG_UV_SWAP) {      /* the source is CrCb */
        for (r = 0; r < w * h / 2; r += 2) {
            uint8_t t = uvp[r];

            uvp[r] = uvp[r + 1];
            uvp[r + 1] = t;
        }
    }
    return nvt_pixel_jpeg_scan(buf, room, yp, w, uvp, w, mw, mh,
                               s->jpg_q, s->jpg_q + 64);
}

static uint64_t jpg_bound(NvtMediaState *s)
{
    uint32_t sz = *reg(s, JPG_DATA_SIZE);
    uint64_t mcus = (uint64_t)((sz & 0x1FFF) + 1) *
                    (((sz >> 16) & 0x1FFF) + 1);

    mcus = MAX(mcus, (uint64_t)(*reg(s, JPG_MCU) & 0x3FFFFFF) + 1);
    return mcus * 6 * 512 + 2;
}

static void jpg_decode(NvtMediaState *s);

static void jpg_done(NvtMediaState *s)
{
    uint32_t room = *reg(s, JPG_BS_BUFLEN) & 0x1FFFFFF;
    hwaddr bs = *reg(s, JPG_BS_STADR) & 0x7FFFFFFF;
    g_autofree uint8_t *buf = NULL;
    size_t len;

    if (*reg(s, JPG_CFG) & 1) {
        jpg_decode(s);
        return;
    }
    /*
     * No more than the frame can take: a block codes in at most 27 + 63 x
     * 26 bits (DC, then 63 AC codes of up to 16 bits plus a 10-bit
     * value), some 205 bytes, which 0xFF stuffing at most doubles.
     */
    room = MIN((uint64_t)room, jpg_bound(s));
    buf = g_malloc(MAX(room, 1u));
    len = jpg_encode(s, buf, room);

    if (!len) {
        qemu_log_mask(LOG_GUEST_ERROR, "nvt-media jpg: the frame does not "
                      "fit the %u-byte buffer\n", room);
    } else {
        dma_memory_write(&address_space_memory, bs, buf, len,
                         MEMTXATTRS_UNSPECIFIED);
    }
    *reg(s, JPG_BS_CODECLEN) = len;
    *reg(s, JPG_BS_CURADR) = bs + len;
    *reg(s, JPG_CTRL) &= ~JPG_CTRL_ACT;
    *reg(s, JPG_INT_STA) |= JPG_INT_FRAME_END;
    jpg_update_irq(s);
}

/*
 * Decode (vendor kdrv_jpg.ko 0.3.47.1 jpeg_dec_trigger, jpeg_set_decode_
 * hufftabhw; opennovatek docs/jpeg.md): the driver parses the header and
 * loads the tables through the LUT port --
 *
 *   select 8  the symbols (HUFFVAL), two a word in [7:0] / [23:16]: luma
 *             AC (162, words 0..80), chroma AC (81..161), luma DC (12,
 *             162..167), chroma DC (168..173)
 *   select 4  base index: a byte for each code length 1..16, the index of
 *             its first symbol -- luma AC, luma DC, chroma AC, chroma DC,
 *             four words each
 *   select 2  mincode: the same layout, the low 8 bits of the first code of
 *             each length
 *   select 1  quantisation, as for encode (zig-zag)
 *
 * -- and programs 4:2:0 (CFG Y blocks 3, COMP3), DATA_SIZE, the restart
 * interval (CFG bit 1, RSTR), the entropy-coded data at BS_STADR (BS_BUFLEN
 * bytes at most), the NV12 output at Y / UV with their line offsets (CFG
 * bit 19: CrCb), then CFG bit 0 and ACT.  The code lengths come from the
 * base indexes (the last length's count: the symbols left), checked against
 * the mincodes; the scan decodes up to EOI or the buffer's end.  Done:
 * frame end, BS_CODECLEN the bits read.  Tables or data that do not decode:
 * decode error (INT bit 2); data that ends before the last MCU: buffer end
 * (bit 3).  Other formats, scaling, cropping and DC output are not modelled
 * (a decode error).
 */
#define JPG_DEC_MAX_SCAN    (16 * MiB)

static const uint8_t jpg_zigzag[64] = {
     0,  1,  8, 16,  9,  2,  3, 10, 17, 24, 32, 25, 18, 11,  4,  5,
    12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13,  6,  7, 14, 21, 28,
    35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51,
    58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63,
};

/* byte i of the 16 of table t (0 luma AC, 1 luma DC, 2 chroma AC, 3 DC) */
static uint8_t jpg_dec_byte(const uint32_t *words, int t, int i)
{
    return words[4 * t + i / 4] >> (8 * (i % 4));
}

/* table t (as above) in DHT form; false when its words are no code */
static bool jpg_dec_table(NvtMediaState *s, int t, JpegDecTable *h)
{
    static const int first[4] = { 0, 162, 81, 168 };
    int nsym = t & 1 ? 12 : 162, l, i, n;
    uint32_t code = 0;

    memset(h, 0, sizeof(*h));
    for (i = 0; i < nsym; i++) {
        uint32_t w = s->jpg_huff[(first[t] + i / 2) & 0xFF];

        h->val[i] = w >> (16 * (i & 1));
    }
    for (l = 1; l <= 16; l++) {
        int base = jpg_dec_byte(s->jpg_dbase, t, l - 1);
        int next = l < 16 ? jpg_dec_byte(s->jpg_dbase, t, l) : nsym;

        if ((code & 0xFF) != jpg_dec_byte(s->jpg_dmin, t, l - 1) ||
            next < base) {
            return false;
        }
        n = next - base;
        if (code + n > (1u << l)) {
            if (l < 16) {
                return false;   /* more codes than the length has */
            }
            n = (1u << l) - code;
        }
        h->bits[l] = n;
        code = (code + n) << 1;
    }
    return jpg_dec_byte(s->jpg_dbase, t, 0) == 0;
}

static void jpg_dec_fail(NvtMediaState *s, uint32_t bit, const char *why)
{
    qemu_log_mask(LOG_GUEST_ERROR, "nvt-media jpg: decode: %s\n", why);
    *reg(s, JPG_CTRL) &= ~JPG_CTRL_ACT;
    *reg(s, JPG_INT_STA) |= bit;
    jpg_update_irq(s);
}

static void jpg_decode(NvtMediaState *s)
{
    uint32_t cfg = *reg(s, JPG_CFG), sz = *reg(s, JPG_DATA_SIZE);
    uint32_t mw = (sz & 0x1FFF) + 1, mh = ((sz >> 16) & 0x1FFF) + 1;
    uint32_t w = mw * 16, h = mh * 16, r, i, len, room;
    uint32_t ylofs = (*reg(s, JPG_Y_LOFS) & 0x1FFFF) + 1;
    uint32_t uvlofs = (*reg(s, JPG_UV_LOFS) & 0x1FFFF) + 1;
    hwaddr ya = *reg(s, JPG_Y_ADDR), uva = *reg(s, JPG_UV_ADDR);
    hwaddr bs = *reg(s, JPG_BS_STADR);
    bool swap = cfg & JPG_CFG_UV_SWAP, short_stream = false;
    JpegDecTable *t = g_new(JpegDecTable, 4);
    const JpegDecTable *dc[3], *ac[3];
    uint16_t q[2][64];
    const uint16_t *qp[3];
    JpegDecImage img = { .w = w, .h = h, .ncomp = 3,
                         .hs = { 2, 1, 1 }, .vs = { 2, 1, 1 } };
    g_autofree uint8_t *scan = NULL, *row = NULL;
    const char *err = NULL;

    if (((cfg >> 15) & 0xF) != 6 || !(cfg & (1u << 14)) ||
        (*reg(s, 0x20) & 0x12) || (*reg(s, 0x84) & (1u << 31))) {
        jpg_dec_fail(s, JPG_INT_DEC_ERR, "not plain 4:2:0");
        g_free(t);
        return;
    }
    if (mw > 1024 || mh > 1024 || !ya || !uva || ylofs < w || uvlofs < w) {
        jpg_dec_fail(s, JPG_INT_DEC_ERR, "frame size or output");
        g_free(t);
        return;
    }
    for (i = 0; i < 4; i++) {
        if (!jpg_dec_table(s, i, &t[i])) {
            jpg_dec_fail(s, JPG_INT_DEC_ERR, "Huffman tables");
            g_free(t);
            return;
        }
    }
    for (i = 0; i < 64; i++) {
        q[0][jpg_zigzag[i]] = MAX(s->jpg_q[i], 1);
        q[1][jpg_zigzag[i]] = MAX(s->jpg_q[64 + i], 1);
    }
    ac[0] = &t[0], dc[0] = &t[1];
    ac[1] = ac[2] = &t[2], dc[1] = dc[2] = &t[3];
    qp[0] = q[0], qp[1] = qp[2] = q[1];
    /* the entropy-coded data up to EOI or the buffer's end */
    room = MIN(*reg(s, JPG_BS_BUFLEN) & 0x1FFFFFF, JPG_DEC_MAX_SCAN);
    scan = g_malloc(room + 1);
    for (len = 0, r = 0; r < room; r += 64 * KiB) {
        uint32_t n = MIN(64 * KiB, room - r);

        if (dma_memory_read(&address_space_memory, bs + r, scan + r, n,
                            MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
            break;
        }
        for (len = r ? r - 1 : 0; len + 1 < r + n; len++) {
            if (scan[len] == 0xFF && scan[len + 1] == 0xD9) {
                break;
            }
        }
        if (len + 1 < r + n) {
            break;
        }
        len = r + n;
    }
    if (!jpeg_dec_scan(scan, len, &img, qp, dc, ac,
                       cfg & 2 ? (*reg(s, JPG_RSTR) & 0xFFFF) + 1 : 0,
                       &short_stream, &err)) {
        jpg_dec_fail(s, short_stream ? JPG_INT_BUF_END : JPG_INT_DEC_ERR,
                     err ? err : "scan");
        g_free(t);
        return;
    }
    g_free(t);
    for (r = 0; r < h; r++) {
        dma_memory_write(&address_space_memory, ya + (hwaddr)r * ylofs,
                         img.plane[0] + (size_t)r * img.pw[0], w,
                         MEMTXATTRS_UNSPECIFIED);
    }
    row = g_malloc(w);
    for (r = 0; r < h / 2; r++) {
        for (i = 0; i < w / 2; i++) {
            row[2 * i + swap] = img.plane[1][(size_t)r * img.pw[1] + i];
            row[2 * i + !swap] = img.plane[2][(size_t)r * img.pw[2] + i];
        }
        dma_memory_write(&address_space_memory, uva + (hwaddr)r * uvlofs,
                         row, w, MEMTXATTRS_UNSPECIFIED);
    }
    jpeg_dec_free(&img);
    *reg(s, JPG_BS_CODECLEN) = len * 8;
    *reg(s, JPG_BS_CURADR) = bs + len;
    *reg(s, JPG_CTRL) &= ~JPG_CTRL_ACT;
    *reg(s, JPG_INT_STA) |= JPG_INT_FRAME_END;
    jpg_update_irq(s);
}

/*
 * NA51068's JPEG codec (NT9832x kdrv_videojpeg/include/jpeg_reg.h, a
 * Faraday FTMCP100 in sequencer mode; vendor kdrv_jpg.ko 1.00.022): a
 * 1 MiB window, SRAM at 0x10000, registers at 0x20000, the DMA at
 * 0x20400.  What an encode programs (jpeg_trigger):
 *
 *   0x10500 / 0x10510  the local DMA's source: Y / CbCr, physical
 *   0x17C00 / 0x17D00  quantisation, 64 words each: Q in [7:0], column by
 *                      column (row by row when rotating)
 *   0x2004C / 0x20050  "put bits": a write of n to 0x20050 appends the low
 *                      n bits of 0x2004C to the bitstream -- the header
 *   0x20078            the bitstream (bit 0: write); 0x20430 its size
 *   0x20434            the source's Y row offset
 *   0x200A4            MCU columns - 1 [12:0], rows - 1 [25:13], format,
 *                      [29] MB scan (the vendor always sets it, 0x38000000:
 *                      the source is YUV420 MB -- 4:2:0 semi-planar in
 *                      tiles of 16x16 luma / 16x8 chroma bytes, raster
 *                      order, a row of tiles 16 / 8 times the row offset
 *                      -- else raster 4:2:0 semi-planar),
 *                      rotation [31:30] (3: 90 counter-clockwise, 2: 90
 *                      clockwise, 1: never set, coded unrotated; the
 *                      columns and rows are the coded ones)
 *   0x200A8            restart interval [15:0]
 *   0x200A0            bit 1 starts the frame
 *   0x200AC            bytes coded after the header (0 at the start)
 *   0x20094 / 0x20098  interrupt enables [14:9] / status [30:25] (frame
 *                      done, FFD7, buffer full, buffer empty, VLD error,
 *                      idle; write 1 to clear)
 *   0x2040C            DMA control, bit 27 reset (clears itself)
 *
 * The source's chroma pairs are Cb Cr, or Cr Cb with yuv420-nv21=on,
 * which the NA51068 machine sets: HDAL's YUV420 is NV21 there (the
 * NT9832x SDK's vendor_common.h) and the vendor programs no order (its
 * MCUTIR codes the pair's first byte as block 5, the second as block 6,
 * one table for both), so the engine takes the platform's pictures as
 * they are -- INFERRED from the platform's order, not from the engine.
 * A decoded picture's pairs go out Cb first whatever the property: the
 * vendor's decode reports yuv_fmt 8 (NV12) for the engine's pictures as
 * for its software decoder's, which writes CbCr, and the SDK's
 * user_playback.c has the VPE swap UV "when vproc getting yuv from
 * decoder" (vendor_videoproc.h VENDOR_VIDEOPROC_FLAG_UV_SWAP).
 *
 * The frame is coded with the loaded quantisation and the standard
 * (Annex K) Huffman tables, which is all the vendor loads.  With MCCTL's
 * encode bit clear a start decodes instead (jpg68_decode, below).  The
 * VLD always reports ready.
 */
#define J68_QTBL(t)         (0x17C00 + 0x100 * (t))
#define J68_LDMA_Y          0x10500
#define J68_LDMA_C          0x10510
#define J68_VLC_VAL         0x2004C
#define J68_VLC_LEN         0x20050
#define J68_VLDSTS          0x20074
#define J68_ABADR           0x20078
#define J68_INTMASK         0x20094
#define J68_INTSTS          0x20098
#define J68_SEQCTL          0x200A0
#define J68_FI1             0x200A4
#define J68_FI1_MB          (1u << 29)  /* MB scan: the source in 16x16 tiles */
#define J68_FI2             0x200A8
#define J68_FI3             0x200AC
#define J68_DMA_CTRL        0x2040C
#define J68_SYSBUFSIZE      0x20430
#define J68_FI4             0x20434
#define J68_ST_DONE         (1u << 25)
#define J68_ST_FULL         (1u << 27)

static void jpg68_update_irq(NvtMediaState *s)
{
    qemu_set_irq(s->irq[0], !!((*reg(s, J68_INTMASK) >> 9) &
                               (*reg(s, J68_INTSTS) >> 25) & 0x3F));
}

static uint64_t jpg68_write(NvtMediaState *s, hwaddr off, uint64_t val)
{
    switch (off) {
    case J68_VLC_LEN: {
        uint32_t n = MIN(val & 0x3F, 32), v = *reg(s, J68_VLC_VAL);

        /* decode: the header skipped; encode: a frame's header */
        if (!(*reg(s, 0x2001C) & (1u << 24))) {
            s->jpg68_skip += n;
            break;
        }
        while (n--) {
            uint32_t b = s->jpg68_hdr_bits;

            if (b >= sizeof(s->jpg68_hdr) * 8) {
                break;
            }
            if (!(b & 7)) {
                s->jpg68_hdr[b / 8] = 0;
            }
            s->jpg68_hdr[b / 8] |= ((v >> n) & 1) << (7 - (b & 7));
            s->jpg68_hdr_bits++;
        }
        break;
    }
    case J68_ABADR:
        s->jpg68_hdr_bits = 0;
        s->jpg68_skip = 0;
        break;
    case J68_INTSTS:
        return *reg(s, off) & ~(val & s->wmask);
    case J68_DMA_CTRL:
        if (val & (1u << 27)) {
            timer_del(s->timer);
        }
        return val & ~(1u << 27);
    case J68_SEQCTL:
        if (val & 2) {
            timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      IPP_JOB_NS);
        }
        return val & ~3u;
    }
    return val;
}

static bool jpg68_read(NvtMediaState *s, hwaddr off, uint64_t *val)
{
    if (off == J68_VLDSTS) {
        *val |= 0x801;          /* VLD done, ABF ready */
        return true;
    }
    return false;
}

/* the source, rotated as the frame says, into w x h luma + interleaved CbCr */
static bool jpg68_source(NvtMediaState *s, uint32_t w, uint32_t h, int rot,
                         uint8_t *y, uint8_t *uv)
{
    hwaddr ya = *reg(s, J68_LDMA_Y) & 0x7FFFFFFF;
    hwaddr ca = *reg(s, J68_LDMA_C) & 0x7FFFFFFF;
    bool turn = rot == 2 || rot == 3;               /* 90 degrees */
    uint32_t sw = turn ? h : w, sh = turn ? w : h;  /* the source's size */
    uint32_t lofs = *reg(s, J68_FI4), r, x;
    g_autofree uint8_t *sy = NULL, *suv = NULL;

    if (!ya || !ca || lofs < sw) {
        return false;
    }
    sy = g_malloc((size_t)sw * sh);
    suv = g_malloc((size_t)sw * sh / 2);
    if (*reg(s, J68_FI1) & J68_FI1_MB) {
        /*
         * MB scan (YUV420 MB): luma in 16x16 tiles of 256 bytes, CbCr in
         * 16x8 tiles of 128, each in raster order, lofs * 16 / lofs * 8
         * bytes a row of tiles
         */
        g_autofree uint8_t *row = g_malloc((size_t)lofs * 16);
        uint32_t t, k;

        for (t = 0; t < sh / 16; t++) {
            dma_memory_read(&address_space_memory, ya + (hwaddr)t * lofs * 16,
                            row, (size_t)lofs * 16, MEMTXATTRS_UNSPECIFIED);
            for (x = 0; x < sw / 16; x++) {
                for (k = 0; k < 16; k++) {
                    memcpy(sy + (size_t)(t * 16 + k) * sw + x * 16,
                           row + x * 256 + k * 16, 16);
                }
            }
            dma_memory_read(&address_space_memory, ca + (hwaddr)t * lofs * 8,
                            row, (size_t)lofs * 8, MEMTXATTRS_UNSPECIFIED);
            for (x = 0; x < sw / 16; x++) {
                for (k = 0; k < 8; k++) {
                    memcpy(suv + (size_t)(t * 8 + k) * sw + x * 16,
                           row + x * 128 + k * 16, 16);
                }
            }
        }
    } else {
        for (r = 0; r < sh; r++) {
            dma_memory_read(&address_space_memory, ya + (hwaddr)r * lofs,
                            sy + (size_t)r * sw, sw, MEMTXATTRS_UNSPECIFIED);
        }
        for (r = 0; r < sh / 2; r++) {
            dma_memory_read(&address_space_memory, ca + (hwaddr)r * lofs,
                            suv + (size_t)r * sw, sw, MEMTXATTRS_UNSPECIFIED);
        }
    }
    for (r = 0; r < h; r++) {
        for (x = 0; x < w; x++) {
            /* output (x, r) from source (sx, sy) */
            uint32_t px = rot == 2 ? r : rot == 3 ? sw - 1 - r : x;
            uint32_t py = rot == 2 ? sh - 1 - x : rot == 3 ? x : r;

            y[(size_t)r * w + x] = sy[(size_t)py * sw + px];
            if (!(r & 1) && !(x & 1)) {
                size_t o = (size_t)(py / 2) * sw + (px & ~1u);

                uv[(size_t)(r / 2) * w + x] = suv[o];
                uv[(size_t)(r / 2) * w + x + 1] = suv[o + 1];
            }
        }
    }
    return true;
}

static void jpg68_decode(NvtMediaState *s);

static void jpg68_done(NvtMediaState *s)
{
    uint32_t fi1 = *reg(s, J68_FI1);
    uint32_t mw = (fi1 & 0x1FFF) + 1, mh = ((fi1 >> 13) & 0x1FFF) + 1;
    int rot = fi1 >> 30;
    uint32_t w = mw * 16, h = mh * 16, i;
    uint32_t room = *reg(s, J68_SYSBUFSIZE);
    uint32_t hdr = s->jpg68_hdr_bits / 8;
    hwaddr bs = *reg(s, J68_ABADR) & 0x7FFFFFFC;
    uint8_t qy[64], qc[64];
    g_autofree uint8_t *y = NULL, *uv = NULL, *out = NULL;
    size_t len = 0, cap;

    if (!(*reg(s, 0x2001C) & (1u << 24))) {    /* MCCTL: not encoding */
        jpg68_decode(s);
        return;
    }
    if (rot == 1) {             /* the driver never sets it: coded unrotated */
        qemu_log_mask(LOG_UNIMP, "nvt-media jpg68: rotation 1\n");
        rot = 0;
    }
    /* the tables, column by column (row by row rotated), to zig-zag */
    for (i = 0; i < 64; i++) {
        static const uint8_t zz[64] = {
            0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5,
            12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13, 6, 7, 14, 21, 28,
            35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51,
            58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63,
        };
        uint32_t n = zz[i], k = rot ? n : (n % 8) * 8 + n / 8;

        qy[i] = MAX(*reg(s, J68_QTBL(0) + 4 * k) & 0xFF, 1);
        qc[i] = MAX(*reg(s, J68_QTBL(1) + 4 * k) & 0xFF, 1);
    }
    if (mw > 512 || mh > 512 || room <= hdr) {
        *reg(s, J68_INTSTS) |= J68_ST_FULL;
        jpg68_update_irq(s);
        return;
    }
    cap = MIN((uint64_t)room - hdr, (uint64_t)mw * mh * 6 * 512 + 2);
    out = g_malloc(cap);
    y = g_malloc((size_t)w * h);
    uv = g_malloc((size_t)w * h / 2);
    if (jpg68_source(s, w, h, rot, y, uv)) {
        /* the pairs Cb Cr, or Cr Cb (yuv420-nv21) */
        len = nvt_pixel_jpeg_scan_rst(out, cap, y, w, uv + s->nv21,
                                      uv + !s->nv21, w, 2,
                                      mw, mh, qy, qc,
                                      *reg(s, J68_FI2) & 0xFFFF);
    } else {
        qemu_log_mask(LOG_GUEST_ERROR, "nvt-media jpg68: no source\n");
    }
    dma_memory_write(&address_space_memory, bs, s->jpg68_hdr, hdr,
                     MEMTXATTRS_UNSPECIFIED);
    if (!len) {
        *reg(s, J68_FI3) = room - hdr;
        *reg(s, J68_INTSTS) |= J68_ST_FULL;
    } else {
        dma_memory_write(&address_space_memory, bs + hdr, out, len,
                         MEMTXATTRS_UNSPECIFIED);
        *reg(s, J68_FI3) = len;
        *reg(s, J68_INTSTS) |= J68_ST_DONE;
    }
    s->jpg68_hdr_bits = 0;
    jpg68_update_irq(s);
}

/*
 * Decode (jpeg_trigger's HW path): the scan at ABADR past the header the
 * driver skipped (VLC length writes), 4:2:0 (MCUBR 6) in 16x16 MCUs of
 * FRAMEINFO1, the restart interval of FRAMEINFO2, quantisation from
 * 0x17C00 / 0x17D00 (column by column), the Huffman tables rebuilt from
 * the FTMCP100 multi-level tables the driver stored -- AC at 0x18000 /
 * 0x18800, DC at 0x19000 / 0x19100, root bits in VLDLUTR (0x20068) -- for
 * Y (tables 0) and Cb / Cr (tables 1), as MCUTIR 0xDD000900 says.  An
 * entry is 16 bits, two a word, the even one high: bit 15 pointer, bit 14
 * valid, [13:11] n - 1, [9:0] the symbol or the subtable's first entry.
 * The picture goes out 4:2:0 semi-planar to the local DMA's Y / CbCr
 * addresses (0x10500 / 0x10510), a row the picture's width, the chroma
 * pairs Cb first (above).  Frame done, or a VLD
 * error (INTSTS bit 29) for tables or data that do not decode.
 */
#define J68_DEC_MAX_SCAN    (8 * MiB)

typedef struct {
    uint8_t len[256];           /* code length of each symbol, 0: none */
    bool bad;
} Jpg68Codes;

static uint16_t jpg68_entry(NvtMediaState *s, hwaddr base, uint32_t idx)
{
    uint32_t w = *reg(s, base + 4 * (idx / 2));

    return idx & 1 ? w & 0xFFFF : w >> 16;
}

static void jpg68_walk(NvtMediaState *s, hwaddr base, uint32_t entries,
                       uint32_t off, uint32_t bits, uint32_t depth,
                       uint32_t consumed, uint32_t prefix,
                       uint32_t code_of[256], Jpg68Codes *c)
{
    uint32_t i;

    if (depth > 3 || off + (1u << bits) > entries) {
        c->bad = true;
        return;
    }
    for (i = 0; i < 1u << bits; i++) {
        uint16_t e = jpg68_entry(s, base, off + i);
        uint32_t n = ((e >> 11) & 7) + 1;

        if (!(e & 0x4000)) {
            continue;
        }
        if (e & 0x8000) {
            jpg68_walk(s, base, entries, e & 0x3FF, n, depth + 1,
                       consumed + bits, prefix << bits | i, code_of, c);
            continue;
        }
        if (n > bits) {
            c->bad = true;
            return;
        }
        if (i & ((1u << (bits - n)) - 1)) {
            continue;           /* a replica */
        }
        {
            uint32_t sym = e & 0xFF, len = consumed + n;
            uint32_t code = prefix << n | i >> (bits - n);

            if (c->len[sym] || len > 16) {
                c->bad = true;
                return;
            }
            c->len[sym] = len;
            code_of[sym] = code;
        }
    }
}

/* a table's DHT form, checked to be the canonical code its entries hold */
static bool jpg68_table(NvtMediaState *s, hwaddr base, uint32_t entries,
                        uint32_t root, JpegDecTable *t)
{
    Jpg68Codes c = { };
    uint32_t code_of[256] = { }, l, sym, n = 0, code = 0;

    jpg68_walk(s, base, entries, 0, root, 0, 0, 0, code_of, &c);
    if (c.bad) {
        return false;
    }
    memset(t, 0, sizeof(*t));
    for (l = 1; l <= 16; l++) {
        /* in code order: symbols of length l sorted by their codes */
        for (;;) {
            uint32_t best = 256;

            for (sym = 0; sym < 256; sym++) {
                if (c.len[sym] == l && code_of[sym] >= code &&
                    (best == 256 || code_of[sym] < code_of[best])) {
                    best = sym;
                }
            }
            if (best == 256) {
                break;
            }
            if (code_of[best] != code) {
                return false;   /* not canonical */
            }
            t->val[n++] = best;
            t->bits[l]++;
            code++;
        }
        code <<= 1;
    }
    return n > 0;
}

static void jpg68_dec_fail(NvtMediaState *s, const char *why)
{
    qemu_log_mask(LOG_GUEST_ERROR, "nvt-media jpg68: decode: %s\n", why);
    *reg(s, J68_INTSTS) |= 1u << 29;        /* VLD error */
    jpg68_update_irq(s);
}

static void jpg68_decode(NvtMediaState *s)
{
    uint32_t fi1 = *reg(s, J68_FI1), lut = *reg(s, 0x20068);
    uint32_t mw = (fi1 & 0x1FFF) + 1, mh = ((fi1 >> 13) & 0x1FFF) + 1;
    uint32_t w = mw * 16, h = mh * 16, i, r, len, skip = s->jpg68_skip / 8;
    hwaddr bs = *reg(s, J68_ABADR) & 0x7FFFFFFC;
    hwaddr ya = *reg(s, J68_LDMA_Y) & 0x7FFFFFF8;
    hwaddr ca = *reg(s, J68_LDMA_C) & 0x7FFFFFF8;
    static JpegDecTable dct[2], act[2];
    const JpegDecTable *dc[3], *ac[3];
    uint16_t q[2][64];
    const uint16_t *qp[3];
    JpegDecImage img = { .w = w, .h = h, .ncomp = 3,
                         .hs = { 2, 1, 1 }, .vs = { 2, 1, 1 } };
    g_autofree uint8_t *scan = NULL, *row = NULL;
    const char *err = NULL;
    bool short_stream = false;

    if (*reg(s, 0x20008) != 6 || *reg(s, J68_FI2) & (1u << 18) ||
        *reg(s, 0x2002C) != 0xDD000900u) {
        jpg68_dec_fail(s, "not 4:2:0 with the standard table mapping");
        return;
    }
    if (mw > 512 || mh > 512 || !ya || !ca) {
        jpg68_dec_fail(s, "frame size or output");
        return;
    }
    for (i = 0; i < 2; i++) {
        uint32_t k;

        if (!jpg68_table(s, 0x19000 + 0x100 * i, 128,
                         ((lut >> (8 * i)) & 7) + 1, &dct[i]) ||
            !jpg68_table(s, 0x18000 + 0x800 * i, 1024,
                         ((lut >> (8 * i + 4)) & 7) + 1, &act[i])) {
            jpg68_dec_fail(s, "Huffman tables");
            return;
        }
        for (k = 0; k < 64; k++) {     /* column by column -> raster */
            q[i][(k % 8) * 8 + k / 8] =
                MAX(*reg(s, 0x17C00 + 0x100 * i + 4 * k) & 0xFF, 1);
        }
    }
    dc[0] = &dct[0], dc[1] = dc[2] = &dct[1];
    ac[0] = &act[0], ac[1] = ac[2] = &act[1];
    qp[0] = q[0], qp[1] = qp[2] = q[1];
    /* the entropy-coded data up to EOI, read a chunk at a time */
    scan = g_malloc(J68_DEC_MAX_SCAN);
    for (len = 0, r = 0; r < J68_DEC_MAX_SCAN; r += 64 * KiB) {
        if (dma_memory_read(&address_space_memory, bs + skip + r, scan + r,
                            64 * KiB, MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
            break;
        }
        for (len = r ? r - 1 : 0; len + 1 < r + 64 * KiB; len++) {
            if (scan[len] == 0xFF && scan[len + 1] == 0xD9) {
                break;
            }
        }
        if (len + 1 < r + 64 * KiB) {
            break;
        }
    }
    if (!jpeg_dec_scan(scan, len, &img, qp, dc, ac, *reg(s, J68_FI2) & 0xFFFF,
                       &short_stream, &err)) {
        jpg68_dec_fail(s, err ? err : "scan");
        return;
    }
    row = g_malloc(w);
    for (r = 0; r < h; r++) {
        dma_memory_write(&address_space_memory, ya + (hwaddr)r * w,
                         img.plane[0] + (size_t)r * img.pw[0], w,
                         MEMTXATTRS_UNSPECIFIED);
    }
    for (r = 0; r < h / 2; r++) {
        for (i = 0; i < w / 2; i++) {
            row[2 * i] = img.plane[1][(size_t)r * img.pw[1] + i];
            row[2 * i + 1] = img.plane[2][(size_t)r * img.pw[2] + i];
        }
        dma_memory_write(&address_space_memory, ca + (hwaddr)r * w, row, w,
                         MEMTXATTRS_UNSPECIFIED);
    }
    jpeg_dec_free(&img);
    *reg(s, J68_FI3) = len;
    *reg(s, J68_INTSTS) |= J68_ST_DONE;
    jpg68_update_irq(s);
}

static const NvtMediaEngine nvt_media_engines[] = {
    { "generic" },
    { "sie", sie_write, sie_read, NULL, sie_frame, sie_update_irq },
    { "sie2", sie_write, sie_read, NULL, sie_frame, sie_update_irq },
    { "sie3", sie_write, sie_read, NULL, sie_frame, sie_update_irq },
    /* NA51055's SIE4 / SIE5 */
    { "sie4", sie_write, sie_read, NULL, sie_frame, sie_update_irq },
    { "sie5", sie_write, sie_read, NULL, sie_frame, sie_update_irq },
    { "ife", ipp_write, NULL, NULL, ipp_job_done, ipp_update_irq, &ipp_ife },
    { "ife2", ipp_write, NULL, NULL, ipp_job_done, ipp_update_irq, &ipp_ife2 },
    { "dce", ipp_write, NULL, NULL, ipp_job_done, ipp_update_irq, &ipp_dce },
    { "ipe", ipp_write, NULL, NULL, ipp_job_done, ipp_update_irq, &ipp_ipe },
    { "ime", ipp_write, NULL, NULL, ipp_job_done, ipp_update_irq, &ipp_ime },
    { "h26x", h26x_write, NULL, h26x_reset, h26x_done, h26x_update_irq },
    { "venc", venc_write, venc_read, h26x_reset, venc_done, venc_update_irq },
    { "jpg", jpg_write, jpg_read, NULL, jpg_done, jpg_update_irq },
    { "jpg68", jpg68_write, jpg68_read, NULL, jpg68_done, jpg68_update_irq },
    { "ise", ipp_write, NULL, NULL, ipp_job_done, ipp_update_irq, &ipp_ise },
    { "graphic", ipp_write, NULL, NULL, ipp_job_done, ipp_update_irq,
      &ipp_grph },
    { "graphic2", ipp_write, NULL, NULL, ipp_job_done, ipp_update_irq,
      &ipp_grph },
    { "ai", ipp_write, ai_read, NULL, ipp_job_done, ipp_update_irq,
      &ipp_nue },
    { "ai2", ipp_write, ai_read, NULL, ipp_job_done, ipp_update_irq,
      &ipp_nue2 },
    { "ai3", ipp_write, ai_read, NULL, ipp_job_done, ipp_update_irq,
      &ipp_cnn },
    /* NA51055's second CNN: its "ai" node is NUE, NUE2, CNN2, CNN1 */
    { "ai4", ipp_write, ai_read, NULL, ipp_job_done, ipp_update_irq,
      &ipp_cnn },
    /* NA51103's: NUE, NUE2, CNN */
    { "ai103-nue", ipp_write, ai_read, NULL, ipp_job_done, ipp_update_irq,
      &ipp_nue_103 },
    { "ai103-nue2", ipp_write, ai_read, NULL, ipp_job_done, ipp_update_irq,
      &ipp_nue2_103 },
    { "ai103-cnn", ipp_write, ai_read, NULL, ipp_job_done, ipp_update_irq,
      &ipp_cnn_103 },
    { "md", ipp_write, ai_read, NULL, ipp_job_done, ipp_update_irq, &ipp_md },
    { "ive", ipp_write, ive_read, NULL, ipp_job_done, ipp_update_irq,
      &ipp_ive },
};

/*
 * The registers are 32 bits wide, but the kdrv_* engine code reaches them
 * through bit-field structs, and where a field fills a byte or a
 * half-word the compiler stores just that (ipe_eng_set_vertical_stripe_
 * buf_reg() writes IPE's height with a strh).  That only shows when the
 * structs sit on the registers themselves -- kdrv_ipp's direct mode,
 * which sets the engines up "by cpu" -- and not in linked-list mode,
 * where they are buffers in RAM.  A narrow write keeps the register's
 * other bytes as they read.
 */
static uint64_t nvt_media_read(void *opaque, hwaddr off, unsigned size)
{
    NvtMediaState *s = opaque;
    unsigned shift = (off & 3) * 8;
    uint64_t val;

    off &= ~3ull;
    val = *reg(s, off);
    if (s->engine->read) {
        s->engine->read(s, off, &val);
    }
    if (s->trace) {
        qemu_log("nvt-media %s: read  0x%03" HWADDR_PRIx " = 0x%08" PRIx64
                 "\n", s->engine_name, off, val);
    }
    return extract64(val, shift, size * 8);
}

static void nvt_media_write(void *opaque, hwaddr off, uint64_t val,
                            unsigned size)
{
    NvtMediaState *s = opaque;

    s->wmask = 0xFFFFFFFF;
    if (size < 4) {
        unsigned shift = (off & 3) * 8;

        off &= ~3ull;
        val = deposit32(*reg(s, off), shift, size * 8, val);
        s->wmask = MAKE_64BIT_MASK(shift, size * 8);
    }
    if (s->trace) {
        qemu_log("nvt-media %s: write 0x%03" HWADDR_PRIx " = 0x%08" PRIx64
                 "\n", s->engine_name, off, val);
    }
    if (s->engine->write) {
        val = s->engine->write(s, off, val);
    }
    *reg(s, off) = val;
    nvt_media_update_irq(s);
}

static void nvt_media_timer(void *opaque)
{
    NvtMediaState *s = opaque;

    if (s->engine->timer) {
        s->engine->timer(s);
    }
}

static const MemoryRegionOps nvt_media_ops = {
    .read = nvt_media_read,
    .write = nvt_media_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static void nvt_media_reset(DeviceState *dev)
{
    NvtMediaState *s = NVT_MEDIA(dev);
    int i;

    timer_del(s->timer);
    memset(s->regs, 0, s->size);
    ai_job_detach(s);           /* a job on the worker comes back void */
    s->ai_pending = 0;
    s->ive_done = 0;
    s->ll_hi = 0;
    s->frames = 0;
    s->direct_out = 0;
    s->direct_frame = false;
    s->jpg_lut = 0;
    memset(s->jpg_q, 0, sizeof(s->jpg_q));
    memset(s->jpg_huff, 0, sizeof(s->jpg_huff));
    memset(s->jpg_dbase, 0, sizeof(s->jpg_dbase));
    memset(s->jpg_dmin, 0, sizeof(s->jpg_dmin));
    s->jpg68_hdr_bits = 0;
    if (s->engine->reset) {
        s->engine->reset(s);
    }
    for (i = 0; i < NVT_MEDIA_MAX_IRQS; i++) {
        qemu_irq_lower(s->irq[i]);
    }
}

static void nvt_media_realize(DeviceState *dev, Error **errp)
{
    NvtMediaState *s = NVT_MEDIA(dev);
    const char *name = s->engine_name ? s->engine_name : "generic";
    int i;

    if (!s->size || (s->size & 3)) {
        error_setg(errp, "nvt-media: size must be a nonzero multiple of 4");
        return;
    }
    s->engine = &nvt_media_engines[0];
    for (i = 0; i < ARRAY_SIZE(nvt_media_engines); i++) {
        if (!strcmp(nvt_media_engines[i].name, name)) {
            s->engine = &nvt_media_engines[i];
        }
    }
    if (s->engine->timer == sie_frame) {
        if (s->picture_alt && !s->picture) {
            error_setg(errp, "nvt-media: picture-alt without picture");
            return;
        }
        if ((s->picture &&
             !nvt_pixel_scene_load(s->picture, &s->scenes[0], errp)) ||
            (s->picture_alt &&
             !nvt_pixel_scene_load(s->picture_alt, &s->scenes[1], errp))) {
            nvt_pixel_scene_free(&s->scenes[0]);
            nvt_pixel_scene_free(&s->scenes[1]);
            return;
        }
    }
    s->regs = g_malloc0(s->size);
    s->ai_regs = g_malloc0(s->size);
    if (s->engine->timer == h26x_done || s->engine->timer == venc_done) {
        s->h26x = nvt_h26x_new();
        nvt_h26x_set_rec_flag(s->h26x, s->engine->timer == venc_done);
        nvt_h26x_set_rebuild(s->h26x, s->h26x_rebuild);
        nvt_h26x_set_fast(s->h26x, s->venc_fast);
        nvt_h26x_set_sce_standin(s->h26x, s->sce_standin);
        /* NA51103 / NA51068's engine draws its OSD (0x400..0xAD0) */
        nvt_h26x_set_osd(s->h26x, s->engine->timer == venc_done &&
                                  s->size >= 0xAD4);
    }
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, nvt_media_timer, s);
    memory_region_init_io(&s->iomem, OBJECT(dev), &nvt_media_ops, s,
                          TYPE_NVT_MEDIA, s->size);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    for (i = 0; i < NVT_MEDIA_MAX_IRQS; i++) {
        sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->irq[i]);
    }
}

static void nvt_media_unrealize(DeviceState *dev)
{
    NvtMediaState *s = NVT_MEDIA(dev);

    nvt_h26x_free(s->h26x);
    s->h26x = NULL;
    nvt_pixel_scene_free(&s->scenes[0]);
    nvt_pixel_scene_free(&s->scenes[1]);
    ai_job_detach(s);
    timer_free(s->timer);
    g_free(s->regs);
    g_free(s->ai_regs);
}

static const Property nvt_media_properties[] = {
    DEFINE_PROP_STRING("engine", NvtMediaState, engine_name),
    DEFINE_PROP_UINT32("size", NvtMediaState, size, 0x1000),
    DEFINE_PROP_BOOL("trace", NvtMediaState, trace, false),
    DEFINE_PROP_BOOL("h26x-rebuild", NvtMediaState, h26x_rebuild, true),
    DEFINE_PROP_BOOL("venc-fast", NvtMediaState, venc_fast, false),
    DEFINE_PROP_BOOL("sce-standin", NvtMediaState, sce_standin, false),
    DEFINE_PROP_BOOL("yuv420-nv21", NvtMediaState, nv21, false),
    DEFINE_PROP_STRING("picture", NvtMediaState, picture),
    DEFINE_PROP_STRING("picture-alt", NvtMediaState, picture_alt),
    DEFINE_PROP_UINT32("picture-period", NvtMediaState, picture_period, 0),
    DEFINE_PROP_STRING("ai-dump", NvtMediaState, ai_dump),
    DEFINE_PROP_UINT32("ai-dump-ram", NvtMediaState, ai_dump_ram, 128 * MiB),
    DEFINE_PROP_LINK("ipp-input", NvtMediaState, ipp_src, TYPE_NVT_MEDIA,
                     NvtMediaState *),
};

/* an AI job that was on the source's worker runs again here */
static int nvt_media_post_load(void *opaque, int version_id)
{
    NvtMediaState *s = opaque;

    s->scene &= 1;              /* an index into scenes[] */
    ai_job_detach(s);           /* a loadvm over a running job */
    if (s->ai_pending && ai_engine_run(s)) {
        ai_job_start(s, s->phase, s->ai_res);
    }
    return 0;
}

/* the JPEG codec's decode tables (the LUT's selects 8, 4 and 2) */
static bool nvt_media_jpg_dec_needed(void *opaque)
{
    NvtMediaState *s = opaque;

    return s->engine->timer == jpg_done;
}

static const VMStateDescription vmstate_nvt_media_jpg_dec = {
    .name = TYPE_NVT_MEDIA "/jpg-dec",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = nvt_media_jpg_dec_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(jpg_huff, NvtMediaState, 256),
        VMSTATE_UINT32_ARRAY(jpg_dbase, NvtMediaState, 16),
        VMSTATE_UINT32_ARRAY(jpg_dmin, NvtMediaState, 16),
        VMSTATE_END_OF_LIST()
    }
};

/* an AI list above 4 GiB (NA51103's CNN) */
static bool nvt_media_ll_hi_needed(void *opaque)
{
    NvtMediaState *s = opaque;

    return s->ll_hi;
}

static const VMStateDescription vmstate_nvt_media_ll_hi = {
    .name = TYPE_NVT_MEDIA "/ll-hi",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = nvt_media_ll_hi_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(ll_hi, NvtMediaState),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_nvt_media = {
    .name = TYPE_NVT_MEDIA,
    .version_id = 9,
    .minimum_version_id = 1,
    .post_load = nvt_media_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_VBUFFER_UINT32(regs, NvtMediaState, 1, NULL, size),
        VMSTATE_TIMER_PTR(timer, NvtMediaState),
        VMSTATE_UINT32(phase, NvtMediaState),
        VMSTATE_UINT32(ll_addr, NvtMediaState),
        VMSTATE_UINT32(frames, NvtMediaState),
        VMSTATE_UINT8_ARRAY(jpg_q, NvtMediaState, 128),
        VMSTATE_UINT32(jpg_lut, NvtMediaState),
        VMSTATE_UINT32_V(ai_pending, NvtMediaState, 2),
        VMSTATE_UINT32_V(ai_res, NvtMediaState, 2),
        VMSTATE_VBUFFER_UINT32(ai_regs, NvtMediaState, 2, NULL, size),
        VMSTATE_UINT32_V(ive_done, NvtMediaState, 3),
        VMSTATE_UINT32_V(venc_id, NvtMediaState, 4),
        VMSTATE_UINT32_V(venc_dump_off, NvtMediaState, 4),
        VMSTATE_UINT32_V(venc_dump_cnt, NvtMediaState, 4),
        VMSTATE_UINT32_V(venc_dump_dst, NvtMediaState, 4),
        VMSTATE_UINT32_V(venc_bslen, NvtMediaState, 4),
        VMSTATE_BOOL_V(venc_coding, NvtMediaState, 4),
        VMSTATE_UINT32_V(direct_out, NvtMediaState, 5),
        VMSTATE_BOOL_V(direct_frame, NvtMediaState, 6),
        VMSTATE_UINT8_ARRAY_V(jpg68_hdr, NvtMediaState, 1024, 7),
        VMSTATE_UINT32_V(jpg68_hdr_bits, NvtMediaState, 7),
        VMSTATE_UINT32_V(jpg68_skip, NvtMediaState, 7),
        VMSTATE_UINT32_V(venc_end, NvtMediaState, 8),
        VMSTATE_UINT32_V(venc_next, NvtMediaState, 8),
        VMSTATE_UINT32_V(scene, NvtMediaState, 9),
        VMSTATE_END_OF_LIST()
    },
    .subsections = (const VMStateDescription * const []) {
        &vmstate_nvt_media_jpg_dec,
        &vmstate_nvt_media_ll_hi,
        NULL
    }
};

static bool nvt_media_get_x264(Object *obj, Error **errp)
{
    return nvt_h26x_codes(true);
}

static bool nvt_media_get_x265(Object *obj, Error **errp)
{
    return nvt_h26x_codes(false);
}

static void nvt_media_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    /*
     * Whether the H.26x engines code real pictures (x264 / x265 at build
     * time) or write filler slices; the value in the text too, since
     * -device help prints no getter's value.
     */
    object_class_property_add_bool(klass, "x264", nvt_media_get_x264, NULL);
    object_class_property_set_description(klass, "x264",
        nvt_h26x_codes(true) ? "read-only, on: H.264 pictures coded" :
                               "read-only, off: H.264 filler slices");
    object_class_property_add_bool(klass, "x265", nvt_media_get_x265, NULL);
    object_class_property_set_description(klass, "x265",
        nvt_h26x_codes(false) ? "read-only, on: H.265 pictures coded" :
                                "read-only, off: H.265 filler slices");
    dc->realize = nvt_media_realize;
    dc->unrealize = nvt_media_unrealize;
    device_class_set_legacy_reset(dc, nvt_media_reset);
    device_class_set_props(dc, nvt_media_properties);
    dc->vmsd = &vmstate_nvt_media;
}

static const TypeInfo nvt_media_info = {
    .name = TYPE_NVT_MEDIA,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(NvtMediaState),
    .class_init = nvt_media_class_init,
};

static void nvt_media_register_types(void)
{
    type_register_static(&nvt_media_info);
}

type_init(nvt_media_register_types)
