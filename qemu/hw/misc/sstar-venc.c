/*
 * SigmaStar Ifado video encoder (VENC), at its firmware interface.
 *
 * The encoder is a RISC-V core running firmware that sstar_mi.ko carries
 * and loads, in front of the encoding hardware.  The driver reaches it
 * through 32-bit registers in two blocks (sstar_mi.ko HalVencIos*,
 * HalVencIsrHandlerPartA; the DTB's "vpu-bit" at 0x1F34D000 is the third
 * 1 KiB of this window):
 *
 *   0x1F34C800  RISC control ("ctrl"): +0x80 control, +0x78 firmware
 *               state [3:0], +0x88 status, +0x134 boot handshake, the
 *               firmware's boot addresses at +0xB0..+0xDC
 *   0x1F34CC00  encoder ("enc"): +0x60 interrupt status, +0x64 its clear,
 *               +0x80..+0x94 the firmware image's base and size
 *
 * Boot (HalVencIosFirmWareInit): the driver waits for ctrl+0x134 bit 4,
 * sets its bit 0, then waits for ctrl+0x80 bit 1 with ctrl+0x78 [3:0] = 2,
 * the firmware running.  Here bit 4 is set from reset and the firmware
 * runs as soon as it is started.
 *
 * Jobs (HalVencIosFire): eight mailbox slots at ctrl+0x00, +0x0C ..
 * +0x54, three words each.  The driver picks the next slot whose word 0
 * bit 0 (busy) is clear, writes word 2 (the job's register program, an
 * MIU address in 16-byte units: (value, register offset) pairs for the
 * encoder hardware), word 1, then word 0 with bit 0 set.  The firmware
 * takes the job and, when the frame is encoded, writes the result block
 * (the program's register 0x1088, same units) and raises an interrupt
 * (HalVencIsrHandlerPartA, _VencWrapperIsrProcess) in enc+0x60, which
 * enc+0x64 clears (the bits are below); ctrl+0x88 [13:8] is the
 * channel, ctrl+0x210 the bitstream's size in bits, enc+0x258 and
 * ctrl+0x208 its start and end (16-byte units).
 * Slot word 0 [29:24] is the job's encoder context (one per stream),
 * which the completion reports in ctrl+0x88 [13:8].  The status block
 * (HalMfeOpsEncDone, checked by HalVencDpbDoneFrame) holds the last
 * 16-byte units written, each of which must lie in the buffer the
 * program gives: words 0x48 and 0x4C the reconstructed luma and chroma
 * (registers 0x170..0x17C and 0x18C..0x198), 0x34 and 0x38 two side
 * planes (0x150..0x15C, 0x160..0x16C), 0x2C the bitstream (0x1118 ..
 * 0x111C).  The program's end registers are inclusive.  Here the planes
 * are reported full.  Word 0x44 is taken for the frame's size in bits.
 *
 * Ifliegen ("cmd-ring", mi_venc.ko DRV_VENC_CTX_TriggerTopRiscCmd) has the
 * same boot handshake but no job slots: commands are 0x1B40-byte entries
 * of a six-entry ring in DRAM, its indexes counting to 12 (a 0x180-byte
 * header, then the encoder
 * context), ctrl+0x04 the host's write index and ctrl+0x08 the firmware's
 * read index; a synchronous command sets ctrl+0x18 bit 0, which the
 * firmware clears when done, and the host rings the firmware through RIU
 * 0x1F201004.  Once started the firmware reports 2 (running) in ctrl+0x14
 * (DRV_VENC_TOP_RiscHostFwInit).  The ring's MIU address is the first word
 * the host writes to ctrl+0x04 (DRV_VENC_DEV_Init), indexes after.  The
 * six entries, then the synchronous command's buffer, then the result
 * blocks, 0x180 bytes a task, two tasks a stream (header byte 1),
 * whose status (+0x160) the host sets to 1 when it queues the picture.
 *
 * An entry's header: +0x00 the stream, +0x01 its task, +0x02 set on the
 * first picture, +0x10 the command (8 encode), +0x4C the luma stride,
 * +0x58 the luma's MIU address, +0x64/+0x70 the chroma's, +0xD0 the
 * bitstream ring's control block (+0x00 its MIU base, +0x08 size, +0x40
 * the firmware's write offset, where the next picture goes).  In the
 * context: +0x19C the codec (1 H.264, 2 H.265), +0xFC4/+0xFC6 the width
 * and height, +0x1014 the GOP, which the firmware counts: the host only asks
 * for an I picture out of turn (+0x03).  The encode writes the picture into
 * the ring and its result block (MI_VENC_WRAPPER_EncodeFrameDone,
 * CheckInstanceStatus, MI_VENC_PASS_DequeueInputTask): +0x00 0 (1-3 have MI
 * drop the picture), +0x0B nonzero for a picture out (0 leaves the pass
 * waiting for output, its "output buff is too small"), +0x0C the picture's
 * place in its GOP, +0x10 the stream's MIU address, +0x18 its size in bits,
 * +0x94 and +0x98 its type and the next one's (0 IDR, 2 P), +0x160 the
 * status, 2 done (7 an error).  The firmware then
 * moves ctrl+0x08 on and tells the host with message 9 in ctrl+0x10
 * [23:16] on its interrupt (DRV_VENC_TOP_RiscHostReciveMbx), a picture's
 * time apart; MI reads the result and takes the stream from the ring.
 * Messages 1 and 3 (from 5) are "output buffer full", not modelled.
 *
 * At start the ring holds the firmware's parameters instead (magic
 * 0xF1F2F3FA, then 24-byte buffer descriptors), and the firmware fills one
 * of the buffers with its default rate control for each codec.  mi_venc
 * gives a new channel those (DRV_VENC_RC_GetHalDefaultParam); zeroes
 * fail its own check of a VBR channel's parameters.
 *
 * The picture is coded as the other models' are: I and P slices of the
 * model's encoders, which only the stream structure has in common with the
 * firmware's.
 *
 * To reconfigure (HalVencIosFirmWareDeInit) the driver writes enc+0x248
 * bit 0, waits for the firmware state ctrl+0x78 [3:0] = 8 (stopped),
 * resets the core through ctrl+0x80 and boots the firmware again.
 *
 * The driver then polls the status block (the program's register
 * 0x10BC; HalVencOpsCheckStatus): byte 0x23 set means done, with byte
 * 0x18 [3:0] the outcome: 7 an error (HalVencOpsEncDone warns "src" and
 * the driver resets the encoder), 5 a slice, others a frame.
 *
 * What a job encodes, from its program: register 0xA0 the picture's
 * height << 16 | width, 0xBC bit 8 an I frame (the driver keeps the GOP),
 * 0x1080 bit 1 H.265 (the MHE engine) rather than H.264.  The bitstream
 * goes into the ring of registers 0x1118..0x111C, from the write pointer
 * 0x1128; the hardware writes whole access units, headers included (the
 * driver writes nothing into the ring itself).  The source picture
 * (0x1258/0x125C) is a ring the scaler fills a few lines at a time, so
 * it is never whole in memory.
 *
 * The stream's destination is the output buffer the driver hands the
 * firmware after each frame (HalVencIosAddOutBuffer: ctrl+0x208 its
 * start and ctrl+0x20C its size, both in 16-byte units, the size less
 * one, then ctrl+0x204 = 1), for the context it was just told of
 * (ctrl+0x88): a record of the channel's MI ring pool.  The frame goes
 * there too, and the completion reports it in enc+0x258 and ctrl+0x208
 * (start and end) and ctrl+0x210 (bits).  The frame done is enc+0x60 bit
 * 0, MI's FRM_DONE; the ISR turns bit 5 into a buffer ready under run,
 * bit 6 into a slice done and bit 1 into a ring drop (the Ifliegen SDK's
 * E_MI_VENC_IMPL_* names), none of which hands the stream to MI_VENC_
 * GetStream.  The ISR clears the status and then uses the shared
 * registers (the done's end, the next output buffer), so the next done
 * is reported a little later.
 *
 * Here a job completes "done-us" (by default 10 ms) after it is fired,
 * each on its own deadline.  Built with libavcodec (and its
 * libx264 and libx265 encoders), the model encodes the test pattern of
 * sstar-pattern.h (the OpenIPC logo on navy, a dot sliding beneath it) at
 * the job's size and codec, an IDR where the driver asks for an I frame.
 * The frame is encoded when the job is fired, with the virtual clock
 * stopped: libx265 takes tens of milliseconds a frame, and a guest that
 * ran on meanwhile would queue the channel's next frame onto the ring-pool
 * record of the one in flight.  "dump" names a host file prefix that
 * each stream's elementary stream is appended to (PREFIX-ctxN.h264 or
 * .h265).  Without libavcodec, or
 * when the encoder fails, the frame is an access unit delimiter.
 *
 * "trace" logs every access.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qemu/units.h"
#include "system/address-spaces.h"
#include "system/cpu-timers.h"
#include "system/dma.h"
#include "hw/irq.h"
#include "hw/misc/sstar-gop.h"
#include "hw/misc/sstar-ifado-isp.h"
#include "hw/misc/sstar-riu.h"
#include "hw/misc/sstar-cabac.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#ifdef SSTAR_VENC_LIBAVCODEC
#include <libavcodec/avcodec.h>
#include <libavutil/opt.h>
#include "aw-vinc-logo.h"
#include "hw/misc/sstar-pattern.h"
#endif

#include "hevc-enc.h"
#include "hantro-h264.h"

#define TYPE_SSTAR_VENC "sstar-venc"
OBJECT_DECLARE_SIMPLE_TYPE(SstarVencState, SSTAR_VENC)

#define VENC_SIZE           0x800
#define CTRL                0x000       /* 0x1F34C800 */
#define ENC                 0x400       /* 0x1F34CC00 */

#define CTRL_CONTROL        (CTRL + 0x80)
#define CTRL_FW_STATE       (CTRL + 0x78)
#define CTRL_BOOT           (CTRL + 0x134)

#define SLOTS               8
#define IFL_SYNC_CMD        0x18        /* Ifliegen: bit 0, a command pending */
#define IFL_FW_STATE        0x14        /* Ifliegen: the firmware's state */
#define IFL_FW_RUNNING      2
#define IFL_FW_DEINIT       4           /* the host's request to stop */
#define IFL_FW_STOPPED      5
#define IFL_FW_SUSPEND      6
#define IFL_FW_SLEEPING     0xF7
#define IFL_WR_IDX          0x04        /* the host's write index; first, the ring */
#define IFL_RD_IDX          0x08        /* the firmware's read index */
#define IFL_MBOX            0x10        /* the firmware's message to the host */
#define IFL_ENTRY           0x1B40      /* a command: header 0x180, context */
#define IFL_ENTRY_HEADERS   0x02        /* parameter sets: the first picture */
#define IFL_ENTRY_FORCE_I   0x03        /* the host asks for an I picture */
#define IFL_GOP             0x1014      /* pictures from an IDR to the next */
#define IFL_ENTRY_YUV       0x04        /* the scaled-down picture is wanted */
#define IFL_YUV_W           0x16
#define IFL_YUV_H           0x18
#define IFL_YUV_STRIDE_Y    0xF66
#define IFL_YUV_STRIDE_C    0xF68
#define IFL_YUV_Y           0xF70       /* 64-bit addresses */
#define IFL_YUV_C           0xF78
#define IFL_YUV_SIZE_Y      0xF80
#define IFL_YUV_SIZE_C      0xF84
#define IFL_RGN_LIST        0x118       /* the picture's overlays */
#define IFL_RGN_BYTES       0x12C
#define IFL_INIT_MAGIC      0xF1F2F3FA  /* start-up parameters, at the ring */
#define IFL_INIT_RC_SIZE    0x1E8       /* the default rate control's buffer */
#define IFL_INIT_RC_ADDR    0x1F8
#define IFL_RC_PARAM        0xC80       /* one codec's: H.264, then H.265 */
#define IFL_RC_CODEC        0xA05
#define IFL_ENTRIES         6
#define IFL_IDX_WRAP        12
#define IFL_TASK            0x180       /* a task's result block */
#define IFL_RING_WR         0x40        /* ring control: the write offset */
#define IFL_TASKS           2
#define IFL_CTXS            8
#define IFL_CMD_ENCODE      8
#define IFL_MSG_DONE        9           /* the picture */
#define IFL_RES_POC         0x0C        /* 16 bits, in the result block */
#define IFL_RES_TYPE        0x94        /* the picture's reference type */
#define IFL_RES_NEXT_TYPE   0x98        /* the next one's */
#define IFL_TYPE_IDR        0
#define IFL_TYPE_P          2           /* BASE_P_REFBYBASE */
#define IFL_STATUS_DONE     2
#define IFL_STATUS_ERROR    7           /* CheckInstanceStatus: failed */
#define IFL_OUT_MAX         (16 * MiB)  /* an 8192x8192 picture's room */
#define IFL_QP              30
#define IFL_PIC_NS          (5 * 1000 * 1000)   /* a picture's time */
#define SLOT_STRIDE         0x0C
#define SLOT_BUSY           (1u << 0)
#define CTRL_DONE_INFO      (CTRL + 0x88)
#define ENC_INT_STATUS      (ENC + 0x60)
#define ENC_INT_CLEAR       (ENC + 0x64)
/*
 * enc+0x60 bits as HalVencIsrHandlerPartA turns them into MI events (the
 * Ifliegen SDK's E_MI_VENC_IMPL_*): bit 0 a frame done (FRM_DONE), bit 5
 * a buffer ready under run, bit 6 a slice done, bit 1 a ring drop.
 */
#define INT_FRAME_DONE      (1u << 0)
#define INT_OUT_FULL        (1u << 5)
#define INT_DONE_ANY        0x63u
#define CTRL_OUT_ADD        (CTRL + 0x204)  /* 1: an output buffer */
#define CTRL_BS_END         (CTRL + 0x208)  /* and its start; the end */
#define CTRL_OUT_LIMIT      (CTRL + 0x20C)  /* its size in units, less 1 */
#define CTRL_BS_BITS        (CTRL + 0x210)
#define CONTEXTS            64
#define REPORT_GAP_NS       2000000     /* between an ISR and the next done */
#define ENC_BS_START        (ENC + 0x258)
#define PROG_SIZE           0x00A0      /* height << 16 | width */
#define PROG_FRAME          0x00BC      /* bit 8: an I frame */
#define FRAME_I             (1u << 8)
#define PROG_OUTPUT         0x0300      /* Ifado */
#define   OUTPUT_WHAT(v)    (((v) >> 5) & 3)
#define   OUTPUT_DOWN_ONLY  2           /* 0: both, 1: the stream */
#define PROG_CODEC          0x1080      /* bit 1: H.265, else H.264 */
#define CODEC_H265          (1u << 1)
#define PROG_RESULT         0x1088      /* program register: result block */
#define PROG_BS             0x1118      /* the bitstream ring, inclusive */
#define PROG_BS_LIMIT       0x111C
#define PROG_BS_WPTR        0x1128      /* where this frame starts */
#define PROG_STATUS         0x10BC      /* program register: status block */
#define STATUS_CODE         0x18
#define STATUS_VALID        0x23
#define STATUS_FRAME        1
#define RESULT_BYTES        0x190
#define STATUS_BS_END       0x2C        /* last bitstream unit written */
#define PROG_AUX_END        0x15C
#define STATUS_SUB_Y        0x34
#define STATUS_SUB_C        0x38
#define PROG_SUB_C_END      0x16C
#define STATUS_BITS         0x44
#define STATUS_REC_Y        0x48
#define STATUS_REC_C        0x4C
#define PROG_REC_Y_END      0x17C
#define PROG_REC_C_END      0x198
#define BS_BYTES            64          /* the placeholder frame */
#define BS_MAX              (4 * 1024 * 1024)
#define ENCODERS            4           /* streams encoded at once */
#define PROG_SRC_Y          0x1258
#define PROG_SRC_C          0x125C
#define PROG_SRC_PITCH      0x1254      /* chroma << 16 | luma, bytes */
#define PROG_FRAME_CFG      0x00D4      /* the firmware's frame parameters */
#define   FRAME_CFG_LIST    0x106       /* first and last + 1 of a CMDQ list */
#define PROG_REF            0x008C      /* 0 in an IDR (Ifado) */
#define PROG_DOWN_CTRL      0xB048      /* Ifado's second output, NV12 */
#define DOWN_EN             (1u << 0)
#define PROG_DOWN_SIZE      0xB078      /* width << 16 | height */
#define PROG_DOWN_PITCH     0xB07C      /* luma << 16 | chroma, bytes */
#define PROG_DOWN_Y         0xB080
#define PROG_DOWN_C         0xB084
#define SLOT_HANDSHAKE      (1u << 30)  /* the scaler is still writing */
#define IFORD_PROG_SRC_Y    0x1210      /* frame mode: NV12 in DRAM */
#define IFORD_PROG_SRC_C    0x1214
#define IFORD_PROG_OUT      0x0208      /* the stream, 16-byte units */
#define IFORD_PROG_OUT_SIZE 0x020C      /* less one */
#define IFORD_PROG_STATUS   0x10A8
#define IFORD_STATUS_REC    0x58
#define IFORD_PROG_RESULT   0x1074
#define PROG_SCAN           0x2000      /* bytes of program searched */
#define SS_DRAM_BASE        0x20000000

#define BOOT_START          (1u << 0)
#define BOOT_READY          (1u << 4)
#define CONTROL_RUNNING     (1u << 1)
#define FW_STATE_RUN        2
#define FW_STATE_HALTED     8
#define ENC_HALT            (ENC + 0x248)   /* 1: stop the firmware */

/* A fired job's frame, encoded, waiting for its completion. */
typedef struct SstarVencWork {
    int n;                      /* its slot */
    int ctx;
    bool h265, intra;
    int width, height;
    uint32_t prog;
    uint8_t *out;
    size_t len;
} SstarVencWork;

typedef struct SstarVencReport {
    uint8_t n;
    uint32_t irq;
} SstarVencReport;

struct SstarVencState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    uint32_t regs[VENC_SIZE / 4];
    bool running;
    bool halted;
    uint8_t pending;            /* slots taken, not yet done */
    uint8_t done;               /* slots with reports outstanding */
    SstarVencReport rq[2 * SLOTS];  /* the reports, in order */
    uint32_t rq_head, rq_len;
    uint32_t out_base[CONTEXTS];    /* each context's output buffer */
    uint32_t out_units[CONTEXTS];
    uint64_t out_valid;
    uint32_t bs[SLOTS];         /* each done slot's bitstream start */
    uint32_t bytes[SLOTS];      /* and size */
    uint8_t ctx[SLOTS];         /* and its encoder context */
    int64_t due[SLOTS];         /* each pending slot's completion time */
    QEMUTimer *job;
    QEMUTimer *next;            /* reports the next done, after an ISR */
#ifdef SSTAR_VENC_LIBAVCODEC
    struct SstarVencEncoder {
        int ctx;                /* -1: free */
        bool h265;
        int width, height;
        int64_t frames;
        uint64_t used;          /* for replacement */
        AVCodecContext *c;
        AVFrame *pic;
        AVPacket *pkt;
        FILE *dump;
    } enc[ENCODERS];
    uint64_t uses;
    SstarVencWork *ready[SLOTS];    /* each submitted slot's frame */
#endif

    uint32_t done_us;
    char *dump;
    bool trace;
    bool iford;
    bool ifado;                 /* the picture is the job's source */
    uint32_t ticket[SLOTS];     /* the scaler frame a job waits for */
    uint8_t *rest[SLOTS];       /* a job's stream beyond its buffer */
    uint32_t rest_len[SLOTS], rest_pos[SLOTS];
    bool cmd_ring;              /* Ifliegen's firmware ABI */
    /* the firmware's state, cmd-ring */
    uint32_t ifl_ring;          /* the command ring's MIU address */
    uint32_t ifl_rd, ifl_wr;    /* the firmware's and the host's index */
    uint32_t ifl_ticket[IFL_ENTRIES];   /* the scaler's frame a command wants */
    uint32_t ifl_pics[IFL_CTXS];
    bool ifl_restart[IFL_CTXS];     /* the next picture an IDR */
    HevcEncRef *ifl_ref[IFL_CTXS];
    H264Enc ifl_h264[IFL_CTXS];
    QEMUTimer *ifl_timer;
    /* the encoder's scaled-down picture, NV12, till its consumer takes it */
    uint8_t *ifl_yuv;
    uint64_t ifl_yuv_addr;
    uint32_t ifl_yuv_w, ifl_yuv_h;
    uint32_t ifl_scaled;                /* commands scaled ahead of their turn */
    struct VencLite *lite[CONTEXTS];
    uint32_t ifado_pics[CONTEXTS];
    HevcEncRef *ifado_ref[CONTEXTS];
    H264Enc ifado_h264[CONTEXTS];
};

static uint32_t *venc_reg(SstarVencState *s, hwaddr off)
{
    return &s->regs[(off & (VENC_SIZE - 1)) >> 2];
}

/*
 * Iford's HalVencIsrHandlerPartA keeps the same interface with its
 * registers moved: status enc+0x4C, clear enc+0x50, the stream's start
 * enc+0x210, and the frame done is bit 25 (bits 7-24 are errors).
 */
#define IFORD_INT_STATUS    (ENC + 0x4C)
#define IFORD_INT_CLEAR     (ENC + 0x50)
#define IFORD_BS_START      (ENC + 0x210)
#define IFORD_FRAME_DONE    (1u << 25)

static uint32_t *venc_int_status(SstarVencState *s)
{
    return &s->regs[(s->iford ? IFORD_INT_STATUS : ENC_INT_STATUS) >> 2];
}

static void sstar_venc_update_irq(SstarVencState *s)
{
    qemu_set_irq(s->irq, !!*venc_int_status(s));
}

static hwaddr venc_dram(uint32_t miu16)
{
    hwaddr a = sstar_miu_xlate((hwaddr)miu16 << 4);

    return a < SS_DRAM_BASE ? SS_DRAM_BASE + a : a;
}

/* The register a job's program sets, or 0. */
/*
 * A buffer as a bus master sees it: contiguous in MIU addresses, which on
 * Iford are the MMU's and scattered over DRAM a page at a time.
 */
static void venc_mem(uint32_t miu16, uint64_t off, void *buf, size_t len,
                     bool write)
{
    sstar_miu_rw_cpu(((uint64_t)miu16 << 4) + off, buf, len, write);
}

/* prog, as everywhere: the program's MIU address, in 16-byte units */
static uint32_t venc_prog_reg(uint32_t prog, uint32_t reg)
{
    uint32_t pair[2];
    hwaddr i;

    for (i = 0; i < PROG_SCAN; i += 8) {
        venc_mem(prog, i, pair, sizeof(pair), false);
        if (le32_to_cpu(pair[1]) == reg) {
            return le32_to_cpu(pair[0]);
        }
    }
    return 0;
}

static void venc_dump_prog(uint32_t prog)
{
    uint32_t pair[2];
    int i;

    for (i = 0; i < PROG_SCAN; i += 8) {
        venc_mem(prog, i, pair, sizeof(pair), false);
        if (!pair[0] && !pair[1]) {
            break;
        }
        qemu_log("sstar-venc: prog %04x = %08x\n", le32_to_cpu(pair[1]),
                 le32_to_cpu(pair[0]));
    }
}

/* Report the next finished job, if the last one has been taken. */
static void sstar_venc_report(SstarVencState *s)
{
    int n;
    uint32_t irq;

    if (!s->rq_len ||
        (*venc_int_status(s) & (INT_DONE_ANY | IFORD_FRAME_DONE)) ||
        timer_pending(s->next)) {
        return;
    }
    n = s->rq[s->rq_head].n;
    irq = s->rq[s->rq_head].irq;
    s->rq_head = (s->rq_head + 1) % ARRAY_SIZE(s->rq);
    s->rq_len--;
    s->regs[CTRL_DONE_INFO >> 2] = (s->regs[CTRL_DONE_INFO >> 2] &
                                    ~(0x3Fu << 8)) | (s->ctx[n] << 8);
    if (irq == INT_FRAME_DONE) {
        s->regs[CTRL_BS_BITS >> 2] = s->bytes[n] * 8;
        s->regs[(s->iford ? IFORD_BS_START : ENC_BS_START) >> 2] = s->bs[n];
        s->regs[CTRL_BS_END >> 2] = s->bs[n] + DIV_ROUND_UP(s->bytes[n], 16);
    } else if (irq == INT_OUT_FULL) {
        s->regs[CTRL_BS_BITS >> 2] = s->bytes[n] * 8;
        s->regs[CTRL_BS_END >> 2] = s->bs[n];
    }
    *venc_int_status(s) |= s->iford && irq == INT_FRAME_DONE ?
                           IFORD_FRAME_DONE : irq;
    sstar_venc_update_irq(s);
}

/* Queue a done report; the ISR takes them one at a time. */
static void venc_queue_report(SstarVencState *s, int n, uint32_t irq)
{
    if (s->rq_len < ARRAY_SIZE(s->rq)) {
        s->rq[(s->rq_head + s->rq_len) % ARRAY_SIZE(s->rq)].n = n;
        s->rq[(s->rq_head + s->rq_len) % ARRAY_SIZE(s->rq)].irq = irq;
        s->rq_len++;
    }
}

#ifdef SSTAR_VENC_LIBAVCODEC
static void venc_encoder_close(struct SstarVencEncoder *e)
{
    avcodec_free_context(&e->c);
    av_frame_free(&e->pic);
    av_packet_free(&e->pkt);
    if (e->dump) {
        fclose(e->dump);
        e->dump = NULL;
    }
    e->ctx = -1;
}

/* The encoder of a stream, (re)opened for its codec and size, or NULL. */
static struct SstarVencEncoder *venc_encoder(SstarVencState *s, int ctx,
                                             bool h265, int w, int h)
{
    struct SstarVencEncoder *e = NULL;
    const AVCodec *codec;
    int i;

    for (i = 0; i < ENCODERS; i++) {
        if (s->enc[i].ctx == ctx) {
            e = &s->enc[i];
            break;
        }
    }
    if (e && (e->h265 != h265 || e->width != w || e->height != h)) {
        venc_encoder_close(e);
    }
    if (!e) {
        e = &s->enc[0];
        for (i = 0; i < ENCODERS; i++) {
            if (s->enc[i].ctx < 0) {
                e = &s->enc[i];
                break;
            }
            if (s->enc[i].used < e->used) {
                e = &s->enc[i];
            }
        }
        if (e->ctx >= 0) {
            venc_encoder_close(e);
        }
    }
    e->used = ++s->uses;
    if (e->c) {
        return e;
    }
    codec = avcodec_find_encoder_by_name(h265 ? "libx265" : "libx264");
    if (!codec || w < 16 || h < 16 || w > 8192 || h > 8192) {
        return NULL;
    }
    e->c = avcodec_alloc_context3(codec);
    e->pic = av_frame_alloc();
    e->pkt = av_packet_alloc();
    if (!e->c || !e->pic || !e->pkt) {
        venc_encoder_close(e);
        return NULL;
    }
    e->c->width = w;
    e->c->height = h;
    e->c->pix_fmt = AV_PIX_FMT_YUV420P;
    e->c->time_base = (AVRational){ 1, 25 };
    e->c->framerate = (AVRational){ 25, 1 };
    e->c->gop_size = 1000;      /* the driver asks for the I frames */
    e->c->max_b_frames = 0;
    if (!h265) {
        e->c->thread_count = 1; /* a slice a thread otherwise */
    }
    av_opt_set(e->c->priv_data, "preset", "ultrafast", 0);
    av_opt_set(e->c->priv_data, "tune", "zerolatency", 0);
    av_opt_set(e->c->priv_data, "crf", "30", 0);
    av_opt_set(e->c->priv_data, "forced-idr", "1", 0);
    av_opt_set(e->c->priv_data, h265 ? "x265-params" : "x264-params",
               h265 ? "repeat-headers=1:log-level=error"
                    : "repeat-headers=1", 0);
    if (avcodec_open2(e->c, codec, NULL) < 0) {
        venc_encoder_close(e);
        return NULL;
    }
    e->pic->format = AV_PIX_FMT_YUV420P;
    e->pic->width = w;
    e->pic->height = h;
    if (av_frame_get_buffer(e->pic, 0) < 0) {
        venc_encoder_close(e);
        return NULL;
    }
    e->ctx = ctx;
    e->h265 = h265;
    e->width = w;
    e->height = h;
    e->frames = 0;
    if (s->dump && *s->dump) {
        g_autofree char *name = g_strdup_printf("%s-ctx%d.%s", s->dump, ctx,
                                                h265 ? "h265" : "h264");

        e->dump = fopen(name, "ab");
    }
    return e;
}

/* The test pattern of sstar-pattern.h, the other targets' picture. */
static void venc_pattern(AVFrame *f, int64_t frame)
{
    int w = f->width, h = f->height, x, y;
    uint8_t yuv[3];

    av_frame_make_writable(f);
    for (y = 0; y < h; y++) {
        uint8_t *py = f->data[0] + y * f->linesize[0];
        uint8_t *pu = f->data[1] + y / 2 * f->linesize[1];
        uint8_t *pv = f->data[2] + y / 2 * f->linesize[2];

        for (x = 0; x < w; x++) {
            sstar_pattern_pixel(frame, w, h, x, y, yuv);
            py[x] = yuv[0];
            if (!((x | y) & 1)) {
                pu[x / 2] = yuv[1];
                pv[x / 2] = yuv[2];
            }
        }
    }
}

static void venc_picture(AVFrame *f, const uint8_t *y, const uint8_t *uv,
                         int pitch)
{
    int l, x;

    av_frame_make_writable(f);
    for (l = 0; l < f->height; l++) {
        memcpy(f->data[0] + l * f->linesize[0], y + l * pitch, f->width);
    }
    for (l = 0; l < f->height / 2; l++) {
        for (x = 0; x < f->width / 2; x++) {
            f->data[1][l * f->linesize[1] + x] = uv[l * pitch + 2 * x];
            f->data[2][l * f->linesize[2] + x] = uv[l * pitch + 2 * x + 1];
        }
    }
}

/* Encode a job's frame into w->out: y (NV12), or the pattern without. */
/* The coder writes four-byte start codes everywhere, the libraries mix. */
static void venc_append(GByteArray *au, const uint8_t *p, size_t len)
{
    size_t i, from = 0;

    for (i = 0; i + 3 <= len; i++) {
        if (p[i] || p[i + 1] || p[i + 2] != 1) {
            continue;
        }
        if (!i || p[i - 1]) {
            g_byte_array_append(au, p + from, i - from);
            g_byte_array_append(au, (const uint8_t *)"", 1);
            from = i;
        }
        i += 2;
    }
    g_byte_array_append(au, p + from, len - from);
}

static void venc_encode(SstarVencState *s, SstarVencWork *w,
                        const uint8_t *y, const uint8_t *uv, int pitch)
{
    int64_t t0 = qemu_clock_get_us(QEMU_CLOCK_REALTIME), t1;
    struct SstarVencEncoder *e;
    GByteArray *au;

    e = venc_encoder(s, w->ctx, w->h265, w->width, w->height);
    t1 = qemu_clock_get_us(QEMU_CLOCK_REALTIME);
    if (!e) {
        return;
    }
    if (y) {
        venc_picture(e->pic, y, uv, pitch);
    } else {
        venc_pattern(e->pic, e->frames);
    }
    e->pic->pts = e->frames++;
    e->pic->pict_type = w->intra ? AV_PICTURE_TYPE_I : AV_PICTURE_TYPE_NONE;
    if (avcodec_send_frame(e->c, e->pic) < 0) {
        return;
    }
    au = g_byte_array_new();
    while (avcodec_receive_packet(e->c, e->pkt) == 0) {
        if (au->len + e->pkt->size <= BS_MAX) {
            venc_append(au, e->pkt->data, e->pkt->size);
        }
        av_packet_unref(e->pkt);
    }
    if (e->dump && au->len) {
        fwrite(au->data, 1, au->len, e->dump);
        fflush(e->dump);
    }
    w->len = au->len;
    w->out = g_byte_array_free(au, false);
    if (s->trace) {
        qemu_log("sstar-venc: ctx %d %s %dx%d%s: %zu bytes, open %" PRId64
                 " us, encode %" PRId64 " us\n", w->ctx,
                 w->h265 ? "H.265" : "H.264", w->width, w->height,
                 w->intra ? " I" : "", w->len, t1 - t0,
                 qemu_clock_get_us(QEMU_CLOCK_REALTIME) - t1);
    }
}

#endif

/* Where the job's write pointer in the program's ring ends up. */
static uint32_t venc_ring_end(uint32_t prog, size_t len)
{
    uint32_t base = venc_prog_reg(prog, PROG_BS);
    uint32_t limit = venc_prog_reg(prog, PROG_BS_LIMIT);
    uint32_t wptr = venc_prog_reg(prog, PROG_BS_WPTR);
    uint32_t units = DIV_ROUND_UP(len, 16);

    if (!wptr || wptr < base || wptr > limit) {
        wptr = base;
    }
    return base && limit >= base ?
           base + (wptr - base + units - 1) % (limit - base + 1) :
           wptr + units - 1;
}

/*
 * Write an access unit into the bitstream ring from its write pointer;
 * the last 16-byte unit written, and the start in s->bs[n].
 */
static uint32_t venc_ring_write(SstarVencState *s, int n, uint32_t prog,
                                const uint8_t *out, size_t len)
{
    uint32_t base = venc_prog_reg(prog, PROG_BS);
    uint32_t limit = venc_prog_reg(prog, PROG_BS_LIMIT);
    uint32_t wptr = venc_prog_reg(prog, PROG_BS_WPTR);
    uint64_t start, end, ring, first;

    if (!wptr || wptr < base || wptr > limit) {
        wptr = base;
    }
    s->bs[n] = wptr;
    if (!base || limit < base) {
        return wptr + DIV_ROUND_UP(len, 16) - 1;
    }
    start = (uint64_t)wptr << 4;
    end = ((uint64_t)limit + 1) << 4;
    ring = end - ((uint64_t)base << 4);
    len = MIN(len, ring);
    first = MIN(len, end - start);
    venc_mem(wptr, 0, (void *)out, first, true);
    if (first < len) {
        venc_mem(base, 0, (void *)out + first, len - first, true);
        return base + DIV_ROUND_UP(len - first, 16) - 1;
    }
    return (start + len - 1) >> 4;
}

static void venc_done(SstarVencState *s, int n, uint32_t prog, size_t len,
                      uint32_t last);

/*
 * Ifado: write what is left of slot n's stream into an output buffer.  A
 * buffer that fills up is reported (HalVencIsrHandlerPartA's bit 5) and
 * the job goes on in the next one (HalVencIosAddOutBuffer).
 */
static void ifado_output(SstarVencState *s, int n, uint32_t base,
                         uint32_t last)
{
    size_t room = base ? ((size_t)last + 1) * 16 : SIZE_MAX;
    size_t len = MIN(s->rest_len[n] - s->rest_pos[n], room);
    uint32_t prog;

    if (base) {
        venc_mem(base, 0, s->rest[n] + s->rest_pos[n], len, true);
    }
    s->bs[n] = base;
    s->bytes[n] = len;
    s->rest_pos[n] += len;
    if (s->trace) {
        qemu_log("sstar-venc: slot %d ctx %d, %u of %u bytes at 0x%08x\n", n,
                 s->ctx[n], s->rest_pos[n], s->rest_len[n], base);
    }
    if (s->rest_pos[n] < s->rest_len[n]) {
        venc_queue_report(s, n, INT_OUT_FULL);
        sstar_venc_report(s);
        return;
    }
    len = s->rest_len[n];
    g_clear_pointer(&s->rest[n], g_free);
    prog = s->regs[(CTRL + n * SLOT_STRIDE + 8) >> 2];
    venc_done(s, n, prog, len, venc_ring_end(prog, len));
}

/* A job waits for an output buffer, and the engine with it. */
static bool ifado_waits(SstarVencState *s)
{
    int n;

    for (n = 0; n < SLOTS; n++) {
        if (s->rest[n]) {
            return true;
        }
    }
    return false;
}

static void ifado_drop_output(SstarVencState *s)
{
    int n;

    for (n = 0; n < SLOTS; n++) {
        g_clear_pointer(&s->rest[n], g_free);
    }
}

/* A job's frame is encoded: write it out and report the slot done. */
static void venc_finish(SstarVencState *s, int n, uint32_t prog,
                        const uint8_t *out, size_t len)
{
    uint8_t placeholder[BS_BYTES];
    uint32_t last;

    if (!len) {
        /* an access unit delimiter, then filler */
        static const uint8_t aud264[] = { 0, 0, 0, 1, 0x09, 0xF0 };
        static const uint8_t aud265[] = { 0, 0, 0, 1, 0x46, 0x01, 0x50 };
        bool h265 = venc_prog_reg(prog, PROG_CODEC) & CODEC_H265;

        memset(placeholder, 0, sizeof(placeholder));
        memcpy(placeholder, h265 ? aud265 : aud264,
               h265 ? sizeof(aud265) : sizeof(aud264));
        out = placeholder;
        len = sizeof(placeholder);
    }
    s->bytes[n] = len;
    if (s->ifado) {
        g_free(s->rest[n]);
        s->rest[n] = g_memdup2(out, len);
        s->rest_len[n] = len;
        s->rest_pos[n] = 0;
        ifado_output(s, n, venc_prog_reg(prog, IFORD_PROG_OUT),
                     venc_prog_reg(prog, IFORD_PROG_OUT_SIZE));
        return;
    }
    if (s->iford) {
        /* the job's own output buffer, regs 0x208/0x20C; no ring */
        uint32_t base = venc_prog_reg(prog, IFORD_PROG_OUT);
        size_t room = ((size_t)venc_prog_reg(prog, IFORD_PROG_OUT_SIZE) + 1) * 16;

        len = MIN(len, room);
        s->bytes[n] = len;
        s->bs[n] = base;
        venc_mem(base, 0, (void *)out, len, true);
        last = base + DIV_ROUND_UP(len, 16) - 1;
    } else {
        last = venc_ring_write(s, n, prog, out, len);
    }
    /*
     * The frame's stream goes to the output buffer the driver gave its
     * context (HalVencIosAddOutBuffer, a record of the channel's MI ring
     * pool), which is what the completion reports; the status block keeps
     * the program's own ring, which HalVencDpbDoneFrame checks.  A
     * context's first frame, before any, is reported in the ring.
     */
    if (!s->iford && (s->out_valid & (1ull << s->ctx[n]))) {
        int c = s->ctx[n];
        size_t room = (size_t)s->out_units[c] * 16;

        s->out_valid &= ~(1ull << c);
        len = MIN(len, room);
        s->bytes[n] = len;
        s->bs[n] = s->out_base[c];
        venc_mem(s->out_base[c], 0, (void *)out, len, true);
    }
    venc_done(s, n, prog, len, last);
}

/* Fill in the job's status and report slot n done. */
static void venc_done(SstarVencState *s, int n, uint32_t prog, size_t len,
                      uint32_t last)
{
    uint32_t *w0 = &s->regs[(CTRL + n * SLOT_STRIDE) >> 2];
    uint32_t res, st;

    res = venc_prog_reg(prog, s->iford ? IFORD_PROG_RESULT : PROG_RESULT);
    st = venc_prog_reg(prog, s->iford ? IFORD_PROG_STATUS : PROG_STATUS);
    if (st) {
        uint8_t code = STATUS_FRAME, valid = 1;
        uint32_t w[3] = {
            cpu_to_le32(len * 8),
            cpu_to_le32(venc_prog_reg(prog, PROG_REC_Y_END) - 1),
            cpu_to_le32(venc_prog_reg(prog, PROG_REC_C_END) - 1),
        };
        uint32_t sub[2] = {
            cpu_to_le32(venc_prog_reg(prog, PROG_AUX_END) - 1),
            cpu_to_le32(venc_prog_reg(prog, PROG_SUB_C_END) - 1),
        };
        uint32_t bs_end = cpu_to_le32(last);

        venc_mem(st, STATUS_BITS, w, sizeof(w), true);
        if (s->iford) {
            /* HalMfeOpsEncDone: the reconstruction's ends are further on */
            venc_mem(st, IFORD_STATUS_REC, &w[1], 8, true);
        }
        venc_mem(st, STATUS_BS_END, &bs_end, 4, true);
        venc_mem(st, STATUS_SUB_Y, sub, sizeof(sub), true);
        venc_mem(st, STATUS_CODE, &code, 1, true);
        venc_mem(st, STATUS_VALID, &valid, 1, true);
    }
    if (res) {
        uint32_t bytes = cpu_to_le32(len);

        venc_mem(res, RESULT_BYTES, &bytes, 4, true);
    }
    if (s->trace) {
        qemu_log("sstar-venc: %" PRId64 " ms slot %d done, ctx %d, %zu bytes"
                 " at 0x%08" PRIx64 ", program 0x%08" PRIx64 "\n",
                 qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL), n, s->ctx[n], len,
                 (uint64_t)venc_dram(s->bs[n]), (uint64_t)venc_dram(prog));
    }
    *w0 &= ~SLOT_BUSY;
    venc_queue_report(s, n, INT_FRAME_DONE);
    sstar_venc_report(s);
}



#ifdef SSTAR_VENC_LIBAVCODEC
/*
 * Encode a job's frame as it is fired, with the virtual clock stopped:
 * the hardware takes a few milliseconds where libx265 takes tens, and a
 * guest that runs on meanwhile queues the channel's next frame onto the
 * ring-pool record of one still in flight (the driver keeps one per
 * channel), whose tail reservation then fails ([550] in the ISR).
 */
/*
 * Encode slot n's job, with the virtual clock held unless the VM is
 * already stopped (a migration's load).
 */
static void venc_submit(SstarVencState *s, int n, uint32_t w0, bool hold)
{
    uint32_t prog = s->regs[(CTRL + n * SLOT_STRIDE + 8) >> 2];
    uint32_t size = venc_prog_reg(prog, PROG_SIZE);
    SstarVencWork *w = g_new0(SstarVencWork, 1);

    w->n = n;
    w->ctx = (w0 >> 24) & 0x3F;
    w->h265 = venc_prog_reg(prog, PROG_CODEC) & CODEC_H265;
    w->intra = venc_prog_reg(prog, PROG_FRAME) & FRAME_I;
    w->width = size & 0xFFFF;
    w->height = size >> 16;
    w->prog = prog;
    if (s->trace) {
        venc_dump_prog(prog);
    }
    if (hold) {
        cpu_disable_ticks();
    }
    venc_encode(s, w, NULL, NULL, 0);
    if (hold) {
        cpu_enable_ticks();
    }
    if (s->ready[n]) {
        g_free(s->ready[n]->out);
        g_free(s->ready[n]);
    }
    s->ready[n] = w;
}

static void venc_drop_ready(SstarVencState *s)
{
    int n;

    for (n = 0; n < SLOTS; n++) {
        if (s->ready[n]) {
            g_free(s->ready[n]->out);
            g_free(s->ready[n]);
            s->ready[n] = NULL;
        }
    }
}
#endif


/*
 * Without libavcodec: a small H.264 Baseline writer, CAVLC, poc type 2, no
 * deblocking.  It codes the job's real source picture (NV12 at the
 * program's source registers), lossless where it can.  In an IDR a
 * macroblock is Intra16x16 with no residual when a V, H or DC prediction of
 * luma and a V or H of chroma reproduce it exactly, and I_PCM otherwise, up
 * to "LITE_IDR_BUDGET" bytes; past that it is a plain DC, inexact, and left
 * to the P frames.  A P frame is P_Skip, and I_PCM for what changed, up to
 * LITE_BUDGET bytes, resuming where the last frame stopped.  A whole-picture
 * change therefore takes some frames to come through.  It is a picture,
 * not a rate-controlled encoder: no transform, no motion.
 */
#define LITE_BUDGET         (48 * KiB)
#define LITE_IDR_BUDGET     (360 * KiB)

typedef struct VencLite {
    int w, h;                   /* in pixels, as the job says */
    int mbw, mbh;
    uint32_t cursor;            /* the macroblock to look at next */
    uint32_t frame_num;
    uint8_t *y, *uv;            /* source of this frame */
    uint8_t *rec_y, *rec_uv;    /* what the decoder has, where clean */
    uint8_t *clean;             /* one per macroblock */
    uint8_t *nz;                /* its total_coeff for the CAVLC context */
} VencLite;

static void lite_free(VencLite *l)
{
    g_free(l->y);
    g_free(l->uv);
    g_free(l->rec_y);
    g_free(l->rec_uv);
    g_free(l->clean);
    g_free(l->nz);
    g_free(l);
}

static VencLite *lite_get(SstarVencState *s, int ctx, int w, int h)
{
    VencLite *l = s->lite[ctx];

    if (l && l->w == w && l->h == h) {
        return l;
    }
    if (l) {
        lite_free(l);
    }
    l = g_new0(VencLite, 1);
    l->w = w;
    l->h = h;
    l->mbw = (w + 15) / 16;
    l->mbh = (h + 15) / 16;
    l->y = g_malloc0(l->mbw * l->mbh * 256);
    l->uv = g_malloc0(l->mbw * l->mbh * 128);
    l->rec_y = g_malloc0(l->mbw * l->mbh * 256);
    l->rec_uv = g_malloc0(l->mbw * l->mbh * 128);
    l->clean = g_malloc0(l->mbw * l->mbh);
    l->nz = g_malloc0(l->mbw * l->mbh);
    s->lite[ctx] = l;
    return l;
}

/* The NV12 source; a width's pitch, the driver's alignment to 16 */
static void lite_load(VencLite *l, uint32_t ya, uint32_t ca)
{
    int stride = l->mbw * 16;

    venc_mem(ya, 0, l->y, stride * l->mbh * 16, false);
    venc_mem(ca, 0, l->uv, stride * l->mbh * 8, false);
}

static bool lite_changed(VencLite *l, int mb)
{
    int mx = mb % l->mbw, my = mb / l->mbw, r, stride = l->mbw * 16;
    uint8_t *a = l->y + my * 16 * stride + mx * 16;
    uint8_t *b = l->rec_y + my * 16 * stride + mx * 16;
    uint8_t *c = l->uv + my * 8 * stride + mx * 16;
    uint8_t *d = l->rec_uv + my * 8 * stride + mx * 16;

    if (!l->clean[mb]) {
        return true;
    }
    for (r = 0; r < 16; r++) {
        if (memcmp(a + r * stride, b + r * stride, 16)) {
            return true;
        }
    }
    for (r = 0; r < 8; r++) {
        if (memcmp(c + r * stride, d + r * stride, 16)) {
            return true;
        }
    }
    return false;
}

static void lite_pcm(SstarBits *b, VencLite *l, int mb)
{
    int mx = mb % l->mbw, my = mb / l->mbw, r, i, stride = l->mbw * 16;
    uint8_t *y = l->y + my * 16 * stride + mx * 16;
    uint8_t *uv = l->uv + my * 8 * stride + mx * 16;

    sstar_bits_zero_align(b);
    for (r = 0; r < 16; r++) {
        for (i = 0; i < 16; i++) {
            sstar_bits_put(b, y[r * stride + i], 8);
        }
        memcpy(l->rec_y + (my * 16 + r) * stride + mx * 16,
               y + r * stride, 16);
    }
    for (i = 0; i < 2; i++) {
        for (r = 0; r < 8; r++) {
            int k;

            for (k = 0; k < 8; k++) {
                sstar_bits_put(b, uv[r * stride + k * 2 + i], 8);
            }
        }
    }
    for (r = 0; r < 8; r++) {
        memcpy(l->rec_uv + (my * 8 + r) * stride + mx * 16,
               uv + r * stride, 16);
    }
    l->clean[mb] = 1;
    l->nz[mb] = 16;
}

/* coeff_token for no coefficients, by nC */
static void lite_no_coeffs(SstarBits *b, VencLite *l, int mb)
{
    int mx = mb % l->mbw, my = mb / l->mbw;
    int na = mx ? l->nz[mb - 1] : -1;
    int nb = my ? l->nz[mb - l->mbw] : -1;
    int nc = na >= 0 && nb >= 0 ? (na + nb + 1) >> 1 : na >= 0 ? na :
             nb >= 0 ? nb : 0;

    if (nc < 2) {
        sstar_bits_put(b, 1, 1);
    } else if (nc < 4) {
        sstar_bits_put(b, 3, 2);
    } else if (nc < 8) {
        sstar_bits_put(b, 15, 4);
    } else {
        sstar_bits_put(b, 3, 6);
    }
}

/* Which Intra16x16 prediction reproduces luma exactly: 0 V, 1 H, 2 DC; -1 */
static int lite_luma_pred(VencLite *l, int mb)
{
    int mx = mb % l->mbw, my = mb / l->mbw, st = l->mbw * 16, r, c;
    uint8_t *p = l->y + my * 16 * st + mx * 16;
    bool v = my, h = mx, dc = true;
    int sum = 0, n = 0, d;

    if (my) {
        for (c = 0; c < 16; c++) {
            sum += p[c - st];
        }
        n += 16;
    }
    if (mx) {
        for (r = 0; r < 16; r++) {
            sum += p[r * st - 1];
        }
        n += 16;
    }
    d = n ? (sum + n / 2) / n : 128;
    for (r = 0; r < 16; r++) {
        for (c = 0; c < 16; c++) {
            uint8_t a = p[r * st + c];

            v = v && a == p[c - st];
            h = h && a == p[r * st - 1];
            dc = dc && a == d;
        }
    }
    return v ? 0 : h ? 1 : dc ? 2 : -1;
}

/* And of chroma: 1 H, 2 V; -1 (DC's four corners are not worth the code) */
static int lite_chroma_pred(VencLite *l, int mb)
{
    int mx = mb % l->mbw, my = mb / l->mbw, st = l->mbw * 16, r, c;
    uint8_t *p = l->uv + my * 8 * st + mx * 16;
    bool v = my, h = mx;

    for (r = 0; r < 8; r++) {
        for (c = 0; c < 16; c++) {
            v = v && p[r * st + c] == p[c - st];
            h = h && p[r * st + c] == p[r * st - 2 + (c & 1)];
        }
    }
    return h ? 1 : v ? 2 : -1;
}

static void lite_mark_exact(VencLite *l, int mb)
{
    int mx = mb % l->mbw, my = mb / l->mbw, st = l->mbw * 16, r;

    for (r = 0; r < 16; r++) {
        memcpy(l->rec_y + (my * 16 + r) * st + mx * 16,
               l->y + (my * 16 + r) * st + mx * 16, 16);
    }
    for (r = 0; r < 8; r++) {
        memcpy(l->rec_uv + (my * 8 + r) * st + mx * 16,
               l->uv + (my * 8 + r) * st + mx * 16, 16);
    }
    l->clean[mb] = 1;
}

static void lite_nal(GByteArray *out, int hdr, GByteArray *rbsp)
{
    static const uint8_t start[4] = { 0, 0, 0, 1 };
    uint8_t h = hdr;
    int zeros = 0;
    guint i;

    g_byte_array_append(out, start, 4);
    g_byte_array_append(out, &h, 1);
    for (i = 0; i < rbsp->len; i++) {
        uint8_t c = rbsp->data[i];

        if (zeros >= 2 && c <= 3) {
            static const uint8_t esc = 3;

            g_byte_array_append(out, &esc, 1);
            zeros = 0;
        }
        g_byte_array_append(out, &c, 1);
        zeros = c ? 0 : zeros + 1;
    }
}

static void lite_trailing(SstarBits *b)
{
    sstar_bits_put(b, 1, 1);
    sstar_bits_zero_align(b);
}

static void lite_sps_pps(GByteArray *out, VencLite *l)
{
    GByteArray *r = g_byte_array_new();
    SstarBits b = { .buf = r };
    int crop = l->mbh * 16 - l->h, cropw = l->mbw * 16 - l->w;

    sstar_bits_put(&b, 66, 8);              /* Baseline */
    sstar_bits_put(&b, 0xC0, 8);            /* constrained */
    sstar_bits_put(&b, 40, 8);
    sstar_bits_ue(&b, 0);
    sstar_bits_ue(&b, 0);                   /* frame_num: 4 bits */
    sstar_bits_ue(&b, 2);                   /* poc type */
    sstar_bits_ue(&b, 1);                   /* one reference */
    sstar_bits_put(&b, 0, 1);
    sstar_bits_ue(&b, l->mbw - 1);
    sstar_bits_ue(&b, l->mbh - 1);
    sstar_bits_put(&b, 1, 1);               /* frame_mbs_only */
    sstar_bits_put(&b, 1, 1);               /* direct_8x8 */
    sstar_bits_put(&b, crop || cropw, 1);
    if (crop || cropw) {
        sstar_bits_ue(&b, 0);
        sstar_bits_ue(&b, cropw / 2);
        sstar_bits_ue(&b, 0);
        sstar_bits_ue(&b, crop / 2);
    }
    sstar_bits_put(&b, 0, 1);               /* no VUI */
    lite_trailing(&b);
    lite_nal(out, 0x67, r);

    g_byte_array_set_size(r, 0);
    b = (SstarBits) { .buf = r };
    sstar_bits_ue(&b, 0);
    sstar_bits_ue(&b, 0);
    sstar_bits_put(&b, 0, 2);               /* CAVLC, no field order */
    sstar_bits_ue(&b, 0);
    sstar_bits_ue(&b, 0);
    sstar_bits_ue(&b, 0);
    sstar_bits_put(&b, 0, 3);
    sstar_bits_se(&b, 0);
    sstar_bits_se(&b, 0);
    sstar_bits_se(&b, 0);
    sstar_bits_put(&b, 4, 3);               /* deblocking control present */
    lite_trailing(&b);
    lite_nal(out, 0x68, r);
    g_byte_array_free(r, true);
}

static void lite_encode(SstarVencState *s, int n, uint32_t prog, GByteArray *out)
{
    uint32_t size = venc_prog_reg(prog, PROG_SIZE);
    int w = size & 0xFFFF, h = size >> 16;
    bool idr = venc_prog_reg(prog, PROG_FRAME) & FRAME_I;
    VencLite *l;
    GByteArray *r;
    SstarBits b;
    int mbs, mb, order, skip = 0, spent = 0;
    uint8_t *send;

    if (!w || !h || w > 8192 || h > 8192) {
        return;
    }
    l = lite_get(s, s->ctx[n], w, h);
    mbs = l->mbw * l->mbh;
    lite_load(l, venc_prog_reg(prog, s->iford ? IFORD_PROG_SRC_Y : PROG_SRC_Y),
              venc_prog_reg(prog, s->iford ? IFORD_PROG_SRC_C : PROG_SRC_C));
    if (idr) {
        lite_sps_pps(out, l);
        l->frame_num = 0;
        memset(l->clean, 0, mbs);
    }
    /* which macroblocks a P frame sends, from where the last one stopped */
    send = g_malloc0(mbs);
    if (!idr) {
        for (order = 0; order < mbs && spent + 400 <= LITE_BUDGET; order++) {
            mb = (l->cursor + order) % mbs;
            if (lite_changed(l, mb)) {
                send[mb] = 1;
                spent += 386;
            }
        }
        l->cursor = (l->cursor + order) % mbs;
    }

    r = g_byte_array_new();
    b = (SstarBits) { .buf = r };
    sstar_bits_ue(&b, 0);
    sstar_bits_ue(&b, idr ? 7 : 5);
    sstar_bits_ue(&b, 0);
    sstar_bits_put(&b, l->frame_num & 15, 4);
    if (idr) {
        sstar_bits_ue(&b, 0);
        sstar_bits_put(&b, 0, 2);           /* marking */
    } else {
        sstar_bits_put(&b, 0, 1);           /* no override */
        sstar_bits_put(&b, 0, 1);           /* no list modification */
        sstar_bits_put(&b, 0, 1);           /* sliding window */
    }
    sstar_bits_se(&b, 0);
    sstar_bits_ue(&b, 1);                   /* no deblocking */
    memset(l->nz, 0, mbs);
    for (mb = 0; mb < mbs; mb++) {
        if (idr) {
            int lp = lite_luma_pred(l, mb), cp = lite_chroma_pred(l, mb);

            if (lp >= 0 && cp >= 0) {
                sstar_bits_ue(&b, 1 + lp);  /* I16x16, no residual */
                sstar_bits_ue(&b, cp);
                sstar_bits_se(&b, 0);
                lite_no_coeffs(&b, l, mb);
                lite_mark_exact(l, mb);
            } else if (spent + 400 <= LITE_IDR_BUDGET) {
                sstar_bits_ue(&b, 25);
                lite_pcm(&b, l, mb);
                spent += 386;
            } else {
                sstar_bits_ue(&b, 3);       /* DC: wrong, the P frames fix it */
                sstar_bits_ue(&b, 0);
                sstar_bits_se(&b, 0);
                lite_no_coeffs(&b, l, mb);
            }
        } else if (send[mb]) {
            sstar_bits_ue(&b, skip);
            skip = 0;
            sstar_bits_ue(&b, 5 + 25);
            lite_pcm(&b, l, mb);
        } else {
            skip++;
        }
    }
    if (skip) {
        sstar_bits_ue(&b, skip);
    }
    lite_trailing(&b);
    lite_nal(out, idr ? 0x65 : 0x41, r);
    g_byte_array_free(r, true);
    g_free(send);
    l->frame_num++;
}

/* The job timer, for the earliest pending slot. */
static void venc_arm(SstarVencState *s)
{
    int64_t when = INT64_MAX;
    int n;

    for (n = 0; n < SLOTS; n++) {
        if ((s->pending & (1u << n)) && s->due[n] < when) {
            when = s->due[n];
        }
    }
    if (when == INT64_MAX) {
        timer_del(s->job);
    } else {
        timer_mod(s->job, when);
    }
}

static void sstar_venc_next(void *opaque)
{
    sstar_venc_report(opaque);
}

static void ifado_encode(SstarVencState *s, int n, uint32_t prog);

static void sstar_venc_job(void *opaque)
{
    SstarVencState *s = opaque;
    int n;

    for (n = 0; n < SLOTS; n++) {
        uint32_t *w0 = &s->regs[(CTRL + n * SLOT_STRIDE) >> 2];
        uint32_t prog;

        if (!(s->pending & (1u << n)) ||
            s->due[n] > qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL)) {
            continue;
        }
        if ((s->ticket[n] && !sstar_ifado_scl_written(s->ticket[n])) ||
            ifado_waits(s)) {
            s->due[n] = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + SCALE_MS;
            continue;
        }
        s->ticket[n] = 0;
        s->pending &= ~(1u << n);
        prog = s->regs[(CTRL + n * SLOT_STRIDE + 8) >> 2];
        s->ctx[n] = (*w0 >> 24) & 0x3F;
        if (s->ifado) {
            ifado_encode(s, n, prog);
            continue;
        }
#ifdef SSTAR_VENC_LIBAVCODEC
        if (s->ready[n]) {
            SstarVencWork *w = s->ready[n];

            s->ready[n] = NULL;
            venc_finish(s, n, w->prog, w->out, w->len);
            g_free(w->out);
            g_free(w);
            continue;
        }
#endif
        if (!(venc_prog_reg(prog, PROG_CODEC) & CODEC_H265)) {
            g_autoptr(GByteArray) out = g_byte_array_new();

            lite_encode(s, n, prog, out);
            venc_finish(s, n, prog, out->data, out->len);
            continue;
        }
        venc_finish(s, n, prog, NULL, 0);
    }
    venc_arm(s);
}

/* Ifliegen's firmware: guest memory by MIU byte address */
static void ifl_mem(uint32_t miu, void *buf, size_t len, bool write)
{
    venc_mem(miu >> 4, miu & 15, buf, len, write);
}

static uint32_t ifl_ld32(uint32_t miu)
{
    uint32_t v;

    ifl_mem(miu, &v, 4, false);
    return le32_to_cpu(v);
}

static void ifl_st32(uint32_t miu, uint32_t v)
{
    v = cpu_to_le32(v);
    ifl_mem(miu, &v, 4, true);
}

/*
 * The default rate control the firmware leaves for the host: the fields
 * mi_venc reads, with the values firmware 3.1.5-20251119 writes when it is
 * run, the same for both codecs.
 */
static void ifl_rc_defaults(SstarVencState *s)
{
    static const uint8_t avbr[] = {
        80, 80, 0, 5, 100, 0, 0, 0, 0,  /* change position, still percent.. */
    };
    static const uint32_t cvbr[] = {
        3, 1000, 750, 1, 1500, 5,       /* long and short term, bit rates */
    };
    static const uint8_t qp[] = {
        12, 0, 0, 0, 48, 0, 0, 0, 12, 48, 0, 0, /* P and I bounds, I-P delta */
        0, 0, 0, 0, 0, 0, 0, 0,         /* I:P proportion, I size: no limit */
    };
    static const uint8_t ctu[] = {
        6, 0, 0, 0, 1, 1, 0, 0,         /* chroma QP offset 0, IFBC, HVS */
    };
    static const uint8_t hevc[] = {
        1, 1, 1, 1, 7, 1, 1, 0, 0, 1, 0, 0, 1, 1, 1, 1, 1, 1,
        0, 0, 0xFF, 3, 1, 0, 0, 0, 0xA0, 0, 0, 0, 0x3E, 0, 1, 1, 1, 0,
    };
    static const uint8_t avc[] = { 0, 0, 0, 0, 0xFE, 0xFE, 0, 0 };
    uint32_t rc, i, n;

    if (ifl_ld32(s->ifl_ring) != IFL_INIT_MAGIC) {
        return;
    }
    if (ifl_ld32(s->ifl_ring + IFL_INIT_RC_SIZE) != 2 * IFL_RC_PARAM) {
        qemu_log_mask(LOG_UNIMP, "sstar-venc: rate control parameters of "
                      "0x%x bytes, no defaults\n",
                      ifl_ld32(s->ifl_ring + IFL_INIT_RC_SIZE));
        return;
    }
    rc = ifl_ld32(s->ifl_ring + IFL_INIT_RC_ADDR);
    for (n = 0; n < 2; n++, rc += IFL_RC_PARAM) {
        uint8_t codec = n ? 1 : 2;

        ifl_mem(rc + 0x0FA, (void *)avbr, sizeof(avbr), true);
        for (i = 0; i < ARRAY_SIZE(cvbr); i++) {
            ifl_st32(rc + 0x104 + i * 4, cvbr[i]);
        }
        ifl_mem(rc + 0x120, (void *)qp, sizeof(qp), true);
        ifl_mem(rc + 0x1C0, (void *)ctu, sizeof(ctu), true);
        ifl_mem(rc + 0x1D0, (void *)hevc, sizeof(hevc), true);
        ifl_mem(rc + 0x1F4, (void *)avc, sizeof(avc), true);
        ifl_mem(rc + IFL_RC_CODEC, &codec, 1, true);
    }
}

/* A job's NV12 planes, padded to whole macroblocks of pw x ph. */
static void venc_load(uint64_t ya, uint64_t ca, uint32_t ys, uint32_t cs,
                      uint32_t w, uint32_t h, uint32_t pw, uint32_t ph,
                      uint8_t *y, uint8_t *uv, bool ifado)
{
    const uint8_t *ry, *rc;
    uint32_t l, rs;
    bool ring = ifado && sstar_ifado_scl_ring(ya, w, h, &ry, &rc, &rs);

    for (l = 0; l < ph; l++) {
        if (ring) {
            memcpy(y + l * pw, ry + (size_t)MIN(l, h - 1) * rs, w);
        } else {
            sstar_miu_rw_cpu(ya + (uint64_t)MIN(l, h - 1) * ys, y + l * pw, w,
                             false);
        }
        memset(y + l * pw + w, y[l * pw + w - 1], pw - w);
    }
    for (l = 0; l < ph / 2; l++) {
        if (ring) {
            memcpy(uv + l * pw, rc + (size_t)MIN(l, h / 2 - 1) * rs, w & ~1);
        } else {
            sstar_miu_rw_cpu(ca + (uint64_t)MIN(l, h / 2 - 1) * cs,
                             uv + l * pw, w & ~1, false);
        }
        memset(uv + l * pw + (w & ~1), 0x80, pw - (w & ~1));
    }
}

/*
 * The encoder's scaler writes its source once more, smaller, for a second
 * channel to encode (_DrvVencCtxSetScdnConfig).
 */
static void ifado_down(uint32_t prog, const uint8_t *y, const uint8_t *uv,
                       int stride, int w, int h)
{
    uint32_t size = venc_prog_reg(prog, PROG_DOWN_SIZE);
    uint32_t pitch = venc_prog_reg(prog, PROG_DOWN_PITCH);
    int dw = (size >> 16) & 0x3FFE, dh = size & 0x3FFE;
    uint32_t yto = venc_prog_reg(prog, PROG_DOWN_Y);
    uint32_t cto = venc_prog_reg(prog, PROG_DOWN_C);
    g_autofree uint8_t *out = NULL;
    int i;

    if (!(venc_prog_reg(prog, PROG_DOWN_CTRL) & DOWN_EN)) {
        return;
    }
    if (dw < 16 || dh < 16 || dw > w || dh > h || (pitch >> 16) < dw ||
        (pitch & 0xFFFF) < dw || !yto || !cto) {
        qemu_log_mask(LOG_GUEST_ERROR, "sstar-venc: %dx%d scaled down to "
                      "%dx%d, pitch 0x%08x, at 0x%08x 0x%08x\n", w, h, dw, dh,
                      pitch, yto, cto);
        return;
    }
    out = g_malloc((size_t)dw * dh * 3 / 2);
    sstar_ifado_scale(y, stride, w, h, out, dw, dh, 1);
    sstar_ifado_scale(uv, stride, w, h / 2, out + dw * dh, dw, dh / 2, 2);
    for (i = 0; i < dh; i++) {
        venc_mem(yto, (uint64_t)i * (pitch >> 16), out + i * dw, dw, true);
    }
    for (i = 0; i < dh / 2; i++) {
        venc_mem(cto, (uint64_t)i * (pitch & 0xFFFF),
                 out + (size_t)(dh + i) * dw, dw, true);
    }
}

/* Encode slot n's job from its source, with the virtual clock held. */
/* The frame's own command list, by which MI_RGN sets the overlays */
static void ifado_run_list(uint32_t prog)
{
    uint32_t cfg = venc_prog_reg(prog, PROG_FRAME_CFG), at[2];

    if (cfg) {
        venc_mem(cfg, FRAME_CFG_LIST, at, sizeof(at), false);
        sstar_gop_run_list((uint64_t)le32_to_cpu(at[0]) << 4,
                           (uint64_t)le32_to_cpu(at[1]) << 4);
    }
}

static void ifado_encode(SstarVencState *s, int n, uint32_t prog)
{
    uint32_t size = venc_prog_reg(prog, PROG_SIZE);
    uint32_t w = size & 0xFFFF, h = size >> 16;
    uint32_t pitch = venc_prog_reg(prog, PROG_SRC_PITCH);
    uint32_t ys = pitch & 0xFFFF, cs = pitch >> 16;
    uint64_t ya = (uint64_t)venc_prog_reg(prog, PROG_SRC_Y) << 4;
    uint64_t ca = (uint64_t)venc_prog_reg(prog, PROG_SRC_C) << 4;
    uint32_t pw = ROUND_UP(w, 16), ph = ROUND_UP(h, 16);
    bool intra = !venc_prog_reg(prog, PROG_REF);
    bool h265 = venc_prog_reg(prog, PROG_CODEC) & CODEC_H265;
    g_autofree uint8_t *y = NULL, *uv = NULL, *out = NULL;
    int c = s->ctx[n];
    size_t len = 0, cap;

    if (w < 16 || h < 16 || w > 8192 || h > 8192 || ys < w || cs < w ||
        !ya || !ca) {
        qemu_log_mask(LOG_GUEST_ERROR, "sstar-venc: ctx %d %ux%u, pitch "
                      "0x%08x, source 0x%" PRIx64 " 0x%" PRIx64 "\n", c, w, h,
                      pitch, ya, ca);
        venc_finish(s, n, prog, NULL, 0);
        return;
    }
    y = g_malloc(pw * ph);
    uv = g_malloc(pw * ph / 2);
    cpu_disable_ticks();
    venc_load(ya, ca, ys, cs, w, h, pw, ph, y, uv, true);
    ifado_run_list(prog);
    sstar_gop_venc(&(SstarNv12) { y, uv, pw, pw, w, h });
    ifado_down(prog, y, uv, pw, w, h);
    if (OUTPUT_WHAT(venc_prog_reg(prog, PROG_OUTPUT)) == OUTPUT_DOWN_ONLY) {
        cpu_enable_ticks();
        s->bs[n] = 0;
        s->bytes[n] = 0;
        venc_done(s, n, prog, 0, 0);
        return;
    }
#ifdef SSTAR_VENC_LIBAVCODEC
    {
        SstarVencWork work = {
            .n = n, .ctx = c, .h265 = h265, .intra = intra,
            .width = w, .height = h, .prog = prog,
        };

        venc_encode(s, &work, y, uv, pw);
        out = work.out;
        len = work.len;
    }
#endif
    if (!len) {
        cap = (size_t)pw * ph * 2;
        g_free(out);
        out = g_malloc(cap);
        if (!h265) {
            H264Enc *enc = &s->ifado_h264[c];

            if (intra) {
                len = h264_enc_baseline_headers(w, h, out);
                h264_enc_parse_headers(enc, out, len);
            }
            len += h264_enc_frame(enc, intra, IFL_QP, pw / 16, ph / 16, y, pw,
                                  uv, pw, out + len, cap - len);
        } else {
            if (!s->ifado_ref[c]) {
                s->ifado_ref[c] = hevc_enc_ref_new();
            }
            if (intra) {
                s->ifado_pics[c] = 0;
            }
            len = hevc_enc_frame(&hevc_params_ctb32_sao, w & ~7, h & ~7,
                                 IFL_QP, !intra, s->ifado_pics[c],
                                 s->ifado_ref[c], s->ifado_ref[c], y, w & ~7,
                                 h & ~7, pw, uv, pw, out, cap);
            s->ifado_pics[c]++;
        }
    }
    cpu_enable_ticks();
    venc_finish(s, n, prog, out, len);
}

/* NV12 from the entry's planes, padded to whole macroblocks for H.264 */
/* The picture a command codes, from the scaler's ring if that is the source */
static bool ifl_load(const uint8_t *e, uint8_t **y, uint8_t **uv, uint32_t *pw,
                     uint32_t *ph)
{
    uint32_t w = lduw_le_p(e + 0xFC4), h = lduw_le_p(e + 0xFC6);
    uint32_t ys = ldl_le_p(e + 0x4C), cs = ldl_le_p(e + 0x64);

    /* NV12: whole chroma pairs and rows */
    if (w < 2 || h < 2 || w > 8192 || h > 8192 || ys < w || cs < w) {
        return false;
    }
    *pw = ROUND_UP(w, 16);
    *ph = ROUND_UP(h, 16);
    *y = g_malloc0(*pw * *ph);
    *uv = g_malloc0(*pw * *ph / 2);
    venc_load(ldl_le_p(e + 0x58), ldl_le_p(e + 0x70), ys, cs, w, h, *pw, *ph,
              *y, *uv, true);
    return true;
}

/* Rows into a buffer that may hold fewer than the picture has: a ring */
static void ifl_store_rows(uint64_t to, uint32_t stride, uint32_t size,
                           const uint8_t *rows, uint32_t w, uint32_t h)
{
    uint32_t lines = MAX(size / stride, 1), l;

    for (l = 0; l < h; l++) {
        sstar_miu_rw_cpu(to + (uint64_t)(l % lines) * stride,
                         (void *)(rows + (size_t)l * w), w, true);
    }
}

/*
 * The encoder's own scaler ("SCDN"): the picture it codes, made smaller, for
 * a channel whose input mi_venc binds to this one.  The two share a ring of
 * some rows (144 of 360 on the MC-J40H), so the whole picture is kept here.
 * Regions are each channel's own and come later.
 */
static void ifl_scale_down(SstarVencState *s, const uint8_t *e,
                           const uint8_t *y, const uint8_t *uv, uint32_t pw)
{
    uint32_t w = lduw_le_p(e + 0xFC4), h = lduw_le_p(e + 0xFC6);
    uint32_t ow = lduw_le_p(e + IFL_YUV_W) & ~1;
    uint32_t oh = lduw_le_p(e + IFL_YUV_H) & ~1;
    uint32_t ys = lduw_le_p(e + IFL_YUV_STRIDE_Y);
    uint32_t cs = lduw_le_p(e + IFL_YUV_STRIDE_C);
    uint64_t ya = ldq_le_p(e + IFL_YUV_Y), ca = ldq_le_p(e + IFL_YUV_C);
    size_t luma = (size_t)ow * oh;

    if (!ya || !ca || ow < 2 || oh < 2 || ow > w || oh > h || ys < ow ||
        cs < ow) {
        qemu_log_mask(LOG_GUEST_ERROR, "sstar-venc: %ux%u scaled to %ux%u, "
                      "strides %u %u\n", w, h, ow, oh, ys, cs);
        return;
    }
    if (s->trace) {
        qemu_log("sstar-venc: ifliegen %ux%u scaled to %ux%u at 0x%08x, %u of "
                 "%u bytes a row\n", w, h, ow, oh, (uint32_t)ya,
                 ldl_le_p(e + IFL_YUV_SIZE_Y), ys);
    }
    g_free(s->ifl_yuv);
    s->ifl_yuv = g_malloc(luma + luma / 2);
    s->ifl_yuv_addr = ya;
    s->ifl_yuv_w = ow;
    s->ifl_yuv_h = oh;
    sstar_ifado_scale(y, pw, w, h, s->ifl_yuv, ow, oh, 1);
    sstar_ifado_scale(uv, pw, w & ~1, h / 2, s->ifl_yuv + luma, ow, oh / 2, 2);
    ifl_store_rows(ya, ys, ldl_le_p(e + IFL_YUV_SIZE_Y), s->ifl_yuv, ow, oh);
    ifl_store_rows(ca, cs, ldl_le_p(e + IFL_YUV_SIZE_C), s->ifl_yuv + luma, ow,
                   oh / 2);
}

/*
 * The consumer of a scaled-down picture is queued ahead of the command that
 * makes it, and runs along with it.  Here that command is scaled first; false
 * while its own source is not there yet.
 */
static bool ifl_feed(SstarVencState *s, const uint8_t *e)
{
    uint64_t ya = ldl_le_p(e + 0x58);
    g_autofree uint8_t *p = NULL;
    uint32_t i;

    if (s->ifl_yuv && s->ifl_yuv_addr == ya) {
        return true;                    /* made and not used yet */
    }
    p = g_malloc(IFL_ENTRY);
    for (i = (s->ifl_rd + 1) % IFL_IDX_WRAP; i != s->ifl_wr;
         i = (i + 1) % IFL_IDX_WRAP) {
        g_autofree uint8_t *y = NULL, *uv = NULL;
        uint32_t pw, ph;

        ifl_mem(s->ifl_ring + (i % IFL_ENTRIES) * IFL_ENTRY, p, IFL_ENTRY,
                false);
        if (ldl_le_p(p + 0x10) != IFL_CMD_ENCODE || !p[IFL_ENTRY_YUV] ||
            ldq_le_p(p + IFL_YUV_Y) != ya) {
            continue;
        }
        if (!sstar_ifado_scl_written(s->ifl_ticket[i % IFL_ENTRIES])) {
            return false;
        }
        if (ifl_load(p, &y, &uv, &pw, &ph)) {
            ifl_scale_down(s, p, y, uv, pw);
            s->ifl_scaled |= 1u << i;
        }
        break;
    }
    return true;
}

static size_t ifl_encode(SstarVencState *s, const uint8_t *e, int ctx,
                         bool idr, bool scaled, uint8_t *out, size_t cap)
{
    uint32_t w = lduw_le_p(e + 0xFC4), h = lduw_le_p(e + 0xFC6), pw, ph, l;
    uint64_t ya = ldl_le_p(e + 0x58);
    bool avc = e[0x19C] == 1;
    g_autofree uint8_t *y = NULL, *uv = NULL;
    size_t n = 0;

    if (s->trace) {
        qemu_log("sstar-venc: ifliegen ctx %d source %ux%u at 0x%08x\n", ctx,
                 w, h, (uint32_t)ya);
    }
    if (!ifl_load(e, &y, &uv, &pw, &ph)) {
        return 0;
    }
    if (s->ifl_yuv && s->ifl_yuv_addr == ya) {
        for (l = 0; s->ifl_yuv_w == (w & ~1) && l < MIN(h, s->ifl_yuv_h);
             l++) {
            memcpy(y + l * pw, s->ifl_yuv + (size_t)l * s->ifl_yuv_w,
                   s->ifl_yuv_w);
            memcpy(uv + l / 2 * pw, s->ifl_yuv + (size_t)s->ifl_yuv_w *
                   (s->ifl_yuv_h + l / 2), s->ifl_yuv_w);
        }
        g_clear_pointer(&s->ifl_yuv, g_free);
    }
    if (e[IFL_ENTRY_YUV] && !scaled) {
        ifl_scale_down(s, e, y, uv, pw);
    }
    sstar_gop_ge(ldl_le_p(e + IFL_RGN_LIST), ldl_le_p(e + IFL_RGN_BYTES),
                 &(SstarNv12) { y, uv, pw, pw, w, h });
    if (avc) {
        H264Enc *enc = &s->ifl_h264[ctx];

        if (idr) {
            /* the model's own baseline SPS and PPS, in front of an IDR */
            if (cap < 128) {
                return 0;
            }
            n = h264_enc_baseline_headers(w, h, out);
            h264_enc_parse_headers(enc, out, n);
        }
        return n + h264_enc_frame(enc, idr, IFL_QP, pw / 16, ph / 16, y, pw,
                                  uv, pw, out + n, cap - n);
    }
    if (!s->ifl_ref[ctx]) {
        s->ifl_ref[ctx] = hevc_enc_ref_new();
    }
    return hevc_enc_frame(&hevc_params_ctb32_sao, w & ~7, h & ~7, IFL_QP,
                          !idr, idr ? 0 : s->ifl_pics[ctx], s->ifl_ref[ctx],
                          s->ifl_ref[ctx], y, w & ~7, h & ~7, pw,
                          uv, pw, out, cap);
}

/* The next command in the ring, a picture's time after the last. */
/* "dump": the channel's elementary stream, a new one replacing the last */
static void ifl_dump(SstarVencState *s, int ctx, bool avc, bool first,
                     const uint8_t *buf, size_t n)
{
    g_autofree char *name = NULL;
    FILE *f;

    if (!s->dump || !*s->dump) {
        return;
    }
    name = g_strdup_printf("%s-ctx%d.%s", s->dump, ctx, avc ? "h264" : "h265");
    f = fopen(name, first && s->ifl_restart[ctx] ? "wb" : "ab");
    if (f) {
        fwrite(buf, 1, n, f);
        fclose(f);
    }
}

static void ifl_run(void *opaque)
{
    SstarVencState *s = opaque;
    g_autofree uint8_t *e = NULL, *out = NULL;
    uint32_t ent, rb, base, size, cap, pos, res, gop;
    int ctx, task;
    size_t n;
    bool idr, scaled;

    if (s->ifl_rd == s->ifl_wr || !s->ifl_ring) {
        return;
    }
    if (s->ifl_ticket[s->ifl_rd % IFL_ENTRIES] &&
        !sstar_ifado_scl_written(s->ifl_ticket[s->ifl_rd % IFL_ENTRIES])) {
        timer_mod(s->ifl_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + SCALE_MS);
        return;
    }
    ent = s->ifl_ring + (s->ifl_rd % IFL_ENTRIES) * IFL_ENTRY;
    e = g_malloc(IFL_ENTRY);
    ifl_mem(ent, e, IFL_ENTRY, false);
    if (ldl_le_p(e + 0x10) == IFL_CMD_ENCODE && !ifl_feed(s, e)) {
        timer_mod(s->ifl_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + SCALE_MS);
        return;
    }
    scaled = s->ifl_scaled & 1u << s->ifl_rd;
    s->ifl_scaled &= ~(1u << s->ifl_rd);
    s->ifl_rd = (s->ifl_rd + 1) % IFL_IDX_WRAP;
    ctx = e[0] % IFL_CTXS;
    task = e[1] % IFL_TASKS;
    if (ldl_le_p(e + 0x10) == IFL_CMD_ENCODE) {
        rb = ldl_le_p(e + 0xD0);
        base = ifl_ld32(rb);
        size = ifl_ld32(rb + 8);
        gop = ldl_le_p(e + IFL_GOP);
        idr = s->ifl_restart[ctx] || e[IFL_ENTRY_HEADERS] ||
              e[IFL_ENTRY_FORCE_I] || (gop && s->ifl_pics[ctx] >= gop);
        /* the host's buffer is the ring's size; ours, what a picture needs */
        cap = MIN(size, IFL_OUT_MAX);
        out = g_malloc(MAX(cap, 1));
        n = cap ? ifl_encode(s, e, ctx, idr, scaled, out, cap) : 0;
        res = s->ifl_ring + (IFL_ENTRIES + 1) * IFL_ENTRY +
              (ctx * IFL_TASKS + task) * IFL_TASK;
        /* the firmware's write offset, +0x40 of the ring's control block */
        pos = ifl_ld32(rb + IFL_RING_WR);
        if (pos >= size || n > size - pos) {
            pos = 0;
        }
        if (!n || n > cap) {
            /* nothing, or not all of it: an error, and the stream restarts */
            ifl_st32(res + 0x00, 0);
            ifl_st32(res + 0x08, 0);
            ifl_st32(res + 0x18, 0);
            ifl_st32(res + 0x160, IFL_STATUS_ERROR);
            s->ifl_restart[ctx] = true;
            if (s->trace) {
                qemu_log("sstar-venc: ifliegen ctx %d task %d: no picture "
                         "(%zu bytes, room for %u)\n", ctx, task, n, cap);
            }
        } else {
            ifl_mem(base + pos, out, n, true);
            ifl_dump(s, ctx, e[0x19C] == 1, idr, out, n);
            ifl_st32(rb + IFL_RING_WR, ROUND_UP(pos + n, 16) % size);
            ifl_st32(res + 0x00, 0);        /* 1-3 drop the picture */
            ifl_st32(res + 0x08, 1 << 24);  /* +0x0B: a picture came out */
            ifl_st32(res + 0x10, base + pos);
            ifl_st32(res + 0x14, 0);
            ifl_st32(res + 0x18, n * 8);
            ifl_st32(res + 0x160, IFL_STATUS_DONE);
            if (s->trace) {
                qemu_log("sstar-venc: ifliegen ctx %d task %d %s %zu bytes at "
                         "0x%08x\n", ctx, task, idr ? "IDR" : "P", n,
                         base + pos);
            }
            s->ifl_restart[ctx] = false;
            s->ifl_pics[ctx] = idr ? 1 : s->ifl_pics[ctx] + 1;
            ifl_st32(res + IFL_RES_POC, (s->ifl_pics[ctx] - 1) & 0xFFFF);
            ifl_st32(res + IFL_RES_TYPE, idr ? IFL_TYPE_IDR : IFL_TYPE_P);
            ifl_st32(res + IFL_RES_NEXT_TYPE,
                     gop && s->ifl_pics[ctx] >= gop ? IFL_TYPE_IDR
                                                    : IFL_TYPE_P);
        }
        s->regs[(CTRL + IFL_MBOX) >> 2] = IFL_MSG_DONE << 16 | ctx << 8 | 1;
        qemu_irq_pulse(s->irq);
    }
    if (s->ifl_rd != s->ifl_wr) {
        timer_mod(s->ifl_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + IFL_PIC_NS);
    }
}

static uint32_t sstar_venc_reg_read(SstarVencState *s, hwaddr off)
{
    uint32_t v = *venc_reg(s, off);

    if (s->cmd_ring && off == CTRL + IFL_FW_STATE) {
        /* the host writes a request here and waits for the state it brings */
        switch (s->regs[off >> 2]) {
        case IFL_FW_DEINIT:
            return IFL_FW_STOPPED;
        case IFL_FW_SUSPEND:
            return IFL_FW_SLEEPING;
        default:
            return IFL_FW_RUNNING;
        }
    }
    if (s->cmd_ring && off == CTRL + IFL_RD_IDX) {
        return s->ifl_rd;
    }
    switch (off) {
    case CTRL_BOOT:
        v |= BOOT_READY;
        break;
    case CTRL_CONTROL:
        if (s->running) {
            v |= CONTROL_RUNNING;
        }
        break;
    case CTRL_FW_STATE:
        if (s->halted) {
            v = (v & ~0xF) | FW_STATE_HALTED;
        } else if (s->running) {
            v = (v & ~0xF) | FW_STATE_RUN;
        }
        break;
    }
    return v;
}

static void sstar_venc_reg_write(SstarVencState *s, hwaddr off, uint32_t v)
{
    if (off == (s->iford ? IFORD_INT_CLEAR : ENC_INT_CLEAR)) {
        *venc_int_status(s) &= ~v;
        sstar_venc_update_irq(s);
        /*
         * The ISR clears first and goes on with the shared registers (the
         * done's ctrl+0x208, then the next output buffer in 0x204-0x20C,
         * for the context it was told of), so the next done waits.
         */
        timer_mod(s->next, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  REPORT_GAP_NS);
        return;
    }
    *venc_reg(s, off) = v;
    switch (off) {
    case CTRL_BOOT:
        if (v & BOOT_START) {
            s->running = true;
            s->halted = false;
        }
        break;
    case CTRL_OUT_ADD:
        if (v & 1) {
            int c = (s->regs[CTRL_DONE_INFO >> 2] >> 8) & 0x3F;
            int n;

            for (n = 0; s->ifado && n < SLOTS; n++) {
                if (s->rest[n] && s->ctx[n] == c) {
                    ifado_output(s, n, s->regs[CTRL_BS_END >> 2],
                                 s->regs[CTRL_OUT_LIMIT >> 2]);
                    return;
                }
            }
            s->out_base[c] = s->regs[CTRL_BS_END >> 2];
            s->out_units[c] = s->regs[CTRL_OUT_LIMIT >> 2] + 1;
            s->out_valid |= 1ull << c;
            if (s->trace) {
                qemu_log("sstar-venc: ctx %d output buffer 0x%08x, %u units\n",
                         c, s->out_base[c], s->out_units[c]);
            }
        }
        break;
    case ENC_HALT:
        /* HalVencIosFirmWareDeInit: the firmware stops, its jobs with it */
        if ((v & 1) && s->running) {
            s->running = false;
            s->halted = true;
#ifdef SSTAR_VENC_LIBAVCODEC
            venc_drop_ready(s);
#endif
            ifado_drop_output(s);
            s->out_valid = 0;
            s->pending = 0;
            s->done = 0;
            s->rq_len = 0;
            timer_del(s->job);
            *venc_int_status(s) = 0;
            sstar_venc_update_irq(s);
        }
        break;
    }
    if (s->cmd_ring) {
        /*
         * Ifliegen: no job slots.  A synchronous command (ctrl+0x18 bit 0)
         * is taken at once; what the firmware does with it is not modelled.
         */
        if (off == CTRL + IFL_SYNC_CMD) {
            s->regs[off >> 2] &= ~1u;
        } else if (off == CTRL + IFL_WR_IDX) {
            if (v >= IFL_IDX_WRAP) {
                int i;

                s->ifl_ring = v;
                s->ifl_rd = s->ifl_wr = 0;
                g_clear_pointer(&s->ifl_yuv, g_free);
                s->ifl_scaled = 0;
                for (i = 0; i < IFL_CTXS; i++) {
                    s->ifl_restart[i] = true;
                }
                ifl_rc_defaults(s);
            } else {
                for (; s->ifl_wr != v;
                     s->ifl_wr = (s->ifl_wr + 1) % IFL_IDX_WRAP) {
                    uint32_t i = s->ifl_wr % IFL_ENTRIES;

                    s->ifl_ticket[i] = sstar_ifado_scl_ticket(
                        ifl_ld32(s->ifl_ring + i * IFL_ENTRY + 0x58));
                }
                if (!timer_pending(s->ifl_timer)) {
                    timer_mod(s->ifl_timer,
                              qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                              IFL_PIC_NS);
                }
            }
        }
        return;
    }
    if (off < CTRL + SLOTS * SLOT_STRIDE && off % SLOT_STRIDE == 0 &&
        (v & SLOT_BUSY) && s->running) {
        if (s->ifado) {
            uint32_t prog = s->regs[(off + 8) >> 2];

            s->ticket[off / SLOT_STRIDE] = v & SLOT_HANDSHAKE ?
                sstar_ifado_scl_ticket((uint64_t)
                    venc_prog_reg(prog, PROG_SRC_Y) << 4) : 0;
            if (s->trace) {
                venc_dump_prog(prog);
            }
        }
#ifdef SSTAR_VENC_LIBAVCODEC
        if (!s->ifado) {
            venc_submit(s, off / SLOT_STRIDE, v, true);
        }
#endif
        s->pending |= 1u << (off / SLOT_STRIDE);
        s->due[off / SLOT_STRIDE] = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                                    (int64_t)s->done_us * 1000;
        venc_arm(s);
    }
}

static uint64_t sstar_venc_read(void *opaque, hwaddr off, unsigned size)
{
    SstarVencState *s = opaque;
    uint32_t v = sstar_venc_reg_read(s, off & ~3);


    v >>= (off & 3) * 8;
    if (size < 4) {
        v &= (1u << (size * 8)) - 1;
    }
    if (s->trace) {
        qemu_log("sstar-venc: R %s+0x%03x = 0x%08x\n",
                 off >= ENC ? "enc" : "ctrl", (unsigned)(off & 0x3FF), v);
    }
    return v;
}

static void sstar_venc_write(void *opaque, hwaddr off, uint64_t val,
                             unsigned size)
{
    SstarVencState *s = opaque;
    uint32_t v = val;

    if (size < 4) {
        int sh = (off & 3) * 8;
        uint32_t mask = ((1u << (size * 8)) - 1) << sh;

        v = (*venc_reg(s, off & ~3) & ~mask) | ((v << sh) & mask);
    }
    if (s->trace) {
        qemu_log("sstar-venc: W %s+0x%03x = 0x%08x\n",
                 off >= ENC ? "enc" : "ctrl", (unsigned)(off & 0x3FC), v);
    }
    sstar_venc_reg_write(s, off & ~3, v);
}

static const MemoryRegionOps sstar_venc_ops = {
    .read = sstar_venc_read,
    .write = sstar_venc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static void sstar_venc_reset(DeviceState *dev)
{
    SstarVencState *s = SSTAR_VENC(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->running = false;
    s->halted = false;
#ifdef SSTAR_VENC_LIBAVCODEC
    venc_drop_ready(s);
#endif
    ifado_drop_output(s);
    s->out_valid = 0;
    memset(s->ticket, 0, sizeof(s->ticket));
    s->pending = s->done = 0;
    s->rq_len = 0;
    timer_del(s->job);
    timer_del(s->next);
    timer_del(s->ifl_timer);
    g_clear_pointer(&s->ifl_yuv, g_free);
    s->ifl_scaled = 0;
    s->ifl_ring = s->ifl_rd = s->ifl_wr = 0;

    qemu_set_irq(s->irq, 0);
}

static void sstar_venc_realize(DeviceState *dev, Error **errp)
{
    SstarVencState *s = SSTAR_VENC(dev);

    s->job = timer_new_ns(QEMU_CLOCK_VIRTUAL, sstar_venc_job, s);
    s->next = timer_new_ns(QEMU_CLOCK_VIRTUAL, sstar_venc_next, s);
    s->ifl_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, ifl_run, s);
#ifdef SSTAR_VENC_LIBAVCODEC
    {
        int i;

        for (i = 0; i < ENCODERS; i++) {
            s->enc[i].ctx = -1;
        }
    }
#endif
}

static void sstar_venc_init(Object *obj)
{
    SstarVencState *s = SSTAR_VENC(obj);

    memory_region_init_io(&s->iomem, obj, &sstar_venc_ops, s,
                          TYPE_SSTAR_VENC, VENC_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static const Property sstar_venc_props[] = {
    DEFINE_PROP_UINT32("done-us", SstarVencState, done_us, 10000),
    DEFINE_PROP_STRING("dump", SstarVencState, dump),
    DEFINE_PROP_BOOL("trace", SstarVencState, trace, false),
    DEFINE_PROP_BOOL("iford", SstarVencState, iford, false),
    DEFINE_PROP_BOOL("ifado", SstarVencState, ifado, false),
    DEFINE_PROP_BOOL("cmd-ring", SstarVencState, cmd_ring, false),
};

static const VMStateDescription vmstate_sstar_venc_report = {
    .name = TYPE_SSTAR_VENC "/report",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8(n, SstarVencReport),
        VMSTATE_UINT32(irq, SstarVencReport),
        VMSTATE_END_OF_LIST()
    }
};

/*
 * The encoded frames of fired jobs are host memory, not state: they are
 * encoded again from the guest's program once loaded.
 */
static int sstar_venc_post_load(void *opaque, int version_id)
{
#ifdef SSTAR_VENC_LIBAVCODEC
    SstarVencState *s = opaque;
    int n;

    venc_drop_ready(s);
    for (n = 0; n < SLOTS; n++) {
        if (!s->ifado && (s->pending & (1u << n))) {
            venc_submit(s, n, s->regs[(CTRL + n * SLOT_STRIDE) >> 2], false);
        }
    }
#endif
    return 0;
}

static bool sstar_venc_ifl_needed(void *opaque)
{
    return ((SstarVencState *)opaque)->cmd_ring;
}

static int sstar_venc_ifl_post_load(void *opaque, int version_id)
{
    SstarVencState *s = opaque;
    int i;

    /* the reference pictures are host state: start the streams again */
    for (i = 0; i < IFL_CTXS; i++) {
        s->ifl_restart[i] = true;
    }
    /* the scaler's frames are not saved, so nothing may wait for one */
    memset(s->ifl_ticket, 0, sizeof(s->ifl_ticket));
    g_clear_pointer(&s->ifl_yuv, g_free);
    s->ifl_scaled = 0;
    return 0;
}

static const VMStateDescription vmstate_sstar_venc_ifl = {
    .name = TYPE_SSTAR_VENC "/cmd-ring",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = sstar_venc_ifl_needed,
    .post_load = sstar_venc_ifl_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(ifl_ring, SstarVencState),
        VMSTATE_UINT32(ifl_rd, SstarVencState),
        VMSTATE_UINT32(ifl_wr, SstarVencState),
        VMSTATE_UINT32_ARRAY(ifl_pics, SstarVencState, IFL_CTXS),
        VMSTATE_TIMER_PTR(ifl_timer, SstarVencState),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_sstar_venc = {
    .name = TYPE_SSTAR_VENC,
    .version_id = 2,
    .minimum_version_id = 2,
    .post_load = sstar_venc_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, SstarVencState, VENC_SIZE / 4),
        VMSTATE_BOOL(running, SstarVencState),
        VMSTATE_BOOL(halted, SstarVencState),
        VMSTATE_UINT8(pending, SstarVencState),
        VMSTATE_UINT8(done, SstarVencState),
        VMSTATE_UINT32_ARRAY(bs, SstarVencState, SLOTS),
        VMSTATE_UINT8_ARRAY(ctx, SstarVencState, SLOTS),
        VMSTATE_TIMER_PTR(job, SstarVencState),
        VMSTATE_STRUCT_ARRAY(rq, SstarVencState, 2 * SLOTS, 1,
                             vmstate_sstar_venc_report, SstarVencReport),
        VMSTATE_UINT32(rq_head, SstarVencState),
        VMSTATE_UINT32(rq_len, SstarVencState),
        VMSTATE_UINT32_ARRAY(out_base, SstarVencState, CONTEXTS),
        VMSTATE_UINT32_ARRAY(out_units, SstarVencState, CONTEXTS),
        VMSTATE_UINT64(out_valid, SstarVencState),
        VMSTATE_UINT32_ARRAY(bytes, SstarVencState, SLOTS),
        VMSTATE_INT64_ARRAY(due, SstarVencState, SLOTS),
        VMSTATE_TIMER_PTR(next, SstarVencState),
        VMSTATE_END_OF_LIST()
    },
    .subsections = (const VMStateDescription * const []) {
        &vmstate_sstar_venc_ifl,
        NULL
    }
};

static void sstar_venc_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = sstar_venc_realize;
    device_class_set_legacy_reset(dc, sstar_venc_reset);
    device_class_set_props(dc, sstar_venc_props);
    dc->vmsd = &vmstate_sstar_venc;
}

static const TypeInfo sstar_venc_info = {
    .name           = TYPE_SSTAR_VENC,
    .parent         = TYPE_SYS_BUS_DEVICE,
    .instance_size  = sizeof(SstarVencState),
    .instance_init  = sstar_venc_init,
    .class_init     = sstar_venc_class_init,
};

static void sstar_venc_register_types(void)
{
    type_register_static(&sstar_venc_info);
}

type_init(sstar_venc_register_types)
