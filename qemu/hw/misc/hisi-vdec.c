/*
 * HiSilicon video decoder of the Hi3536DV100 (0x13200000): the VDH
 * (H.264 / H.265 slice decoder, "vdm", SPI 21) and the SCD (start-code
 * detector, "scd", SPI 23) that feeds it, as the vendor firmware library
 * vfmw (hi3536dv100_vfmw.ko, VDMHAL_V400R001 / H264HAL_V400R001 /
 * HEVCHAL_V400R001, the SCD driver) drives them.
 *
 * vfmw does all the syntax work in software: it parses the parameter sets
 * and slice headers, keeps the DPB and builds, per picture, a picture
 * message and a chain of slice messages in DDR.  The hardware decodes the
 * slice data.  This model runs that contract unchanged: it answers the
 * registers, finds the slices the messages point at and decodes them with
 * libavcodec (when pkg-config finds it at build time), writing the picture
 * where the registers say, then reports completion the way vfmw reads it.
 *
 * SCD (window + 0xc800, vfmw WriteScdVtrlReg / ReadScdStateReg /
 * ProcessScdReturn / SM_SCDIntServeProc):
 *   0x800 START        0 then 1 starts a job
 *   0x804 LIST_ADDRESS the source: nodes of three words, first byte, last
 *                      byte (inclusive), next node (0 ends the chain)
 *   0x808 UP_ADDRESS   the records, two words per start code: its address
 *                      in the destination ring, its offset in the
 *                      concatenated source
 *   0x80c UP_LEN       room there, in words
 *   0x810 BUFFER_FIRST / 0x814 BUFFER_LAST   the destination ring (LAST is
 *                      the first byte past it)
 *   0x818 BUFFER_INI   where this job's first byte goes
 *   0x81c INT_MASK     bit 0: 1 masked
 *   0x820 PROTOCOL     the standard [3:0] (0 for both H.264 and H.265)
 *   0x824 INT_CLR      write 1
 *   0x83c / 0x844      the stream's last bytes before this job (vfmw keeps
 *                      them per channel and writes them back); 0x848 says
 *                      which of them count: all six do here (0x3f), so
 *                      vfmw takes 0x83c / 0x844 back as they are
 *   0x840 OVER         bit 0: the job is done (0 while it runs)
 *   0x84c NUM          start codes found [21:0]
 *   0x850 ROLL_ADDR    where the ring wraps: BUFFER_LAST (never 0)
 *   0x854 SRC_EATEN    source bytes consumed: all of them
 *   0x85c              the next free byte of the ring (vfmw's next
 *                      BUFFER_INI)
 * A job copies the source into the ring and records every 00 00 01 it
 * passes, at the first 00.  vfmw cuts NAL units from that and parses
 * their headers with a plain bit reader (BsGet): the SCD drops the
 * emulation prevention bytes (the 03 of 00 00 03) as it copies -- an
 * H.265 VPS, which always has some, does not parse otherwise -- so the
 * ring holds RBSP and the VDH reads slice data from it the same way.
 *
 * VDH (window + 0, VDMHAL_V400R001_* and the H.264 / H.265 StartDec):
 *   0x000 START        0, 1, 0 starts a picture
 *   0x004 REPAIR       0, 1, 0 starts an error-concealment copy (completes
 *                      at once: decoded pictures need none)
 *   0x008 BASIC_CFG0   [19:0] macroblocks - 1
 *   0x00c BASIC_CFG1   [3:0] standard; bit 29 set: the picture goes out as
 *                      lines (VDEC's VIDEO_FORMAT_LINEAR, the DV100's
 *                      default), else in the vendor's 64x16 tiles
 *                      (VIDEO_FORMAT_TILE_64x16, the CV100's default:
 *                      YSTRIDE then strides a row of tiles, 16 lines).
 *                      Tiles are not modelled: such a picture is written as
 *                      lines too, YSTRIDE / 16 apart -- a stand-in, not
 *                      the silicon's layout: hisi-vpss-v2 (CV100) reads a
 *                      tiled source as these lines (its stride register
 *                      says the line's); hisi-vgs still skips one
 *   0x010 AVM_ADDR     the picture message: H.264 word 9, H.265 word 63
 *                      point at the first slice message
 *   0x014 VAM_ADDR     the report ("up message"), four words per slice:
 *                      word 1 its first macroblock, word 2 its last
 *   0x018 STREAM_BASE  slice message word 0 is its stream address minus
 *                      this, word 1 the bit offset in its first 16 bytes;
 *                      word 63 chains to the next slice message (0 ends)
 *   0x01c VDH_STATE    bit 17 decoded, bit 18 error, [16:0] slices decoded
 *   0x020 INT_STATE    bit 0 decoded; written 1s clear
 *   0x024 INT_MASK     bit 0: 1 masked
 *   0x028 VCTRL_STATE  1 idle, 0 decoding
 *   0x060 YSTADDR_1D   the picture: luma here
 *   0x064 YSTRIDE_1D   the luma of 16 lines (a macroblock row), bytes
 *   0x068 UVOFFSET_1D  chroma (V, U interleaved: NV21) at luma + this
 * and in the control block at + 0xc000: 0xc00c 2 for an H.265 picture,
 * 3 for the others (VDMHAL_V400R001_StartHwDecode).
 * H.264 slice messages carry their first macroblock in word 6 [19:0] and
 * their last in word 44.  H.265 ones their first CTB, x | y << 16, in word
 * 9 (the report shares the picture's CTBs out between them in order).
 *
 * Slices are found in the ring the SCD filled, which belongs to one
 * channel: the model keeps each ring's parameter sets (seen by the SCD)
 * and a decoder, so channels decode apart, and where it put each NAL
 * unit.  A slice message points into its NAL unit; that unit, escaped
 * again, after the parameter sets, with the picture's other slices, makes
 * one access unit for libavcodec; the picture it gives is written at once
 * (streams with B pictures would be written one picture late: cameras
 * send none).
 *
 * variant=1 is the Hi3520DV200 (hi3520D_vfmw.ko, hi3520D_chnl.ko): no
 * VDH there -- vfmw hands H.264 pictures to the chnl scheduler, which runs
 * them on the VEDU (0x20620000, the H.264 encoder's block, VEDU_0 = SPI
 * 40), and the SCD is a block of its own (0x10150000, SPI 43) with the
 * registers above at + 0x000 instead of + 0x800, 0x044 its interrupt
 * pending bit.  Two windows then: the SCD's, and the VEDU's
 * (VDEC_DRV_ConfigReg / MakeSliceList / ChnlVeduIntHandler):
 *   0x000 status       bit 8 a decoded picture (0 or 1 an encode's end;
 *                      bit 9 an error, bit 30 a fault the driver panics on)
 *   0x004 INTMASK      0x40000300 for a decode
 *   0x00c INT_CLR      written 1s clear
 *   0x010 START        1
 *   0x020 MODE         bit 25 set with bit 0: a decode
 *   0x050 the size     (w - 1) | (h - 1) << 16
 *   0x110 / 0x114      the picture's Y / C (lines, V first)
 *   0x134              the strides, Y | C << 16, bytes
 *   0x140              the stream base (& ~0x3f)
 *   0x158              the slice list: 64-byte entries, word 0 [23:0] the
 *                      slice's bits and [30:24] its bit offset in its
 *                      first 16 bytes, word 1 those 16 bytes' address
 *                      minus the base, word 6 the next entry (0 ends); an
 *                      entry of 0 bits stands for missing macroblocks
 * A START without bit 25 is an encode (h264e through the same scheduler),
 * not modelled: it ends at once with bit 0 and writes nothing.
 *
 * Without libavcodec the protocol still runs and every picture is
 * reported decoded, its buffer untouched.  trace=on logs every job.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qapi/visitor.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include "system/address-spaces.h"
#include "system/dma.h"

#ifdef HISI_VDEC_LIBAVCODEC
#include <libavcodec/avcodec.h>
#include <libavutil/frame.h>
#include <libavutil/pixfmt.h>
#endif

#define TYPE_HISI_VDEC "hisi-vdec"
OBJECT_DECLARE_SIMPLE_TYPE(HisiVdecState, HISI_VDEC)

#define VDEC_SIZE           0x10000

/* VDH */
#define VDH_START           0x000
#define VDH_REPAIR          0x004
#define VDH_CFG0            0x008
#define VDH_CFG1            0x00c
#define VDH_AVM_ADDR        0x010
#define VDH_VAM_ADDR        0x014
#define VDH_STREAM_BASE     0x018
#define VDH_STATE           0x01c
#define VDH_INT_STATE       0x020
#define VDH_INT_MASK        0x024
#define VDH_VCTRL_STATE     0x028
#define VDH_YSTADDR         0x060
#define VDH_YSTRIDE         0x064
#define VDH_UVOFFSET        0x068

#define VDH_STATE_DONE      (1u << 17)
#define VDH_CFG1_LINEAR     (1u << 29)

#define CTRL_MODE           0xc00c          /* 2: H.265 picture */

/* Hi3520DV200 (variant 1): the SCD's own window, the VEDU */
#define SCD_V1_BASE         0xc800          /* its registers, here */
#define SCD_V1_INT          0x044           /* pending, in its window */
#define VEDU_SIZE           0x10000
#define VEDU_STATUS         0x000
#define VEDU_INTMASK        0x004
#define VEDU_INT_CLR        0x00c
#define VEDU_START          0x010
#define VEDU_MODE           0x020
#define VEDU_Y              0x110
#define VEDU_C              0x114
#define VEDU_STRIDE         0x134
#define VEDU_BASE           0x140
#define VEDU_SLICES         0x158
#define VEDU_MODE_DEC       (1u << 25)
#define VEDU_DEC_DONE       (1u << 8)
#define VEDU_ENC_DONE       (1u << 0)
#define VEDU_MAX_SLICES     137

/* SCD */
#define SCD_START           0xc800
#define SCD_LIST            0xc804
#define SCD_UP_ADDR         0xc808
#define SCD_UP_LEN          0xc80c
#define SCD_BUF_FIRST       0xc810
#define SCD_BUF_LAST        0xc814
#define SCD_BUF_INI         0xc818
#define SCD_INT_MASK        0xc81c
#define SCD_PROTOCOL        0xc820
#define SCD_INT_CLR         0xc824
#define SCD_OVER            0xc840
#define SCD_LAST_MASK       0xc848
#define SCD_NUM             0xc84c
#define SCD_ROLL            0xc850
#define SCD_EATEN           0xc854
#define SCD_NEXT            0xc85c

#define SCD_MAX_NODES       1024
#define SCD_MAX_JOB         (16 * 1024 * 1024)

/* a picture's slice messages: vfmw has 304 slots */
#define VDH_MAX_SLICES      304
/* how far back a slice's NAL unit may start: its header */
#define NAL_MAX             (8 * 1024 * 1024)

#define VDEC_RINGS          32
#define COMBINE_MAX         4096
#define PS_MAX              512

/* both jobs take this long; neither completes inside its START write */
#define SCD_JOB_NS          (200 * 1000)
#define VDH_JOB_NS          (2 * 1000 * 1000)

/* A parameter set, as the SCD saw it go by. */
typedef struct VdecPs {
    uint8_t data[PS_MAX];
    uint32_t len;
} VdecPs;

/*
 * A channel's ring: its parameter sets, by kind (H.264 SPS / PPS, H.265
 * VPS / SPS / PPS), and its decoder.
 */
enum { PS_H264_SPS, PS_H264_PPS, PS_HEVC_VPS, PS_HEVC_SPS, PS_HEVC_PPS,
       PS_KINDS };

/* where the SCD put the ring's last NAL units: start, length (0: open) */
#define NAL_LOG             1024

typedef struct VdecNal {
    uint32_t start, len;
} VdecNal;

typedef struct VdecRing {
    uint32_t first, last, wptr;
    uint32_t used;
    uint32_t zeros;             /* 00 bytes the last job ended with */
    /*
     * the NAL unit the last job ended in, after its start code, as far as
     * a parameter set goes (open_len counts on past PS_MAX: too long)
     */
    uint8_t open[PS_MAX];
    uint32_t open_len;
    bool open_on;
    VdecPs ps[PS_KINDS];
    VdecNal nal[NAL_LOG];
    uint32_t nal_head;          /* the next entry */
#ifdef HISI_VDEC_LIBAVCODEC
    AVCodecContext *ctx;
    bool hevc;
#endif
} VdecRing;

struct HisiVdecState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    MemoryRegion vedu_iomem;            /* variant 1 */
    uint32_t vedu[0x1000 / 4];
    uint32_t variant;
    qemu_irq vdm_irq;
    qemu_irq scd_irq;
    QEMUTimer *vdh_timer;
    QEMUTimer *scd_timer;
    uint32_t regs[VDEC_SIZE / 4];
    bool scd_pending;
    bool repair;                /* the VDH job is a repair */
    bool tiles_logged;          /* the tiled stand-in said once */
    uint32_t vdh_jobs, scd_jobs, pictures;
    VdecRing ring[VDEC_RINGS];
    uint32_t tick;
    bool trace;
#ifdef HISI_VDEC_LIBAVCODEC
    AVPacket *pkt;
    AVFrame *frame;
#endif
};

static uint32_t *reg(HisiVdecState *s, hwaddr off)
{
    return &s->regs[off / 4];
}

static uint32_t ld32(hwaddr a)
{
    uint32_t v = 0;

    address_space_read(&address_space_memory, a, MEMTXATTRS_UNSPECIFIED,
                       &v, 4);
    return le32_to_cpu(v);
}

static void st32(hwaddr a, uint32_t v)
{
    v = cpu_to_le32(v);
    address_space_write(&address_space_memory, a, MEMTXATTRS_UNSPECIFIED,
                        &v, 4);
}

static void hisi_vdec_update_irq(HisiVdecState *s)
{
    if (s->variant) {
        qemu_set_irq(s->vdm_irq, (s->vedu[VEDU_STATUS / 4] &
                                  s->vedu[VEDU_INTMASK / 4]) != 0);
    } else {
        qemu_set_irq(s->vdm_irq, (*reg(s, VDH_INT_STATE) &
                                  ~*reg(s, VDH_INT_MASK) & 1) != 0);
    }
    qemu_set_irq(s->scd_irq, s->scd_pending &&
                             !(*reg(s, SCD_INT_MASK) & 1));
}

/* The ring at first..last, made (or recycled, least used first) if new. */
static VdecRing *hisi_vdec_ring(HisiVdecState *s, uint32_t first,
                                uint32_t last, bool make)
{
    VdecRing *r = NULL;
    int i;

    for (i = 0; i < VDEC_RINGS; i++) {
        if (s->ring[i].first == first && s->ring[i].last == last &&
            s->ring[i].last) {
            r = &s->ring[i];
            r->used = ++s->tick;
            return r;
        }
        if (!r || s->ring[i].used < r->used) {
            r = &s->ring[i];
        }
    }
    if (!make) {
        return NULL;
    }
#ifdef HISI_VDEC_LIBAVCODEC
    avcodec_free_context(&r->ctx);
#endif
    memset(r, 0, sizeof(*r));
    r->first = first;
    r->last = last;
    r->wptr = first;
    r->used = ++s->tick;
    return r;
}

/*
 * The ring holding address *a.  A NAL unit the ring's end cut in two is
 * made whole by vfmw (HEVC_CombinePacket and its H.264 twin): it copies
 * the part at the end to just before the ring's first byte (the 4 KiB
 * there are kept for it), and its slices then point there.  Those bytes
 * are the ones still at the ring's end: *a becomes that address.
 */
static VdecRing *hisi_vdec_ring_at(HisiVdecState *s, uint32_t *a)
{
    int i;

    for (i = 0; i < VDEC_RINGS; i++) {
        VdecRing *r = &s->ring[i];

        if (!r->last) {
            continue;
        }
        if (*a >= r->first && *a < r->last) {
            r->used = ++s->tick;
            return r;
        }
        if (*a < r->first &&
            r->first - *a <= MIN(COMBINE_MAX, r->last - r->first)) {
            *a = r->last - (r->first - *a);
            r->used = ++s->tick;
            return r;
        }
    }
    return NULL;
}

static uint32_t ring_add(VdecRing *r, uint32_t a, int64_t d)
{
    int64_t size = r->last - r->first;
    int64_t o = ((int64_t)(a - r->first) + d) % size;

    return r->first + (o < 0 ? o + size : o);
}

/* bytes from a forward to b in the ring */
static uint32_t ring_dist(VdecRing *r, uint32_t a, uint32_t b)
{
    return b >= a ? b - a : (r->last - a) + (b - r->first);
}

/* a NAL unit starts at d (its start code's first 00): close the last */
static void hisi_vdec_log_nal(VdecRing *r, uint32_t d)
{
    VdecNal *prev = &r->nal[(r->nal_head + NAL_LOG - 1) % NAL_LOG];

    if (prev->start && !prev->len) {
        prev->len = ring_dist(r, prev->start, d);
    }
    r->nal[r->nal_head].start = d;
    r->nal[r->nal_head].len = 0;
    r->nal_head = (r->nal_head + 1) % NAL_LOG;
}

/* ---- SCD ---- */

/*
 * A parameter set going by: kept for the ring's decoder.  Which codec the
 * stream is the SCD is not told (PROTOCOL is 0 for both), but the two
 * NAL headers do not collide for parameter sets: H.264 SPS / PPS are 0x67
 * / 0x68 (with nal_ref_idc 3; any ref_idc), H.265 VPS / SPS / PPS 0x40 /
 * 0x42 / 0x44 followed by 0x01.
 */
static void hisi_vdec_note_ps(VdecRing *r, const uint8_t *nal, uint32_t len)
{
    int kind = -1;

    /* nal is the unit after its start code; trailing zeros are not its */
    while (len && !nal[len - 1]) {
        len--;
    }
    if (len < 1) {
        return;
    }
    if (len >= 2 && nal[1] == 0x01 && !(nal[0] & 0x81)) {
        switch ((nal[0] >> 1) & 0x3f) {
        case 32:
            kind = PS_HEVC_VPS;
            break;
        case 33:
            kind = PS_HEVC_SPS;
            break;
        case 34:
            kind = PS_HEVC_PPS;
            break;
        }
    }
    if (kind < 0 && !(nal[0] & 0x80)) {
        switch (nal[0] & 0x1f) {
        case 7:
            kind = PS_H264_SPS;
            break;
        case 8:
            kind = PS_H264_PPS;
            break;
        }
    }
    if (kind < 0 || len + 3 > PS_MAX) {
        return;
    }
    memcpy(r->ps[kind].data, "\0\0\1", 3);
    memcpy(r->ps[kind].data + 3, nal, len);
    r->ps[kind].len = len + 3;
}

/* more of the unit the last job ended in */
static void hisi_vdec_open_add(VdecRing *r, const uint8_t *p, uint32_t len)
{
    if (r->open_len < PS_MAX) {
        memcpy(r->open + r->open_len, p, MIN(len, PS_MAX - r->open_len));
    }
    r->open_len = MIN(r->open_len + MIN(len, PS_MAX + 1), PS_MAX + 1);
}

/* that unit ends: a parameter set when it fits */
static void hisi_vdec_open_close(VdecRing *r)
{
    if (r->open_on && r->open_len <= PS_MAX) {
        hisi_vdec_note_ps(r, r->open, r->open_len);
    }
    r->open_on = false;
    r->open_len = 0;
}

static void hisi_vdec_scd_run(HisiVdecState *s)
{
    uint32_t node = *reg(s, SCD_LIST);
    uint32_t up = *reg(s, SCD_UP_ADDR);
    uint32_t up_max = *reg(s, SCD_UP_LEN) / 2;
    uint32_t first = *reg(s, SCD_BUF_FIRST), last = *reg(s, SCD_BUF_LAST);
    uint32_t wptr = *reg(s, SCD_BUF_INI);
    g_autofree uint8_t *src = NULL, *out = NULL;
    uint32_t len = 0, cap = 0, found = 0, n, i, o = 0, zeros;
    uint64_t plen;
    uint32_t ps_at = UINT32_MAX;
    VdecRing *r;

    if (last <= first || wptr < first || wptr >= last) {
        qemu_log_mask(LOG_GUEST_ERROR, "hisi-vdec: SCD ring %08x..%08x, "
                      "start %08x\n", first, last, wptr);
        return;
    }
    r = hisi_vdec_ring(s, first, last, true);

    /* the source, the chain's packets end to end */
    for (n = 0; node && n < SCD_MAX_NODES; n++) {
        uint32_t a = ld32(node), b = ld32(node + 4);

        /*
         * The node's last byte is the guest's: its length in 64 bits, and
         * checked against what the job has left before it is added, so
         * no sum can wrap past the limit (or past the buffer).
         */
        plen = (uint64_t)b + 1 - a;
        if (b < a || plen > SCD_MAX_JOB - len) {
            qemu_log_mask(LOG_GUEST_ERROR, "hisi-vdec: SCD packet "
                          "%08x..%08x refused (%u bytes so far)\n", a, b,
                          len);
            break;
        }
        if (len + plen > cap) {
            cap = MIN(MAX(len + plen, (uint64_t)cap * 2), SCD_MAX_JOB);
            src = g_realloc(src, cap);
        }
        address_space_read(&address_space_memory, a, MEMTXATTRS_UNSPECIFIED,
                           src + len, plen);
        len += plen;
        node = ld32(node + 8);
    }

    /*
     * into the ring without emulation prevention bytes, recording the
     * start codes (in the source: 00 00 01 never occurs escaped).  A
     * start code the last job's end cut -- it ended in 00 00 or 00, this
     * one begins with 01 or 00 01 -- is recorded where its first 00 went
     * in the ring, the last job's bytes, at source offset 0: the zeros
     * the ring's last job ended with are kept for that.
     */
    out = g_malloc(len + 1);
    zeros = r->zeros;
    for (i = 0; i < len; i++) {
        uint8_t b = src[i];
        bool cut = b == 1 && i < 2 && zeros >= 2;

        if (b == 3 && zeros >= 2) {
            zeros = 0;
            continue;
        }
        if (cut || (!b && i + 2 < len && !src[i + 1] && src[i + 2] == 1)) {
            uint32_t d = ring_add(r, wptr, cut ? (int64_t)o - 2 : o);

            if (found < up_max) {
                st32(up + found * 8, d);
                st32(up + found * 8 + 4, cut ? 0 : i);
            }
            found++;
            hisi_vdec_log_nal(r, d);
            if (ps_at != UINT32_MAX) {
                hisi_vdec_note_ps(r, src + ps_at, i - ps_at);
            } else if (r->open_on) {
                /* the last job's unit, to here (a cut start code's zeros
                 * are its tail, which note_ps drops) */
                hisi_vdec_open_add(r, src, cut ? 0 : i);
                hisi_vdec_open_close(r);
            }
            ps_at = cut ? i + 1 : i + 3;    /* the unit's header byte */
        }
        out[o++] = b;
        zeros = b ? 0 : zeros + 1;
    }
    r->zeros = zeros;
    /*
     * The unit the job ends in may go on in the next one: kept until a
     * start code ends it, then taken if it is a parameter set
     */
    if (ps_at != UINT32_MAX) {
        r->open_on = true;
        r->open_len = 0;
        if (ps_at < len) {
            hisi_vdec_open_add(r, src + ps_at, len - ps_at);
        }
    } else if (r->open_on) {
        hisi_vdec_open_add(r, src, len);
    }
    for (i = 0; i < o; ) {
        uint32_t chunk = MIN(o - i, last - wptr);

        address_space_write(&address_space_memory, wptr,
                            MEMTXATTRS_UNSPECIFIED, out + i, chunk);
        i += chunk;
        wptr += chunk;
        if (wptr >= last) {
            wptr = first;
        }
    }
    r->wptr = wptr;

    *reg(s, SCD_NUM) = MIN(found, 0x3fffff);
    *reg(s, SCD_ROLL) = last;
    *reg(s, SCD_EATEN) = len;
    *reg(s, SCD_NEXT) = wptr;
    *reg(s, SCD_LAST_MASK) = 0x3f;
    if (s->trace) {
        qemu_log("hisi-vdec: SCD job %u: %u packets, %u bytes (%u written), "
                 "%u start codes, ring %08x..%08x from %08x to %08x\n",
                 s->scd_jobs, n, len, o, found, first, last,
                 *reg(s, SCD_BUF_INI), wptr);
    }
}

static void hisi_vdec_scd_done(void *opaque)
{
    HisiVdecState *s = opaque;

    hisi_vdec_scd_run(s);
    *reg(s, SCD_OVER) |= 1;
    s->scd_pending = true;
    hisi_vdec_update_irq(s);
}

/* ---- VDH ---- */

#ifdef HISI_VDEC_LIBAVCODEC
/* len bytes of the ring from a, wrapping at its end. */
static void ring_read(VdecRing *r, uint32_t a, uint8_t *buf, uint32_t len)
{
    while (len) {
        uint32_t n = MIN(len, r->last - a);

        address_space_read(&address_space_memory, a, MEMTXATTRS_UNSPECIFIED,
                           buf, n);
        buf += n;
        len -= n;
        a += n;
        if (a >= r->last) {
            a = r->first;
        }
    }
}

static AVCodecContext *hisi_vdec_ctx(VdecRing *r, bool hevc)
{
    const AVCodec *codec;

    if (r->ctx && r->hevc == hevc) {
        return r->ctx;
    }
    avcodec_free_context(&r->ctx);
    codec = avcodec_find_decoder(hevc ? AV_CODEC_ID_HEVC : AV_CODEC_ID_H264);
    if (!codec) {
        return NULL;
    }
    r->ctx = avcodec_alloc_context3(codec);
    if (!r->ctx) {
        return NULL;
    }
    r->ctx->flags |= AV_CODEC_FLAG_LOW_DELAY;
    r->ctx->thread_count = 1;
    if (avcodec_open2(r->ctx, codec, NULL) < 0) {
        avcodec_free_context(&r->ctx);
        return NULL;
    }
    r->hevc = hevc;
    return r->ctx;
}

/* Append to the packet, growing it. */
static bool pkt_put(AVPacket *pkt, const uint8_t *p, uint32_t len)
{
    int old = pkt->size;

    if (av_grow_packet(pkt, len) < 0) {
        return false;
    }
    memcpy(pkt->data + old, p, len);
    return true;
}

/*
 * The NAL unit holding stream address a, as the SCD logged it, escaped
 * again (00 00 03 before 00..03 after 00 00) behind its start code, onto
 * the packet; trailing zeros (a four-byte start code's first) dropped.
 */
static bool hisi_vdec_put_nal(VdecRing *r, uint32_t a, AVPacket *pkt,
                              uint32_t *nal_start)
{
    g_autofree uint8_t *buf = NULL, *esc = NULL;
    uint32_t start = 0, len = 0, k, e, zeros = 0;
    int i;

    for (i = 1; i <= NAL_LOG; i++) {
        VdecNal *n = &r->nal[(r->nal_head + NAL_LOG - i) % NAL_LOG];
        uint32_t l = n->len ? n->len : ring_dist(r, n->start, r->wptr);

        if (!n->start) {
            break;
        }
        if (ring_dist(r, n->start, a) < l) {
            start = n->start;
            len = l;
            break;
        }
    }
    if (len < 4 || len > NAL_MAX) {
        return false;
    }
    *nal_start = start;
    buf = g_malloc(len);
    ring_read(r, start, buf, len);
    while (len > 4 && !buf[len - 1]) {
        len--;
    }
    esc = g_malloc(len + len / 2 + 3);
    memcpy(esc, buf, 3);
    for (k = 3, e = 3; k < len; k++) {
        if (zeros >= 2 && buf[k] <= 3) {
            esc[e++] = 3;
            zeros = 0;
        }
        esc[e++] = buf[k];
        zeros = buf[k] ? 0 : zeros + 1;
    }
    return pkt_put(pkt, esc, e);
}

/* The picture to the frame store, as lines: Y, then V and U interleaved. */
static void hisi_vdec_put_picture(AVFrame *f, hwaddr y, hwaddr c,
                                  uint32_t stride)
{
    g_autofree uint8_t *line = NULL;
    int r, x, w = f->width, h = f->height;

    if (!stride) {
        return;
    }
    w = MIN(w, (int)stride);
    for (r = 0; r < h; r++) {
        dma_memory_write(&address_space_memory, y + (hwaddr)r * stride,
                         f->data[0] + r * f->linesize[0], w,
                         MEMTXATTRS_UNSPECIFIED);
    }
    line = g_malloc(w + 1);
    for (r = 0; r < h / 2; r++) {
        for (x = 0; x < w / 2; x++) {
            line[2 * x] = f->data[2][r * f->linesize[2] + x];
            line[2 * x + 1] = f->data[1][r * f->linesize[1] + x];
        }
        dma_memory_write(&address_space_memory, c + (hwaddr)r * stride,
                         line, w & ~1, MEMTXATTRS_UNSPECIFIED);
    }
}
#endif

/*
 * The access unit of the n slices whose NAL units hold the stream
 * addresses addr, after the ring's parameter sets, decoded into the
 * picture at y / c (lines, stride bytes).
 */
static void hisi_vdec_decode(HisiVdecState *s, VdecRing *r, bool hevc,
                             const uint32_t *addr, uint32_t n, hwaddr y,
                             hwaddr c, uint32_t stride)
{
#ifdef HISI_VDEC_LIBAVCODEC
    uint32_t i;
    AVCodecContext *ctx = hisi_vdec_ctx(r, hevc);
    uint32_t last_nal = UINT32_MAX, nal;
    int k, k0 = hevc ? PS_HEVC_VPS : PS_H264_SPS;
    int k1 = hevc ? PS_HEVC_PPS : PS_H264_PPS;
    int ret;

    if (!ctx) {
        return;
    }
    av_packet_unref(s->pkt);
    for (k = k0; k <= k1; k++) {
        if (r->ps[k].len) {
            pkt_put(s->pkt, r->ps[k].data, r->ps[k].len);
        }
    }
    for (i = 0; i < n; i++) {
        uint32_t before = s->pkt->size;

        if (!hisi_vdec_put_nal(r, addr[i], s->pkt, &nal)) {
            qemu_log_mask(LOG_GUEST_ERROR, "hisi-vdec: job %u: no "
                          "NAL unit at %08x\n", s->vdh_jobs, addr[i]);
            continue;
        }
        if (nal == last_nal) {          /* two messages, one NAL */
            av_shrink_packet(s->pkt, before);
        }
        last_nal = nal;
    }
    ret = avcodec_send_packet(ctx, s->pkt);
    if (s->trace) {
        qemu_log("hisi-vdec: job %u: %d bytes to libavcodec: %d\n",
                 s->vdh_jobs, s->pkt->size, ret);
    }
    if (ret >= 0) {
        while (avcodec_receive_frame(ctx, s->frame) >= 0) {
            if (s->frame->format == AV_PIX_FMT_YUV420P ||
                s->frame->format == AV_PIX_FMT_YUVJ420P) {
                hisi_vdec_put_picture(s->frame, y, c, stride);
                s->pictures++;
                if (s->trace) {
                    qemu_log("hisi-vdec: job %u: picture %dx%d\n",
                             s->vdh_jobs, s->frame->width,
                             s->frame->height);
                }
            } else {
                qemu_log_mask(LOG_UNIMP, "hisi-vdec: picture format %d "
                              "not written\n", s->frame->format);
            }
            av_frame_unref(s->frame);
        }
    }
    av_packet_unref(s->pkt);
#endif
}

/*
 * One picture: walk its slice messages, report each slice decoded over
 * the macroblocks (CTBs) it claims, and decode the access unit they make.
 */
static void hisi_vdec_vdh_run(HisiVdecState *s)
{
    bool hevc = *reg(s, CTRL_MODE) == 2;
    uint32_t base = *reg(s, VDH_STREAM_BASE) & ~15u;
    uint32_t pic = *reg(s, VDH_AVM_ADDR) & ~15u;
    uint32_t up = *reg(s, VDH_VAM_ADDR) & ~15u;
    uint32_t mbs = (*reg(s, VDH_CFG0) & 0xfffff) + 1;
    uint32_t slice, first_mb[VDH_MAX_SLICES], addr[VDH_MAX_SLICES];
    uint32_t n = 0, i;
    VdecRing *r = NULL;

    slice = ld32(pic + (hevc ? 63 : 9) * 4) & ~15u;
    while (slice && n < VDH_MAX_SLICES) {
        uint32_t w0 = ld32(slice), w1 = ld32(slice + 4);

        addr[n] = base + w0 + (w1 >> 3);
        if (hevc) {
            /* first CTB, x | y << 16: in CTBs of the picture's width */
            first_mb[n] = ld32(slice + 9 * 4);
        } else {
            first_mb[n] = ld32(slice + 6 * 4) & 0xfffff;
        }
        n++;
        slice = ld32(slice + 63 * 4) & ~15u;
    }

    if (hevc) {
        /*
         * An H.265 slice message has its first CTB as x | y << 16, and no
         * register says the picture's width in CTBs (CFG0 has its CTB
         * count): the report shares the CTBs out between the slices in
         * order, which covers the picture as the decoded slices do.
         */
        for (i = 0; i < n; i++) {
            first_mb[i] = i ? (uint64_t)mbs * i / n : 0;
        }
    }
    for (i = 0; i < n; i++) {
        uint32_t end = i + 1 < n ? first_mb[i + 1] - 1 : mbs - 1;

        st32(up + i * 16, 0);
        st32(up + i * 16 + 4, first_mb[i]);
        st32(up + i * 16 + 8, end);
        st32(up + i * 16 + 12, 0);
    }
    *reg(s, VDH_STATE) = VDH_STATE_DONE | n;

    if (n) {
        r = hisi_vdec_ring_at(s, &addr[0]);
        for (i = 1; r && i < n; i++) {
            hisi_vdec_ring_at(s, &addr[i]);
        }
    }
    if (s->trace) {
        qemu_log("hisi-vdec: VDH job %u: %s, %u slices, %u MBs, first at "
                 "%08x (%s), out %08x stride %u uvoff %x cfg1 %08x\n",
                 s->vdh_jobs, hevc ? "H.265" : "H.264", n, mbs,
                 n ? addr[0] : 0, r ? "ring" : "no ring",
                 *reg(s, VDH_YSTADDR), *reg(s, VDH_YSTRIDE),
                 *reg(s, VDH_UVOFFSET), *reg(s, VDH_CFG1));
    }
    if (!r) {
        if (n) {
            qemu_log_mask(LOG_GUEST_ERROR, "hisi-vdec: VDH job %u: slice at "
                          "%08x, in no ring the SCD filled\n", s->vdh_jobs,
                          addr[0]);
        }
        return;
    }
    if (!(*reg(s, VDH_CFG1) & VDH_CFG1_LINEAR) && !s->tiles_logged) {
        qemu_log_mask(LOG_UNIMP, "hisi-vdec: tiled output (CFG1 %08x) is "
                      "written as lines, the models' stand-in\n",
                      *reg(s, VDH_CFG1));
        s->tiles_logged = true;
    }

    /* lines: YSTRIDE is a line's 16 times over, linear or a tile row */
    hisi_vdec_decode(s, r, hevc, addr, n, *reg(s, VDH_YSTADDR),
                     *reg(s, VDH_YSTADDR) + *reg(s, VDH_UVOFFSET),
                     *reg(s, VDH_YSTRIDE) / 16);
}

static void hisi_vdec_vedu_done(HisiVdecState *s);

static void hisi_vdec_vdh_done(void *opaque)
{
    HisiVdecState *s = opaque;

    if (s->variant) {
        hisi_vdec_vedu_done(s);
        hisi_vdec_update_irq(s);
        return;
    }
    if (s->repair) {
        s->repair = false;
    } else {
        hisi_vdec_vdh_run(s);
    }
    *reg(s, VDH_VCTRL_STATE) = 1;
    *reg(s, VDH_INT_STATE) |= 1;
    hisi_vdec_update_irq(s);
}

/*
 * A VEDU job (variant 1): a decode walks the slice list, finds the
 * slices in the SCD's ring and decodes them into the picture.
 */
static void hisi_vdec_vedu_done(HisiVdecState *s)
{
    uint32_t *v = s->vedu;
    uint32_t base = v[VEDU_BASE / 4] & ~0x3fu;
    uint32_t e = v[VEDU_SLICES / 4] & ~15u;
    uint32_t addr[VEDU_MAX_SLICES], n = 0, k;
    VdecRing *r = NULL;

    if (!(v[VEDU_MODE / 4] & VEDU_MODE_DEC)) {
        qemu_log_mask(LOG_UNIMP, "hisi-vdec: VEDU encode job (mode %08x) "
                      "not modelled\n", v[VEDU_MODE / 4]);
        v[VEDU_STATUS / 4] |= VEDU_ENC_DONE;
        return;
    }
    for (k = 0; e && k < VEDU_MAX_SLICES; k++) {
        uint32_t w0 = ld32(e), w1 = ld32(e + 4);

        if (w0 & 0xffffff) {
            addr[n++] = base + (w1 & 0xffffff) + ((w0 >> 24) & 0x7f) / 8;
        }
        e = ld32(e + 6 * 4) & ~15u;
    }
    if (n) {
        r = hisi_vdec_ring_at(s, &addr[0]);
        for (k = 1; r && k < n; k++) {
            hisi_vdec_ring_at(s, &addr[k]);
        }
    }
    if (s->trace) {
        qemu_log("hisi-vdec: VEDU job %u: H.264, %u slices, first at %08x "
                 "(%s), out %08x / %08x stride %u\n", s->vdh_jobs, n,
                 n ? addr[0] : 0, r ? "ring" : "no ring", v[VEDU_Y / 4],
                 v[VEDU_C / 4], v[VEDU_STRIDE / 4] & 0xffff);
    }
    if (r) {
        hisi_vdec_decode(s, r, false, addr, n, v[VEDU_Y / 4],
                         v[VEDU_C / 4], v[VEDU_STRIDE / 4] & 0xffff);
    } else if (n) {
        qemu_log_mask(LOG_GUEST_ERROR, "hisi-vdec: VEDU job %u: slice at "
                      "%08x, in no ring the SCD filled\n", s->vdh_jobs,
                      addr[0]);
    }
    v[VEDU_STATUS / 4] |= VEDU_DEC_DONE;
}

static uint64_t hisi_vdec_vedu_read(void *opaque, hwaddr off, unsigned size)
{
    HisiVdecState *s = opaque;

    return off < sizeof(s->vedu) ? s->vedu[off / 4] : 0;
}

static void hisi_vdec_vedu_write(void *opaque, hwaddr off, uint64_t val,
                                 unsigned size)
{
    HisiVdecState *s = opaque;

    if (off >= sizeof(s->vedu)) {
        return;
    }
    switch (off) {
    case VEDU_STATUS:
        return;
    case VEDU_INT_CLR:
        s->vedu[VEDU_STATUS / 4] &= ~val;
        break;
    case VEDU_START:
        if (val & 1) {
            s->vdh_jobs++;
            timer_mod(s->vdh_timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + VDH_JOB_NS);
        }
        return;
    default:
        s->vedu[off / 4] = val;
        break;
    }
    hisi_vdec_update_irq(s);
}

static const MemoryRegionOps hisi_vdec_vedu_ops = {
    .read = hisi_vdec_vedu_read,
    .write = hisi_vdec_vedu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static uint64_t hisi_vdec_read(void *opaque, hwaddr off, unsigned size)
{
    HisiVdecState *s = opaque;

    if (s->variant) {
        if ((off & ~3) == SCD_V1_INT) {
            return s->scd_pending;
        }
        off = off < VDEC_SIZE - SCD_V1_BASE ? off + SCD_V1_BASE : 0;
    }
    return *reg(s, off & ~3);
}

static void hisi_vdec_write(void *opaque, hwaddr off, uint64_t val,
                            unsigned size)
{
    HisiVdecState *s = opaque;
    uint32_t old;

    off &= ~3;
    if (s->variant) {
        if (off >= VDEC_SIZE - SCD_V1_BASE || off == SCD_V1_INT) {
            return;
        }
        off += SCD_V1_BASE;
    }
    old = *reg(s, off);
    switch (off) {
    case VDH_START:
        *reg(s, off) = val;
        if ((val & 1) && !(old & 1)) {
            s->vdh_jobs++;
            *reg(s, VDH_VCTRL_STATE) = 0;
            *reg(s, VDH_STATE) = 0;
            timer_mod(s->vdh_timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + VDH_JOB_NS);
        }
        return;
    case VDH_REPAIR:
        *reg(s, off) = val;
        if ((val & 1) && !(old & 1)) {
            /* nothing to conceal: done */
            s->repair = true;
            *reg(s, VDH_STATE) = VDH_STATE_DONE;
            *reg(s, VDH_VCTRL_STATE) = 0;
            timer_mod(s->vdh_timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + VDH_JOB_NS / 4);
        }
        return;
    case VDH_STATE:
    case VDH_VCTRL_STATE:
        return;
    case VDH_INT_STATE:
        *reg(s, off) &= ~val;
        break;
    case SCD_START:
        *reg(s, off) = val;
        if ((val & 1) && !(old & 1)) {
            s->scd_jobs++;
            *reg(s, SCD_OVER) &= ~1u;
            timer_mod(s->scd_timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + SCD_JOB_NS);
        }
        return;
    case SCD_INT_CLR:
        if (val & 1) {
            s->scd_pending = false;
        }
        break;
    case SCD_OVER:
    case SCD_LAST_MASK:
    case SCD_NUM:
    case SCD_ROLL:
    case SCD_EATEN:
    case SCD_NEXT:
        return;
    default:
        *reg(s, off) = val;
        break;
    }
    hisi_vdec_update_irq(s);
}

static const MemoryRegionOps hisi_vdec_ops = {
    .read = hisi_vdec_read,
    .write = hisi_vdec_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void hisi_vdec_reset(DeviceState *dev)
{
    HisiVdecState *s = HISI_VDEC(dev);
    int i;

    timer_del(s->vdh_timer);
    timer_del(s->scd_timer);
    memset(s->regs, 0, sizeof(s->regs));
    memset(s->vedu, 0, sizeof(s->vedu));
    *reg(s, VDH_VCTRL_STATE) = 1;
    *reg(s, VDH_INT_MASK) = ~0u;
    *reg(s, SCD_INT_MASK) = 1;
    *reg(s, SCD_OVER) = 1;
    s->scd_pending = false;
    s->repair = false;
    for (i = 0; i < VDEC_RINGS; i++) {
#ifdef HISI_VDEC_LIBAVCODEC
        avcodec_free_context(&s->ring[i].ctx);
#endif
        memset(&s->ring[i], 0, sizeof(s->ring[i]));
    }
    hisi_vdec_update_irq(s);
}

static void hisi_vdec_init(Object *obj)
{
    HisiVdecState *s = HISI_VDEC(obj);

    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->vdm_irq);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->scd_irq);
    s->vdh_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, hisi_vdec_vdh_done, s);
    s->scd_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, hisi_vdec_scd_done, s);
#ifdef HISI_VDEC_LIBAVCODEC
    s->pkt = av_packet_alloc();
    s->frame = av_frame_alloc();
#endif
}

/* MMIO 0: the VDH and SCD (variant 1: the SCD); variant 1's MMIO 1: VEDU */
static void hisi_vdec_realize(DeviceState *dev, Error **errp)
{
    HisiVdecState *s = HISI_VDEC(dev);

    memory_region_init_io(&s->iomem, OBJECT(dev), &hisi_vdec_ops, s,
                          TYPE_HISI_VDEC, s->variant ? VDEC_SIZE - SCD_V1_BASE
                                                     : VDEC_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    if (s->variant) {
        memory_region_init_io(&s->vedu_iomem, OBJECT(dev),
                              &hisi_vdec_vedu_ops, s, "hisi-vdec.vedu",
                              VEDU_SIZE);
        sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->vedu_iomem);
    }
}

static const Property hisi_vdec_properties[] = {
    DEFINE_PROP_BOOL("trace", HisiVdecState, trace, false),
    DEFINE_PROP_UINT32("variant", HisiVdecState, variant, 0),
};

/*
 * The rings' parameter sets and decoders are host state and are not
 * migrated: after a migration each channel's pictures come back with its
 * next parameter sets and I picture, as on a stream joined midway.
 */
static const VMStateDescription vmstate_hisi_vdec = {
    .name = TYPE_HISI_VDEC,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, HisiVdecState, VDEC_SIZE / 4),
        VMSTATE_UINT32_ARRAY(vedu, HisiVdecState, 0x1000 / 4),
        VMSTATE_BOOL(scd_pending, HisiVdecState),
        VMSTATE_BOOL(repair, HisiVdecState),
        VMSTATE_UINT32(vdh_jobs, HisiVdecState),
        VMSTATE_UINT32(scd_jobs, HisiVdecState),
        VMSTATE_UINT32(pictures, HisiVdecState),
        VMSTATE_TIMER_PTR(vdh_timer, HisiVdecState),
        VMSTATE_TIMER_PTR(scd_timer, HisiVdecState),
        VMSTATE_END_OF_LIST()
    },
};

/* Whether pictures are decoded (built with libavcodec), for the tests */
static bool hisi_vdec_get_libavcodec(Object *obj, Error **errp)
{
#ifdef HISI_VDEC_LIBAVCODEC
    return true;
#else
    return false;
#endif
}

static void hisi_vdec_get_u32(Object *obj, Visitor *v, const char *name,
                              void *opaque, Error **errp)
{
    HisiVdecState *s = HISI_VDEC(obj);
    uint32_t val = !strcmp(name, "pictures") ? s->pictures :
                   !strcmp(name, "vdh-jobs") ? s->vdh_jobs : s->scd_jobs;

    visit_type_uint32(v, name, &val, errp);
}

static void hisi_vdec_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    object_class_property_add_bool(klass, "libavcodec",
                                   hisi_vdec_get_libavcodec, NULL);
    object_class_property_set_description(klass, "libavcodec",
#ifdef HISI_VDEC_LIBAVCODEC
                                          "read-only, on: pictures decode");
#else
                                          "read-only, off: pictures are "
                                          "reported, nothing written");
#endif
    object_class_property_add(klass, "pictures", "uint32",
                              hisi_vdec_get_u32, NULL, NULL, NULL);
    object_class_property_set_description(klass, "pictures",
                                          "read-only, pictures written");
    object_class_property_add(klass, "vdh-jobs", "uint32",
                              hisi_vdec_get_u32, NULL, NULL, NULL);
    object_class_property_add(klass, "scd-jobs", "uint32",
                              hisi_vdec_get_u32, NULL, NULL, NULL);

    device_class_set_legacy_reset(dc, hisi_vdec_reset);
    dc->realize = hisi_vdec_realize;
    device_class_set_props(dc, hisi_vdec_properties);
    dc->vmsd = &vmstate_hisi_vdec;
}

static const TypeInfo hisi_vdec_info = {
    .name           = TYPE_HISI_VDEC,
    .parent         = TYPE_SYS_BUS_DEVICE,
    .instance_size  = sizeof(HisiVdecState),
    .instance_init  = hisi_vdec_init,
    .class_init     = hisi_vdec_class_init,
};

static void hisi_vdec_register_types(void)
{
    type_register_static(&hisi_vdec_info);
}

type_init(hisi_vdec_register_types)
