/*
 * Fullhan FH885xV200 / FH865x ARC625: the services its RT-Thread firmware
 * (rtthread_arc_FH885xV200.bin) gives the ARM over xbus, answered here in C.
 *
 * The vendor's xbus_rpc.ko copies the firmware to fa= (0xBFF80000, which
 * the DDR aliases to its top 512 KiB), resets the ARC through PMU 0x078
 * bit 22 / boot words 0x2000-0x200C and starts it with START_CTRL 0x2010
 * bit 4, then polls PMU 0x1F0 for about 600 ms for the address of the
 * firmware's sysinfo block.  Nothing of the firmware runs here: hw/misc/
 * fh-arc.c interprets too little ARCompact for it (no 16-bit forms, delay
 * slots, zero-overhead loops, XMAC or interrupts), and what the ARM can see
 * of it is this protocol, taken from xbus_rpc.ko and the firmware's own
 * code:
 *
 * sysinfo, at 0xBFFFE000, 8 KiB (firmware 0xdf7c):
 *   +0x00 0x5B5BB5B5, +0x04/+0x08 a vmm range (0), +0x0C..+0x12 four u16
 *   region sizes, +0x14 the firmware version (its +0x104), +0x20 the
 *   "fast interrupt" word (0: none), then the regions: rshell out (+0x80,
 *   0x80), rshell in (+0x100, N/2 - 0x100), TX ARM->ARC (+N/2, N/4) and RX
 *   ARC->ARM (+3N/4, N/4), with magics 0x5B5BB5B6..B9.  A region is a 0x40
 *   header -- +0x04 the reader's index, +0x20 the writer's -- and a ring of
 *   size - 0x40 bytes after it.  Once it is laid out the firmware writes
 *   its address to its own +0x118 and to PMU 0x1F0 (the doorbell to the
 *   ARM, IRQ 32), and 0x55555555 over the clock rate the ARM left at +0x11C.
 *
 * A packet is a 20-byte header -- "xbpk", u16 payload length, u8 type
 * (0xAA a request, 0x2B its reply, 0x2A a command from the ARC), u8 queue,
 * u32 checksum, u32 service word (top four bits; 0 for the RPCs user space
 * sends through /dev/rtxbus, 1 vbus), u32 sequence -- and the payload, in a
 * slot of (len + 20 + 31) & ~31 bytes.  The header never wraps; the payload
 * may.  The checksum is the 32-bit sum of the header's words (checksum 0)
 * and the payload's, a ragged tail taken little-endian.  The ARM rings the
 * ARC by writing 1 to PMU 0x1E4; the ARC clears it and rings back by
 * writing PMU 0x1F0, which the ARM clears.  A reply carries the request's
 * sequence and its payload back, the result in its second word.
 *
 * vbus (service 1): {0, 1, name} opens a channel by name and gets its
 * number back in word 1; {ch, 2 | 3} enables or disables it; {ch, 4, cmd,
 * data[cmd >> 16]} is a call.  media_process.ko opens "v_score" and
 * "v_venc" (its softcore) and calls four commands on them: 0x0004430A the
 * version (0x091C70B3 back in data[0]), 0x017C4305 a VEU CTU table
 * (0x01A04305 on FT-C203, its settings longer),
 * 0x00A04302 a BGM confidence map, 0x00304301 a macroblock resize.
 * FT-C203's enc.ko also registers and unregisters the encoder's interrupt
 * lines with the ARC (0x00144307 / 0x00144308, five words each) and hands
 * it 128 bytes of the encoder's memory layout (0x00804306,
 * ft_veu_core_init_mem(); the driver does not look at the answer), the
 * first word the DDR address of its 0x3C0-byte job ("FT-C203's encoder",
 * below).  The
 * confidence map is computed (xb_bgm_confid(), fh-bgm-confid.h), the CTU
 * table is written for the VEU model's smart mode (xb_smart_ctu()) and then
 * sends "HEVC_CB" back, as the firmware's does when it finishes one; the
 * macroblock resize, for a smart channel whose size is not the background
 * model's times 8, is answered 0 and computes nothing.
 * A command from the ARC is {name[11], u8 len, data[8]}.
 *
 * The firmware's code and constants stay where the ARM loaded them, at
 * fw-addr and in the DDR's top 512 KiB, and nothing guards them there: a
 * media pool laid over that DDR (OpenIPC's load_fullhan gives the vmm pool
 * the end of a 64 MB chip) can hand it out, and on a camera the ARC then
 * runs whatever was written.  The first "fw-guard" bytes are kept as
 * loaded and compared every second; once they change the twin says where
 * and answers nothing more, as the crashed ARC would.
 *
 * The RPCs (service 0): the payload is {cmd, ret, args}, cmd's top byte
 * the module.  Module 1 is the audio codec (libacw_mpi), answered by the
 * audio part below, except 0x0109xxxx, the human detector (libhd_rpc),
 * answered by its own part; anything else gets its payload back with
 * ret 0.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/cutils.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include <math.h>
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include "fh-bgm-confid.h"

#define TYPE_FH_XBUS "fh-xbus"
OBJECT_DECLARE_SIMPLE_TYPE(FhXbusState, FH_XBUS)

/* one direction of the codec */
typedef struct XbAc {
    uint32_t state;                 /* 0 none, 1 initialised, 2 set, 3 on */
    uint32_t rate;
    uint32_t period;                /* samples */
    uint32_t vol;
} XbAc;

/* a human detector the ARC holds (VB_ODET_create) */
typedef struct XbHd {
    bool live;
    uint32_t max_w, max_h, models;
} XbHd;
#define XB_HD_SLOTS         4
#define XB_HD_BOXES         256     /* "hd-boxes", NUL included */

/* a GetFrame / SendFrame waiting for its data or room */
typedef struct XbWait {
    uint8_t queue;
    uint32_t svc, seq;
    uint16_t len;
    uint8_t pl[32];
    int64_t deadline;
} XbWait;

#define XB_MAGIC            0x6B706278u     /* "xbpk" */
#define XB_SYS_MAGIC        0x5B5BB5B5u
#define XB_TYPE_REQ         0xAA
#define XB_TYPE_REPLY       0x2B
#define XB_TYPE_CMD         0x2A
#define XB_HDR              20
#define XB_REGION_HDR       0x40
#define XB_RD               0x04
#define XB_WR               0x20

#define PMU_BASE            0xF0000000u
#define PMU_DB_TO_ARC       0x1E4
#define PMU_DB_TO_ARM       0x1F0

#define FW_VERSION          0x7A9372EDu     /* the firmware's +0x104 */
#define SC_VERSION          0x091C70B3u

/* how long the ARC takes to answer, in virtual time */
#define XB_LATENCY_NS       (20 * SCALE_US)
#define XB_BOOT_NS          (2 * SCALE_MS)

#define XB_MAX_PAYLOAD      0x800

struct FhXbusState {
    SysBusDevice parent_obj;

    QEMUTimer boot_timer;
    QEMUTimer rx_timer;
    bool running;
    bool booted;
    uint32_t chan_open;             /* bit n: vbus channel n */

    /* properties */
    uint32_t fw_addr;
    uint32_t sysinfo_addr;
    uint32_t sysinfo_size;
    uint32_t audio_addr;
    uint32_t tone;
    char *out_wav;

    /* the codec: [0] the input, [1] the output */
    XbAc ac[2];
    QEMUTimer ai_timer, ao_timer, wait_timer;
    uint32_t ai_slots, ai_wr, ai_have;
    uint64_t ai_pts[128];
    uint64_t ai_n;                  /* samples made, for the tone's phase */
    uint32_t ao_rd, ao_fill;
    int64_t ai_due, ao_due;         /* the periods' clocks, never re-based */
    /* GetFrame / SendFrame wait, in order, as the firmware's queue does */
    XbWait wait[8];
    uint32_t nwait;
    FILE *wav;
    uint32_t wav_bytes, wav_rate;
    bool ac_timers_up;
    /* the firmware as loaded, to tell when the ARM writes over it */
    uint32_t fw_guard;
    uint8_t *fw_copy;
    QEMUTimer guard_timer;
    bool crashed;

    /* FT-C20X's raw microphone ring */
    bool raw_audio;
    uint32_t raw_mode, raw_sel, raw_req;
    uint32_t raw_batch, raw_cap, raw_rd, raw_wr;
    uint32_t raw_run;               /* AI runs so far: a read is for one */
    uint64_t raw_t0, raw_samples;   /* the run's start (us), samples since */
    uint8_t raw_part[2 * 480];      /* a record not yet whole (48 kHz max) */
    uint32_t raw_part_n;            /* its samples */
    /* FT-C203's encoder: its job in DDR, and whether the VEU has it */
    uint32_t veu_job;
    uint32_t veu_nal;
    bool veu_busy;
    qemu_irq veu_done;
    /* the human detector (module 0x0109): its one handle, what it was given */
    XbHd hd[XB_HD_SLOTS];
    uint32_t hd_model;              /* the id a model is installed as */
    uint32_t hd_handle;             /* the last one made, for the harness */
    uint32_t hd_detects;            /* detectObject calls answered */
    uint32_t hd_luma;               /* the last picture's mean luma */
    uint32_t hd_mode;               /* the last create's model mode */
    /* what it "finds", per mille: set by the harness, migrated so a
     * restored detector finds what it found before */
    uint8_t hd_boxes[XB_HD_BOXES];
};

static uint32_t xb_ld(hwaddr a)
{
    return address_space_ldl_le(&address_space_memory, a,
                                MEMTXATTRS_UNSPECIFIED, NULL);
}

static void xb_st(hwaddr a, uint32_t v)
{
    address_space_stl_le(&address_space_memory, a, v,
                         MEMTXATTRS_UNSPECIFIED, NULL);
}

static void xb_read(hwaddr a, void *buf, size_t len)
{
    address_space_read(&address_space_memory, a, MEMTXATTRS_UNSPECIFIED,
                       buf, len);
}

static void xb_write(hwaddr a, const void *buf, size_t len)
{
    address_space_write(&address_space_memory, a, MEMTXATTRS_UNSPECIFIED,
                        buf, len);
}

/* xbus_rpc.ko's calc_checksum(): words, then a ragged tail little-endian */
static uint32_t xb_sum(const uint8_t *p, size_t len)
{
    uint32_t s = 0, tail = 0;
    size_t i, n = len & ~(size_t)3;

    for (i = len & 3; i > 0; i--) {
        tail = (tail << 8) | p[n + i - 1];
    }
    s = tail;
    for (i = 0; i < n; i += 4) {
        s += ldl_le_p(p + i);
    }
    return s;
}

static hwaddr xb_region(FhXbusState *s, int n)
{
    uint32_t sz = s->sysinfo_size;

    switch (n) {
    case 2:  return s->sysinfo_addr + sz / 2;
    default: return s->sysinfo_addr + sz / 4 * 3;
    }
}

static uint32_t xb_ring_size(FhXbusState *s)
{
    return s->sysinfo_size / 4 - XB_REGION_HDR;
}

static void xb_ring_arm(void)
{
    /* any non-zero value raises IRQ 32; the firmware writes 0x100 */
    xb_st(PMU_BASE + PMU_DB_TO_ARM, 0x100);
}

/*
 * Put one packet in the RX ring.  Returns false when it has no room: the
 * ARM empties it every 40 ms even without an interrupt.
 */
static bool xb_post(FhXbusState *s, uint8_t type, uint8_t queue,
                    uint32_t svc, uint32_t seq, const uint8_t *pl,
                    uint16_t len)
{
    hwaddr reg = xb_region(s, 3), data = reg + XB_REGION_HDR;
    uint32_t size = xb_ring_size(s);
    uint32_t rd = xb_ld(reg + XB_RD), wr = xb_ld(reg + XB_WR);
    uint32_t slot = (len + XB_HDR + 31) & ~31u, free_, first;
    uint8_t hdr[XB_HDR];

    if (rd >= size || wr >= size) {
        qemu_log_mask(LOG_GUEST_ERROR, "fh-xbus: RX ring indices %u/%u\n",
                      rd, wr);
        return false;
    }
    free_ = wr >= rd ? size - 1 + rd - wr : rd - 1 - wr;
    if (slot > free_) {
        return false;
    }
    stl_le_p(hdr, XB_MAGIC);
    stw_le_p(hdr + 4, len);
    hdr[6] = type;
    hdr[7] = queue;
    stl_le_p(hdr + 8, 0);
    stl_le_p(hdr + 12, svc);
    stl_le_p(hdr + 16, seq);
    stl_le_p(hdr + 8, xb_sum(hdr, XB_HDR) + xb_sum(pl, len));
    xb_write(data + wr, hdr, XB_HDR);
    first = MIN((uint32_t)len, size - wr - XB_HDR);
    xb_write(data + wr + XB_HDR, pl, first);
    if (first < len) {
        xb_write(data, pl + first, len - first);
    }
    wr += slot;
    if (wr >= size) {
        wr -= size;
    }
    xb_st(reg + XB_WR, wr);
    xb_ring_arm();
    return true;
}

static void xb_reply(FhXbusState *s, uint8_t queue, uint32_t svc,
                     uint32_t seq, const uint8_t *pl, uint16_t len)
{
    if (!xb_post(s, XB_TYPE_REPLY, queue, svc, seq, pl, len)) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "fh-xbus: RX ring full, reply %u dropped\n", seq);
    }
}

/* the firmware's 0xd570: {name[11], u8 len, data[8]} */
static void xb_vbus_send(FhXbusState *s, const char *name)
{
    uint8_t pl[20] = { 0 };

    pstrcpy((char *)pl, 11, name);
    pl[11] = 0;
    if (!xb_post(s, XB_TYPE_CMD, 0, 0x10000000, 0, pl, sizeof(pl))) {
        qemu_log_mask(LOG_GUEST_ERROR, "fh-xbus: %s dropped\n", name);
    }
}

static void xb_audio_drain(FhXbusState *s);
static void xb_audio_stop(FhXbusState *s);

/*
 * "v_score" 0x00A04302: bgm.ko's confidence map (bgm_foreground_confidence_
 * map_gen_sw() through media_process.ko's fh_confidence_map_gen()), 40
 * words: the rect-node budget, the BGM picture's w and h, then nine buffers
 * as {phys, -, size, kernel virt} -- node scratch, fgA's run counts and
 * runs, the 2-bit foreground plane, the disturb plane, the "mid" scratch,
 * the map out, the picture, the rect table out -- and a word that is 0
 * when the runs are u16 pairs (fh-bgm-confid.h).  Answered 0; anything
 * else makes the driver fill the map with 6, "no information".
 */
/* a transfer for the table commands: whether it failed, and said so */
static bool xb_dma(hwaddr a, void *buf, size_t len, bool write)
{
    const MemTxResult r = write ?
        address_space_write(&address_space_memory, a, MEMTXATTRS_UNSPECIFIED,
                            buf, len) :
        address_space_read(&address_space_memory, a, MEMTXATTRS_UNSPECIFIED,
                           buf, len);

    if (r != MEMTX_OK) {
        qemu_log_mask(LOG_GUEST_ERROR, "fh-xbus: %zu bytes %s 0x%" HWADDR_PRIx
                      " failed\n", len, write ? "to" : "from", a);
    }
    return r != MEMTX_OK;
}

enum { XB_BGM_CALC = 3, XB_BGM_CNT = 7, XB_BGM_POS = 11, XB_BGM_FG = 15,
       XB_BGM_DIST = 19, XB_BGM_MID = 23, XB_BGM_MAP = 27, XB_BGM_PIC = 31,
       XB_BGM_RECT = 35, XB_BGM_U8 = 39, XB_BGM_WORDS = 40 };

static int32_t xb_bgm_confid(const uint8_t *d)
{
    const uint32_t w = ldl_le_p(d + 4), h = ldl_le_p(d + 8);
    const uint32_t npos = ldl_le_p(d + 4 * (XB_BGM_POS + 2)) / 4;
    const uint32_t mp = ((w + 3) & ~3u) / 4;
    g_autofree uint32_t *cnt = NULL, *pos = NULL;
    g_autofree uint8_t *fg = NULL, *pic = NULL, *mid = NULL, *map = NULL;
    g_autofree FhBgmRect *rect = NULL;
    uint8_t tab[FH_BGM_RECT_BYTES];
    int n, i;

#define XB_BGM_PHYS(k) ((hwaddr)(uint32_t)ldl_le_p(d + 4 * (k)))
#define XB_BGM_SIZE(k) ((uint32_t)ldl_le_p(d + 4 * (k) + 8))
    if (w < 4 || h < 4 || w > 512 || h > 512 || (w & 3) ||
        ldl_le_p(d + 4 * XB_BGM_U8) || npos > w * h) {
        qemu_log_mask(LOG_UNIMP, "fh-xbus: BGM confidence map for %ux%u "
                      "(u8 runs %u) not modelled\n", w, h,
                      ldl_le_p(d + 4 * XB_BGM_U8));
        return -1;
    }
    /* each buffer as big as the driver says it is */
    if (XB_BGM_SIZE(XB_BGM_CNT) < 4 * h || XB_BGM_SIZE(XB_BGM_FG) < w / 4 * h ||
        XB_BGM_SIZE(XB_BGM_PIC) < w * h || XB_BGM_SIZE(XB_BGM_MID) < mp * h ||
        XB_BGM_SIZE(XB_BGM_MAP) < w / 2 * (h / 2) ||
        XB_BGM_SIZE(XB_BGM_RECT) < FH_BGM_RECT_BYTES) {
        qemu_log_mask(LOG_GUEST_ERROR, "fh-xbus: BGM confidence map for "
                      "%ux%u: a buffer is smaller than the picture needs\n",
                      w, h);
        return -1;
    }
    cnt = g_new(uint32_t, h);
    pos = g_new(uint32_t, npos + 1);
    fg = g_malloc(w / 4 * h);
    pic = g_malloc(w * h);
    mid = g_malloc(mp * h);
    map = g_malloc(w / 2 * (h / 2));
    if (xb_dma(XB_BGM_PHYS(XB_BGM_CNT), cnt, 4 * h, false) ||
        xb_dma(XB_BGM_PHYS(XB_BGM_POS), pos, 4 * npos, false) ||
        xb_dma(XB_BGM_PHYS(XB_BGM_FG), fg, w / 4 * h, false) ||
        xb_dma(XB_BGM_PHYS(XB_BGM_PIC), pic, w * h, false)) {
        return -1;
    }
    for (i = 0; i < (int)h; i++) {
        cnt[i] = le32_to_cpu(cnt[i]);
    }
    for (i = 0; i < (int)npos; i++) {
        pos[i] = le32_to_cpu(pos[i]);
    }
    n = fh_bgm_rects(cnt, pos, npos, w, h, &rect);
    if (n < 0) {
        return -1;
    }
    memset(tab, 0, sizeof(tab));
    fh_bgm_mid(fg, pic, w, h, rect, n, mid, tab);
    fh_bgm_map(mid, w, h, map);
    if (xb_dma(XB_BGM_PHYS(XB_BGM_MID), mid, mp * h, true) ||
        xb_dma(XB_BGM_PHYS(XB_BGM_MAP), map, w / 2 * (h / 2), true) ||
        xb_dma(XB_BGM_PHYS(XB_BGM_RECT) + 4, tab + 4,
               16 + 16 * MIN(n, FH_BGM_RECTS) - 4, true)) {
        return -1;
    }
#undef XB_BGM_PHYS
#undef XB_BGM_SIZE
    return 0;
}

/*
 * "v_venc" 0x017C4305: the encoder's smart CTU table for one frame
 * (enc.ko's hhe_kickoff_and_set_ctu_info()), 95 words; those read here:
 * w0 / w1 the picture's size, w3 the rate control's QP, w4..19 and
 * w20..35 FH_VENC_SetBkgQP()'s bkg_delta_qp and bkg_max_qp for each of 16
 * texture classes, w37 the table ({phys, -, size, virt}, 176 bytes a 64 x
 * 64 CTU in raster order -- the VEU reads it from the job's F+0x1D0,
 * hw/misc/fh-v200-veu.c), w41 this frame's confidence map and w45 the
 * previous one's (a byte a 16 x 16 macroblock, 0 static to 7 moving,
 * fh-bgm-confid.h), w58 whether this frame uses them (0 for an I picture
 * and on the "NBGM cycle").
 *
 * The firmware packs each CTU's record for the VEU in a layout the ARM's
 * copy of the generator (media_process.ko softcore_gen_hhe_ctu_info())
 * shows only as bitfields; what they mean to the VEU is the SDK's: a
 * background macroblock is coded at the QP plus bkg_delta_qp, no higher
 * than bkg_max_qp, and as the rest when the QP is already above that.  So
 * the twin's record says that and no more: bytes 0..15 a QP delta for each
 * 16 x 16 of the CTU (raster), the last four "TWQP" -- the VEU model reads
 * the deltas only under that mark.  Background is a macroblock whose
 * confidence, this frame and the last, is at most 1; one with no
 * information (6) is foreground.  The texture classes are not modelled:
 * class 0's values for all.
 */
enum { XB_CTU_TABLE = 37, XB_CTU_CONF = 41, XB_CTU_PREV = 45,
       XB_CTU_USE = 58, XB_CTU_WORDS = 95 };
#define XB_CTU_REC      176
#define XB_CTU_MARK     0x50515754u     /* "TWQP" */

static void xb_smart_ctu(const uint8_t *d)
{
    const uint32_t w = ldl_le_p(d), h = ldl_le_p(d + 4);
    const int qp = ldl_le_p(d + 12) & 0x3F;
    const int delta = ldl_le_p(d + 16), max = ldl_le_p(d + 80);
    /* without both maps there is nothing to call background */
    const bool use = (ldl_le_p(d + 4 * XB_CTU_USE) & 1) &&
                     ldl_le_p(d + 4 * XB_CTU_CONF) &&
                     ldl_le_p(d + 4 * XB_CTU_PREV);
    const hwaddr tab = (uint32_t)ldl_le_p(d + 4 * XB_CTU_TABLE);
    const hwaddr conf = (uint32_t)ldl_le_p(d + 4 * XB_CTU_CONF);
    const hwaddr prev = (uint32_t)ldl_le_p(d + 4 * XB_CTU_PREV);
    const int mbw = (w + 15) / 16, mbh = (h + 15) / 16;
    const int cw = (w + 63) / 64, ch = (h + 63) / 64;
    const int bkg = qp >= max ? qp : MIN(qp + delta, max);
    g_autofree uint8_t *cur = NULL, *old = NULL, *rec = NULL;
    int cx, cy, k;

    const uint32_t tab_size = ldl_le_p(d + 4 * XB_CTU_TABLE + 8);
    const uint32_t map_size = MIN((uint32_t)ldl_le_p(d + 4 * XB_CTU_CONF + 8),
                                  (uint32_t)ldl_le_p(d + 4 * XB_CTU_PREV + 8));
    bool bkg_ok = use;

    if (!tab || w < 16 || h < 16 || w > 8192 || h > 8192) {
        return;
    }
    if (tab_size < (uint32_t)(cw * ch * XB_CTU_REC)) {
        qemu_log_mask(LOG_GUEST_ERROR, "fh-xbus: CTU table of %u bytes for "
                      "%ux%u, %d needed: not written\n", tab_size, w, h,
                      cw * ch * XB_CTU_REC);
        return;
    }
    cur = g_malloc0((size_t)mbw * mbh);
    old = g_malloc0((size_t)mbw * mbh);
    /* a map that cannot be read is no information: foreground */
    if (bkg_ok && (map_size < (uint32_t)(mbw * mbh) ||
                   xb_dma(conf, cur, (size_t)mbw * mbh, false) ||
                   xb_dma(prev, old, (size_t)mbw * mbh, false))) {
        bkg_ok = false;
    }
    rec = g_malloc0((size_t)cw * ch * XB_CTU_REC);
    for (cy = 0; cy < ch; cy++) {
        for (cx = 0; cx < cw; cx++) {
            uint8_t *r = rec + ((size_t)cy * cw + cx) * XB_CTU_REC;

            for (k = 0; k < 16; k++) {
                const int mx = cx * 4 + (k & 3), my = cy * 4 + (k >> 2);
                const size_t m = (size_t)my * mbw + mx;

                r[k] = bkg_ok && mx < mbw && my < mbh &&
                       (cur[m] & 7) <= 1 && (old[m] & 7) <= 1 ? bkg - qp : 0;
            }
            stl_le_p(r + XB_CTU_REC - 4, XB_CTU_MARK);
        }
    }
    /* a table that cannot be written is the VEU's to miss (no mark): the
     * frame is still called back, or the encoder would wait for good */
    xb_dma(tab, rec, (size_t)cw * ch * XB_CTU_REC, true);
}

static const char *const xb_vbus_names[] = { NULL, "v_score", "v_venc" };

static void xb_vbus(FhXbusState *s, uint8_t queue, uint32_t seq,
                    uint8_t *pl, uint16_t len)
{
    uint32_t ch = len >= 8 ? ldl_le_p(pl) : 0;
    uint32_t op = len >= 8 ? ldl_le_p(pl + 4) : 0;
    int32_t ret = 0;
    bool hevc_cb = false;
    int i;

    if (ch == 0 && op == 1 && len >= 9) {
        char name[17] = { 0 };

        memcpy(name, pl + 8, MIN(len - 8, 16));
        ret = -1;
        for (i = 1; i < ARRAY_SIZE(xb_vbus_names); i++) {
            if (!strcmp(name, xb_vbus_names[i])) {
                ret = i;
            }
        }
        if (ret < 0) {
            qemu_log_mask(LOG_UNIMP, "fh-xbus: no vbus service \"%s\"\n",
                          name);
        }
    } else if (op == 2 || op == 3) {
        if (ch < 32) {
            s->chan_open = op == 2 ? s->chan_open | (1u << ch)
                                   : s->chan_open & ~(1u << ch);
        }
    } else if (op == 4 && len >= 12) {
        uint32_t cmd = ldl_le_p(pl + 8);

        switch (cmd) {
        case 0x0004430A:
            if (len >= 16) {
                stl_le_p(pl + 12, SC_VERSION);
            }
            break;
        case 0x00A04302:
            ret = len >= 12 + 4 * XB_BGM_WORDS ? xb_bgm_confid(pl + 12) : -1;
            break;
        case 0x00304301:
            break;
        case 0x00804306:
            /*
             * FT-C203's hhe_sys_init(): ft_veu_core_init_mem(), 128 bytes
             * from its control block (+0x60): word 0 the DDR address of the
             * job it stages for the ARC, word 8 that of the NAL table it
             * reads the results from; answered 0, the data as sent.
             */
            if (len >= 16) {
                s->veu_job = ldl_le_p(pl + 12);
            }
            if (len >= 12 + 0x24) {
                s->veu_nal = ldl_le_p(pl + 12 + 0x20);
            }
            break;
        case 0x017C4305:
            if (len >= 12 + 4 * XB_CTU_WORDS) {
                xb_smart_ctu(pl + 12);
            }
            /* fall through */
        case 0x01A04305:
            /*
             * A VEU CTU table, FT-C203's (hhe_kickoff_and_set_ctu_info(),
             * per frame) with 0x1A0 bytes of picture and ROI settings: the
             * firmware builds it and calls back, as media_process_no_sc.ko's
             * softcore_gen_hhe_ctu_info() ends in ft_hevc_callback().  The
             * VEU model takes no CTU table, so nothing is written.
             */
            hevc_cb = true;
            break;
        case 0x00144307:
        case 0x00144308:
            /*
             * FT-C203's enc.ko (ft_veu_register_interrupt(), and the
             * unregister): five interrupt numbers from the media IRQ base
             * (0x20: 0x24, 0x25, 0x26, 0x29, 0x20) for the ARC to take.
             * The driver wants a non-negative status and keeps the words
             * it gets back for the unregister: they come back as sent.
             */
            break;
        default:
            qemu_log_mask(LOG_UNIMP, "fh-xbus: softcore command 0x%08x\n",
                          cmd);
            ret = -1;
        }
    } else {
        qemu_log_mask(LOG_UNIMP, "fh-xbus: vbus ch %u op %u\n", ch, op);
        ret = -1;
    }
    if (len >= 8) {
        stl_le_p(pl + 4, ret);
    }
    xb_reply(s, queue, 0x10000000, seq, pl, len);
    if (hevc_cb) {
        xb_vbus_send(s, "HEVC_CB");
    }
}

/* ---- FT-C203's encoder (OpenIPC/qemu-bench#427) ----
 *
 * FT-C203's enc.ko leaves the VEU to the ARC.  It copies a job -- the
 * 0x3C0-byte structure FH8652's driver writes into the VEU's RAM itself --
 * to DDR, at the address it gave in 0x00804306, and when the ARC calls back
 * ("HEVC_CB") rings it by writing bit 16 to PMU 0x1D8 ("veu-kick", hw/misc/
 * fh-pmu.c).  The ARC hands the job to the VEU as FH8652's driver does
 * (into 0xE70C7500, doorbell 0xE7080014 bit 0); when the VEU is done
 * ("veu-done" in, hw/misc/fh-v200-veu.c "done-via-arc") it copies the job,
 * now with its results, back to DDR, with the NAL table (0xE70C7B00) to
 * the DDR buffer for it at word 8 of 0x00804306's data, and tells the ARM
 * in PMU 0x1DC bit 0 ("arm-veu-done").
 */
#define XB_VEU_JOB      0xE70C7500
#define XB_VEU_JOB_SIZE 0x3C0
#define XB_VEU_DOORBELL 0xE7080014
#define XB_VEU_NALTAB   0xE70C7B00
#define XB_VEU_NALTAB_SIZE 0x100

static void xb_veu_kick(void *opaque, int n, int level)
{
    FhXbusState *s = opaque;
    uint8_t job[XB_VEU_JOB_SIZE];

    if (!level || s->crashed) {
        return;
    }
    if (!s->veu_job) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "fh-xbus: VEU kicked before 0x00804306 gave its job\n");
        return;
    }
    dma_memory_read(&address_space_memory, s->veu_job, job, sizeof(job),
                    MEMTXATTRS_UNSPECIFIED);
    dma_memory_write(&address_space_memory, XB_VEU_JOB, job, sizeof(job),
                     MEMTXATTRS_UNSPECIFIED);
    s->veu_busy = true;
    address_space_stl_le(&address_space_memory, XB_VEU_DOORBELL, 1,
                         MEMTXATTRS_UNSPECIFIED, NULL);
}

static void xb_veu_done(void *opaque, int n, int level)
{
    FhXbusState *s = opaque;
    uint8_t job[XB_VEU_JOB_SIZE];

    if (!level || !s->veu_busy) {
        return;
    }
    s->veu_busy = false;
    dma_memory_read(&address_space_memory, XB_VEU_JOB, job, sizeof(job),
                    MEMTXATTRS_UNSPECIFIED);
    dma_memory_write(&address_space_memory, s->veu_job, job, sizeof(job),
                     MEMTXATTRS_UNSPECIFIED);
    if (s->veu_nal) {
        uint8_t tab[XB_VEU_NALTAB_SIZE];

        dma_memory_read(&address_space_memory, XB_VEU_NALTAB, tab,
                        sizeof(tab), MEMTXATTRS_UNSPECIFIED);
        dma_memory_write(&address_space_memory, s->veu_nal, tab, sizeof(tab),
                         MEMTXATTRS_UNSPECIFIED);
    }
    qemu_irq_pulse(s->veu_done);
}

/* ---- audio (module 1) ----
 *
 * libacw_mpi's RPCs, as the firmware answers them (its handler table at
 * +0x2f634, indexed by cmd[8:0] for group cmd[13:9] = 0):
 *   4 Init: {phys, size, swap} of its codec memory -- AI ring 8 KiB, AO ring
 *     8 KiB, then the 2 KiB swap buffer SendFrame takes samples from; the
 *     library mmaps it through /dev/rtxbus.  3 DeInit.
 *   5 Set_Config {io_type, rate, bits, enc, channels, period, volume}: an
 *     input type sets the microphone, an output type the speaker; rate
 *     8000-48000, 16 bits, LPCM, period 32-2048 samples and even, else
 *     0x80130004; refused while that side runs (0x80130007) or before Init
 *     (0x80130006).  The reply is 8 bytes.
 *   6 / 7 AI on / off, 8 / 10 AO on / off, 33 both on.  15-17 the levels.
 *   Anything else is answered with its arguments echoed whole and ret 0
 *   (the library's controls: 19 NR, 23 HPF / AEC / AO, which FH8626V200's
 *   libacw_mpi sends expecting a reply exactly as long as the request).
 *   0 GetFrame: one period of the AI ring, {len, phys, pts64}, waiting up
 *     to 29 ticks of the firmware's (290 ms) for one; 0x8013000F with AI
 *     off, 0x80130014 when none came.
 *   2 SendFrame {len, phys}: the samples copied into the AO ring, waiting
 *     for room the same way -- the back-pressure that paces a player.
 * Both data calls ride one of the firmware's queues and are answered in
 * order: a GetFrame waiting for a period holds the SendFrame behind it.
 *
 * The input is a sine at "tone" Hz (1 kHz) stamped with the PMU's PTS; the
 * output drains at its rate into "out-wav" (16-bit mono, its header kept
 * current), when that is set.
 *
 * FT-C20X ("raw-audio", FT-C203's rtthread_arc_FT-C20X_v3.bin;
 * OpenIPC/qemu-bench#427): a pool of 0x9000 at audio-addr (0xBFFF5000), the
 * AI and AO rings as above, a raw ring of 14 records at +0x4000 and the swap
 * buffer last (+0x8800), so Init answers 0x9000.  Its application reads
 * the microphone from the raw ring:
 *   24 raw setup (the struct after {cmd, ret}): word 0 the mode, word 1
 *     bit 0 an enable a non-zero mode needs, word 2 the batch, word 3 a
 *     selector below 3 (non-zero makes the batch 1); 0x80130009 when it is
 *     not, 0x80130006 before Init, 0x80130007 while AI runs.
 *   1 raw GetFrame: {cmd, ret, the first record's address, the count},
 *     a whole batch or nothing -- waiting as GetFrame does, 0x80130014 when
 *     none came, at once with AI off or no mode.  Delivery moves the read
 *     index on by the batch; there is no release.
 * AI on clamps the batch to a third of the ring (at least one) and keeps a
 * whole number of batches of it.  A record is 0x520: a 0x20 header -- the
 * samples, 1, whether a second plane follows (0 here), a flag, the PTS (64
 * bits), 0, 0 -- and the samples at +0x20, 10 ms of them (160 at 16 kHz);
 * the writer keeps at least one more record than a batch free and drops a
 * record rather than reuse one the reader may still hold.
 */
#define AC_AI_OFF       0x0000
#define AC_AI_SIZE      0x2000
#define AC_AO_OFF       0x2000
#define AC_AO_SIZE      0x2000
#define AC_SWAP_OFF     0x4000
#define AC_SWAP_SIZE    0x0800
#define AC_SIZE         0x4800
/* FT-C20X's raw ring and pool */
#define AC_RAW_OFF      0x4000
#define AC_RAW_REC      0x520
#define AC_RAW_HDR      0x20
#define AC_RAW_RECS     14
/* where a queued raw read keeps the AI run it asked in (not sent back) */
#define AC_RAW_RUN      28
#define AC_FT_SIZE      0x9000
#define AC_EINVAL       0x80130009u
#define AC_WAIT_NS      (290 * SCALE_MS)

#define AC_EPARAM       0x80130004u
#define AC_ENOINIT      0x80130006u
#define AC_EBUSY        0x80130007u
#define AC_EOFF         0x8013000Fu
#define AC_ETIMEOUT     0x80130014u

static int64_t xb_now(void)
{
    return qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
}

static int64_t ac_period_ns(FhXbusState *s, int d)
{
    return (int64_t)s->ac[d].period * NANOSECONDS_PER_SECOND / s->ac[d].rate;
}

static uint32_t ac_period_bytes(FhXbusState *s, int d)
{
    return s->ac[d].period * 2;
}

static void ac_wav_header(FhXbusState *s)
{
    uint8_t h[44];

    memcpy(h, "RIFF", 4);
    stl_le_p(h + 4, 36 + s->wav_bytes);
    memcpy(h + 8, "WAVEfmt ", 8);
    stl_le_p(h + 16, 16);
    stw_le_p(h + 20, 1);
    stw_le_p(h + 22, 1);
    stl_le_p(h + 24, s->wav_rate);
    stl_le_p(h + 28, s->wav_rate * 2);
    stw_le_p(h + 32, 2);
    stw_le_p(h + 34, 16);
    memcpy(h + 36, "data", 4);
    stl_le_p(h + 40, s->wav_bytes);
    if (fseek(s->wav, 0, SEEK_SET) == 0) {
        fwrite(h, 1, sizeof(h), s->wav);
    }
}

static void ac_wav_write(FhXbusState *s, const uint8_t *pcm, uint32_t n)
{
    if (!s->wav || !n) {
        return;
    }
    if (!s->wav_rate) {
        s->wav_rate = s->ac[1].rate;
    }
    if (fseeko(s->wav, 44 + (off_t)s->wav_bytes, SEEK_SET) == 0 &&
        fwrite(pcm, 1, n, s->wav) == n) {
        s->wav_bytes += n;
        ac_wav_header(s);
        fflush(s->wav);
    }
}

/*
 * FT-C20X: the microphone as 10 ms records in the raw ring.  Samples are
 * carried over between periods (a period need not be a whole number of
 * records), and each record is stamped from the run's start and the
 * samples before it, so the stamps rise evenly however late a tick runs.
 * A record with no room (fewer than a batch plus one free) is dropped, as
 * the firmware drops it.
 */
static void ac_raw_put(FhXbusState *s, const uint8_t *pcm, uint32_t n)
{
    uint32_t per = s->ac[0].rate / 100, i = 0;

    if (!s->raw_audio || !s->raw_mode || !s->raw_cap || !per ||
        per * 2 > sizeof(s->raw_part)) {
        return;
    }
    while (i < n) {
        uint32_t take = MIN(per - s->raw_part_n, n - i), free;
        uint8_t hdr[AC_RAW_HDR] = { 0 };
        uint64_t pts;
        hwaddr rec;

        memcpy(s->raw_part + 2 * s->raw_part_n, pcm + 2 * i, 2 * take);
        s->raw_part_n += take;
        i += take;
        if (s->raw_part_n < per) {
            break;
        }
        s->raw_part_n = 0;
        pts = s->raw_t0 + s->raw_samples * 1000000 / s->ac[0].rate;
        s->raw_samples += per;
        free = s->raw_rd > s->raw_wr ? s->raw_rd - s->raw_wr
               : s->raw_rd + s->raw_cap - s->raw_wr;
        if (free < s->raw_batch + 1) {
            continue;
        }
        rec = s->audio_addr + AC_RAW_OFF + (hwaddr)s->raw_wr * AC_RAW_REC;
        stl_le_p(hdr, per);
        stl_le_p(hdr + 4, 1);
        stq_le_p(hdr + 16, pts);
        xb_write(rec, hdr, sizeof(hdr));
        xb_write(rec + AC_RAW_HDR, s->raw_part, per * 2);
        s->raw_wr = s->raw_wr + 1 < s->raw_cap ? s->raw_wr + 1 : 0;
    }
}

/* FT-C20X: AI on clamps the batch and lays the ring out for it */
static void ac_raw_start(FhXbusState *s)
{
    uint32_t b = MIN(s->raw_req, AC_RAW_RECS / 3);

    b = b ? b : 1;
    s->raw_batch = b;
    s->raw_cap = AC_RAW_RECS / b * b;
    s->raw_rd = s->raw_wr = 0;
    s->raw_run++;
    s->raw_t0 = qemu_clock_get_us(QEMU_CLOCK_VIRTUAL);
    s->raw_samples = 0;
    s->raw_part_n = 0;
}

/* one period of the microphone */
static void ac_ai_tick(void *opaque)
{
    FhXbusState *s = opaque;
    uint32_t pb = ac_period_bytes(s, 0), i;
    g_autofree uint8_t *pcm = g_malloc(pb);

    if (s->ac[0].state != 3) {
        return;
    }
    for (i = 0; i < s->ac[0].period; i++, s->ai_n++) {
        double v = s->tone ?
            8000 * sin(2 * M_PI * s->tone * (double)s->ai_n / s->ac[0].rate) :
            0;
        stw_le_p(pcm + 2 * i, (int16_t)lrint(v));
    }
    xb_write(s->audio_addr + AC_AI_OFF + s->ai_wr * pb, pcm, pb);
    s->ai_pts[s->ai_wr] = qemu_clock_get_us(QEMU_CLOCK_VIRTUAL);
    ac_raw_put(s, pcm, s->ac[0].period);
    s->ai_wr = (s->ai_wr + 1) % s->ai_slots;
    if (s->ai_have < s->ai_slots) {
        s->ai_have++;
    }
    s->ai_due += ac_period_ns(s, 0);
    timer_mod(&s->ai_timer, s->ai_due);
    xb_audio_drain(s);
}

/* one period of the speaker */
static void ac_ao_tick(void *opaque)
{
    FhXbusState *s = opaque;
    uint32_t n = MIN(ac_period_bytes(s, 1), s->ao_fill);
    uint8_t pcm[AC_AO_SIZE];
    uint32_t first;

    if (s->ac[1].state != 3) {
        return;
    }
    first = MIN(n, AC_AO_SIZE - s->ao_rd);
    xb_read(s->audio_addr + AC_AO_OFF + s->ao_rd, pcm, first);
    xb_read(s->audio_addr + AC_AO_OFF, pcm + first, n - first);
    s->ao_rd = (s->ao_rd + n) % AC_AO_SIZE;
    s->ao_fill -= n;
    ac_wav_write(s, pcm, n);
    s->ao_due += ac_period_ns(s, 1);
    timer_mod(&s->ao_timer, s->ao_due);
    xb_audio_drain(s);
}

/* Try the waiting call at the head; true when it was answered. */
static bool ac_try(FhXbusState *s, uint8_t *pl, bool timed_out)
{
    uint32_t op = ldl_le_p(pl) & 0x1FF;

    if (op == 1) {                  /* FT-C20X: a batch of raw records */
        uint32_t avail;

        stl_le_p(pl + 8, 0);
        stl_le_p(pl + 12, 0);
        /* stopped, or stopped and started again since it asked */
        if (s->ac[0].state != 3 || !s->raw_mode || !s->raw_cap ||
            ldl_le_p(pl + AC_RAW_RUN) != s->raw_run) {
            stl_le_p(pl + 4, AC_ETIMEOUT);
            return true;
        }
        avail = s->raw_wr >= s->raw_rd ? s->raw_wr - s->raw_rd
                : s->raw_wr + s->raw_cap - s->raw_rd;
        if (avail < s->raw_batch) {
            if (!timed_out) {
                return false;
            }
            stl_le_p(pl + 4, AC_ETIMEOUT);
            return true;
        }
        stl_le_p(pl + 4, 0);
        stl_le_p(pl + 8, s->audio_addr + AC_RAW_OFF +
                 s->raw_rd * AC_RAW_REC);
        stl_le_p(pl + 12, s->raw_batch);
        s->raw_rd = s->raw_rd + s->raw_batch < s->raw_cap ?
                    s->raw_rd + s->raw_batch : 0;
        return true;
    }
    if (op == 0) {
        uint32_t pb = ac_period_bytes(s, 0), slot;
        uint64_t pts;

        if (s->ac[0].state != 3) {
            stl_le_p(pl + 4, AC_EOFF);
            stl_le_p(pl + 8, 0);
            return true;
        }
        if (!s->ai_have) {
            if (!timed_out) {
                return false;
            }
            stl_le_p(pl + 4, AC_ETIMEOUT);
            stl_le_p(pl + 8, 0);
            return true;
        }
        slot = (s->ai_wr + s->ai_slots - s->ai_have) % s->ai_slots;
        s->ai_have--;
        pts = s->ai_pts[slot];
        stl_le_p(pl + 4, 0);
        stl_le_p(pl + 8, pb);
        stl_le_p(pl + 12, s->audio_addr + AC_AI_OFF + slot * pb);
        stl_le_p(pl + 16, (uint32_t)pts);
        stl_le_p(pl + 20, pts >> 32);
        return true;
    } else {
        uint32_t len = ldl_le_p(pl + 8), src = ldl_le_p(pl + 12);
        uint8_t pcm[AC_SWAP_SIZE];
        uint32_t wr, first;

        if (s->ac[1].state != 3 || !len || (len & 1) || len > AC_SWAP_SIZE) {
            stl_le_p(pl + 4, AC_EOFF);
            return true;
        }
        if (AC_AO_SIZE - s->ao_fill < len) {
            if (!timed_out) {
                return false;
            }
            stl_le_p(pl + 4, AC_ETIMEOUT);
            return true;
        }
        xb_read(src, pcm, len);
        wr = (s->ao_rd + s->ao_fill) % AC_AO_SIZE;
        first = MIN(len, AC_AO_SIZE - wr);
        xb_write(s->audio_addr + AC_AO_OFF + wr, pcm, first);
        xb_write(s->audio_addr + AC_AO_OFF, pcm + first, len - first);
        s->ao_fill += len;
        stl_le_p(pl + 4, 0);
        return true;
    }
}

static uint16_t ac_data_len(uint8_t *pl)
{
    return (ldl_le_p(pl) & 0x1FF) == 0 ? 0x18 : 0x10;
}

/* FT-C20X's raw setup, the struct after {cmd, ret} */
static uint32_t ac_raw_setup(FhXbusState *s, const uint8_t *p)
{
    uint32_t mode = ldl_le_p(p), flag = ldl_le_p(p + 4) & 1;
    uint32_t sel = ldl_le_p(p + 12);

    if (!s->ac[0].state) {
        return AC_ENOINIT;
    }
    if (s->ac[0].state >= 3) {
        return AC_EBUSY;
    }
    if (mode && (!flag || sel >= 3)) {
        return AC_EINVAL;
    }
    s->raw_mode = mode;
    s->raw_sel = sel & 0xFF;
    s->raw_req = sel ? 1 : ldl_le_p(p + 8) & 0xFF;
    return 0;
}

/* Answer the waiting calls that can be, in order. */
static void xb_audio_drain(FhXbusState *s)
{
    int64_t now = xb_now();

    while (s->nwait) {
        bool late = now >= s->wait[0].deadline;

        if (!ac_try(s, s->wait[0].pl, late)) {
            break;
        }
        xb_reply(s, s->wait[0].queue, s->wait[0].svc, s->wait[0].seq,
                 s->wait[0].pl, ac_data_len(s->wait[0].pl));
        s->nwait--;
        memmove(&s->wait[0], &s->wait[1], s->nwait * sizeof(s->wait[0]));
    }
    if (s->nwait) {
        timer_mod(&s->wait_timer, s->wait[0].deadline);
    } else {
        timer_del(&s->wait_timer);
    }
}

static void ac_wait_timer(void *opaque)
{
    xb_audio_drain(opaque);
}

static void ac_start(FhXbusState *s, int d)
{
    if (s->ac[d].state != 2) {
        return;
    }
    s->ac[d].state = 3;
    if (d == 0) {
        ac_raw_start(s);
        s->ai_slots = MIN(AC_AI_SIZE / ac_period_bytes(s, 0),
                          (uint32_t)ARRAY_SIZE(s->ai_pts));
        s->ai_wr = s->ai_have = 0;
        s->ai_due = xb_now() + ac_period_ns(s, 0);
        timer_mod(&s->ai_timer, s->ai_due);
    } else {
        s->ao_rd = s->ao_fill = 0;
        s->ao_due = xb_now() + ac_period_ns(s, 1);
        timer_mod(&s->ao_timer, s->ao_due);
    }
}

static void ac_stop(FhXbusState *s, int d)
{
    if (s->ac[d].state == 3) {
        s->ac[d].state = 2;
    }
    timer_del(d ? &s->ao_timer : &s->ai_timer);
}

static uint32_t ac_config(FhXbusState *s, const uint8_t *cfg)
{
    uint32_t io = ldl_le_p(cfg), rate = ldl_le_p(cfg + 4);
    uint32_t bits = ldl_le_p(cfg + 8), enc = ldl_le_p(cfg + 12);
    uint32_t period = ldl_le_p(cfg + 20), vol = ldl_le_p(cfg + 24);
    int d = io >= 2;

    if (io >= 4 || rate < 8000 || rate > 48000 || bits != 16 || enc ||
        period < 32 || period > 2048 || (period & 1)) {
        return AC_EPARAM;
    }
    if (!s->ac[d].state) {
        return AC_ENOINIT;
    }
    if (s->ac[d].state >= 3) {
        return AC_EBUSY;
    }
    s->ac[d].rate = rate;
    s->ac[d].period = period;
    s->ac[d].vol = vol;
    s->ac[d].state = 2;
    return 0;
}

static uint16_t xb_audio_rpc(FhXbusState *s, uint8_t queue, uint32_t svc,
                             uint32_t seq, uint8_t *pl, uint16_t len)
{
    uint32_t cmd = ldl_le_p(pl), group = (cmd >> 9) & 0x1F, op = cmd & 0x1FF;
    uint32_t ret = 0;
    int d;

    if (group == 0 && (op == 0 || op == 2 || (op == 1 && s->raw_audio))) {
        if (len < (op == 2 ? 16 : 8) || s->nwait == ARRAY_SIZE(s->wait)) {
            qemu_log_mask(LOG_GUEST_ERROR, "fh-xbus: audio call dropped\n");
            return 0;
        }
        if (op == 1 && (s->ac[0].state != 3 || !s->raw_mode || !s->raw_cap)) {
            /* the firmware answers a read with nothing to wait for at once */
            stl_le_p(pl + 4, AC_ETIMEOUT);
            stl_le_p(pl + 8, 0);
            stl_le_p(pl + 12, 0);
            return 0x10;
        }
        s->wait[s->nwait].queue = queue;
        s->wait[s->nwait].svc = svc;
        s->wait[s->nwait].seq = seq;
        s->wait[s->nwait].len = len;
        memset(s->wait[s->nwait].pl, 0, sizeof(s->wait[0].pl));
        memcpy(s->wait[s->nwait].pl, pl, MIN(len, 16));
        if (op == 1) {
            stl_le_p(s->wait[s->nwait].pl + AC_RAW_RUN, s->raw_run);
        }
        s->wait[s->nwait].deadline = xb_now() + AC_WAIT_NS;
        s->nwait++;
        xb_audio_drain(s);
        return 0;                   /* answered from the queue */
    }
    if (group != 0) {
        /* AEC / NR / AGC and the like (group 1), the release (group 3) */
        stl_le_p(pl + 4, 0);
        return len;
    }
    switch (op) {
    case 3:                         /* DeInit */
        for (d = 0; d < 2; d++) {
            ac_stop(s, d);
            s->ac[d].state = 0;
        }
        s->raw_mode = s->raw_cap = 0;
        break;
    case 4:                         /* Init */
        for (d = 0; d < 2; d++) {
            if (!s->ac[d].state) {
                s->ac[d].state = 1;
            }
        }
        stl_le_p(pl + 4, 0);
        stl_le_p(pl + 12, s->audio_addr);
        stl_le_p(pl + 16, s->raw_audio ? AC_FT_SIZE : AC_SIZE);
        stl_le_p(pl + 20, AC_SWAP_SIZE);
        return 0x18;
    case 5:                         /* Set_Config */
        stl_le_p(pl + 4, len >= 36 ? ac_config(s, pl + 8) : AC_EPARAM);
        return 8;
    case 6:
        ac_start(s, 0);
        break;
    case 24:                        /* FT-C20X raw setup */
        if (s->raw_audio) {
            stl_le_p(pl + 4, len >= 24 ? ac_raw_setup(s, pl + 8) : AC_EPARAM);
            return 0x18;
        }
        break;
    case 7:
        ac_stop(s, 0);
        break;
    case 8:
        ac_start(s, 1);
        break;
    case 10:
        ac_stop(s, 1);
        s->ao_fill = 0;
        break;
    case 15:
        s->ac[0].vol = ldl_le_p(pl + 8);
        break;
    case 17:
        s->ac[1].vol = ldl_le_p(pl + 8);
        break;
    case 33:                        /* AI_AO_SYNC_Enable */
        ac_start(s, 0);
        ac_start(s, 1);
        break;
    default:
        break;
    }
    stl_le_p(pl + 4, ret);
    /*
     * The rest echo their arguments whole: FH8626V200's libacw_mpi sends
     * its control calls (op 19, NR; op 23, HPF, AEC and the AO controls)
     * with the reply's minimum and maximum both set to the request's
     * length, and xbus_rpc.ko fails a reply of another length with
     * 0x804F0007 -- audio_init() then gave up before the speaker and the
     * AI / AO sync were set up.
     */
    return op == 1 ? 0x10 : len;
}

static void xb_audio_reset(FhXbusState *s)
{
    xb_audio_stop(s);
}

static void xb_audio_stop(FhXbusState *s)
{
    int d;

    for (d = 0; d < 2; d++) {
        if (s->ac_timers_up) {
            ac_stop(s, d);
        }
        s->ac[d].state = 0;
    }
    s->raw_mode = s->raw_sel = s->raw_req = 0;
    s->raw_batch = s->raw_cap = s->raw_rd = s->raw_wr = 0;
    s->raw_part_n = 0;
    s->nwait = 0;
    if (s->ac_timers_up) {
        timer_del(&s->wait_timer);
    }
}

static void xb_audio_realize(FhXbusState *s, Error **errp)
{
    timer_init_ns(&s->ai_timer, QEMU_CLOCK_VIRTUAL, ac_ai_tick, s);
    timer_init_ns(&s->ao_timer, QEMU_CLOCK_VIRTUAL, ac_ao_tick, s);
    timer_init_ns(&s->wait_timer, QEMU_CLOCK_VIRTUAL, ac_wait_timer, s);
    s->ac_timers_up = true;
    if (s->out_wav) {
        s->wav = fopen(s->out_wav, "w+b");
        if (!s->wav) {
            error_setg_errno(errp, errno, "fh-xbus: cannot open %s",
                             s->out_wav);
            return;
        }
        ac_wav_header(s);
    }
}

/* ---- the human detector (module 0x0109) ----
 *
 * libhd_rpc's VB_ODET_* (the vendor's sliding-window detector, which the
 * firmware runs on the ARC: its "human parameters" detectMode / perScaleRate
 * / maxScaleNum / slideStep) reach it as RPCs through /dev/rtxbus, ioctl
 * 0x20000000: {u32 min reply, u16 max reply, u16 request, payload}, the
 * payload {cmd, ret, args}, the reply copied back over it.  The commands are
 * 0x010942NN:
 *
 *   00 create   args: FH_ODET_cfg_t (88 bytes: max w, max h, model count
 *               1-5, model addresses, lengths, thresholds, rotation,
 *               scale rate / layers / slide step, mode, model mode -- 1
 *               for the FH0.6 models, 2 for the SDK's "YS" ones), then
 *               the work buffer the library took from vmm, {phys, size},
 *               maxW * maxH * 5 / 2 bytes.  Reply {cmd, ret, handle}; the
 *               library returns the handle and nothing else, 0 a failure.
 *               The model addresses are the ARC's -- DDR addresses, not the
 *               caller's virtual ones -- so a caller puts the models in vmm.
 *   01 destroy  {handle}; reply {cmd, ret}
 *   02 detect   {handle, imgY8 {img, u16 w, u16 h, stride}, subImgY8
 *               {org, addr, u16 x, y, w, h}, n, model id[5]}; reply {cmd,
 *               ret, FH_ODET_objGroup_t[n]}: per model 8 x {s16 x, y, w, h,
 *               u16 confidence 0-100}, num, model id -- 88 bytes.  img is
 *               the DDR address of the luma plane (VB_IM_createBufferY8 is
 *               a stub returning NULL; the _ext form takes the caller's).
 *   03 hasObjectInRoi, 04 rotate, 05 setThresh, 06 setSampleWin
 *               reply {cmd, ret}
 *
 * Nothing is detected here.  What the detector "finds" is the "hd-boxes"
 * property, "x,y,w,h,confidence;..." in per mille of the picture it was
 * handed, returned for every model asked about; the picture itself is read
 * (its mean luma is "hd-luma"), so a caller that hands it the wrong
 * address is seen to.  The firmware's own range checks are not known; a
 * picture smaller than 16 x 16 (the library's own floor) or outside its
 * frame is refused with FH_OBJDET_INPUTPIC_TOOSMALL / INV_PARAM, a model or
 * picture outside RAM likewise.  Each create is a detector of its own, up to
 * XB_HD_SLOTS, until it is destroyed, with one model: on an FH8856V200 a
 * create with two failed.  The model is installed as "hd-model" (the body
 * model, 73733930, by default), and a detect asking for another id gets what
 * the camera gives it: ret 0 and no boxes, which looks like an empty scene
 * (OpenIPC/majestic#479, where the caller asked for the wrong id and never
 * saw anyone).
 */
#define HD_CMD(n)           (0x01094200u + (n))
#define HD_OBJ_SIZE         88
#define HD_HANDLE0          0x484D0001u
#define HD_MODEL_MAX        (4u << 20)
#define HD_INV_PARAM        ((uint32_t)-403)
#define HD_FAILED           ((uint32_t)-101)
#define HD_INVALID          ((uint32_t)-102)
#define HD_TOOSMALL         ((uint32_t)-110)

/* the boxes "hd-boxes" names, scaled to a w x h picture */
static int hd_boxes(FhXbusState *s, uint32_t w, uint32_t h, uint8_t *out)
{
    g_auto(GStrv) items = NULL;
    int n = 0;

    if (!s->hd_boxes[0]) {
        return 0;
    }
    items = g_strsplit((const char *)s->hd_boxes, ";", 0);
    for (int i = 0; items[i] && n < 8; i++) {
        unsigned x, y, bw, bh, c;

        if (sscanf(items[i], "%u,%u,%u,%u,%u", &x, &y, &bw, &bh, &c) != 5 ||
            x + bw > 1000 || y + bh > 1000 || c > 100) {
            continue;
        }
        stw_le_p(out + n * 10 + 0, x * w / 1000);
        stw_le_p(out + n * 10 + 2, y * h / 1000);
        stw_le_p(out + n * 10 + 4, bw * w / 1000);
        stw_le_p(out + n * 10 + 6, bh * h / 1000);
        stw_le_p(out + n * 10 + 8, c);
        n++;
    }
    return n;
}

/* whether [a, a + len) is RAM the ARC could read: no hole, no device */
static bool hd_in_ram(hwaddr a, uint64_t len)
{
    RCU_READ_LOCK_GUARD();
    while (len) {
        hwaddr xlat, l = len;
        MemoryRegion *mr = address_space_translate(&address_space_memory, a,
                                                   &xlat, &l, false,
                                                   MEMTXATTRS_UNSPECIFIED);

        if (!l || !memory_region_is_ram(mr)) {
            return false;
        }
        a += l;
        len -= l;
    }
    return true;
}

/* the detector a handle names, or NULL */
static XbHd *hd_slot(FhXbusState *s, uint32_t handle)
{
    uint32_t i = handle - HD_HANDLE0;

    return i < XB_HD_SLOTS && s->hd[i].live ? &s->hd[i] : NULL;
}

static uint16_t xb_hd_rpc(FhXbusState *s, uint8_t *pl, uint16_t len)
{
    uint32_t cmd = ldl_le_p(pl);
    uint32_t ret = 0;

    switch (cmd) {
    case HD_CMD(0): {
        uint32_t w = ldl_le_p(pl + 8), h = ldl_le_p(pl + 12);
        uint32_t cnt = ldl_le_p(pl + 16);
        uint32_t wbase = ldl_le_p(pl + 96), wsize = ldl_le_p(pl + 100);
        uint32_t slot = 0;

        if (len < 104 || w < 16 || w > 1920 || h < 16 || h > 1088 ||
            cnt != 1 || !wbase || wsize < w * 5 * h / 2 ||
            !hd_in_ram(wbase, wsize)) {
            qemu_log_mask(LOG_GUEST_ERROR, "fh-xbus: human detector create "
                          "refused: %ux%u, %u models, work 0x%08x+%u (len %u)\n",
                          w, h, cnt, wbase, wsize, len);
            ret = HD_INV_PARAM;
        }
        /* each model whole, in RAM, where the ARC would read it */
        for (uint32_t i = 0; !ret && i < cnt; i++) {
            uint32_t a = ldl_le_p(pl + 20 + 4 * i);
            uint32_t n = ldl_le_p(pl + 40 + 4 * i);

            if (!a || !n || n > HD_MODEL_MAX || !hd_in_ram(a, n)) {
                qemu_log_mask(LOG_GUEST_ERROR, "fh-xbus: human detector "
                              "model %u at 0x%08x+%u is not in RAM\n", i, a, n);
                ret = HD_FAILED;
            }
        }
        /* each create its own detector, as the library's handles are */
        while (!ret && slot < XB_HD_SLOTS && s->hd[slot].live) {
            slot++;
        }
        if (!ret && slot == XB_HD_SLOTS) {
            qemu_log_mask(LOG_GUEST_ERROR, "fh-xbus: human detector create "
                          "refused: %d detectors live\n", XB_HD_SLOTS);
            ret = HD_FAILED;
        }
        if (!ret) {
            s->hd[slot] = (XbHd){ true, w, h, cnt };
            s->hd_handle = HD_HANDLE0 + slot;
            s->hd_mode = ldl_le_p(pl + 8 + 84);
        }
        stl_le_p(pl + 4, ret);
        stl_le_p(pl + 8, ret ? 0 : HD_HANDLE0 + slot);
        return 12;
    }
    case HD_CMD(1): {
        XbHd *d = hd_slot(s, ldl_le_p(pl + 8));

        if (!d) {
            ret = HD_INVALID;
        } else {
            d->live = false;
        }
        stl_le_p(pl + 4, ret);
        return 8;
    }
    case HD_CMD(2): {
        XbHd *d = hd_slot(s, ldl_le_p(pl + 8));
        uint32_t img = ldl_le_p(pl + 12), stride = ldl_le_p(pl + 20);
        uint32_t ow = lduw_le_p(pl + 16), oh = lduw_le_p(pl + 18);
        uint32_t addr = ldl_le_p(pl + 28);
        uint32_t x = lduw_le_p(pl + 32), y = lduw_le_p(pl + 34);
        uint32_t w = lduw_le_p(pl + 36), h = lduw_le_p(pl + 38);
        uint32_t n = ldl_le_p(pl + 40);
        uint8_t boxes[80];
        int nb = 0;

        if (n < 1 || n > 5) {
            stl_le_p(pl + 4, HD_INV_PARAM);
            return 8;
        }
        /*
         * The sub-image starts at its own address (VB_IM_cropImageY8 sets it
         * inside the picture); a caller that leaves it 0 means the picture's
         * corner at (x, y).
         */
        if (!addr && img) {
            addr = img + y * stride + x;
        }
        if (!d) {
            ret = HD_INVALID;
        } else if (n > d->models) {
            ret = HD_INV_PARAM;
        } else if (w < 16 || h < 16) {
            ret = HD_TOOSMALL;
        } else if (!img || stride < ow || x + w > ow || y + h > oh ||
                   w > d->max_w || h > d->max_h ||
                   !hd_in_ram(addr, (uint64_t)(h - 1) * stride + w)) {
            ret = HD_INV_PARAM;
        }
        if (!ret) {
            g_autofree uint8_t *row = g_malloc(w);
            uint64_t sum = 0;

            for (uint32_t r = 0; r < h; r++) {
                xb_read(addr + (hwaddr)r * stride, row, w);
                for (uint32_t c = 0; c < w; c++) {
                    sum += row[c];
                }
            }
            s->hd_luma = sum / ((uint64_t)w * h);
            s->hd_detects++;
            memset(boxes, 0, sizeof(boxes));
            nb = hd_boxes(s, w, h, boxes);
        }
        {
            uint32_t ids[5];

            for (uint32_t i = 0; i < n; i++) {
                ids[i] = ldl_le_p(pl + 44 + 4 * i);
            }
            memset(pl + 8, 0, HD_OBJ_SIZE * n);
            for (uint32_t i = 0; !ret && i < n; i++) {
                uint8_t *g = pl + 8 + HD_OBJ_SIZE * i;

                /* a model it was not given finds nothing, and says so not */
                if (ids[i] == s->hd_model) {
                    memcpy(g, boxes, sizeof(boxes));
                    stl_le_p(g + 80, nb);
                }
                stl_le_p(g + 84, ids[i]);
            }
        }
        stl_le_p(pl + 4, ret);
        return 8 + HD_OBJ_SIZE * n;
    }
    default:
        /* hasObjectInRoi, rotate, the thresholds and windows: acknowledged */
        qemu_log_mask(LOG_UNIMP, "fh-xbus: human detector 0x%08x\n", cmd);
        stl_le_p(pl + 4, 0);
        return 8;
    }
}

static void xb_rpc(FhXbusState *s, uint8_t queue, uint32_t svc,
                   uint32_t seq, uint8_t *pl, uint16_t len)
{
    uint32_t cmd = len >= 8 ? ldl_le_p(pl) : 0;
    uint16_t rlen = len;


    if (len >= 8 && (cmd >> 16) == 0x0109) {
        rlen = xb_hd_rpc(s, pl, len);
    } else if (len >= 8 && (cmd >> 24) == 1) {
        rlen = xb_audio_rpc(s, queue, svc, seq, pl, len);
        if (!rlen) {
            return;                 /* waits for its data */
        }
    } else if (len >= 8) {
        qemu_log_mask(LOG_UNIMP, "fh-xbus: RPC 0x%08x\n", cmd);
        stl_le_p(pl + 4, 0);
    }
    xb_reply(s, queue, svc, seq, pl, rlen);
}

/* The ARM rang: take every packet in the TX ring. */
static void xb_tx(FhXbusState *s)
{
    hwaddr reg = xb_region(s, 2), data = reg + XB_REGION_HDR;
    uint32_t size = xb_ring_size(s);
    uint32_t rd = xb_ld(reg + XB_RD), wr = xb_ld(reg + XB_WR);
    uint8_t hdr[XB_HDR];
    uint8_t pl[XB_MAX_PAYLOAD + 64];

    while (rd != wr) {
        uint32_t magic, sum, svc, seq, first, slot;
        uint16_t len;
        uint8_t type, queue;

        if (rd >= size || wr >= size || (rd | wr) & 31) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "fh-xbus: TX ring indices %u/%u\n", rd, wr);
            return;
        }
        xb_read(data + rd, hdr, XB_HDR);
        magic = ldl_le_p(hdr);
        len = lduw_le_p(hdr + 4);
        type = hdr[6];
        queue = hdr[7];
        sum = ldl_le_p(hdr + 8);
        svc = ldl_le_p(hdr + 12);
        seq = ldl_le_p(hdr + 16);
        slot = (len + XB_HDR + 31) & ~31u;
        if (magic != XB_MAGIC || len > XB_MAX_PAYLOAD || slot >= size) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "fh-xbus: bad packet at %u (magic 0x%08x len %u)\n",
                          rd, magic, len);
            xb_st(reg + XB_RD, wr);
            return;
        }
        first = MIN((uint32_t)len, size - rd - XB_HDR);
        xb_read(data + rd + XB_HDR, pl, first);
        if (first < len) {
            xb_read(data, pl + first, len - first);
        }
        memset(pl + len, 0, sizeof(pl) - len);
        rd += slot;
        if (rd >= size) {
            rd -= size;
        }
        xb_st(reg + XB_RD, rd);

        stl_le_p(hdr + 8, 0);
        if (xb_sum(hdr, XB_HDR) + xb_sum(pl, len) != sum) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "fh-xbus: checksum mismatch on seq %u\n", seq);
            continue;
        }
        if ((type & 0xBF) != XB_TYPE_REQ) {
            qemu_log_mask(LOG_UNIMP, "fh-xbus: packet type 0x%02x\n", type);
            continue;
        }
        switch (svc >> 28) {
        case 1:
            xb_vbus(s, queue, seq, pl, len);
            break;
        default:
            xb_rpc(s, queue, svc, seq, pl, len);
            break;
        }
    }
}

static void xb_guard(void *opaque)
{
    FhXbusState *s = opaque;
    g_autofree uint8_t *now = NULL;
    uint32_t i;

    if (!s->booted || !s->fw_copy || s->crashed) {
        return;
    }
    now = g_malloc(s->fw_guard);
    xb_read(s->fw_addr, now, s->fw_guard);
    for (i = 0; i < s->fw_guard && now[i] == s->fw_copy[i]; i++) {
    }
    if (i < s->fw_guard) {
        error_report("fh-xbus: the ARM wrote over the ARC625's firmware at "
                     "0x%08x (0x%02x, was 0x%02x): its memory is in a pool "
                     "the ARM hands out; the ARC stops", s->fw_addr + i,
                     now[i], s->fw_copy[i]);
        s->crashed = true;
        return;
    }
    timer_mod(&s->guard_timer,
              qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + NANOSECONDS_PER_SECOND);
}

static void xb_kick(void *opaque, int n, int level)
{
    FhXbusState *s = opaque;

    if (level && s->booted && !s->crashed) {
        timer_mod(&s->rx_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + XB_LATENCY_NS);
    }
}

static void xb_rx_timer(void *opaque)
{
    FhXbusState *s = opaque;

    /* the firmware's 0xd604: take the doorbell down, then read */
    xb_st(PMU_BASE + PMU_DB_TO_ARC, 0);
    xb_tx(s);
}

/* the firmware's 0xdf7c and 0xe084 */
static void xb_boot(void *opaque)
{
    FhXbusState *s = opaque;
    hwaddr b = s->sysinfo_addr;
    uint32_t n = s->sysinfo_size;
    g_autofree uint8_t *zero = g_malloc0(n);

    if (!s->running) {
        return;
    }
    xb_write(b, zero, n);
    xb_st(b + 0x80, 0x5B5BB5B6);
    xb_st(b + 0x100, 0x5B5BB5B7);
    xb_st(b + n / 2, 0x5B5BB5B8);
    xb_st(b + n / 4 * 3, 0x5B5BB5B9);
    address_space_stw_le(&address_space_memory, b + 0x0C, 0x80,
                         MEMTXATTRS_UNSPECIFIED, NULL);
    address_space_stw_le(&address_space_memory, b + 0x0E, n / 2 - 0x100,
                         MEMTXATTRS_UNSPECIFIED, NULL);
    address_space_stw_le(&address_space_memory, b + 0x10, n / 4,
                         MEMTXATTRS_UNSPECIFIED, NULL);
    address_space_stw_le(&address_space_memory, b + 0x12, n / 4,
                         MEMTXATTRS_UNSPECIFIED, NULL);
    xb_st(b + 0x14, xb_ld(s->fw_addr + 0x104));
    xb_st(b, XB_SYS_MAGIC);
    xb_st(s->fw_addr + 0x118, b);
    xb_st(s->fw_addr + 0x11C, 0x55555555);
    s->chan_open = 0;
    xb_audio_reset(s);
    s->booted = true;
    s->crashed = false;
    if (s->fw_guard) {
        g_free(s->fw_copy);
        s->fw_copy = g_malloc(s->fw_guard);
        xb_read(s->fw_addr, s->fw_copy, s->fw_guard);
        timer_mod(&s->guard_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                                   NANOSECONDS_PER_SECOND);
    }
    xb_st(PMU_BASE + PMU_DB_TO_ARM, b);
}

static void xb_run(void *opaque, int n, int level)
{
    FhXbusState *s = opaque;

    if (level && !s->running) {
        s->running = true;
        s->booted = false;
        timer_mod(&s->boot_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + XB_BOOT_NS);
    } else if (!level && s->running) {
        s->running = false;
        s->booted = false;
        timer_del(&s->boot_timer);
        timer_del(&s->rx_timer);
        xb_audio_stop(s);
    }
}

static void fh_xbus_reset(DeviceState *dev)
{
    FhXbusState *s = FH_XBUS(dev);

    s->running = false;
    s->booted = false;
    s->chan_open = 0;
    s->veu_job = 0;
    s->veu_nal = 0;
    s->veu_busy = false;
    memset(s->hd, 0, sizeof(s->hd));
    s->hd_handle = 0;
    s->hd_detects = 0;
    s->hd_luma = 0;
    s->hd_mode = 0;
    timer_del(&s->boot_timer);
    timer_del(&s->rx_timer);
    xb_audio_stop(s);
}

static void fh_xbus_realize(DeviceState *dev, Error **errp)
{
    FhXbusState *s = FH_XBUS(dev);

    if (s->sysinfo_size < 0x1000 || s->sysinfo_size & 0x7F) {
        error_setg(errp, "fh-xbus: sysinfo-size 0x%x", s->sysinfo_size);
        return;
    }
    timer_init_ns(&s->boot_timer, QEMU_CLOCK_VIRTUAL, xb_boot, s);
    timer_init_ns(&s->rx_timer, QEMU_CLOCK_VIRTUAL, xb_rx_timer, s);
    timer_init_ns(&s->guard_timer, QEMU_CLOCK_VIRTUAL, xb_guard, s);
    xb_audio_realize(s, errp);
}

static char *xb_get_hd_boxes(Object *obj, Error **errp)
{
    return g_strndup((const char *)FH_XBUS(obj)->hd_boxes, XB_HD_BOXES - 1);
}

static void xb_set_hd_boxes(Object *obj, const char *v, Error **errp)
{
    FhXbusState *s = FH_XBUS(obj);

    if (strlen(v) >= XB_HD_BOXES) {
        error_setg(errp, "hd-boxes: at most %d characters", XB_HD_BOXES - 1);
        return;
    }
    memset(s->hd_boxes, 0, sizeof(s->hd_boxes));
    pstrcpy((char *)s->hd_boxes, sizeof(s->hd_boxes), v);
}

static void fh_xbus_init(Object *obj)
{
    DeviceState *dev = DEVICE(obj);
    FhXbusState *s = FH_XBUS(obj);

    /* the human detector: what it finds, and what it was handed */
    object_property_add_str(obj, "hd-boxes", xb_get_hd_boxes,
                            xb_set_hd_boxes);
    object_property_add_uint32_ptr(obj, "hd-detects", &s->hd_detects,
                                   OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "hd-luma", &s->hd_luma,
                                   OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "hd-handle", &s->hd_handle,
                                   OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "hd-mode", &s->hd_mode,
                                   OBJ_PROP_FLAG_READ);

    qdev_init_gpio_in_named(dev, xb_run, "run", 1);
    qdev_init_gpio_in_named(dev, xb_kick, "kick", 1);
    qdev_init_gpio_in_named(dev, xb_veu_kick, "veu-kick", 1);
    qdev_init_gpio_in_named(dev, xb_veu_done, "veu-done", 1);
    qdev_init_gpio_out_named(dev, &FH_XBUS(obj)->veu_done, "arm-veu-done", 1);
}

static const VMStateDescription vmstate_xb_ac = {
    .name = "fh-xbus/codec",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(state, XbAc),
        VMSTATE_UINT32(rate, XbAc),
        VMSTATE_UINT32(period, XbAc),
        VMSTATE_UINT32(vol, XbAc),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_xb_hd = {
    .name = "fh-xbus/hd",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(live, XbHd),
        VMSTATE_UINT32(max_w, XbHd),
        VMSTATE_UINT32(max_h, XbHd),
        VMSTATE_UINT32(models, XbHd),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_xb_wait = {
    .name = "fh-xbus/wait",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8(queue, XbWait),
        VMSTATE_UINT32(svc, XbWait),
        VMSTATE_UINT32(seq, XbWait),
        VMSTATE_UINT16(len, XbWait),
        VMSTATE_UINT8_ARRAY(pl, XbWait, 32),
        VMSTATE_INT64(deadline, XbWait),
        VMSTATE_END_OF_LIST()
    }
};

/* the ring as ac_raw_start() lays it out, or none */
static bool xb_raw_valid(void *opaque, int version_id)
{
    FhXbusState *s = opaque;

    if (s->raw_part_n >= sizeof(s->raw_part) / 2) {
        return false;
    }
    if (!s->raw_cap) {
        return true;
    }
    return s->raw_batch >= 1 && s->raw_batch <= MAX(AC_RAW_RECS / 3, 1) &&
           s->raw_cap == AC_RAW_RECS / s->raw_batch * s->raw_batch &&
           s->raw_rd < s->raw_cap && s->raw_wr < s->raw_cap &&
           s->raw_rd % s->raw_batch == 0;
}

static bool xb_nwait_valid(void *opaque, int version_id)
{
    return ((FhXbusState *)opaque)->nwait <= ARRAY_SIZE(((FhXbusState *)
                                                          opaque)->wait);
}

/* the guard compares against the firmware as the restored DDR holds it */
static int fh_xbus_post_load(void *opaque, int version_id)
{
    FhXbusState *s = opaque;

    /*
     * Before version 3 the codec's pool was V200's at 0xBFFF9000 on every
     * machine; an FT-C20X guest restored from then has that one mapped, and
     * this one keeps its pool elsewhere.
     */
    if (s->raw_audio && version_id < 3) {
        error_report("fh-xbus: an FT-C20X audio pool cannot be restored "
                     "from a version %d stream", version_id);
        return -EINVAL;
    }
    g_free(s->fw_copy);
    s->fw_copy = NULL;
    if (s->booted && s->fw_guard) {
        s->fw_copy = g_malloc(s->fw_guard);
        xb_read(s->fw_addr, s->fw_copy, s->fw_guard);
    }
    return 0;
}

static const VMStateDescription vmstate_fh_xbus = {
    .name = TYPE_FH_XBUS,
    .version_id = 5,
    .minimum_version_id = 1,
    .post_load = fh_xbus_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(running, FhXbusState),
        VMSTATE_BOOL(booted, FhXbusState),
        VMSTATE_BOOL(crashed, FhXbusState),
        VMSTATE_UINT32(chan_open, FhXbusState),
        VMSTATE_STRUCT_ARRAY(ac, FhXbusState, 2, 1, vmstate_xb_ac, XbAc),
        VMSTATE_UINT32(ai_slots, FhXbusState),
        VMSTATE_UINT32(ai_wr, FhXbusState),
        VMSTATE_UINT32(ai_have, FhXbusState),
        VMSTATE_UINT64_ARRAY(ai_pts, FhXbusState, 128),
        VMSTATE_UINT64(ai_n, FhXbusState),
        VMSTATE_UINT32(ao_rd, FhXbusState),
        VMSTATE_UINT32(ao_fill, FhXbusState),
        VMSTATE_INT64(ai_due, FhXbusState),
        VMSTATE_INT64(ao_due, FhXbusState),
        VMSTATE_UINT32(nwait, FhXbusState),
        VMSTATE_VALIDATE("nwait in range", xb_nwait_valid),
        VMSTATE_STRUCT_ARRAY(wait, FhXbusState, 8, 1, vmstate_xb_wait,
                             XbWait),
        VMSTATE_UINT32(wav_bytes, FhXbusState),
        VMSTATE_UINT32(wav_rate, FhXbusState),
        VMSTATE_TIMER(boot_timer, FhXbusState),
        VMSTATE_TIMER(rx_timer, FhXbusState),
        VMSTATE_TIMER(ai_timer, FhXbusState),
        VMSTATE_TIMER(ao_timer, FhXbusState),
        VMSTATE_TIMER(wait_timer, FhXbusState),
        VMSTATE_TIMER(guard_timer, FhXbusState),
        VMSTATE_UINT32_V(veu_job, FhXbusState, 2),
        VMSTATE_UINT32_V(veu_nal, FhXbusState, 2),
        VMSTATE_BOOL_V(veu_busy, FhXbusState, 2),
        VMSTATE_UINT32_V(raw_mode, FhXbusState, 3),
        VMSTATE_UINT32_V(raw_sel, FhXbusState, 3),
        VMSTATE_UINT32_V(raw_req, FhXbusState, 3),
        VMSTATE_UINT32_V(raw_batch, FhXbusState, 3),
        VMSTATE_UINT32_V(raw_cap, FhXbusState, 3),
        VMSTATE_UINT32_V(raw_rd, FhXbusState, 3),
        VMSTATE_UINT32_V(raw_wr, FhXbusState, 3),
        VMSTATE_UINT32_V(raw_run, FhXbusState, 3),
        VMSTATE_UINT64_V(raw_t0, FhXbusState, 3),
        VMSTATE_UINT64_V(raw_samples, FhXbusState, 3),
        VMSTATE_UINT8_ARRAY_V(raw_part, FhXbusState, 2 * 480, 3),
        VMSTATE_UINT32_V(raw_part_n, FhXbusState, 3),
        VMSTATE_STRUCT_ARRAY(hd, FhXbusState, XB_HD_SLOTS, 4, vmstate_xb_hd,
                               XbHd),
        VMSTATE_UINT32_V(hd_handle, FhXbusState, 4),
        VMSTATE_UINT32_V(hd_detects, FhXbusState, 4),
        VMSTATE_UINT32_V(hd_luma, FhXbusState, 4),
        VMSTATE_UINT8_ARRAY_V(hd_boxes, FhXbusState, XB_HD_BOXES, 4),
        VMSTATE_UINT32_V(hd_mode, FhXbusState, 5),
        VMSTATE_VALIDATE("raw ring in range", xb_raw_valid),
        VMSTATE_END_OF_LIST()
    }
};

static const Property fh_xbus_props[] = {
    DEFINE_PROP_UINT32("fw-addr", FhXbusState, fw_addr, 0xBFF80000),
    DEFINE_PROP_UINT32("sysinfo-addr", FhXbusState, sysinfo_addr, 0xBFFFE000),
    DEFINE_PROP_UINT32("sysinfo-size", FhXbusState, sysinfo_size, 0x2000),
    /* the firmware's code and constants (rtthread_arc_FH885xV200.bin's
     * .data starts past 0x2E000; its +0x118..0x11F the firmware writes) */
    DEFINE_PROP_UINT32("fw-guard", FhXbusState, fw_guard, 0x2E000),
    /* the firmware's codec memory, what Init hands the library */
    DEFINE_PROP_UINT32("audio-addr", FhXbusState, audio_addr, 0xBFFF9000),
    DEFINE_PROP_UINT32("tone", FhXbusState, tone, 1000),
    DEFINE_PROP_STRING("out-wav", FhXbusState, out_wav),
    /* FT-C20X's pool and raw microphone ring (FT-C203) */
    DEFINE_PROP_BOOL("raw-audio", FhXbusState, raw_audio, false),
    /* the id the human detector's models are installed as (FH_ODET_BODY) */
    DEFINE_PROP_UINT32("hd-model", FhXbusState, hd_model, 73733930),
};

static void fh_xbus_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = fh_xbus_realize;
    dc->vmsd = &vmstate_fh_xbus;
    device_class_set_legacy_reset(dc, fh_xbus_reset);
    device_class_set_props(dc, fh_xbus_props);
}

static const TypeInfo fh_xbus_info = {
    .name           = TYPE_FH_XBUS,
    .parent         = TYPE_SYS_BUS_DEVICE,
    .instance_size  = sizeof(FhXbusState),
    .instance_init  = fh_xbus_init,
    .class_init     = fh_xbus_class_init,
};

static void fh_xbus_register_types(void)
{
    type_register_static(&fh_xbus_info);
}

type_init(fh_xbus_register_types)
