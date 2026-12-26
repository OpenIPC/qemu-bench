/*
 * Fullhan FH8626V100: the services of the vendor's ARC firmware.
 *
 * The stock cameras load an RT-Thread image into the ARC600
 * (rtthread_arc_human_detect.bin) and reach it over "VBUS", two rings in
 * DDR and a doorbell each way.  fh-arc interprets the ARC for OpenIPC's own
 * firmware; that one is half a megabyte of 16-bit ARCompact with a kernel,
 * so its services are answered here instead, as fh-xbus answers the
 * ARC625's.  The protocol is rtvbus.ko's (the ARM's side) and the image's
 * own code (the ARC's).
 *
 * This device stands between the PMU and fh-arc: "run" and "kick" are the
 * PMU's lines, "arc-run" and "arc-kick" go on to fh-arc.  Which one a start
 * is for is decided by what the ARM loaded.  The boot words at PMU 0x2004
 * give the image's address, and an image with VBUS reads its ring address
 * and size from its own last two words, two loads 8 bytes apart in its
 * code (ld r2,[size]; ld r1,[base]).  rtvbus.ko fills those words in after
 * copying the image.  The pair of loads finds them; an image without one
 * is not this firmware and fh-arc runs it.
 *
 * Rings (base, size / 2 each; the ARC's to the ARM first):
 *   +0x00 the put index of this ring, in 128-byte blocks, its writer's
 *   +0x04 the get index of the *other* ring
 *   +0x08 the writer of this ring waits for room and wants the doorbell
 *   +0x40 a buffer of the ARC's (the ARM never reads it: left 0 here)
 *   +0x7C 0xA4B7C9F8 once the ARC is up, in both rings
 *   +0x80 blocks; a packet {u8 channel, u8 priority, u16 length} + data
 *         starts one and goes on from +0x80 past the end
 * The ARM rings PMU 0x1E4, the ARC 0x1F0.  A packet carries up to 1020
 * bytes; longer messages follow in more packets.
 *
 * Channel 0 opens and closes the others: {0, name} is answered {2, name,
 * channel}, which the ARM acknowledges {3, 2, name, channel}, or {4, 0,
 * name} for a name nobody serves; {1, channel} is answered {3, 1, channel}.
 *
 * On the others a message is {code, cookie, length, data (padded to 4),
 * 0xA753357A}, a call on an RT-Thread device (proc_vbus_message()); the
 * answer is the same with the return value for the code.  The codes:
 *   0 open, 1 close; 4, 11 control: {command, arguments}, answered with the
 *   arguments, changed or not, *without* the command; 7 read and 8 write,
 *   {position, size, address}, by DMA; 2 read and 3 write with the data in
 *   the message.  The answer to all but 2, 4 and 11 has no data.
 * The services:
 *   v_score, v_venc  media_process.ko: the macroblock resize (0x00304301)
 *         and confidence map (0x00A04302), the smart tables (0x01084303,
 *         0x00B44304).  Not computed: answered -1, and logged.  The stock
 *         camera, whose encoder runs without them, never sends one.
 *   audio_serv  vbus_ac.ko: the codec, see ac_control().
 *   usr_vbus_serv  the application's image buffers and person detector,
 *         see vb_user().
 *   H264_CB  enc.ko's: the ARC would send on it, and has nothing to say.
 *
 * Answers leave from a virtual-time timer, never inside the doorbell's
 * write: the driver starts waiting for one only after it rang.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include <math.h>
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include "system/address-spaces.h"
#include "system/memory.h"
#include "fh-hd-boxes.h"
#include "fh-wav.h"

#define TYPE_FH_VBUS "fh-vbus"
OBJECT_DECLARE_SIMPLE_TYPE(FhVbusState, FH_VBUS)

#define PMU_BASE            0xF0000000u
#define PMU_DB_TO_ARC       0x1E4
#define PMU_DB_TO_ARM       0x1F0
#define PMU_ARC_BOOT_ADDR   0x2004

#define VB_BOOT_NS          (5 * SCALE_MS)
#define VB_LATENCY_NS       (50 * SCALE_US)
#define VB_RETRY_NS         SCALE_MS

#define VB_IMAGE_MAX        (1u << 20)
#define VB_HDR              0x80
#define VB_BLK              0x80
#define VB_READY            0xA4B7C9F8u
#define VB_MAGIC            0xA753357Au
#define VB_PKT_MAX          1020
#define VB_CHANS            32
#define VB_MSG_MAX          4096
#define VB_TXQ              16
#define VB_IMAGES           16
#define VB_DETECTORS        4

#define AC_PERIODS          8                   /* what the firmware keeps */
#define AC_PERIOD_MAX       0x2000              /* the driver's own buffers */
#define AC_CALLS            4                   /* waiting data calls */
#define AC_EXT_MAGIC        0x397BAD2Eu

/* channel 0's commands */
enum {
    CHN0_ENABLE, CHN0_DISABLE, CHN0_SET, CHN0_ACK, CHN0_NAK,
    CHN0_SUSPEND, CHN0_RESUME,
};

/* a message's code */
enum {
    MSG_OPEN, MSG_CLOSE, MSG_READ, MSG_WRITE, MSG_CONTROL,
    MSG_READ_DMA = 7, MSG_WRITE_DMA, MSG_CONTROL2 = 11,
};

enum { SERV_SCORE = 1, SERV_VENC, SERV_AUDIO, SERV_H264_CB, SERV_USER };

static const char *const vb_names[] = {
    [SERV_SCORE] = "v_score",
    [SERV_VENC] = "v_venc",
    [SERV_AUDIO] = "audio_serv",
    [SERV_H264_CB] = "H264_CB",
    [SERV_USER] = "usr_vbus_serv",
};

/* a channel: whose it is, and the message its packets have brought so far */
typedef struct VbChan {
    uint8_t service;                /* 0: free */
    uint32_t have;
    uint8_t msg[VB_MSG_MAX];
} VbChan;

/* a Y8 picture the application described with VB_IM_createBufferY8_ext() */
typedef struct VbImage {
    bool live;
    uint16_t w, h;
    uint32_t addr;
} VbImage;

/* a detector, and the ids of the models it was created with */
typedef struct VbDetector {
    bool live;
    uint32_t models;
    uint32_t id[5];
} VbDetector;

/* the codec's two directions: 0 the microphone, 1 the speaker */
enum { AC_NONE, AC_IDLE, AC_READY, AC_RUNS, AC_PAUSED };

typedef struct VbCodec {
    uint32_t state;
    uint32_t rate;
    uint32_t period;                /* bytes */
    int64_t due;                    /* the end of the period now running */
    uint32_t rd;                    /* periods for the input, else bytes */
    uint32_t have;
    uint64_t pts[AC_PERIODS];
    uint8_t ring[AC_PERIODS * AC_PERIOD_MAX];
} VbCodec;

/* a read or write that waits for its direction */
typedef struct VbCall {
    uint8_t chan;                   /* 0: free */
    uint8_t dir;
    bool frame;                     /* AC_CMD_GET_FRAME's, not a read's */
    uint32_t cookie;
    uint32_t len;
    uint32_t addr;
    uint32_t done;
} VbCall;

/* something to send, not before "due" */
typedef struct VbTx {
    int64_t due;
    uint8_t chan;
    uint32_t len;
    uint32_t sent;
    uint8_t data[VB_MSG_MAX];
} VbTx;

struct FhVbusState {
    SysBusDevice parent_obj;

    qemu_irq arc_run;
    qemu_irq arc_kick;

    QEMUTimer *boot_timer;
    QEMUTimer *work_timer;

    bool started;                   /* the PMU's run line */
    bool passed;                    /* fh-arc runs what was loaded */
    bool running;                   /* a VBUS image was started */
    bool booted;
    uint32_t out;                   /* the ARC's ring */
    uint32_t in;                    /* the ARM's */
    uint32_t nr;                    /* blocks in each */
    VbChan chan[VB_CHANS];
    VbTx tx[VB_TXQ];
    uint32_t ntx;

    VbCodec ac[2];
    VbCall call[AC_CALLS];
    bool ac_native;                 /* 16 kHz is not made from 8 kHz */
    uint32_t ac_users;              /* opens not closed yet */
    uint64_t ac_n;                  /* samples made, for the tone's phase */
    uint32_t tone;
    char *out_wav;
    FILE *wav;
    uint32_t wav_rate, wav_bytes;

    VbImage img[VB_IMAGES];
    VbDetector hd[VB_DETECTORS];
    char *hd_boxes;                 /* what the detector finds */
    uint32_t hd_luma;               /* the mean luma of the last picture */
    uint32_t hd_detects;
};

static int64_t vb_now(void)
{
    return qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
}

static uint32_t vb_ld(hwaddr a)
{
    return address_space_ldl_le(&address_space_memory, a,
                                MEMTXATTRS_UNSPECIFIED, NULL);
}

static void vb_st(hwaddr a, uint32_t v)
{
    address_space_stl_le(&address_space_memory, a, v,
                         MEMTXATTRS_UNSPECIFIED, NULL);
}

static void vb_ring_arm(void)
{
    vb_st(PMU_BASE + PMU_DB_TO_ARM, 1);
}

static bool vb_in_ram(hwaddr a, uint64_t len)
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

/* A long immediate, as ARCompact stores one: the high halfword first */
static uint32_t vb_limm(const uint8_t *p)
{
    return (uint32_t)lduw_le_p(p) << 16 | lduw_le_p(p + 2);
}

/* The rings a VBUS image was given, from the image itself */
static bool vb_find_rings(FhVbusState *s)
{
    uint32_t v = vb_ld(PMU_BASE + PMU_ARC_BOOT_ADDR);
    uint32_t fw = v >> 16 | v << 16, off;
    g_autofree uint8_t *img = NULL;

    if ((fw & 3) || !vb_in_ram(fw, VB_IMAGE_MAX)) {
        return false;
    }
    img = g_malloc(VB_IMAGE_MAX);
    if (address_space_read(&address_space_memory, fw, MEMTXATTRS_UNSPECIFIED,
                           img, VB_IMAGE_MAX) != MEMTX_OK) {
        return false;
    }
    for (off = 0; off + 12 <= VB_IMAGE_MAX; off += 2) {
        uint32_t psize = vb_limm(img + off), pbase = vb_limm(img + off + 8);
        uint32_t base, size;

        /* both words above the code that reads them, inside the window */
        if (pbase != psize - 4 || (psize & 3) || pbase < fw + off + 12 ||
            psize - fw > VB_IMAGE_MAX - 4) {
            continue;
        }
        base = ldl_le_p(img + (pbase - fw));
        size = ldl_le_p(img + (psize - fw));
        /* what the firmware itself insists on */
        if (!base || (base & 0x1F) || size < 0x100 || (size & 0xFC00001F) ||
            size / 2 < VB_HDR + 2 * VB_BLK || !vb_in_ram(base, size)) {
            continue;
        }
        s->out = base;
        s->in = base + size / 2;
        s->nr = (size / 2 - VB_HDR) / VB_BLK;
        return true;
    }
    return false;
}

/* ---- to the ARM ---- */

static VbTx *vb_queue(FhVbusState *s, uint8_t chan, uint32_t len,
                      int64_t delay)
{
    VbTx *t;

    /* vb_receive() takes nothing in without a slot for its answer */
    g_assert(s->ntx < VB_TXQ && len <= VB_MSG_MAX);
    t = &s->tx[s->ntx++];
    t->due = vb_now() + delay;
    t->chan = chan;
    t->len = len;
    t->sent = 0;
    memset(t->data, 0, len);
    return t;
}

/* one packet, if the ring has room for it */
static bool vb_put(FhVbusState *s, uint8_t chan, const uint8_t *data,
                   uint32_t len)
{
    uint32_t put = vb_ld(s->out), get = vb_ld(s->in + 4);
    uint32_t n = DIV_ROUND_UP(len + 4, VB_BLK), room, first;
    hwaddr at;

    if (put >= s->nr || get >= s->nr) {
        qemu_log_mask(LOG_GUEST_ERROR, "fh-vbus: ring index %u / %u of %u\n",
                      put, get, s->nr);
        return false;
    }
    room = (get > put ? get - put : get + s->nr - put) - 1;
    if (room < n) {
        vb_st(s->out + 8, 1);
        return false;
    }
    vb_st(s->out + 8, 0);
    at = s->out + VB_HDR + put * VB_BLK;
    vb_st(at, chan | len << 16);
    first = MIN(len, (s->nr - put) * VB_BLK - 4);
    address_space_write(&address_space_memory, at + 4, MEMTXATTRS_UNSPECIFIED,
                        data, first);
    address_space_write(&address_space_memory, s->out + VB_HDR,
                        MEMTXATTRS_UNSPECIFIED, data + first, len - first);
    put += n;
    vb_st(s->out, put >= s->nr ? put - s->nr : put);
    return true;
}

/* Send what is due.  Channels do not wait for each other's delays. */
static void vb_send(FhVbusState *s)
{
    int64_t now = vb_now();
    bool rang = false;
    uint32_t i = 0;

    while (i < s->ntx) {
        VbTx *t = &s->tx[i];

        if (t->due > now) {
            i++;
            continue;
        }
        while (t->sent < t->len) {
            uint32_t n = MIN(t->len - t->sent, VB_PKT_MAX);

            if (!vb_put(s, t->chan, t->data + t->sent, n)) {
                break;
            }
            t->sent += n;
            rang = true;
        }
        if (t->sent < t->len) {
            break;                      /* full: the ARM rings, or a retry */
        }
        s->ntx--;
        memmove(t, t + 1, (s->ntx - i) * sizeof(*t));
    }
    if (rang) {
        vb_ring_arm();
    }
}

/* ---- the services ---- */

/*
 * usr_vbus_serv: what libvbus's VB_IM_* and VB_ODET_* calls in the
 * application ask of the ARC (fh_objdetect_vbsrv.c in the firmware).  "a"
 * is the arguments, "len" bytes, which go back with the results in them;
 * the return value says whether the command is known, the result has its own
 * place among the arguments.
 *
 *   0x453 a Y8 buffer {w, h, handle}; 0x455 its picture {handle, address,
 *         ret}; 0x454 freed {handle, ret}; 0x450 a part of it {handle, x, y,
 *         w, h, then the part: handle, address, x, y, w, h, ret}
 *   0x190 a detector: {w, h, n models, 5 addresses, 5 sizes, 5 more, ...}
 *         -> an error per model from +12, the handle at +96.  A model file
 *         has its id at 0x10.
 *   0x191 freed {handle, ret}
 *   0x194 detect: {handle, a part as 0x450 gives it, n, then n x 104 bytes
 *         {id, count, 8 x {confidence, y:x, h:w}, ...}} -> ret at +12
 *   0x192 (has object in ROI), 0x193 (rotate), 0x195 (threshold), 0x199
 *         (windows): their ret, 0; 0x19A merges overlapping boxes: {n, n x
 *         {x, y, w, h, confidence}, count, the same again}
 *
 * Nothing is detected here: the "hd-boxes" property is what the first of a
 * detector's models finds, and the picture is only read for "hd-luma", its
 * mean, which shows a wrong address.
 */
#define USR_IM_CROP         0x450
#define USR_IM_CREATE_EXT   0x453
#define USR_IM_DESTROY_EXT  0x454
#define USR_IM_FILL_EXT     0x455
#define USR_HD_CREATE       0x190
#define USR_HD_DESTROY      0x191
#define USR_HD_IN_ROI       0x192
#define USR_HD_ROTATE       0x193
#define USR_HD_DETECT       0x194
#define USR_HD_THRESH       0x195
#define USR_HD_WINDOW       0x199
#define USR_HD_NMS          0x19A

#define IM_HANDLE0          0x494D0001u
#define IM_ERR              ((uint32_t)-1101)
#define IM_ERR_PARAM        ((uint32_t)-1102)
#define HD_HANDLE0          0x484D0001u
#define HD_ERR              ((uint32_t)-402)
#define HD_ERR_COUNT        ((uint32_t)-403)
#define HD_TOO_SMALL        ((uint32_t)-110)
#define HD_CREATE_LEN       104
#define HD_DETECT_HDR       0x20
#define HD_RECORD           104
#define HD_MODEL_MAX        (4u << 20)
/* the smallest picture the models take: 24 + 1 cells of 4 (0x66) */
#define HD_MIN              0x66

static VbImage *vb_image(FhVbusState *s, uint32_t handle)
{
    uint32_t i = handle - IM_HANDLE0;

    return i < VB_IMAGES && s->img[i].live ? &s->img[i] : NULL;
}

static VbDetector *vb_detector(FhVbusState *s, uint32_t handle)
{
    uint32_t i = handle - HD_HANDLE0;

    return i < VB_DETECTORS && s->hd[i].live ? &s->hd[i] : NULL;
}

static void vb_hd_create(FhVbusState *s, uint8_t *a)
{
    uint32_t n = MIN(ldl_le_p(a + 8), 5), slot, i;
    VbDetector d = { .live = true, .models = n };
    bool ok = n > 0;

    for (slot = 0; slot < VB_DETECTORS && s->hd[slot].live; slot++) {
        /* the first free one */
    }
    for (i = 0; i < n; i++) {
        uint32_t addr = ldl_le_p(a + 12 + 4 * i);
        uint32_t size = ldl_le_p(a + 32 + 4 * i);
        bool good = size >= 64 && size <= HD_MODEL_MAX &&
                    vb_in_ram(addr, size);

        if (good) {
            d.id[i] = vb_ld(addr + 0x10);
        } else {
            qemu_log_mask(LOG_GUEST_ERROR, "fh-vbus: detector model %u at "
                          "0x%08x+%u is not in RAM\n", i, addr, size);
        }
        stl_le_p(a + 12 + 4 * i, good ? 0 : HD_ERR);
        ok = ok && good;
    }
    for (; i < 5; i++) {
        stl_le_p(a + 12 + 4 * i, 0);
    }
    if (ok && slot < VB_DETECTORS) {
        s->hd[slot] = d;
        stl_le_p(a + 96, HD_HANDLE0 + slot);
    } else {
        stl_le_p(a + 96, 0);
    }
}

static uint32_t vb_hd_detect(FhVbusState *s, uint8_t *a, uint32_t len)
{
    VbDetector *d = vb_detector(s, ldl_le_p(a));
    VbImage *im = vb_image(s, ldl_le_p(a + 4));
    uint32_t addr = ldl_le_p(a + 8);
    uint32_t w = ldl_le_p(a + 20) & 0xFFFF, h = ldl_le_p(a + 24) & 0xFFFF;
    uint32_t n = ldl_le_p(a + 28), stride, r, c, i, k;
    g_autofree uint8_t *row = NULL;
    uint8_t boxes[80];
    uint64_t sum = 0;
    int found;

    if (!d || !im || !addr) {
        return HD_ERR;
    }
    if (n > 5 || HD_DETECT_HDR + n * HD_RECORD > len) {
        return HD_ERR_COUNT;
    }
    for (i = 0; i < n; i++) {
        stl_le_p(a + HD_DETECT_HDR + i * HD_RECORD + 4, 0);
    }
    if (w < HD_MIN || h < HD_MIN) {
        return HD_TOO_SMALL;
    }
    stride = ROUND_UP(im->w, 16);
    if (w > stride || !vb_in_ram(addr, (uint64_t)(h - 1) * stride + w)) {
        qemu_log_mask(LOG_GUEST_ERROR, "fh-vbus: detect in %ux%u at 0x%08x "
                      "is not in RAM\n", w, h, addr);
        return HD_ERR;
    }
    row = g_malloc(w);
    for (r = 0; r < h; r++) {
        address_space_read(&address_space_memory, addr + (hwaddr)r * stride,
                           MEMTXATTRS_UNSPECIFIED, row, w);
        for (c = 0; c < w; c++) {
            sum += row[c];
        }
    }
    s->hd_luma = sum / ((uint64_t)w * h);
    s->hd_detects++;
    found = fh_hd_boxes(s->hd_boxes ? s->hd_boxes : "", w, h, boxes);
    for (i = 0; i < n; i++) {
        uint8_t *g = a + HD_DETECT_HDR + i * HD_RECORD;

        if (!d->models || ldl_le_p(g) != d->id[0]) {
            continue;
        }
        stl_le_p(g + 4, found);
        for (k = 0; k < found; k++) {
            uint8_t *b = boxes + 10 * k;

            stl_le_p(g + 8 + 12 * k, lduw_le_p(b + 8));
            stl_le_p(g + 12 + 12 * k, ldl_le_p(b));
            stl_le_p(g + 16 + 12 * k, ldl_le_p(b + 4));
        }
    }
    return 0;
}

/* overlapping boxes: the most confident of each lot, at most 8 */
static uint32_t vb_hd_nms(uint8_t *a, uint32_t len)
{
    uint32_t n = ldl_le_p(a), kept = 0, i, k;
    g_autofree bool *gone = NULL;
    uint8_t *out;

    if (n > (len - 4) / 20 || len < 4 + 20 * n + 4 + 8 * 20) {
        return HD_ERR_COUNT;
    }
    gone = g_new0(bool, n);
    out = a + 4 + 20 * n;
    while (kept < 8) {
        const uint8_t *b = NULL;
        int64_t bx, by, bw, bh;

        for (i = 0; i < n; i++) {
            const uint8_t *c = a + 4 + 20 * i;

            if (!gone[i] && (!b || ldl_le_p(c + 16) > ldl_le_p(b + 16))) {
                b = c;
            }
        }
        if (!b) {
            break;
        }
        memcpy(out + 4 + 20 * kept++, b, 20);
        bx = lduw_le_p(b);
        by = lduw_le_p(b + 4);
        bw = lduw_le_p(b + 8);
        bh = lduw_le_p(b + 12);
        for (k = 0; k < n; k++) {
            const uint8_t *c = a + 4 + 20 * k;
            int64_t cx = lduw_le_p(c), cy = lduw_le_p(c + 4);
            int64_t cw = lduw_le_p(c + 8), ch = lduw_le_p(c + 12);
            int64_t ow = MIN(bx + bw, cx + cw) - MAX(bx, cx);
            int64_t oh = MIN(by + bh, cy + ch) - MAX(by, cy);

            if (c == b || (ow > 0 && oh > 0 &&
                           2 * ow * oh > MIN(bw * bh, cw * ch))) {
                gone[k] = true;
            }
        }
    }
    stl_le_p(out, kept);
    return 0;
}

static int32_t vb_user(FhVbusState *s, uint32_t cmd, uint8_t *a, uint32_t len)
{
    static const struct {
        uint16_t cmd, len;
    } known[] = {
        { USR_IM_CROP, 48 }, { USR_IM_CREATE_EXT, 12 },
        { USR_IM_DESTROY_EXT, 8 }, { USR_IM_FILL_EXT, 12 },
        { USR_HD_CREATE, HD_CREATE_LEN }, { USR_HD_DESTROY, 8 },
        { USR_HD_IN_ROI, 32 }, { USR_HD_ROTATE, 12 },
        { USR_HD_DETECT, HD_DETECT_HDR }, { USR_HD_THRESH, 12 },
        { USR_HD_WINDOW, 16 }, { USR_HD_NMS, 4 },
    };
    VbDetector *d;
    VbImage *im;
    uint32_t i;

    for (i = 0; i < ARRAY_SIZE(known) && known[i].cmd != cmd; i++) {
        /* find it */
    }
    if (i == ARRAY_SIZE(known) || len < known[i].len) {
        qemu_log_mask(LOG_UNIMP, "fh-vbus: usr_vbus_serv command 0x%x, %u "
                      "bytes\n", cmd, len);
        return -1;
    }
    switch (cmd) {
    case USR_IM_CREATE_EXT:
        for (i = 0; i < VB_IMAGES && s->img[i].live; i++) {
            /* the first free one */
        }
        if (i < VB_IMAGES) {
            s->img[i] = (VbImage) { true, ldl_le_p(a), ldl_le_p(a + 4), 0 };
        }
        stl_le_p(a + 8, i < VB_IMAGES ? IM_HANDLE0 + i : 0);
        break;
    case USR_IM_FILL_EXT:
        im = vb_image(s, ldl_le_p(a));
        if (im && ldl_le_p(a + 4)) {
            im->addr = ldl_le_p(a + 4);
            stl_le_p(a + 8, 0);
        } else {
            stl_le_p(a + 8, IM_ERR_PARAM);
        }
        break;
    case USR_IM_DESTROY_EXT:
        im = vb_image(s, ldl_le_p(a));
        if (im) {
            im->live = false;
        }
        stl_le_p(a + 4, 0);
        break;
    case USR_IM_CROP: {
        int32_t x = ldl_le_p(a + 4), y = ldl_le_p(a + 8);
        int32_t w = ldl_le_p(a + 12), h = ldl_le_p(a + 16);

        im = vb_image(s, ldl_le_p(a));
        if (!im) {
            stl_le_p(a + 44, IM_ERR);
            break;
        }
        x = MAX(MIN(x, im->w - 1), 0);
        y = MAX(MIN(y, im->h - 1), 0);
        stl_le_p(a + 20, ldl_le_p(a));
        stl_le_p(a + 24, im->addr + y * ROUND_UP(im->w, 16) + x);
        stl_le_p(a + 28, x);
        stl_le_p(a + 32, y);
        stl_le_p(a + 36, MIN(w, im->w - x) & 0xFFFF);
        stl_le_p(a + 40, MIN(h, im->h - y) & 0xFFFF);
        stl_le_p(a + 44, 0);
        break;
    }
    case USR_HD_CREATE:
        vb_hd_create(s, a);
        break;
    case USR_HD_DESTROY:
        d = vb_detector(s, ldl_le_p(a));
        if (d) {
            d->live = false;
        }
        stl_le_p(a + 4, d ? 0 : HD_ERR);
        break;
    case USR_HD_DETECT:
        stl_le_p(a + 12, vb_hd_detect(s, a, len));
        break;
    case USR_HD_IN_ROI:
        stl_le_p(a + 28, 0);
        break;
    case USR_HD_NMS:
        stl_le_p(a, vb_hd_nms(a, len));
        break;
    default:
        stl_le_p(a + 8, vb_detector(s, ldl_le_p(a)) ? 0 : HD_ERR);
        break;
    }
    return 0;
}

/* ---- the codec ----
 *
 * vbus_ac.ko passes the application's ioctls on as controls (fh_audio's
 * handler at 0xa3f25e9c of the image), its reads and writes as DMA calls:
 *   0 / 1 the input's / output's settings, {direction (0-1 in, 2-3 out),
 *     volume, rate, bits, channels, samples in the ring (libac: 8 periods),
 *     samples a period, encoding}
 *   5 / 6 start the input / output, 7 / 8 stop, 9 / 11 pause, 10 / 12 go on
 *   15-17 levels, 18-21 echo and noise filters, 22 / 25 the clocking, 24,
 *   100 the debug tap: accepted, no effect on the sound
 *   23 {size, address, pts64}: the next period of the input, its time in us;
 *     a read gives the same without the time
 * A read waits for a period and has 0 bytes when the input does not run or
 * stops.  It gets the whole period whatever size it asked for: the firmware
 * takes the size and does not use it (0xa3f251dc), and vbus_ac.ko reads into
 * a buffer of 8 KiB and cuts what is too long ("small buffer!").  A write
 * waits until the last of it is in the output's ring, which is what paces a
 * player, and returns what went in.  Unless told otherwise (22, 25) the
 * firmware runs 16 kHz as 8 kHz, resampled; the settings come back saying
 * so, and the sizes and times stay those of 16 kHz.
 *
 * The input is a sine at "tone" Hz (1 kHz; 0 for silence); what the output
 * plays goes to "out-wav", when that is set.
 */
enum {
    AC_CMD_SET_IN, AC_CMD_SET_OUT,
    AC_CMD_IN_ON = 5, AC_CMD_OUT_ON, AC_CMD_IN_OFF, AC_CMD_OUT_OFF,
    AC_CMD_IN_PAUSE, AC_CMD_IN_RESUME, AC_CMD_OUT_PAUSE, AC_CMD_OUT_RESUME,
    AC_CMD_MIC_VOL = 15, AC_CMD_CLOCK = 22, AC_CMD_GET_FRAME,
    AC_CMD_EXT_CODEC = 25, AC_CMD_DEBUG = 100,
};

static int64_t ac_period_ns(const VbCodec *c)
{
    return (int64_t)(c->period / 2) * NANOSECONDS_PER_SECOND / c->rate;
}

static int32_t ac_config(FhVbusState *s, uint8_t *a, uint32_t len)
{
    VbCodec *c;
    uint32_t rate, bits, chans, period;

    if (len < 32) {
        qemu_log_mask(LOG_GUEST_ERROR, "fh-vbus: audio settings of %u "
                      "bytes\n", len);
        return -EINVAL;
    }
    c = &s->ac[ldl_le_p(a) > 1];
    rate = ldl_le_p(a + 8);
    bits = ldl_le_p(a + 12);
    chans = ldl_le_p(a + 16);
    period = ldl_le_p(a + 24);
    if (!period || (period & 3) || c->state > AC_READY) {
        return -EINVAL;
    }
    if (bits != 16 || chans != 1 || ldl_le_p(a + 28) || rate < 8000 ||
        rate > 48000 || period > AC_PERIOD_MAX / 2) {
        qemu_log_mask(LOG_UNIMP, "fh-vbus: audio at %u Hz, %u bits, %u "
                      "channels, %u samples a period\n", rate, bits, chans,
                      period);
        return -EINVAL;
    }
    if (c->state == AC_NONE) {
        return -ENOMEM;
    }
    c->rate = rate;
    c->period = period * 2;
    c->rd = c->have = 0;                /* counted in the old periods */
    c->state = AC_READY;
    if (rate == 16000 && !s->ac_native) {
        stl_le_p(a + 8, 8000);
        stl_le_p(a + 24, period / 2);
    }
    return 0;
}

static int32_t ac_start(VbCodec *c)
{
    if (c->state == AC_RUNS) {
        return 0;
    }
    if (c->state != AC_READY) {
        qemu_log_mask(LOG_GUEST_ERROR, "fh-vbus: audio channel is not "
                      "configured\n");
        return -EINVAL;
    }
    c->state = AC_RUNS;
    c->rd = c->have = 0;
    c->due = vb_now() + ac_period_ns(c);
    return 0;
}

static int32_t ac_control(FhVbusState *s, uint32_t cmd, uint8_t *a,
                          uint32_t len)
{
    VbCodec *c;

    switch (cmd) {
    case AC_CMD_SET_IN:
    case AC_CMD_SET_OUT:
        return ac_config(s, a, len);
    case AC_CMD_IN_ON:
    case AC_CMD_OUT_ON:
        return ac_start(&s->ac[cmd - AC_CMD_IN_ON]);
    case AC_CMD_IN_OFF:
    case AC_CMD_OUT_OFF:
        c = &s->ac[cmd - AC_CMD_IN_OFF];
        c->state = MIN(c->state, AC_READY);
        return 0;
    case AC_CMD_IN_PAUSE:
    case AC_CMD_OUT_PAUSE:
        c = &s->ac[cmd == AC_CMD_OUT_PAUSE];
        c->state = c->state == AC_RUNS ? AC_PAUSED : c->state;
        return 0;
    case AC_CMD_IN_RESUME:
    case AC_CMD_OUT_RESUME:
        c = &s->ac[cmd == AC_CMD_OUT_RESUME];
        if (c->state == AC_PAUSED) {
            c->state = AC_RUNS;
            c->due = vb_now() + ac_period_ns(c);
        }
        return c->state == AC_RUNS ? 0 : -EINVAL;
    case AC_CMD_CLOCK:
        s->ac_native = len >= 4 && ldl_le_p(a);
        return 0;
    case AC_CMD_EXT_CODEC:
        s->ac_native = true;
        return 0;
    case AC_CMD_DEBUG:
        if (len < 8 || ldl_le_p(a) != AC_EXT_MAGIC ||
            (ldl_le_p(a + 4) & ~0x10u)) {
            return -1;
        }
        return 0;
    }
    if (cmd >= AC_CMD_MIC_VOL && cmd < AC_CMD_EXT_CODEC) {
        return 0;
    }
    qemu_log_mask(LOG_GUEST_ERROR, "fh-vbus: audio command %u\n", cmd);
    return -1;
}

/* the periods that have ended by now */
static void ac_run(FhVbusState *s, int64_t now)
{
    VbCodec *in = &s->ac[0], *out = &s->ac[1];

    while (in->state == AC_RUNS && in->due <= now) {
        uint8_t *p = in->ring + (in->rd + in->have) % AC_PERIODS * in->period;
        uint32_t i;

        for (i = 0; i < in->period / 2; i++, s->ac_n++) {
            stw_le_p(p + 2 * i, !s->tone ? 0 : (int16_t)lrint(8000 *
                     sin(2 * M_PI * s->tone * (double)s->ac_n / in->rate)));
        }
        in->pts[(in->rd + in->have) % AC_PERIODS] = in->due / SCALE_US;
        if (in->have < AC_PERIODS) {
            in->have++;
        } else {
            in->rd = (in->rd + 1) % AC_PERIODS;     /* the oldest is lost */
        }
        in->due += ac_period_ns(in);
    }
    while (out->state == AC_RUNS && out->due <= now) {
        uint32_t size = AC_PERIODS * out->period;
        uint32_t n = MIN(out->have, out->period), first = MIN(n,
                                                          size - out->rd);

        fh_wav_write(s->wav, &s->wav_rate, &s->wav_bytes, out->rate,
                     out->ring + out->rd, first);
        fh_wav_write(s->wav, &s->wav_rate, &s->wav_bytes, out->rate,
                     out->ring, n - first);
        out->rd = (out->rd + n) % size;
        out->have -= n;
        out->due += ac_period_ns(out);
    }
}

/* What a call can have now; true when that is all it gets */
static bool ac_call(FhVbusState *s, VbCall *w, uint64_t *pts)
{
    VbCodec *c = &s->ac[w->dir];
    uint32_t size = AC_PERIODS * c->period;

    if (c->state != AC_RUNS) {
        return true;
    }
    if (!w->dir) {
        if (!c->have) {
            return false;
        }
        address_space_write(&address_space_memory, w->addr,
                            MEMTXATTRS_UNSPECIFIED,
                            c->ring + c->rd * c->period, c->period);
        *pts = c->pts[c->rd];
        w->done = c->period;
        c->rd = (c->rd + 1) % AC_PERIODS;
        c->have--;
        return true;
    }
    while (w->done < w->len && c->have < size) {
        uint32_t at = (c->rd + c->have) % size;
        uint32_t n = MIN(MIN(w->len - w->done, size - c->have), size - at);

        address_space_read(&address_space_memory, w->addr + w->done,
                           MEMTXATTRS_UNSPECIFIED, c->ring + at, n);
        w->done += n;
        c->have += n;
    }
    return w->done == w->len;
}

static void ac_answer(FhVbusState *s, const VbCall *w, uint64_t pts)
{
    uint32_t back = w->frame ? 16 : 0;
    VbTx *t = vb_queue(s, w->chan, 16 + back, VB_LATENCY_NS);

    stl_le_p(t->data, w->frame ? 0 : w->done);
    stl_le_p(t->data + 4, w->cookie);
    stl_le_p(t->data + 8, back);
    if (w->frame) {
        stl_le_p(t->data + 12, w->done);
        stl_le_p(t->data + 16, w->addr);
        stq_le_p(t->data + 20, pts);
    }
    stl_le_p(t->data + 12 + back, VB_MAGIC);
}

static uint32_t ac_waiting(FhVbusState *s)
{
    uint32_t i, n = 0;

    for (i = 0; i < AC_CALLS; i++) {
        n += !!s->call[i].chan;
    }
    return n;
}

/* Move the sound on, then the calls that wait for it, oldest first */
static void ac_work(FhVbusState *s)
{
    uint32_t i, n = ac_waiting(s), left = 0;

    ac_run(s, vb_now());
    for (i = 0; i < n; i++) {
        VbCall w = s->call[i];
        uint64_t pts = 0;

        s->call[i].chan = 0;
        if (ac_call(s, &w, &pts)) {
            ac_answer(s, &w, pts);
        } else {
            s->call[left++] = w;
        }
    }
}

/* A data call: answered by ac_work(), which follows */
static bool ac_queue(FhVbusState *s, VbCall w)
{
    uint32_t n = ac_waiting(s);

    if (n == AC_CALLS || !vb_in_ram(w.addr, w.dir ? w.len
                                    : MAX(s->ac[0].period, 1))) {
        qemu_log_mask(LOG_GUEST_ERROR, "fh-vbus: audio call for %u bytes at "
                      "0x%08x refused\n", w.len, w.addr);
        return false;
    }
    s->call[n] = w;
    return true;
}

static void vb_message(FhVbusState *s, uint8_t chan, const uint8_t *m,
                       uint32_t len)
{
    uint8_t service = s->chan[chan].service;
    uint32_t code = ldl_le_p(m), cmd = 0, back = 0;
    int32_t ret = 0;
    VbTx *t;

    if (service == SERV_H264_CB) {
        return;
    }
    if (code > MSG_CONTROL2) {
        qemu_log_mask(LOG_GUEST_ERROR, "fh-vbus: %s: unknown command %u: the "
                      "firmware stops\n", vb_names[service], code);
        return;
    }
    if (code == MSG_CONTROL || code == MSG_CONTROL2) {
        if (len < 4) {
            qemu_log_mask(LOG_GUEST_ERROR, "fh-vbus: %s: a control without a "
                          "command\n", vb_names[service]);
            return;
        }
        cmd = ldl_le_p(m + 12);
        back = len - 4;
    }
    if (service == SERV_AUDIO &&
        (code == MSG_READ_DMA || code == MSG_WRITE_DMA ||
         (code == MSG_CONTROL && cmd == AC_CMD_GET_FRAME && back == 16))) {
        VbCall w = { .chan = chan, .cookie = ldl_le_p(m + 4) };

        if (code == MSG_CONTROL) {
            w.frame = true;
            w.len = ldl_le_p(m + 16);
            w.addr = ldl_le_p(m + 20);
        } else if (len == 12) {
            w.dir = code == MSG_WRITE_DMA;
            w.len = ldl_le_p(m + 16);
            w.addr = ldl_le_p(m + 20);
        }
        if (len >= 12 && w.len <= AC_PERIOD_MAX && ac_queue(s, w)) {
            return;
        }
        ret = w.frame ? -1 : 0;
    }
    t = vb_queue(s, chan, 16 + ROUND_UP(back, 4), VB_LATENCY_NS);
    memcpy(t->data + 12, m + 16, back);
    switch (code) {
    case MSG_CONTROL:
    case MSG_CONTROL2:
        if (service == SERV_USER) {
            ret = vb_user(s, cmd, t->data + 12, back);
        } else if (service == SERV_AUDIO) {
            if (cmd != AC_CMD_GET_FRAME) {
                ret = ac_control(s, cmd, t->data + 12, back);
            }
        } else {
            qemu_log_mask(LOG_UNIMP, "fh-vbus: %s command 0x%08x\n",
                          vb_names[service], cmd);
            ret = -1;
        }
        break;
    case MSG_CLOSE:
        /*
         * Nothing stops: the firmware's audio device only counts its users
         * down (0xa3f25e40), and usr_vbus_serv's open and close do nothing
         * (0xa3f50a34).  So an application that dies leaves its codec
         * running and its images and detectors taken, in the camera's ARC
         * too, until that is reset.
         */
        if (service == SERV_AUDIO && s->ac_users) {
            s->ac_users--;
        }
        break;
    case MSG_OPEN:
        if (service == SERV_AUDIO) {
            s->ac[0].state = MAX(s->ac[0].state, AC_IDLE);
            s->ac[1].state = MAX(s->ac[1].state, AC_IDLE);
            /* the first user finds the clocking as it was (0xa3f254b4) */
            if (++s->ac_users == 1) {
                s->ac_native = false;
            }
        }
        break;
    }
    stl_le_p(t->data, ret);
    stl_le_p(t->data + 4, ldl_le_p(m + 4));
    stl_le_p(t->data + 8, back);
    stl_le_p(t->data + 12 + ROUND_UP(back, 4), VB_MAGIC);
}

/* A packet's data on an open channel: messages, whole or in pieces */
static void vb_stream(FhVbusState *s, uint8_t chan, const uint8_t *data,
                      uint32_t len)
{
    VbChan *c = &s->chan[chan];
    uint32_t dlen, whole;

    if (len > VB_MSG_MAX - c->have) {
        qemu_log_mask(LOG_GUEST_ERROR, "fh-vbus: %s: a message over %u "
                      "bytes\n", vb_names[c->service], VB_MSG_MAX);
        c->have = 0;
        return;
    }
    memcpy(c->msg + c->have, data, len);
    c->have += len;
    if (c->have < 12) {
        return;
    }
    dlen = ldl_le_p(c->msg + 8);
    if (dlen > VB_MSG_MAX - 16) {
        qemu_log_mask(LOG_GUEST_ERROR, "fh-vbus: %s: a message of %u bytes\n",
                      vb_names[c->service], dlen);
        c->have = 0;
        return;
    }
    whole = 16 + ROUND_UP(dlen, 4);
    if (c->have < whole) {
        return;
    }
    /* the firmware too takes one message from a packet, and the magic last */
    if (c->have > whole || ldl_le_p(c->msg + whole - 4) != VB_MAGIC) {
        qemu_log_mask(LOG_GUEST_ERROR, "fh-vbus: %s: command magic error\n",
                      vb_names[c->service]);
    } else {
        vb_message(s, chan, c->msg, dlen);
    }
    c->have = 0;
}

static void vb_chn0(FhVbusState *s, const uint8_t *p, uint32_t len)
{
    char name[17] = { 0 };
    uint32_t i, serv, n;
    VbTx *t;

    if (len < 2) {
        return;
    }
    switch (p[0]) {
    case CHN0_ENABLE:
        memcpy(name, p + 1, MIN(len - 1, 16));
        n = strlen(name);
        for (serv = ARRAY_SIZE(vb_names) - 1; serv; serv--) {
            if (!strcmp(name, vb_names[serv])) {
                break;
            }
        }
        for (i = 1; i < VB_CHANS && s->chan[i].service; i++) {
        }
        if (!serv || i == VB_CHANS) {
            qemu_log_mask(LOG_UNIMP, "fh-vbus: no service \"%s\"\n", name);
            t = vb_queue(s, 0, n + 3, VB_LATENCY_NS);
            t->data[0] = CHN0_NAK;
            t->data[1] = CHN0_ENABLE;
            memcpy(t->data + 2, name, n);
            return;
        }
        s->chan[i].service = serv;
        s->chan[i].have = 0;
        t = vb_queue(s, 0, n + 3, VB_LATENCY_NS);
        t->data[0] = CHN0_SET;
        memcpy(t->data + 1, name, n);
        t->data[n + 2] = i;
        return;
    case CHN0_DISABLE:
        if (p[1] && p[1] < VB_CHANS && s->chan[p[1]].service) {
            uint32_t keep = 0;

            /* nothing more goes out on it */
            for (i = 0; i < s->ntx; i++) {
                if (s->tx[i].chan != p[1]) {
                    if (keep != i) {
                        s->tx[keep] = s->tx[i];
                    }
                    keep++;
                }
            }
            s->ntx = keep;
            for (i = 0, keep = 0; i < AC_CALLS; i++) {
                VbCall w = s->call[i];

                s->call[i].chan = 0;
                if (w.chan && w.chan != p[1]) {
                    s->call[keep++] = w;
                }
            }
            s->chan[p[1]].service = 0;
            s->chan[p[1]].have = 0;
            t = vb_queue(s, 0, 3, VB_LATENCY_NS);
            t->data[0] = CHN0_ACK;
            t->data[1] = CHN0_DISABLE;
            t->data[2] = p[1];
        }
        return;
    case CHN0_NAK:
        /* the ARM had no use for the channel it was given */
        if (p[1] == CHN0_SET && len >= 4 && p[len - 1] < VB_CHANS) {
            s->chan[p[len - 1]].service = 0;
        }
        return;
    case CHN0_ACK:
    case CHN0_SUSPEND:
    case CHN0_RESUME:
        return;
    }
    qemu_log_mask(LOG_UNIMP, "fh-vbus: unknown cmd %d on chn0\n", p[0]);
}

/* ---- from the ARM ---- */

static void vb_receive(FhVbusState *s)
{
    uint8_t pkt[VB_PKT_MAX];
    bool took = false;

    /* a waiting call has its answer's slot already */
    while (s->ntx + ac_waiting(s) < VB_TXQ) {
        uint32_t put = vb_ld(s->in), get = vb_ld(s->out + 4);
        uint32_t head, len, n, first;
        uint8_t chan;
        hwaddr at;

        if (put == get) {
            break;
        }
        if (put >= s->nr || get >= s->nr) {
            qemu_log_mask(LOG_GUEST_ERROR, "fh-vbus: ring index %u / %u of "
                          "%u\n", put, get, s->nr);
            break;
        }
        at = s->in + VB_HDR + get * VB_BLK;
        head = vb_ld(at);
        chan = head & 0xFF;
        len = head >> 16;
        n = DIV_ROUND_UP(len + 4, VB_BLK);
        if (len > VB_PKT_MAX ||
            n > (put > get ? put - get : put + s->nr - get)) {
            qemu_log_mask(LOG_GUEST_ERROR, "fh-vbus: a packet of %u bytes\n",
                          len);
            vb_st(s->out + 4, put);     /* nothing after it can be found */
            took = true;
            break;
        }
        first = MIN(len, (s->nr - get) * VB_BLK - 4);
        address_space_read(&address_space_memory, at + 4,
                           MEMTXATTRS_UNSPECIFIED, pkt, first);
        address_space_read(&address_space_memory, s->in + VB_HDR,
                           MEMTXATTRS_UNSPECIFIED, pkt + first, len - first);
        get += n;
        vb_st(s->out + 4, get >= s->nr ? get - s->nr : get);
        took = true;
        if (chan == 0) {
            vb_chn0(s, pkt, len);
        } else if (chan < VB_CHANS && s->chan[chan].service) {
            vb_stream(s, chan, pkt, len);
        } else {
            qemu_log_mask(LOG_GUEST_ERROR, "fh-vbus: drop invalid packet by "
                          "id(%d)\n", chan);
        }
    }
    if (took && vb_ld(s->in + 8)) {
        vb_ring_arm();                  /* a writer waits for the room */
    }
}

static void vb_work(void *opaque)
{
    FhVbusState *s = opaque;
    int64_t next = INT64_MAX, now;
    uint32_t i;

    if (!s->booted) {
        return;
    }
    vb_st(PMU_BASE + PMU_DB_TO_ARC, 0);
    vb_receive(s);
    ac_work(s);
    vb_send(s);
    now = vb_now();
    for (i = 0; i < 2; i++) {
        if (s->ac[i].state == AC_RUNS) {
            next = MIN(next, s->ac[i].due);
        }
    }
    for (i = 0; i < s->ntx; i++) {
        /* overdue means a full ring; look again even if nobody rings */
        next = MIN(next, s->tx[i].due > now ? s->tx[i].due
                                            : now + VB_RETRY_NS);
    }
    if (s->ntx + ac_waiting(s) < VB_TXQ && vb_ld(s->in) < s->nr &&
        vb_ld(s->in) != vb_ld(s->out + 4)) {
        next = MIN(next, now + VB_RETRY_NS);    /* left for want of a slot */
    }
    if (next != INT64_MAX) {
        timer_mod(s->work_timer, next);
    }
}

static void vb_drop(FhVbusState *s)
{
    if (s->passed) {
        s->passed = false;
        qemu_set_irq(s->arc_run, 0);
    }
    s->running = false;
    s->booted = false;
    s->ntx = 0;
    memset(s->chan, 0, sizeof(s->chan));
    memset(s->ac, 0, sizeof(s->ac));
    memset(s->call, 0, sizeof(s->call));
    s->ac_native = false;
    s->ac_users = 0;
    memset(s->img, 0, sizeof(s->img));
    memset(s->hd, 0, sizeof(s->hd));
    timer_del(s->boot_timer);
    timer_del(s->work_timer);
}

/*
 * After a start: first what was loaded -- not in vb_run(), which is still
 * inside the write to the PMU that holds the image's address -- and then,
 * for a VBUS image, rt_vbus_init(): both rings cleared and marked ready.
 */
static void vb_boot(void *opaque)
{
    FhVbusState *s = opaque;

    if (!s->running) {
        if (vb_find_rings(s)) {
            s->running = true;
            timer_mod(s->boot_timer, vb_now() + VB_BOOT_NS);
        } else {
            s->passed = true;
            qemu_set_irq(s->arc_run, 1);
        }
        return;
    }
    address_space_set(&address_space_memory, s->out, 0, 2 * (s->in - s->out),
                      MEMTXATTRS_UNSPECIFIED);
    vb_st(s->out + 0x7C, VB_READY);
    vb_st(s->in + 0x7C, VB_READY);
    s->booted = true;
}

static void vb_run(void *opaque, int n, int level)
{
    FhVbusState *s = opaque;

    if (!!level == s->started) {
        return;
    }
    s->started = level;
    if (level) {
        timer_mod(s->boot_timer, vb_now() + VB_LATENCY_NS);
    } else {
        vb_drop(s);
    }
}

static void vb_kick(void *opaque, int n, int level)
{
    FhVbusState *s = opaque;

    if (s->passed) {
        qemu_set_irq(s->arc_kick, level);
    } else if (level && s->booted) {
        int64_t at = vb_now() + VB_LATENCY_NS;

        if (!timer_pending(s->work_timer) ||
            timer_expire_time_ns(s->work_timer) > at) {
            timer_mod(s->work_timer, at);
        }
    }
}

static void fh_vbus_reset(DeviceState *dev)
{
    FhVbusState *s = FH_VBUS(dev);

    s->started = false;
    vb_drop(s);
}

static char *vb_get_boxes(Object *obj, Error **errp)
{
    FhVbusState *s = FH_VBUS(obj);

    return g_strdup(s->hd_boxes ? s->hd_boxes : "");
}

static void vb_set_boxes(Object *obj, const char *v, Error **errp)
{
    FhVbusState *s = FH_VBUS(obj);
    char *spec = fh_hd_boxes_parse(v, errp);

    if (spec) {
        g_free(s->hd_boxes);
        s->hd_boxes = spec;
    }
}

static void fh_vbus_init(Object *obj)
{
    DeviceState *dev = DEVICE(obj);
    FhVbusState *s = FH_VBUS(obj);

    qdev_init_gpio_in_named(dev, vb_run, "run", 1);
    qdev_init_gpio_in_named(dev, vb_kick, "kick", 1);
    qdev_init_gpio_out_named(dev, &s->arc_run, "arc-run", 1);
    qdev_init_gpio_out_named(dev, &s->arc_kick, "arc-kick", 1);
    s->boot_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, vb_boot, s);
    s->work_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, vb_work, s);
    /* settable at run time: people come and go */
    object_property_add_str(obj, "hd-boxes", vb_get_boxes, vb_set_boxes);
    object_property_add_uint32_ptr(obj, "hd-luma", &s->hd_luma,
                                   OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "hd-detects", &s->hd_detects,
                                   OBJ_PROP_FLAG_READ);
}

static void fh_vbus_realize(DeviceState *dev, Error **errp)
{
    FhVbusState *s = FH_VBUS(dev);

    if (s->out_wav) {
        s->wav = fopen(s->out_wav, "w+b");
        if (!s->wav) {
            error_setg_errno(errp, errno, "fh-vbus: cannot open %s",
                             s->out_wav);
            return;
        }
        fh_wav_header(s->wav, 0, 0);
    }
}

static void fh_vbus_finalize(Object *obj)
{
    FhVbusState *s = FH_VBUS(obj);

    timer_free(s->boot_timer);
    timer_free(s->work_timer);
    if (s->wav) {
        fclose(s->wav);
    }
    g_free(s->hd_boxes);
}

static int fh_vbus_post_load(void *opaque, int version_id)
{
    FhVbusState *s = opaque;
    uint32_t i;

    if (s->ntx > VB_TXQ) {
        return -EINVAL;
    }
    for (i = 0; i < s->ntx; i++) {
        if (s->tx[i].len > VB_MSG_MAX || s->tx[i].sent > s->tx[i].len) {
            return -EINVAL;
        }
    }
    for (i = 0; i < VB_CHANS; i++) {
        if (s->chan[i].service >= ARRAY_SIZE(vb_names) ||
            s->chan[i].have > VB_MSG_MAX) {
            return -EINVAL;
        }
    }
    for (i = 0; i < 2; i++) {
        VbCodec *c = &s->ac[i];
        uint32_t size = i ? AC_PERIODS * c->period : AC_PERIODS;

        if (c->state > AC_PAUSED || (c->state >= AC_READY &&
            (!c->rate || c->rate > 48000 || !c->period || (c->period & 1) ||
             c->period > AC_PERIOD_MAX || c->rd >= size ||
             c->have > size))) {
            return -EINVAL;
        }
    }
    for (i = 0; i < AC_CALLS; i++) {
        if (s->call[i].chan >= VB_CHANS || s->call[i].dir > 1 ||
            s->call[i].len > AC_PERIOD_MAX ||
            s->call[i].done > s->call[i].len) {
            return -EINVAL;
        }
    }
    if (s->ntx + ac_waiting(s) > VB_TXQ) {
        return -EINVAL;
    }
    return 0;
}

static const VMStateDescription vmstate_vb_chan = {
    .name = "fh-vbus/chan",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8(service, VbChan),
        VMSTATE_UINT32(have, VbChan),
        VMSTATE_UINT8_ARRAY(msg, VbChan, VB_MSG_MAX),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_vb_codec = {
    .name = "fh-vbus/codec",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(state, VbCodec),
        VMSTATE_UINT32(rate, VbCodec),
        VMSTATE_UINT32(period, VbCodec),
        VMSTATE_INT64(due, VbCodec),
        VMSTATE_UINT32(rd, VbCodec),
        VMSTATE_UINT32(have, VbCodec),
        VMSTATE_UINT64_ARRAY(pts, VbCodec, AC_PERIODS),
        VMSTATE_UINT8_ARRAY(ring, VbCodec, AC_PERIODS * AC_PERIOD_MAX),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_vb_call = {
    .name = "fh-vbus/call",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8(chan, VbCall),
        VMSTATE_UINT8(dir, VbCall),
        VMSTATE_BOOL(frame, VbCall),
        VMSTATE_UINT32(cookie, VbCall),
        VMSTATE_UINT32(len, VbCall),
        VMSTATE_UINT32(addr, VbCall),
        VMSTATE_UINT32(done, VbCall),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_vb_tx = {
    .name = "fh-vbus/tx",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_INT64(due, VbTx),
        VMSTATE_UINT8(chan, VbTx),
        VMSTATE_UINT32(len, VbTx),
        VMSTATE_UINT32(sent, VbTx),
        VMSTATE_UINT8_ARRAY(data, VbTx, VB_MSG_MAX),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_vb_image = {
    .name = "fh-vbus/image",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(live, VbImage),
        VMSTATE_UINT16(w, VbImage),
        VMSTATE_UINT16(h, VbImage),
        VMSTATE_UINT32(addr, VbImage),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_vb_detector = {
    .name = "fh-vbus/detector",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(live, VbDetector),
        VMSTATE_UINT32(models, VbDetector),
        VMSTATE_UINT32_ARRAY(id, VbDetector, 5),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_fh_vbus = {
    .name = TYPE_FH_VBUS,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = fh_vbus_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(started, FhVbusState),
        VMSTATE_BOOL(passed, FhVbusState),
        VMSTATE_BOOL(running, FhVbusState),
        VMSTATE_BOOL(booted, FhVbusState),
        VMSTATE_UINT32(out, FhVbusState),
        VMSTATE_UINT32(in, FhVbusState),
        VMSTATE_UINT32(nr, FhVbusState),
        VMSTATE_STRUCT_ARRAY(chan, FhVbusState, VB_CHANS, 1, vmstate_vb_chan,
                             VbChan),
        VMSTATE_STRUCT_ARRAY(tx, FhVbusState, VB_TXQ, 1, vmstate_vb_tx, VbTx),
        VMSTATE_UINT32(ntx, FhVbusState),
        VMSTATE_STRUCT_ARRAY(ac, FhVbusState, 2, 1, vmstate_vb_codec,
                             VbCodec),
        VMSTATE_STRUCT_ARRAY(call, FhVbusState, AC_CALLS, 1, vmstate_vb_call,
                             VbCall),
        VMSTATE_BOOL(ac_native, FhVbusState),
        VMSTATE_UINT32(ac_users, FhVbusState),
        VMSTATE_UINT64(ac_n, FhVbusState),
        VMSTATE_UINT32(wav_rate, FhVbusState),
        VMSTATE_UINT32(wav_bytes, FhVbusState),
        VMSTATE_STRUCT_ARRAY(img, FhVbusState, VB_IMAGES, 1,
                             vmstate_vb_image, VbImage),
        VMSTATE_STRUCT_ARRAY(hd, FhVbusState, VB_DETECTORS, 1,
                             vmstate_vb_detector, VbDetector),
        VMSTATE_TIMER_PTR(boot_timer, FhVbusState),
        VMSTATE_TIMER_PTR(work_timer, FhVbusState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property fh_vbus_props[] = {
    DEFINE_PROP_UINT32("tone", FhVbusState, tone, 1000),
    DEFINE_PROP_STRING("out-wav", FhVbusState, out_wav),
};

static void fh_vbus_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, fh_vbus_reset);
    dc->vmsd = &vmstate_fh_vbus;
    dc->realize = fh_vbus_realize;
    device_class_set_props(dc, fh_vbus_props);
}

static const TypeInfo fh_vbus_info = {
    .name = TYPE_FH_VBUS,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(FhVbusState),
    .instance_init = fh_vbus_init,
    .instance_finalize = fh_vbus_finalize,
    .class_init = fh_vbus_class_init,
};

static void fh_vbus_register_types(void)
{
    type_register_static(&fh_vbus_info);
}

type_init(fh_vbus_register_types)
