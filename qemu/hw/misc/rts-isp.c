/*
 * Realtek RTS3903 camera ISP (0x18040000), at the mailbox of its 8051.
 *
 * An 8051 runs the sensor, AE / AWB and the picture tuning from a firmware
 * the kernel loads (isp.fw); the host only sends it commands and hands it
 * frame buffers.  The model answers the commands itself and never executes
 * the firmware:
 *
 *   0x0040 CMD0     code << 16 | index << 8 | length; the write starts it
 *   0x0044 CMD1     param << 16 | address
 *   0x0048 STATUS   bit 31 busy, bit 30 failed, 23:16 the error
 *   0x1000 / 0x1100 data to the MCU (64 bytes), from it (192)
 *   0x0400 / 0x0404 the firmware's address; the MCU's lock
 *   0x0500 / 0x0504 interrupt enables, MCU and ISP; 0x0508 / 0x050c flags,
 *                   write 1 to clear
 *
 *   0x0100 + 16 i + 4 n   luma address of stream i's buffer n
 *   0x0180 + 16 i + 4 n   its chroma
 *   0x0260 buffers a stream (a nibble each)
 *   0x0264 stream enables (bits 8-11), resets (bits 0-3, self-clearing)
 *   0x02a4 + 4 i          a nibble a buffer: bit 3 done, bit 2 an error;
 *                         writing 1s clears them and hands the buffer over
 *   0x02c0 + 4 i          the buffer being filled
 *   0x02f0                8-byte frame headers, the time stamp at +4
 *
 * Bit 7 of a command's code is its direction.  Of the tuning commands the
 * get is the set with that bit on, so a set is kept and its get returns
 * it: the settings are there, the picture does not follow them.  The
 * descriptors (four NV12 streams, the control bitmaps) are the model's own,
 * as the firmware builds its in code.  Motion detection never fires and
 * the ISP's own OSD (0x80x) draws nothing; the cameras draw with OSD2.
 *
 * The pictures are of hisi-scene.  AE and AWB are the MCU's, over a private
 * I2C bus the host does not see, so they are modelled by what they do: the
 * exposure closes on its target a part of the way each frame within the
 * sensor's range, and the light's tint is balanced out.  The name the MCU
 * reports for the sensor is the "sensor" property, in capitals.
 *
 * Contract: the vendor kernel's drivers/media/platform/rts_camera
 * (rts_camera_soc.c, rts_camera_soc_regs.h), GPL.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include <math.h>
#include "qemu/cutils.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "hw/misc/hisi-scene.h"
#include "system/address-spaces.h"
#include "system/dma.h"

#define TYPE_RTS_ISP "rts-isp"
OBJECT_DECLARE_SIMPLE_TYPE(RtsIspState, RTS_ISP)

#define ISP_SIZE        0x10000
#define ISP_REGS        0x1200
#define ISP_STREAMS     4
#define ISP_SLOTS       2       /* that the driver uses, of 4 */

#define R_CMD0          0x0040
#define R_CMD1          0x0044
#define R_STATUS        0x0048
#define   STATUS_BUSY   (1u << 31)
#define   STATUS_FAIL   (1u << 30)
#define R_LUMA          0x0100
#define R_CHROMA        0x0180
#define R_COUNT         0x0260
#define R_CONTROL       0x0264
#define   CONTROL_RESET 0x7f
#define R_FRAME_STATUS  0x02a4
#define R_FRAME_INDEX   0x02c0
#define R_HEADERS       0x02f0
#define R_LOCK          0x0404
#define   LOCK_REQUEST  0x1
#define   LOCK_DONE     0x2
#define   LOCK_RELEASE  0x4
#define R_MCU_EN        0x0500
#define R_ISP_EN        0x0504
#define R_MCU_FLAG      0x0508
#define   MCU_CMD_DONE  0x1
#define R_ISP_FLAG      0x050c
#define R_TO_MCU        0x1000
#define   TO_MCU_LEN    0x40
#define R_FROM_MCU      0x1100
#define   FROM_MCU_LEN  0xc0

/*
 * A command or the firmware's start: the driver arms its completion after
 * the write that starts either, and clears the flags in between.
 */
#define MCU_CMD_NS      (100 * SCALE_US)
#define MCU_BOOT_NS     (20 * SCALE_MS)

#define ISP_LINES       750         /* a 720p sensor's frame */
#define ISP_MAX_GAIN    64.0
#define ISP_TARGET      45000.0     /* white's level AE settles at */

typedef struct RtsIspSetting {
    uint8_t len;
    uint8_t data[TO_MCU_LEN];
} RtsIspSetting;

typedef struct RtsIspStream {
    bool on;
    bool paused;
    uint8_t armed;          /* buffers handed over, a bit each */
    uint8_t next;
    uint16_t w, h;
    int64_t interval;       /* ns; 0 = the sensor's */
    int64_t due;
    uint8_t *pic;           /* the scene as last painted, NV12 */
    size_t pic_len;
    uint32_t pic_gen;
    double pic_level;
} RtsIspStream;

struct RtsIspState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *mcu;
    QEMUTimer *frame;
    uint32_t regs[ISP_REGS / 4];
    bool running;           /* the MCU */
    bool booting;
    RtsIspStream stream[ISP_STREAMS];
    int64_t interval;       /* the sensor's, ns */
    uint32_t frames;
    double exposure;        /* rows x gain */
    GHashTable *settings;
    HisiSceneState *scene;
    char *sensor;
    uint32_t width;
    uint32_t height;
};

static void rts_isp_update_irq(RtsIspState *s)
{
    qemu_set_irq(s->irq, (s->regs[R_MCU_FLAG / 4] & s->regs[R_MCU_EN / 4]) ||
                         (s->regs[R_ISP_FLAG / 4] & s->regs[R_ISP_EN / 4]));
}

/* --- pictures ----------------------------------------------------------- */

/* AE and AWB: what the firmware's loops settle on, and how they get there */
static double rts_isp_expose(RtsIspState *s)
{
    double tint[3], gain[3], light, want, level;
    int c;

    hisi_scene_frame_begin(s->scene);
    light = hisi_scene_light(s->scene, tint);
    want = light > 0 ? ISP_TARGET / light : ISP_LINES * ISP_MAX_GAIN;
    want = MIN(MAX(want, 1.0), ISP_LINES * ISP_MAX_GAIN);
    if (fabs(want - s->exposure) < want / 200) {
        s->exposure = want;
    } else {
        s->exposure += (want - s->exposure) / 4;
    }
    for (c = 0; c < 3; c++) {
        gain[c] = tint[c] > 0 ? tint[1] / tint[c] : 1.0;
    }
    level = light * s->exposure;
    hisi_scene_set_frame_gains(s->scene, level, tint, gain);
    return level;
}

static void rts_isp_render(RtsIspState *s, RtsIspStream *st, double level)
{
    const size_t len = (size_t)st->w * st->h * 3 / 2;
    const uint32_t gen = hisi_scene_generation(s->scene);
    g_autofree uint8_t *vu = NULL;
    const float *grid;
    int x, y;

    if (st->pic_len == len && st->pic_gen == gen && st->pic_level == level) {
        return;
    }
    st->pic = g_realloc(st->pic, len);
    st->pic_len = len;
    st->pic_gen = gen;
    st->pic_level = level;
    grid = hisi_scene_grid(s->scene, st->w, st->h);
    vu = g_malloc(st->w + 2);
    for (y = 0; y < st->h; y++) {
        uint8_t *uv = st->pic + (size_t)st->w * (st->h + y / 2);

        hisi_scene_display_row(s->scene, grid + (size_t)y * st->w * 3, st->w,
                               st->pic + (size_t)y * st->w,
                               y & 1 ? NULL : vu);
        for (x = 0; !(y & 1) && x < st->w; x += 2) {
            uv[x] = vu[x + 1];
            uv[x + 1] = vu[x];
        }
    }
}

/* The frame number across the top, so that a stream can be seen to run */
static void rts_isp_count(RtsIspState *s, RtsIspStream *st)
{
    const int rows = st->h / 24, sq = MAX(st->w / 16, 1);
    int x, y;

    for (y = 0; y < rows; y++) {
        for (x = 0; x < st->w; x++) {
            st->pic[(size_t)y * st->w + x] =
                s->frames >> (15 - MIN(x / sq, 15)) & 1 ? 235 : 16;
        }
        if (!(y & 1)) {
            memset(st->pic + (size_t)st->w * (st->h + y / 2), 128, st->w);
        }
    }
}

static void rts_isp_stream_frame(RtsIspState *s, int i, double level)
{
    RtsIspStream *st = &s->stream[i];
    const int count = MIN(MAX(extract32(s->regs[R_COUNT / 4], 4 * i, 4), 1),
                          ISP_SLOTS);
    const size_t luma = (size_t)st->w * st->h;
    int slot = st->next % count;
    uint32_t pts = qemu_clock_get_us(QEMU_CLOCK_VIRTUAL);
    hwaddr hdr = s->regs[R_HEADERS / 4];

    if (!(st->armed & 1 << slot)) {
        return;         /* no buffer: the frame is lost */
    }
    if (s->scene) {
        rts_isp_render(s, st, level);
    } else if (st->pic_len != luma * 3 / 2) {
        st->pic_len = luma * 3 / 2;
        st->pic = g_realloc(st->pic, st->pic_len);
        memset(st->pic, 128, st->pic_len);
    }
    rts_isp_count(s, st);
    dma_memory_write(&address_space_memory,
                     s->regs[(R_LUMA + 16 * i + 4 * slot) / 4],
                     st->pic, luma, MEMTXATTRS_UNSPECIFIED);
    dma_memory_write(&address_space_memory,
                     s->regs[(R_CHROMA + 16 * i + 4 * slot) / 4],
                     st->pic + luma, luma / 2, MEMTXATTRS_UNSPECIFIED);
    if (hdr) {
        stl_le_dma(&address_space_memory, hdr + (i * 4 + slot) * 8 + 4, pts,
                   MEMTXATTRS_UNSPECIFIED);
    }
    st->armed &= ~(1 << slot);
    st->next = (slot + 1) % count;
    s->regs[(R_FRAME_INDEX + 4 * i) / 4] = st->next;
    s->regs[(R_FRAME_STATUS + 4 * i) / 4] |= 8u << (4 * slot);
    s->regs[R_ISP_FLAG / 4] |= 8u << (4 * i);
}

static bool rts_isp_streaming(RtsIspState *s, int i)
{
    return s->running && s->stream[i].on && !s->stream[i].paused &&
           (s->regs[R_CONTROL / 4] & 1u << (8 + i));
}

static void rts_isp_schedule(RtsIspState *s)
{
    int i;

    for (i = 0; i < ISP_STREAMS; i++) {
        if (rts_isp_streaming(s, i)) {
            if (!timer_pending(s->frame)) {
                timer_mod(s->frame, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                                    s->interval);
            }
            return;
        }
    }
    timer_del(s->frame);
}

static void rts_isp_frame(void *opaque)
{
    RtsIspState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    double level = s->scene ? rts_isp_expose(s) : 0;
    int i;

    for (i = 0; i < ISP_STREAMS; i++) {
        RtsIspStream *st = &s->stream[i];

        /* a stream slower than the sensor skips frames */
        if (rts_isp_streaming(s, i) && now + s->interval / 2 >= st->due) {
            st->due = MAX(st->due + st->interval, now);
            rts_isp_stream_frame(s, i, level);
        }
    }
    s->frames++;
    rts_isp_update_irq(s);
    rts_isp_schedule(s);
}

/* --- commands ----------------------------------------------------------- */

/* A UVC-style control: unit 3 (processing), 4 (camera) or 5 (Realtek's) */
static void rts_isp_control_get(int query, uint8_t *out, int len)
{
    static const uint8_t answer[] = {
        [0x1] = 50, [0x2] = 0, [0x3] = 100, [0x4] = 1, [0x5] = 2,
        [0x6] = 3, [0x7] = 50,
    };

    if (len && query < ARRAY_SIZE(answer)) {
        out[0] = answer[query];
    }
}

static bool rts_isp_get(RtsIspState *s, uint32_t code, uint32_t index,
                        uint32_t addr, uint8_t *out, int len)
{
    static const uint8_t fps[] = { 30, 25, 20, 15, 10, 5 };
    uint32_t key = (code & ~0x80u) << 16 | (index & 0xff) << 8 | (addr & 0xff);
    RtsIspSetting *set;
    int i;

    switch (code) {
    case 0x181:                                 /* the device */
        memcpy(out, (uint8_t[]) { 8, 1, 3, 0, 1, 0, ISP_STREAMS,
                                  ARRAY_SIZE(fps) }, 8);
        return true;
    case 0x182:                                 /* frame intervals, 100 ns */
        for (i = 0; i * 4 < len && addr / 4 + i < ARRAY_SIZE(fps); i++) {
            stl_le_p(out + 4 * i, 10000000 / fps[addr / 4 + i]);
        }
        return true;
    case 0x183:                                 /* a stream's format: NV12 */
        memcpy(out, (uint8_t[]) { 7, 2, 1 }, 3);
        stw_le_p(out + 3, s->width);
        stw_le_p(out + 5, s->height);
        return index < ISP_STREAMS;
    case 0x184:                                 /* the units' controls */
    case 0x185:
        memcpy(out, (uint8_t[]) { 6, code == 0x184 ? 3 : 4, 3,
                                  0xff, 0xff, 0xff }, 6);
        return true;
    case 0x186:
        memcpy(out, (uint8_t[]) { 7, 5, 4, 0xff, 0xff, 0xff, 0xff }, 7);
        return true;
    case 0x187:                                 /* clock source 0, no SSC */
        memcpy(out, (uint8_t[]) { 3, 6, 0 }, 3);
        return true;
    case 0x188:                                 /* the firmware's version */
        out[0] = 0x20;
        return true;
    case 0x18a:                                 /* the commands' version */
        out[0] = 1;
        out[1] = 0x20;
        return true;
    case 0x18c:
    case 0x18e:                                 /* the sensor's name */
        if (!len) {
            return false;
        }
        if (s->sensor && strcmp(s->sensor, "none")) {
            g_autofree char *name = g_ascii_strup(s->sensor, -1);

            pstrcpy((char *)out, MIN(len, 32), name);
        }
        return true;
    case 0x681:
        stw_le_p(out, s->width);
        stw_le_p(out + 2, s->height);
        out[4] = 1;
        return true;
    }

    if (code >> 8 >= 3 && code >> 8 <= 5 && (code & 0xff) != 0x81) {
        rts_isp_control_get(code & 0x7f, out, len);
        return true;
    }
    set = g_hash_table_lookup(s->settings, GUINT_TO_POINTER(key));
    if (set) {
        memcpy(out, set->data, MIN(len, set->len));
    } else if (code >> 8 >= 3 && code >> 8 <= 5) {
        rts_isp_control_get(1, out, len);
    } else {
        qemu_log_mask(LOG_UNIMP, "rts-isp: get 0x%03x index %u addr 0x%x: "
                      "%d zero bytes\n", code, index, addr, len);
    }
    return true;
}

static bool rts_isp_set(RtsIspState *s, uint32_t code, uint32_t index,
                        uint32_t param, uint32_t addr, int len)
{
    uint32_t key = code << 16 | (index & 0xff) << 8 | (addr & 0xff);
    RtsIspStream *st = &s->stream[index % ISP_STREAMS];
    RtsIspSetting *set;
    uint32_t v = param << 16 | addr;
    int i;

    switch (code) {
    case 0x201:         /* the sensor's interval: the driver sends index 0 */
        if (v < 10000000 / 120 || v > 100000000) {
            return false;
        }
        s->interval = (int64_t)v * 100;
        for (i = 0; i < ISP_STREAMS; i++) {
            s->stream[i].interval = s->interval;
        }
        return true;
    case 0x202:                                 /* start */
        if (index >= ISP_STREAMS || !param || !addr || param > 4096 ||
            addr > 4096 || (param & 1) || (addr & 1)) {
            return false;
        }
        st->w = param;
        st->h = addr;
        st->on = true;
        st->paused = false;
        st->due = 0;
        rts_isp_schedule(s);
        return true;
    case 0x203:
    case 0x205:
    case 0x206:
        if (index >= ISP_STREAMS) {
            return false;
        }
        if (code == 0x203) {
            st->on = false;
            st->armed = 0;      /* the driver frees its buffers now */
        }
        st->paused = code == 0x205;
        rts_isp_schedule(s);
        return true;
    }

    set = g_new0(RtsIspSetting, 1);
    set->len = MIN(len, TO_MCU_LEN);
    for (i = 0; i < set->len; i++) {
        set->data[i] = s->regs[(R_TO_MCU + i) / 4] >> (8 * (i % 4));
    }
    g_hash_table_replace(s->settings, GUINT_TO_POINTER(key), set);
    return true;
}

static void rts_isp_command(RtsIspState *s)
{
    uint32_t cmd = s->regs[R_CMD0 / 4], arg = s->regs[R_CMD1 / 4];
    uint32_t code = cmd >> 16, index = extract32(cmd, 8, 8);
    int len = cmd & 0xff, i;
    uint8_t out[FROM_MCU_LEN] = { 0 };
    bool ok;

    if (code & 0x80) {
        len = MIN(len, FROM_MCU_LEN);
        ok = rts_isp_get(s, code, index, arg & 0xffff, out, len);
        for (i = 0; i < FROM_MCU_LEN / 4; i++) {
            s->regs[R_FROM_MCU / 4 + i] = ldl_le_p(out + 4 * i);
        }
    } else {
        ok = rts_isp_set(s, code, index, arg >> 16, arg & 0xffff, len);
    }
    if (!ok) {
        qemu_log_mask(LOG_GUEST_ERROR, "rts-isp: command 0x%08x 0x%08x "
                      "refused\n", cmd, arg);
    }
    s->regs[R_STATUS / 4] = ok ? 0 : STATUS_FAIL | 1u << 16;
}

static void rts_isp_mcu_done(void *opaque)
{
    RtsIspState *s = opaque;

    if (s->booting) {
        s->booting = false;
        s->running = true;
        s->regs[R_STATUS / 4] = 0;
    } else {
        rts_isp_command(s);
    }
    s->regs[R_MCU_FLAG / 4] |= MCU_CMD_DONE;
    rts_isp_update_irq(s);
}

/* --- registers ---------------------------------------------------------- */

static void rts_isp_stop(RtsIspState *s)
{
    int i;

    timer_del(s->mcu);
    timer_del(s->frame);
    s->running = s->booting = false;
    s->regs[R_STATUS / 4] = 0;
    s->interval = NANOSECONDS_PER_SECOND / 15;
    s->exposure = 100;
    for (i = 0; i < ISP_STREAMS; i++) {
        s->stream[i].on = false;
        s->stream[i].armed = 0;
        s->stream[i].interval = s->interval;
    }
    g_hash_table_remove_all(s->settings);
}

static uint64_t rts_isp_read(void *opaque, hwaddr off, unsigned size)
{
    RtsIspState *s = opaque;

    if (off >= ISP_REGS) {
        qemu_log_mask(LOG_UNIMP, "rts-isp: read 0x%" HWADDR_PRIx "\n", off);
        return 0;
    }
    return s->regs[off / 4];
}

static void rts_isp_write(void *opaque, hwaddr off, uint64_t val,
                          unsigned size)
{
    RtsIspState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int i;

    if (off >= ISP_REGS) {
        qemu_log_mask(LOG_UNIMP, "rts-isp: write 0x%" HWADDR_PRIx
                      " = 0x%" PRIx64 "\n", off, val);
        return;
    }
    switch (off) {
    case R_CMD0:
        s->regs[off / 4] = val;
        if (!s->running) {
            qemu_log_mask(LOG_GUEST_ERROR, "rts-isp: command 0x%08x with the "
                          "MCU stopped\n", (uint32_t)val);
        } else if (!(s->regs[R_STATUS / 4] & STATUS_BUSY)) {
            s->regs[R_STATUS / 4] = STATUS_BUSY;
            timer_mod(s->mcu, now + MCU_CMD_NS);
        }
        return;
    case R_STATUS:
    case R_FRAME_INDEX ... R_FRAME_INDEX + 4 * ISP_STREAMS - 1:
    case R_FROM_MCU ... R_FROM_MCU + FROM_MCU_LEN - 1:
        return;
    case R_LOCK:
        if (val & LOCK_REQUEST) {
            rts_isp_stop(s);
            s->regs[off / 4] = LOCK_DONE;
        } else {
            s->regs[off / 4] = val;
            if ((val & LOCK_RELEASE) && !s->running) {
                s->booting = true;
                s->regs[R_STATUS / 4] = STATUS_BUSY;
                timer_mod(s->mcu, now + MCU_BOOT_NS);
            }
        }
        return;
    case R_CONTROL:
        for (i = 0; i < ISP_STREAMS; i++) {
            /*
             * The driver queues its buffers before it resets the stream and
             * has no slot free to do so again: they stay with the hardware.
             */
            if (val & 1u << i) {
                s->stream[i].next = 0;
                s->regs[(R_FRAME_INDEX + 4 * i) / 4] = 0;
            }
        }
        s->regs[off / 4] = val & ~CONTROL_RESET;
        rts_isp_schedule(s);
        return;
    case R_FRAME_STATUS ... R_FRAME_STATUS + 4 * ISP_STREAMS - 1:
        for (i = 0; i < ISP_SLOTS; i++) {
            if (val & 0xcu << (4 * i)) {
                s->stream[(off - R_FRAME_STATUS) / 4].armed |= 1 << i;
            }
        }
        s->regs[off / 4] &= ~val;
        return;
    case R_MCU_FLAG:
    case R_ISP_FLAG:
        s->regs[off / 4] &= ~val;
        break;
    default:
        s->regs[off / 4] = val;
        break;
    }
    rts_isp_update_irq(s);
}

static const MemoryRegionOps rts_isp_ops = {
    .read = rts_isp_read,
    .write = rts_isp_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void rts_isp_reset(DeviceState *dev)
{
    RtsIspState *s = RTS_ISP(dev);
    int i;

    rts_isp_stop(s);
    memset(s->regs, 0, sizeof(s->regs));
    s->frames = 0;
    for (i = 0; i < ISP_STREAMS; i++) {
        s->stream[i].next = 0;
    }
    rts_isp_update_irq(s);
}

static void rts_isp_realize(DeviceState *dev, Error **errp)
{
    RtsIspState *s = RTS_ISP(dev);

    s->settings = g_hash_table_new_full(NULL, NULL, NULL, g_free);
    s->mcu = timer_new_ns(QEMU_CLOCK_VIRTUAL, rts_isp_mcu_done, s);
    s->frame = timer_new_ns(QEMU_CLOCK_VIRTUAL, rts_isp_frame, s);
    memory_region_init_io(&s->iomem, OBJECT(s), &rts_isp_ops, s, TYPE_RTS_ISP,
                          ISP_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(s), &s->irq);
}

static void rts_isp_init(Object *obj)
{
    object_property_add_link(obj, "scene", TYPE_HISI_SCENE,
                             (Object **)&RTS_ISP(obj)->scene,
                             qdev_prop_allow_set_link_before_realize, 0);
}

static const Property rts_isp_props[] = {
    DEFINE_PROP_STRING("sensor", RtsIspState, sensor),
    DEFINE_PROP_UINT32("width", RtsIspState, width, 1280),
    DEFINE_PROP_UINT32("height", RtsIspState, height, 720),
};

static void rts_isp_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = rts_isp_realize;
    dc->desc = "Realtek RTS3903 ISP, at its MCU's mailbox";
    device_class_set_legacy_reset(dc, rts_isp_reset);
    device_class_set_props(dc, rts_isp_props);
}

static const TypeInfo rts_isp_info = {
    .name = TYPE_RTS_ISP,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RtsIspState),
    .instance_init = rts_isp_init,
    .class_init = rts_isp_class_init,
};

static void rts_isp_register(void)
{
    type_register_static(&rts_isp_info);
}

type_init(rts_isp_register)
