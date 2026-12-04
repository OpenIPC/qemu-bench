/*
 * HiSilicon Hi3520 V100 VIU, the video input unit (0x10100000, VIC
 * source 17), as the SDVR611Z firmware's slave driver hi3520_viu.ko uses
 * it.  Register map from the Hi3520 datasheet (6.1), the sequences from
 * the driver (VIU_DRV_*, ViuInterruptRoute, ViuProcPrepFrm).
 *
 * Four BT.656 ports feed sixteen channels; channel n's registers are at
 * 0x1000 * n, port p's channels are 4p..4p+3 and its PORT_CFG is in
 * channel 4p.  The board's four NVP1104 decoders each send four
 * time-multiplexed D1 channels (PORT_CFG [7:6] = 2), PAL here: every
 * channel delivers 704x288 fields, 50 a second, which the driver stores
 * semi-planar 4:2:0 and pairs into 704x576 frames itself (each field
 * lands on alternate lines: the driver doubles the stride and offsets
 * the bottom field by a line).
 *
 * Per channel (offsets from 0x1000 * n):
 *   0x00 PORT_CFG  [0] port enable (channels 4p only)
 *   0x04 CH_CFG    [16:15] / [14:13] chroma lines of a bottom / top
 *                  field (0, 1: every other one, 4:2:0; 2: all, 4:2:2),
 *                  [11] halve the width, [9:8] store (1 semi-planar),
 *                  [7:6] fields captured (0 top, 1 bottom, 2 both)
 *   0x08 CH_CTRL   [0] channel enable, [7:4] cover blocks 3..0 on
 *   0x0c REG_NEWER [0] the next field's registers are ready: they are
 *                  taken at the next field start (of a field cap_sel
 *                  selects) and the bit clears
 *   0x14 CAP_SIZE  [23:12] lines per field, [11:0] pixels
 *   0x24 LINE_OFFSET  luma stride / 16 [31:20], chroma [19:10]
 *   0x28 / 0x2c    luma / chroma (Cr, Cb pairs) address
 *   0x38 INT_EN    0x3c INT_STATUS (raw & enable; write 1 to clear)
 *   0x40 RAW_INT   [6] field start, [5] registers taken, [0] field stored
 *   0x44 (ch 0)    INT_INDICATOR: bit n, channel n interrupts
 *   0x48 (ch 0)    the same from the raw status
 *   0x4c STATUS    [19:8] lines seen in the field - 1, [6] bottom field
 *                  starting, [5] idle (nothing taken this field),
 *                  [0] field stored
 *   0x50 LUM_ADDER the luma sum of the last field
 *   0x5c.. / 0x6c.. / 0x7c.. cover block n start, size (y in field
 *                  lines, [23:12]; x [11:0]) and colour (Y Cb Cr)
 * The driver enables only the field-start interrupt (and errors, which
 * never happen here) and does all its work there: it reads the starting
 * field's parity, programs the opposite field's buffer and sets
 * REG_NEWER.  A channel is enabled before any buffer exists; its first
 * buffer is programmed from its first field-start interrupt.
 *
 * Model: one field clock for all channels (the decoders share a crystal),
 * 20 ms (PAL: 288-line fields) or 1001/60 ms, which waits while the
 * driver has not taken the last field start (an emulated CPU too slow
 * for 50 fields a second gets fewer, never a frame with a field
 * missing).  At each field start, for
 * every enabled channel: the field taken at the last start is written
 * out (RAW [0], STATUS [0]), the parity flips, registers waiting in
 * REG_NEWER are taken if cap_sel selects the new field (RAW [5]), and
 * RAW [6] rises; the interrupt is any channel's INT_STATUS.
 *
 * The picture: each channel shows a test card that identifies it and
 * moves, drawn as a frame and sampled by the field's parity, so the two
 * fields of a frame agree: 75% colour bars, the channel number (1..16)
 * in a black box at the top left, a white square sliding along the
 * bottom quarter (one step a frame) and the frame count as sixteen
 * squares along the top right (bit 15 first; white = 1).  Cover blocks
 * are painted over it.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "hw/irq.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include "system/address-spaces.h"
#include "system/dma.h"

#define TYPE_HISI_VIU_V100 "hisi-viu-v100"
OBJECT_DECLARE_SIMPLE_TYPE(HisiViuV100State, HISI_VIU_V100)

#define VIU_NCH             16
#define VIU_SIZE            0x10000
#define VIU_NREGS           (VIU_SIZE / 4)
#define VIU_MAX_W           1024
#define VIU_MAX_LINES       320         /* per field */

#define PORT_CFG            0x00
#define CH_CFG              0x04
#define CH_CTRL             0x08
#define REG_NEWER           0x0c
#define CAP_SIZE            0x14
#define Y_STORESIZE         0x18
#define U_STORESIZE         0x1c
#define V_STORESIZE         0x20
#define LINE_OFFSET         0x24
#define YBASE               0x28
#define UBASE               0x2c
#define INT_EN              0x38
#define INT_STATUS          0x3c
#define RAW_INT             0x40
#define INT_INDICATOR       0x44
#define RAW_INDICATOR       0x48
#define STATUS              0x4c
#define LUM_ADDER           0x50
#define BLOCK_START         0x5c
#define BLOCK_SIZE          0x6c
#define BLOCK_COLOR         0x7c
#define PRIO_CFG            0xf8

#define INT_CC              (1u << 0)
#define INT_REG_UPDATE      (1u << 5)
#define INT_FIELD_START     (1u << 6)
#define INT_ALL             0x1ffu

#define ST_DONE             (1u << 0)
#define ST_SNOOZE           (1u << 5)
#define ST_BOTTOM           (1u << 6)

#define PAL_FIELD_NS        20000000
#define NTSC_FIELD_NS       16683333
/*
 * The field clock waits for the driver: a field start it has not taken
 * yet (a slow emulated CPU) holds the next one back, retried this often,
 * at most VIU_WAIT_MAX_NS in all
 */
#define VIU_WAIT_NS         1000000
#define VIU_WAIT_MAX_NS     200000000

/* what a channel took at a field start, to write out at the next */
typedef struct ViuField {
    bool valid;
    bool bottom;
    uint32_t cfg, ctrl, size, offset, y, c;
} ViuField;

struct HisiViuV100State {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *field_timer;

    uint32_t regs[VIU_NREGS];
    uint32_t raw[VIU_NCH];
    uint32_t status[VIU_NCH];
    uint32_t fields;                /* field starts so far */
    int64_t waited;                 /* ns the current field start waited */
    ViuField taken[VIU_NCH];

    /*
     * each channel's test card at the last size, YUV per pixel (not
     * migrated: rebuilt on demand)
     */
    uint8_t *card[VIU_NCH];
    uint32_t card_w[VIU_NCH], card_h[VIU_NCH];
};

static inline uint32_t *creg(HisiViuV100State *s, int n, hwaddr off)
{
    return &s->regs[(0x1000 * n + off) / 4];
}

static bool ch_on(HisiViuV100State *s, int n)
{
    return (*creg(s, n, CH_CTRL) & 1) && (*creg(s, n & ~3, PORT_CFG) & 1);
}

static uint32_t viu_int_status(HisiViuV100State *s, int n)
{
    return s->raw[n] & *creg(s, n, INT_EN) & INT_ALL;
}

static uint32_t viu_indicator(HisiViuV100State *s, bool raw)
{
    uint32_t ind = 0;

    for (int n = 0; n < VIU_NCH; n++) {
        if (raw ? s->raw[n] : viu_int_status(s, n)) {
            ind |= 1u << n;
        }
    }
    return ind;
}

static void viu_update_irq(HisiViuV100State *s)
{
    qemu_set_irq(s->irq, viu_indicator(s, false) != 0);
}

/* the field clock: PAL unless the channels capture NTSC-sized fields */
static int64_t viu_field_ns(HisiViuV100State *s)
{
    for (int n = 0; n < VIU_NCH; n++) {
        if (ch_on(s, n)) {
            uint32_t lines = (*creg(s, n, CAP_SIZE) >> 12) & 0xfff;

            return lines && lines <= 248 ? NTSC_FIELD_NS : PAL_FIELD_NS;
        }
    }
    return PAL_FIELD_NS;
}

/* the test card */

/* 75% bars, BT.601 limited range: Y, Cb, Cr */
static const uint8_t bars[8][3] = {
    { 180, 128, 128 }, { 162, 44, 142 }, { 131, 156, 44 }, { 112, 72, 58 },
    { 84, 184, 198 }, { 65, 100, 212 }, { 35, 212, 114 }, { 16, 128, 128 },
};

/* 5x7 digits, a row a byte, bit 4 the leftmost pixel */
static const uint8_t digits[10][7] = {
    { 0x0e, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0e },
    { 0x04, 0x0c, 0x04, 0x04, 0x04, 0x04, 0x0e },
    { 0x0e, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1f },
    { 0x1f, 0x02, 0x04, 0x02, 0x01, 0x11, 0x0e },
    { 0x02, 0x06, 0x0a, 0x12, 0x1f, 0x02, 0x02 },
    { 0x1f, 0x10, 0x1e, 0x01, 0x01, 0x11, 0x0e },
    { 0x06, 0x08, 0x10, 0x1e, 0x11, 0x11, 0x0e },
    { 0x1f, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08 },
    { 0x0e, 0x11, 0x11, 0x0e, 0x11, 0x11, 0x0e },
    { 0x0e, 0x11, 0x11, 0x0f, 0x01, 0x02, 0x0c },
};

static inline void card_set(uint8_t *p, uint8_t y, uint8_t cb, uint8_t cr)
{
    p[0] = y;
    p[1] = cb;
    p[2] = cr;
}

/* channel n's card, w x h frame pixels (Y, Cb, Cr each) */
static const uint8_t *viu_card(HisiViuV100State *s, int n, int w, int h)
{
    int scale = MAX(2, h / 96), box_w = 13 * scale, box_h = 9 * scale;
    char num[3];
    uint8_t *card;

    if (s->card[n] && s->card_w[n] == w && s->card_h[n] == h) {
        return s->card[n];
    }
    g_free(s->card[n]);
    card = s->card[n] = g_malloc((size_t)w * h * 3);
    s->card_w[n] = w;
    s->card_h[n] = h;
    for (int y = 0; y < h; y++) {
        for (int x = 0; x < w; x++) {
            const uint8_t *b = bars[x * 8 / w];

            card_set(card + ((size_t)y * w + x) * 3, b[0], b[1], b[2]);
        }
    }
    snprintf(num, sizeof(num), "%d", n + 1);
    for (int y = 0; y < box_h && y < h; y++) {
        for (int x = 0; x < box_w && x < w; x++) {
            int gx = x / scale - 1, gy = y / scale - 1;
            int d = gx / 6, col = gx % 6;
            bool on = gy >= 0 && gy < 7 && gx >= 0 && d < (int)strlen(num) &&
                      col < 5 &&
                      (digits[num[d] - '0'][gy] >> (4 - col)) & 1;

            card_set(card + ((size_t)y * w + x) * 3, on ? 235 : 16, 128, 128);
        }
    }
    return card;
}

/* the moving parts of frame f at frame row y: luma per pixel, in place */
static void viu_overlay(int w, int h, uint32_t f, int y, uint8_t *yuv)
{
    int sq = MAX(8, h / 12), top = h * 3 / 4;
    int range = MAX(1, w - sq), pos = f % (2 * range);
    int sx = pos < range ? pos : 2 * range - pos;
    int bit = MAX(4, w / 64);

    if (y >= top && y < top + sq) {
        for (int x = sx; x < sx + sq && x < w; x++) {
            card_set(yuv + (size_t)x * 3, 235, 128, 128);
        }
    }
    if (y < bit) {
        for (int i = 0; i < 16; i++) {
            int x0 = w - (16 - i) * bit;
            bool one = (f >> (15 - i)) & 1;

            for (int x = MAX(x0, 0); x < x0 + bit - 1 && x < w; x++) {
                card_set(yuv + (size_t)x * 3, one ? 235 : 16, 128, 128);
            }
        }
    }
}

/* the cover blocks the field was taken with, on field line l */
static void viu_blocks(HisiViuV100State *s, int n, const ViuField *t, int l,
                       int w, uint8_t *yuv)
{
    for (int b = 3; b >= 0; b--) {          /* block 0 on top */
        uint32_t st = *creg(s, n, BLOCK_START + 4 * b);
        uint32_t sz = *creg(s, n, BLOCK_SIZE + 4 * b);
        uint32_t col = *creg(s, n, BLOCK_COLOR + 4 * b);
        int bx = st & 0xfff, by = (st >> 12) & 0xfff;
        int bw = sz & 0xfff, bh = (sz >> 12) & 0xfff;

        if (!(t->ctrl & (1u << (4 + b))) || l < by || l >= by + bh) {
            continue;
        }
        for (int x = bx; x < bx + bw && x < w; x++) {
            card_set(yuv + (size_t)x * 3, col >> 16, col >> 8, col);
        }
    }
}

/* write out a field channel n took: its lines of the test card */
static void viu_store(HisiViuV100State *s, int n, const ViuField *t)
{
    int half = (t->cfg >> 11) & 1;          /* every other input pixel */
    int win = MIN(t->size & 0xfff, VIU_MAX_W), w = win >> half;
    int lines = MIN((t->size >> 12) & 0xfff, VIU_MAX_LINES);
    uint32_t ys = (t->offset >> 20) << 4, cs = ((t->offset >> 10) & 0x3ff) << 4;
    uint32_t sel = t->bottom ? (t->cfg >> 15) & 3 : (t->cfg >> 13) & 3;
    uint32_t frame = s->fields / 2;
    const uint8_t *card;
    uint8_t *yuv, *row;
    uint64_t sum = 0;

    if (((t->cfg >> 8) & 3) != 1) {
        qemu_log_mask(LOG_UNIMP, "hisi-viu-v100: channel %d store method "
                      "%u not modelled\n", n, (t->cfg >> 8) & 3);
        return;
    }
    if (w < 2 || !lines || !t->y) {
        return;
    }
    card = viu_card(s, n, win, 2 * lines);
    yuv = g_malloc((size_t)win * 3);
    row = g_malloc(w);
    for (int l = 0; l < lines; l++) {
        int fy = 2 * l + t->bottom;         /* the frame row */
        bool chroma = sel == 2 || (l & 1) == 0;

        memcpy(yuv, card + (size_t)fy * win * 3, (size_t)win * 3);
        viu_overlay(win, 2 * lines, frame, fy, yuv);
        viu_blocks(s, n, t, l, win, yuv);
        for (int x = 0; x < w; x++) {
            row[x] = yuv[(x << half) * 3];
            sum += row[x];
        }
        dma_memory_write(&address_space_memory, t->y + (uint64_t)l * ys,
                         row, w, MEMTXATTRS_UNSPECIFIED);
        if (chroma && t->c) {
            int k = sel == 2 ? l : l / 2;

            for (int x = 0; x + 1 < w; x += 2) {
                row[x] = yuv[(x << half) * 3 + 2];      /* Cr first */
                row[x + 1] = yuv[(x << half) * 3 + 1];
            }
            dma_memory_write(&address_space_memory, t->c + (uint64_t)k * cs,
                             row, w & ~1, MEMTXATTRS_UNSPECIFIED);
        }
    }
    g_free(row);
    g_free(yuv);
    *creg(s, n, LUM_ADDER) = sum;
}

/* a channel whose last field start the driver has not taken */
static bool viu_pending(HisiViuV100State *s)
{
    for (int n = 0; n < VIU_NCH; n++) {
        if (ch_on(s, n) && (viu_int_status(s, n) & INT_FIELD_START)) {
            return true;
        }
    }
    return false;
}

static void viu_field(void *opaque)
{
    HisiViuV100State *s = HISI_VIU_V100(opaque);
    bool bottom;

    /*
     * The driver programs each field's buffer from the previous field
     * start; if it has not seen that one yet, a new start would leave a
     * buffer with a field never written, which it hands on as a frame
     */
    if (viu_pending(s) && s->waited < VIU_WAIT_MAX_NS) {
        s->waited += VIU_WAIT_NS;
        timer_mod(s->field_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + VIU_WAIT_NS);
        return;
    }
    s->waited = 0;
    s->fields++;
    bottom = s->fields & 1;
    for (int n = 0; n < VIU_NCH; n++) {
        ViuField *t = &s->taken[n];
        uint32_t cfg = *creg(s, n, CH_CFG), sel = (cfg >> 6) & 3;
        uint32_t lines = (*creg(s, n, CAP_SIZE) >> 12) & 0xfff;

        if (!ch_on(s, n)) {
            t->valid = false;
            continue;
        }
        s->status[n] &= ~(ST_DONE | ST_BOTTOM | ST_SNOOZE | 0xfff00);
        if (t->valid) {
            viu_store(s, n, t);
            t->valid = false;
            s->raw[n] |= INT_CC;
            s->status[n] |= ST_DONE;
        }
        s->status[n] |= (bottom ? ST_BOTTOM : 0) |
                        ((MAX(lines, 1) - 1) & 0xfff) << 8;
        if ((*creg(s, n, REG_NEWER) & 1) &&
            (sel == 2 || sel == (uint32_t)bottom)) {
            *t = (ViuField){
                .valid = true, .bottom = bottom, .cfg = cfg,
                .ctrl = *creg(s, n, CH_CTRL),
                .size = *creg(s, n, CAP_SIZE),
                .offset = *creg(s, n, LINE_OFFSET),
                .y = *creg(s, n, YBASE), .c = *creg(s, n, UBASE),
            };
            *creg(s, n, REG_NEWER) &= ~1u;
            s->raw[n] |= INT_REG_UPDATE;
        } else {
            s->status[n] |= ST_SNOOZE;
        }
        s->raw[n] |= INT_FIELD_START;
    }
    viu_update_irq(s);
    timer_mod(s->field_timer,
              qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + viu_field_ns(s));
}

static uint64_t viu_read(void *opaque, hwaddr addr, unsigned size)
{
    HisiViuV100State *s = HISI_VIU_V100(opaque);
    int n = addr >> 12;
    hwaddr off = addr & 0xffc;

    switch (off) {
    case INT_STATUS:
        return viu_int_status(s, n);
    case RAW_INT:
        return s->raw[n];
    case INT_INDICATOR:
        return n ? 0 : viu_indicator(s, false);
    case RAW_INDICATOR:
        return n ? 0 : viu_indicator(s, true);
    case STATUS:
        return s->status[n];
    }
    return s->regs[(addr & ~3) / 4];
}

static void viu_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    HisiViuV100State *s = HISI_VIU_V100(opaque);
    int n = addr >> 12;
    hwaddr off = addr & 0xffc;

    switch (off) {
    case INT_STATUS:
        s->raw[n] &= ~val;                  /* write 1 to clear */
        viu_update_irq(s);
        return;
    case RAW_INT:
    case INT_INDICATOR:
    case RAW_INDICATOR:
    case STATUS:
    case LUM_ADDER:
        return;
    }
    s->regs[(addr & ~3) / 4] = val;
    if (off == INT_EN) {
        viu_update_irq(s);
    }
}

static const MemoryRegionOps viu_ops = {
    .read = viu_read,
    .write = viu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void viu_reset(DeviceState *dev)
{
    HisiViuV100State *s = HISI_VIU_V100(dev);

    memset(s->regs, 0, sizeof(s->regs));
    for (int n = 0; n < VIU_NCH; n++) {
        *creg(s, n, CH_CFG) = 0x1480;
        *creg(s, n, CAP_SIZE) = 0x1202d0;
        *creg(s, n, Y_STORESIZE) = 0xf00a0;
        *creg(s, n, U_STORESIZE) = 0xf00a0;
        *creg(s, n, V_STORESIZE) = 0xf00a0;
        s->raw[n] = 0;
        s->status[n] = ST_SNOOZE;
        s->taken[n].valid = false;
    }
    *creg(s, 0, PRIO_CFG) = 0x40000;
    s->fields = 0;
    s->waited = 0;
    timer_mod(s->field_timer,
              qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + PAL_FIELD_NS);
    viu_update_irq(s);
}

static void viu_realize(DeviceState *dev, Error **errp)
{
    HisiViuV100State *s = HISI_VIU_V100(dev);

    s->field_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, viu_field, s);
}

static void viu_finalize(Object *obj)
{
    HisiViuV100State *s = HISI_VIU_V100(obj);

    for (int n = 0; n < VIU_NCH; n++) {
        g_free(s->card[n]);
    }
}

static void viu_init(Object *obj)
{
    HisiViuV100State *s = HISI_VIU_V100(obj);

    memory_region_init_io(&s->iomem, obj, &viu_ops, s, TYPE_HISI_VIU_V100,
                          VIU_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static int viu_post_load(void *opaque, int version_id)
{
    viu_update_irq(HISI_VIU_V100(opaque));
    return 0;
}

static const VMStateDescription vmstate_viu_field = {
    .name = TYPE_HISI_VIU_V100 "/field",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(valid, ViuField),
        VMSTATE_BOOL(bottom, ViuField),
        VMSTATE_UINT32(cfg, ViuField),
        VMSTATE_UINT32(ctrl, ViuField),
        VMSTATE_UINT32(size, ViuField),
        VMSTATE_UINT32(offset, ViuField),
        VMSTATE_UINT32(y, ViuField),
        VMSTATE_UINT32(c, ViuField),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_viu = {
    .name = TYPE_HISI_VIU_V100,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = viu_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, HisiViuV100State, VIU_NREGS),
        VMSTATE_UINT32_ARRAY(raw, HisiViuV100State, VIU_NCH),
        VMSTATE_UINT32_ARRAY(status, HisiViuV100State, VIU_NCH),
        VMSTATE_UINT32(fields, HisiViuV100State),
        VMSTATE_INT64(waited, HisiViuV100State),
        VMSTATE_STRUCT_ARRAY(taken, HisiViuV100State, VIU_NCH, 1,
                             vmstate_viu_field, ViuField),
        VMSTATE_TIMER_PTR(field_timer, HisiViuV100State),
        VMSTATE_END_OF_LIST()
    }
};

static void viu_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = viu_realize;
    device_class_set_legacy_reset(dc, viu_reset);
    dc->vmsd = &vmstate_viu;
}

static const TypeInfo viu_types[] = {
    {
        .name           = TYPE_HISI_VIU_V100,
        .parent         = TYPE_SYS_BUS_DEVICE,
        .instance_size  = sizeof(HisiViuV100State),
        .instance_init  = viu_init,
        .instance_finalize = viu_finalize,
        .class_init     = viu_class_init,
    },
};

DEFINE_TYPES(viu_types)
