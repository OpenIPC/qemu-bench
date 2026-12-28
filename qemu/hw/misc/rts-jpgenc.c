/*
 * Realtek RTS3903 JPEG encoder (0x1805e000).
 *
 * It codes an NV12 picture from memory into a whole JPEG file, SOI to EOI:
 *
 *   0x00  bit 0 start, bit 1 reset, bit 2 idle (read only)
 *   0x04  bit 2 restart markers, bit 3 Huffman tables in the header,
 *         bit 8 the source is 4:2:2, 10:9 rotation, bit 11 code 4:2:0 as
 *         4:2:2
 *   0x08  the coded width, height << 16
 *   0x10  restart interval
 *   0x1c  bit 0 writes the quantiser at 0x20, bit 1 enables the port
 *   0x20  30:24 index (zigzag; 64 and up chroma), 21:19 the reciprocal's
 *         shift, 18:8 the reciprocal, 7:0 the value itself
 *   0x30  source stride (low half)
 *   0x34 / 0x38  luma, chroma      0x3c / 0x40  output, its size
 *   0x44  bytes written
 *   0x60 / 0x64  interrupt enable; flags, write 1 to clear: bit 1 the
 *         output is full, bit 2 done
 *   0x100 version
 *
 * The scan is jpeg-enc.c's.  Rotation, restart markers and the rate control
 * at 0x24 are not modelled (logged under -d unimp).  Contract: the vendor
 * kernel's rts_camera_jpgenc.c and the register table in a stock camera's
 * application.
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
#include "system/address-spaces.h"
#include "system/dma.h"
#include "jpeg-enc.h"

#define TYPE_RTS_JPGENC "rts-jpgenc"
OBJECT_DECLARE_SIMPLE_TYPE(RtsJpgencState, RTS_JPGENC)

#define JPG_SIZE        0x2000
#define JPG_REGS        0x104
#define R_CTRL          0x00
#define   CTRL_START    0x1
#define   CTRL_RESET    0x2
#define   CTRL_IDLE     0x4
#define R_CONFIG        0x04
#define   CONFIG_RST    (1u << 2)
#define   CONFIG_DHT    (1u << 3)
#define   CONFIG_422    (1u << 8)
#define   CONFIG_ROTATE (3u << 9)
#define   CONFIG_UP422  (1u << 11)
#define R_DIM           0x08
#define R_QCTRL         0x1c
#define R_QDATA         0x20
#define R_STRIDE        0x30
#define R_LUMA          0x34
#define R_CHROMA        0x38
#define R_OUT           0x3c
#define R_OUT_LEN       0x40
#define R_DONE_LEN      0x44
#define R_INT_EN        0x60
#define R_INT_FLAG      0x64
#define   INT_FULL      0x2
#define   INT_DONE      0x4
#define R_VERSION       0x100

/* 16 pixels a clock at 200 MHz: 0.3 ms for a 720p picture */
#define JPG_NS_PER_MB   80

struct RtsJpgencState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *timer;
    uint32_t regs[JPG_REGS / 4];
    uint8_t quant[128];
    bool busy;
};

static void rts_jpgenc_update_irq(RtsJpgencState *s)
{
    qemu_set_irq(s->irq, s->regs[R_INT_FLAG / 4] & s->regs[R_INT_EN / 4]);
}

/* jpeg_enc_header()'s segments, less the DHTs or with 4:2:2's sampling */
static void rts_jpgenc_header(GByteArray *out, int w, int h,
                              const uint8_t ql[64], const uint8_t qc[64],
                              bool dht, bool is422)
{
    g_autoptr(GByteArray) b = g_byte_array_new();
    guint at = 2;

    jpeg_enc_header(b, w, h, ql, qc);
    g_byte_array_append(out, b->data, 2);
    while (at + 4 <= b->len) {
        guint len = 2 + lduw_be_p(b->data + at + 2);

        if (b->data[at + 1] == 0xc0 && is422) {
            b->data[at + 11] = 0x21;
        }
        if (b->data[at + 1] != 0xc4 || dht) {
            g_byte_array_append(out, b->data + at, len);
        }
        at += len;
    }
}

static bool rts_jpgenc_encode(RtsJpgencState *s)
{
    const uint32_t cfg = s->regs[R_CONFIG / 4];
    const int w = extract32(s->regs[R_DIM / 4], 0, 16);
    const int h = extract32(s->regs[R_DIM / 4], 16, 16);
    const int stride = extract32(s->regs[R_STRIDE / 4], 0, 16) ?: w;
    const bool src422 = cfg & CONFIG_422;
    const bool is422 = cfg & (CONFIG_422 | CONFIG_UP422);
    const int crows = src422 ? h : (h + 1) / 2, cw = (w + 1) / 2;
    const int rows = is422 ? h : crows;
    const size_t cap = extract32(s->regs[R_OUT_LEN / 4], 0, 24);
    g_autoptr(GByteArray) file = g_byte_array_new();
    g_autofree uint8_t *y = NULL, *uv = NULL, *cb = NULL, *cr = NULL;
    uint8_t ql[64], qc[64];
    bool full = false;
    size_t head, n;
    int i, x;

    if (!w || !h || stride < w || w > 8192 || h > 8192) {
        qemu_log_mask(LOG_GUEST_ERROR, "rts-jpgenc: bad size %dx%d stride "
                      "%d\n", w, h, stride);
        return false;
    }
    if (cfg & (CONFIG_ROTATE | CONFIG_RST)) {
        qemu_log_mask(LOG_UNIMP, "rts-jpgenc: rotation or restart markers "
                      "(0x%08x) are not modelled\n", cfg);
    }
    y = g_malloc((size_t)stride * h);
    uv = g_malloc0((size_t)stride * crows + 1);
    cb = g_malloc((size_t)cw * rows);
    cr = g_malloc((size_t)cw * rows);
    if (dma_memory_read(&address_space_memory, s->regs[R_LUMA / 4], y,
                        (size_t)stride * h, MEMTXATTRS_UNSPECIFIED) ||
        dma_memory_read(&address_space_memory, s->regs[R_CHROMA / 4], uv,
                        (size_t)stride * crows, MEMTXATTRS_UNSPECIFIED)) {
        qemu_log_mask(LOG_GUEST_ERROR, "rts-jpgenc: cannot read the "
                      "picture\n");
        return false;
    }
    for (i = 0; i < rows; i++) {
        const uint8_t *p = uv + (size_t)stride * (i * crows / rows);

        for (x = 0; x < cw; x++) {
            cb[i * cw + x] = p[2 * x];
            cr[i * cw + x] = p[2 * x + 1];
        }
    }

    jpeg_enc_dezigzag(s->quant, ql);
    jpeg_enc_dezigzag(s->quant + 64, qc);
    for (i = 0; i < 64; i++) {
        ql[i] = MAX(ql[i], 1);
        qc[i] = MAX(qc[i], 1);
    }
    rts_jpgenc_header(file, w, h, ql, qc, cfg & CONFIG_DHT, is422);
    head = file->len;
    if (cap <= head) {
        n = cap;
        full = true;
    } else {
        g_byte_array_set_size(file, cap);
        n = head + (is422 ? jpeg_enc_scan_422 : jpeg_enc_scan)
            (y, stride, cb, cr, cw, w, h, ql, qc, true, file->data + head,
             cap - head, &full);
    }
    dma_memory_write(&address_space_memory, s->regs[R_OUT / 4], file->data, n,
                     MEMTXATTRS_UNSPECIFIED);
    s->regs[R_DONE_LEN / 4] = n;
    return !full;
}

static void rts_jpgenc_done(void *opaque)
{
    RtsJpgencState *s = opaque;

    s->busy = false;
    s->regs[R_INT_FLAG / 4] |= rts_jpgenc_encode(s) ? INT_DONE : INT_FULL;
    rts_jpgenc_update_irq(s);
}

static uint64_t rts_jpgenc_read(void *opaque, hwaddr off, unsigned size)
{
    RtsJpgencState *s = opaque;

    switch (off) {
    case R_CTRL:
        return s->busy ? 0 : CTRL_IDLE;
    case R_VERSION:
        return 1;
    default:
        return off < JPG_REGS ? s->regs[off / 4] : 0;
    }
}

static void rts_jpgenc_reset(DeviceState *dev)
{
    RtsJpgencState *s = RTS_JPGENC(dev);

    timer_del(s->timer);
    memset(s->regs, 0, sizeof(s->regs));
    memset(s->quant, 0, sizeof(s->quant));
    s->busy = false;
    rts_jpgenc_update_irq(s);
}

static void rts_jpgenc_write(void *opaque, hwaddr off, uint64_t val,
                             unsigned size)
{
    RtsJpgencState *s = opaque;
    uint32_t dim = s->regs[R_DIM / 4], q = s->regs[R_QDATA / 4];

    if (off >= JPG_REGS) {
        return;
    }
    switch (off) {
    case R_CTRL:
        if (val & CTRL_RESET) {
            timer_del(s->timer);
            s->busy = false;
        } else if ((val & CTRL_START) && !s->busy) {
            s->busy = true;
            timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      50 * SCALE_US + (int64_t)JPG_NS_PER_MB *
                      extract32(dim, 4, 12) * extract32(dim, 20, 12));
        }
        return;
    case R_QCTRL:
        if (val & 1) {
            s->quant[extract32(q, 24, 7)] = q;
        }
        return;
    case R_INT_FLAG:
        s->regs[off / 4] &= ~val;
        break;
    case R_DONE_LEN:
    case R_VERSION:
        return;
    default:
        s->regs[off / 4] = val;
        break;
    }
    rts_jpgenc_update_irq(s);
}

static const MemoryRegionOps rts_jpgenc_ops = {
    .read = rts_jpgenc_read,
    .write = rts_jpgenc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void rts_jpgenc_init(Object *obj)
{
    RtsJpgencState *s = RTS_JPGENC(obj);

    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, rts_jpgenc_done, s);
    memory_region_init_io(&s->iomem, obj, &rts_jpgenc_ops, s, TYPE_RTS_JPGENC,
                          JPG_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static void rts_jpgenc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Realtek RTS3903 JPEG encoder";
    device_class_set_legacy_reset(dc, rts_jpgenc_reset);
}

static const TypeInfo rts_jpgenc_info = {
    .name = TYPE_RTS_JPGENC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RtsJpgencState),
    .instance_init = rts_jpgenc_init,
    .class_init = rts_jpgenc_class_init,
};

static void rts_jpgenc_register(void)
{
    type_register_static(&rts_jpgenc_info);
}

type_init(rts_jpgenc_register)
