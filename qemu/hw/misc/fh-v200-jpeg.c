/*
 * Fullhan FH885xV200 JPEG encoder (0xE8300000, IRQ 13), at the interface
 * the vendor's jpeg.ko programs.
 *
 * The block writes the whole file: jpeg.ko never writes a marker, hands it
 * DQT-ordered quantisers (0x080-0x0FF: luma then chroma, zig-zag) and the
 * raw DHT payloads (0x400-0x59B: BITS and HUFFVAL of the four Annex K
 * tables), checks the result starts FF D8 and ends FF D9, and patches the
 * picture size at 0x91 -- so SOI, the two DQTs as separate segments, SOF0
 * at 0x8C, then the DHT and SOS, the scan and EOI.  A frame:
 *   0x03C / 0x040 the source's Y and C, 0x058 bits 31:16 its 16-aligned
 *   width (the stride) and bits 5:4 the scan (2 NV12), 0x014 bit 15 a tile
 *   source and bits 13:12 its type (hw/misc/fh-v200-tile.h, the VPU's
 *   packing), 0x01C[31:16] / 0x014[31:16] the output size; 0x034 the
 *   output, 0x050 its size; 0x010 = 0x80000001 starts it.  The length goes
 *   to 0x00C and done to 0x004 bit 0 (write 1 to clear), IRQ 13 while it is
 *   set.  0x000 reads the ID 0x00038401, the soft reset's busy (0x070)
 *   reads 0, and a reset (0x06C) keeps the tables, which only open loads.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/irq.h"
#include "hw/sysbus.h"
#include "hw/qdev-properties.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include "jpeg-enc.h"
#include "fh-v200-tile.h"

#define TYPE_FH_V200_JPEG "fh-v200-jpeg"
OBJECT_DECLARE_SIMPLE_TYPE(FhV200JpegState, FH_V200_JPEG)

#define JPEG_SIZE       0x600
#define J_ID            0x000
#define J_STATUS        0x004
#define J_LEN           0x00C
#define J_START         0x010
#define J_CFG           0x014
#define J_OUTW          0x01C
#define J_OUT           0x034
#define J_SRC_Y         0x03C
#define J_SRC_C         0x040
#define J_OUTSZ         0x050
#define J_FMT           0x058
#define J_RESET         0x06C
#define J_RESET_BUSY    0x070
#define J_QT            0x080
#define J_DHT           0x400
#define J_DHT_LEN       0x19C

#define J_ENCODE_NS     (2 * SCALE_MS)

struct FhV200JpegState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer timer;
    uint32_t regs[JPEG_SIZE / 4];
    MemoryRegion *media_bus;    /* "media-bus": where it reads pictures */
    AddressSpace media_as, *as;
};

static void jpeg_update(FhV200JpegState *s)
{
    qemu_set_irq(s->irq, !!(s->regs[J_STATUS / 4] & 7));
}

static void put16(GByteArray *b, unsigned v)
{
    uint8_t x[2] = { v >> 8, v };

    g_byte_array_append(b, x, 2);
}

/* SOI .. SOS, SOF0 at 0x8C as jpeg.ko's size patch expects */
static void jpeg_header(FhV200JpegState *s, GByteArray *b, int w, int h)
{
    const uint8_t *qt = (const uint8_t *)&s->regs[J_QT / 4];
    const uint8_t *dht = (const uint8_t *)&s->regs[J_DHT / 4];
    static const uint8_t tc[4] = { 0x00, 0x10, 0x01, 0x11 };
    static const uint8_t sof_comp[9] = { 1, 0x22, 0, 2, 0x11, 1, 3, 0x11, 1 };
    static const uint8_t sos[12] = { 0xFF, 0xDA, 0, 12, 3, 1, 0x00, 2, 0x11,
                                     3, 0x11, 0 };
    size_t at = 0;
    int t, i;

    g_byte_array_append(b, (const uint8_t *)"\xFF\xD8", 2);
    for (t = 0; t < 2; t++) {
        uint8_t id = t;

        g_byte_array_append(b, (const uint8_t *)"\xFF\xDB", 2);
        put16(b, 67);
        g_byte_array_append(b, &id, 1);
        g_byte_array_append(b, qt + 64 * t, 64);
    }
    g_byte_array_append(b, (const uint8_t *)"\xFF\xC0", 2);
    put16(b, 17);
    g_byte_array_append(b, (const uint8_t *)"\x08", 1);
    put16(b, h);
    put16(b, w);
    g_byte_array_append(b, (const uint8_t *)"\x03", 1);
    g_byte_array_append(b, sof_comp, sizeof(sof_comp));
    for (t = 0; t < 4; t++) {
        unsigned n = 0;

        for (i = 0; i < 16; i++) {
            n += dht[at + i];
        }
        if (at + 16 + n > J_DHT_LEN) {
            break;
        }
        g_byte_array_append(b, (const uint8_t *)"\xFF\xC4", 2);
        put16(b, 2 + 1 + 16 + n);
        g_byte_array_append(b, &tc[t], 1);
        g_byte_array_append(b, dht + at, 16 + n);
        at += 16 + n;
    }
    g_byte_array_append(b, sos, sizeof(sos));
    b->data[b->len - 1] = 0;
    {
        static const uint8_t tail[2] = { 63, 0 };

        g_byte_array_append(b, tail, 2);
    }
}

static void jpeg_encode(void *opaque)
{
    FhV200JpegState *s = opaque;
    const uint32_t cfg = s->regs[J_CFG / 4], fmt = s->regs[J_FMT / 4];
    const int w = extract32(s->regs[J_OUTW / 4], 16, 16) & ~1;
    const int h = extract32(cfg, 16, 16) & ~1;
    const int stride_in = extract32(fmt, 16, 16);
    const hwaddr ya = s->regs[J_SRC_Y / 4], ca = s->regs[J_SRC_C / 4];
    const hwaddr out = s->regs[J_OUT / 4];
    const size_t cap = s->regs[J_OUTSZ / 4] & 0xFFFFFF;
    g_autoptr(GByteArray) b = g_byte_array_new();
    g_autofree uint8_t *py = NULL, *pb = NULL, *pr = NULL, *buf = NULL;
    uint8_t ql[64], qc[64];
    bool overflow = false;
    size_t n;
    int r, x;

    /* the block codes at most 4096 x 4096 (its 12-bit macroblock fields) */
    if (w < 2 || h < 2 || w > 4096 || h > 4096 || stride_in > 8192 ||
        !ya || !out || !cap) {
        s->regs[J_STATUS / 4] |= 4;
        jpeg_update(s);
        return;
    }
    py = g_malloc((size_t)w * h);
    pb = g_malloc((size_t)(w / 2) * (h / 2));
    pr = g_malloc((size_t)(w / 2) * (h / 2));
    if (cfg & (1u << 15)) {
        const unsigned unit = 192 + 32 * extract32(cfg, 12, 2);
        const int aw = ROUND_UP(w, 64), ah = ROUND_UP(h, 4);
        const unsigned stride = fh_tile_stride(unit, MAX(stride_in, w));
        g_autofree uint8_t *ty = g_malloc((size_t)aw * ah);
        g_autofree uint8_t *tb = g_malloc((size_t)aw / 2 * ah / 2);
        g_autofree uint8_t *tr = g_malloc((size_t)aw / 2 * ah / 2);
        g_autofree uint8_t *row = g_malloc(stride);
        int tx;

        for (r = 0; r < ah / 4; r++) {
            dma_memory_read(s->as, ya + (hwaddr)r * stride,
                            row, stride, MEMTXATTRS_UNSPECIFIED);
            for (tx = 0; tx < aw / 64; tx++) {
                fh_tile_unpack(row + tx * unit, unit,
                               ty + (size_t)r * 4 * aw + tx * 64, aw,
                               tb + (size_t)r * 2 * (aw / 2) + tx * 32,
                               tr + (size_t)r * 2 * (aw / 2) + tx * 32,
                               aw / 2);
            }
        }
        for (r = 0; r < h; r++) {
            memcpy(py + (size_t)r * w, ty + (size_t)r * aw, w);
        }
        for (r = 0; r < h / 2; r++) {
            memcpy(pb + (size_t)r * (w / 2), tb + (size_t)r * (aw / 2), w / 2);
            memcpy(pr + (size_t)r * (w / 2), tr + (size_t)r * (aw / 2), w / 2);
        }
    } else {
        const int ys = MAX(stride_in, w);
        g_autofree uint8_t *line = g_malloc(ys);

        for (r = 0; r < h; r++) {
            dma_memory_read(s->as, ya + (hwaddr)r * ys,
                            py + (size_t)r * w, w, MEMTXATTRS_UNSPECIFIED);
        }
        for (r = 0; r < h / 2; r++) {
            dma_memory_read(s->as, ca + (hwaddr)r * ys,
                            line, w, MEMTXATTRS_UNSPECIFIED);
            for (x = 0; x < w / 2; x++) {
                pb[r * (w / 2) + x] = line[2 * x];
                pr[r * (w / 2) + x] = line[2 * x + 1];
            }
        }
    }
    jpeg_header(s, b, w, h);
    jpeg_enc_dezigzag((const uint8_t *)&s->regs[J_QT / 4], ql);
    jpeg_enc_dezigzag((const uint8_t *)&s->regs[J_QT / 4] + 64, qc);
    buf = g_malloc(cap);
    if (b->len >= cap) {
        overflow = true;
        n = 0;
    } else {
        memcpy(buf, b->data, b->len);
        n = b->len + jpeg_enc_scan(py, w, pb, pr, w / 2, w, h, ql, qc, true,
                                   buf + b->len, cap - b->len, &overflow);
    }
    if (overflow) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "fh-v200-jpeg: %dx%d does not fit %zu bytes\n",
                      w, h, cap);
        s->regs[J_LEN / 4] = 0;
        s->regs[J_STATUS / 4] |= 4;
    } else {
        dma_memory_write(&address_space_memory, out, buf, n,
                         MEMTXATTRS_UNSPECIFIED);
        s->regs[J_LEN / 4] = n;
        s->regs[J_STATUS / 4] |= 1;
    }
    jpeg_update(s);
}

static uint64_t jpeg_read(void *opaque, hwaddr off, unsigned size)
{
    FhV200JpegState *s = opaque;

    switch (off) {
    case J_ID:
        return 0x00038401;
    case J_RESET_BUSY:
        return 0;
    }
    return s->regs[off / 4];
}

static void jpeg_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    FhV200JpegState *s = opaque;

    switch (off) {
    case J_ID:
    case J_LEN:
        return;
    case J_STATUS:
        s->regs[off / 4] &= ~val;
        jpeg_update(s);
        return;
    case J_RESET:
        timer_del(&s->timer);
        s->regs[J_STATUS / 4] = 0;
        jpeg_update(s);
        return;
    case J_START:
        s->regs[off / 4] = val;
        if (val & 1) {
            timer_mod(&s->timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + J_ENCODE_NS);
        }
        return;
    }
    s->regs[off / 4] = val;
}

static const MemoryRegionOps jpeg_ops = {
    .read = jpeg_read,
    .write = jpeg_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void fh_v200_jpeg_reset(DeviceState *dev)
{
    FhV200JpegState *s = FH_V200_JPEG(dev);

    timer_del(&s->timer);
    memset(s->regs, 0, sizeof(s->regs));
    jpeg_update(s);
}

static void fh_v200_jpeg_init(Object *obj)
{
    FhV200JpegState *s = FH_V200_JPEG(obj);

    memory_region_init_io(&s->iomem, obj, &jpeg_ops, s, TYPE_FH_V200_JPEG,
                          JPEG_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    timer_init_ns(&s->timer, QEMU_CLOCK_VIRTUAL, jpeg_encode, s);
}

static int fh_v200_jpeg_post_load(void *opaque, int version_id)
{
    jpeg_update(opaque);
    return 0;
}

static const VMStateDescription vmstate_fh_v200_jpeg = {
    .name = TYPE_FH_V200_JPEG,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = fh_v200_jpeg_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, FhV200JpegState, JPEG_SIZE / 4),
        VMSTATE_TIMER(timer, FhV200JpegState),
        VMSTATE_END_OF_LIST()
    }
};

static void fh_v200_jpeg_realize(DeviceState *dev, Error **errp)
{
    FhV200JpegState *s = FH_V200_JPEG(dev);

    if (s->media_bus) {
        address_space_init(&s->media_as, s->media_bus, "fh-v200-jpeg.media");
        s->as = &s->media_as;
    } else {
        s->as = &address_space_memory;
    }
}

static const Property fh_v200_jpeg_props[] = {
    /* the bus it reads its pictures through, when not the system's (the
     * loop windows, hw/misc/fh-v200-vpu.c); the stream is DDR's */
    DEFINE_PROP_LINK("media-bus", FhV200JpegState, media_bus,
                     TYPE_MEMORY_REGION, MemoryRegion *),
};

static void fh_v200_jpeg_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = fh_v200_jpeg_realize;
    dc->vmsd = &vmstate_fh_v200_jpeg;
    device_class_set_props(dc, fh_v200_jpeg_props);
    device_class_set_legacy_reset(dc, fh_v200_jpeg_reset);
}

static const TypeInfo fh_v200_jpeg_info = {
    .name           = TYPE_FH_V200_JPEG,
    .parent         = TYPE_SYS_BUS_DEVICE,
    .instance_size  = sizeof(FhV200JpegState),
    .instance_init  = fh_v200_jpeg_init,
    .class_init     = fh_v200_jpeg_class_init,
};

static void fh_v200_jpeg_register_types(void)
{
    type_register_static(&fh_v200_jpeg_info);
}

type_init(fh_v200_jpeg_register_types)
