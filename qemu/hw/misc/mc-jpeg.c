/*
 * Molchip JPEG codec (FY01: 0x24300000, SPI 82), at the interface the
 * vendor's jpeg.ko sees: baseline 4:2:0 encode and decode, one job at a
 * time.
 *
 *   0x04 status, write 1 to clear: bit 0 done; 0x08 enable
 *   0x10 bit 0 starts the job set up below
 *   0x14 bit 1 4:2:0, bit 2 restart markers, bit 8 encode, bit 15 a
 *        compressed input, [13:12] its tiles' size; [31:16] the coded height
 *   0x18 MCUs - 1; 0x1C [15:0] restart interval - 1, [31:16] coded width
 *   0x34, 0x38 encode: the stream's buffer; decode: 0x34 the luma written
 *   0x3C, 0x40 encode: luma and chroma in; decode: 0x3C the file, 0x40 the
 *        chroma written
 *   0x50, 0x54 the stream buffer's size
 *   0x58 the input: [31:16] pitch, [11:8] clockwise quarter turns, [5:4]
 *        2 NV12, 3 NV21, 0 the decoder's own layout
 *   0x5C [23:0] bytes written; more than the buffer holds: it was cut short,
 *        and the driver tries again with more room
 *   0x80, 0xC0 the luma and chroma quantisers, in zigzag order
 *   0x100..0x3FF the Huffman tables: always Annex K's, so not looked at
 *
 * The encoder writes a whole file, headers included; the driver rounds its
 * size up to 256 bytes for the next one.  To decode, the driver rounds the
 * size in the file's own SOF0 up to 16 first, so the planes come out at
 * that pitch.  A compressed input is the VPU's tiles if its chroma has no
 * address of its own (fh-v200-tile.h), else NV12 (mc-media.h).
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
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include "hw/misc/mc-media.h"
#include "jpeg-dec.h"
#include "jpeg-enc.h"
#include "fh-v200-tile.h"

#define TYPE_MC_JPEG "mc-jpeg"
OBJECT_DECLARE_SIMPLE_TYPE(McJpegState, MC_JPEG)

#define MMIO_SIZE       0x1000
#define NREGS           (0x400 / 4)

#define R_STATUS        0x04
#define R_ENABLE        0x08
#define R_START         0x10
#define R_CTRL          0x14
#define R_WIDTH         0x1C
#define R_OUT0          0x34
#define R_IN0           0x3C
#define R_IN1           0x40
#define R_SIZE0         0x50
#define R_INPUT         0x58
#define R_LENGTH        0x5C
#define R_QLUMA         0x80
#define R_QCHROMA       0xC0

#define CTRL_420        (1u << 1)
#define CTRL_ENCODE     (1u << 8)

#define LENGTH_MASK     0xFFFFFF
#define MAX_DIM         8192
#define MAX_FILE        (16 * MiB)

struct McJpegState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    qemu_irq irq;
    QEMUTimer timer;
    uint32_t regs[NREGS];
    uint32_t job_us;
};

#define REG(s, off) ((s)->regs[(off) / 4])

static void mc_jpeg_update(McJpegState *s)
{
    qemu_set_irq(s->irq, !!(REG(s, R_STATUS) & REG(s, R_ENABLE)));
}

static void mc_jpeg_quant(McJpegState *s, unsigned reg, uint8_t natural[64])
{
    uint8_t zz[64];

    for (int i = 0; i < 16; i++) {
        stl_le_p(zz + i * 4, REG(s, reg + i * 4));
    }
    for (int i = 0; i < 64; i++) {
        zz[i] = MAX(zz[i], 1);
    }
    jpeg_enc_dezigzag(zz, natural);
}

/* Where the output's (x, y) comes from in a sw x sh plane turned by turns. */
static size_t mc_jpeg_src(unsigned turns, int sw, int sh, int x, int y)
{
    switch (turns) {
    case 1:
        return (size_t)(sh - 1 - x) * sw + y;
    case 2:
        return (size_t)(sh - 1 - y) * sw + (sw - 1 - x);
    case 3:
        return (size_t)x * sw + (sw - 1 - y);
    default:
        return (size_t)y * sw + x;
    }
}

/* A w x h NV12 picture out of tiles of unit bytes. */
static void mc_jpeg_tiles(hwaddr at, unsigned unit, int w, int h, uint8_t *y,
                          uint8_t *c)
{
    const unsigned stride = fh_tile_stride(unit, w);
    g_autofree uint8_t *row = g_malloc0(stride);

    for (int r = 0; r < h; r += 4) {
        mc_mem_read(at + (hwaddr)(r / 4) * stride, row, stride);
        for (int x = 0; x < w; x += 64) {
            uint8_t ty[4 * 64], cb[2 * 32], cr[2 * 32];

            fh_tile_unpack(row + x / 64 * unit, unit, ty, 64, cb, cr, 32);
            for (int i = 0; i < 4 && r + i < h; i++) {
                memcpy(y + (size_t)(r + i) * w + x, ty + i * 64,
                       MIN(64, w - x));
            }
            for (int i = 0; i < 2 && r / 2 + i < h / 2; i++) {
                for (int k = 0; k < 32 && x + 2 * k + 1 < w; k++) {
                    uint8_t *p = c + (size_t)(r / 2 + i) * w + x + 2 * k;

                    p[0] = cb[i * 32 + k];
                    p[1] = cr[i * 32 + k];
                }
            }
        }
    }
}

static bool mc_jpeg_encode(McJpegState *s)
{
    const uint32_t ctrl = REG(s, R_CTRL), in = REG(s, R_INPUT);
    const int w = REG(s, R_WIDTH) >> 16, h = ctrl >> 16;
    const unsigned turns = extract32(in, 8, 2), fmt = extract32(in, 4, 2);
    const int sw = turns & 1 ? h : w, sh = turns & 1 ? w : h;
    const int pitch = fmt ? in >> 16 : ROUND_UP(in >> 16, 16);
    const int cw = w / 2, ch = h / 2, scw = sw / 2, sch = sh / 2;
    const size_t cap = REG(s, R_SIZE0) & LENGTH_MASK;
    const unsigned unit = !fmt && (!REG(s, R_IN1) ||
                                   REG(s, R_IN1) == REG(s, R_IN0))
                          ? fh_tile_unit(2 + extract32(ctrl, 12, 2)) : 0;
    g_autofree uint8_t *sy = NULL, *suv = NULL, *y = NULL, *cb = NULL;
    g_autofree uint8_t *cr = NULL, *scan = NULL;
    g_autoptr(GByteArray) file = NULL;
    uint8_t ql[64], qc[64];
    bool overflow = false;
    size_t n, room;

    if (w < 2 || h < 2 || (w | h) & 1 || w > MAX_DIM || h > MAX_DIM ||
        (!unit && pitch < sw)) {
        qemu_log_mask(LOG_GUEST_ERROR, "mc-jpeg: encode %dx%d, pitch %d\n",
                      w, h, pitch);
        return false;
    }
    sy = g_malloc0((size_t)sw * sh);
    suv = g_malloc((size_t)scw * 2 * sch);
    memset(suv, 0x80, (size_t)scw * 2 * sch);
    y = g_malloc((size_t)w * h);
    cb = g_malloc((size_t)cw * ch);
    cr = g_malloc((size_t)cw * ch);
    if (unit) {
        mc_jpeg_tiles(REG(s, R_IN0), unit, sw, sh, sy, suv);
    }
    for (int r = 0; !unit && r < sh; r++) {
        mc_mem_read(REG(s, R_IN0) + (hwaddr)r * pitch, sy + (size_t)r * sw,
                    sw);
    }
    if (!unit && (ctrl & CTRL_420)) {
        for (int r = 0; r < sch; r++) {
            mc_mem_read(REG(s, R_IN1) + (hwaddr)r * pitch,
                        suv + (size_t)r * scw * 2, scw * 2);
        }
    }
    for (int r = 0; r < h; r++) {
        for (int x = 0; x < w; x++) {
            y[(size_t)r * w + x] = sy[mc_jpeg_src(turns, sw, sh, x, r)];
        }
    }
    for (int r = 0; r < ch; r++) {
        for (int x = 0; x < cw; x++) {
            const uint8_t *p = suv + 2 * mc_jpeg_src(turns, scw, sch, x, r);

            cb[(size_t)r * cw + x] = p[fmt == 3];
            cr[(size_t)r * cw + x] = p[fmt != 3];
        }
    }

    mc_jpeg_quant(s, R_QLUMA, ql);
    mc_jpeg_quant(s, R_QCHROMA, qc);
    file = g_byte_array_new();
    jpeg_enc_header(file, w, h, ql, qc);
    /* coded in full whatever the room: the driver wants the size it needs */
    room = (size_t)w * h * 3 + 64 * KiB;
    scan = g_malloc(room);
    n = jpeg_enc_scan(y, w, cb, cr, cw, w, h, ql, qc, true, scan, room,
                      &overflow);
    if (file->len + n > LENGTH_MASK) {
        n = 0;
    }
    g_byte_array_append(file, scan, n);
    if (cap) {
        mc_mem_write(REG(s, R_OUT0), file->data, MIN(file->len, cap));
    }
    REG(s, R_LENGTH) = (REG(s, R_LENGTH) & ~LENGTH_MASK) | file->len;
    return true;
}

/* The file has no length here: it ends at an EOI that makes it decode. */
static bool mc_jpeg_load(hwaddr addr, JpegDecImage *img, const char **err)
{
    g_autofree uint8_t *buf = NULL;
    size_t len = 0;

    *err = "no end of image";
    while (len < MAX_FILE) {
        const size_t from = len ? len - 1 : 0;

        buf = g_realloc(buf, len + 64 * KiB);
        if (!mc_mem_read(addr + len, buf + len, 64 * KiB)) {
            *err = "unreadable file";
            return false;
        }
        len += 64 * KiB;
        if (buf[0] != 0xFF || buf[1] != 0xD8) {
            *err = "no start of image";
            return false;
        }
        for (size_t i = from; i + 1 < len; i++) {
            if (buf[i] == 0xFF && buf[i + 1] == 0xD9 &&
                jpeg_dec_decode(buf, i + 2, img, err)) {
                return true;
            }
        }
    }
    return false;
}

static bool mc_jpeg_decode(McJpegState *s)
{
    JpegDecImage img = { 0 };
    g_autofree uint8_t *row = NULL;
    const char *err = NULL;
    int w, h;

    if (!mc_jpeg_load(REG(s, R_IN0), &img, &err)) {
        qemu_log_mask(LOG_GUEST_ERROR, "mc-jpeg: decode: %s\n", err);
        return false;
    }
    w = ROUND_UP(img.w, 16);
    h = ROUND_UP(img.h, 16);
    row = g_malloc(w);
    for (int r = 0; r < h; r++) {
        const uint8_t *p = img.plane[0] +
            (size_t)MIN(r * img.vs[0] / img.vmax, img.ph[0] - 1) * img.pw[0];

        for (int x = 0; x < w; x++) {
            row[x] = p[MIN(x * img.hs[0] / img.hmax, img.pw[0] - 1)];
        }
        mc_mem_write(REG(s, R_OUT0) + (hwaddr)r * w, row, w);
    }
    for (int r = 0; REG(s, R_IN1) && r < h / 2; r++) {
        memset(row, 0x80, w);
        for (int c = 1; c < img.ncomp; c++) {
            const uint8_t *p = img.plane[c] +
                (size_t)MIN(2 * r * img.vs[c] / img.vmax, img.ph[c] - 1) *
                img.pw[c];

            for (int x = 0; x < w / 2; x++) {
                row[2 * x + c - 1] = p[MIN(2 * x * img.hs[c] / img.hmax,
                                           img.pw[c] - 1)];
            }
        }
        mc_mem_write(REG(s, R_IN1) + (hwaddr)r * w, row, w);
    }
    jpeg_dec_free(&img);
    return true;
}

static void mc_jpeg_job(void *opaque)
{
    McJpegState *s = opaque;
    bool ok = REG(s, R_CTRL) & CTRL_ENCODE ? mc_jpeg_encode(s)
                                           : mc_jpeg_decode(s);

    /* a job that failed never completes: the driver times out on it */
    if (ok) {
        REG(s, R_STATUS) |= 1;
        mc_jpeg_update(s);
    }
}

static uint64_t mc_jpeg_read(void *opaque, hwaddr off, unsigned size)
{
    McJpegState *s = opaque;

    return off / 4 < NREGS ? s->regs[off / 4] : 0;
}

static void mc_jpeg_write(void *opaque, hwaddr off, uint64_t val,
                          unsigned size)
{
    McJpegState *s = opaque;

    if (off / 4 >= NREGS) {
        return;
    }
    switch (off) {
    case R_STATUS:
        s->regs[off / 4] &= ~val;
        mc_jpeg_update(s);
        break;
    case R_ENABLE:
        s->regs[off / 4] = val;
        mc_jpeg_update(s);
        break;
    case R_START:
        if (val & 1) {
            timer_mod(&s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                                 (int64_t)s->job_us * SCALE_US);
        }
        break;
    default:
        s->regs[off / 4] = val;
        break;
    }
}

static const MemoryRegionOps mc_jpeg_ops = {
    .read = mc_jpeg_read,
    .write = mc_jpeg_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void mc_jpeg_reset(DeviceState *dev)
{
    McJpegState *s = MC_JPEG(dev);

    timer_del(&s->timer);
    memset(s->regs, 0, sizeof(s->regs));
    mc_jpeg_update(s);
}

static void mc_jpeg_init(Object *obj)
{
    McJpegState *s = MC_JPEG(obj);

    memory_region_init_io(&s->mmio, obj, &mc_jpeg_ops, s, TYPE_MC_JPEG,
                          MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    timer_init_ns(&s->timer, QEMU_CLOCK_VIRTUAL, mc_jpeg_job, s);
}

static const VMStateDescription vmstate_mc_jpeg = {
    .name = TYPE_MC_JPEG,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, McJpegState, NREGS),
        VMSTATE_TIMER(timer, McJpegState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property mc_jpeg_properties[] = {
    DEFINE_PROP_UINT32("job-us", McJpegState, job_us, 1000),
};

static void mc_jpeg_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->vmsd = &vmstate_mc_jpeg;
    device_class_set_legacy_reset(dc, mc_jpeg_reset);
    device_class_set_props(dc, mc_jpeg_properties);
}

static const TypeInfo mc_jpeg_info = {
    .name = TYPE_MC_JPEG,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(McJpegState),
    .instance_init = mc_jpeg_init,
    .class_init = mc_jpeg_class_init,
};

static void mc_jpeg_register_types(void)
{
    type_register_static(&mc_jpeg_info);
}

type_init(mc_jpeg_register_types)
