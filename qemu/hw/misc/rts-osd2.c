/*
 * Realtek RTS3903 OSD2 (0x1805c000): blends up to six blocks into an NV12
 * picture in memory, from a linked list of commands.
 *
 *   0x00  bit 0 start, bit 1 stop and reset
 *   0x04  the first command
 *   0x08  bit 0 the chroma's order
 *   0x0c-0x2c  the RGB to YUV matrix, ten bits each
 *   0x38  bit 0 idle
 *   0x3c / 0x40  interrupt enable; flags, write 1 to clear: bit 0 done,
 *         bit 1 the list ended, bit 2 a command that is not valid, bit 3 a
 *         bad one
 *
 * A command is 32 bytes.  Word 0 has its type (27:24) and attributes
 * (20:16: bit 0 valid, bit 1 the last one, bit 3 word 7 links to the next):
 *
 *   type 0, the picture: 1 width, 2 height, 3 luma, 4 chroma
 *   type 1, the colour tables: 1 their address
 *   type 2, a block: 1 x << 16 | y, 2 width << 16 | height, 3 its pixels,
 *           4 overlay mode << 8 | format, 5 the colour of a 1 bpp block
 *
 * Formats are 1 bpp, then ARGB 1111, 2222, 1555, 4444 and 8888.  Each
 * component of the others goes through a table to eight bits; the 194 bytes
 * of tables sit in memory from the highest component down.
 *
 * The driver only starts the engine and waits; the commands are from the
 * application side of a stock camera.  Rows are packed to whole bytes.  Only
 * the blend it uses (overlay mode 2) is known: others are treated as that.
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

#define TYPE_RTS_OSD2 "rts-osd2"
OBJECT_DECLARE_SIMPLE_TYPE(RtsOsd2State, RTS_OSD2)

#define OSD_SIZE        0x2000
#define OSD_REGS        0x100
#define R_CTRL          0x00
#define R_LIST          0x04
#define R_UV            0x08
#define R_STATUS        0x38
#define R_INT_EN        0x3c
#define R_INT_FLAG      0x40
#define   INT_DONE      0x1
#define   INT_LIST      0x2
#define   INT_INVALID   0x4
#define   INT_BAD       0x8

#define CMD_WORDS       8
#define CMD_MAX         32      /* a list has a picture, tables, six blocks */
#define ATTR_VALID      0x1
#define ATTR_LAST       0x2
#define ATTR_LINK       0x8
#define TABLES_LEN      194
#define OSD_NS          (200 * SCALE_US)

struct RtsOsd2State {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *timer;
    uint32_t regs[OSD_REGS / 4];
    uint8_t table[TABLES_LEN];
    bool busy;
};

typedef struct Osd2Pixel {
    uint8_t a, r, g, b;
} Osd2Pixel;

typedef struct Osd2Picture {
    uint32_t w, h;
    hwaddr luma, chroma;
} Osd2Picture;

static const struct {
    uint8_t bpp;
    uint8_t bits[4];        /* A, R, G, B */
    uint8_t at[4];          /* their tables */
} osd2_format[] = {
    { 1 },
    { 4, { 1, 1, 1, 1 }, { 190, 188, 186, 184 } },
    { 8, { 2, 2, 2, 2 }, { 180, 176, 172, 168 } },
    { 16, { 1, 5, 5, 5 }, { 96, 64, 32, 0 } },
    { 16, { 4, 4, 4, 4 }, { 152, 136, 120, 104 } },
    { 32 },
};

static void rts_osd2_update_irq(RtsOsd2State *s)
{
    qemu_set_irq(s->irq, s->regs[R_INT_FLAG / 4] & s->regs[R_INT_EN / 4]);
}

/* Until a list loads tables: every component spread over 0 to 255 */
static void rts_osd2_default_tables(RtsOsd2State *s)
{
    int f, c, i;

    for (f = 1; f <= 4; f++) {
        for (c = 0; c < 4; c++) {
            int max = (1 << osd2_format[f].bits[c]) - 1;

            for (i = 0; i <= max; i++) {
                s->table[osd2_format[f].at[c] + i] = i * 255 / max;
            }
        }
    }
    s->table[192] = 0;
    s->table[193] = 255;
}

static Osd2Pixel rts_osd2_pixel(RtsOsd2State *s, const uint8_t *row, int x,
                                int fmt, uint32_t colour)
{
    const int bpp = osd2_format[fmt].bpp;
    uint8_t c[4];
    uint32_t v;
    int i, at;

    if (fmt == 0) {
        return (Osd2Pixel) {
            s->table[192 + (row[x / 8] >> (7 - x % 8) & 1)],
            colour >> 16, colour >> 8, colour,
        };
    }
    switch (bpp) {
    case 4:
        v = row[x / 2] >> (x & 1 ? 0 : 4) & 0xf;
        break;
    case 8:
        v = row[x];
        break;
    case 16:
        v = lduw_le_p(row + 2 * x);
        break;
    default:
        v = ldl_le_p(row + 4 * x);
        return (Osd2Pixel) { v >> 24, v >> 16, v >> 8, v };
    }
    for (i = 0, at = bpp; i < 4; i++) {
        at -= osd2_format[fmt].bits[i];
        c[i] = s->table[osd2_format[fmt].at[i] +
                        extract32(v, at, osd2_format[fmt].bits[i])];
    }
    return (Osd2Pixel) { c[0], c[1], c[2], c[3] };
}

static uint8_t rts_osd2_mix(uint8_t old, int v, int a)
{
    return (old * (255 - a) + MIN(MAX(v, 0), 255) * a + 127) / 255;
}

/* One component of @p by its row of the matrix, 10-bit two's complement */
static int rts_osd2_yuv(RtsOsd2State *s, int row, Osd2Pixel p, int offset)
{
    const uint32_t *m = &s->regs[0x0c / 4 + 3 * row];

    return offset + ((sextract32(m[0], 0, 10) * p.r +
                      sextract32(m[1], 0, 10) * p.g +
                      sextract32(m[2], 0, 10) * p.b + 128) >> 8);
}

static void rts_osd2_block(RtsOsd2State *s, const Osd2Picture *pic,
                           const uint32_t *cmd)
{
    const uint32_t x0 = cmd[1] >> 16, y0 = cmd[1] & 0xffff;
    const uint32_t w = cmd[2] >> 16, h = cmd[2] & 0xffff;
    const uint32_t fmt = cmd[4] & 0xf, swap = s->regs[R_UV / 4] & 1;
    g_autofree uint8_t *src = NULL, *y = NULL, *uv = NULL;
    size_t pitch;
    uint32_t row, x;

    if (fmt >= ARRAY_SIZE(osd2_format) || !w || !h || x0 + w > pic->w ||
        y0 + h > pic->h) {
        qemu_log_mask(LOG_GUEST_ERROR, "rts-osd2: bad block %ux%u at %u,%u "
                      "format %u\n", w, h, x0, y0, fmt);
        s->regs[R_INT_FLAG / 4] |= INT_BAD;
        return;
    }
    pitch = DIV_ROUND_UP((size_t)w * osd2_format[fmt].bpp, 8);
    src = g_malloc0(pitch);
    y = g_malloc(w);
    uv = g_malloc(w + 2);
    for (row = 0; row < h; row++) {
        hwaddr ya = pic->luma + (hwaddr)(y0 + row) * pic->w + x0;
        hwaddr ca = pic->chroma + (hwaddr)((y0 + row) / 2) * pic->w +
                    (x0 & ~1u);
        bool chroma = !((y0 + row) & 1);
        const size_t clen = ROUND_UP(w + (x0 & 1), 2);

        dma_memory_read(&address_space_memory, (cmd[3] & ~7u) + row * pitch,
                        src, pitch, MEMTXATTRS_UNSPECIFIED);
        dma_memory_read(&address_space_memory, ya, y, w,
                        MEMTXATTRS_UNSPECIFIED);
        if (chroma) {
            dma_memory_read(&address_space_memory, ca, uv, clen,
                            MEMTXATTRS_UNSPECIFIED);
        }
        for (x = 0; x < w; x++) {
            Osd2Pixel p = rts_osd2_pixel(s, src, x, fmt, cmd[5]);

            if (!p.a) {
                continue;
            }
            y[x] = rts_osd2_mix(y[x], rts_osd2_yuv(s, 0, p, 16), p.a);
            if (chroma && !((x0 + x) & 1)) {
                uint32_t at = x + (x0 & 1);

                uv[at + swap] = rts_osd2_mix(uv[at + swap],
                                             rts_osd2_yuv(s, 1, p, 128), p.a);
                uv[at + !swap] = rts_osd2_mix(uv[at + !swap],
                                              rts_osd2_yuv(s, 2, p, 128),
                                              p.a);
            }
        }
        dma_memory_write(&address_space_memory, ya, y, w,
                         MEMTXATTRS_UNSPECIFIED);
        if (chroma) {
            dma_memory_write(&address_space_memory, ca, uv, clen,
                             MEMTXATTRS_UNSPECIFIED);
        }
    }
}

static void rts_osd2_run(RtsOsd2State *s)
{
    hwaddr at = s->regs[R_LIST / 4] & ~7u;
    Osd2Picture pic = { 0 };
    uint32_t cmd[CMD_WORDS], attr;
    int n, i;

    for (n = 0; n < CMD_MAX; n++) {
        if (dma_memory_read(&address_space_memory, at, cmd, sizeof(cmd),
                            MEMTXATTRS_UNSPECIFIED)) {
            s->regs[R_INT_FLAG / 4] |= INT_BAD;
            return;
        }
        for (i = 0; i < CMD_WORDS; i++) {
            cmd[i] = le32_to_cpu(cmd[i]);
        }
        attr = extract32(cmd[0], 16, 5);
        if (!(attr & ATTR_VALID)) {
            s->regs[R_INT_FLAG / 4] |= INT_INVALID;
            return;
        }
        switch (extract32(cmd[0], 24, 4)) {
        case 0:
            pic = (Osd2Picture) { cmd[1] & 0xffff, cmd[2] & 0xffff,
                                  cmd[3] & ~7u, cmd[4] & ~7u };
            break;
        case 1:
            dma_memory_read(&address_space_memory, cmd[1] & ~7u, s->table,
                            TABLES_LEN, MEMTXATTRS_UNSPECIFIED);
            break;
        case 2:
            rts_osd2_block(s, &pic, cmd);
            break;
        default:
            qemu_log_mask(LOG_GUEST_ERROR, "rts-osd2: command 0x%08x\n",
                          cmd[0]);
            s->regs[R_INT_FLAG / 4] |= INT_BAD;
            return;
        }
        if ((attr & ATTR_LAST) || !(attr & ATTR_LINK)) {
            s->regs[R_INT_FLAG / 4] |= INT_DONE | INT_LIST;
            return;
        }
        at = cmd[7] & ~7u;
    }
    qemu_log_mask(LOG_GUEST_ERROR, "rts-osd2: a list without an end\n");
    s->regs[R_INT_FLAG / 4] |= INT_BAD;
}

static void rts_osd2_done(void *opaque)
{
    RtsOsd2State *s = opaque;

    rts_osd2_run(s);
    s->busy = false;
    rts_osd2_update_irq(s);
}

static uint64_t rts_osd2_read(void *opaque, hwaddr off, unsigned size)
{
    RtsOsd2State *s = opaque;

    if (off == R_STATUS) {
        return !s->busy;
    }
    return off < OSD_REGS ? s->regs[off / 4] : 0;
}

static void rts_osd2_write(void *opaque, hwaddr off, uint64_t val,
                           unsigned size)
{
    RtsOsd2State *s = opaque;

    if (off >= OSD_REGS) {
        return;
    }
    switch (off) {
    case R_CTRL:
        if (val & 2) {
            timer_del(s->timer);
            s->busy = false;
        } else if ((val & 1) && !s->busy) {
            s->busy = true;
            timer_mod(s->timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + OSD_NS);
        }
        return;
    case R_STATUS:
        return;
    case R_INT_FLAG:
        s->regs[off / 4] &= ~val;
        break;
    default:
        s->regs[off / 4] = val;
        break;
    }
    rts_osd2_update_irq(s);
}

static const MemoryRegionOps rts_osd2_ops = {
    .read = rts_osd2_read,
    .write = rts_osd2_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void rts_osd2_reset(DeviceState *dev)
{
    /* BT.601 limited range, for a list run before the matrix is set */
    static const int16_t bt601[9] = { 66, 129, 25, -38, -74, 112,
                                      112, -94, -18 };
    RtsOsd2State *s = RTS_OSD2(dev);
    int i;

    timer_del(s->timer);
    memset(s->regs, 0, sizeof(s->regs));
    for (i = 0; i < 9; i++) {
        s->regs[0x0c / 4 + i] = bt601[i] & 0x3ff;
    }
    rts_osd2_default_tables(s);
    s->busy = false;
    rts_osd2_update_irq(s);
}

static void rts_osd2_init(Object *obj)
{
    RtsOsd2State *s = RTS_OSD2(obj);

    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, rts_osd2_done, s);
    memory_region_init_io(&s->iomem, obj, &rts_osd2_ops, s, TYPE_RTS_OSD2,
                          OSD_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static void rts_osd2_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Realtek RTS3903 OSD2";
    device_class_set_legacy_reset(dc, rts_osd2_reset);
}

static const TypeInfo rts_osd2_info = {
    .name = TYPE_RTS_OSD2,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RtsOsd2State),
    .instance_init = rts_osd2_init,
    .class_init = rts_osd2_class_init,
};

static void rts_osd2_register(void)
{
    type_register_static(&rts_osd2_info);
}

type_init(rts_osd2_register)
