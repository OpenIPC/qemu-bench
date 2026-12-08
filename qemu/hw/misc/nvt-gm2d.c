/*
 * Novatek NA51068 (NT9832x) GM2D: the Faraday-derived 2D engine at
 * 0xFAA00000 ("nvt,gm2d", SPI 22), with the command processor that also
 * programs the SSCA scaler beside it.
 *
 * Sources: the NT9832x SDK v1.02.024's GPL headers (gm2d_if.h,
 * ft2driver_gm2d.h: the register offsets), the vendor's gm2d.ko 1.03.22
 * (how the list is started and completed) and the command lists the
 * SDK's libgm2d writes for every operation it has, recorded with its
 * /dev/gm2d calls stubbed (the open driver's docs/gm2d.md).
 *
 * The driver writes CMDADDR (0xF0), then CMDSIZE (0xF4, words): the
 * engine runs the list -- pairs of words, (register, value):
 *
 *   register [12:0] < 0x1000   a GM2D register; DRAW_CMD (0x20) and
 *                              BLIT_CMD (0x30) run the operation the
 *                              registers describe
 *   register [12:0] >= 0x1000  the SSCA's register (offset - 0x1000),
 *                              written at ssca-base; CTRL = 2 there runs
 *                              an SSCA job (nvt-engine work=ssca)
 *   register [31] / [30]       wait for the GM2D / the SSCA first; the
 *                              model runs everything in order, so these
 *                              are no-ops (as is register 0x80, the
 *                              library's "wait" placeholder)
 *
 * and raises its interrupt with STATUS (0xFC) 0; the driver acknowledges
 * by writing 2 to INTERRUPT (0xF8), which lowers it.  IDREG (0xEC) reads
 * 0x20190903.  The registers also work written directly.
 *
 * Operations:
 *   target: MODE (0x00) [3:0] format, BAR (0x08), STRIDE (0x0C) bytes,
 *           RESOLXY (0x10) [31:16] height [15:0] width; CLIPMIN /
 *           CLIPMAX (0x18 / 0x1C, y << 16 | x, max exclusive); BLEND
 *           (0x04) DirectFB factors, [15:0] source, [31:16] destination
 *   DRAW_CMD 1 line, 2 filled rectangle, 3 pixel: STARTXY / ENDXY (0x24 /
 *           0x28, y << 16 | x, inclusive), COLOR (0x2C) RGBA8888
 *   BLIT_CMD [3:0] the source's format, [22:20] rotation, [24:23] /
 *           [26:25] horizontal / vertical scaling (any non-zero: scaled):
 *           source SRCADDR (0x34), SRCRESOL (0x38, h << 16 | w),
 *           SRCSTRIDE (0x3C); DSTADDR (0x48, y << 16 | x) is where source
 *           pixel (0, 0) lands; scaled: DSTYXSIZE (0x4C) the size it
 *           gets, SCALE_XFN / YFN (0x54 / 0x50) source / destination
 *           << 14, nearest neighbour
 *   rotation (libgm2d's anchors): 1 source (0,0) at the bottom left, rows
 *           to columns going right (90 degrees anticlockwise); 2 180
 *           degrees; 3 at the top right (90 clockwise); 4 left-right
 *           mirror; 5 upside down
 *   formats: 0 RGBX8888, 1 RGBA8888, 2 XRGB8888, 3 ARGB8888, 4 RGB565,
 *           5 ARGB1555, 6 RGBA4444, 13 UYVY (BT.601 limited range, the
 *           chroma of a pair from its first pixel; UYVY to UYVY copies
 *           the bytes).  Others are logged and the operation skipped.
 *   strides: a target's or source's must hold a row (an odd UYVY row
 *           ends in a whole pair), else the operation is skipped; so is
 *           the rest of a blit whose source read fails.
 *
 * The GM813x's think2d (hw/display/gm-2d.c) is the same engine family;
 * this model differs where NA51068's library says otherwise: DSTADDR is
 * where source pixel (0, 0) lands (libgm2d moves it with the rotation;
 * gm-2d takes it as the box's top-left), and lists also carry the SSCA's
 * registers.  DRAW_COLOR is RGBA8888, R in [31:24] and A in [7:0], as in
 * gm-2d: the SDK's libgm2d, recorded through /proc/gm2d/dm_buf_flag,
 * writes an HDAL ARGB8888 colour rotated left by 8 (0x80123456 ->
 * 0x12345680) and an ARGB1555 one (its low 16 bits, a pixel) as that
 * pixel's channels widened by << 3 (0x1F00 -> 0x38C00000).
 *
 * Not modelled: colour keys, the foreground colour, line styles, ROPs,
 * the shader registers, the YUV swap register 0x144 beyond the UYVY copy.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"

#define TYPE_NVT_GM2D "nvt-gm2d"
OBJECT_DECLARE_SIMPLE_TYPE(NvtGm2dState, NVT_GM2D)

#define GM2D_SIZE           0x2000
#define GM2D_NREGS          (0x150 / 4)

#define R_MODE              0x00
#define R_BLEND             0x04
#define R_BAR               0x08
#define R_STRIDE            0x0C
#define R_RESOL             0x10
#define R_CLIPMIN           0x18
#define R_CLIPMAX           0x1C
#define R_DRAW_CMD          0x20
#define R_START             0x24
#define R_END               0x28
#define R_COLOR             0x2C
#define R_BLIT_CMD          0x30
#define R_SRCADDR           0x34
#define R_SRCRESOL          0x38
#define R_SRCSTRIDE         0x3C
#define R_DSTXY             0x48
#define R_DSTSIZE           0x4C
#define R_YFN               0x50
#define R_XFN               0x54
#define R_IDREG             0xEC
#define R_CMDADDR           0xF0
#define R_CMDSIZE           0xF4
#define R_INTERRUPT         0xF8
#define R_STATUS            0xFC

#define GM2D_ID             0x20190903u
#define LL_SSCA             0x1000u
#define LL_OFF_MASK         0x1FFFu
#define LL_MAX_WORDS        65536

#define FMT_UYVY            0xD

struct NvtGm2dState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *timer;
    uint32_t regs[GM2D_NREGS];
    bool irq_level;
    uint32_t lists;

    /* properties */
    uint64_t ssca_base;
    bool trace;
};

typedef struct {
    hwaddr addr;
    uint32_t stride, w, h, fmt;
} Gm2dSurf;

static uint32_t r32(NvtGm2dState *s, hwaddr off)
{
    return off < sizeof(s->regs) ? s->regs[off / 4] : 0;
}

static int fmt_bpp(uint32_t fmt)
{
    switch (fmt) {
    case 0: case 1: case 2: case 3:
        return 4;
    case 4: case 5: case 6: case FMT_UYVY:
        return 2;
    default:
        return 0;
    }
}

/* a row's bytes: UYVY pixels come in pairs, an odd row ends in a whole one */
static uint64_t row_bytes(uint32_t fmt, uint32_t w)
{
    return (uint64_t)(fmt == FMT_UYVY ? ROUND_UP(w, 2) : w) * fmt_bpp(fmt);
}

static uint8_t clamp8(int v)
{
    return v < 0 ? 0 : v > 255 ? 255 : v;
}

static void rgb_to_yuv(const uint8_t *argb, uint8_t *yuv)
{
    int r = argb[1], g = argb[2], b = argb[3];

    yuv[0] = clamp8(((66 * r + 129 * g + 25 * b + 128) >> 8) + 16);
    yuv[1] = clamp8(((-38 * r - 74 * g + 112 * b + 128) >> 8) + 128);
    yuv[2] = clamp8(((112 * r - 94 * g - 18 * b + 128) >> 8) + 128);
}

static void yuv_to_rgb(const uint8_t *yuv, uint8_t *argb)
{
    int c = yuv[0] - 16, d = yuv[1] - 128, e = yuv[2] - 128;

    argb[0] = 255;
    argb[1] = clamp8((298 * c + 409 * e + 128) >> 8);
    argb[2] = clamp8((298 * c - 100 * d - 208 * e + 128) >> 8);
    argb[3] = clamp8((298 * c + 516 * d + 128) >> 8);
}

static bool mem_rd(hwaddr a, void *buf, int len)
{
    return address_space_read(&address_space_memory, a,
                              MEMTXATTRS_UNSPECIFIED, buf, len) == MEMTX_OK;
}

static void mem_wr(hwaddr a, const void *buf, int len)
{
    address_space_write(&address_space_memory, a, MEMTXATTRS_UNSPECIFIED,
                        buf, len);
}

/* a pixel as A, R, G, B; UYVY also gives its Y, U, V.  False: a bus error */
static bool px_get(const Gm2dSurf *f, uint32_t x, uint32_t y, uint8_t *argb,
                   uint8_t *yuv)
{
    hwaddr a = f->addr + (hwaddr)y * f->stride;
    uint8_t b[4];
    uint32_t v;

    switch (f->fmt) {
    case FMT_UYVY:
        if (!mem_rd(a + (x & ~1u) * 2, b, 4)) {
            return false;
        }
        yuv[0] = b[x & 1 ? 3 : 1];
        yuv[1] = b[0];
        yuv[2] = b[2];
        yuv_to_rgb(yuv, argb);
        return true;
    case 4: case 5: case 6:
        if (!mem_rd(a + x * 2, b, 2)) {
            return false;
        }
        v = b[0] | b[1] << 8;
        if (f->fmt == 4) {
            argb[0] = 255;
            argb[1] = ((v >> 11) & 31) << 3 | ((v >> 13) & 7);
            argb[2] = ((v >> 5) & 63) << 2 | ((v >> 9) & 3);
            argb[3] = (v & 31) << 3 | ((v >> 2) & 7);
        } else if (f->fmt == 5) {
            argb[0] = v & 0x8000 ? 255 : 0;
            argb[1] = ((v >> 10) & 31) << 3 | ((v >> 12) & 7);
            argb[2] = ((v >> 5) & 31) << 3 | ((v >> 7) & 7);
            argb[3] = (v & 31) << 3 | ((v >> 2) & 7);
        } else {                                /* RGBA4444 */
            argb[1] = ((v >> 12) & 15) * 17;
            argb[2] = ((v >> 8) & 15) * 17;
            argb[3] = ((v >> 4) & 15) * 17;
            argb[0] = (v & 15) * 17;
        }
        break;
    default:
        if (!mem_rd(a + x * 4, b, 4)) {
            return false;
        }
        v = ldl_le_p(b);
        if (f->fmt >= 2) {                      /* XRGB / ARGB */
            argb[0] = f->fmt == 3 ? v >> 24 : 255;
            argb[1] = v >> 16;
            argb[2] = v >> 8;
            argb[3] = v;
        } else {                                /* RGBX / RGBA */
            argb[1] = v >> 24;
            argb[2] = v >> 16;
            argb[3] = v >> 8;
            argb[0] = f->fmt == 1 ? v : 255;
        }
        break;
    }
    rgb_to_yuv(argb, yuv);
    return true;
}

static void px_put(const Gm2dSurf *f, uint32_t x, uint32_t y,
                   const uint8_t *argb, const uint8_t *yuv)
{
    hwaddr a = f->addr + (hwaddr)y * f->stride;
    uint8_t b[4];
    uint32_t v;

    switch (f->fmt) {
    case FMT_UYVY:
        if (x & 1) {
            mem_wr(a + x * 2 + 1, &yuv[0], 1);
        } else {
            b[0] = yuv[1];
            b[1] = yuv[0];
            b[2] = yuv[2];
            mem_wr(a + x * 2, b, 3);
        }
        return;
    case 4:
        v = (argb[1] >> 3) << 11 | (argb[2] >> 2) << 5 | argb[3] >> 3;
        break;
    case 5:
        v = (argb[0] >= 128) << 15 | (argb[1] >> 3) << 10 |
            (argb[2] >> 3) << 5 | argb[3] >> 3;
        break;
    case 6:
        v = (argb[1] >> 4) << 12 | (argb[2] >> 4) << 8 |
            (argb[3] >> 4) << 4 | argb[0] >> 4;
        break;
    case 0: case 1:
        v = (uint32_t)argb[1] << 24 | argb[2] << 16 | argb[3] << 8 |
            (f->fmt == 1 ? argb[0] : 0xFF);
        stl_le_p(b, v);
        mem_wr(a + x * 4, b, 4);
        return;
    default:
        v = (uint32_t)(f->fmt == 3 ? argb[0] : 0xFF) << 24 | argb[1] << 16 |
            argb[2] << 8 | argb[3];
        stl_le_p(b, v);
        mem_wr(a + x * 4, b, 4);
        return;
    }
    b[0] = v;
    b[1] = v >> 8;
    mem_wr(a + x * 2, b, 2);
}

/* DirectFB blend factor f for channel k (0 alpha) */
static uint32_t factor(uint32_t f, int k, const uint8_t *s, const uint8_t *d)
{
    switch (f) {
    case 1: return 0;
    case 2: return 255;
    case 3: return s[k];
    case 4: return 255 - s[k];
    case 5: return s[0];
    case 6: return 255 - s[0];
    case 7: return d[0];
    case 8: return 255 - d[0];
    case 9: return d[k];
    case 10: return 255 - d[k];
    default: return 255;
    }
}

static bool in_clip(NvtGm2dState *s, const Gm2dSurf *t, int x, int y)
{
    uint32_t mn = r32(s, R_CLIPMIN), mx = r32(s, R_CLIPMAX);

    return x >= (int)(mn & 0xFFFF) && y >= (int)(mn >> 16) &&
           x < (int)(mx & 0xFFFF) && y < (int)(mx >> 16) &&
           x < (int)t->w && y < (int)t->h && x >= 0 && y >= 0;
}

/* one pixel of an operation: blended with the target unless SRCCOPY */
static void plot(NvtGm2dState *s, const Gm2dSurf *t, int x, int y,
                 const uint8_t *argb, const uint8_t *yuv)
{
    uint32_t bl = r32(s, R_BLEND), fs = bl & 0xFFFF, fd = bl >> 16;
    uint8_t d[4], dy[3], o[4], oy[3];
    int k;

    if (!in_clip(s, t, x, y)) {
        return;
    }
    if ((fs == 2 && fd == 1) || bl == 0) {
        px_put(t, x, y, argb, yuv);
        return;
    }
    if (!px_get(t, x, y, d, dy)) {
        qemu_log_mask(LOG_GUEST_ERROR, "nvt-gm2d: target read failed at "
                      "(%d, %d)\n", x, y);
        return;
    }
    for (k = 0; k < 4; k++) {
        o[k] = MIN((argb[k] * factor(fs, k, argb, d) +
                    d[k] * factor(fd, k, argb, d) + 127) / 255, 255);
    }
    rgb_to_yuv(o, oy);
    px_put(t, x, y, o, oy);
}

static bool target(NvtGm2dState *s, Gm2dSurf *t)
{
    t->addr = r32(s, R_BAR);
    t->stride = r32(s, R_STRIDE);
    t->w = r32(s, R_RESOL) & 0xFFFF;
    t->h = r32(s, R_RESOL) >> 16;
    t->fmt = r32(s, R_MODE) & 0xF;
    if (!fmt_bpp(t->fmt)) {
        qemu_log_mask(LOG_UNIMP, "nvt-gm2d: target format %u\n", t->fmt);
        return false;
    }
    return t->addr && t->w && t->h && t->stride >= row_bytes(t->fmt, t->w);
}

static void gm2d_draw(NvtGm2dState *s)
{
    uint32_t cmd = r32(s, R_DRAW_CMD), c = r32(s, R_COLOR);
    int x0 = r32(s, R_START) & 0xFFFF, y0 = r32(s, R_START) >> 16;
    int x1 = r32(s, R_END) & 0xFFFF, y1 = r32(s, R_END) >> 16;
    uint8_t argb[4] = { c, c >> 24, c >> 16, c >> 8 }, yuv[3];  /* RGBA */
    Gm2dSurf t;
    int x, y;

    if (!target(s, &t)) {
        return;
    }
    rgb_to_yuv(argb, yuv);
    switch (cmd & 0xF) {
    case 1: {                                   /* Bresenham, both ends */
        int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
        int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1, e = dx + dy, e2;

        for (;;) {
            plot(s, &t, x0, y0, argb, yuv);
            if (x0 == x1 && y0 == y1) {
                break;
            }
            e2 = 2 * e;
            if (e2 >= dy) {
                e += dy;
                x0 += sx;
            }
            if (e2 <= dx) {
                e += dx;
                y0 += sy;
            }
        }
        break;
    }
    case 2: {
        /* only what the target and the clip window can take */
        uint32_t mn = r32(s, R_CLIPMIN), mx = r32(s, R_CLIPMAX);
        int xa = MAX(MIN(x0, x1), (int)(mn & 0xFFFF));
        int ya = MAX(MIN(y0, y1), (int)(mn >> 16));
        int xb = MIN(MIN(MAX(x0, x1), (int)(mx & 0xFFFF) - 1), (int)t.w - 1);
        int yb = MIN(MIN(MAX(y0, y1), (int)(mx >> 16) - 1), (int)t.h - 1);

        for (y = ya; y <= yb; y++) {
            for (x = xa; x <= xb; x++) {
                plot(s, &t, x, y, argb, yuv);
            }
        }
        break;
    }
    case 3:
        plot(s, &t, x0, y0, argb, yuv);
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "nvt-gm2d: draw command 0x%x\n", cmd);
    }
}

static void gm2d_blit(NvtGm2dState *s)
{
    uint32_t cmd = r32(s, R_BLIT_CMD), rot = (cmd >> 20) & 7;
    bool scaled = cmd & (0xFu << 23);
    int ax = r32(s, R_DSTXY) & 0xFFFF, ay = r32(s, R_DSTXY) >> 16;
    uint32_t xfn = 1u << 14, yfn = 1u << 14, w, h, i, j;
    uint8_t argb[4], yuv[3];
    Gm2dSurf t, f;
    int dx, dy;

    if (!target(s, &t)) {
        return;
    }
    f.addr = r32(s, R_SRCADDR);
    f.stride = r32(s, R_SRCSTRIDE);
    f.w = r32(s, R_SRCRESOL) & 0xFFFF;
    f.h = r32(s, R_SRCRESOL) >> 16;
    f.fmt = cmd & 0xF;
    if (!fmt_bpp(f.fmt) || rot > 5) {
        qemu_log_mask(LOG_UNIMP, "nvt-gm2d: blit command 0x%x\n", cmd);
        return;
    }
    if (!f.addr || !f.w || !f.h) {
        return;
    }
    if (f.stride < row_bytes(f.fmt, f.w)) {
        qemu_log_mask(LOG_GUEST_ERROR, "nvt-gm2d: source stride %u < a %u "
                      "pixel row\n", f.stride, f.w);
        return;
    }
    w = f.w;
    h = f.h;
    if (scaled) {
        w = r32(s, R_DSTSIZE) & 0xFFFF;
        h = r32(s, R_DSTSIZE) >> 16;
        xfn = r32(s, R_XFN);
        yfn = r32(s, R_YFN);
    }
    for (j = 0; j < h; j++) {
        uint32_t sy = MIN(((uint64_t)j * yfn) >> 14, f.h - 1);

        for (i = 0; i < w; i++) {
            uint32_t sx = MIN(((uint64_t)i * xfn) >> 14, f.w - 1);

            switch (rot) {
            case 1:
                dx = ax + j, dy = ay - i;
                break;
            case 2:
                dx = ax - i, dy = ay - j;
                break;
            case 3:
                dx = ax - j, dy = ay + i;
                break;
            case 4:
                dx = ax - i, dy = ay + j;
                break;
            case 5:
                dx = ax + i, dy = ay - j;
                break;
            default:
                dx = ax + i, dy = ay + j;
                break;
            }
            if (!px_get(&f, sx, sy, argb, yuv)) {
                qemu_log_mask(LOG_GUEST_ERROR, "nvt-gm2d: source read failed "
                              "at (%u, %u)\n", sx, sy);
                return;
            }
            plot(s, &t, dx, dy, argb, yuv);
        }
    }
}

static void gm2d_reg_write(NvtGm2dState *s, uint32_t off, uint32_t val)
{
    if (off >= sizeof(s->regs)) {
        return;
    }
    s->regs[off / 4] = val;
    if (off == R_DRAW_CMD) {
        gm2d_draw(s);
    } else if (off == R_BLIT_CMD) {
        gm2d_blit(s);
    }
}

static void gm2d_run_list(NvtGm2dState *s)
{
    hwaddr a = r32(s, R_CMDADDR);
    uint32_t n = MIN(r32(s, R_CMDSIZE), LL_MAX_WORDS), i, w[2], off;
    uint8_t b[4];

    s->lists++;
    for (i = 0; i + 1 < n; i += 2, a += 8) {
        if (address_space_read(&address_space_memory, a,
                               MEMTXATTRS_UNSPECIFIED, w, sizeof(w))) {
            qemu_log_mask(LOG_GUEST_ERROR, "nvt-gm2d: list at 0x%" HWADDR_PRIx
                          " unreadable\n", a);
            break;
        }
        w[0] = le32_to_cpu(w[0]);
        w[1] = le32_to_cpu(w[1]);
        if (s->trace) {
            qemu_log("nvt-gm2d: list %u %08x %08x\n", s->lists, w[0], w[1]);
        }
        off = w[0] & LL_OFF_MASK;
        if (off >= LL_SSCA) {
            stl_le_p(b, w[1]);
            address_space_write(&address_space_memory,
                                s->ssca_base + (off - LL_SSCA),
                                MEMTXATTRS_UNSPECIFIED, b, 4);
        } else if (off != 0x80) {
            gm2d_reg_write(s, off, w[1]);
        }
    }
    timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 20 * SCALE_US);
}

static void gm2d_done(void *opaque)
{
    NvtGm2dState *s = opaque;

    s->irq_level = true;
    qemu_irq_raise(s->irq);
}

static uint64_t gm2d_read(void *opaque, hwaddr off, unsigned size)
{
    NvtGm2dState *s = opaque;

    switch (off) {
    case R_IDREG:
        return GM2D_ID;
    case R_STATUS:
        return timer_pending(s->timer) ? 1 : 0;
    default:
        return r32(s, off & ~3);
    }
}

static void gm2d_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    NvtGm2dState *s = opaque;

    off &= ~3;
    switch (off) {
    case R_INTERRUPT:
        s->regs[off / 4] = val;
        if (val & 2) {
            s->irq_level = false;
            qemu_irq_lower(s->irq);
        }
        break;
    case R_CMDSIZE:
        s->regs[off / 4] = val;
        gm2d_run_list(s);
        break;
    case R_IDREG:
    case R_STATUS:
        break;
    default:
        gm2d_reg_write(s, off, val);
    }
}

static const MemoryRegionOps gm2d_ops = {
    .read = gm2d_read,
    .write = gm2d_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void gm2d_reset(DeviceState *dev)
{
    NvtGm2dState *s = NVT_GM2D(dev);

    timer_del(s->timer);
    memset(s->regs, 0, sizeof(s->regs));
    s->irq_level = false;
    qemu_irq_lower(s->irq);
}

static void gm2d_init(Object *obj)
{
    NvtGm2dState *s = NVT_GM2D(obj);

    memory_region_init_io(&s->iomem, obj, &gm2d_ops, s, TYPE_NVT_GM2D,
                          GM2D_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, gm2d_done, s);
}

static const Property gm2d_properties[] = {
    DEFINE_PROP_UINT64("ssca-base", NvtGm2dState, ssca_base, 0xFD500000),
    DEFINE_PROP_BOOL("trace", NvtGm2dState, trace, false),
};

static const VMStateDescription vmstate_gm2d = {
    .name = TYPE_NVT_GM2D,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, NvtGm2dState, GM2D_NREGS),
        VMSTATE_TIMER_PTR(timer, NvtGm2dState),
        VMSTATE_BOOL(irq_level, NvtGm2dState),
        VMSTATE_END_OF_LIST()
    },
};

static void gm2d_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, gm2d_reset);
    device_class_set_props(dc, gm2d_properties);
    dc->vmsd = &vmstate_gm2d;
}

static const TypeInfo gm2d_info = {
    .name           = TYPE_NVT_GM2D,
    .parent         = TYPE_SYS_BUS_DEVICE,
    .instance_size  = sizeof(NvtGm2dState),
    .instance_init  = gm2d_init,
    .class_init     = gm2d_class_init,
};

static void gm2d_register_types(void)
{
    type_register_static(&gm2d_info);
}

type_init(gm2d_register_types)
