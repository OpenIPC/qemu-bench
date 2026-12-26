/*
 * SigmaStar Ifado and infinity6 overlays: the graphics planes (GOP) and cover
 * windows that MI_RGN puts on the scaler's outputs and on the encoder's
 * pictures.
 *
 * The registers are those of the HAL in sstar_mi.ko (HAL_RGN_GOP_* and
 * HAL_RGN_MFF_*), 16 bits on a 4-byte stride; r is a register of the bank.
 *
 * A GOP is two banks: 0x1231 / 0x1232 for the scaler, 0x1683 / 0x1684 for
 * the encoder.
 *   r00  bit 0 reset, bit 10 YUV output, bit 11 colour key, bit 15 alpha
 *        inverted
 *   r03  palette data G << 8 | B      r04  A << 8 | R
 *   r05  palette index [7:0], bit 8 stores the entry, bit 15 CPU access
 *   r24  colour key G << 8 | B        r25  R
 *   r30 / r31  the picture's width and height
 *   r48  bit 0 (encoder) one picture's trigger, [6:4] the codec
 * and four windows (GWIN) in the second bank, 8 registers apart 0x10:
 *   +0   bit 0 enable, bit 1 the pixel's own alpha, [7:4] format, [13:8]
 *        palette bank                 +1 / +2  buffer, in 16-byte units
 *   +3 / +4  first and last column    +5 / +6  first and last row
 *   +7   line stride in 16-byte units
 *   +8   constant alpha, ARGB1555's alpha for a 0 bit;  +9 for a 1 bit
 *
 * The scaler has one GOP for its three outputs: 0x121A r6C names the port,
 * 0x121A r60 bit 0 / r64 bit 0 / 0x123A r10 bit 0 turn it on there.  Each
 * port has four cover windows of its own: +0 bit 0 enable, +1 / +2 columns
 * and +3 / +4 rows (the end is the first one not covered), +5 V | Y << 8,
 * +6 U.
 *
 * The encoder's covers and frames are sixteen windows in memory, bank
 * 0x1687:
 *   r08  bit 0 enable, bit 4 windows from memory, [15:8] how many
 *   r09  a bit per window: filled; else a frame
 *   r10..r13  frame thickness - 1, r20..r23 palette index, 4 bits each
 *   r36 / r37  the windows, in 16-byte units, 32 bytes each: the corners
 *        (bottom right, top right, bottom left, top left), sine and cosine
 *        at 0x14, the rectangle, ends included, at 0x18
 *   r50 + 2 * i  U << 8 | Y, V: the palette
 *
 * infinity6e and infinity6b0 ("i6e") have the same plane with a third bank,
 * four more windows, and none for the encoder (HalGop*, HalOsd* and HalCover*
 * in mhal.ko):
 *   infinity6e   0x1231, 0x1234, 0x1237.  0x1218 r03 [5:4] says where the
 *                first two go: 0 ports 0 and 1, 1 ports 0 and 2, 2 ports 1
 *                and 2; [7:6] the third: 0 DIVP, 1 port 2, 2 LDC
 *   infinity6b0  0x1231, 0x1234, 0x1237, 0x1220: ports 0, 1, 2 and the DIVP
 *                ("fixed-bind")
 * 0x121A r60 / r64 / r68 bit 0 turn the plane on at a port, 0x123A r10 bit 0
 * at the DIVP.  The covers are at 0x122D r08 and r48, 0x122E r08 and 0x123D
 * r08.  The colour key is a colour for palette formats too: a stock camera
 * gives its background's.  r7F latches a bank's registers for the next frame;
 * here a write is seen at once.
 *
 * infinity6c ("i6c", HalGop* and HalCover* in mi_rgn.ko) has infinity6e's
 * plane twice, three banks each: 0x1281 for the scaler and 0x1687 for the
 * encoder.  0x1210 r0F [11:9] names the scaler's port, 0 to 3 (7: the LDC),
 * and r50 bit 0 of bank 0x1215 + port turns it on there; the port's covers
 * are at r20 of the same bank.  The encoder's is set by a command list that
 * comes with each picture (sstar-wave5).  A stock camera has one I2 window
 * over the whole picture on each, its second stream's on the scaler and its
 * 4K stream's on the encoder.  Two more, for the JPEG encoder at 0x1235 and
 * 0x1239, are not modelled: nothing seen uses them.
 *
 * Ifliegen ("ifliegen", HAL_RGN_GOP_Sc*, _Ven*, _Jpe* and HAL_RGN_MFF_*):
 *   the scaler   one plane of one window, bank 0x1281: r00 as above, key at
 *                r01 / r02 (bit 15 on), palette port r08-r0A, the window's
 *                format r10, alpha r11 (a 0 bit's low, a 1 bit's high), size
 *                r12 / r13, stride r14, buffer r15 / r16, place r18-r1B.
 *                0x1210 r0F [11:9] is the port, 0x1215 + port r50 bit 0
 *                turns it on there, and four covers are at r20 of the same
 *                bank, their colour U << 8 | Y, then V.
 *   the encoder  "GE": eight windows and sixteen covers, set for each picture
 *                by a list of value / register pairs that goes with the
 *                encode command (sstar_gop_ge).
 *   JPEG         the plane of Ifado's encoder, at bank 0x1235.
 *
 * How the hardware rounds a blend is not known: these are plain weighted
 * means, with full-range BT.601 for the RGB of a window and the higher window
 * on top.  The lowest bits are a palette format's first pixel: a stock
 * MC-J10's I2 plane, read from memory, is legible only that way.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "hw/misc/sstar-gop.h"
#include "hw/misc/sstar-riu.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"

#define TYPE_SSTAR_GOP "sstar-gop"
OBJECT_DECLARE_SIMPLE_TYPE(SstarGopState, SSTAR_GOP)

enum { GOP_SCL, GOP_VENC, GOP_JPE, GOPS };

#define GOP_REGS        0x180       /* three banks; Ifado has two */
#define GOP_REGS_IFADO  0x100
#define R_CTRL          0x00
#define   CTRL_KEY      (1 << 11)
#define   CTRL_INVERT   (1 << 15)
#define R_PAL_GB        0x03
#define   PAL_STORE     (1 << 8)     /* the third of the palette's registers */
#define R_KEY_GB        0x24
#define R_KEY_R         0x25
#define R_ENC           0x48
#define   ENC_TRIGGER   (1 << 0)
#define R_GWIN(n)       (0x80 + (n) / 4 * 0x80 + (n) % 4 * 0x10)
#define GWINS           8
#define GWINS_IFADO     4
#define   GWIN_X_OFFSET 0x3F00      /* in +8 */
#define GOP_MAX_LINE    (8192 * 4)

#define BANK_SCL_GOP    0x121A
#define BANK_SCL_GOP2   0x123A
#define BANK_VENC_MFF   0x1687
#define BANK_SC_TOP     0x1218
#define R_BIND          0x03
#define I6E_GOPS        4
#define BANK_I6C_PORT   0x1215      /* one a port */
#define I6C_PORTS       4
#define R_I6C_COVER     0x20
#define R_I6C_OSD       0x50
#define BANK_I6C_TOP    0x1210
#define R_I6C_BIND      0x0F
#define MFF_WINDOWS     16

/* Ifliegen's plane for the scaler */
#define IFL_KEY_GB      0x01
#define IFL_KEY_R       0x02
#define   IFL_KEY_EN    (1 << 15)
#define IFL_PAL         0x08
#define IFL_WIN         0x10
#define IFL_WIN_ALPHA   0x11
#define IFL_WIN_STRIDE  0x14
#define IFL_WIN_BUF     0x15
#define IFL_WIN_PLACE   0x18
#define IFL_COVER       0x20
#define IFL_PORT_ON     0x50
#define BANK_IFL_PORT(n) (0x1215 + (n))
#define BANK_IFL_TOP    0x1210
#define R_IFL_GOP_PORT  0x0F

/* its encoder's registers, by byte offset */
#define GE_REGS         0x400
#define GE_LIST_MAX     (64 * KiB)
#define GE_MFF          0x10
#define   GE_MFF_MEM    (1 << 9)
#define   GE_MFF_EN     (1 << 11)
#define GE_MFF_BUF      0x14
#define GE_MFF_COLOUR   0x3C
#define GE_PAL_CTRL     0xC0
#define   GE_PAL_MEM    3
#define GE_PAL_BUF      0xC4
#define GE_WIN_EN       0xD4
#define GE_WIN_PLACE    0xD8
#define GE_WIN_FORMAT   0x11C
#define GE_WIN_BUF      0x120
#define GE_WIN_STRIDE   0x140
#define GE_WIN_ALPHA    0x150
#define GE_WIN_TYPE     0x160
#define GE_KEY          0x168
#define   GE_KEY_EN     (1 << 6)

/* A plane: its registers and palette, and whether it is a later die's */
typedef struct GopPlane {
    uint16_t regs[GOP_REGS];
    uint32_t palette[256];          /* ARGB */
    bool i6e;
} GopPlane;

struct SstarGopState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    GopPlane p;
    uint32_t index;
    bool i6c;
    bool ifliegen;
    bool fixed_bind;
    SstarRiuState *riu;
};

static SstarGopState *gops[GOPS];
static SstarGopState *i6e_gops[I6E_GOPS];

typedef struct Yuva {
    int y, u, v, a;
} Yuva;

static Yuva gop_yuva(uint32_t argb)
{
    int a = argb >> 24, r = (argb >> 16) & 0xFF;
    int g = (argb >> 8) & 0xFF, b = argb & 0xFF;

    return (Yuva) {
        .y = (77 * r + 150 * g + 29 * b + 128) >> 8,
        .u = CLAMP(((-43 * r - 85 * g + 128 * b + 128) >> 8) + 128, 0, 255),
        .v = CLAMP(((128 * r - 107 * g - 21 * b + 128) >> 8) + 128, 0, 255),
        .a = a,
    };
}

static uint32_t rgb_bits(uint32_t v, int rb, int gb, int bb)
{
    uint32_t b = v & ((1 << bb) - 1), g = (v >> bb) & ((1 << gb) - 1);
    uint32_t r = (v >> (bb + gb)) & ((1 << rb) - 1);

    r = (r << (8 - rb)) | (r >> (2 * rb - 8));
    g = (g << (8 - gb)) | (g >> (2 * gb - 8));
    b = (b << (8 - bb)) | (b >> (2 * bb - 8));
    return r << 16 | g << 8 | b;
}

static int gop_bpp(int format)
{
    static const uint8_t bpp[] = { 8, 4, 2, 16, 16, 16, 32 };

    return format < ARRAY_SIZE(bpp) ? bpp[format] : 0;
}

static uint32_t gop_pixel(const GopPlane *s, const uint16_t *win, int format,
                          const uint8_t *line, uint32_t x)
{
    bool pixel_alpha = win[0] & 2;
    uint32_t alpha = win[8] & 0xFF, v, key, c;
    int bpp = gop_bpp(format);

    switch (bpp) {
    case 32:
        v = ldl_le_p(line + x * 4);
        break;
    case 16:
        v = lduw_le_p(line + x * 2);
        break;
    default:
        v = (line[x * bpp / 8] >> (x * bpp % 8)) & ((1 << bpp) - 1);
        break;
    }
    switch (format) {
    case 3:
        c = key = rgb_bits(v, 5, 5, 5);
        alpha = pixel_alpha ? win[v & 0x8000 ? 9 : 8] & 0xFF : alpha;
        break;
    case 4:
        c = key = rgb_bits(v, 4, 4, 4);
        alpha = pixel_alpha ? (v >> 12) * 17 : alpha;
        break;
    case 5:
        c = key = rgb_bits(v, 5, 6, 5);
        alpha = pixel_alpha ? 0xFF : alpha;
        break;
    case 6:
        c = key = v & 0xFFFFFF;
        alpha = pixel_alpha ? v >> 24 : alpha;
        break;
    default:
        c = s->palette[(v + (((win[0] >> 8) & 0x3F) << bpp)) & 0xFF];
        key = s->i6e ? c & 0xFFFFFF : v * 0x010101;
        alpha = pixel_alpha ? c >> 24 : alpha;
        break;
    }
    if (s->regs[R_CTRL] & CTRL_INVERT) {
        alpha = 0xFF - alpha;
    }
    if ((s->regs[R_CTRL] & CTRL_KEY) &&
        key == ((s->regs[R_KEY_R] & 0xFFu) << 16 | s->regs[R_KEY_GB])) {
        alpha = 0;
    }
    return alpha << 24 | (c & 0xFFFFFF);
}

/* Which bytes of a palette format's line hold transparent pixels alone */
static void gop_clear_bytes(const GopPlane *s, const uint16_t *win, int format,
                            int bpp, bool *clear)
{
    uint32_t v, x;

    for (v = 0; v < 256; v++) {
        uint8_t byte = v;

        clear[v] = true;
        for (x = 0; x < 8 / bpp; x++) {
            if (gop_pixel(s, win, format, &byte, x) >> 24) {
                clear[v] = false;
            }
        }
    }
}

static uint8_t blend(int under, int over, int alpha, int full)
{
    return (under * (full - alpha) + over + full / 2) / full;
}

static void gop_window(const GopPlane *s, const uint16_t *win,
                       const SstarNv12 *p)
{
    int format = (win[0] >> 4) & 0xF, bpp = gop_bpp(format), i;
    uint64_t base = ((uint64_t)win[2] << 16 | win[1]) << 4;
    uint32_t stride = (win[7] & 0x7FFF) << 4;
    uint32_t x0 = win[3], x1 = MIN(win[4], p->w - 1);
    uint32_t y0 = win[5], y1 = MIN(win[6], p->h - 1), x, y, bytes;
    bool clear[256] = { false }, drawn = false;
    g_autofree uint8_t *line = NULL;
    g_autofree int32_t *sum = NULL;

    /* a picture of no rows or columns: x1, y1 have wrapped */
    if (!p->w || !p->h ||
        !(win[0] & 1) || !bpp || !base || x0 > x1 || y0 > y1) {
        return;
    }
    bytes = DIV_ROUND_UP((x1 - x0 + 1) * bpp, 8);
    if (bytes > GOP_MAX_LINE) {
        return;
    }
    if (s->i6e && (win[8] & GWIN_X_OFFSET)) {
        qemu_log_mask(LOG_UNIMP, "sstar-gop: a window's x offset\n");
    }
    if (bpp <= 8) {
        gop_clear_bytes(s, win, format, bpp, clear);
    }
    line = g_malloc(bytes);
    sum = g_new0(int32_t, (p->w / 2 + 1) * 3);
    for (y = y0; y <= y1; y++) {
        uint64_t at = base + (uint64_t)(y - y0) * stride;

        if (s->i6e) {
            sstar_miu_rw(at, line, bytes, false);
        } else {
            sstar_miu_rw_cpu(at, line, bytes, false);
        }
        for (x = x0; x <= x1; x++) {
            uint8_t *to = p->y + (size_t)y * p->y_stride + x;
            int32_t *t = sum + x / 2 * 3;
            Yuva c;

            if (bpp <= 8 && (x - x0) % (8 / bpp) == 0 &&
                clear[line[(x - x0) * bpp / 8]]) {
                x += 8 / bpp - 1;
                continue;
            }
            c = gop_yuva(gop_pixel(s, win, format, line, x - x0));
            drawn = true;
            *to = blend(*to, c.y * c.a, c.a, 255);
            t[0] += c.a;
            t[1] += c.a * c.u;
            t[2] += c.a * c.v;
        }
        if ((!(y & 1) && y != y1) || !drawn) {
            continue;
        }
        drawn = false;
        for (x = x0 / 2; x <= x1 / 2 && x < p->w / 2 && y / 2 < p->h / 2;
             x++) {
            uint8_t *to = p->uv + (size_t)(y / 2) * p->uv_stride + x * 2;

            for (i = 0; i < 2; i++) {
                to[i] = blend(to[i], sum[x * 3 + 1 + i], sum[x * 3], 4 * 255);
            }
        }
        memset(sum, 0, (p->w / 2 + 1) * 3 * sizeof(*sum));
    }
}

static void gop_blend(const GopPlane *s, const SstarNv12 *p)
{
    int n;

    for (n = 0; n < (s->i6e ? GWINS : GWINS_IFADO); n++) {
        gop_window(s, &s->regs[R_GWIN(n)], p);
    }
}

static void put_yuv(const SstarNv12 *p, uint32_t x, uint32_t y,
                    const uint8_t *yuv)
{
    uint8_t *uv = p->uv + (size_t)(y / 2) * p->uv_stride + (x & ~1);

    p->y[(size_t)y * p->y_stride + x] = yuv[0];
    if (!((x | y) & 1) && x + 1 < p->w && y + 1 < p->h) {
        uv[0] = yuv[1];
        uv[1] = yuv[2];
    }
}

/* The four cover windows whose registers start at @reg */
static void cover_blend(SstarRiuState *riu, uint32_t bank, uint32_t reg,
                        bool y_low, const SstarNv12 *p)
{
    uint16_t r[7];
    uint32_t x, y;
    int n, i;

    for (n = 0; n < 4; n++) {
        for (i = 0; i < ARRAY_SIZE(r); i++) {
            r[i] = sstar_riu_get(riu, bank, reg + n * 8 + i);
        }
        if (r[0] & 1) {
            const uint8_t vy[] = { r[5] >> 8, r[6], r[5] };
            const uint8_t uy[] = { r[5], r[5] >> 8, r[6] };
            const uint8_t *yuv = y_low ? uy : vy;

            for (y = r[3] & 0x1FFF; y < MIN(r[4] & 0x1FFF, p->h); y++) {
                for (x = r[1] & 0x1FFF; x < MIN(r[2] & 0x1FFF, p->w); x++) {
                    put_yuv(p, x, y, yuv);
                }
            }
        }
    }
}

typedef struct GopOsd {
    uint32_t cover_bank, cover, bank, reg;
} GopOsd;

static const GopOsd scl_osd[] = {
    { 0x122D, 0x08, BANK_SCL_GOP, 0x60 },
    { 0x122D, 0x48, BANK_SCL_GOP, 0x64 },
    { 0x123D, 0x08, BANK_SCL_GOP2, 0x10 },
};

/* Where the four covers and the switch of the scaler's @port are */
static bool scl_port_osd(SstarGopState *s, int port, GopOsd *osd)
{
    if (s && (s->i6c || s->ifliegen) && port < I6C_PORTS) {
        *osd = (GopOsd) {
            BANK_I6C_PORT + port, R_I6C_COVER, BANK_I6C_PORT + port, R_I6C_OSD,
        };
        return true;
    }
    if (s && !s->i6c && port < ARRAY_SIZE(scl_osd)) {
        *osd = scl_osd[port];
        return true;
    }
    return false;
}

static bool scl_gop_on(SstarGopState *s, int port)
{
    if (s->i6c) {
        return (sstar_riu_get(s->riu, BANK_I6C_PORT + port, R_I6C_OSD) & 1) &&
               ((sstar_riu_get(s->riu, BANK_I6C_TOP, R_I6C_BIND) >> 9) & 7) ==
               port;
    }
    return (sstar_riu_get(s->riu, scl_osd[port].bank, scl_osd[port].reg) & 1) &&
           (sstar_riu_get(s->riu, BANK_SCL_GOP, 0x6C) & 3) == port;
}

/* Ifliegen: is the plane on at the port, are there covers */
static bool ifl_gop_on(SstarGopState *s, int port)
{
    return (sstar_riu_get(s->riu, BANK_IFL_PORT(port), IFL_PORT_ON) & 1) &&
           (sstar_riu_get(s->riu, BANK_IFL_TOP, R_IFL_GOP_PORT) >> 9 & 7) ==
           port;
}

static bool ifl_covers_on(SstarGopState *s, int port)
{
    int n;

    for (n = 0; n < 4; n++) {
        if (sstar_riu_get(s->riu, BANK_IFL_PORT(port),
                          IFL_COVER + n * 8) & 1) {
            return true;
        }
    }
    return false;
}

/* Its one window as a plane of the usual layout */
static void ifl_blend(SstarGopState *s, const SstarNv12 *p)
{
    g_autofree GopPlane *g = g_new0(GopPlane, 1);
    const uint16_t *r = s->p.regs;
    uint16_t *win = &g->regs[R_GWIN(0)];

    g->i6e = true;
    memcpy(g->palette, s->p.palette, sizeof(g->palette));
    g->regs[R_CTRL] = (r[R_CTRL] & CTRL_INVERT) |
                      (r[IFL_KEY_R] & IFL_KEY_EN ? CTRL_KEY : 0);
    g->regs[R_KEY_GB] = r[IFL_KEY_GB];
    g->regs[R_KEY_R] = r[IFL_KEY_R] & 0xFF;
    win[0] = r[IFL_WIN];
    win[1] = r[IFL_WIN_BUF];
    win[2] = r[IFL_WIN_BUF + 1];
    memcpy(&win[3], &r[IFL_WIN_PLACE], 4 * sizeof(*win));
    win[7] = r[IFL_WIN_STRIDE];
    win[8] = r[IFL_WIN_ALPHA] & 0xFF;
    win[9] = r[IFL_WIN_ALPHA] >> 8;
    gop_blend(g, p);
}

bool sstar_gop_scl_on(int port)
{
    SstarGopState *s = gops[GOP_SCL];
    GopOsd o;
    int n;

    if (!scl_port_osd(s, port, &o)) {
        return false;
    }
    if (s->ifliegen) {
        return ifl_gop_on(s, port) || ifl_covers_on(s, port);
    }
    for (n = 0; n < 4; n++) {
        if (sstar_riu_get(s->riu, o.cover_bank, o.cover + n * 8) & 1) {
            return true;
        }
    }
    return scl_gop_on(s, port);
}

void sstar_gop_scl(int port, const SstarNv12 *p)
{
    SstarGopState *s = gops[GOP_SCL];
    GopOsd o;

    if (!scl_port_osd(s, port, &o)) {
        return;
    }
    if (s->ifliegen) {
        cover_blend(s->riu, BANK_IFL_PORT(port), IFL_COVER, true, p);
        if (ifl_gop_on(s, port)) {
            ifl_blend(s, p);
        }
        return;
    }
    cover_blend(s->riu, o.cover_bank, o.cover, false, p);
    if (scl_gop_on(s, port)) {
        gop_blend(&s->p, p);
    }
}

static const GopOsd port_osd[SSTAR_GOP_PORTS] = {
    [SSTAR_GOP_PORT0] = { 0x122D, 0x08, BANK_SCL_GOP, 0x60 },
    [SSTAR_GOP_PORT1] = { 0x122D, 0x48, BANK_SCL_GOP, 0x64 },
    [SSTAR_GOP_PORT2] = { 0x122E, 0x08, BANK_SCL_GOP, 0x68 },
    [SSTAR_GOP_DIVP]  = { 0x123D, 0x08, BANK_SCL_GOP2, 0x10 },
};

/* The plane shown at @port, NULL for none */
static SstarGopState *port_gop(int port)
{
    SstarGopState *s = i6e_gops[0];
    const GopOsd *o = &port_osd[port];
    int bind, to[3];
    int n;

    if (!(sstar_riu_get(s->riu, o->bank, o->reg) & 1)) {
        return NULL;
    }
    if (s->fixed_bind) {
        return i6e_gops[port];
    }
    bind = sstar_riu_get(s->riu, BANK_SC_TOP, R_BIND) >> 4;
    to[0] = (bind & 3) == 2 ? SSTAR_GOP_PORT1 : SSTAR_GOP_PORT0;
    to[1] = (bind & 3) ? SSTAR_GOP_PORT2 : SSTAR_GOP_PORT1;
    to[2] = (bind & 0xC) == 0 ? SSTAR_GOP_DIVP :
            (bind & 0xC) == 4 ? SSTAR_GOP_PORT2 : SSTAR_GOP_PORTS;
    for (n = 0; n < ARRAY_SIZE(to); n++) {
        if (to[n] == port) {
            return i6e_gops[n];
        }
    }
    return NULL;
}

/* The rows of a picture @h high that a region at @port touches, or false */
static bool port_rows(int port, uint32_t h, uint32_t *first, uint32_t *end)
{
    const GopOsd *o = &port_osd[port];
    SstarRiuState *riu;
    SstarGopState *s;
    int n;

    if (!i6e_gops[0]) {
        return false;
    }
    riu = i6e_gops[0]->riu;
    *first = h;
    *end = 0;
    for (n = 0; n < 4; n++) {
        uint32_t r = o->cover + n * 8;

        if (sstar_riu_get(riu, o->cover_bank, r) & 1) {
            *first = MIN(*first,
                         sstar_riu_get(riu, o->cover_bank, r + 3) & 0x1FFF);
            *end = MAX(*end,
                       sstar_riu_get(riu, o->cover_bank, r + 4) & 0x1FFF);
        }
    }
    s = port_gop(port);
    for (n = 0; s && n < GWINS; n++) {
        const uint16_t *win = &s->p.regs[R_GWIN(n)];

        if (win[0] & 1) {
            *first = MIN(*first, win[5]);
            *end = MAX(*end, win[6] + 1u);
        }
    }
    *end = MIN(*end, h);
    return *first < *end;
}

bool sstar_gop_port_on(int port)
{
    uint32_t first, end;

    return port_rows(port, UINT32_MAX, &first, &end);
}

void sstar_gop_port(int port, const SstarNv12 *p)
{
    const GopOsd *o = &port_osd[port];
    SstarGopState *s;

    if (!sstar_gop_port_on(port)) {
        return;
    }
    cover_blend(i6e_gops[0]->riu, o->cover_bank, o->cover, false, p);
    s = port_gop(port);
    if (s) {
        gop_blend(&s->p, p);
    }
}

void sstar_gop_port_mem(int port, uint64_t y, uint64_t uv, uint32_t w,
                        uint32_t h, uint32_t stride)
{
    g_autofree uint8_t *luma = NULL, *chroma = NULL;
    uint32_t first, end, r;
    int pass;

    w &= ~1;
    h &= ~1;
    if (!w || stride < w || w > 8192 || h > 8192 ||
        !port_rows(port, h, &first, &end)) {
        return;
    }
    first &= ~1;
    end = ROUND_UP(end, 2);
    luma = g_malloc((size_t)w * h);
    chroma = g_malloc((size_t)w * h / 2);
    for (pass = 0; pass < 2; pass++) {
        for (r = first; r < end; r++) {
            sstar_miu_rw(y + (uint64_t)r * stride, luma + (size_t)r * w, w,
                         pass);
        }
        for (r = first / 2; r < end / 2; r++) {
            sstar_miu_rw(uv + (uint64_t)r * stride, chroma + (size_t)r * w, w,
                         pass);
        }
        if (!pass) {
            sstar_gop_port(port, &(SstarNv12) { luma, chroma, w, w, w, h });
        }
    }
}

/* Twice the area to the right of the edge a -> b, >= 0 inside a quad */
static int64_t edge(const int16_t *a, const int16_t *b, int x, int y)
{
    return (int64_t)(b[0] - a[0]) * (y - a[1]) -
           (int64_t)(b[1] - a[1]) * (x - a[0]);
}

static bool quad_has(const int16_t q[4][2], int x, int y)
{
    int i;

    for (i = 0; i < 4; i++) {
        if (edge(q[i], q[(i + 1) & 3], x, y) < 0) {
            return false;
        }
    }
    return true;
}

static void venc_window(const uint8_t *w, bool filled, int border,
                        const uint8_t *yuv, const SstarNv12 *p)
{
    static const uint8_t corner[] = { 0x0C, 0x04, 0x00, 0x08 };
    bool rect = !lduw_le_p(w + 0x14) && !lduw_le_p(w + 0x16);
    int16_t q[4][2];
    int x, y, i, x0 = INT_MAX, x1 = 0, y0 = INT_MAX, y1 = 0;

    for (i = 0; i < 4; i++) {
        q[i][0] = ldsw_le_p(w + corner[i]);
        q[i][1] = ldsw_le_p(w + corner[i] + 2);
        x0 = MIN(x0, q[i][0]);
        x1 = MAX(x1, q[i][0]);
        y0 = MIN(y0, q[i][1]);
        y1 = MAX(y1, q[i][1]);
    }
    if (rect) {
        x0 = lduw_le_p(w + 0x18);
        y0 = lduw_le_p(w + 0x1A);
        x1 = lduw_le_p(w + 0x1C);
        y1 = lduw_le_p(w + 0x1E);
    }
    for (y = MAX(y0, 0); y <= y1 && y < (int)p->h; y++) {
        for (x = MAX(x0, 0); x <= x1 && x < (int)p->w; x++) {
            if (!rect && !quad_has(q, x, y)) {
                continue;
            }
            if (filled || !rect || x - x0 < border || x1 - x < border ||
                y - y0 < border || y1 - y < border) {
                put_yuv(p, x, y, yuv);
            }
        }
    }
}

static void venc_covers(SstarRiuState *riu, const SstarNv12 *p)
{
    uint16_t ctrl = sstar_riu_get(riu, BANK_VENC_MFF, 0x08);
    uint16_t filled = sstar_riu_get(riu, BANK_VENC_MFF, 0x09);
    uint64_t at = ((uint64_t)sstar_riu_get(riu, BANK_VENC_MFF, 0x37) << 16 |
                   sstar_riu_get(riu, BANK_VENC_MFF, 0x36)) << 4;
    uint8_t w[32];
    int n;

    if (!(ctrl & 1)) {
        return;
    }
    if (!(ctrl & 0x10) || !at) {
        qemu_log_mask(LOG_UNIMP, "sstar-gop: encoder covers without a window "
                      "buffer\n");
        return;
    }
    for (n = 0; n < MIN(ctrl >> 8, MFF_WINDOWS); n++) {
        int shift = n % 4 * 4;
        int c = sstar_riu_get(riu, BANK_VENC_MFF, 0x20 + n / 4) >> shift & 15;
        int border = (sstar_riu_get(riu, BANK_VENC_MFF, 0x10 + n / 4) >>
                      shift & 15) + 1;
        uint16_t uy = sstar_riu_get(riu, BANK_VENC_MFF, 0x50 + 2 * c);
        const uint8_t yuv[] = {
            uy, uy >> 8, sstar_riu_get(riu, BANK_VENC_MFF, 0x51 + 2 * c),
        };

        sstar_miu_rw_cpu(at + n * sizeof(w), w, sizeof(w), false);
        venc_window(w, filled & (1 << n), border, yuv, p);
    }
}

void sstar_gop_venc(const SstarNv12 *p)
{
    SstarGopState *s = gops[GOP_VENC];

    if (!s) {
        return;
    }
    if (!s->i6c) {
        venc_covers(s->riu, p);
    }
    if ((s->p.regs[R_ENC] & ENC_TRIGGER)) {
        s->p.regs[R_ENC] &= ~ENC_TRIGGER;
        gop_blend(&s->p, p);
    }
}

void sstar_gop_jpe(const SstarNv12 *p)
{
    if (gops[GOP_JPE]) {
        gop_blend(&gops[GOP_JPE]->p, p);
    }
}

/* The registers a picture's list leaves: pairs of a value and 0xC000 + reg */
static void ge_run_list(uint64_t list, uint32_t bytes, uint32_t *ge)
{
    uint32_t cmd[2], at;

    for (at = 0; at + sizeof(cmd) <= bytes; at += sizeof(cmd)) {
        uint32_t reg;

        sstar_miu_rw_cpu(list + at, cmd, sizeof(cmd), false);
        reg = le32_to_cpu(cmd[1]) & 0xFFFF;
        if ((reg & 0xF000) == 0xC000 && (reg & 0xFFF) / 4 < GE_REGS) {
            ge[(reg & 0xFFF) / 4] = le32_to_cpu(cmd[0]);
        }
    }
}

void sstar_gop_ge(uint64_t list, uint32_t bytes, const SstarNv12 *p)
{
    g_autofree uint32_t *ge = NULL;
    g_autofree GopPlane *g = NULL;
    uint32_t mff, key;
    uint8_t w[32];
    int n;

    if (!list || !bytes || bytes > GE_LIST_MAX) {
        return;
    }
    ge = g_new0(uint32_t, GE_REGS);
    ge_run_list(list, bytes, ge);

    mff = ge[GE_MFF / 4];
    if ((mff & GE_MFF_EN) && !(mff & GE_MFF_MEM)) {
        qemu_log_mask(LOG_UNIMP, "sstar-gop: encoder covers without a window "
                      "buffer\n");
    } else if (mff & GE_MFF_EN) {
        for (n = 0; n < MIN(mff & 0xFF, MFF_WINDOWS); n++) {
            uint32_t set, c;

            sstar_miu_rw_cpu(((uint64_t)ge[GE_MFF_BUF / 4] << 4) +
                             n * sizeof(w), w, sizeof(w), false);
            set = ldl_le_p(w + 0x10);
            c = ge[GE_MFF_COLOUR / 4 + (set >> 21 & 15)];
            venc_window(w, set >> 29 & 1, (set >> 25 & 15) + 1,
                        (const uint8_t []) { c, c >> 8, c >> 16 }, p);
        }
    }

    if (!ge[GE_WIN_EN / 4]) {
        return;
    }
    g = g_new0(GopPlane, 1);
    g->i6e = true;
    key = ge[GE_KEY / 4];
    g->regs[R_CTRL] = key & GE_KEY_EN ? CTRL_KEY : 0;
    g->regs[R_KEY_GB] = key >> 8;
    g->regs[R_KEY_R] = key >> 24;
    if ((ge[GE_PAL_CTRL / 4] & GE_PAL_MEM) == GE_PAL_MEM) {
        sstar_miu_rw_cpu((uint64_t)ge[GE_PAL_BUF / 4] << 4, g->palette,
                         16 * sizeof(uint32_t), false);
        for (n = 0; n < 16; n++) {
            g->palette[n] = le32_to_cpu(g->palette[n]);
        }
    }
    for (n = 0; n < GWINS; n++) {
        uint16_t *win = &g->regs[R_GWIN(n)];
        uint32_t type = ge[GE_WIN_TYPE / 4 + n / 4] >> (3 - n % 4) * 8;
        uint32_t pair = n & 1 ? 0 : 16;
        uint32_t alpha = ge[GE_WIN_ALPHA / 4 + n / 2] >> pair;
        uint32_t across = ge[GE_WIN_PLACE / 4 + n * 2];
        uint32_t down = ge[GE_WIN_PLACE / 4 + n * 2 + 1];

        if (!(ge[GE_WIN_EN / 4] >> (31 - n * 4) & 1)) {
            continue;
        }
        win[0] = 1 | (type & 0x40 ? 2 : 0) | (type & 0x3F) << 8 |
                 (ge[GE_WIN_FORMAT / 4] >> n * 4 & 0xF) << 4;
        win[1] = ge[GE_WIN_BUF / 4 + n];
        win[2] = ge[GE_WIN_BUF / 4 + n] >> 16;
        win[3] = across >> 16;
        win[4] = across;
        win[5] = down >> 16;
        win[6] = down;
        win[7] = ge[GE_WIN_STRIDE / 4 + n / 2] >> pair;
        win[8] = alpha >> 8 & 0xFF;
        win[9] = alpha & 0xFF;
    }
    gop_blend(g, p);
}

void sstar_gop_run_list(uint64_t start, uint64_t end)
{
    uint32_t cmd[2];

    if (!start || end <= start || end - start > 0x10000) {
        return;
    }
    for (; start < end; start += sizeof(cmd)) {
        uint32_t lo, hi;
        uint16_t mask, v;
        hwaddr a;

        sstar_miu_rw_cpu(start, cmd, sizeof(cmd), false);
        lo = le32_to_cpu(cmd[0]);
        hi = le32_to_cpu(cmd[1]);
        a = SSTAR_RIU_BASE + (hwaddr)(hi & 0xFFFFFF) * 4;
        if ((hi >> 24) != 0x10 || a >= SSTAR_RIU_BASE + SSTAR_RIU_SIZE) {
            continue;
        }
        mask = (lo & 0xFFFF) == 0xFFFF ? 0xFFFF : ~lo;
        v = mask == 0xFFFF ? 0 : address_space_lduw_le(&address_space_memory,
                a, MEMTXATTRS_UNSPECIFIED, NULL);
        address_space_stw_le(&address_space_memory, a,
                             (v & ~mask) | ((lo >> 16) & mask),
                             MEMTXATTRS_UNSPECIFIED, NULL);
    }
}

static uint64_t gop_read(void *opaque, hwaddr off, unsigned size)
{
    SstarGopState *s = opaque;
    uint16_t v = s->p.regs[off >> 2];

    if (off & 2) {
        return 0;
    }
    return off & 1 ? v >> 8 : size == 1 ? v & 0xFF : v;
}

static void gop_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    SstarGopState *s = opaque;
    uint32_t r = off >> 2;
    uint32_t pal = s->ifliegen && s->index == GOP_SCL ? IFL_PAL : R_PAL_GB;
    uint16_t *reg = &s->p.regs[r], old = *reg;

    if (off & 2) {
        return;
    }
    if (size == 1) {
        *reg = off & 1 ? (old & 0xFF) | (val & 0xFF) << 8
                       : (old & 0xFF00) | (val & 0xFF);
    } else {
        *reg = val;
    }
    if (r == pal + 2 && (*reg & ~old & PAL_STORE)) {
        s->p.palette[*reg & 0xFF] = (uint32_t)s->p.regs[pal + 1] << 16 |
                                    s->p.regs[pal];
    }
}

static const MemoryRegionOps gop_ops = {
    .read = gop_read,
    .write = gop_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void gop_reset(DeviceState *dev)
{
    SstarGopState *s = SSTAR_GOP(dev);

    memset(s->p.regs, 0, sizeof(s->p.regs));
    memset(s->p.palette, 0, sizeof(s->p.palette));
}

static void gop_realize(DeviceState *dev, Error **errp)
{
    SstarGopState *s = SSTAR_GOP(dev);

    /* infinity6e's registers, but one plane for each engine as on Ifado */
    s->p.i6e |= s->i6c;
    if (s->index >= (s->p.i6e && !s->i6c ? I6E_GOPS : GOPS) || !s->riu) {
        error_setg(errp, "sstar-gop: bad index, or no riu");
        return;
    }
    memory_region_init_io(&s->iomem, OBJECT(s), &gop_ops, s, TYPE_SSTAR_GOP,
                          (s->p.i6e ? GOP_REGS : GOP_REGS_IFADO) * 4);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->iomem);
    if (s->p.i6e && !s->i6c) {
        i6e_gops[s->index] = s;
    } else {
        gops[s->index] = s;
    }
}

static bool gop_has_bank3(void *opaque)
{
    SstarGopState *s = opaque;

    return s->p.i6e;
}

static const VMStateDescription gop_vmstate_bank3 = {
    .name = TYPE_SSTAR_GOP "/bank3",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = gop_has_bank3,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_SUB_ARRAY(p.regs, SstarGopState, GOP_REGS_IFADO,
                                 GOP_REGS - GOP_REGS_IFADO),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription gop_vmstate = {
    .name = TYPE_SSTAR_GOP,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_SUB_ARRAY(p.regs, SstarGopState, 0, GOP_REGS_IFADO),
        VMSTATE_UINT32_ARRAY(p.palette, SstarGopState, 256),
        VMSTATE_END_OF_LIST()
    },
    .subsections = (const VMStateDescription * const []) {
        &gop_vmstate_bank3,
        NULL
    },
};

static const Property gop_props[] = {
    DEFINE_PROP_UINT32("index", SstarGopState, index, GOP_SCL),
    DEFINE_PROP_BOOL("i6e", SstarGopState, p.i6e, false),
    DEFINE_PROP_BOOL("i6c", SstarGopState, i6c, false),
    DEFINE_PROP_BOOL("ifliegen", SstarGopState, ifliegen, false),
    DEFINE_PROP_BOOL("fixed-bind", SstarGopState, fixed_bind, false),
    DEFINE_PROP_LINK("riu", SstarGopState, riu, TYPE_SSTAR_RIU,
                     SstarRiuState *),
};

static void gop_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    device_class_set_legacy_reset(dc, gop_reset);
    device_class_set_props(dc, gop_props);
    dc->realize = gop_realize;
    dc->vmsd = &gop_vmstate;
}

static const TypeInfo gop_info = {
    .name = TYPE_SSTAR_GOP,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SstarGopState),
    .class_init = gop_class_init,
};

static void gop_register(void)
{
    type_register_static(&gop_info);
}

type_init(gop_register)
