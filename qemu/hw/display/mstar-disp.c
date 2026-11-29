/*
 * MStar/SigmaStar display controller (GOP + display top)
 *
 * The front of the display pipe that feeds the DSI output path. The
 * GOP (Graphic Output Processor) scans a framebuffer plane out of
 * DRAM; the display top generates the frame timing and the vsync
 * interrupt the framebuffer driver waits on.
 *
 * The primary GOP window (WIN0, the RGB plane the vendor fbdev and DRM
 * fbcon use) and the MOP video windows (semi-planar YUV420 surfaces: the
 * boot logo, the NVR's live-view channels) are composited - the GOP over
 * the MOP, opaque but for its transparent colour when keyed - and
 * scanned out to a QEMU console. The
 * display-top vsync interrupt is generated each frame. The UI is
 * composited into the GOP plane by the GE 2D engine (mstar-ge.c); the
 * whole frame is redrawn on every update.
 *
 * GOP registers (16-bit, RIU 4 byte stride), from the previous branch
 * and the mainline mstar DRM driver (``prev``, ``linux``):
 *   0xc0  STRETCH_W   [11:0] stretch window width >> 1, in buffer pixels
 *   0xc4  STRETCH_H   [11:0] stretch window height, in buffer pixels
 *   0xc8  STRETCH_HST [11:0] stretch window's left edge on the output, pixels
 *   0xd0  STRETCH_VST [11:0] its top edge
 *   0xd4  HSTRCH      horizontal scale, buffer / output * 0x1000 (0x1000 1:1)
 *   0xd8  VSTRCH      vertical scale, the same
 *   0x200 WIN0        bit0 enable, bits[7:4] pixel format
 *   0x204 WIN0_ADDRL  [15:0] framebuffer address, low
 *   0x208 WIN0_ADDRH  [11:0] framebuffer address, high
 *   0x224 WIN0_PITCH  [10:0] stride, in 16 byte units
 * The address and pitch are in 16 byte units (<<4). Pixel format
 * 0x1 = RGB565, 0x5 = ARGB8888, 0x7 = ABGR8888.
 *
 * The output's size is the display timing's active area, from the OP2
 * timing generator (bank 0x1129, open_mhal's HalDispSetTgenHde/Vde*):
 *   0x70/0x74  HDE start / end (inclusive)   0x78/0x7c  VDE start / end
 * With the GOP's stretch window smaller than the output and placed in it
 * (fbdev's FBIOSET_DISPLAYLAYER_ATTRIBUTES u32Xpos/u32YPos and a
 * destination smaller than the screen: an application's margins), the
 * rest of the output shows the video plane, black where it has nothing.
 * Before a timing is set (U-Boot's logo) the size comes from the GOP's
 * window, or from the video windows.
 *
 * The colour engine and the gamma, applied to the video plane (the GOP is
 * mixed in after them, as on MStar's TV chips: the UI keeps its colours),
 * from open_mhal's HalDispColor* and HalDispPq*:
 *   OP2 0xf0 (reg 0x3c)  colour matrix 1 control: [3:0] 0xb YUV -> RGB
 *                        through the matrix, bit 8 brightness on
 *   OP2 0xf4..0x114      the matrix, 9 x [12:0] sign-magnitude, 1024 = 1,
 *                        rows R G B, columns Cr Y Cb (Y less 16, chroma
 *                        centred)
 *   OP2 0x118/0x11c      brightness R, G ([7:0], [15:8]), B: 0x80 none
 *   (matrix 0, regs 0x30..0x3b, the same way when matrix 1 is off)
 *   GAMMA bank 0x112b: reg 0 bit 0 on; R regs 0x01..0x11, G 0x12..0x22,
 *                        B 0x23..0x33, 33 points a colour, two a register
 *                        (low byte first), the input 0, 8, ... 256
 * Until the colour engine is set (mi_disp sets it with the HDMI/VGA
 * parameters) the video is converted as full-range BT.601.
 *
 * Display-top registers:
 *   0x08  VSYNC_FLAG  bit3 vsync pending, write-1-to-clear
 *   0x0c  VSYNC_MASK  bit3, 0 = vsync interrupt enabled
 *
 * Ported from github.com/fifteenhex/qemu (branch mstar-clean,
 * hw/display/mstar_disp.c) for the SigmaStar machines in hw/arm/sigmastar.c.
 * The SSR621Q NVR firmware's fbdev drives this GOP (its "GOP 1", banks
 * 0x1234/0x1235) at 1280x1024 in ARGB1555, so the 16-bit formats
 * ARGB1555 (6) and ARGB4444 (2) of MStar's GOP format field are decoded
 * as well.
 *
 * GOP 0 (banks 0x1231/0x1232, the fourth region) is the SSR621Q fbdev's
 * hardware cursor (fbdev.ini [FB_CURSOR], FBIOSET_CURSOR_ATTRIBUTE): one
 * window, unscaled (the i2m's GOP 0 cannot scale: fbdev.ko sets its
 * stretch window to the output timing 1:1 and places the window in output
 * pixels), composited above GOP 1. Its GWIN registers differ from GOP 1's
 * (opensigmastar kernel/rgn hal_gop.c, the "GWIN type 0" branches):
 *   0x200 WIN0        bit0 enable, bit1 pixel alpha, bits[7:4] format
 *                     (GOP 0's own codes: 3 = ARGB1555, 4 = ARGB4444)
 *   0x204/0x208       address, 16 byte units, as GOP 1
 *   0x20c/0x210       H start / H end (inclusive), output pixels
 *   0x214/0x218       V start / V end (inclusive)
 *   0x21c PITCH       [10:0] 16 byte units
 *   0x220/0x224       ARGB1555 alpha for an alpha bit of 0 / of 1 [7:0]
 *   GOP 0x00 bit15    alpha inverted
 * The cursor blends with those alphas; ARGB4444 with its 4-bit alpha.
 *
 * The GOP scales its window to the output: the SSR621Q's fbdev keeps the
 * buffer at 1280x720 and, for a 1080p timing (FBIOSET_DISPLAYLAYER_
 * ATTRIBUTES, screen 1920x1080), writes HSTRCH = VSTRCH = 0xaaa and
 * leaves STRETCH_W/H at the buffer's size. The output is the window
 * scaled by those ratios; the plane is sampled nearest-neighbour, the
 * colour key tested on the buffer's pixels. The hardware's own stretch
 * filter (and what it does at a keyed pixel's edge) is not modelled.
 *
 * Copyright (c) 2026 Daniel Palmer <daniel@thingy.jp>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "ui/console.h"
#include "qom/object.h"
#include "system/address-spaces.h"

/* DRAM, the MIU0 window: plane addresses are offsets into it. */
#define MSTARV7_MIU0_BASE       0x20000000
#define MSTARV7_MIU0_WINDOW     (512 * 1024 * 1024)

#define TYPE_MSTAR_DISP "mstar-disp"
OBJECT_DECLARE_SIMPLE_TYPE(MStarDispState, MSTAR_DISP)

#define MSTAR_DISP_GOP_SIZE 0x400
#define MSTAR_DISP_TOP_SIZE 0x200
#define MSTAR_DISP_MOP_SIZE 0x600
#define MSTAR_DISP_GOP_NUM_REGS (MSTAR_DISP_GOP_SIZE / 4)
#define MSTAR_DISP_TOP_NUM_REGS (MSTAR_DISP_TOP_SIZE / 4)
#define MSTAR_DISP_MOP_NUM_REGS (MSTAR_DISP_MOP_SIZE / 4)
#define MSTAR_DISP_OP2_SIZE 0x200
#define MSTAR_DISP_OP2_NUM_REGS (MSTAR_DISP_OP2_SIZE / 4)
/* OP2 timing generator: the active area (inclusive ends) */
#define OP2_HDE_ST          0x70
#define OP2_HDE_END         0x74
#define OP2_VDE_ST          0x78
#define OP2_VDE_END         0x7c
/* the colour matrices: control, nine coefficients, brightness */
#define OP2_CM0_CTL         0xc0
#define OP2_CM1_CTL         0xf0
#define OP2_CM_YUV2RGB      0xb
#define OP2_CM_BRI_EN       (1 << 8)

struct MStarDispState {
    SysBusDevice parent_obj;

    MemoryRegion gop;
    MemoryRegion gop0;
    MemoryRegion op2;
    MemoryRegion gamma;
    MemoryRegion top;
    MemoryRegion mop;
    QemuConsole *con;
    QEMUTimer *vblank;
    qemu_irq top_irq;       /* display-top vsync */
    qemu_irq mop_irq;       /* MOP vsync, INT_IRQ_DISP0 */

    uint32_t width;
    uint32_t height;
    bool flip;              /* panel mounted 180 degrees ("flip" property) */
    bool trace_cursor;      /* log GOP 0 window moves per second */
    int64_t cursor_t0;
    uint32_t cursor_writes; /* window start writes that changed it */
    uint32_t cursor_frames; /* frames whose window was not the last one's */
    uint32_t frames;
    uint32_t cursor_last;   /* the window start at the last frame */

    uint16_t gopregs[MSTAR_DISP_GOP_NUM_REGS];
    uint16_t gop0regs[MSTAR_DISP_GOP_NUM_REGS];
    uint16_t op2regs[MSTAR_DISP_OP2_NUM_REGS];
    uint16_t gamregs[MSTAR_DISP_OP2_NUM_REGS];
    uint16_t topregs[MSTAR_DISP_TOP_NUM_REGS];
    uint16_t mopregs[MSTAR_DISP_MOP_NUM_REGS];
};

/* GOP registers */
#define GOP_CTRL0           0x00
#define GOP_CTRL0_TRS_EN    (1 << 11)   /* transparent colour keying */
#define GOP_TRS_CLR_L       0x90        /* the key, RGB888 */
#define GOP_TRS_CLR_H       0x94
#define GOP_STRETCH_W       0xc0
#define GOP_STRETCH_H       0xc4
#define GOP_STRETCH_HST     0xc8
#define GOP_STRETCH_VST     0xd0
#define GOP_HSTRCH          0xd4
#define GOP_VSTRCH          0xd8
#define GOP_STRCH_ONE       0x1000      /* 1:1 */
#define GOP_WIN0            0x200
#define GOP_WIN0_EN         (1 << 0)
#define GOP_WIN0_FMT(v)     (((v) >> 4) & 0xf)
#define GOP_WIN0_ADDRL      0x204
#define GOP_WIN0_ADDRH      0x208
#define GOP_WIN0_PITCH      0x224
#define GOP_ADDR_SHIFT      4
#define GOP_FMT_RGB565      0x1
#define GOP_FMT_ARGB4444    0x2
#define GOP_FMT_ARGB1555    0x6
#define GOP_FMT_ARGB8888    0x5
#define GOP_FMT_ABGR8888    0x7

/* GOP 0 (the cursor): GWIN type 0 registers, from its base */
#define GOP0_CTRL0_ALPHA_INV (1 << 15)
#define GOP0_WIN0_PIXEL_ALPHA (1 << 1)
#define GOP0_WIN0_HST       0x20c
#define GOP0_WIN0_HEND      0x210
#define GOP0_WIN0_VST       0x214
#define GOP0_WIN0_VEND      0x218
#define GOP0_WIN0_PITCH     0x21c
#define GOP0_WIN0_ALPHA0    0x220
#define GOP0_WIN0_ALPHA1    0x224
#define GOP0_FMT_ARGB1555   0x3
#define GOP0_FMT_ARGB4444   0x4

/* Display-top registers */
#define TOP_VSYNC_FLAG      0x08
#define TOP_VSYNC_MASK      0x0c
#define TOP_VSYNC_BIT       (1 << 3)

/*
 * MOP vsync interrupt (bank 0x1405), from the i2m MHAL's _HalDispIrq*:
 * reg 0x02 bit 0 is the pending flag the mi_disp ISR reads, reg 0x0C bit 0
 * its mask; the HAL acks by setting the mask bit and clearing it again, so
 * setting the mask drops the flag. The flag is display device 0's interrupt,
 * INT_IRQ_DISP0 (SPI 52, level), the one MHAL_DISP_GetDevIrq hands out:
 * mi_disp requests it for its ISR, and fbdev requests the same line, shared,
 * for its vsync wait. fbdev's handler acks nothing, so the line is the flag
 * and nothing else, low again once mi_disp has acked it.
 */
#define MOP_IRQ_FLAG        0x08
#define MOP_IRQ_MASK        0x30
#define MOP_IRQ_VSYNC       (1 << 0)

/*
 * MOP (video/overlay) windows: 16 of them, 0x40 bytes apart from MOP +
 * 0x200 (banks 0x1406/0x1407). Each scans a semi-planar YUV420 (NV12)
 * surface into a rectangle of the screen, scaled by source/destination
 * ratios in 1/4096ths. The vendor u-boot points window 0 at the JPEG-
 * decoded boot logo; the SSR621Q's mi_disp gives each live-view channel
 * a window (the 9-split: 426x340 cells). Read off the running NVR.
 *
 * A cropped source (mi_disp's zoom-in window, MHAL_DISP_InputPortSetCropAttr
 * in the i2m display HAL, hal_disp_if.c _HalDispIfSetInputPortFlip): the
 * plane addresses point at the crop's corner, rounded down to 16 bytes,
 * and the rest, crop x & 15, is the window's ADDR16 field (register 0x01
 * bits 12:9, HalDispMopgSetAddr16Offset), the pixels each line starts
 * into its first 16 bytes; the source size and the ratios are the crop's.
 */
#define MOP_WIN0            0x200
#define MOP_WIN_STRIDE      0x40
#define MOP_NUM_WIN         16
#define MOP_WIN_EN          0x00        /* bit0 enable */
#define MOP_WIN_LB          0x04        /* [12:9] ADDR16: x offset, 0..15 */
#define MOP_WIN_ADDR16_SHIFT 9
#define MOP_WIN_ADDR16_MASK 0xf
#define MOP_WIN_YADDRL      0x08
#define MOP_WIN_YADDRH      0x0c
#define MOP_WIN_CADDRL      0x10
#define MOP_WIN_CADDRH      0x14
#define MOP_WIN_HST         0x18        /* on the screen, inclusive */
#define MOP_WIN_HEND        0x1c
#define MOP_WIN_VST         0x20
#define MOP_WIN_VEND        0x24
#define MOP_WIN_PITCH       0x28        /* luma stride, 16 byte units */
#define MOP_WIN_SRCW        0x2c        /* source width - 1 */
#define MOP_WIN_SRCH        0x30        /* source height - 1 */
#define MOP_WIN_HRATIO      0x34        /* source / destination, 4.12 */
#define MOP_WIN_VRATIO      0x38
#define MOP_RATIO_ONE       0x1000
#define MOP_ADDR_SHIFT      4

#define MSTAR_DISP_DEFAULT_W    640
#define MSTAR_DISP_DEFAULT_H    480
#define MSTAR_DISP_REFRESH_NS   (NANOSECONDS_PER_SECOND / 60)
/*
 * RIU registers: 16 bits on a 4-byte stride, the high byte at +1; the
 * vendor drivers write bytes as well as halfwords.
 */
static uint64_t riu_reg_read(const uint16_t *regs, hwaddr addr, unsigned size)
{
    uint16_t v = regs[addr / 4];

    if (addr & 2) {
        return 0;
    }
    if (addr & 1) {
        return v >> 8;
    }
    return size == 1 ? (v & 0xff) : v;
}

static uint16_t riu_reg_merge(const uint16_t *regs, hwaddr addr,
                              uint64_t val, unsigned size)
{
    uint16_t v = regs[addr / 4];

    if (size != 1) {
        return val;
    }
    return (addr & 1) ? (v & 0x00ff) | ((val & 0xff) << 8)
                      : (v & 0xff00) | (val & 0xff);
}

/* A plane address plus a row offset, kept inside the MIU0 window. */
static hwaddr mstar_disp_dram(hwaddr plane, uint64_t off)
{
    return MSTARV7_MIU0_BASE +
           ((plane - MSTARV7_MIU0_BASE + off) & (MSTARV7_MIU0_WINDOW - 1));
}

static void mstar_disp_update_top_irq(MStarDispState *s)
{
    bool flag = s->topregs[TOP_VSYNC_FLAG / 4] & TOP_VSYNC_BIT;
    bool masked = s->topregs[TOP_VSYNC_MASK / 4] & TOP_VSYNC_BIT;

    qemu_set_irq(s->top_irq, flag && !masked);
}

static void mstar_disp_update_mop_irq(MStarDispState *s)
{
    qemu_set_irq(s->mop_irq, s->mopregs[MOP_IRQ_FLAG / 4] & MOP_IRQ_VSYNC);
}

/* The video's colour: the matrix and brightness in force, the gamma. */
typedef struct {
    bool matrix;
    int m[3][3];
    int bri[3];
    bool gamma;
    uint8_t lut[3][256];
} MStarDispColor;

static void mstar_disp_color(MStarDispState *s, MStarDispColor *c)
{
    hwaddr ctl = (s->op2regs[OP2_CM1_CTL / 4] & 0xf) == OP2_CM_YUV2RGB ?
                 OP2_CM1_CTL : OP2_CM0_CTL;
    uint16_t v = s->op2regs[ctl / 4];
    int i, j, k;

    c->matrix = (v & 0xf) == OP2_CM_YUV2RGB;
    for (i = 0; i < 9; i++) {
        uint16_t r = s->op2regs[(ctl + 4 + i * 4) / 4];
        int m = r & 0xfff;

        c->m[i / 3][i % 3] = r & 0x1000 ? -m : m;
    }
    for (i = 0; i < 3; i++) {
        uint16_t r = s->op2regs[(ctl + 0x28 + (i / 2) * 4) / 4];

        c->bri[i] = v & OP2_CM_BRI_EN ? ((r >> ((i & 1) * 8)) & 0xff) - 0x80
                                      : 0;
    }
    c->gamma = s->gamregs[0] & 1;
    for (k = 0; c->gamma && k < 3; k++) {
        uint8_t e[33];

        for (i = 0; i < 33; i++) {
            uint16_t r = s->gamregs[1 + k * 17 + i / 2];

            e[i] = i & 1 ? r >> 8 : r & 0xff;
        }
        for (i = 0; i < 256; i++) {
            j = i / 8;
            c->lut[k][i] = e[j] + (e[j + 1] - e[j]) * (i % 8) / 8;
        }
    }
}

static inline uint32_t mstar_disp_yuv(const MStarDispColor *c, int yy,
                                      int uu, int vv)
{
    int rgb[3], i;

    if (c->matrix) {
        for (i = 0; i < 3; i++) {
            rgb[i] = ((c->m[i][0] * vv + c->m[i][1] * (yy - 16) +
                       c->m[i][2] * uu) >> 10) + c->bri[i];
        }
    } else {
        /* Full-range (JFIF) BT.601 YCbCr -> RGB */
        rgb[0] = yy + ((91881 * vv) >> 16);
        rgb[1] = yy - ((22554 * uu + 46802 * vv) >> 16);
        rgb[2] = yy + ((116130 * uu) >> 16);
    }
    for (i = 0; i < 3; i++) {
        rgb[i] = rgb[i] < 0 ? 0 : rgb[i] > 255 ? 255 : rgb[i];
        if (c->gamma) {
            rgb[i] = c->lut[i][rgb[i]];
        }
    }
    return 0xff000000 | (rgb[0] << 16) | (rgb[1] << 8) | rgb[2];
}

/*
 * Draw the MOP (video) windows, semi-planar YUV420 (NV12) surfaces,
 * as the background: each is scaled into its rectangle on the screen.
 * Returns false (leaving the caller to clear to black) if none is
 * enabled.
 */
static bool mstar_disp_draw_mop_win(MStarDispState *s, int n, uint32_t *dst,
                                    uint32_t sw, uint32_t sh,
                                    const MStarDispColor *col)
{
    const uint16_t *r = &s->mopregs[(MOP_WIN0 + n * MOP_WIN_STRIDE) / 4];
    uint32_t sx0 = r[MOP_WIN_HST / 4] & 0xfff;
    uint32_t sx1 = r[MOP_WIN_HEND / 4] & 0xfff;
    uint32_t sy0 = r[MOP_WIN_VST / 4] & 0xfff;
    uint32_t sy1 = r[MOP_WIN_VEND / 4] & 0xfff;
    uint32_t w = (r[MOP_WIN_SRCW / 4] & 0xfff) + 1;
    uint32_t h = (r[MOP_WIN_SRCH / 4] & 0xfff) + 1;
    uint32_t hratio = r[MOP_WIN_HRATIO / 4];
    uint32_t vratio = r[MOP_WIN_VRATIO / 4];
    uint32_t pitch = (r[MOP_WIN_PITCH / 4] & 0x1fff) << MOP_ADDR_SHIFT;
    uint32_t xoff = (r[MOP_WIN_LB / 4] >> MOP_WIN_ADDR16_SHIFT) &
                    MOP_WIN_ADDR16_MASK;
    /* Masked to the MIU0 window, as for the GOP (mstar_disp_draw_gop). */
    hwaddr yaddr = MSTARV7_MIU0_BASE +
        ((((hwaddr)(((r[MOP_WIN_YADDRH / 4] & 0xfff) << 16) |
                    r[MOP_WIN_YADDRL / 4])) << MOP_ADDR_SHIFT)
         & (MSTARV7_MIU0_WINDOW - 1));
    hwaddr caddr = MSTARV7_MIU0_BASE +
        ((((hwaddr)(((r[MOP_WIN_CADDRH / 4] & 0xfff) << 16) |
                    r[MOP_WIN_CADDRL / 4])) << MOP_ADDR_SHIFT)
         & (MSTARV7_MIU0_WINDOW - 1));
    g_autofree uint8_t *yrow = NULL;
    g_autofree uint8_t *crow = NULL;
    uint32_t dw, dh, x, y, last = UINT32_MAX;

    if (!(r[MOP_WIN_EN / 4] & 1)) {
        return false;
    }
    if (pitch == 0) {
        pitch = ROUND_UP(w, 2);
    }
    /* Whole chroma pairs within the pitch, an odd last row included. */
    if (xoff >= pitch) {
        xoff = 0;
    }
    w = MIN(w, (pitch - xoff) & ~1u);
    if (sx1 <= sx0 || sy1 <= sy0) {
        /* No rectangle (the U-Boot logo): unscaled at the origin. */
        sx0 = sy0 = 0;
        sx1 = w - 1;
        sy1 = h - 1;
        hratio = vratio = MOP_RATIO_ONE;
    }
    if (!hratio) {
        hratio = MOP_RATIO_ONE;
    }
    if (!vratio) {
        vratio = MOP_RATIO_ONE;
    }
    if (w == 0 || sx0 >= sw || sy0 >= sh) {
        return false;
    }
    dw = MIN(sx1, sw - 1) - sx0 + 1;
    dh = MIN(sy1, sh - 1) - sy0 + 1;

    /* One source row at a time: the guest picks pitch and height. */
    /*
     * The chroma row starts at the pair holding the crop's first pixel: an
     * odd ADDR16 lands it on that pair's Cr, so the pairs are counted from
     * the even byte before it, two more bytes read for the last one.
     */
    yrow = g_malloc(w);
    crow = g_malloc(w + 2);
    for (y = 0; y < dh; y++) {
        uint32_t srcy = MIN((uint64_t)y * vratio / MOP_RATIO_ONE, h - 1);
        uint32_t *d = dst + (sy0 + y) * sw + sx0;

        if (srcy != last) {
            address_space_read(&address_space_memory,
                               mstar_disp_dram(yaddr,
                                               (uint64_t)srcy * pitch + xoff),
                               MEMTXATTRS_UNSPECIFIED, yrow, w);
            address_space_read(&address_space_memory,
                               mstar_disp_dram(caddr,
                                               (uint64_t)(srcy / 2) * pitch +
                                               (xoff & ~1u)),
                               MEMTXATTRS_UNSPECIFIED, crow, w + 2);
            last = srcy;
        }
        for (x = 0; x < dw; x++) {
            uint32_t srcx = MIN((uint64_t)x * hratio / MOP_RATIO_ONE, w - 1);
            int yy = yrow[srcx];
            uint32_t cx = (srcx + (xoff & 1)) & ~1u;
            int uu = crow[cx] - 128;                 /* Cb */
            int vv = crow[cx + 1] - 128;             /* Cr */

            d[x] = mstar_disp_yuv(col, yy, uu, vv);
        }
    }
    return true;
}

static bool mstar_disp_draw_mop(MStarDispState *s, uint32_t *dst,
                                uint32_t sw, uint32_t sh)
{
    bool any = false;
    MStarDispColor col;
    int n;

    mstar_disp_color(s, &col);
    for (n = 0; n < MOP_NUM_WIN; n++) {
        const uint16_t *r = &s->mopregs[(MOP_WIN0 + n * MOP_WIN_STRIDE) / 4];

        if (!(r[MOP_WIN_EN / 4] & 1)) {
            continue;
        }
        if (!any) {
            memset(dst, 0, (size_t)sw * sh * 4);
            any = true;
        }
        mstar_disp_draw_mop_win(s, n, dst, sw, sh, &col);
    }
    return any;
}

/* A GOP scale register: 0 (never written, e.g. mainline DRM) is 1:1. */
static uint32_t mstar_disp_gop_ratio(MStarDispState *s, hwaddr reg)
{
    uint32_t r = s->gopregs[reg / 4];

    return r ? r : GOP_STRCH_ONE;
}

/* Composite the GOP (RGB overlay) plane over the surface using its alpha */
static void mstar_disp_draw_gop(MStarDispState *s, uint32_t *dst,
                                uint32_t sw, uint32_t sh)
{
    uint16_t win0 = s->gopregs[GOP_WIN0 / 4];
    uint32_t fmt = GOP_WIN0_FMT(win0);
    uint32_t addrl = s->gopregs[GOP_WIN0_ADDRL / 4];
    uint32_t addrh = s->gopregs[GOP_WIN0_ADDRH / 4] & 0xfff;
    /*
     * The address register holds the driver's DMA address >> GOP_ADDR_SHIFT.
     * With no dma-ranges the mainline DRM driver's dma_addr is the full CPU
     * physical address (MIU0 base included); the MIU0 window only decodes
     * MSTARV7_MIU0_WINDOW, so those high base bits are not wired and wrap.
     * Mask to the window before adding the base back, so a full-physical
     * address (mainline) and a MIU-relative one (vendor) resolve alike.
     */
    hwaddr fbaddr = MSTARV7_MIU0_BASE +
                    ((((hwaddr)((addrh << 16) | addrl)) << GOP_ADDR_SHIFT)
                     & (MSTARV7_MIU0_WINDOW - 1));
    bool is32 = (fmt == GOP_FMT_ARGB8888 || fmt == GOP_FMT_ABGR8888);
    bool bgr = (fmt == GOP_FMT_ABGR8888);
    uint32_t bpp = is32 ? 4 : 2;
    uint32_t pitch = (s->gopregs[GOP_WIN0_PITCH / 4] & 0x7ff)
                     << GOP_ADDR_SHIFT;
    bool key_en = s->gopregs[GOP_CTRL0 / 4] & GOP_CTRL0_TRS_EN;
    uint32_t key = ((s->gopregs[GOP_TRS_CLR_H / 4] & 0xff) << 16) |
                   s->gopregs[GOP_TRS_CLR_L / 4];
    uint32_t hr = mstar_disp_gop_ratio(s, GOP_HSTRCH);
    uint32_t vr = mstar_disp_gop_ratio(s, GOP_VSTRCH);
    uint32_t src_w = (s->gopregs[GOP_STRETCH_W / 4] & 0xfff) << 1;
    uint32_t src_h = s->gopregs[GOP_STRETCH_H / 4] & 0xfff;
    uint32_t hst = s->gopregs[GOP_STRETCH_HST / 4] & 0xfff;
    uint32_t vst = s->gopregs[GOP_STRETCH_VST / 4] & 0xfff;
    g_autofree uint8_t *buf = NULL;
    uint32_t x, y, w, row = UINT32_MAX;

    if (!(win0 & GOP_WIN0_EN) || fbaddr == MSTARV7_MIU0_BASE) {
        return;
    }
    if (!src_w || !src_h) {
        src_w = sw;
        src_h = sh;
    }
    if (pitch == 0) {
        pitch = src_w * bpp;
    }
    /* What of each line fits in the pitch. */
    w = MIN(src_w, pitch / bpp);
    if (w == 0) {
        return;
    }

    /* One buffer row at a time (the guest picks the pitch), each output
     * pixel the buffer pixel it scales from. */
    buf = g_malloc(w * bpp);
    for (y = vst; y < sh; y++) {
        const uint8_t *src = buf;
        uint32_t *d = dst + y * sw;
        uint32_t sy = (uint32_t)(((uint64_t)(y - vst) * vr) >> 12);

        if (sy >= src_h) {
            break;
        }
        if (sy != row) {
            address_space_read(&address_space_memory,
                               mstar_disp_dram(fbaddr, (uint64_t)sy * pitch),
                               MEMTXATTRS_UNSPECIFIED, buf, w * bpp);
            row = sy;
        }

        for (x = hst; x < sw; x++) {
            uint32_t sx = (uint32_t)(((uint64_t)(x - hst) * hr) >> 12);
            uint8_t r, g, b;

            if (sx >= w) {
                break;
            }
            if (is32) {
                uint32_t px = ldl_le_p(src + sx * 4);
                uint8_t c0 = px & 0xff, c1 = (px >> 8) & 0xff;
                uint8_t c2 = (px >> 16) & 0xff;

                /* ARGB8888 is B,G,R,A in memory; ABGR8888 is R,G,B,A */
                r = bgr ? c0 : c2;
                g = c1;
                b = bgr ? c2 : c0;
            } else {
                uint16_t px = lduw_le_p(src + sx * 2);

                if (fmt == GOP_FMT_ARGB1555) {
                    r = ((px >> 10) & 0x1f) << 3;
                    g = ((px >> 5) & 0x1f) << 3;
                    b = (px & 0x1f) << 3;
                } else if (fmt == GOP_FMT_ARGB4444) {
                    r = ((px >> 8) & 0xf) * 0x11;
                    g = ((px >> 4) & 0xf) * 0x11;
                    b = (px & 0xf) * 0x11;
                } else {
                    r = ((px >> 11) & 0x1f) << 3;
                    g = ((px >> 5) & 0x3f) << 2;
                    b = (px & 0x1f) << 3;
                }
            }
            /*
             * The firmware blends the GOP over the video plane with a
             * constant alpha of 255 (sstar_FB_SetBlending aType=1,
             * constAlpha=255), so the plane is opaque: the per-pixel
             * alpha is ignored (the UI leaves it at 0 on most pixels).
             * Only the transparent colour, when keyed, lets the video
             * through (the NVR's live view: black).
             */
            if (key_en && ((r << 16) | (g << 8) | b) == key) {
                continue;
            }
            d[x] = 0xff000000 | (r << 16) | (g << 8) | b;
        }
    }
}

/*
 * GOP 0, the hardware cursor: its one window, unscaled, at its place in
 * output pixels, blended over what is below with its pixels' alpha.
 */
static void mstar_disp_draw_gop0(MStarDispState *s, uint32_t *dst,
                                 uint32_t sw, uint32_t sh)
{
    const uint16_t *r = s->gop0regs;
    uint16_t win0 = r[GOP_WIN0 / 4];
    uint32_t fmt = GOP_WIN0_FMT(win0);
    hwaddr addr = MSTARV7_MIU0_BASE +
        ((((hwaddr)(((r[GOP_WIN0_ADDRH / 4] & 0xfff) << 16) |
                    r[GOP_WIN0_ADDRL / 4])) << GOP_ADDR_SHIFT)
         & (MSTARV7_MIU0_WINDOW - 1));
    uint32_t pitch = (r[GOP0_WIN0_PITCH / 4] & 0x7ff) << GOP_ADDR_SHIFT;
    uint32_t x0 = r[GOP0_WIN0_HST / 4] & 0xfff, x1 = r[GOP0_WIN0_HEND / 4] & 0xfff;
    uint32_t y0 = r[GOP0_WIN0_VST / 4] & 0xfff, y1 = r[GOP0_WIN0_VEND / 4] & 0xfff;
    uint8_t a0 = r[GOP0_WIN0_ALPHA0 / 4] & 0xff, a1 = r[GOP0_WIN0_ALPHA1 / 4] & 0xff;
    bool inv = r[GOP_CTRL0 / 4] & GOP0_CTRL0_ALPHA_INV;
    bool pixel_alpha = win0 & GOP0_WIN0_PIXEL_ALPHA;
    uint8_t buf[256 * 2];
    uint32_t x, y, w;

    if (!(win0 & GOP_WIN0_EN) || x1 < x0 || y1 < y0 || !pitch ||
        (fmt != GOP0_FMT_ARGB1555 && fmt != GOP0_FMT_ARGB4444)) {
        return;
    }
    w = MIN(x1 - x0 + 1, MIN(pitch, sizeof(buf)) / 2);
    for (y = y0; y <= y1 && y < sh; y++) {
        uint32_t *d = dst + y * sw;

        address_space_read(&address_space_memory,
                           mstar_disp_dram(addr, (uint64_t)(y - y0) * pitch),
                           MEMTXATTRS_UNSPECIFIED, buf, w * 2);
        for (x = 0; x < w && x0 + x < sw; x++) {
            uint16_t px = lduw_le_p(buf + x * 2);
            uint32_t r8, g8, b8, a, o;

            if (fmt == GOP0_FMT_ARGB1555) {
                r8 = ((px >> 10) & 0x1f) << 3;
                g8 = ((px >> 5) & 0x1f) << 3;
                b8 = (px & 0x1f) << 3;
                a = (px & 0x8000) ? a1 : a0;
            } else {
                r8 = ((px >> 8) & 0xf) * 0x11;
                g8 = ((px >> 4) & 0xf) * 0x11;
                b8 = (px & 0xf) * 0x11;
                a = (px >> 12) * 0x11;
            }
            if (!pixel_alpha) {
                a = 0xff;
            }
            if (inv) {
                a = 0xff - a;
            }
            if (!a) {
                continue;
            }
            o = d[x0 + x];
            r8 = (r8 * a + ((o >> 16) & 0xff) * (0xff - a)) / 0xff;
            g8 = (g8 * a + ((o >> 8) & 0xff) * (0xff - a)) / 0xff;
            b8 = (b8 * a + (o & 0xff) * (0xff - a)) / 0xff;
            d[x0 + x] = 0xff000000 | (r8 << 16) | (g8 << 8) | b8;
        }
    }
}

/* Composite the display planes into the console surface */
static void mstar_disp_scanout(MStarDispState *s)
{
    DisplaySurface *surface = qemu_console_surface(s->con);
    uint32_t *dst = (uint32_t *)surface_data(surface);
    uint32_t w = s->width, h = s->height;

    if (!mstar_disp_draw_mop(s, dst, w, h)) {
        memset(dst, 0, surface_stride(surface) * h);
    }
    mstar_disp_draw_gop(s, dst, w, h);
    mstar_disp_draw_gop0(s, dst, w, h);

    /*
     * The Miyoo Mini's panel is mounted upside down, so the firmware
     * draws the framebuffer already rotated 180 degrees. Reverse the
     * pixels so a screendump shows what is physically on the panel.
     */
    if (s->flip) {
        uint32_t n = w * h, i;

        for (i = 0; i < n / 2; i++) {
            uint32_t t = dst[i];

            dst[i] = dst[n - 1 - i];
            dst[n - 1 - i] = t;
        }
    }
}

static void mstar_disp_trace_cursor(MStarDispState *s);

static void mstar_disp_vblank(void *opaque)
{
    MStarDispState *s = MSTAR_DISP(opaque);

    if (s->trace_cursor) {
        mstar_disp_trace_cursor(s);
    }
    /* display-top vsync: latch the flag (the driver acks it W1C) */
    s->topregs[TOP_VSYNC_FLAG / 4] |= TOP_VSYNC_BIT;
    mstar_disp_update_top_irq(s);

    /* MOP vsync: latch its flag unless masked; the flag is the line */
    if (!(s->mopregs[MOP_IRQ_MASK / 4] & MOP_IRQ_VSYNC)) {
        s->mopregs[MOP_IRQ_FLAG / 4] |= MOP_IRQ_VSYNC;
    }
    mstar_disp_update_mop_irq(s);

    timer_mod(s->vblank,
              qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + MSTAR_DISP_REFRESH_NS);
}

static uint64_t mstar_disp_gop_read(void *opaque, hwaddr addr, unsigned size)
{
    MStarDispState *s = MSTAR_DISP(opaque);

    return riu_reg_read(s->gopregs, addr, size);
}

static void mstar_disp_gop_write(void *opaque, hwaddr addr, uint64_t val,
                                 unsigned size)
{
    MStarDispState *s = MSTAR_DISP(opaque);

    if (addr & 2) {
        return;
    }
    s->gopregs[addr / 4] = riu_reg_merge(s->gopregs, addr, val, size);
}

static uint64_t mstar_disp_top_read(void *opaque, hwaddr addr, unsigned size)
{
    MStarDispState *s = MSTAR_DISP(opaque);

    return riu_reg_read(s->topregs, addr, size);
}

static void mstar_disp_top_write(void *opaque, hwaddr addr, uint64_t val,
                                 unsigned size)
{
    MStarDispState *s = MSTAR_DISP(opaque);

    if (addr & 2) {
        return;
    }
    switch (addr & ~3) {
    case TOP_VSYNC_FLAG:
        /* write-1-clear */
        s->topregs[TOP_VSYNC_FLAG / 4] &=
            ~(uint16_t)((size == 1 && (addr & 1)) ? val << 8 : val);
        break;
    default:
        s->topregs[addr / 4] = riu_reg_merge(s->topregs, addr, val, size);
        break;
    }
    mstar_disp_update_top_irq(s);
}

static uint64_t mstar_disp_gop0_read(void *opaque, hwaddr addr, unsigned size)
{
    MStarDispState *s = MSTAR_DISP(opaque);

    return riu_reg_read(s->gop0regs, addr, size);
}

static void mstar_disp_gop0_write(void *opaque, hwaddr addr, uint64_t val,
                                  unsigned size)
{
    MStarDispState *s = MSTAR_DISP(opaque);
    uint16_t old;

    if (addr & 2) {
        return;
    }
    old = s->gop0regs[addr / 4];
    s->gop0regs[addr / 4] = riu_reg_merge(s->gop0regs, addr, val, size);
    /* A move rewrites the window's start (fbdev.ko: sstar_FB_SetGwinInfo) */
    if (s->trace_cursor && old != s->gop0regs[addr / 4] &&
        ((addr & ~3) == GOP0_WIN0_HST || (addr & ~3) == GOP0_WIN0_VST)) {
        s->cursor_writes++;
    }
}

/*
 * Per second, with trace-cursor: in how many frames the cursor stood
 * somewhere else than in the frame before (what a monitor would show),
 * and how often the window's start was rewritten.
 */
static void mstar_disp_trace_cursor(MStarDispState *s)
{
    uint32_t at = ((uint32_t)s->gop0regs[GOP0_WIN0_HST / 4] << 16) |
                  s->gop0regs[GOP0_WIN0_VST / 4];
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_REALTIME);

    s->frames++;
    if (at != s->cursor_last) {
        s->cursor_frames++;
        s->cursor_last = at;
    }
    if (now - s->cursor_t0 >= NANOSECONDS_PER_SECOND) {
        if (s->cursor_frames) {
            qemu_log("mstar-disp: cursor moved in %u of %u frames, "
                     "%u start writes, %.2f s\n", s->cursor_frames,
                     s->frames, s->cursor_writes,
                     (double)(now - s->cursor_t0) / NANOSECONDS_PER_SECOND);
        }
        s->cursor_frames = s->cursor_writes = s->frames = 0;
        s->cursor_t0 = now;
    }
}

static const MemoryRegionOps mstar_disp_gop0_ops = {
    .read = mstar_disp_gop0_read,
    .write = mstar_disp_gop0_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

/* OP2: RIU storage, read back as written; the timing is read from it */
static uint64_t mstar_disp_op2_read(void *opaque, hwaddr addr, unsigned size)
{
    MStarDispState *s = MSTAR_DISP(opaque);

    return riu_reg_read(s->op2regs, addr, size);
}

static void mstar_disp_op2_write(void *opaque, hwaddr addr, uint64_t val,
                                 unsigned size)
{
    MStarDispState *s = MSTAR_DISP(opaque);

    if (addr & 2) {
        return;
    }
    s->op2regs[addr / 4] = riu_reg_merge(s->op2regs, addr, val, size);
}

static uint64_t mstar_disp_gamma_read(void *opaque, hwaddr addr,
                                      unsigned size)
{
    MStarDispState *s = MSTAR_DISP(opaque);

    return riu_reg_read(s->gamregs, addr, size);
}

static void mstar_disp_gamma_write(void *opaque, hwaddr addr, uint64_t val,
                                   unsigned size)
{
    MStarDispState *s = MSTAR_DISP(opaque);

    if (addr & 2) {
        return;
    }
    s->gamregs[addr / 4] = riu_reg_merge(s->gamregs, addr, val, size);
}

static const MemoryRegionOps mstar_disp_gamma_ops = {
    .read = mstar_disp_gamma_read,
    .write = mstar_disp_gamma_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static const MemoryRegionOps mstar_disp_op2_ops = {
    .read = mstar_disp_op2_read,
    .write = mstar_disp_op2_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static const MemoryRegionOps mstar_disp_gop_ops = {
    .read = mstar_disp_gop_read,
    .write = mstar_disp_gop_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static const MemoryRegionOps mstar_disp_top_ops = {
    .read = mstar_disp_top_read,
    .write = mstar_disp_top_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static uint64_t mstar_disp_mop_read(void *opaque, hwaddr addr, unsigned size)
{
    MStarDispState *s = MSTAR_DISP(opaque);

    return riu_reg_read(s->mopregs, addr, size);
}

static void mstar_disp_mop_write(void *opaque, hwaddr addr, uint64_t val,
                                 unsigned size)
{
    MStarDispState *s = MSTAR_DISP(opaque);

    if (addr & 2) {
        return;
    }
    if ((addr & ~3) == MOP_IRQ_FLAG) {
        return;                 /* status: read only */
    }
    s->mopregs[addr / 4] = riu_reg_merge(s->mopregs, addr, val, size);
    if ((addr & ~3) == MOP_IRQ_MASK &&
        (s->mopregs[MOP_IRQ_MASK / 4] & MOP_IRQ_VSYNC)) {
        s->mopregs[MOP_IRQ_FLAG / 4] &= ~MOP_IRQ_VSYNC;
        mstar_disp_update_mop_irq(s);
    }
}

static const MemoryRegionOps mstar_disp_mop_ops = {
    .read = mstar_disp_mop_read,
    .write = mstar_disp_mop_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static void mstar_disp_gfx_update(void *opaque)
{
    MStarDispState *s = MSTAR_DISP(opaque);
    uint32_t w = MSTAR_DISP_DEFAULT_W, h = MSTAR_DISP_DEFAULT_H;
    uint32_t sw = (s->gopregs[GOP_STRETCH_W / 4] & 0xfff) << 1;
    uint32_t sh = s->gopregs[GOP_STRETCH_H / 4] & 0xfff;

    uint32_t hde0 = s->op2regs[OP2_HDE_ST / 4] & 0x1fff;
    uint32_t hde1 = s->op2regs[OP2_HDE_END / 4] & 0x1fff;
    uint32_t vde0 = s->op2regs[OP2_VDE_ST / 4] & 0x1fff;
    uint32_t vde1 = s->op2regs[OP2_VDE_END / 4] & 0x1fff;

    if (hde1 > hde0 && vde1 > vde0 && hde1 - hde0 < 4096 && vde1 - vde0 < 4096) {
        /* the timing's active area */
        w = hde1 - hde0 + 1;
        h = vde1 - vde0 + 1;
    } else if (sw && sh) {
        /* the window, scaled to the output (rounded), where it is placed */
        uint32_t hr = mstar_disp_gop_ratio(s, GOP_HSTRCH);
        uint32_t vr = mstar_disp_gop_ratio(s, GOP_VSTRCH);

        w = (uint32_t)(((uint64_t)sw * GOP_STRCH_ONE + hr / 2) / hr);
        h = (uint32_t)(((uint64_t)sh * GOP_STRCH_ONE + vr / 2) / vr);
        w += s->gopregs[GOP_STRETCH_HST / 4] & 0xfff;
        h += s->gopregs[GOP_STRETCH_VST / 4] & 0xfff;
        w = MIN(w, 4096);
        h = MIN(h, 4096);
    } else {
        /* No GOP timing yet (U-Boot's logo): fit the video windows. */
        uint32_t mw = 0, mh = 0;
        int n;

        for (n = 0; n < MOP_NUM_WIN; n++) {
            const uint16_t *r =
                &s->mopregs[(MOP_WIN0 + n * MOP_WIN_STRIDE) / 4];
            uint32_t hend = r[MOP_WIN_HEND / 4] & 0xfff;
            uint32_t vend = r[MOP_WIN_VEND / 4] & 0xfff;

            if ((r[MOP_WIN_EN / 4] & 1) && hend && vend) {
                mw = MAX(mw, hend + 1);
                mh = MAX(mh, vend + 1);
            }
        }
        if (mw && mh) {
            w = mw;
            h = mh;
        }
    }
    if (w != s->width || h != s->height) {
        s->width = w;
        s->height = h;
        qemu_console_resize(s->con, w, h);
    }

    mstar_disp_scanout(s);
    dpy_gfx_update_full(s->con);
}

static const GraphicHwOps mstar_disp_gfx_ops = {
    .gfx_update = mstar_disp_gfx_update,
};

static void mstar_disp_reset(DeviceState *dev)
{
    MStarDispState *s = MSTAR_DISP(dev);

    memset(s->gopregs, 0, sizeof(s->gopregs));
    memset(s->gop0regs, 0, sizeof(s->gop0regs));
    memset(s->op2regs, 0, sizeof(s->op2regs));
    memset(s->gamregs, 0, sizeof(s->gamregs));
    memset(s->topregs, 0, sizeof(s->topregs));
    memset(s->mopregs, 0, sizeof(s->mopregs));
    /*
     * The vsync interrupt starts masked (VSYNC_MASK bit3 = 1). The driver
     * unmasks it once it has set up its regmap fields; latching it from
     * reset makes mstar_top_probe's request_irq fire the handler before the
     * fields exist, which NULL-derefs in regmap_field_force_write.
     */
    s->topregs[TOP_VSYNC_MASK / 4] = TOP_VSYNC_BIT;
    mstar_disp_update_top_irq(s);
    /*
     * The MOP vsync starts masked too, until mi_disp enables it
     * (MHAL_DISP_EnableDevIrq). fbdev requests the line when it loads,
     * before any of that, and never acks it: unmasked from reset it would
     * hold the line up from the first frame on.
     */
    s->mopregs[MOP_IRQ_MASK / 4] = MOP_IRQ_VSYNC;
    mstar_disp_update_mop_irq(s);
}

static void mstar_disp_realize(DeviceState *dev, Error **errp)
{
    MStarDispState *s = MSTAR_DISP(dev);

    s->width = MSTAR_DISP_DEFAULT_W;
    s->height = MSTAR_DISP_DEFAULT_H;
    s->con = graphic_console_init(dev, 0, &mstar_disp_gfx_ops, s);
    qemu_console_resize(s->con, s->width, s->height);

    s->vblank = timer_new_ns(QEMU_CLOCK_VIRTUAL, mstar_disp_vblank, s);
    timer_mod(s->vblank,
              qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + MSTAR_DISP_REFRESH_NS);
}

static void mstar_disp_init(Object *obj)
{
    MStarDispState *s = MSTAR_DISP(obj);

    memory_region_init_io(&s->gop, obj, &mstar_disp_gop_ops, s,
                          "mstar-disp.gop", MSTAR_DISP_GOP_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->gop);
    memory_region_init_io(&s->top, obj, &mstar_disp_top_ops, s,
                          "mstar-disp.top", MSTAR_DISP_TOP_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->top);
    memory_region_init_io(&s->mop, obj, &mstar_disp_mop_ops, s,
                          "mstar-disp.mop", MSTAR_DISP_MOP_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mop);
    memory_region_init_io(&s->gop0, obj, &mstar_disp_gop0_ops, s,
                          "mstar-disp.gop0", MSTAR_DISP_GOP_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->gop0);
    memory_region_init_io(&s->op2, obj, &mstar_disp_op2_ops, s,
                          "mstar-disp.op2", MSTAR_DISP_OP2_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->op2);
    memory_region_init_io(&s->gamma, obj, &mstar_disp_gamma_ops, s,
                          "mstar-disp.gamma", MSTAR_DISP_OP2_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->gamma);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->top_irq);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->mop_irq);
}

static const Property mstar_disp_properties[] = {
    DEFINE_PROP_BOOL("flip", MStarDispState, flip, false),
    DEFINE_PROP_BOOL("trace-cursor", MStarDispState, trace_cursor, false),
};

static const VMStateDescription vmstate_mstar_disp = {
    .name = TYPE_MSTAR_DISP,
    .version_id = 4,
    .minimum_version_id = 4,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_ARRAY(gopregs, MStarDispState,
                             MSTAR_DISP_GOP_NUM_REGS),
        VMSTATE_UINT16_ARRAY(gop0regs, MStarDispState,
                             MSTAR_DISP_GOP_NUM_REGS),
        VMSTATE_UINT16_ARRAY(op2regs, MStarDispState,
                             MSTAR_DISP_OP2_NUM_REGS),
        VMSTATE_UINT16_ARRAY(gamregs, MStarDispState,
                             MSTAR_DISP_OP2_NUM_REGS),
        VMSTATE_UINT16_ARRAY(topregs, MStarDispState,
                             MSTAR_DISP_TOP_NUM_REGS),
        VMSTATE_UINT16_ARRAY(mopregs, MStarDispState,
                             MSTAR_DISP_MOP_NUM_REGS),
        VMSTATE_TIMER_PTR(vblank, MStarDispState),
        VMSTATE_END_OF_LIST()
    }
};

static void mstar_disp_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = mstar_disp_realize;
    device_class_set_legacy_reset(dc, mstar_disp_reset);
    device_class_set_props(dc, mstar_disp_properties);
    dc->vmsd = &vmstate_mstar_disp;
}

static const TypeInfo mstar_disp_types[] = {
    {
        .name           = TYPE_MSTAR_DISP,
        .parent         = TYPE_SYS_BUS_DEVICE,
        .instance_size  = sizeof(MStarDispState),
        .instance_init  = mstar_disp_init,
        .class_init     = mstar_disp_class_init,
    },
};

DEFINE_TYPES(mstar_disp_types)
