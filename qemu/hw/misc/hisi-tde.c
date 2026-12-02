/*
 * HiSilicon TDE, the two-dimensional engine of the Hi3536CV100 (the
 * node-list generation HiSTB calls tde_v1_0: Hi3520D, Hi3536C, ...)
 *
 * The driver builds "nodes" in memory, one per operation, and hands the
 * block the first one; the block loads each into its operation registers,
 * runs it and follows the link to the next. A node is the operation
 * registers that its 64-bit update mask selects, packed in register order
 * (bit n = register n of the list below), then a 12-byte tail: the next
 * node's address (0 ends the list) and the next node's update mask (low
 * word first). Registers a node does not update keep their values, which
 * the driver's resize "child" nodes rely on.
 *
 * Operation registers, in node order (offsets 0x00..0xa4 of a full node):
 *   0 INS       [2:0] src1 mode (0 off, 1 bitmap, 5 quick copy, 7 quick
 *               fill), [4:3] src2 mode (0 off, 1 bitmap, 2 pattern,
 *               3 fill), [6] resize, [12] colour key, [14] clip
 *   1 S1_ADDR   2 S1_TYPE   3 S1_XY   4 S1_FILL
 *   5 S2_ADDR   6 S2_TYPE   7 S2_XY   8 S2_SIZE   9 S2_FILL
 *   10 TAR_ADDR 11 TAR_TYPE 12 TAR_XY 13 TS_SIZE (the operation's size)
 *   14 COLOR_CONV ([31:24] alpha1, [23:16] alpha0 of a 1-bit alpha)
 *   15 CLUT_ADDR 16 2D_RSZ ... 19 RSZ_STEP (h, 4.12) 20 RSZ_Y_OFST
 *   21 RSZ_X_OFST (sign [16], phase [15:0]) ... 26 ALU ([3:0] mode,
 *   [8:5] alpha ROP, [12:9] RGB ROP, [20:13] global alpha, [28:21] colour
 *   key B/G/R/A modes, [30:29] colour key source) 27 CK_MIN 28 CK_MAX
 *   29 CLIP_START ([31] outside) 30 CLIP_STOP ... 35 RSZ_VSTEP
 *   36 ARGB_ORDER (src1 [4:0], src2 [12:8], target [20:16]) 37 CK_MASK
 *   38 COLORIZE 39 ALPHA_BLEND (src1 mode [3:0], src2 mode [11:8], pixel /
 *   global alpha enables [6]/[7], [14]/[15]) 40 ICSC 41 OCSC
 * *_TYPE: pitch [15:0], format [20:16], alpha range [21], horizontal /
 * vertical reverse scan [24]/[25] (the position is then the last pixel),
 * src [29] 1-bit alpha from COLOR_CONV; target alpha-from [23:22]. *_XY:
 * x [11:0], y [27:16]. *_SIZE: width [11:0], height [27:16].
 *
 * Control registers:
 *   0x804 RST       written all-ones before each list
 *   0x808 CTRL      [0] start the list at AQ_NADDR
 *   0x810 AQ_ADDR   the node running, or last run (the driver finds the
 *                   finished job from the handle stored 12 bytes before it)
 *   0x814 STA       [0] busy
 *   0x818 INT       enables [15:0]; status [31:16], write 1 to clear:
 *                   [16] list done, [17] node done, [31] bus error
 *   0x82c AQ_CTRL   0x830 AQ_NADDR  0x834 / 0x85c AQ_UPDATE (first node's
 *                   update mask, low / high)
 * From the HiSTB tde_v1_0 driver source (tde_hal_k.c, tde_osilist_k.c,
 * tde_osictl_k.c) and Dahua's hi3536c_tde.ko (NVR2XXX-W-4KS2 V3.216), whose
 * HAL stores the same fields at the same offsets; base 0x13050000, SPI 32.
 *
 * CTRL makes the block busy; 20 us of virtual time later it walks the
 * list, runs every node and raises list and node done. It runs a node row
 * by row in the target's scan order (bottom up when reversed), and a list
 * in batches of about 4 Mpixels, 20 us apart, busy all along. A node or a
 * surface the bus does not answer ends the list with the bus error (INT
 * bit 31), which no enable masks. Not modelled: the
 * resize filters (nearest sampling), deflicker, colour space matrices,
 * colourize, macroblock YCbCr sources and sub-byte formats (logged).
 *
 * Copyright (c) 2026 OpenIPC
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include "system/address-spaces.h"
#include "system/dma.h"

#define TYPE_HISI_TDE "hisi-tde"
OBJECT_DECLARE_SIMPLE_TYPE(HisiTdeState, HISI_TDE)

#define TDE_SIZE            0x10000
#define TDE_NODE_REGS       42
#define TDE_CTL_BASE        0x800
#define TDE_CTL_NREGS       (0x100 / 4)

#define TDE_RST             0x804
#define TDE_CTRL            0x808
#define TDE_AQ_ADDR         0x810
#define TDE_STA             0x814
#define TDE_INT             0x818
#define TDE_AQ_CTRL         0x82c
#define TDE_AQ_NADDR        0x830
#define TDE_AQ_UPDATE       0x834
#define TDE_AQ_UPDATE2      0x85c

#define TDE_INT_LIST        (1u << 16)
#define TDE_INT_NODE        (1u << 17)
#define TDE_INT_ERROR       (1u << 31)

#define TDE_RUN_NS          20000
#define TDE_MAX_NODES       4096
/* pixels run per timer callback: a longer list goes on in the next one,
 * the block busy meanwhile, so a guest's list cannot hold the main loop */
#define TDE_BUDGET_PX       (1 << 22)

/* node register indices */
enum {
    R_INS, R_S1_ADDR, R_S1_TYPE, R_S1_XY, R_S1_FILL,
    R_S2_ADDR, R_S2_TYPE, R_S2_XY, R_S2_SIZE, R_S2_FILL,
    R_TAR_ADDR, R_TAR_TYPE, R_TAR_XY, R_TS_SIZE, R_COLOR_CONV,
    R_CLUT_ADDR, R_2D_RSZ, R_HF_COEF, R_VF_COEF, R_RSZ_STEP,
    R_RSZ_Y_OFST, R_RSZ_X_OFST, R_DFE0, R_DFE1, R_DFE2, R_DFE3,
    R_ALU, R_CK_MIN, R_CK_MAX, R_CLIP_START, R_CLIP_STOP,
    R_Y1_ADDR, R_Y1_PITCH, R_Y2_ADDR, R_Y2_PITCH, R_RSZ_VSTEP,
    R_ARGB_ORDER, R_CK_MASK, R_COLORIZE, R_ALPHA_BLEND, R_ICSC, R_OCSC,
};

/* source modes (INS) and ALU modes */
#define SRC_OFF         0
#define SRC_BMP         1
#define SRC_PATTERN     2
#define SRC_FILL        3
#define SRC_QCOPY       5
#define SRC_QFILL       7

#define ALU_SRC1        0
#define ALU_ROP         1
#define ALU_BLEND       2
#define ALU_BLEND_SRC2  3
#define ALU_SRC2        7

/* colour formats */
enum {
    F_RGB444, F_RGB555, F_RGB565, F_RGB888, F_ARGB4444, F_ARGB1555,
    F_ARGB8565, F_ARGB8888, F_CLUT1, F_CLUT2, F_CLUT4, F_CLUT8,
    F_ACLUT44, F_ACLUT88, F_A1 = 16, F_A8, F_YCBCR888, F_AYCBCR8888,
    F_YCBCR422, F_BYTE = 22, F_HALFWORD,
};

struct HisiTdeState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *run;

    uint32_t ctl[TDE_CTL_NREGS];
    uint32_t node[TDE_NODE_REGS];
    /* the list being run: the next node, its update mask, how many have
     * run and the status the list ends with */
    uint32_t next_addr;
    uint64_t next_update;
    uint32_t nodes_done;
    uint32_t status;
    bool trace;

    /* decoded 16-bit pixels (A << 24 | R << 16 | G << 8 | B) for recent
     * format / order / alpha settings: a full-screen blit then costs a
     * lookup a pixel.  Derived state, rebuilt as needed, not migrated. */
    struct {
        bool valid;
        uint32_t key;
        uint32_t tab[65536];
    } lut[3];
    unsigned lut_next;
};

/* a surface as one node describes it */
typedef struct TdeSurf {
    uint32_t addr, pitch, fmt, order;
    int x, y;               /* the operation's first (top left) pixel */
    bool alpha_exp;         /* 1-bit alpha from COLOR_CONV */
    const uint32_t *lut;    /* 16-bit RGB formats: the decoded pixels */
} TdeSurf;

typedef struct TdePix {
    int a, r, g, b;         /* 0..255 */
} TdePix;

static uint32_t *ctlreg(HisiTdeState *s, hwaddr addr)
{
    return &s->ctl[(addr - TDE_CTL_BASE) / 4];
}

/*
 * Status bit n + 16 interrupts when enable bit n is set.  The bus error
 * (bit 31) cannot be masked: the driver never sets an enable for it
 * (it writes 0x800f001f), yet its interrupt handler acts on it.
 */
static void tde_update_irq(HisiTdeState *s)
{
    uint32_t v = *ctlreg(s, TDE_INT);

    qemu_set_irq(s->irq, ((v >> 16) & v & 0x7fff) || (v & TDE_INT_ERROR));
}

static int fmt_bits(uint32_t fmt)
{
    switch (fmt) {
    case F_RGB444: case F_RGB555: case F_RGB565: case F_ARGB4444:
    case F_ARGB1555: case F_ACLUT88: case F_HALFWORD: case F_YCBCR422:
        return 16;
    case F_RGB888: case F_ARGB8565: case F_YCBCR888:
        return 24;
    case F_ARGB8888: case F_AYCBCR8888: case 29: /* RABG8888 */
        return 32;
    case F_CLUT8: case F_ACLUT44: case F_A8: case F_BYTE:
        return 8;
    default:
        return 0;           /* sub-byte or macroblock: not modelled */
    }
}

/* channel widths A, R, G, B of the packed RGB formats */
static const uint8_t rgb_widths[8][4] = {
    [F_RGB444]   = { 0, 4, 4, 4 },
    [F_RGB555]   = { 0, 5, 5, 5 },
    [F_RGB565]   = { 0, 5, 6, 5 },
    [F_RGB888]   = { 0, 8, 8, 8 },
    [F_ARGB4444] = { 4, 4, 4, 4 },
    [F_ARGB1555] = { 1, 5, 5, 5 },
    [F_ARGB8565] = { 8, 5, 6, 5 },
    [F_ARGB8888] = { 8, 8, 8, 8 },
};

/*
 * The channels from the most significant field down, per ARGB order code
 * (TDE_DRV_ORDER_*): 0 ARGB, 5 ABGR, 7 RABG, 9 RGBA, 0x14 BGRA. Index
 * 0 = A, 1 = R, 2 = G, 3 = B.
 */
static const uint8_t *order_seq(uint32_t order)
{
    static const uint8_t argb[4] = { 0, 1, 2, 3 };
    static const uint8_t abgr[4] = { 0, 3, 2, 1 };
    static const uint8_t rabg[4] = { 1, 0, 3, 2 };
    static const uint8_t rgba[4] = { 1, 2, 3, 0 };
    static const uint8_t bgra[4] = { 3, 2, 1, 0 };

    switch (order) {
    case 0x05: return abgr;
    case 0x07: return rabg;
    case 0x09: return rgba;
    case 0x14: return bgra;
    default:   return argb;
    }
}

static int expand(uint32_t v, int w)
{
    if (w == 0) {
        return 255;
    }
    if (w >= 8) {
        return v & 0xff;
    }
    v &= (1u << w) - 1;
    v <<= 8 - w;
    while (w < 8) {
        v |= v >> w;
        w *= 2;
    }
    return v & 0xff;
}

static int clamp255(int v)
{
    return v < 0 ? 0 : v > 255 ? 255 : v;
}

static TdePix ycbcr_to_rgb(int a, int y, int cb, int cr)
{
    TdePix p;
    int c = y - 16, d = cb - 128, e = cr - 128;

    p.a = a;
    p.r = clamp255((298 * c + 409 * e + 128) >> 8);
    p.g = clamp255((298 * c - 100 * d - 208 * e + 128) >> 8);
    p.b = clamp255((298 * c + 516 * d + 128) >> 8);
    return p;
}

static uint32_t load_raw(const uint8_t *p, int bytes)
{
    uint32_t v = 0;

    for (int i = 0; i < bytes; i++) {
        v |= (uint32_t)p[i] << (8 * i);
    }
    return v;
}

static void store_raw(uint8_t *p, int bytes, uint32_t v)
{
    for (int i = 0; i < bytes; i++) {
        p[i] = v >> (8 * i);
    }
}

static TdePix decode_pix(HisiTdeState *s, const TdeSurf *sf, uint32_t v)
{
    TdePix p = { 255, 0, 0, 0 };

    if (sf->lut) {
        uint32_t e = sf->lut[v & 0xffff];

        return (TdePix){ e >> 24, (e >> 16) & 0xff, (e >> 8) & 0xff,
                         e & 0xff };
    }

    if (sf->fmt <= F_ARGB8888) {
        const uint8_t *w = rgb_widths[sf->fmt];
        const uint8_t *seq = order_seq(sf->order);
        int ch[4] = { 255, 0, 0, 0 };
        int shift = 0;

        for (int i = 3; i >= 0; i--) {
            int c = seq[i];
            int bits = w[c];

            if (!bits) {
                continue;
            }
            ch[c] = expand(v >> shift, bits);
            if (c == 0 && bits == 1) {
                bool set = (v >> shift) & 1;
                uint32_t conv = s->node[R_COLOR_CONV];

                ch[0] = sf->alpha_exp ?
                    (set ? (conv >> 24) & 0xff : (conv >> 16) & 0xff) :
                    (set ? 255 : 0);
            }
            shift += bits;
        }
        p.a = ch[0];
        p.r = ch[1];
        p.g = ch[2];
        p.b = ch[3];
        return p;
    }
    switch (sf->fmt) {
    case 29:                                    /* RABG8888 */
        p.r = v >> 24;
        p.a = (v >> 16) & 0xff;
        p.b = (v >> 8) & 0xff;
        p.g = v & 0xff;
        return p;
    case F_CLUT8:
    case F_ACLUT44:
    case F_ACLUT88: {
        uint32_t idx = sf->fmt == F_ACLUT44 ? v & 0xf : v & 0xff;
        uint32_t e = 0;

        dma_memory_read(&address_space_memory,
                        s->node[R_CLUT_ADDR] + idx * 4, &e, 4,
                        MEMTXATTRS_UNSPECIFIED);
        e = le32_to_cpu(e);
        p.a = e >> 24;
        p.r = (e >> 16) & 0xff;
        p.g = (e >> 8) & 0xff;
        p.b = e & 0xff;
        if (sf->fmt == F_ACLUT44) {
            p.a = expand(v >> 4, 4);
        } else if (sf->fmt == F_ACLUT88) {
            p.a = v >> 8;
        }
        return p;
    }
    case F_A8:
        p.a = v & 0xff;
        return p;
    case F_YCBCR888:
        return ycbcr_to_rgb(255, (v >> 16) & 0xff, (v >> 8) & 0xff,
                            v & 0xff);
    case F_AYCBCR8888:
        return ycbcr_to_rgb(v >> 24, (v >> 16) & 0xff, (v >> 8) & 0xff,
                            v & 0xff);
    default:
        p.r = p.g = p.b = v & 0xff;
        return p;
    }
}

static uint32_t encode_pix(HisiTdeState *s, const TdeSurf *sf, TdePix p)
{
    if (sf->fmt <= F_ARGB8888) {
        const uint8_t *w = rgb_widths[sf->fmt];
        const uint8_t *seq = order_seq(sf->order);
        int ch[4] = { p.a, p.r, p.g, p.b };
        uint32_t v = 0;
        int shift = 0;

        for (int i = 3; i >= 0; i--) {
            int c = seq[i];
            int bits = w[c];

            if (!bits) {
                continue;
            }
            v |= ((uint32_t)ch[c] >> (8 - bits)) << shift;
            shift += bits;
        }
        return v;
    }
    switch (sf->fmt) {
    case 29:
        return (uint32_t)p.r << 24 | p.a << 16 | p.b << 8 | p.g;
    case F_A8:
        return p.a;
    case F_AYCBCR8888:
    case F_YCBCR888: {
        int y = ((66 * p.r + 129 * p.g + 25 * p.b + 128) >> 8) + 16;
        int cb = ((-38 * p.r - 74 * p.g + 112 * p.b + 128) >> 8) + 128;
        int cr = ((112 * p.r - 94 * p.g - 18 * p.b + 128) >> 8) + 128;

        return (sf->fmt == F_AYCBCR8888 ? (uint32_t)p.a << 24 : 0) |
               clamp255(y) << 16 | clamp255(cb) << 8 | clamp255(cr);
    }
    default:
        return p.g;
    }
}

static void surf_from(HisiTdeState *s, TdeSurf *sf, int addr_reg,
                      int type_reg, int xy_reg, int order_shift,
                      int w, int h)
{
    uint32_t type = s->node[type_reg];
    uint32_t xy = s->node[xy_reg];

    sf->addr = s->node[addr_reg];
    sf->pitch = type & 0xffff;
    sf->fmt = (type >> 16) & 0x1f;
    sf->order = (s->node[R_ARGB_ORDER] >> order_shift) & 0x1f;
    sf->alpha_exp = (type >> 29) & 1;
    sf->x = xy & 0xfff;
    sf->y = (xy >> 16) & 0xfff;
    /* reverse scan: the position given is the last pixel */
    if (type & (1u << 24)) {
        sf->x -= w - 1;
    }
    if (type & (1u << 25)) {
        sf->y -= h - 1;
    }
}

/* a 16-bit RGB surface's decode table, from the cache or built now */
static void surf_lut(HisiTdeState *s, TdeSurf *sf)
{
    uint32_t key;
    unsigned k;

    sf->lut = NULL;
    if (sf->fmt > F_ARGB8888 || fmt_bits(sf->fmt) != 16) {
        return;
    }
    key = sf->fmt | sf->order << 5 | sf->alpha_exp << 10 |
          (sf->alpha_exp ? (s->node[R_COLOR_CONV] >> 16) << 11 : 0);
    for (k = 0; k < ARRAY_SIZE(s->lut); k++) {
        if (s->lut[k].valid && s->lut[k].key == key) {
            sf->lut = s->lut[k].tab;
            return;
        }
    }
    k = s->lut_next++ % ARRAY_SIZE(s->lut);
    for (uint32_t v = 0; v < 65536; v++) {
        TdePix p = decode_pix(s, sf, v);

        s->lut[k].tab[v] = (uint32_t)p.a << 24 | p.r << 16 | p.g << 8 | p.b;
    }
    s->lut[k].key = key;
    s->lut[k].valid = true;
    sf->lut = s->lut[k].tab;
}

/* one row of a surface's operation rectangle; false on a bus error */
static bool row_read(const TdeSurf *sf, int row, int w, int bytes,
                     uint8_t *buf)
{
    return dma_memory_read(&address_space_memory,
                           sf->addr + (uint64_t)(sf->y + row) * sf->pitch +
                           (uint64_t)sf->x * bytes,
                           buf, (size_t)w * bytes,
                           MEMTXATTRS_UNSPECIFIED) == MEMTX_OK;
}

static bool row_write(const TdeSurf *sf, int row, int w, int bytes,
                      const uint8_t *buf)
{
    return dma_memory_write(&address_space_memory,
                            sf->addr + (uint64_t)(sf->y + row) * sf->pitch +
                            (uint64_t)sf->x * bytes,
                            buf, (size_t)w * bytes,
                            MEMTXATTRS_UNSPECIFIED) == MEMTX_OK;
}

/* the target's rows in its scan order (bottom up when reversed), which is
 * what keeps an overlapping copy within one surface right */
static int scan_row(HisiTdeState *s, int k, int h)
{
    return (s->node[R_TAR_TYPE] & (1u << 25)) ? h - 1 - k : k;
}

static int rop(int code, int d, int p)
{
    switch (code & 0xf) {
    case 0:  return 0;
    case 1:  return ~(d | p) & 0xff;
    case 2:  return d & ~p & 0xff;
    case 3:  return ~p & 0xff;
    case 4:  return p & ~d & 0xff;
    case 5:  return ~d & 0xff;
    case 6:  return d ^ p;
    case 7:  return ~(d & p) & 0xff;
    case 8:  return d & p;
    case 9:  return ~(d ^ p) & 0xff;
    case 10: return d;
    case 11: return (d | ~p) & 0xff;
    case 12: return p;
    case 13: return (p | ~d) & 0xff;
    case 14: return d | p;
    default: return 0xff;
    }
}

/* a blend factor (TDE2_BLEND_*) for one channel: c1/c2 that channel */
static int blend_factor(int mode, int a1, int a2, int c1, int c2)
{
    switch (mode) {
    case 0:  return 0;
    case 1:  return 255;
    case 2:  return c2;
    case 3:  return 255 - c2;
    case 4:  return a2;
    case 5:  return 255 - a2;
    case 6:  return c1;
    case 7:  return 255 - c1;
    case 8:  return a1;
    case 9:  return 255 - a1;
    case 10: return MIN(a2, 255 - a1);
    default: return 0;
    }
}

static TdePix blend(HisiTdeState *s, TdePix p1, TdePix p2)
{
    uint32_t ab = s->node[R_ALPHA_BLEND];
    int ga = (s->node[R_ALU] >> 13) & 0xff;
    int m1 = ab & 0xf, m2 = (ab >> 8) & 0xf;
    int a1 = 255, a2 = 255;
    int c1[4] = { p1.a, p1.r, p1.g, p1.b };
    int c2[4] = { p2.a, p2.r, p2.g, p2.b };
    int out[4];

    if (ab & (1u << 6)) {
        a1 = p1.a;
    }
    if (ab & (1u << 7)) {
        a1 = a1 * ga / 255;
    }
    if (ab & (1u << 14)) {
        a2 = p2.a;
    }
    if (ab & (1u << 15)) {
        a2 = a2 * ga / 255;
    }
    for (int i = 0; i < 4; i++) {
        int f1 = blend_factor(m1, a1, a2, i ? c1[i] : a1, i ? c2[i] : a2);
        int f2 = blend_factor(m2, a1, a2, i ? c1[i] : a1, i ? c2[i] : a2);
        int x1 = i ? c1[i] : a1, x2 = i ? c2[i] : a2;

        out[i] = clamp255((x1 * f1 + x2 * f2 + 127) / 255);
    }
    return (TdePix){ out[0], out[1], out[2], out[3] };
}

/* the colour key: does this pixel match it (all channels) */
static bool keyed(HisiTdeState *s, TdePix p)
{
    uint32_t alu = s->node[R_ALU];
    uint32_t mn = s->node[R_CK_MIN], mx = s->node[R_CK_MAX];
    uint32_t mask = s->node[R_CK_MASK];
    int ch[4] = { p.b, p.g, p.r, p.a };       /* field order B G R A */

    for (int i = 0; i < 4; i++) {
        int mode = (alu >> (21 + 2 * i)) & 3;
        int m = (mask >> (8 * i)) & 0xff;
        int v = ch[i] & m;
        int lo = ((mn >> (8 * i)) & 0xff) & m;
        int hi = ((mx >> (8 * i)) & 0xff) & m;
        bool in = v >= lo && v <= hi;

        if (mode == 2) {
            continue;
        }
        if ((mode == 0 && !in) || (mode == 1 && in)) {
            return false;
        }
    }
    return true;
}

/* quick fill / copy: raw pixels; false on a bus error */
static bool tde_quick(HisiTdeState *s, int w, int h)
{
    uint32_t ins = s->node[R_INS];
    bool fill = (ins & 7) == SRC_QFILL;
    TdeSurf dst, src;
    int bytes;
    uint8_t *buf;
    bool ok = true;

    surf_from(s, &dst, R_TAR_ADDR, R_TAR_TYPE, R_TAR_XY, 16, w, h);
    bytes = fmt_bits(dst.fmt) / 8;
    if (!bytes) {
        qemu_log_mask(LOG_UNIMP, "hisi-tde: quick op on format %u\n",
                      dst.fmt);
        return true;
    }
    buf = g_malloc((size_t)w * bytes);
    if (fill) {
        for (int i = 0; i < w; i++) {
            store_raw(buf + (size_t)i * bytes, bytes, s->node[R_S1_FILL]);
        }
    } else {
        surf_from(s, &src, R_S1_ADDR, R_S1_TYPE, R_S1_XY, 0, w, h);
    }
    for (int k = 0; k < h && ok; k++) {
        int j = scan_row(s, k, h);

        ok = (fill || row_read(&src, j, w, bytes, buf)) &&
             row_write(&dst, j, w, bytes, buf);
    }
    g_free(buf);
    return ok;
}

/* one node; false on a bus error.  Row by row, so the buffers are a row
 * of each surface whatever the size. */
static bool tde_run_node(HisiTdeState *s)
{
    uint32_t ins = s->node[R_INS];
    uint32_t alu = s->node[R_ALU];
    uint32_t ts = s->node[R_TS_SIZE];
    int w = ts & 0xfff, h = (ts >> 16) & 0xfff;
    int s1mod = ins & 7, s2mod = (ins >> 3) & 3;
    int alumode = alu & 0xf;
    int alpha_from = (s->node[R_TAR_TYPE] >> 22) & 3;
    int ga = (alu >> 13) & 0xff;
    TdeSurf dst, s1 = { 0 }, s2 = { 0 };
    int db, b1 = 0, b2 = 0, s2w = 0, s2h = 0, b2row = -1;
    uint8_t *dbuf, *b1buf = NULL, *b2buf = NULL;
    int64_t hstep = 4096, vstep = 4096, xofs = 0, yofs = 0;
    bool resize = ins & (1u << 6);
    bool ok = true;

    if (!w || !h) {
        return true;
    }
    if (s->trace) {
        qemu_log("hisi-tde: ins 0x%08x alu 0x%08x %dx%d tar 0x%08x "
                 "type 0x%08x xy 0x%08x s1 0x%08x/0x%08x s2 0x%08x/0x%08x "
                 "size 0x%08x\n", ins, alu, w, h, s->node[R_TAR_ADDR],
                 s->node[R_TAR_TYPE], s->node[R_TAR_XY],
                 s->node[R_S1_ADDR], s->node[R_S1_TYPE],
                 s->node[R_S2_ADDR], s->node[R_S2_TYPE],
                 s->node[R_S2_SIZE]);
    }
    if (s1mod == SRC_QFILL || s1mod == SRC_QCOPY) {
        return tde_quick(s, w, h);
    }

    surf_from(s, &dst, R_TAR_ADDR, R_TAR_TYPE, R_TAR_XY, 16, w, h);
    surf_lut(s, &dst);
    db = fmt_bits(dst.fmt) / 8;
    if (!db) {
        qemu_log_mask(LOG_UNIMP, "hisi-tde: target format %u\n", dst.fmt);
        return true;
    }
    if (s1mod == SRC_BMP) {
        surf_from(s, &s1, R_S1_ADDR, R_S1_TYPE, R_S1_XY, 0, w, h);
        surf_lut(s, &s1);
        b1 = fmt_bits(s1.fmt) / 8;
        if (!b1) {
            qemu_log_mask(LOG_UNIMP, "hisi-tde: src1 format %u\n", s1.fmt);
            return true;
        }
    }
    if (s2mod != SRC_OFF) {
        uint32_t sz = s->node[R_S2_SIZE];

        s2w = sz & 0xfff;
        s2h = (sz >> 16) & 0xfff;
        if (s2mod != SRC_FILL && (!s2w || !s2h)) {
            s2w = w;
            s2h = h;
        }
        surf_from(s, &s2, R_S2_ADDR, R_S2_TYPE, R_S2_XY, 8, s2w, s2h);
        surf_lut(s, &s2);
        if (s2mod != SRC_FILL) {
            b2 = fmt_bits(s2.fmt) / 8;
            if (!b2) {
                qemu_log_mask(LOG_UNIMP, "hisi-tde: src2 format %u\n",
                              s2.fmt);
                return true;
            }
        }
    }
    if (resize && s2mod == SRC_BMP) {
        uint32_t xo = s->node[R_RSZ_X_OFST], yo = s->node[R_RSZ_Y_OFST];

        hstep = s->node[R_RSZ_STEP] ? s->node[R_RSZ_STEP] :
                (int64_t)s2w * 4096 / w;
        vstep = s->node[R_RSZ_VSTEP] ? s->node[R_RSZ_VSTEP] :
                (int64_t)s2h * 4096 / h;
        xofs = (xo & 0x10000) ? -(int64_t)(xo & 0xffff) : (xo & 0xffff);
        yofs = (yo & 0x10000) ? -(int64_t)(yo & 0xffff) : (yo & 0xffff);
    }

    /* source 2 straight through in the target's own format: the rows as
     * they are (what decoding and encoding each pixel would give) */
    if (s1mod == SRC_OFF && s2mod == SRC_BMP && !resize &&
        alumode == ALU_SRC2 && !(ins & (1u << 12 | 1u << 14)) &&
        !alpha_from && s2.fmt == dst.fmt && s2.order == dst.order &&
        s2w >= w && s2h >= h &&
        !(s2.alpha_exp && s2.fmt == F_ARGB1555)) {
        dbuf = g_malloc((size_t)w * db);
        for (int k = 0; k < h && ok; k++) {
            int j = scan_row(s, k, h);

            ok = row_read(&s2, j, w, db, dbuf) &&
                 row_write(&dst, j, w, db, dbuf);
        }
        g_free(dbuf);
        return ok;
    }

    dbuf = g_malloc((size_t)w * db);
    if (b1) {
        b1buf = g_malloc((size_t)w * b1);
    }
    if (b2) {
        b2buf = g_malloc((size_t)s2w * b2);
    }

    for (int k = 0; k < h && ok; k++) {
        int j = scan_row(s, k, h);
        int sy = 0;

        if (!row_read(&dst, j, w, db, dbuf) ||
            (b1buf && !row_read(&s1, j, w, b1, b1buf))) {
            ok = false;
            break;
        }
        if (b2buf) {
            sy = s2mod == SRC_PATTERN ? j % s2h :
                 resize ? (int)((yofs + j * vstep) >> 12) : j;
            sy = sy < 0 ? 0 : sy >= s2h ? s2h - 1 : sy;
            if (sy != b2row) {
                if (!row_read(&s2, sy, s2w, b2, b2buf)) {
                    ok = false;
                    break;
                }
                b2row = sy;
            }
        }
        for (int i = 0; i < w; i++) {
            uint8_t *dp = dbuf + (size_t)i * db;
            TdePix p1 = { 0, 0, 0, 0 }, p2 = { 0, 0, 0, 0 }, out;
            bool have1 = b1buf != NULL, have2 = s2mod != SRC_OFF;
            int x = dst.x + i, y = dst.y + j;

            if (ins & (1u << 14)) {
                uint32_t cs = s->node[R_CLIP_START];
                uint32_t ce = s->node[R_CLIP_STOP];
                bool in = x >= (int)(cs & 0xfff) && x <= (int)(ce & 0xfff) &&
                          y >= (int)((cs >> 16) & 0xfff) &&
                          y <= (int)((ce >> 16) & 0xfff);

                if (in == !!(cs & (1u << 31))) {
                    continue;
                }
            }
            if (have1) {
                p1 = decode_pix(s, &s1, load_raw(b1buf + (size_t)i * b1, b1));
            }
            if (s2mod == SRC_FILL) {
                p2 = decode_pix(s, &s2, s->node[R_S2_FILL]);
            } else if (have2) {
                int sx = s2mod == SRC_PATTERN ? i % s2w :
                         resize ? (int)((xofs + i * hstep) >> 12) : i;

                sx = sx < 0 ? 0 : sx >= s2w ? s2w - 1 : sx;
                p2 = decode_pix(s, &s2, load_raw(b2buf + (size_t)sx * b2,
                                                 b2));
            }
            if (!have1 && !have2) {
                continue;
            }

            if (!have1) {
                out = p2;
                if (alumode == ALU_BLEND || alumode == ALU_BLEND_SRC2 ||
                    alumode == ALU_ROP) {
                    p1 = decode_pix(s, &dst, load_raw(dp, db));
                    have1 = true;
                }
            } else if (!have2) {
                out = p1;
            }
            if (have1 && have2) {
                switch (alumode) {
                case ALU_SRC1:
                    out = p1;
                    break;
                case ALU_ROP: {
                    int cr = (alu >> 9) & 0xf, ar = (alu >> 5) & 0xf;

                    out.a = rop(ar, p1.a, p2.a);
                    out.r = rop(cr, p1.r, p2.r);
                    out.g = rop(cr, p1.g, p2.g);
                    out.b = rop(cr, p1.b, p2.b);
                    break;
                }
                case ALU_BLEND:
                case ALU_BLEND_SRC2:
                    out = blend(s, p1, p2);
                    break;
                default:
                    out = p2;
                    break;
                }
            }
            if (ins & (1u << 12)) {
                int sel = (alu >> 29) & 3;

                if (sel == 0 && have1) {
                    /* background key: only matching background changes */
                    if (!keyed(s, p1)) {
                        out = p1;
                    }
                } else if (sel >= 2 && have2 && keyed(s, p2)) {
                    /* foreground key: a matching foreground is see-through */
                    if (!b1buf) {
                        continue;
                    }
                    out = p1;
                }
            }
            switch (alpha_from) {
            case 1:
                out.a = have1 ? p1.a : out.a;
                break;
            case 2:
                out.a = have2 ? p2.a : out.a;
                break;
            case 3:
                out.a = ga;
                break;
            }
            store_raw(dp, db, encode_pix(s, &dst, out));
        }
        ok = row_write(&dst, j, w, db, dbuf);
    }
    g_free(dbuf);
    g_free(b1buf);
    g_free(b2buf);
    return ok;
}

static void tde_finish(HisiTdeState *s)
{
    s->next_addr = 0;
    *ctlreg(s, TDE_STA) &= ~1u;
    *ctlreg(s, TDE_INT) |= s->status;
    tde_update_irq(s);
}

/*
 * The list from where it stands: load, run, follow the links, for at most
 * TDE_BUDGET_PX pixels; the rest in the next callback.  A bus error (a
 * node or a surface the bus does not answer) ends the list with bit 31.
 */
static void tde_run(void *opaque)
{
    HisiTdeState *s = HISI_TDE(opaque);
    uint64_t px = 0;

    while (s->next_addr && s->nodes_done < TDE_MAX_NODES) {
        uint32_t words[TDE_NODE_REGS + 3];
        uint64_t update = s->next_update;
        uint32_t addr = s->next_addr;
        uint32_t ts;
        int cnt = 0;

        if (px >= TDE_BUDGET_PX) {
            timer_mod(s->run, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      TDE_RUN_NS);
            return;
        }
        for (int r = 0; r < TDE_NODE_REGS; r++) {
            cnt += (update >> r) & 1;
        }
        if (dma_memory_read(&address_space_memory, addr, words,
                            (cnt + 3) * 4, MEMTXATTRS_UNSPECIFIED)) {
            s->status |= TDE_INT_ERROR;
            break;
        }
        for (int r = 0, k = 0; r < TDE_NODE_REGS; r++) {
            if ((update >> r) & 1) {
                s->node[r] = le32_to_cpu(words[k++]);
            }
        }
        *ctlreg(s, TDE_AQ_ADDR) = addr;
        s->nodes_done++;
        ts = s->node[R_TS_SIZE];
        px += (uint64_t)(ts & 0xfff) * ((ts >> 16) & 0xfff) + 1;
        if (!tde_run_node(s)) {
            qemu_log_mask(LOG_GUEST_ERROR, "hisi-tde: bus error in the "
                          "surfaces of node 0x%x\n", addr);
            s->status |= TDE_INT_ERROR;
            break;
        }
        s->next_addr = le32_to_cpu(words[cnt]);
        s->next_update = le32_to_cpu(words[cnt + 1]) |
                         (uint64_t)le32_to_cpu(words[cnt + 2]) << 32;
    }
    if (s->next_addr && s->nodes_done >= TDE_MAX_NODES) {
        qemu_log_mask(LOG_GUEST_ERROR, "hisi-tde: list longer than %d "
                      "nodes, stopped\n", TDE_MAX_NODES);
    }
    tde_finish(s);
}

static uint64_t tde_read(void *opaque, hwaddr addr, unsigned size)
{
    HisiTdeState *s = HISI_TDE(opaque);

    addr &= ~3;
    if (addr < TDE_NODE_REGS * 4) {
        return s->node[addr / 4];
    }
    if (addr >= TDE_CTL_BASE && addr < TDE_CTL_BASE + TDE_CTL_NREGS * 4) {
        return *ctlreg(s, addr);
    }
    return 0;
}

static void tde_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    HisiTdeState *s = HISI_TDE(opaque);
    uint32_t *r;

    addr &= ~3;
    if (addr < TDE_NODE_REGS * 4) {
        s->node[addr / 4] = val;
        return;
    }
    if (addr < TDE_CTL_BASE || addr >= TDE_CTL_BASE + TDE_CTL_NREGS * 4) {
        return;
    }
    r = ctlreg(s, addr);
    switch (addr) {
    case TDE_RST:
        timer_del(s->run);
        s->next_addr = 0;
        *ctlreg(s, TDE_STA) = 0;
        return;
    case TDE_INT:
        /* enables written, status written 1 clears */
        *r = (*r & ~(val & 0xffff0000)) & 0xffff0000;
        *r |= val & 0xffff;
        tde_update_irq(s);
        return;
    case TDE_STA:
    case TDE_AQ_ADDR:
        return;
    case TDE_CTRL:
        if ((val & 1) && !(*ctlreg(s, TDE_STA) & 1)) {
            *ctlreg(s, TDE_STA) |= 1;
            s->next_addr = *ctlreg(s, TDE_AQ_NADDR);
            s->next_update = *ctlreg(s, TDE_AQ_UPDATE) |
                             (uint64_t)*ctlreg(s, TDE_AQ_UPDATE2) << 32;
            s->nodes_done = 0;
            s->status = TDE_INT_LIST | TDE_INT_NODE;
            timer_mod(s->run, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      TDE_RUN_NS);
        }
        return;
    }
    *r = val;
}

static const MemoryRegionOps tde_ops = {
    .read = tde_read,
    .write = tde_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void tde_reset(DeviceState *dev)
{
    HisiTdeState *s = HISI_TDE(dev);

    timer_del(s->run);
    memset(s->ctl, 0, sizeof(s->ctl));
    memset(s->node, 0, sizeof(s->node));
    s->next_addr = 0;
    s->next_update = 0;
    s->nodes_done = 0;
    s->status = 0;
    tde_update_irq(s);
}

static void tde_realize(DeviceState *dev, Error **errp)
{
    HisiTdeState *s = HISI_TDE(dev);

    s->run = timer_new_ns(QEMU_CLOCK_VIRTUAL, tde_run, s);
}

static void tde_init(Object *obj)
{
    HisiTdeState *s = HISI_TDE(obj);

    memory_region_init_io(&s->iomem, obj, &tde_ops, s, TYPE_HISI_TDE,
                          TDE_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static const Property tde_properties[] = {
    DEFINE_PROP_BOOL("trace", HisiTdeState, trace, false),
};

/* the interrupt line follows the restored INT register */
static int tde_post_load(void *opaque, int version_id)
{
    tde_update_irq(HISI_TDE(opaque));
    return 0;
}

static const VMStateDescription vmstate_tde = {
    .name = TYPE_HISI_TDE,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = tde_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(ctl, HisiTdeState, TDE_CTL_NREGS),
        VMSTATE_UINT32_ARRAY(node, HisiTdeState, TDE_NODE_REGS),
        VMSTATE_UINT32(next_addr, HisiTdeState),
        VMSTATE_UINT64(next_update, HisiTdeState),
        VMSTATE_UINT32(nodes_done, HisiTdeState),
        VMSTATE_UINT32(status, HisiTdeState),
        VMSTATE_TIMER_PTR(run, HisiTdeState),
        VMSTATE_END_OF_LIST()
    }
};

static void tde_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = tde_realize;
    device_class_set_legacy_reset(dc, tde_reset);
    device_class_set_props(dc, tde_properties);
    dc->vmsd = &vmstate_tde;
}

static const TypeInfo tde_types[] = {
    {
        .name           = TYPE_HISI_TDE,
        .parent         = TYPE_SYS_BUS_DEVICE,
        .instance_size  = sizeof(HisiTdeState),
        .instance_init  = tde_init,
        .class_init     = tde_class_init,
    },
};

DEFINE_TYPES(tde_types)
