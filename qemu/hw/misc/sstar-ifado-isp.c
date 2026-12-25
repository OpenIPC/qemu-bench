/*
 * SigmaStar Ifado (SSC373, SSC375) realtime camera path: VIF, the ISP's
 * interrupts and the scaler's ports, on the sensor's frame clock.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/i2c/image-sensor.h"
#include "hw/irq.h"
#include "hw/misc/sstar-gop.h"
#include "hw/misc/sstar-ifado-isp.h"
#include "hw/misc/sstar-i6e-divp.h"
#include "hw/misc/sstar-iford-isp.h"
#include "hw/misc/sstar-riu.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"

#define TYPE_SSTAR_IFADO_ISP "sstar-ifado-isp"
OBJECT_DECLARE_SIMPLE_TYPE(SstarIfadoIspState, SSTAR_IFADO_ISP)

#define BANK_REGS           0x80
#define ISP_BANKS           3
#define ISP_REG(bank, r)    ((bank) * BANK_REGS + (r))

#define R_ISP_SHADOW        0x0C
#define SHADOW_OFF          0x2000
#define R_ISP_MASK          0x0E        /* low byte set, high byte in force */
#define ISP_MASKED          0x0001
#define ISP_MASK_STATUS     0x0100
#define R_ISP_LINES         0x27
#define R_ISP_IRQ           0x28
#define R_ISP_RAW           0x48
#define ISP_GROUPS          8

#define G0_FS_RISING        (1u << 0)
#define G0_FS_FALLING       (1u << 1)
#define G0_BUSY_RISING      (1u << 9)
#define G0_BUSY_FALLING     (1u << 10)
#define G0_VSYNC            (1u << 12)
#define G1_OUTPUT_DONE      (1u << 14)

#define VIF_CH0_EN          0x8000
#define CSI_LANES           0x003C
#define R_CSI_SIZE_CLEAR    0x7B
#define R_CSI_LINES         0x7E
#define R_CSI_PIXELS        0x7F
#define R_VIF_MASK          0x08
#define VIF_VCS             3
#define VIF_MASKED          0x0001
#define VIF_MASK_STATUS     0x8000
#define R_VIF_LINES         0x1C
#define R_VIF_IRQ_MASK      0x60
#define R_VIF_IRQ_FORCE     0x65
#define R_VIF_IRQ_CLEAR     0x6A
#define R_VIF_IRQ_FINAL     0x70
#define R_VIF_IRQ_RAW       0x75
#define VIF_IRQ_START       0x0001
#define VIF_IRQ_LINES       0x0006
#define VIF_IRQ_END         0x0008

#define SCL_IRQ_WORDS       3
#define R_SCL_IRQ_MASK      0x08
#define R_SCL_IRQ_FORCE     0x0C
#define R_SCL_IRQ_CLEAR     0x10
#define R_SCL_IRQ_FLAG      0x13
#define R_SCL_EV_MASK       0x1C
#define R_SCL_EV_FORCE      0x1D
#define R_SCL_EV_CLEAR      0x1E
#define R_SCL_EV_FLAG       0x1F
#define SCL_IRQ_VSYNC       0x0020
#define SCL_IRQ_DONE        0x0004
#define SCL_EV_DONE         0x0002

#define BUS_SCL             42
#define SCL_PORTS           3
#define SCL_MAX_DIM         4096

typedef struct CmdqGroup {
    uint8_t bank, irq, raw;     /* mask, force, clear, final from irq */
    uint8_t bus;
    uint16_t done;              /* set at a frame's end */
} CmdqGroup;

static const CmdqGroup cmdq_groups[] = {
    { 0, 0x50, 0x5C, 51, 0 },
    { 0, 0x54, 0x5D, 51, 0 },
    { 0, 0x58, 0x5E, 51, 0 },
    { 1, 0x50, 0x60, 52, 0x8082 },
    { 1, 0x54, 0x61, 52, 0x1000 },
    { 2, 0x60, 0x70, 53, 0x0840 },
    { 2, 0x64, 0x71, 54, 0 },
    { 2, 0x68, 0x72, 55, 0 },
};
#define CMDQ_GROUPS         ARRAY_SIZE(cmdq_groups)

typedef struct SclPortRegs {
    uint16_t arm_bank;
    uint8_t arm;
    uint16_t arm_bit;
    uint16_t addr_bank;
    uint8_t y, c, shift;
    uint16_t size_bank;
    uint8_t w, h;
    uint16_t stride_bank;
    uint8_t stride;
    uint8_t format;             /* bank 0x1213, 0 for a port with NV12 only */
} SclPortRegs;

#define R_RING_CTRL     0x38
#define   RING_EN       BIT(1)
#define R_RING_Y        0x40        /* last address, size, in 16 bytes */
#define R_RING_C        0x48
#define R_OUT_LINES     0x20
#define FORMAT_PLANES   0x08        /* luma and chroma apart, not YUYV */
#define R_LINE_RING     0x38        /* bank 0x1215: a bit for each port */
#define R_LINE_RING_Y   0x40        /* size - 1 in 8 bytes, 4 for a port */
#define R_LINE_RING_C   0x42

static const SclPortRegs scl_ports[SCL_PORTS] = {
    { 0x1213, 0x01, 0x40, 0x1213, 0x08, 0x10, 3, 0x1213, 0x1A, 0x1B,
      0x1215, 0x54, 0x1E },
    { 0x1213, 0x04, 0x40, 0x1213, 0x50, 0x58, 3, 0x1213, 0x62, 0x63,
      0x1215, 0x58, 0x66 },
    { 0x123A, 0x33, 0x01, 0x123B, 0x10, 0x20, 4, 0x123B, 0x1F, 0x2F,
      0x123B, 0x3F, 0 },
};

/*
 * The ISP's own output to memory (MI_ISP port 1): bank 0x134E has an engine
 * of 0x20 registers a plane, 0x134F r02 the format, 0x133E r50 a window.
 * Its done is bit 15 of the ISP's second CMDQ group.
 */
#define BANK_WDMA       0x134E
#define R_WDMA_CTRL(p)  ((p) * 0x20)
#define   WDMA_ARMED    0x0101
#define   WDMA_START    0x0100
#define R_WDMA_STRIDE   0x04        /* in 16 bytes */
#define R_WDMA_WIDTH    0x05        /* in samples */
#define R_WDMA_HEIGHT   0x03
#define R_WDMA_ADDR     0x06        /* in 16 bytes */
#define WDMA_MAX_WIDTH  4096
#define BANK_WDMA_FMT   0x134F
#define R_WDMA_FMT      0x02
#define   FMT_SWAP_UV   BIT(0)
#define   FMT_SWAP_YC   BIT(1)
#define   FMT_420       BIT(3)
#define   FMT_PACKED    BIT(7)
#define BANK_WDMA_CROP  0x133E
#define R_WDMA_CROP     0x50        /* enable, first and last x, y */
/*
 * The raw picture's engine: bank 0x1358 laid out like the one above, but
 * its width counts four samples; 0x1350 r56 has the precision, 3 for 16
 * bits, with the sensor's 12 at the top. No event of its own.
 */
#define BANK_RAW        0x1358
#define BANK_RAW_FMT    0x1350
#define R_RAW_PRECISION 0x56
#define   RAW_16        0x0003
#define R_WDMA_DONE     0x5D
#define   WDMA_DONE     0x8000

/* Bank 0x1219: enable, the input's w and h, then x, w, y, h */
#define BANK_SCL_CROP   0x1219
#define R_CROP_PORT0    0x00
#define R_CROP_TWO_LEVEL 0x08
#define R_CROP_PORT1    0x10
#define R_SCL_ROUTE     0x03        /* bank 0x1218 */
#define   ROUTE_ONE_LEVEL 0x8000    /* 0: port 1's scaler feeds port 2 */
#define BANK_HVSP1      0x1211
#define R_HVSP1_OUT     0x22        /* w, h */
#define PORT_DIP        2
#define R_DIP_INPUT     0x7C        /* bank 0x123A */
#define   DIP_INPUT_ISP 0x8000
#define R_DIP_FORMAT    0x01        /* bank 0x123B */
#define   DIP_NV12      0x30

typedef struct SclJob {
    uint64_t y, c;
    uint32_t w, h, stride;      /* w is 0 for a port that is not armed */
    uint64_t y_end, c_end;      /* a ring's last byte, 0 for a whole picture */
    uint32_t y_ring, c_ring;
    bool packed;
    SstarSclCrop crop;
} SclJob;

typedef struct SclRing {
    uint64_t y;
    uint32_t w, h;
    uint8_t *data;              /* the ring port's last whole picture */
} SclRing;

enum { PHASE_START, PHASE_LINES, PHASE_END };

struct SstarIfadoIspState {
    SysBusDevice parent_obj;

    MemoryRegion isp_mem, vif_mem, scl_mem;
    qemu_irq isp_irq, vif_irq, scl_irq;
    QEMUTimer *timer;
    Object *sensor;
    Object *pipe;
    SstarRiuState *riu;
    uint32_t fps;
    bool trace;

    uint16_t isp[ISP_BANKS * BANK_REGS];
    uint16_t vif[BANK_REGS];
    uint16_t scl[BANK_REGS];
    uint32_t phase;
    int64_t start_ns, period_ns;
    uint32_t lines;
    uint32_t width;
    uint32_t frames;
    bool vif_frame, busy, armed, wdma, raw;
    SclJob job[SCL_PORTS];
    SclRing ring[SCL_PORTS];
    uint32_t written[SCL_PORTS];
};

static SstarIfadoIspState *isp_state;

static void ifado_update(SstarIfadoIspState *s)
{
    uint64_t bus = 0;
    bool level = false;
    int g, i;

    for (g = 0; g < ISP_GROUPS; g++) {
        uint16_t *r = s->isp + R_ISP_IRQ + 4 * g;

        r[3] = (s->isp[R_ISP_RAW + g] | r[1]) & ~r[0];
        level |= !!r[3];
    }
    qemu_set_irq(s->isp_irq, level);

    for (g = 0; g < CMDQ_GROUPS; g++) {
        const CmdqGroup *c = &cmdq_groups[g];
        uint16_t *r = s->isp + ISP_REG(c->bank, c->irq);
        uint16_t *raw = s->isp + ISP_REG(c->bank, c->raw);

        r[3] = (*raw | r[1]) & ~r[0];
        if (r[3]) {
            bus |= 1ull << c->bus;
        }
    }
    for (i = 51; i <= 55; i++) {
        sstar_cmdq_set_bus(i, bus >> i & 1);
    }

    s->vif[R_VIF_IRQ_FINAL] = (s->vif[R_VIF_IRQ_RAW] | s->vif[R_VIF_IRQ_FORCE]) &
                              ~s->vif[R_VIF_IRQ_MASK];
    qemu_set_irq(s->vif_irq, s->vif[R_VIF_IRQ_FINAL]);

    level = false;
    for (i = 0; i < SCL_IRQ_WORDS; i++) {
        level |= !!(s->scl[R_SCL_IRQ_FLAG + i] & ~s->scl[R_SCL_IRQ_MASK + i]);
    }
    qemu_set_irq(s->scl_irq, level);
    sstar_cmdq_set_bus(BUS_SCL, s->scl[R_SCL_EV_FLAG] & ~s->scl[R_SCL_EV_MASK]);
}

static void isp_mask_latch(SstarIfadoIspState *s)
{
    uint16_t *r = &s->isp[R_ISP_MASK];

    *r = *r & ISP_MASKED ? *r | ISP_MASK_STATUS : *r & ~ISP_MASK_STATUS;
}

static bool vif_running(SstarIfadoIspState *s)
{
    return (s->vif[0] & VIF_CH0_EN) && image_sensor_streaming(s->sensor);
}

static uint64_t scl_addr(SstarIfadoIspState *s, const SclPortRegs *p, int reg)
{
    return ((uint64_t)sstar_riu_get(s->riu, p->addr_bank, reg + 1) << 16 |
            sstar_riu_get(s->riu, p->addr_bank, reg)) << p->shift;
}

static uint32_t scl_ring_word(SstarIfadoIspState *s, int reg, uint32_t low)
{
    return ((sstar_riu_get(s->riu, 0x1213, reg + 1) & 0x7FF) << 16 |
            sstar_riu_get(s->riu, 0x1213, reg)) << 4 | low;
}

static uint32_t scl_line_ring(SstarIfadoIspState *s, int reg)
{
    return (((sstar_riu_get(s->riu, 0x1215, reg + 1) & 0x7FF) << 16 |
             sstar_riu_get(s->riu, 0x1215, reg)) + 1) << 3;
}

static void scl_latch_ring(SstarIfadoIspState *s, SclJob *j, int port)
{
    j->y_end = j->c_end = 0;
    if (port < 2 && (sstar_riu_get(s->riu, 0x1215, R_LINE_RING) &
                     (1 << port))) {
        j->y_ring = scl_line_ring(s, R_LINE_RING_Y + 4 * port);
        j->y_end = j->y + j->y_ring - 1;
        j->c_ring = scl_line_ring(s, R_LINE_RING_C + 4 * port);
        j->c_end = j->c + j->c_ring - 1;
    } else if (port == 0 &&
               (sstar_riu_get(s->riu, 0x1213, R_RING_CTRL) & RING_EN)) {
        j->y_end = scl_ring_word(s, R_RING_Y, 0xF);
        j->y_ring = scl_ring_word(s, R_RING_Y + 2, 0);
        j->c_end = scl_ring_word(s, R_RING_C, 0xF);
        j->c_ring = scl_ring_word(s, R_RING_C + 2, 0);
    } else {
        return;
    }
    if (j->y_end < j->y || j->y_ring < j->stride ||
        (!j->packed && (j->c_end < j->c || j->c_ring < j->stride))) {
        qemu_log_mask(LOG_GUEST_ERROR, "sstar-ifado-isp: ring to 0x%" PRIx64
                      " of 0x%x, 0x%" PRIx64 " of 0x%x\n", j->y_end, j->y_ring,
                      j->c_end, j->c_ring);
        j->w = 0;
    }
}

static void scl_crop(SstarIfadoIspState *s, SstarSclCrop *c, int base)
{
    int v[7], i;

    for (i = 0; i < ARRAY_SIZE(v); i++) {
        v[i] = sstar_riu_get(s->riu, BANK_SCL_CROP, base + i) & 0x1FFF;
    }
    if (!(v[0] & 1)) {
        return;
    }
    if (!v[4] || !v[6] || v[3] + v[4] > v[1] || v[5] + v[6] > v[2]) {
        qemu_log_mask(LOG_GUEST_ERROR, "sstar-ifado-isp: crop %dx%d at %d,%d "
                      "of %dx%d\n", v[4], v[6], v[3], v[5], v[1], v[2]);
        return;
    }
    *c = (SstarSclCrop) { v[1], v[2], v[3], v[5], v[4], v[6] };
}

/*
 * The part of the ISP's stream a port scales.  In the two-level mode port
 * 1's scaler shrinks the stream first and port 2 crops what is left.
 */
static void scl_latch_crop(SstarIfadoIspState *s, SstarSclCrop *c, int port)
{
    bool one_level = s->scl[R_SCL_ROUTE] & ROUTE_ONE_LEVEL;

    *c = (SstarSclCrop) { s->width, s->lines, 0, 0, s->width, s->lines };
    if (port == 0) {
        scl_crop(s, c, R_CROP_PORT0);
    } else if (port == 1 && one_level) {
        scl_crop(s, c, R_CROP_PORT1);
    } else if (!one_level) {
        scl_crop(s, c, R_CROP_TWO_LEVEL);
    }
    if (port == PORT_DIP && !one_level) {
        int w = sstar_riu_get(s->riu, BANK_HVSP1, R_HVSP1_OUT) & 0x1FFF;
        int h = sstar_riu_get(s->riu, BANK_HVSP1, R_HVSP1_OUT + 1) & 0xFFF;

        if (w && h) {
            c->x = (int64_t)c->x * w / c->cw;
            c->w = (int64_t)c->w * w / c->cw;
            c->y = (int64_t)c->y * h / c->ch;
            c->h = (int64_t)c->h * h / c->ch;
            c->cw = w;
            c->ch = h;
        }
    }
}

static void scl_latch(SstarIfadoIspState *s)
{
    int i;

    for (i = 0; i < SCL_PORTS; i++) {
        const SclPortRegs *p = &scl_ports[i];
        uint16_t arm = sstar_riu_get(s->riu, p->arm_bank, p->arm);
        SclJob *j = &s->job[i];

        j->w = 0;
        if (!(arm & p->arm_bit) ||
            (i == PORT_DIP && !(sstar_riu_get(s->riu, p->arm_bank, R_DIP_INPUT) &
                                DIP_INPUT_ISP))) {
            continue;
        }
        sstar_riu_set(s->riu, p->arm_bank, p->arm, arm & ~p->arm_bit);
        j->y = scl_addr(s, p, p->y);
        j->c = scl_addr(s, p, p->c);
        j->w = sstar_riu_get(s->riu, p->size_bank, p->w) & 0x1FFF;
        j->h = sstar_riu_get(s->riu, p->size_bank, p->h) & 0x1FFF;
        j->stride = sstar_riu_get(s->riu, p->stride_bank, p->stride) & 0x1FFF;
        j->packed = p->format && !(sstar_riu_get(s->riu, 0x1213, p->format) &
                                   FORMAT_PLANES);
        if (i == PORT_DIP) {
            j->packed = (sstar_riu_get(s->riu, p->addr_bank, R_DIP_FORMAT) &
                         DIP_NV12) != DIP_NV12;
            sstar_divp_latch();
        }
        scl_latch_crop(s, &j->crop, i);
        if (!j->y || (!j->c && !j->packed) || j->w > SCL_MAX_DIM ||
            j->h > SCL_MAX_DIM || j->h < 2 || j->stride < j->w) {
            qemu_log_mask(LOG_GUEST_ERROR, "sstar-ifado-isp: port %d %ux%u "
                          "stride %u at 0x%" PRIx64 " 0x%" PRIx64 "\n", i,
                          j->w, j->h, j->stride, j->y, j->c);
            j->w = 0;
        }
        if (j->w) {
            j->stride <<= j->packed;
            scl_latch_ring(s, j, i);
        }
        s->armed = true;
    }
}

void sstar_ifado_scale(const uint8_t *in, int stride, int pw, int ph,
                       uint8_t *out, int w, int h, int unit)
{
    g_autofree uint16_t *map = g_new(uint16_t, w);
    int x, y;

    for (x = 0; x < w; x++) {
        map[x] = (x / unit) * (pw / unit) / (w / unit) * unit + x % unit;
    }
    for (y = 0; y < h; y++, out += w) {
        const uint8_t *line = in + (size_t)(y * ph / h) * stride;

        for (x = 0; x < w; x++) {
            out[x] = line[map[x]];
        }
    }
}

static void scl_sample(const uint8_t *in, int pw, int ph,
                       const SstarSclCrop *c, uint8_t *out, int w, int h,
                       int unit)
{
    g_autofree uint16_t *map = g_new(uint16_t, w);
    int x, y;

    for (x = 0; x < w; x++) {
        map[x] = ((int64_t)c->x * w + (int64_t)(x / unit * unit) * c->cw) *
                 (pw / unit) / ((int64_t)w * c->w) * unit + x % unit;
    }
    for (y = 0; y < h; y++, out += w) {
        const uint8_t *line = in + ((int64_t)c->y * h + (int64_t)y * c->ch) *
                                   ph / ((int64_t)h * c->h) * pw;

        for (x = 0; x < w; x++) {
            out[x] = line[map[x]];
        }
    }
}

static void scl_store(uint64_t to, const uint8_t *rows, int bytes, int h,
                      int stride, uint64_t end, uint32_t ring)
{
    int y;

    for (y = 0; y < h; y++, rows += bytes) {
        sstar_miu_rw(to, (void *)rows, bytes, true);
        to += stride;
        if (end && to > end) {
            to -= ring;
        }
    }
}

static uint8_t *scl_yuyv(const uint8_t *nv12, int w, int h)
{
    const uint8_t *uv = nv12 + (size_t)w * h;
    uint8_t *out = g_malloc((size_t)w * h * 2), *to = out;
    int x, y;

    for (y = 0; y < h; y++, nv12 += w) {
        const uint8_t *c = uv + (size_t)MIN(y / 2, h / 2 - 1) * w;

        for (x = 0; x < w; x++) {
            *to++ = nv12[x];
            *to++ = c[x];
        }
    }
    return out;
}

static bool scl_write_ports(SstarIfadoIspState *s)
{
    const uint8_t *y, *uv;
    uint8_t *whole;
    int pw, ph, i;
    bool any = s->armed;
    size_t luma;

    s->armed = false;
    sstar_iford_isp_picture(s->pipe, &y, &uv, &pw, &ph);
    for (i = 0; i < SCL_PORTS; i++) {
        SclJob *j = &s->job[i];

        if (!j->w) {
            continue;
        }
        if (i == PORT_DIP) {
            sstar_divp_stream(y, uv, pw, ph, &j->crop);
            goto written;
        }
        j->w &= ~1;
        luma = (size_t)j->w * j->h;
        whole = g_malloc0(luma + luma / 2);
        scl_sample(y, pw, ph, &j->crop, whole, j->w, j->h, 1);
        scl_sample(uv, pw, ph / 2, &j->crop, whole + luma, j->w, j->h / 2, 2);
        sstar_gop_scl(i, &(SstarNv12) { whole, whole + luma, j->w, j->w,
                                        j->w, j->h });
        if (j->packed) {
            g_autofree uint8_t *yuyv = scl_yuyv(whole, j->w, j->h);

            scl_store(j->y, yuyv, j->w * 2, j->h, j->stride, j->y_end,
                      j->y_ring);
        } else {
            scl_store(j->y, whole, j->w, j->h, j->stride, j->y_end,
                      j->y_ring);
            scl_store(j->c, whole + luma, j->w, j->h / 2, j->stride, j->c_end,
                      j->c_ring);
        }
        g_free(s->ring[i].data);
        s->ring[i] = (SclRing) { 0 };
        if (j->y_end) {
            s->ring[i] = (SclRing) { j->y, j->w, j->h, g_steal_pointer(&whole) };
        }
        g_free(whole);
        if (i == 0) {
            sstar_riu_set(s->riu, 0x1215, R_OUT_LINES, j->h);
        }
written:
        if (s->trace) {
            qemu_log("sstar-ifado-isp: frame %u port %d %ux%u at 0x%" PRIx64
                     "\n", s->frames, i, j->w, j->h, j->y);
        }
        j->w = 0;
        s->written[i]++;
    }
    return any;
}

static void wdma_latch(SstarIfadoIspState *s)
{
    int p;

    s->raw = sstar_riu_get(s->riu, BANK_RAW, 0) & 1;
    s->wdma = false;
    for (p = 0; p < 2; p++) {
        uint16_t ctrl = sstar_riu_get(s->riu, BANK_WDMA, R_WDMA_CTRL(p));

        if ((ctrl & WDMA_ARMED) == WDMA_ARMED) {
            sstar_riu_set(s->riu, BANK_WDMA, R_WDMA_CTRL(p),
                          ctrl & ~WDMA_START);
            s->wdma |= p == 0;
        }
    }
}

static void wdma_plane(SstarIfadoIspState *s, int p, const uint8_t *y,
                       const uint8_t *uv, int pw, int ph)
{
    int base = R_WDMA_CTRL(p);
    uint16_t fmt = sstar_riu_get(s->riu, BANK_WDMA_FMT, R_WDMA_FMT);
    uint64_t to = ((uint64_t)sstar_riu_get(s->riu, BANK_WDMA,
                                           base + R_WDMA_ADDR + 1) << 16 |
                   sstar_riu_get(s->riu, BANK_WDMA, base + R_WDMA_ADDR)) << 4;
    int stride = sstar_riu_get(s->riu, BANK_WDMA, base + R_WDMA_STRIDE) << 4;
    int w = sstar_riu_get(s->riu, BANK_WDMA, base + R_WDMA_WIDTH) & ~1;
    int h = sstar_riu_get(s->riu, BANK_WDMA, base + R_WDMA_HEIGHT);
    int swap_uv = !!(fmt & FMT_SWAP_UV), yc = !!(fmt & FMT_SWAP_YC);
    bool packed = fmt & FMT_PACKED, half = p && (fmt & FMT_420);
    int x0 = 0, y0 = 0, x, l, bytes = packed ? w * 2 : w;
    g_autofree uint8_t *line = NULL;

    if (s->trace) {
        qemu_log("sstar-ifado-isp: output plane %d ctrl %04x format %04x, "
                 "%dx%d stride %d to 0x%" PRIx64 "\n", p,
                 sstar_riu_get(s->riu, BANK_WDMA, base), fmt, w, h, stride,
                 to);
    }
    if (!(sstar_riu_get(s->riu, BANK_WDMA, base) & 1) || !to || !w || !h ||
        w > WDMA_MAX_WIDTH || stride < bytes) {
        return;
    }
    if (sstar_riu_get(s->riu, BANK_WDMA_CROP, R_WDMA_CROP) & 1) {
        x0 = sstar_riu_get(s->riu, BANK_WDMA_CROP, R_WDMA_CROP + 1) & 0x1FFE;
        y0 = sstar_riu_get(s->riu, BANK_WDMA_CROP, R_WDMA_CROP + 3) & 0x1FFF;
    }
    if (x0 + w > pw || y0 + (half ? h * 2 : h) > ph) {
        qemu_log_mask(LOG_GUEST_ERROR, "sstar-ifado-isp: output %dx%d at "
                      "%d,%d of %dx%d\n", w, h, x0, y0, pw, ph);
        return;
    }
    line = g_malloc(bytes);
    for (l = 0; l < h; l++) {
        const uint8_t *yl = y + (size_t)(y0 + l) * pw + x0;
        const uint8_t *cl = uv + (size_t)(half ? y0 / 2 + l : (y0 + l) / 2) *
                            pw + x0;

        for (x = 0; x < w; x++) {
            uint8_t c = cl[swap_uv ? x ^ 1 : x];

            if (packed) {
                line[2 * x + yc] = yl[x];
                line[2 * x + !yc] = c;
            } else {
                line[x] = p ? c : yl[x];
            }
        }
        sstar_miu_rw(to + (uint64_t)l * stride, line, bytes, true);
    }
}

static void wdma_write(SstarIfadoIspState *s)
{
    const uint8_t *y, *uv;
    g_autofree uint8_t *whole = NULL;
    int pw, ph, p, w = s->width & ~1, h = s->lines & ~1;
    size_t luma = (size_t)w * h;

    if (!s->wdma) {
        return;
    }
    s->wdma = false;
    if (luma) {
        whole = g_malloc(luma + luma / 2);
        sstar_iford_isp_picture(s->pipe, &y, &uv, &pw, &ph);
        sstar_ifado_scale(y, pw, pw, ph, whole, w, h, 1);
        sstar_ifado_scale(uv, pw, pw, ph / 2, whole + luma, w, h / 2, 2);
        for (p = 0; p < 2; p++) {
            wdma_plane(s, p, whole, whole + luma, w, h);
        }
    }
    s->isp[R_WDMA_DONE] |= WDMA_DONE;
}

static void raw_write(SstarIfadoIspState *s)
{
    uint64_t to = ((uint64_t)sstar_riu_get(s->riu, BANK_RAW,
                                           R_WDMA_ADDR + 1) << 16 |
                   sstar_riu_get(s->riu, BANK_RAW, R_WDMA_ADDR)) << 4;
    int stride = sstar_riu_get(s->riu, BANK_RAW, R_WDMA_STRIDE) << 4;
    int w = sstar_riu_get(s->riu, BANK_RAW, R_WDMA_WIDTH) * 4;
    int h = sstar_riu_get(s->riu, BANK_RAW, R_WDMA_HEIGHT);
    uint16_t fmt = sstar_riu_get(s->riu, BANK_RAW_FMT, R_RAW_PRECISION);
    g_autofree uint16_t *line = NULL;
    const uint16_t *bayer;
    int bw, bh, x, y;

    if (!s->raw) {
        return;
    }
    s->raw = false;
    if (!to || !w || !h) {
        return;
    }
    if ((fmt & RAW_16) != RAW_16) {
        qemu_log_mask(LOG_UNIMP, "sstar-ifado-isp: raw picture of "
                      "precision %d\n", fmt & RAW_16);
        return;
    }
    if (w > s->width || h > s->lines || stride < w * 2) {
        qemu_log_mask(LOG_GUEST_ERROR, "sstar-ifado-isp: raw picture %dx%d "
                      "stride %d of %ux%u\n", w, h, stride, s->width,
                      s->lines);
        return;
    }
    sstar_iford_isp_bayer(s->pipe, &bayer, &bw, &bh);
    line = g_new(uint16_t, w);
    for (y = 0; y < h; y++) {
        const uint16_t *in = bayer + (size_t)bw *
                             ((y * bh / (int)s->lines & ~1) | (y & 1));

        for (x = 0; x < w; x++) {
            line[x] = cpu_to_le16(in[(x * bw / (int)s->width & ~1) | (x & 1)]
                                  << 4);
        }
        sstar_miu_rw(to + (uint64_t)y * stride, line, w * 2, true);
    }
}

static void csi_received(SstarIfadoIspState *s, uint32_t w, uint32_t h)
{
    static const uint16_t banks[] = { 0x153B, 0x153E };
    size_t i;

    for (i = 0; i < ARRAY_SIZE(banks); i++) {
        uint16_t on = sstar_riu_get(s->riu, banks[i], 0);
        uint16_t clear = sstar_riu_get(s->riu, banks[i], R_CSI_SIZE_CLEAR);

        if (w && (on & CSI_LANES)) {
            sstar_riu_set(s->riu, banks[i], R_CSI_LINES, h & 0xFFF);
            sstar_riu_set(s->riu, banks[i], R_CSI_PIXELS, w & 0x3FFF);
        } else if (clear & 1) {
            sstar_riu_set(s->riu, banks[i], R_CSI_LINES, 0);
            sstar_riu_set(s->riu, banks[i], R_CSI_PIXELS, 0);
        }
        sstar_riu_set(s->riu, banks[i], R_CSI_SIZE_CLEAR, clear & ~1);
    }
}

static void ifado_frame_start(SstarIfadoIspState *s)
{
    ImageSensorExposure e = { 0 };
    int i;

    image_sensor_frame_start(s->sensor);
    image_sensor_exposure(s->sensor, &e);
    s->lines = e.height ? e.height : 1;
    s->width = e.width;
    s->start_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    s->period_ns = image_sensor_frame_ns(s->sensor);
    if (!s->period_ns) {
        s->period_ns = NANOSECONDS_PER_SECOND / MAX(s->fps, 1);
    }
    for (i = 0; i < VIF_VCS; i++) {
        uint16_t *r = &s->vif[R_VIF_MASK + i];

        *r = *r & VIF_MASKED ? *r | VIF_MASK_STATUS : *r & ~VIF_MASK_STATUS;
    }
    s->vif_frame = !(s->vif[R_VIF_MASK] & VIF_MASK_STATUS);
    isp_mask_latch(s);
    if (s->vif_frame) {
        s->vif[R_VIF_IRQ_RAW] |= VIF_IRQ_START;
        s->isp[R_ISP_RAW] |= G0_FS_RISING;
        if ((s->isp[0] & 1) && !(s->isp[R_ISP_MASK] & ISP_MASK_STATUS)) {
            s->busy = true;
            wdma_latch(s);
            s->isp[R_ISP_RAW] |= G0_VSYNC | G0_BUSY_RISING;
            s->scl[R_SCL_IRQ_FLAG] |= SCL_IRQ_VSYNC;
            scl_latch(s);
        }
    }
    if (s->trace) {
        qemu_log("sstar-ifado-isp: %" PRId64 " us frame %u vif %d isp %d, "
                 "en %04x isp mask %04x vif mask %04x\n",
                 qemu_clock_get_us(QEMU_CLOCK_VIRTUAL), s->frames,
                 s->vif_frame, s->busy, s->isp[0], s->isp[R_ISP_MASK],
                 s->vif[R_VIF_MASK]);
    }
}

static void ifado_frame_end(SstarIfadoIspState *s)
{
    int g;

    csi_received(s, s->width, s->lines);
    if (s->vif_frame) {
        s->vif[R_VIF_IRQ_RAW] |= VIF_IRQ_END;
        s->isp[R_ISP_RAW] |= G0_FS_FALLING;
    }
    if (s->busy) {
        s->busy = false;
        sstar_iford_isp_frame(s->pipe);
        if (scl_write_ports(s)) {
            s->scl[R_SCL_EV_FLAG] |= SCL_EV_DONE;
            s->scl[R_SCL_IRQ_FLAG] |= SCL_IRQ_DONE;
        }
        wdma_write(s);
        raw_write(s);
        s->isp[R_ISP_RAW + 1] |= G1_OUTPUT_DONE;
        s->isp[R_ISP_RAW] |= G0_BUSY_FALLING;
        for (g = 0; g < CMDQ_GROUPS; g++) {
            s->isp[ISP_REG(cmdq_groups[g].bank, cmdq_groups[g].raw)] |=
                cmdq_groups[g].done;
        }
        s->frames++;
    }
}

static void ifado_schedule(SstarIfadoIspState *s)
{
    if (!timer_pending(s->timer) && (s->vif[0] & VIF_CH0_EN)) {
        timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                            10 * SCALE_MS);
    }
}

static void ifado_timer(void *opaque)
{
    SstarIfadoIspState *s = opaque;
    int64_t active;
    int i;

    if (s->phase == PHASE_START && !vif_running(s)) {
        for (i = 0; i < VIF_VCS; i++) {
            uint16_t *r = &s->vif[R_VIF_MASK + i];

            *r = *r & VIF_MASKED ? *r | VIF_MASK_STATUS
                                 : *r & ~VIF_MASK_STATUS;
        }
        csi_received(s, 0, 0);
        ifado_schedule(s);
        return;
    }
    switch (s->phase) {
    case PHASE_START:
        ifado_frame_start(s);
        break;
    case PHASE_LINES:
        if (s->vif_frame) {
            s->vif[R_VIF_IRQ_RAW] |= VIF_IRQ_LINES;
        }
        break;
    case PHASE_END:
        ifado_frame_end(s);
        break;
    }
    active = s->period_ns * 3 / 4;
    s->phase = (s->phase + 1) % 3;
    timer_mod(s->timer, s->start_ns + (s->phase == PHASE_LINES ? active / 2 :
                                       s->phase == PHASE_END ? active :
                                       s->period_ns));
    ifado_update(s);
}

static uint32_t ifado_line(SstarIfadoIspState *s)
{
    int64_t t = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->start_ns;
    int64_t active = s->period_ns * 3 / 4;

    if (!s->vif_frame || s->phase == PHASE_START || !active) {
        return s->vif_frame ? s->lines : 0;
    }
    return MIN(t * s->lines / active, s->lines);
}

static uint64_t reg_read(uint16_t v, hwaddr off, unsigned size)
{
    if ((off & 3) >= 2) {
        return 0;
    }
    return off & 1 ? v >> 8 : (size == 1 ? (v & 0xFF) : v);
}

static uint16_t reg_merge(uint16_t old, hwaddr off, uint64_t val,
                          unsigned size, uint16_t *mask)
{
    *mask = size == 1 ? (off & 1 ? 0xFF00 : 0x00FF) : 0xFFFF;
    if (size == 1 && (off & 1)) {
        val <<= 8;
    }
    return (old & ~*mask) | (val & *mask);
}

static uint64_t isp_read(void *opaque, hwaddr off, unsigned size)
{
    SstarIfadoIspState *s = opaque;
    int r = off >> 2;

    if (r == R_ISP_LINES) {
        return reg_read(ifado_line(s), off, size);
    }
    return reg_read(s->isp[r], off, size);
}

static void isp_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    SstarIfadoIspState *s = opaque;
    int r = off >> 2, g;
    uint16_t mask, v;

    if ((off & 3) >= 2) {
        return;
    }
    v = reg_merge(s->isp[r], off, val, size, &mask);
    if (r >= R_ISP_RAW && r < R_ISP_RAW + ISP_GROUPS) {
        return;
    }
    if (r >= R_ISP_IRQ && r < R_ISP_IRQ + 4 * ISP_GROUPS) {
        g = (r - R_ISP_IRQ) / 4;
        switch ((r - R_ISP_IRQ) & 3) {
        case 2:
            s->isp[R_ISP_RAW + g] &= ~(v & mask);
            v = 0;
            break;
        case 3:
            return;
        }
    }
    for (g = 0; g < CMDQ_GROUPS; g++) {
        const CmdqGroup *c = &cmdq_groups[g];

        if (r == ISP_REG(c->bank, c->raw) ||
            r == ISP_REG(c->bank, c->irq + 3)) {
            return;
        }
        if (r == ISP_REG(c->bank, c->irq + 2)) {
            s->isp[ISP_REG(c->bank, c->raw)] &= ~(v & mask);
            v = 0;
        }
    }
    if (r == R_ISP_MASK) {
        v = (v & ~ISP_MASK_STATUS) | (s->isp[r] & ISP_MASK_STATUS);
    }
    s->isp[r] = v;
    if ((r == R_ISP_MASK || r == R_ISP_SHADOW) &&
        (s->isp[R_ISP_SHADOW] & SHADOW_OFF)) {
        isp_mask_latch(s);
    }
    ifado_update(s);
}

static uint64_t vif_read(void *opaque, hwaddr off, unsigned size)
{
    SstarIfadoIspState *s = opaque;
    int r = off >> 2;

    if (r == R_VIF_LINES) {
        return reg_read(ifado_line(s), off, size);
    }
    return reg_read(s->vif[r], off, size);
}

static void vif_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    SstarIfadoIspState *s = opaque;
    int r = off >> 2;
    uint16_t mask, v;

    if ((off & 3) >= 2 || r == R_VIF_IRQ_FINAL || r == R_VIF_IRQ_RAW) {
        return;
    }
    v = reg_merge(s->vif[r], off, val, size, &mask);
    if (r >= R_VIF_MASK && r < R_VIF_MASK + VIF_VCS) {
        v = (v & ~VIF_MASK_STATUS) | (s->vif[r] & VIF_MASK_STATUS);
        if (!vif_running(s)) {
            v = v & VIF_MASKED ? v | VIF_MASK_STATUS : v & ~VIF_MASK_STATUS;
        }
    } else if (r == R_VIF_IRQ_CLEAR) {
        s->vif[R_VIF_IRQ_RAW] &= ~(v & mask);
        v = 0;
    }
    s->vif[r] = v;
    ifado_schedule(s);
    ifado_update(s);
}

static uint64_t scl_read(void *opaque, hwaddr off, unsigned size)
{
    SstarIfadoIspState *s = opaque;

    return reg_read(s->scl[off >> 2], off, size);
}

static void scl_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    SstarIfadoIspState *s = opaque;
    int r = off >> 2;
    uint16_t mask, v;

    if ((off & 3) >= 2 || r == R_SCL_EV_FLAG ||
        (r >= R_SCL_IRQ_FLAG && r < R_SCL_IRQ_FLAG + SCL_IRQ_WORDS)) {
        return;
    }
    v = reg_merge(s->scl[r], off, val, size, &mask);
    if (r >= R_SCL_IRQ_CLEAR && r < R_SCL_IRQ_CLEAR + SCL_IRQ_WORDS) {
        s->scl[R_SCL_IRQ_FLAG + r - R_SCL_IRQ_CLEAR] &= ~(v & mask);
        v = 0;
    } else if (r == R_SCL_EV_CLEAR) {
        s->scl[R_SCL_EV_FLAG] &= ~(v & mask);
        v = 0;
    } else if (r == R_SCL_EV_FORCE) {
        s->scl[R_SCL_EV_FLAG] |= v & mask;
    }
    s->scl[r] = v;
    ifado_update(s);
}

#define IFADO_OPS(name) \
static const MemoryRegionOps name ## _ops = { \
    .read = name ## _read, \
    .write = name ## _write, \
    .endianness = DEVICE_LITTLE_ENDIAN, \
    .valid.min_access_size = 1, \
    .valid.max_access_size = 4, \
    .impl.min_access_size = 1, \
    .impl.max_access_size = 2, \
}
IFADO_OPS(isp);
IFADO_OPS(vif);
IFADO_OPS(scl);

uint32_t sstar_ifado_scl_ticket(uint64_t miu_y)
{
    SstarIfadoIspState *s = isp_state;
    int i;

    for (i = 0; s && miu_y && i < SCL_PORTS; i++) {
        const SclPortRegs *p = &scl_ports[i];

        if ((s->job[i].w && s->job[i].y == miu_y) ||
            ((sstar_riu_get(s->riu, p->arm_bank, p->arm) & p->arm_bit) &&
             scl_addr(s, p, p->y) == miu_y)) {
            return (s->written[i] + 1) << 2 | (i + 1);
        }
    }
    return 0;
}

bool sstar_ifado_scl_written(uint32_t ticket)
{
    SstarIfadoIspState *s = isp_state;
    int i = (ticket & 3) - 1;

    return !s || i < 0 ||
           ((s->written[i] - (ticket >> 2)) & 0x3FFFFFFF) < 0x20000000;
}

bool sstar_ifado_scl_ring(uint64_t miu_y, uint32_t w, uint32_t h,
                          const uint8_t **y, const uint8_t **uv,
                          uint32_t *stride)
{
    int i;

    for (i = 0; isp_state && miu_y && i < SCL_PORTS; i++) {
        SclRing *r = &isp_state->ring[i];

        if (r->y == miu_y && r->w >= w && r->h >= h) {
            *y = r->data;
            *uv = r->data + (size_t)r->w * r->h;
            *stride = r->w;
            return true;
        }
    }
    return false;
}

static void ifado_reset(DeviceState *dev)
{
    SstarIfadoIspState *s = SSTAR_IFADO_ISP(dev);
    int g;

    timer_del(s->timer);
    memset(s->isp, 0, sizeof(s->isp));
    memset(s->vif, 0, sizeof(s->vif));
    memset(s->scl, 0, sizeof(s->scl));
    memset(s->job, 0, sizeof(s->job));
    for (g = 0; g < ISP_GROUPS; g++) {
        s->isp[R_ISP_IRQ + 4 * g] = 0xFFFF;
    }
    for (g = 0; g < CMDQ_GROUPS; g++) {
        s->isp[ISP_REG(cmdq_groups[g].bank, cmdq_groups[g].irq)] = 0xFFFF;
    }
    s->vif[R_VIF_IRQ_MASK] = 0xFFFF;
    for (g = 0; g < SCL_IRQ_WORDS; g++) {
        s->scl[R_SCL_IRQ_MASK + g] = 0xFFFF;
    }
    s->scl[R_SCL_EV_MASK] = 0xFFFF;
    s->phase = PHASE_START;
    s->vif_frame = s->busy = s->armed = s->wdma = s->raw = false;
    for (g = 0; g < SCL_PORTS; g++) {
        g_free(s->ring[g].data);
        s->ring[g] = (SclRing) { 0 };
    }
    s->frames = 0;
    ifado_update(s);
}

static void ifado_realize(DeviceState *dev, Error **errp)
{
    SstarIfadoIspState *s = SSTAR_IFADO_ISP(dev);

    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, ifado_timer, s);
    isp_state = s;
}

static void ifado_init(Object *obj)
{
    SstarIfadoIspState *s = SSTAR_IFADO_ISP(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->isp_mem, obj, &isp_ops, s, "sstar-ifado-isp",
                          sizeof(s->isp) * 2);
    memory_region_init_io(&s->vif_mem, obj, &vif_ops, s, "sstar-ifado-vif",
                          sizeof(s->vif) * 2);
    memory_region_init_io(&s->scl_mem, obj, &scl_ops, s, "sstar-ifado-scl",
                          sizeof(s->scl) * 2);
    sysbus_init_mmio(sbd, &s->isp_mem);
    sysbus_init_mmio(sbd, &s->vif_mem);
    sysbus_init_mmio(sbd, &s->scl_mem);
    sysbus_init_irq(sbd, &s->isp_irq);
    sysbus_init_irq(sbd, &s->vif_irq);
    sysbus_init_irq(sbd, &s->scl_irq);
}

static const Property ifado_props[] = {
    DEFINE_PROP_LINK("sensor", SstarIfadoIspState, sensor, TYPE_OBJECT,
                     Object *),
    DEFINE_PROP_LINK("pipe", SstarIfadoIspState, pipe, TYPE_OBJECT, Object *),
    DEFINE_PROP_LINK("riu", SstarIfadoIspState, riu, TYPE_SSTAR_RIU,
                     SstarRiuState *),
    DEFINE_PROP_UINT32("fps", SstarIfadoIspState, fps, 25),
    DEFINE_PROP_BOOL("trace", SstarIfadoIspState, trace, false),
};

static void ifado_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    device_class_set_legacy_reset(dc, ifado_reset);
    device_class_set_props(dc, ifado_props);
    dc->realize = ifado_realize;
}

static const TypeInfo ifado_info = {
    .name = TYPE_SSTAR_IFADO_ISP,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SstarIfadoIspState),
    .instance_init = ifado_init,
    .class_init = ifado_class_init,
};

static void ifado_register(void)
{
    type_register_static(&ifado_info);
}

type_init(ifado_register)
