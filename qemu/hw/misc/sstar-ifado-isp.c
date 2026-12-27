/*
 * SigmaStar Ifado (SSC373, SSC375) realtime camera path: VIF, the ISP's
 * interrupts and the scaler's ports, on the sensor's frame clock.
 *
 * "ifliegen" (SSC385, SSC385D): the same VIF, ISP, DMA, table loader and CSI
 * registers, the ISP in two halves with a frame done each, and another
 * scaler, whose ports are Iford's: a bank each from 0x1253 with a DMA engine
 * a plane, a format bank each from 0x1227 and a crop each in 0x1215 to
 * 0x1217; its interrupts and CMDQ event are in banks 0x1210 and 0x1211.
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
#define G0_FRAME_DONE       (1u << 5)
#define G0_BUSY_RISING      (1u << 9)
#define G0_BUSY_FALLING     (1u << 10)
#define G0_VSYNC            (1u << 12)
#define G1_OUTPUT_DONE      (1u << 14)

#define VIF_CH0_EN          0x8000
#define CSI_MACS            2           /* banks 0x153B and 0x153E */
#define CSI_LANES           0x003C
#define R_CSI_ERR_IRQ       0x03        /* mask, force, clear */
#define R_CSI_RPT_IRQ       0x06
#define R_CSI_ERR_SRC       0x0C        /* and raw */
#define R_CSI_RPT_SRC       0x0E
#define CSI_RPT_VC0_DONE    (1u << 6)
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

#define G1_FE_DONE          (1u << 6)   /* Ifliegen's ISP halves */
#define G1_BE_DONE          (1u << 12)
#define G3_FE_IDLE          (1u << 14)
#define G3_BE_IDLE          (1u << 15)
#define G6_FE_START         (1u << 0)
#define G6_BE_START         (1u << 1)

/* Ifliegen's scaler, an input at a time: the ISP, VIF, memory */
#define IFL_INPUTS          3
#define BANK_IFL_SCL        0x1210
#define IFL_SCL_BANKS       2
#define R_IFL_CLEAR         ISP_REG(1, 0x30)
#define IFL_IRQ_WORDS       3
typedef struct IflSclInput {
    uint16_t mask, flag;        /* three words each */
    uint16_t event;             /* mask and force; flag and clear */
    uint8_t bus;
    uint32_t vsync, done;
} IflSclInput;

static const IflSclInput ifl_inputs[IFL_INPUTS] = {
    { ISP_REG(1, 0x33), ISP_REG(1, 0x39), 0x20, 42, 1u << 0, 1u << 3 },
    { ISP_REG(1, 0x3C), ISP_REG(1, 0x42), 0x22, 43, 1u << 1, 1u << 4 },
    { ISP_REG(1, 0x57), ISP_REG(1, 0x5D), 0x28, 46, 1u << 26, 1u << 6 },
};
#define IFL_EV_DONE         0x04

#define BANK_IFL_PORT(n)    (0x1253 + (n))
#define BANK_IFL_FORMAT(n)  (0x1227 + (n))
#define BANK_IFL_CROP(n)    (0x1215 + (n))
#define IFL_PLANE_C         0x20
#define R_IFL_CTRL          0x00
#define   IFL_ARMED         0x0011      /* enable and trigger */
#define   IFL_TRIGGER       0x0010
#define R_IFL_HEIGHT        0x03
#define R_IFL_PITCH         0x04        /* in 16 bytes */
#define R_IFL_WIDTH         0x05
#define R_IFL_ADDR          0x06        /* in 16 bytes */
#define R_IFL_RING_LINES    0x13        /* less 1, for the JPEG encoder */
#define R_IFL_RING_MODE     0x14
#define   IFL_RING_LINES    0x0010
#define R_IFL_RING_SIZE     0x18        /* in 16 bytes */
#define   IFL_RING_EN       0x8000      /* in its high half */
#define R_IFL_RING_END      0x1C
#define R_IFL_FORMAT        0x02
#define   IFL_SWAP_UV       BIT(0)
#define   IFL_PACKED        BIT(7)
#define R_IFL_CROP          0x10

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
    { 1, 0x50, 0x60, 52, 0x0082 },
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
 * VIF's write DMA and the ISP's raw picture: an engine a channel in bank
 * 0x1358, with a FIFO of buffers and one of finished frames. A sample's
 * format is in bank 0x1350. The interrupts are groups of bank 0x130C, a bit
 * for each channel.
 */
#define BANK_SGW        0x1358
#define SGW_CHANNELS    2
#define SGW_REGS        0x20
#define R_SG_CTRL       0x00
#define   SG_EN         BIT(0)
#define   SG_CLEAR      BIT(3)
#define   SG_PUSH       BIT(4)
#define   SG_STATUS_CLEAR BIT(5)
#define   SG_PULSES     0x01F8
#define   SG_TRIGGER    BIT(8)
#define   SG_RESET      0xF000
#define R_SG_MODE       0x01
#define   SG_QUEUE      0x0030      /* 1: buffers queue, 0: one stays */
#define R_SG_HEIGHT     0x03
#define R_SG_PITCH      0x04        /* in 16 bytes */
#define   SG_SKIP       0x8000
#define R_SG_WIDTH      0x05        /* in samples, or in fours */
#define R_SG_ADDR       0x06        /* in 16 bytes */
#define R_SG_INFO       0x0C
#define   SG_POP        BIT(7)
#define R_SG_INFO_DATA  0x0E
#define R_SG_EVENT      0x10        /* clear, status */
#define   SG_EVENT_LINES 0x01
#define R_SG_CUSTOM     0x17
#define R_SG_STATUS     0x1A        /* address, time, flags */
#define   SG_STATUS_EOF BIT(8)
#define   SG_STATUS_READY BIT(23)
#define SG_FIFO         5
#define SG_DONE_FIFO    4
#define BANK_SGW_FMT    0x1350
#define R_SGW_FMT(ch)   ((ch) * 2)
#define   SGW_FOURS     BIT(2)

#define DI_GROUPS       8
#define R_DI_RAW        0x20
#define DI_END          0
#define DI_LINES        1
#define DI_START        5

/* The ISP's input from memory: banks 0x1368 and 0x1364 */
#define BANK_SGR        0x1368
#define BANK_SGR_FMT    0x1364
#define R_SGR_START_X   0x05
#define R_ISP_RAW_PATH  0x10
#define   RAW_FETCH     BIT(1)
#define ISP_HZ          288000000
#define G0_CMDQ_RAW     ISP_REG(0, 0x5C)
#define   RDMA0_DONE    BIT(14)
#define G1_CMDQ_RAW     ISP_REG(1, 0x60)
#define   MLOAD_DONE    BIT(15)

/* The loader of the ISP's tables, bank 0x130D */
#define R_ML_ID         0x00        /* to load, to read */
#define R_ML_AMOUNT     0x01        /* entries - 1 */
#define R_ML_TO         0x02
#define R_ML_FROM       0x03        /* in 16 bytes */
#define R_ML_READ_ADDR  0x05
#define R_ML_READ_DATA  0x06
#define R_ML_PULSE      0x09
#define   ML_PUSH       BIT(0)
#define   ML_START      BIT(1)
#define   ML_READ       BIT(2)
#define   ML_ERROR_CLEAR BIT(3)
#define R_ML_STATUS     0x0A
#define   ML_ERROR      BIT(0)
#define   ML_BUSY       BIT(1)
#define R_ML_MODE       0x0B
#define   ML_NOT_FULL   BIT(10)
#define   ML_IS_DONE    BIT(11)
#define   ML_WAIT_IDLE  BIT(12)
#define   ML_RESET      BIT(15)
#define R_ML_READ_HIGH  0x0C
#define ML_TABLES       32
#define ML_ENTRIES      1024
#define ML_JOBS         32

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
    bool packed, swap_uv;
    SstarSclCrop crop;
} SclJob;

typedef struct SclRing {
    uint64_t y;
    uint32_t w, h;
    uint8_t *data;              /* the ring port's last whole picture */
} SclRing;

typedef struct SgBuffer {
    uint64_t addr;
    uint32_t stride, w, h;
    uint8_t custom;
    bool skip;
} SgBuffer;

typedef struct SgwChannel {
    SgBuffer fifo[SG_FIFO];
    uint32_t done_addr[SG_DONE_FIFO], done_time[SG_DONE_FIFO];
    uint32_t done_flags[SG_DONE_FIFO];
    uint32_t last_addr, last_time;
    uint8_t n, pushed, done_n;
    bool active;
} SgwChannel;

typedef struct CsiMac {
    SstarIfadoIspState *isp;
    MemoryRegion mem;
    uint16_t r[BANK_REGS];
} CsiMac;

typedef struct MloadJob {
    uint8_t id, size;           /* bytes an entry */
    uint16_t to;
    uint32_t n;
    uint64_t from;
} MloadJob;

enum { PHASE_START, PHASE_LINES, PHASE_END };

struct SstarIfadoIspState {
    SysBusDevice parent_obj;

    MemoryRegion isp_mem, vif_mem, scl_mem, sgw_mem, di_mem, sgr_mem, ml_mem;
    qemu_irq isp_irq, vif_irq, scl_irq, di_irq, csi_irq;
    QEMUTimer *timer, *fetch_timer, *ml_timer;
    Object *sensor;
    Object *pipe;
    SstarRiuState *riu;
    uint32_t fps;
    bool trace;
    bool ifliegen;

    MemoryRegion ifl_mem;
    uint16_t ifl[IFL_SCL_BANKS * BANK_REGS];
    uint64_t ifl_raw;           /* the scaler's interrupts */
    uint8_t ifl_event[IFL_INPUTS];

    uint16_t isp[ISP_BANKS * BANK_REGS];
    uint16_t vif[BANK_REGS];
    uint16_t scl[BANK_REGS];
    CsiMac csi[CSI_MACS];
    uint16_t sgw[BANK_REGS];
    uint16_t di[BANK_REGS];
    uint16_t sgr[BANK_REGS];
    SgwChannel sg[SGW_CHANNELS];
    SgBuffer fetch;
    uint16_t ml[BANK_REGS];
    MloadJob ml_job[ML_JOBS];
    uint32_t ml_jobs;
    bool ml_waiting;
    uint64_t table[ML_TABLES][ML_ENTRIES];
    uint32_t phase;
    int64_t start_ns, period_ns;
    uint32_t lines;
    uint32_t width;
    uint32_t frames;
    bool vif_frame, busy, armed, wdma, fetching;
    SclJob job[SCL_PORTS];
    SclRing ring[SCL_PORTS];
    uint32_t written[SCL_PORTS];
};

static SstarIfadoIspState *isp_state;

static void ifl_scl_update(SstarIfadoIspState *s)
{
    int n, i;

    for (n = 0; n < IFL_INPUTS; n++) {
        const IflSclInput *in = &ifl_inputs[n];
        bool level = false;

        for (i = 0; i < IFL_IRQ_WORDS; i++) {
            uint16_t v = s->ifl_raw >> 16 * i & ~s->ifl[in->mask + i];

            s->ifl[in->flag + i] = v;
            level |= !!v;
        }
        if (n == 0) {
            qemu_set_irq(s->scl_irq, level);
        }
        sstar_cmdq_set_bus(in->bus, (s->ifl_event[n] & ~s->ifl[in->event]) |
                                    s->ifl[in->event] >> 8);
    }
}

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

    level = false;
    for (g = 0; g < DI_GROUPS; g++) {
        uint16_t *r = s->di + 4 * g;

        r[3] = (s->di[R_DI_RAW + g] | r[1]) & ~r[0];
        level |= !!r[3];
    }
    qemu_set_irq(s->di_irq, level);

    level = false;
    for (g = 0; g < CSI_MACS; g++) {
        uint16_t *r = s->csi[g].r;

        r[R_CSI_ERR_SRC] = (r[R_CSI_ERR_SRC + 1] | r[R_CSI_ERR_IRQ + 1]) &
                           ~r[R_CSI_ERR_IRQ];
        r[R_CSI_RPT_SRC] = (r[R_CSI_RPT_SRC + 1] | r[R_CSI_RPT_IRQ + 1]) &
                           ~r[R_CSI_RPT_IRQ];
        level |= r[R_CSI_ERR_SRC] || r[R_CSI_RPT_SRC];
    }
    qemu_set_irq(s->csi_irq, level);

    s->vif[R_VIF_IRQ_FINAL] = (s->vif[R_VIF_IRQ_RAW] | s->vif[R_VIF_IRQ_FORCE]) &
                              ~s->vif[R_VIF_IRQ_MASK];
    qemu_set_irq(s->vif_irq, s->vif[R_VIF_IRQ_FINAL]);

    if (s->ifliegen) {
        ifl_scl_update(s);
        return;
    }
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

static void scl_crop(SstarIfadoIspState *s, SstarSclCrop *c, int bank,
                     int base)
{
    int v[7], i;

    for (i = 0; i < ARRAY_SIZE(v); i++) {
        v[i] = sstar_riu_get(s->riu, bank, base + i) & 0x1FFF;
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
        scl_crop(s, c, BANK_SCL_CROP, R_CROP_PORT0);
    } else if (port == 1 && one_level) {
        scl_crop(s, c, BANK_SCL_CROP, R_CROP_PORT1);
    } else if (!one_level) {
        scl_crop(s, c, BANK_SCL_CROP, R_CROP_TWO_LEVEL);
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

static uint32_t ifl_get(SstarIfadoIspState *s, int port, int reg)
{
    return sstar_riu_get(s->riu, BANK_IFL_PORT(port), reg);
}

static uint64_t ifl_get32(SstarIfadoIspState *s, int port, int reg)
{
    return (uint64_t)ifl_get(s, port, reg + 1) << 16 | ifl_get(s, port, reg);
}

/*
 * A plane's ring: the encoder's says its size and its last 16 bytes, the
 * JPEG encoder's starts at the picture and has a number of lines.
 */
static void ifl_latch_ring(SstarIfadoIspState *s, int port, int plane,
                           uint64_t addr, uint32_t stride, uint64_t *end,
                           uint32_t *size)
{
    uint64_t v = ifl_get32(s, port, plane + R_IFL_RING_SIZE);

    if (v >> 16 & IFL_RING_EN) {
        *size = (v & 0xFFFFFF) << 4;
        *end = ifl_get32(s, port, plane + R_IFL_RING_END) << 4 | 0xF;
    } else if (ifl_get(s, port, plane + R_IFL_RING_MODE) & IFL_RING_LINES) {
        *size = (ifl_get(s, port, plane + R_IFL_RING_LINES) + 1) * stride;
        *end = addr + *size - 1;
    }
}

static void ifl_latch(SstarIfadoIspState *s)
{
    int i;

    for (i = 0; i < SCL_PORTS; i++) {
        SclJob *j = &s->job[i];
        uint16_t ctrl = ifl_get(s, i, R_IFL_CTRL);
        uint16_t format = sstar_riu_get(s->riu, BANK_IFL_FORMAT(i),
                                        R_IFL_FORMAT);

        *j = (SclJob) { 0 };
        if ((ctrl & IFL_ARMED) != IFL_ARMED) {
            continue;
        }
        sstar_riu_set(s->riu, BANK_IFL_PORT(i), R_IFL_CTRL,
                      ctrl & ~IFL_TRIGGER);
        j->y = ifl_get32(s, i, R_IFL_ADDR) << 4;
        j->c = ifl_get32(s, i, IFL_PLANE_C + R_IFL_ADDR) << 4;
        j->w = ifl_get(s, i, R_IFL_WIDTH);
        j->h = ifl_get(s, i, R_IFL_HEIGHT);
        j->stride = (ifl_get(s, i, R_IFL_PITCH) & 0x7FFF) << 4;
        j->packed = format & IFL_PACKED;
        j->swap_uv = format & IFL_SWAP_UV;
        j->crop = (SstarSclCrop) { s->width, s->lines, 0, 0, s->width,
                                   s->lines };
        scl_crop(s, &j->crop, BANK_IFL_CROP(i), R_IFL_CROP);
        s->armed = true;
        ifl_latch_ring(s, i, 0, j->y, j->stride, &j->y_end, &j->y_ring);
        ifl_latch_ring(s, i, IFL_PLANE_C, j->c, j->stride, &j->c_end,
                       &j->c_ring);
        if (!j->y || (!j->c && !j->packed) || j->w > SCL_MAX_DIM ||
            j->h > SCL_MAX_DIM || j->h < 2 ||
            j->stride < j->w << j->packed ||
            (j->y_end && (j->y_end < j->y || j->y_ring < j->stride)) ||
            (j->c_end && !j->packed &&
             (j->c_end < j->c || j->c_ring < j->stride))) {
            qemu_log_mask(LOG_GUEST_ERROR, "sstar-ifado-isp: port %d %ux%u "
                          "stride %u at 0x%" PRIx64 " 0x%" PRIx64 ", rings "
                          "0x%x 0x%x\n", i, j->w, j->h, j->stride, j->y, j->c,
                          j->y_ring, j->c_ring);
            j->w = 0;
        }
    }
}

static void scl_latch(SstarIfadoIspState *s)
{
    int i;

    if (s->ifliegen) {
        ifl_latch(s);
        return;
    }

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
        if (i == PORT_DIP && !s->ifliegen) {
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
        for (size_t k = luma; j->swap_uv && k + 1 < luma + luma / 2; k += 2) {
            uint8_t cb = whole[k];

            whole[k] = whole[k + 1];
            whole[k + 1] = cb;
        }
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
        if (i == 0 && !s->ifliegen) {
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

static uint32_t sg_time(void)
{
    return qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) * 3 / 64000;
}

/* bits of a sample in memory, by the format registers' two low bits */
static const uint8_t sg_bits[] = { 8, 10, 16, 12 };

static void sg_line(uint8_t *mem, uint16_t *bayer, int w, int bits, bool pack)
{
    uint32_t acc = 0;
    int x, n = 0;

    for (x = 0; x < w; x++) {
        if (pack) {
            uint32_t v = bits > 12 ? bayer[x] << (bits - 12)
                                   : bayer[x] >> (12 - bits);

            acc |= v << n;
            for (n += bits; n >= 8; n -= 8, acc >>= 8) {
                *mem++ = acc;
            }
        } else {
            for (; n < bits; n += 8) {
                acc |= (uint32_t)*mem++ << n;
            }
            bayer[x] = bits > 12 ? (acc & 0xFFFF) >> (bits - 12)
                                 : (acc & ((1u << bits) - 1)) << (12 - bits);
            acc >>= bits;
            n -= bits;
        }
    }
    if (pack && n) {
        *mem = acc;
    }
}

static uint64_t sg_addr(const uint16_t *r)
{
    return ((uint64_t)r[R_SG_ADDR + 1] << 16 | r[R_SG_ADDR]) << 4;
}

static void sgw_write_frame(SstarIfadoIspState *s, int ch, const SgBuffer *b)
{
    int bits = sg_bits[sstar_riu_get(s->riu, BANK_SGW_FMT,
                                     R_SGW_FMT(ch)) & 3];
    size_t row = ((size_t)b->w * bits + 7) / 8;
    g_autofree uint16_t *line = NULL;
    g_autofree uint8_t *mem = NULL;
    const uint16_t *bayer;
    int bw, bh, x, y;

    if (!b->addr || b->skip || !b->w || !b->h) {
        return;
    }
    if (b->w > s->width || b->h > s->lines || b->stride < row) {
        qemu_log_mask(LOG_GUEST_ERROR, "sstar-ifado-isp: raw picture %ux%u "
                      "of %d bits, stride %u, of %ux%u\n", b->w, b->h, bits,
                      b->stride, s->width, s->lines);
        return;
    }
    sstar_iford_isp_bayer(s->pipe, &bayer, &bw, &bh);
    line = g_new(uint16_t, b->w);
    mem = g_malloc(row);
    for (y = 0; y < b->h; y++) {
        const uint16_t *in = bayer + (size_t)bw *
                             ((y * bh / (int)s->lines & ~1) | (y & 1));

        for (x = 0; x < b->w; x++) {
            line[x] = in[(x * bw / (int)s->width & ~1) | (x & 1)];
        }
        sg_line(mem, line, b->w, bits, true);
        sstar_miu_rw(b->addr + (uint64_t)y * b->stride, mem, row, true);
    }
}

static void sgw_frame_start(SstarIfadoIspState *s)
{
    int ch;

    for (ch = 0; ch < SGW_CHANNELS; ch++) {
        s->sg[ch].active = false;
        if (s->sgw[ch * SGW_REGS] & SG_EN) {
            s->di[R_DI_RAW + DI_START] |= 1u << ch;
            s->sg[ch].active = s->sg[ch].n;
        }
    }
}

static void sgw_lines(SstarIfadoIspState *s)
{
    int ch;

    for (ch = 0; ch < SGW_CHANNELS; ch++) {
        if (s->sg[ch].active) {
            s->di[R_DI_RAW + DI_LINES] |= 1u << ch;
            s->sgw[ch * SGW_REGS + R_SG_EVENT] |= SG_EVENT_LINES << 8;
        }
    }
}

static bool sgw_busy(SstarIfadoIspState *s)
{
    return s->sg[0].active || s->sg[1].active;
}

static void sgw_frame_end(SstarIfadoIspState *s)
{
    int ch;

    for (ch = 0; ch < SGW_CHANNELS; ch++) {
        SgwChannel *c = &s->sg[ch];
        SgBuffer b = c->fifo[0];

        if (!c->active) {
            continue;
        }
        c->active = false;
        sgw_write_frame(s, ch, &b);
        if (s->sgw[ch * SGW_REGS + R_SG_MODE] & SG_QUEUE) {
            memmove(c->fifo, c->fifo + 1, --c->n * sizeof(b));
        }
        c->last_addr = b.addr >> 4;
        c->last_time = sg_time();
        if (c->done_n < SG_DONE_FIFO) {
            c->done_addr[c->done_n] = c->last_addr;
            c->done_time[c->done_n] = c->last_time;
            c->done_flags[c->done_n++] = b.custom | SG_STATUS_EOF;
        }
        s->di[R_DI_RAW + DI_END] |= 1u << ch;
        if (s->trace) {
            qemu_log("sstar-ifado-isp: channel %d wrote %ux%u at 0x%" PRIx64
                     ", id %u\n", ch, b.w, b.h, b.addr, b.custom);
        }
    }
}

static void csi_received(SstarIfadoIspState *s, uint32_t w, uint32_t h)
{
    int i;

    for (i = 0; i < CSI_MACS; i++) {
        uint16_t *r = s->csi[i].r;

        if (w && (r[0] & CSI_LANES)) {
            r[R_CSI_LINES] = h & 0xFFF;
            r[R_CSI_PIXELS] = w & 0x3FFF;
            r[R_CSI_RPT_SRC + 1] |= CSI_RPT_VC0_DONE;
        } else if (r[R_CSI_SIZE_CLEAR] & 1) {
            r[R_CSI_LINES] = 0;
            r[R_CSI_PIXELS] = 0;
        }
        r[R_CSI_SIZE_CLEAR] &= ~1;
    }
}

static void isp_start(SstarIfadoIspState *s)
{
    s->busy = true;
    wdma_latch(s);
    s->isp[R_ISP_RAW] |= G0_VSYNC | G0_BUSY_RISING;
    if (s->ifliegen) {
        s->isp[R_ISP_RAW + 6] |= G6_FE_START | G6_BE_START;
        s->ifl_raw |= ifl_inputs[0].vsync;
    }
    s->scl[R_SCL_IRQ_FLAG] |= SCL_IRQ_VSYNC;
    scl_latch(s);
}

static void mload_start(SstarIfadoIspState *s)
{
    uint64_t bytes = 0;
    uint32_t i;

    s->ml_waiting = s->busy && (s->ml[R_ML_MODE] & ML_WAIT_IDLE);
    if (s->ml_waiting) {
        return;
    }
    for (i = 0; i < s->ml_jobs; i++) {
        bytes += s->ml_job[i].n * s->ml_job[i].size;
    }
    timer_mod(s->ml_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1000 +
              muldiv64(bytes / 16, NANOSECONDS_PER_SECOND, ISP_HZ));
}

static void mload_timer(void *opaque)
{
    SstarIfadoIspState *s = opaque;
    uint32_t i, k;

    for (i = 0; i < s->ml_jobs; i++) {
        const MloadJob *j = &s->ml_job[i];

        for (k = 0; k < j->n && j->to + k < ML_ENTRIES; k++) {
            uint64_t v = 0;

            sstar_miu_rw(j->from + (uint64_t)k * j->size, &v, j->size, false);
            s->table[j->id][j->to + k] = le64_to_cpu(v);
        }
    }
    s->ml_jobs = 0;
    s->ml[R_ML_STATUS] &= ~ML_BUSY;
    s->isp[G1_CMDQ_RAW] |= MLOAD_DONE;
    ifado_update(s);
}

static void isp_finish(SstarIfadoIspState *s)
{
    int g;

    s->busy = false;
    if (s->ml_waiting) {
        mload_start(s);
    }
    if (scl_write_ports(s)) {
        s->scl[R_SCL_EV_FLAG] |= SCL_EV_DONE;
        s->scl[R_SCL_IRQ_FLAG] |= SCL_IRQ_DONE;
        s->ifl_raw |= ifl_inputs[0].done;
        s->ifl_event[0] |= IFL_EV_DONE;
    }
    if (s->ifliegen) {
        s->isp[R_ISP_RAW] |= G0_FRAME_DONE;
        s->isp[R_ISP_RAW + 1] |= G1_FE_DONE | G1_BE_DONE;
        s->isp[R_ISP_RAW + 3] |= G3_FE_IDLE | G3_BE_IDLE;
    }
    wdma_write(s);
    s->isp[R_ISP_RAW + 1] |= G1_OUTPUT_DONE;
    s->isp[R_ISP_RAW] |= G0_BUSY_FALLING;
    for (g = 0; g < CMDQ_GROUPS; g++) {
        s->isp[ISP_REG(cmdq_groups[g].bank, cmdq_groups[g].raw)] |=
            cmdq_groups[g].done;
    }
    s->frames++;
}

static bool isp_fetches(SstarIfadoIspState *s)
{
    return s->isp[R_ISP_RAW_PATH] & RAW_FETCH;
}

/* the ISP's read DMA is triggered: a frame from memory */
static void fetch_start(SstarIfadoIspState *s)
{
    const uint16_t *r = s->sgr;

    if (!(r[R_SG_CTRL] & SG_EN) || !isp_fetches(s) || !(s->isp[0] & 1) ||
        s->busy) {
        qemu_log_mask(LOG_GUEST_ERROR, "sstar-ifado-isp: read trigger, enable "
                      "%d path %d isp %d busy %d\n", !!(r[R_SG_CTRL] & SG_EN),
                      isp_fetches(s), s->isp[0] & 1, s->busy);
        return;
    }
    s->fetch = (SgBuffer) {
        .addr = sg_addr(r),
        .stride = (r[R_SG_PITCH] & ~SG_SKIP) << 4,
        .w = r[R_SG_WIDTH],
        .h = r[R_SG_HEIGHT],
    };
    s->fetching = true;
    isp_start(s);
    timer_mod(s->fetch_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              muldiv64((uint64_t)s->fetch.w * s->fetch.h,
                       NANOSECONDS_PER_SECOND, ISP_HZ));
}

static void fetch_timer(void *opaque)
{
    SstarIfadoIspState *s = opaque;
    const SgBuffer *b = &s->fetch;
    int bits = sg_bits[sstar_riu_get(s->riu, BANK_SGR_FMT, 0) & 3];
    int skip = sstar_riu_get(s->riu, BANK_SGR_FMT, R_SGR_START_X) & 0x3F;
    size_t row = ((size_t)b->w * bits + 7) / 8;
    g_autofree uint16_t *line = g_new0(uint16_t, b->w + 1);
    g_autofree uint8_t *mem = g_malloc0(row + 4);
    g_autofree uint16_t *bayer = NULL;
    const uint16_t *live;
    int bw, bh, x, y, w = (int)b->w - skip;

    s->fetching = false;
    sstar_iford_isp_bayer(s->pipe, &live, &bw, &bh);
    bayer = g_new0(uint16_t, (size_t)bw * bh);
    for (y = 0; b->addr && w > 1 && b->h > 1 && y < bh; y++) {
        int from = MIN((y * (int)b->h / bh & ~1) | (y & 1), (int)b->h - 1);

        sstar_miu_rw(b->addr + (uint64_t)from * b->stride, mem, row, false);
        sg_line(mem, line, b->w, bits, false);
        for (x = 0; x < bw; x++) {
            bayer[(size_t)y * bw + x] =
                line[skip + MIN((x * w / bw & ~1) | (x & 1), w - 1)];
        }
    }
    sstar_iford_isp_process(s->pipe, bayer);
    s->isp[G0_CMDQ_RAW] |= RDMA0_DONE;
    isp_finish(s);
    if (s->trace) {
        qemu_log("sstar-ifado-isp: ISP read %ux%u of %d bits at 0x%" PRIx64
                 "\n", b->w, b->h, bits, b->addr);
    }
    ifado_update(s);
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
        sgw_frame_start(s);
        if ((s->isp[0] & 1) && !isp_fetches(s) &&
            !(s->isp[R_ISP_MASK] & ISP_MASK_STATUS)) {
            isp_start(s);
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
    csi_received(s, s->width, s->lines);
    if (s->vif_frame) {
        s->vif[R_VIF_IRQ_RAW] |= VIF_IRQ_END;
        s->isp[R_ISP_RAW] |= G0_FS_FALLING;
    }
    if (s->busy && !s->fetching) {
        sstar_iford_isp_frame(s->pipe);
        sgw_frame_end(s);
        isp_finish(s);
    } else if (sgw_busy(s)) {
        sstar_iford_isp_expose(s->pipe);
        sgw_frame_end(s);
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
            sgw_lines(s);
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

static uint64_t ifl_read(void *opaque, hwaddr off, unsigned size)
{
    SstarIfadoIspState *s = opaque;
    int r = off >> 2, n;
    uint16_t v = s->ifl[r];

    for (n = 0; n < IFL_INPUTS; n++) {
        if (r == ifl_inputs[n].event + 1) {
            v = s->ifl_event[n];
        }
    }
    return reg_read(v, off, size);
}

static void ifl_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    SstarIfadoIspState *s = opaque;
    int r = off >> 2, n;
    uint16_t mask, v;

    if ((off & 3) >= 2) {
        return;
    }
    v = reg_merge(s->ifl[r], off, val, size, &mask);
    if (r >= R_IFL_CLEAR && r < R_IFL_CLEAR + IFL_IRQ_WORDS) {
        s->ifl_raw &= ~((uint64_t)(v & mask) << 16 * (r - R_IFL_CLEAR));
        v = 0;
    }
    for (n = 0; n < IFL_INPUTS; n++) {
        const IflSclInput *in = &ifl_inputs[n];

        if (r >= in->flag && r < in->flag + IFL_IRQ_WORDS) {
            return;
        }
        if (r == in->event + 1) {
            s->ifl_event[n] &= ~((v & mask) >> 8);
            v = 0;
        }
    }
    s->ifl[r] = v;
    /* sstar-gop reads the overlay's port, 0x1210 reg 0x0F, from there */
    sstar_riu_set(s->riu, BANK_IFL_SCL + r / BANK_REGS, r % BANK_REGS, v);
    ifado_update(s);
}

static uint32_t sgw_info(SgwChannel *c, int sel)
{
    switch (sel) {
    case 0x00:
        return c->last_addr;
    case 0x01:
        return c->n | (c->pushed & 3) << 14 | (c->n ? c->fifo[0].h << 16 : 0);
    case 0x02:
        return c->n ? c->fifo[0].w << 16 : 0;
    case 0x04:
        return c->last_time;
    case 0x05:
        return c->n ? c->fifo[0].addr >> 4 : c->last_addr;
    case 0x06:
        return sg_time();
    case 0x12:
        return c->active ? 2 : 1;
    default:
        return 0;
    }
}

static uint32_t sgw_status(SgwChannel *c, int word)
{
    if (!c->done_n) {
        return 0;
    }
    return word == 0 ? c->done_addr[0] : word == 1 ? c->done_time[0] :
           c->done_flags[0] | c->done_n << 20 | SG_STATUS_READY;
}

static uint64_t sgw_read(void *opaque, hwaddr off, unsigned size)
{
    SstarIfadoIspState *s = opaque;
    int r = off >> 2, ch = r / SGW_REGS;
    uint16_t v = s->sgw[r];

    if (ch < SGW_CHANNELS) {
        SgwChannel *c = &s->sg[ch];

        r %= SGW_REGS;
        if (r == R_SG_INFO_DATA || r == R_SG_INFO_DATA + 1) {
            v = sgw_info(c, s->sgw[ch * SGW_REGS + R_SG_INFO] >> 8 & 0x3F) >>
                16 * (r - R_SG_INFO_DATA);
        } else if (r >= R_SG_STATUS) {
            v = sgw_status(c, (r - R_SG_STATUS) / 2) >>
                16 * ((r - R_SG_STATUS) & 1);
        }
    }
    return reg_read(v, off, size);
}

static void sgw_push(SstarIfadoIspState *s, int ch)
{
    const uint16_t *r = s->sgw + ch * SGW_REGS;
    uint16_t fmt = sstar_riu_get(s->riu, BANK_SGW_FMT, R_SGW_FMT(ch));
    SgwChannel *c = &s->sg[ch];

    if (!(r[R_SG_MODE] & SG_QUEUE)) {
        c->n = 0;
    } else if (c->n == SG_FIFO) {
        qemu_log_mask(LOG_GUEST_ERROR, "sstar-ifado-isp: channel %d has no "
                      "room for a buffer\n", ch);
        return;
    }
    c->fifo[c->n++] = (SgBuffer) {
        .addr = sg_addr(r),
        .stride = (r[R_SG_PITCH] & ~SG_SKIP) << 4,
        .skip = r[R_SG_PITCH] & SG_SKIP,
        .w = r[R_SG_WIDTH] * (fmt & SGW_FOURS ? 4 : 1),
        .h = r[R_SG_HEIGHT],
        .custom = r[R_SG_CUSTOM],
    };
    c->pushed++;
    if (s->trace) {
        qemu_log("sstar-ifado-isp: channel %d takes 0x%" PRIx64 ", mode %04x, "
                 "%u wait\n", ch, sg_addr(r), r[R_SG_MODE], c->n);
    }
}

static void sgw_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    SstarIfadoIspState *s = opaque;
    int reg = off >> 2, ch = reg / SGW_REGS, r = reg % SGW_REGS;
    uint16_t mask, v;

    if ((off & 3) >= 2 || ch >= SGW_CHANNELS) {
        return;
    }
    v = reg_merge(s->sgw[reg], off, val, size, &mask);
    if (r == R_SG_CTRL) {
        SgwChannel *c = &s->sg[ch];

        if (v & mask & SG_RESET) {
            memset(c, 0, sizeof(*c));
        }
        if (v & mask & SG_CLEAR) {
            c->n = 0;
            c->active = false;
        }
        if (v & mask & SG_STATUS_CLEAR) {
            c->done_n = 0;
        }
        if (v & mask & SG_PUSH) {
            sgw_push(s, ch);
        }
        if (!(v & SG_EN)) {
            c->active = false;
        }
        v &= ~SG_PULSES;
    } else if (r == R_SG_INFO) {
        SgwChannel *c = &s->sg[ch];

        if ((v & mask & SG_POP) && c->done_n) {
            c->done_n--;
            memmove(c->done_addr, c->done_addr + 1, c->done_n * 4);
            memmove(c->done_time, c->done_time + 1, c->done_n * 4);
            memmove(c->done_flags, c->done_flags + 1, c->done_n * 4);
        }
        v &= ~SG_POP;
    } else if (r == R_SG_EVENT) {
        v = s->sgw[reg] & 0xFF00 & ~((v & mask & 0xFF) << 8);
    } else if (r == R_SG_INFO_DATA || r == R_SG_INFO_DATA + 1 ||
               r >= R_SG_STATUS) {
        return;
    }
    s->sgw[reg] = v;
}

static uint64_t di_read(void *opaque, hwaddr off, unsigned size)
{
    SstarIfadoIspState *s = opaque;

    return reg_read(s->di[off >> 2], off, size);
}

static void di_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    SstarIfadoIspState *s = opaque;
    int r = off >> 2;
    uint16_t mask, v;

    if ((off & 3) >= 2 || (r >= R_DI_RAW && r < R_DI_RAW + DI_GROUPS)) {
        return;
    }
    v = reg_merge(s->di[r], off, val, size, &mask);
    if (r < 4 * DI_GROUPS) {
        if ((r & 3) == 2) {
            s->di[R_DI_RAW + r / 4] &= ~(v & mask);
            v = 0;
        } else if ((r & 3) == 3) {
            return;
        }
    }
    s->di[r] = v;
    ifado_update(s);
}

static uint64_t csi_read(void *opaque, hwaddr off, unsigned size)
{
    CsiMac *m = opaque;

    return reg_read(m->r[off >> 2], off, size);
}

static void csi_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    CsiMac *m = opaque;
    int r = off >> 2;
    uint16_t mask, v;

    if ((off & 3) >= 2 || (r >= R_CSI_ERR_SRC && r <= R_CSI_RPT_SRC + 1)) {
        return;
    }
    v = reg_merge(m->r[r], off, val, size, &mask);
    if (r == R_CSI_ERR_IRQ + 2) {
        m->r[R_CSI_ERR_SRC + 1] &= ~(v & mask);
        v = 0;
    } else if (r == R_CSI_RPT_IRQ + 2) {
        m->r[R_CSI_RPT_SRC + 1] &= ~(v & mask);
        v = 0;
    }
    m->r[r] = v;
    ifado_update(m->isp);
}

static uint64_t sgr_read(void *opaque, hwaddr off, unsigned size)
{
    SstarIfadoIspState *s = opaque;

    return reg_read(s->sgr[off >> 2], off, size);
}

static void sgr_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    SstarIfadoIspState *s = opaque;
    int r = off >> 2;
    uint16_t mask, v;

    if ((off & 3) >= 2) {
        return;
    }
    v = reg_merge(s->sgr[r], off, val, size, &mask);
    if (r % SGW_REGS == R_SG_CTRL) {
        s->sgr[r] = v & ~SG_PULSES;
        if (r == R_SG_CTRL && (v & mask & SG_TRIGGER)) {
            fetch_start(s);
            ifado_update(s);
        }
        return;
    }
    s->sgr[r] = v;
}

static uint64_t ml_read(void *opaque, hwaddr off, unsigned size)
{
    SstarIfadoIspState *s = opaque;
    int r = off >> 2;
    uint16_t v = s->ml[r];

    if (r == R_ML_MODE) {
        v |= s->ml_jobs < ML_JOBS ? ML_NOT_FULL : 0;
        v |= s->ml[R_ML_STATUS] & ML_BUSY ? 0 : ML_IS_DONE;
    }
    return reg_read(v, off, size);
}

static void ml_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    SstarIfadoIspState *s = opaque;
    int r = off >> 2;
    uint16_t mask, v;

    if ((off & 3) >= 2 || r == R_ML_STATUS || r == R_ML_READ_HIGH ||
        (r >= R_ML_READ_DATA && r < R_ML_PULSE)) {
        return;
    }
    v = reg_merge(s->ml[r], off, val, size, &mask);
    if (r == R_ML_MODE) {
        v &= ~(ML_NOT_FULL | ML_IS_DONE);
        if (v & ML_RESET) {
            timer_del(s->ml_timer);
            s->ml_jobs = 0;
            s->ml_waiting = false;
            s->ml[R_ML_STATUS] = 0;
        }
    }
    if (r != R_ML_PULSE) {
        s->ml[r] = v;
        return;
    }
    v &= mask;
    if (v & ML_ERROR_CLEAR) {
        s->ml[R_ML_STATUS] &= ~ML_ERROR;
    }
    if ((v & ML_PUSH) && s->ml_jobs < ML_JOBS) {
        int width = s->ml[R_ML_MODE] & 3;

        s->ml_job[s->ml_jobs++] = (MloadJob) {
            .id = s->ml[R_ML_ID] & 0x1F,
            .size = width == 3 ? 8 : 2 << width,
            .to = s->ml[R_ML_TO],
            .n = s->ml[R_ML_AMOUNT] + 1,
            .from = ((uint64_t)s->ml[R_ML_FROM + 1] << 16 |
                     s->ml[R_ML_FROM]) << 4,
        };
    }
    if (v & ML_START) {
        if (s->ml[R_ML_STATUS] & ML_BUSY) {
            s->ml[R_ML_STATUS] |= ML_ERROR;
        } else {
            s->ml[R_ML_STATUS] |= ML_BUSY;
            mload_start(s);
        }
    }
    if (v & ML_READ) {
        uint64_t e = s->table[s->ml[R_ML_ID] >> 8 & 0x1F]
                             [s->ml[R_ML_READ_ADDR] % ML_ENTRIES];

        s->ml[R_ML_READ_DATA] = e;
        s->ml[R_ML_READ_DATA + 1] = e >> 16;
        s->ml[R_ML_READ_DATA + 2] = e >> 32;
        s->ml[R_ML_READ_HIGH] = e >> 48;
    }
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
IFADO_OPS(sgw);
IFADO_OPS(di);
IFADO_OPS(sgr);
IFADO_OPS(ml);
IFADO_OPS(csi);
IFADO_OPS(ifl);

static bool scl_port_armed_at(SstarIfadoIspState *s, int i, uint64_t miu_y)
{
    const SclPortRegs *p = &scl_ports[i];

    if (s->ifliegen) {
        return (ifl_get(s, i, R_IFL_CTRL) & IFL_ARMED) == IFL_ARMED &&
               ifl_get32(s, i, R_IFL_ADDR) << 4 == miu_y;
    }
    return (sstar_riu_get(s->riu, p->arm_bank, p->arm) & p->arm_bit) &&
           scl_addr(s, p, p->y) == miu_y;
}

uint32_t sstar_ifado_scl_ticket(uint64_t miu_y)
{
    SstarIfadoIspState *s = isp_state;
    int i;

    for (i = 0; s && miu_y && i < SCL_PORTS; i++) {
        if ((s->job[i].w && s->job[i].y == miu_y) ||
            scl_port_armed_at(s, i, miu_y)) {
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
    timer_del(s->fetch_timer);
    timer_del(s->ml_timer);
    memset(s->isp, 0, sizeof(s->isp));
    memset(s->vif, 0, sizeof(s->vif));
    memset(s->scl, 0, sizeof(s->scl));
    memset(s->ifl, 0, sizeof(s->ifl));
    memset(s->ifl_event, 0, sizeof(s->ifl_event));
    s->ifl_raw = 0;
    for (g = 0; g < IFL_INPUTS; g++) {
        memset(&s->ifl[ifl_inputs[g].mask], 0xFF, IFL_IRQ_WORDS * 2);
        s->ifl[ifl_inputs[g].event] = 0x00FF;
    }
    memset(s->sgw, 0, sizeof(s->sgw));
    memset(s->di, 0, sizeof(s->di));
    memset(s->sgr, 0, sizeof(s->sgr));
    memset(s->sg, 0, sizeof(s->sg));
    memset(s->ml, 0, sizeof(s->ml));
    for (g = 0; g < CSI_MACS; g++) {
        memset(s->csi[g].r, 0, sizeof(s->csi[g].r));
        s->csi[g].r[R_CSI_ERR_IRQ] = 0x7FFF;
        s->csi[g].r[R_CSI_RPT_IRQ] = 0x7F;
    }
    memset(s->table, 0, sizeof(s->table));
    s->ml_jobs = 0;
    s->ml_waiting = false;
    memset(s->job, 0, sizeof(s->job));
    for (g = 0; g < DI_GROUPS; g++) {
        s->di[4 * g] = 0xFFFF;
    }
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
    s->vif_frame = s->busy = s->armed = s->wdma = s->fetching = false;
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
    s->fetch_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, fetch_timer, s);
    s->ml_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, mload_timer, s);
    isp_state = s;
}

static void ifado_init(Object *obj)
{
    SstarIfadoIspState *s = SSTAR_IFADO_ISP(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);
    int i;

    memory_region_init_io(&s->isp_mem, obj, &isp_ops, s, "sstar-ifado-isp",
                          sizeof(s->isp) * 2);
    memory_region_init_io(&s->vif_mem, obj, &vif_ops, s, "sstar-ifado-vif",
                          sizeof(s->vif) * 2);
    memory_region_init_io(&s->scl_mem, obj, &scl_ops, s, "sstar-ifado-scl",
                          sizeof(s->scl) * 2);
    memory_region_init_io(&s->sgw_mem, obj, &sgw_ops, s, "sstar-ifado-sgw",
                          sizeof(s->sgw) * 2);
    memory_region_init_io(&s->di_mem, obj, &di_ops, s, "sstar-ifado-dmaint",
                          sizeof(s->di) * 2);
    memory_region_init_io(&s->sgr_mem, obj, &sgr_ops, s, "sstar-ifado-sgr",
                          sizeof(s->sgr) * 2);
    memory_region_init_io(&s->ml_mem, obj, &ml_ops, s, "sstar-ifado-mload",
                          sizeof(s->ml) * 2);
    sysbus_init_mmio(sbd, &s->isp_mem);
    sysbus_init_mmio(sbd, &s->vif_mem);
    sysbus_init_mmio(sbd, &s->scl_mem);
    sysbus_init_mmio(sbd, &s->sgw_mem);
    sysbus_init_mmio(sbd, &s->di_mem);
    sysbus_init_mmio(sbd, &s->sgr_mem);
    sysbus_init_mmio(sbd, &s->ml_mem);
    for (i = 0; i < CSI_MACS; i++) {
        s->csi[i].isp = s;
        memory_region_init_io(&s->csi[i].mem, obj, &csi_ops, &s->csi[i],
                              "sstar-ifado-csi", sizeof(s->csi[i].r) * 2);
        sysbus_init_mmio(sbd, &s->csi[i].mem);
    }
    memory_region_init_io(&s->ifl_mem, obj, &ifl_ops, s, "sstar-ifliegen-scl",
                          sizeof(s->ifl) * 2);
    sysbus_init_mmio(sbd, &s->ifl_mem);
    sysbus_init_irq(sbd, &s->isp_irq);
    sysbus_init_irq(sbd, &s->vif_irq);
    sysbus_init_irq(sbd, &s->scl_irq);
    sysbus_init_irq(sbd, &s->di_irq);
    sysbus_init_irq(sbd, &s->csi_irq);
}

static const Property ifado_props[] = {
    DEFINE_PROP_LINK("sensor", SstarIfadoIspState, sensor, TYPE_OBJECT,
                     Object *),
    DEFINE_PROP_LINK("pipe", SstarIfadoIspState, pipe, TYPE_OBJECT, Object *),
    DEFINE_PROP_LINK("riu", SstarIfadoIspState, riu, TYPE_SSTAR_RIU,
                     SstarRiuState *),
    DEFINE_PROP_UINT32("fps", SstarIfadoIspState, fps, 25),
    DEFINE_PROP_BOOL("trace", SstarIfadoIspState, trace, false),
    DEFINE_PROP_BOOL("ifliegen", SstarIfadoIspState, ifliegen, false),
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
