/*
 * Xiongmai second-generation NN accelerator ("xmnn"; 0x21200000 on
 * XM530V200, 0x21500000 on XM535), as nn.ko drives it for the jc_v200
 * library in Sofia (human detection).  nn_start writes the job (+0x00,
 * +0x10, +0x14, +0x18), 4 and then the go value to +0x04; nn_irq (SPI 43)
 * checks bit 0 of +0x08 and acknowledges with 4 to +0x04.
 *
 * Jobs complete a millisecond after they start and compute nothing: the
 * network's outputs stay as the library left them, which it reads as no
 * detections.  Without the completion every job waits out nn.ko's timeout
 * ("cnn wait for timeout") and the library's error path takes Sofia down.
 *
 * With `person-net=on` the XM535's person detector (pd_s_d1_xmdpu1_1.dpu,
 * two commands of 27 and 8 layers) answers all the same: the first command's
 * first layer names the NV12 picture, 640x224, and the last two layers of the
 * second write the box and the score maps, 40x14 cells of 16 pixels.  The
 * block of xm-isp2's person colour in that picture gets a score of 0.95 and
 * its box, any other picture an empty map.  So what the guest gave the
 * network is what decides, not where the test put the person.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/irq.h"
#include "hw/misc/xm-ptz-head.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "qemu/timer.h"
#include "qom/object.h"
#include "system/dma.h"

#include <math.h>

#define TYPE_XM_NN "xm-nn"
OBJECT_DECLARE_SIMPLE_TYPE(XmNnState, XM_NN)

#define XM_NN_SIZE      0x200
#define NN_CTRL         0x04    /* 4: acknowledge / clear; else: start */
#define NN_STATUS       0x08    /* bit 0: done */
#define NN_CTRL_ACK     4
#define NN_LAYERS       0x0C    /* XM535: a command's layers */
#define NN_IMAGE        0x18    /* its first layer's register image */

/* pd_s_d1_xmdpu1_1.dpu: its commands' layers, the input, and where the box
 * and score layers' images are after the second command's first */
#define PD_LAYERS0      27
#define PD_LAYERS1      8
#define PD_W            640
#define PD_H            224
#define PD_BOX_IMAGE    0xCC0
#define PD_CLS_IMAGE    0xE20
#define PD_CELLS_W      40
#define PD_CELLS_H      14
#define PD_PITCH        48
#define PD_CELL         16
#define PD_BOX_ZP       148     /* a distance is exp((q - zp) * scale) cells */
#define PD_BOX_SCALE    0.02417
#define PD_SCORE        244     /* 0.95, of 1/257 each */
/* in a layer's image: the input picture's chroma, the output */
#define IMG_C           184
#define IMG_OUT         75

struct XmNnState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *timer;
    uint32_t regs[XM_NN_SIZE / 4];
    bool person_net;
    uint32_t in_c;              /* the picture's chroma, off the first command */
};

/* RAM only: a pointer the guest got wrong reaches no device */
#define NN_RAM ((MemTxAttrs) { .memory = 1 })

/* the address at `at`, 0 where there is none to read */
static uint32_t xm_nn_addr(uint32_t at)
{
    uint8_t b[4];

    if (dma_memory_read(&address_space_memory, at, b, 4, NN_RAM)) {
        return 0;
    }
    return ldl_le_p(b);
}

/*
 * The cell of a side that answers for lo..hi: its middle has to be inside, as
 * the distances to the edges cannot be negative. The last cell has no
 * neighbour for the decoder to count, so it never does. -1: none, for a sliver
 * narrower than a cell or at the very edge.
 */
static int xm_nn_cell(int lo, int hi, int cells)
{
    const int c = MIN((lo + hi) / 2 / PD_CELL, cells - 2);
    const int mid = c * PD_CELL + PD_CELL / 2;

    return mid > lo && mid < hi ? c : -1;
}

static uint8_t xm_nn_distance(double px)
{
    const double q = log(MAX(px, 0.5) / PD_CELL) / PD_BOX_SCALE + PD_BOX_ZP;

    return q < 0 ? 0 : q > 255 ? 255 : (uint8_t)(q + 0.5);
}

static void xm_nn_person(XmNnState *s)
{
    const uint32_t img = s->regs[NN_IMAGE / 4];
    g_autofree uint8_t *c = NULL;
    g_autofree uint8_t *box = NULL, *cls = NULL;
    const int plane = PD_PITCH * PD_CELLS_H;
    uint32_t in_c, out_box, out_cls;
    int cx, cy, x0 = PD_W, x1 = 0, y0 = PD_H, y1 = 0;

    if (s->regs[NN_LAYERS / 4] == PD_LAYERS0) {
        s->in_c = xm_nn_addr(img + IMG_C);
        return;
    }
    /* one second command for each first */
    in_c = s->in_c;
    s->in_c = 0;
    if (s->regs[NN_LAYERS / 4] != PD_LAYERS1 || !in_c) {
        return;
    }
    out_box = xm_nn_addr(img + PD_BOX_IMAGE + IMG_OUT);
    out_cls = xm_nn_addr(img + PD_CLS_IMAGE + IMG_OUT);
    if (!out_box || !out_cls) {
        return;
    }
    c = g_malloc0(PD_W * PD_H / 2);
    box = g_malloc0(4 * plane);
    cls = g_malloc0(plane);
    if (dma_memory_read(&address_space_memory, in_c, c, PD_W * PD_H / 2,
                        NN_RAM)) {
        return;
    }
    for (int y = 0; y < PD_H; y += 2) {
        const uint8_t *row = c + y / 2 * PD_W;

        for (int x = 0; x < PD_W; x += 2) {
            if (row[x] == XM_PERSON_CB && row[x + 1] == XM_PERSON_CR) {
                x0 = MIN(x0, x);
                x1 = MAX(x1, x + 2);
                y0 = MIN(y0, y);
                y1 = MAX(y1, y + 2);
            }
        }
    }
    cx = x1 > x0 ? xm_nn_cell(x0, x1, PD_CELLS_W) : -1;
    cy = x1 > x0 ? xm_nn_cell(y0, y1, PD_CELLS_H) : -1;
    if (cx >= 0 && cy >= 0) {
        /* a cell counts where two of the three right of and below it do */
        const int at = cy * PD_PITCH + cx;
        const double mx = (cx + 0.5) * PD_CELL, my = (cy + 0.5) * PD_CELL;

        cls[at] = cls[at + 1] = PD_SCORE;
        cls[at + PD_PITCH] = cls[at + PD_PITCH + 1] = PD_SCORE;
        box[at] = xm_nn_distance(mx - x0);
        box[plane + at] = xm_nn_distance(my - y0);
        box[2 * plane + at] = xm_nn_distance(x1 - mx);
        box[3 * plane + at] = xm_nn_distance(y1 - my);
    }
    dma_memory_write(&address_space_memory, out_box, box, 4 * plane, NN_RAM);
    dma_memory_write(&address_space_memory, out_cls, cls, plane, NN_RAM);
}

static void xm_nn_update(XmNnState *s)
{
    qemu_set_irq(s->irq, s->regs[NN_STATUS / 4] & 1);
}

static void xm_nn_done(void *opaque)
{
    XmNnState *s = XM_NN(opaque);

    if (s->person_net) {
        xm_nn_person(s);
    }
    s->regs[NN_STATUS / 4] |= 1;
    xm_nn_update(s);
}

static uint64_t xm_nn_read(void *opaque, hwaddr off, unsigned size)
{
    return XM_NN(opaque)->regs[off / 4];
}

static void xm_nn_write(void *opaque, hwaddr off, uint64_t val,
                        unsigned size)
{
    XmNnState *s = XM_NN(opaque);

    switch (off) {
    case NN_CTRL:
        s->regs[off / 4] = val;
        if (val == NN_CTRL_ACK) {
            s->regs[NN_STATUS / 4] &= ~1u;
        } else if (val) {
            timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      SCALE_MS);
        }
        break;
    case NN_STATUS:
        break;
    default:
        s->regs[off / 4] = val;
        break;
    }
    xm_nn_update(s);
}

static const MemoryRegionOps xm_nn_ops = {
    .read = xm_nn_read,
    .write = xm_nn_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void xm_nn_reset(DeviceState *dev)
{
    XmNnState *s = XM_NN(dev);

    timer_del(s->timer);
    memset(s->regs, 0, sizeof(s->regs));
    s->in_c = 0;
    xm_nn_update(s);
}

static void xm_nn_init(Object *obj)
{
    XmNnState *s = XM_NN(obj);

    memory_region_init_io(&s->iomem, obj, &xm_nn_ops, s, TYPE_XM_NN,
                          XM_NN_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, xm_nn_done, s);
}

static const Property xm_nn_props[] = {
    DEFINE_PROP_BOOL("person-net", XmNnState, person_net, false),
};

static void xm_nn_class_init(ObjectClass *klass, const void *data)
{
    device_class_set_props(DEVICE_CLASS(klass), xm_nn_props);
    device_class_set_legacy_reset(DEVICE_CLASS(klass), xm_nn_reset);
}

static const TypeInfo xm_nn_info = {
    .name          = TYPE_XM_NN,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(XmNnState),
    .instance_init = xm_nn_init,
    .class_init    = xm_nn_class_init,
};

static void xm_nn_register_types(void)
{
    type_register_static(&xm_nn_info);
}

type_init(xm_nn_register_types)
