/*
 * Grain Media GM8126 / GM8128 image signal processor (FTISP210).
 *
 * What the vendor fisp_common.ko (ISP v1.15, 2011) asks of it, read from
 * its hal_isp_* layer, which keeps its symbols:
 *
 *   0x000 function enable: bits ORed in and cleared one by one; bit 31
 *         starts the pipeline (dev_start), bit 1 is cleared with it
 *   0x008 reset: ((blocks & 0xF) << 24) | 0x10000000, then a fixed delay;
 *         nothing is polled
 *   0x200 bit 22 statistics in ping-pong buffers
 *   0x3E0 statistics ready: bit 27, bit 31; cleared by writing 0xF0000000
 *   0x3E8 interrupt status, cleared by writing back the bits handled
 *   0x3EC interrupt mask, 1 = masked; init masks 0xCFDF9111 and unmasks
 *         0x4FD81100, the statistics enables unmask bits 0, 4, 8, 12
 *   0x3F0 state machine, bits 29:24 (3 = "CU or CMI" still running)
 *
 * CMI, the command engine: three channels of register-write lists in DRAM
 * that the driver hands over instead of writing registers itself.
 *
 *   0x004 start: 0x1 / 0x10 channel 0, 0x100 / 0x1000 channel 1, 0x10000
 *         channel 2 (cmi_trigger: the first of each pair from most
 *         callers); bit 31 reads "CU not finished", bit 28 is kept
 *   0x280 / 0x288 / 0x284 channel 0 / 1 / 2 list address >> 2
 *   0x290..0x2AC statistics buffer addresses >> 2 (ids 10..17)
 *
 * An entry is two words: 0x000F0000 | register offset (bits 19:16 byte
 * enables), then the value; a word with bits 31:30 set ends the list.  A
 * list started with the first bit of its pair is applied in the vertical
 * blanking after the frame running, the other at once (or at once anyway
 * when no frame runs), and finishing raises bit 24 + channel.
 *
 * The status bits are shared by three interrupt lines:
 *
 *   misc 0x0FCF8000  bit 16 a frame (the driver's fps count), bit 17
 *                    frame start, bit 18 frame end; 22..27 errors and
 *                    events
 *   sta  0x00001111  bits 0, 4, 8 statistics ready (ping-pong), bit 12
 *                    reads 0x3E0
 *   fm   0xC0100000  bit 31 frame done, bit 30 "Frame fail", bit 20
 *                    "Up-stream DMA write overflow"
 *
 * The driver never unmasks bits 16, 17, 18 or 31, yet sleeps on 17 and 18
 * (isp_dev_wait_frame_start / _end, which every write to an AE or AWB
 * /proc file does).  Which line carries them each frame on the chip is
 * not known yet (ipctool#321 asks for the rates); here they latch and
 * raise their line whatever the mask says.  The other bits obey it.
 *
 * Frames run from the moment bit 31 of 0x000 is set, at `fps`: start at
 * the beginning of the period, end and done at 9/10 of it, with the
 * statistics that are unmasked.  The statistics buffers are not written
 * and the pixels go nowhere: capture models its own picture.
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
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include "system/address-spaces.h"
#include "system/dma.h"

#define TYPE_GM_ISP210 "gm-isp210"
OBJECT_DECLARE_SIMPLE_TYPE(GmIsp210State, GM_ISP210)

#define ISP_SIZE    0x100000
#define ISP_REGS    0x10000
#define ISP_NREGS   (ISP_REGS / 4)

#define R_EN        0x000
#define R_CMI       0x004
#define R_RST       0x008
#define R_STA_RDY   0x3E0
#define R_INT       0x3E8
#define R_MASK      0x3EC
#define R_STATE     0x3F0

#define EN_RUN      (1u << 31)

#define INT_TICK    (1u << 16)
#define INT_START   (1u << 17)
#define INT_END     (1u << 18)
#define INT_DONE    (1u << 31)
#define INT_FRAME   (INT_TICK | INT_START | INT_END | INT_DONE)
#define INT_STATS   0x00000111u
#define INT_CMI(ch) (1u << (24 + (ch)))

#define CMI_NCH       3
#define CMI_MAX_CMDS  4096
#define CMI_END       0xC0000000u

static const uint32_t cmi_list_reg[CMI_NCH] = { 0x280, 0x288, 0x284 };
/* the start bits: [ch][0] in vertical blanking, [ch][1] at once */
static const uint32_t cmi_start[CMI_NCH][2] = {
    { 0x1, 0x10 }, { 0x100, 0x1000 }, { 0x10000, 0 },
};

static const uint32_t isp_line_bits[] = {
    0x0FCF8000u,    /* misc */
    0x00001111u,    /* sta */
    0xC0100000u,    /* fm */
};
#define ISP_NLINES ARRAY_SIZE(isp_line_bits)

struct GmIsp210State {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq[ISP_NLINES];
    QEMUTimer *start_timer;
    QEMUTimer *end_timer;
    uint32_t regs[ISP_NREGS];
    uint32_t fps;
    uint32_t cmi_pending;   /* channels waiting for vertical blanking */
    uint64_t frames;
};

static void isp_update(GmIsp210State *s)
{
    uint32_t st = s->regs[R_INT / 4];
    uint32_t live = st & (~s->regs[R_MASK / 4] | INT_FRAME);

    for (int i = 0; i < ISP_NLINES; i++) {
        qemu_set_irq(s->irq[i], !!(live & isp_line_bits[i]));
    }
}

static int64_t isp_period_ns(GmIsp210State *s)
{
    return NANOSECONDS_PER_SECOND / (s->fps ? s->fps : 30);
}

static void isp_cmi_run(GmIsp210State *s, int ch)
{
    hwaddr a = (hwaddr)s->regs[cmi_list_reg[ch] / 4] << 2;
    int n;

    for (n = 0; n < CMI_MAX_CMDS; n++, a += 8) {
        uint32_t cmd[2];
        uint32_t off, be, old, mask = 0;

        if (dma_memory_read(&address_space_memory, a, cmd, sizeof(cmd),
                            MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
            qemu_log_mask(LOG_GUEST_ERROR, "gm-isp210: CMI%d list at 0x%"
                          HWADDR_PRIx " unreadable\n", ch, a);
            break;
        }
        cmd[0] = le32_to_cpu(cmd[0]);
        cmd[1] = le32_to_cpu(cmd[1]);
        if ((cmd[0] & CMI_END) == CMI_END) {
            break;
        }
        off = cmd[0] & 0xFFFC;
        be = (cmd[0] >> 16) & 0xF;
        if (cmd[0] & 0x3FF00003) {
            qemu_log_mask(LOG_UNIMP, "gm-isp210: CMI%d command 0x%08x\n",
                          ch, cmd[0]);
            continue;
        }
        for (int b = 0; b < 4; b++) {
            if (be & (1u << b)) {
                mask |= 0xFFu << (8 * b);
            }
        }
        if (off >= ISP_REGS || off == R_CMI || off == R_INT) {
            continue;
        }
        old = s->regs[off / 4];
        s->regs[off / 4] = (old & ~mask) | (cmd[1] & mask);
    }
    if (n == CMI_MAX_CMDS) {
        qemu_log_mask(LOG_GUEST_ERROR, "gm-isp210: CMI%d list has no end\n",
                      ch);
    }
    s->regs[R_INT / 4] |= INT_CMI(ch);
}

static void isp_cmi_start(GmIsp210State *s, uint32_t val)
{
    bool running = s->regs[R_EN / 4] & EN_RUN;

    for (int ch = 0; ch < CMI_NCH; ch++) {
        if (cmi_start[ch][1] && (val & cmi_start[ch][1])) {
            isp_cmi_run(s, ch);
        } else if (val & cmi_start[ch][0]) {
            if (running) {
                s->cmi_pending |= 1u << ch;
            } else {
                isp_cmi_run(s, ch);
            }
        }
    }
}

static void isp_frame_start(void *opaque)
{
    GmIsp210State *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (!(s->regs[R_EN / 4] & EN_RUN)) {
        return;
    }
    s->regs[R_INT / 4] |= INT_START;
    isp_update(s);
    timer_mod(s->end_timer, now + isp_period_ns(s) * 9 / 10);
    timer_mod(s->start_timer, now + isp_period_ns(s));
}

static void isp_frame_end(void *opaque)
{
    GmIsp210State *s = opaque;

    if (!(s->regs[R_EN / 4] & EN_RUN)) {
        return;
    }
    s->frames++;
    for (int ch = 0; ch < CMI_NCH; ch++) {
        if (s->cmi_pending & (1u << ch)) {
            isp_cmi_run(s, ch);
        }
    }
    s->cmi_pending = 0;
    s->regs[R_INT / 4] |= INT_END | INT_TICK | INT_DONE |
                          (INT_STATS & ~s->regs[R_MASK / 4]);
    isp_update(s);
}

static uint64_t isp_read(void *opaque, hwaddr addr, unsigned size)
{
    GmIsp210State *s = opaque;

    if (addr >= ISP_REGS) {
        qemu_log_mask(LOG_UNIMP, "gm-isp210: read 0x%" HWADDR_PRIx "\n",
                      addr);
        return 0;
    }
    switch (addr) {
    case R_STATE:
        return 0;   /* idle: nothing runs past vertical blanking */
    case R_CMI:
        return s->regs[R_CMI / 4] & 0x10000000;   /* never busy */
    default:
        return s->regs[addr / 4];
    }
}

static void isp_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    GmIsp210State *s = opaque;
    uint32_t was;

    if (addr >= ISP_REGS) {
        qemu_log_mask(LOG_UNIMP, "gm-isp210: write 0x%" HWADDR_PRIx
                      " = 0x%" PRIx64 "\n", addr, val);
        return;
    }
    switch (addr) {
    case R_INT:
    case R_STA_RDY:
        s->regs[addr / 4] &= ~(uint32_t)val;
        break;
    case R_STATE:
        break;
    case R_CMI:
        s->regs[R_CMI / 4] = val & 0x10000000;
        isp_cmi_start(s, val);
        break;
    case R_EN:
        was = s->regs[R_EN / 4];
        s->regs[R_EN / 4] = val;
        if ((val & EN_RUN) && !(was & EN_RUN)) {
            timer_mod(s->start_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      isp_period_ns(s));
        } else if (!(val & EN_RUN)) {
            timer_del(s->start_timer);
            timer_del(s->end_timer);
            for (int ch = 0; ch < CMI_NCH; ch++) {
                if (s->cmi_pending & (1u << ch)) {
                    isp_cmi_run(s, ch);
                }
            }
            s->cmi_pending = 0;
        }
        break;
    default:
        s->regs[addr / 4] = val;
        break;
    }
    isp_update(s);
}

static const MemoryRegionOps isp_ops = {
    .read = isp_read,
    .write = isp_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void isp_reset(DeviceState *dev)
{
    GmIsp210State *s = GM_ISP210(dev);

    timer_del(s->start_timer);
    timer_del(s->end_timer);
    memset(s->regs, 0, sizeof(s->regs));
    s->regs[R_MASK / 4] = 0xFFFFFFFF;
    s->cmi_pending = 0;
    s->frames = 0;
    isp_update(s);
}

static void isp_realize(DeviceState *dev, Error **errp)
{
    GmIsp210State *s = GM_ISP210(dev);

    memory_region_init_io(&s->iomem, OBJECT(s), &isp_ops, s, TYPE_GM_ISP210,
                          ISP_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->iomem);
    for (int i = 0; i < ISP_NLINES; i++) {
        sysbus_init_irq(SYS_BUS_DEVICE(s), &s->irq[i]);
    }
    s->start_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, isp_frame_start, s);
    s->end_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, isp_frame_end, s);
}

static const VMStateDescription vmstate_isp = {
    .name = TYPE_GM_ISP210,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, GmIsp210State, ISP_NREGS),
        VMSTATE_UINT32(cmi_pending, GmIsp210State),
        VMSTATE_UINT64(frames, GmIsp210State),
        VMSTATE_TIMER_PTR(start_timer, GmIsp210State),
        VMSTATE_TIMER_PTR(end_timer, GmIsp210State),
        VMSTATE_END_OF_LIST()
    },
};

static const Property isp_props[] = {
    DEFINE_PROP_UINT32("fps", GmIsp210State, fps, 30),
};

static void isp_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = isp_realize;
    device_class_set_legacy_reset(dc, isp_reset);
    dc->vmsd = &vmstate_isp;
    device_class_set_props(dc, isp_props);
}

static const TypeInfo isp_info = {
    .name = TYPE_GM_ISP210,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(GmIsp210State),
    .class_init = isp_class_init,
};

static void isp_register_types(void)
{
    type_register_static(&isp_info);
}

type_init(isp_register_types)
