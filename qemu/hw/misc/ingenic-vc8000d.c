/*
 * Ingenic A1 video decoder: a VeriSilicon VC8000D behind its command unit.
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

#define TYPE_INGENIC_VC8000D "ingenic-vc8000d"
OBJECT_DECLARE_SIMPLE_TYPE(IngenicVc8000dState, INGENIC_VC8000D)

#define VC8000D_REGS        0x2000
#define VCMD_SWREG0         0x0000
#define VC8000D_SWREG0      0x1000
#define CORE_SIZE           0x800
#define CORE_SWREG0         0x800
#define TYPE_XM_VC8000D     "xm-vc8000d"
#define VC8000D_SYNTH_CFG   (VC8000D_SWREG0 + 50 * 4)
#define VC8000D_SYNTH_CFG_3 (VC8000D_SWREG0 + 56 * 4)
#define VC8000D_HW_BUILD    (VC8000D_SWREG0 + 309 * 4)
#define VC8000D_SWREG1      (VC8000D_SWREG0 + 4)
#define DEC_E               (1u << 0)
#define SYNTH_H264_HIGH     (3u << 24)
#define SYNTH3_HEVC_MAIN    (1u << 26)

#define VCMD_EXE_COUNT      0x0C
#define VCMD_WORK_STATE     0x3C
#define VCMD_CONTROL        0x40
#define VCMD_START          (1u << 0)
#define VCMD_RESET_ALL      (1u << 1)
#define VCMD_IRQ_STATUS     0x44
#define VCMD_IRQ_EN         0x48
#define VCMD_LIST_LO        0x50
#define VCMD_LIST_LEN       0x58
#define VCMD_EXECUTING_ID   0x68

#define IRQ_ENDCMD          (1u << 0)
#define IRQ_CMDERR          (1u << 3)
#define IRQ_RESET           (1u << 5)
#define IRQ_JMPD            (1u << 6)
#define IRQ_JMPP            (1u << 7)

#define STATE_IDLE          0
#define STATE_WORK          1
#define STATE_STALL         2
#define STATE_PEND          3

#define OP_WREG             0x01
#define OP_END              0x02
#define OP_NOP              0x03
#define OP_STALL            0x09
#define OP_RREG             0x16
#define OP_INT              0x18
#define OP_JMP              0x19
#define OP_CLRINT           0x1A

#define VCMD_MAX_WORDS      (64 * 1024)
#define VCMD_PEND_POLL_NS   (50 * SCALE_US)
#define VCMD_1_0_C          0x43421001

struct IngenicVc8000dState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *run;
    QEMUTimer *dec;
    DeviceState *core;
    bool dec_busy;
    uint32_t regs[VC8000D_REGS / 4];
    uint32_t id;
    uint32_t vcmd_id;
    uint32_t hw_build;
    uint32_t dec_us;
};

static void vc8000d_update_irq(IngenicVc8000dState *s)
{
    qemu_set_irq(s->irq, !!(s->regs[VCMD_IRQ_STATUS >> 2] &
                            s->regs[VCMD_IRQ_EN >> 2]));
}

static bool vc8000d_is_core(hwaddr off)
{
    return off >= VC8000D_SWREG0 && off < VC8000D_SWREG0 + CORE_SIZE;
}

static MemoryRegion *vc8000d_core_mr(IngenicVc8000dState *s)
{
    return sysbus_mmio_get_region(SYS_BUS_DEVICE(s->core), 0);
}

static uint32_t vc8000d_reg(IngenicVc8000dState *s, hwaddr off)
{
    uint64_t v = 0;

    if (off == VCMD_SWREG0) {
        return s->vcmd_id;
    }
    if (off == VC8000D_SYNTH_CFG) {
        return SYNTH_H264_HIGH;
    }
    if (off == VC8000D_SYNTH_CFG_3) {
        return SYNTH3_HEVC_MAIN;
    }
    if (off == VC8000D_HW_BUILD) {
        return s->hw_build;
    }
    if (vc8000d_is_core(off)) {
        memory_region_dispatch_read(vc8000d_core_mr(s),
                                    off - VC8000D_SWREG0 + CORE_SWREG0, &v,
                                    MO_32 | MO_LE, MEMTXATTRS_UNSPECIFIED);
        return v;
    }
    return off < VC8000D_REGS ? s->regs[off >> 2] : 0;
}

static void vc8000d_set_reg(IngenicVc8000dState *s, hwaddr off, uint32_t v)
{
    if (vc8000d_is_core(off)) {
        if (off == VC8000D_SWREG1 && (v & DEC_E)) {
            s->dec_busy = true;
            timer_mod(s->dec, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                              (int64_t)s->dec_us * SCALE_US);
        }
        memory_region_dispatch_write(vc8000d_core_mr(s),
                                     off - VC8000D_SWREG0 + CORE_SWREG0, v,
                                     MO_32 | MO_LE, MEMTXATTRS_UNSPECIFIED);
        return;
    }
    if (off != VCMD_SWREG0 && off < VC8000D_REGS) {
        s->regs[off >> 2] = v;
    }
}

static uint32_t vc8000d_word(hwaddr a)
{
    uint32_t w = 0;

    dma_memory_read(&address_space_memory, a, &w, 4, MEMTXATTRS_UNSPECIFIED);
    return le32_to_cpu(w);
}

static void vc8000d_finish(IngenicVc8000dState *s, uint32_t state,
                           uint32_t irq)
{
    s->regs[VCMD_WORK_STATE >> 2] = state;
    s->regs[VCMD_IRQ_STATUS >> 2] |= irq;
    vc8000d_update_irq(s);
}

/* A JMP's or INT's interrupt: INTCMD = the buffer's ID up to 1.0.C */
static void vc8000d_cmd_irq(IngenicVc8000dState *s, uint32_t id,
                            uint32_t newer)
{
    uint32_t *st = &s->regs[VCMD_IRQ_STATUS >> 2];

    if (s->vcmd_id <= VCMD_1_0_C) {
        *st = deposit32(*st, 16, 16, id);
    } else {
        *st |= newer;
    }
    vc8000d_update_irq(s);
}

/* Run the command list at 0x50 until it ends, pends or stalls. */
static void vc8000d_run(void *opaque)
{
    IngenicVc8000dState *s = opaque;
    hwaddr a = s->regs[VCMD_LIST_LO >> 2];
    uint32_t n = 0;

    if (s->regs[VCMD_WORK_STATE >> 2] == STATE_PEND) {
        uint32_t w = vc8000d_word(a);

        if (!(w & (1u << 26))) {
            timer_mod(s->run, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                              VCMD_PEND_POLL_NS);
            return;
        }
        a = vc8000d_word(a + 4);
        s->regs[VCMD_LIST_LO >> 2] = a;
        s->regs[VCMD_WORK_STATE >> 2] = STATE_WORK;
    }

    while (n++ < VCMD_MAX_WORDS) {
        uint32_t w = vc8000d_word(a), op = w >> 27;
        uint32_t cnt = extract32(w, 16, 10), reg = w & 0xffff;
        bool fix = w & (1u << 26);
        uint32_t i;

        switch (op) {
        case OP_WREG:
            n += cnt;
            for (i = 0; i < cnt; i++) {
                vc8000d_set_reg(s, reg + (fix ? 0 : 4 * i),
                                vc8000d_word(a + 4 + 4 * i));
            }
            a += 4 * (((cnt + 2) >> 1) << 1);
            break;
        case OP_RREG: {
            hwaddr dst = vc8000d_word(a + 4);

            n += cnt;
            for (i = 0; i < cnt; i++) {
                uint32_t v = cpu_to_le32(vc8000d_reg(s, reg +
                                                     (fix ? 0 : 4 * i)));

                dma_memory_write(&address_space_memory, dst + 4 * i, &v, 4,
                                 MEMTXATTRS_UNSPECIFIED);
            }
            a += 16;
            break;
        }
        case OP_NOP:
        case OP_CLRINT:
            a += 8;
            break;
        case OP_INT:
            vc8000d_cmd_irq(s, w & 0xffff, 0);
            a += 8;
            break;
        case OP_STALL:
            if (s->dec_busy) {
                s->regs[VCMD_LIST_LO >> 2] = a + 8;
                vc8000d_finish(s, STATE_STALL, 0);
                return;
            }
            a += 8;
            break;
        case OP_END:
            s->regs[VCMD_EXE_COUNT >> 2]++;
            vc8000d_finish(s, STATE_IDLE, IRQ_ENDCMD);
            return;
        case OP_JMP: {
            bool ie = w & (1u << 25), rdy = w & (1u << 26);
            uint32_t id = vc8000d_word(a + 12);

            s->regs[VCMD_EXECUTING_ID >> 2] = id;
            s->regs[VCMD_EXE_COUNT >> 2]++;
            if (!rdy) {
                s->regs[VCMD_LIST_LO >> 2] = a;
                vc8000d_finish(s, STATE_PEND, 0);
                vc8000d_cmd_irq(s, id, IRQ_JMPP);
                timer_mod(s->run, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                                  VCMD_PEND_POLL_NS);
                return;
            }
            if (ie) {
                vc8000d_cmd_irq(s, id, IRQ_JMPD);
            }
            a = vc8000d_word(a + 4);
            s->regs[VCMD_LIST_LO >> 2] = a;
            break;
        }
        default:
            qemu_log_mask(LOG_GUEST_ERROR, "ingenic-vc8000d: command 0x%08x "
                          "at 0x%" HWADDR_PRIx "\n", w, a);
            vc8000d_finish(s, STATE_IDLE, IRQ_CMDERR);
            return;
        }
    }
    vc8000d_finish(s, STATE_IDLE, IRQ_CMDERR);
}

static void vc8000d_dec_done(void *opaque)
{
    IngenicVc8000dState *s = opaque;

    s->dec_busy = false;
    if (s->regs[VCMD_WORK_STATE >> 2] == STATE_STALL) {
        s->regs[VCMD_WORK_STATE >> 2] = STATE_WORK;
        vc8000d_run(s);
    }
}

static uint64_t vc8000d_read(void *opaque, hwaddr off, unsigned size)
{
    return vc8000d_reg(opaque, off);
}

static void vc8000d_write(void *opaque, hwaddr off, uint64_t val,
                          unsigned size)
{
    IngenicVc8000dState *s = opaque;

    switch (off) {
    case VCMD_IRQ_STATUS:
        s->regs[off >> 2] &= ~val;
        vc8000d_update_irq(s);
        return;
    case VCMD_IRQ_EN:
        s->regs[off >> 2] = val;
        vc8000d_update_irq(s);
        return;
    case VCMD_CONTROL:
        s->regs[off >> 2] = val & ~VCMD_RESET_ALL;
        if (val & VCMD_RESET_ALL) {
            timer_del(s->run);
            timer_del(s->dec);
            s->dec_busy = false;
            s->regs[VCMD_WORK_STATE >> 2] = STATE_IDLE;
            s->regs[VCMD_IRQ_STATUS >> 2] |= IRQ_RESET;
            vc8000d_update_irq(s);
        } else if (val & VCMD_START) {
            s->regs[VCMD_WORK_STATE >> 2] = STATE_WORK;
            timer_mod(s->run, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                              10 * SCALE_US);
        } else {
            timer_del(s->run);
            s->regs[VCMD_WORK_STATE >> 2] = STATE_IDLE;
        }
        return;
    default:
        vc8000d_set_reg(s, off, val);
        return;
    }
}

static const MemoryRegionOps vc8000d_ops = {
    .read = vc8000d_read,
    .write = vc8000d_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void vc8000d_reset(DeviceState *dev)
{
    IngenicVc8000dState *s = INGENIC_VC8000D(dev);

    timer_del(s->run);
    timer_del(s->dec);
    s->dec_busy = false;
    memset(s->regs, 0, sizeof(s->regs));
    qemu_irq_lower(s->irq);
}

static void vc8000d_realize(DeviceState *dev, Error **errp)
{
    IngenicVc8000dState *s = INGENIC_VC8000D(dev);

    s->core = qdev_new(TYPE_XM_VC8000D);
    object_property_add_child(OBJECT(dev), "core", OBJECT(s->core));
    qdev_prop_set_uint32(s->core, "id", s->id);
    qdev_prop_set_uint32(s->core, "build-id", s->hw_build);
    qdev_prop_set_bit(s->core, "pp-in-halves", true);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(s->core), errp);
}

static void vc8000d_init(Object *obj)
{
    IngenicVc8000dState *s = INGENIC_VC8000D(obj);

    memory_region_init_io(&s->iomem, obj, &vc8000d_ops, s,
                          TYPE_INGENIC_VC8000D, 0x100000);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    s->run = timer_new_ns(QEMU_CLOCK_VIRTUAL, vc8000d_run, s);
    s->dec = timer_new_ns(QEMU_CLOCK_VIRTUAL, vc8000d_dec_done, s);
}

static const Property vc8000d_props[] = {
    DEFINE_PROP_UINT32("id", IngenicVc8000dState, id, 0x80010000),
    DEFINE_PROP_UINT32("vcmd-id", IngenicVc8000dState, vcmd_id, 0x43420000),
    DEFINE_PROP_UINT32("hw-build", IngenicVc8000dState, hw_build, 0x1f87),
    DEFINE_PROP_UINT32("dec-us", IngenicVc8000dState, dec_us, 1000),
};

static const VMStateDescription vmstate_vc8000d = {
    .name = TYPE_INGENIC_VC8000D,
    .version_id = 2,
    .minimum_version_id = 2,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, IngenicVc8000dState, VC8000D_REGS / 4),
        VMSTATE_TIMER_PTR(run, IngenicVc8000dState),
        VMSTATE_TIMER_PTR(dec, IngenicVc8000dState),
        VMSTATE_BOOL(dec_busy, IngenicVc8000dState),
        VMSTATE_END_OF_LIST()
    }
};

static void vc8000d_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, vc8000d_reset);
    dc->realize = vc8000d_realize;
    device_class_set_props(dc, vc8000d_props);
    dc->vmsd = &vmstate_vc8000d;
}

static const TypeInfo vc8000d_info = {
    .name = TYPE_INGENIC_VC8000D,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(IngenicVc8000dState),
    .instance_init = vc8000d_init,
    .class_init = vc8000d_class_init,
};

static void vc8000d_register_types(void)
{
    type_register_static(&vc8000d_info);
}

type_init(vc8000d_register_types)
