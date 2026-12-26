/*
 * SigmaStar Ifado and infinity6c IPU: the job interface of the neural network
 * unit.  A job ends, and computes nothing: its outputs are left as they are.
 *
 * Ifado shows the unit's space through a 512-byte page; infinity6c ("flat")
 * maps it whole at 0x19000000, with the same registers (Hal_Ipu_Trigger,
 * Hal_Ipu_GetIpuDoneIrqStat and MI_IPU_Mapping_Riu_ChipTop_IPU_Space in a
 * stock camera's mi_ipu.ko).
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/irq.h"
#include "hw/misc/sstar-riu.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "qom/object.h"

#define TYPE_SSTAR_IFADO_IPU "sstar-ifado-ipu"
OBJECT_DECLARE_SIMPLE_TYPE(SstarIfadoIpuState, SSTAR_IFADO_IPU)

#define PAGE_BANK           0x1530
#define PAGE_REG            0x2D
#define PAGE_BASE           0x8000
#define PAGE_BYTES          0x200
#define SPACE_BYTES         0x390000

#define R_ENTRY             0x0C
#define R_ENTRY_SIZE        0x10
#define R_FIRE              0x24
#define R_DEC_STATUS        0x68
#define R_STATUS            0x6C
#define R_MASK              0x70
#define R_CLEAR             0x74
#define R_END_TASK          0xD0
#define R_CYCLES            0x32C
#define R_LOG_CLEAR         0x37001C
#define R_LOG_STATUS        0x370020
#define LOG_DONE            (1u << 2)

#define INT_DONE            (1u << 0)
#define INT_END_TASK        (1u << 6)

struct SstarIfadoIpuState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *done;
    SstarRiuState *riu;
    uint32_t *mem;
    uint32_t done_us;
    bool trace;
    bool flat;
};

static uint32_t *ipu_reg(SstarIfadoIpuState *s, uint32_t a)
{
    return &s->mem[a / 4];
}

static void ipu_update(SstarIfadoIpuState *s)
{
    qemu_set_irq(s->irq, !!(*ipu_reg(s, R_STATUS) & ~*ipu_reg(s, R_MASK)));
}

static void ipu_done(void *opaque)
{
    SstarIfadoIpuState *s = opaque;

    *ipu_reg(s, R_CYCLES) = s->done_us * 600;
    *ipu_reg(s, R_CYCLES + 4) = 0;
    *ipu_reg(s, R_STATUS) |= INT_DONE;
    ipu_update(s);
}

static uint32_t ipu_addr(SstarIfadoIpuState *s, hwaddr off)
{
    uint32_t page;

    if (s->flat) {
        return off;
    }
    page = sstar_riu_get(s->riu, PAGE_BANK, PAGE_REG);
    return page < PAGE_BASE ? SPACE_BYTES :
           (page - PAGE_BASE) * PAGE_BYTES + off;
}

static uint64_t ipu_read(void *opaque, hwaddr off, unsigned size)
{
    SstarIfadoIpuState *s = opaque;
    uint32_t a = ipu_addr(s, off);

    return a < SPACE_BYTES ? *ipu_reg(s, a) : 0;
}

static void ipu_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    SstarIfadoIpuState *s = opaque;
    uint32_t a = ipu_addr(s, off);

    if (a >= SPACE_BYTES) {
        qemu_log_mask(LOG_GUEST_ERROR, "sstar-ifado-ipu: page 0x%04x\n",
                      sstar_riu_get(s->riu, PAGE_BANK, PAGE_REG));
        return;
    }
    switch (a) {
    case R_STATUS:
    case R_DEC_STATUS:
        return;
    case R_CLEAR:
        *ipu_reg(s, R_STATUS) &= ~(uint32_t)val;
        break;
    case R_FIRE:
        *ipu_reg(s, a) = val & ~1u;
        if (val & 1) {
            timer_mod(s->done, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                               (int64_t)s->done_us * SCALE_US);
            if (s->trace) {
                qemu_log("sstar-ifado-ipu: job at 0x%08x, %u bytes\n",
                         *ipu_reg(s, R_ENTRY),
                         *ipu_reg(s, R_ENTRY_SIZE) * 16);
            }
        }
        break;
    case R_END_TASK:
        if (val & 1) {
            timer_del(s->done);
            *ipu_reg(s, R_STATUS) |= INT_END_TASK;
        }
        break;
    case R_LOG_CLEAR:
        break;
    default:
        *ipu_reg(s, a) = val;
        break;
    }
    ipu_update(s);
}

static const MemoryRegionOps ipu_ops = {
    .read = ipu_read,
    .write = ipu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static void ipu_reset(DeviceState *dev)
{
    SstarIfadoIpuState *s = SSTAR_IFADO_IPU(dev);

    timer_del(s->done);
    memset(s->mem, 0, SPACE_BYTES);
    *ipu_reg(s, R_MASK) = UINT32_MAX;
    *ipu_reg(s, R_DEC_STATUS) = 1;
    *ipu_reg(s, R_LOG_STATUS) = LOG_DONE;
    ipu_update(s);
}

static void ipu_realize(DeviceState *dev, Error **errp)
{
    SstarIfadoIpuState *s = SSTAR_IFADO_IPU(dev);

    if (!s->flat && !s->riu) {
        error_setg(errp, "sstar-ifado-ipu: the page needs the riu link");
        return;
    }
    memory_region_init_io(&s->iomem, OBJECT(dev), &ipu_ops, s,
                          TYPE_SSTAR_IFADO_IPU,
                          s->flat ? SPACE_BYTES : PAGE_BYTES);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    s->mem = g_malloc0(SPACE_BYTES);
    s->done = timer_new_ns(QEMU_CLOCK_VIRTUAL, ipu_done, s);
}

static void ipu_init(Object *obj)
{
    SstarIfadoIpuState *s = SSTAR_IFADO_IPU(obj);

    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static const Property ipu_props[] = {
    DEFINE_PROP_LINK("riu", SstarIfadoIpuState, riu, TYPE_SSTAR_RIU,
                     SstarRiuState *),
    DEFINE_PROP_UINT32("done-us", SstarIfadoIpuState, done_us, 5000),
    DEFINE_PROP_BOOL("trace", SstarIfadoIpuState, trace, false),
    DEFINE_PROP_BOOL("flat", SstarIfadoIpuState, flat, false),
};

static void ipu_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = ipu_realize;
    device_class_set_legacy_reset(dc, ipu_reset);
    device_class_set_props(dc, ipu_props);
}

static const TypeInfo ipu_info = {
    .name = TYPE_SSTAR_IFADO_IPU,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SstarIfadoIpuState),
    .instance_init = ipu_init,
    .class_init = ipu_class_init,
};

static void ipu_register(void)
{
    type_register_static(&ipu_info);
}

type_init(ipu_register)
