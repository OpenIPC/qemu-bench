/*
 * Molchip FY10P neural network accelerator, "NNA" (0x39000000): the
 * command side, as nna.ko drives it.  It computes nothing.
 *
 * 0x04 interrupt status (write back to clear, bit 9 done), 0x08 enable,
 * 0x10 control (1 run, 2 and 5 resets), 0x14 busy flags, 0x1C command:
 * 3:0 = 3 runs the register list (mc-dmu.h) at 0x44.  In a list the same
 * command register starts a multiply (0), a load into the internal buffers
 * (1) or a barrier (4, 15); 0x20..0x30 describe the multiply and
 * 0x34..0x40 the load.
 *
 * No network for this chip was found, neither in a dump nor in an SDK, so
 * how it rounds, scales and lays its data out is not known.  Lists are
 * walked and finish; the output buffers stay as they were, and the first
 * multiply says so (-d unimp).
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
#include "hw/misc/mc-dmu.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_MC_NNA "mc-nna"
OBJECT_DECLARE_SIMPLE_TYPE(McNnaState, MC_NNA)

#define NNA_SIZE            0x100

#define R_STATUS            0x04
#define R_INTEN             0x08
#define R_CTRL              0x10
#define R_BUSY              0x14
#define R_CMD               0x1C
#define R_LIST              0x44

#define ST_DONE             (1u << 9)
#define CTRL_RUN            1
#define CMD_MULTIPLY        0
#define CMD_LIST            3
#define DONE_NS             (1 * SCALE_MS)

struct McNnaState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer timer;
    uint32_t regs[NNA_SIZE / 4];
    uint32_t multiplies;
};

static void mc_nna_update(McNnaState *s)
{
    qemu_set_irq(s->irq, !!(s->regs[R_STATUS / 4] & s->regs[R_INTEN / 4]));
}

static void mc_nna_reg(void *opaque, hwaddr reg, uint32_t val)
{
    McNnaState *s = opaque;

    /* a list cannot start another, clear the status or move the enable */
    if (reg < R_CTRL || reg == R_BUSY || reg >= NNA_SIZE) {
        return;
    }
    s->regs[reg / 4] = val;
    if (reg == R_CMD && extract32(val, 0, 4) == CMD_MULTIPLY &&
        !s->multiplies++) {
        qemu_log_mask(LOG_UNIMP, "mc-nna: a network ran, but nothing is "
                      "computed: its output is not valid\n");
    }
}

static void mc_nna_done(void *opaque)
{
    McNnaState *s = opaque;

    if (!mc_dmu_run(s->regs[R_LIST / 4], mc_nna_reg, s)) {
        qemu_log_mask(LOG_GUEST_ERROR, "mc-nna: a bad register list at "
                      "0x%08x\n", s->regs[R_LIST / 4]);
    }
    s->regs[R_STATUS / 4] |= ST_DONE;
    mc_nna_update(s);
}

static uint64_t mc_nna_read(void *opaque, hwaddr off, unsigned size)
{
    McNnaState *s = opaque;

    return off == R_BUSY ? 0 : s->regs[off / 4];
}

static void mc_nna_write(void *opaque, hwaddr off, uint64_t val,
                         unsigned size)
{
    McNnaState *s = opaque;

    switch (off) {
    case R_STATUS:
        s->regs[off / 4] &= ~val;
        mc_nna_update(s);
        return;
    case R_CTRL:
        if (val != CTRL_RUN) {
            timer_del(&s->timer);
        }
        break;
    case R_CMD:
        if (extract32(val, 0, 4) == CMD_LIST) {
            timer_mod(&s->timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + DONE_NS);
        }
        break;
    }
    s->regs[off / 4] = val;
    mc_nna_update(s);
}

static const MemoryRegionOps mc_nna_ops = {
    .read = mc_nna_read,
    .write = mc_nna_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void mc_nna_reset(DeviceState *dev)
{
    McNnaState *s = MC_NNA(dev);

    timer_del(&s->timer);
    memset(s->regs, 0, sizeof(s->regs));
    s->multiplies = 0;
    mc_nna_update(s);
}

static void mc_nna_init(Object *obj)
{
    McNnaState *s = MC_NNA(obj);

    memory_region_init_io(&s->iomem, obj, &mc_nna_ops, s, TYPE_MC_NNA,
                          NNA_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    timer_init_ns(&s->timer, QEMU_CLOCK_VIRTUAL, mc_nna_done, s);
}

static const VMStateDescription vmstate_mc_nna = {
    .name = TYPE_MC_NNA,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, McNnaState, NNA_SIZE / 4),
        VMSTATE_UINT32(multiplies, McNnaState),
        VMSTATE_TIMER(timer, McNnaState),
        VMSTATE_END_OF_LIST()
    }
};

static void mc_nna_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->vmsd = &vmstate_mc_nna;
    device_class_set_legacy_reset(dc, mc_nna_reset);
}

static const TypeInfo mc_nna_info = {
    .name           = TYPE_MC_NNA,
    .parent         = TYPE_SYS_BUS_DEVICE,
    .instance_size  = sizeof(McNnaState),
    .instance_init  = mc_nna_init,
    .class_init     = mc_nna_class_init,
};

static void mc_nna_register_types(void)
{
    type_register_static(&mc_nna_info);
}

type_init(mc_nna_register_types)
