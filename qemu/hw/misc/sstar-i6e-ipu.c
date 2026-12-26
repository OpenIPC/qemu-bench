/*
 * SigmaStar infinity6e and Mercury6 IPU: the mailbox ("CCIF") between the
 * CPU and the RISC-V core that runs the neural network unit, and nothing
 * behind it.
 *
 * Read from a stock camera's mi_ipu.ko and mhal.ko (MHAL_IPU_Init,
 * hal_ccif_*), offsets from 0x18000000:
 *
 *   0x410000  bit n written: doorbell n to the RISC-V
 *   0x410008  bit 0 while the RISC-V has not taken the last request
 *   0x410010  bit n written: clears doorbell n to the CPU
 *   0x410014  doorbells to the CPU, the interrupt (INT 85)
 *   0x410018  request, ten words: [0] channel, bits 15:8 not 0;
 *             [1] command, bits 31:16 the bytes of data; [2-9] data
 *   0x410040  reply, the same; data word 0 is its status, 0 for success
 *   0x42004C  1 written: the RISC-V starts, and rings doorbell 0 with an
 *             all-zero packet once its firmware is up
 *   0x621020, 0x621120  shutdown: 2 written, bit 0 read back when done;
 *             Mercury6 has them at 0x611020, 0x611120
 *
 * The firmware is not run: the core says that it is up and answers each
 * request with an error.  Without the first the driver waits 5 s in
 * MI_IPU_IMPL_InitFirmware and 20 s for every reply, and an application that
 * loads a detection network before it starts its streams never gets to them.
 *
 * Ifliegen has no such core: the CPU drives the unit itself (its mi_ipu,
 * ipu_v2).  sstar-ifl-ipu is that register space, storage but for the two
 * core control blocks, at 0x1000000 and 0x1800000:
 *
 *   0x24  bit 0 written: a job starts, reads 0
 *   0x68  the decoder's state, 1 idle
 *   0x6C  interrupts: bit 0 a job is done, bit 6 a task was ended
 *   0x70  their masks, 0x74 clears them
 *   0xD0  bit 0 written: end the task, reads 0 once it has
 *
 * A job is reported done with nothing computed, so its outputs are what the
 * driver left in the buffer and a detector sees nothing.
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

#define TYPE_SSTAR_I6E_IPU "sstar-i6e-ipu"
OBJECT_DECLARE_SIMPLE_TYPE(SstarI6eIpuState, SSTAR_I6E_IPU)

#define IPU_SIZE        0x800000
#define PKT_WORDS       10

#define R_TO_RISCV      0x410000
#define R_BUSY          0x410008
#define R_CPU_CLEAR     0x410010
#define R_CPU_STATUS    0x410014
#define R_REQUEST       0x410018
#define R_REPLY         0x410040
#define R_RUN           0x42004C
#define R_STOP0         0x621020
#define R_STOP1         0x621120
#define R_M6_STOP0      0x611020
#define R_M6_STOP1      0x611120

#define IPU_BOOT_NS     SCALE_MS
#define IPU_REPLY_NS    (50 * SCALE_US)
#define IPU_REFUSED     1       /* [assumed: any status but 0 and 0x400] */

struct SstarI6eIpuState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer timer;
    uint32_t request[PKT_WORDS];
    uint32_t reply[PKT_WORDS];
    uint32_t status;
    bool running;
    bool booting;
    bool busy;
};

static void ipu_event(void *opaque)
{
    SstarI6eIpuState *s = opaque;

    memset(s->reply, 0, sizeof(s->reply));
    if (s->booting) {
        s->booting = false;
        s->running = true;
    } else {
        qemu_log_mask(LOG_UNIMP, "sstar-i6e-ipu: channel %u command %u "
                      "refused, no firmware is run\n", s->request[0] & 0xFF,
                      s->request[1] & 0xFF);
        s->reply[0] = s->request[0];
        s->reply[1] = (s->request[1] & 0xFFFF) | 4 << 16;
        s->reply[2] = IPU_REFUSED;
        s->busy = false;
    }
    s->status |= 1;
    qemu_set_irq(s->irq, 1);
}

static uint64_t ipu_read(void *opaque, hwaddr off, unsigned size)
{
    SstarI6eIpuState *s = opaque;

    if (off >= R_REQUEST && off < R_REQUEST + 4 * PKT_WORDS) {
        return s->request[(off - R_REQUEST) / 4];
    }
    if (off >= R_REPLY && off < R_REPLY + 4 * PKT_WORDS) {
        return s->reply[(off - R_REPLY) / 4];
    }
    switch (off) {
    case R_BUSY:
        return s->busy;
    case R_CPU_STATUS:
        return s->status;
    case R_STOP0:
    case R_STOP1:
    case R_M6_STOP0:
    case R_M6_STOP1:
        return !s->running;
    }
    return 0;
}

static void ipu_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    SstarI6eIpuState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (off >= R_REQUEST && off < R_REQUEST + 4 * PKT_WORDS) {
        s->request[(off - R_REQUEST) / 4] = val;
        return;
    }
    switch (off) {
    case R_TO_RISCV:
        if ((val & 1) && s->running && !s->busy) {
            s->busy = true;
            timer_mod(&s->timer, now + IPU_REPLY_NS);
        }
        break;
    case R_CPU_CLEAR:
        s->status &= ~val;
        qemu_set_irq(s->irq, !!s->status);
        break;
    case R_RUN:
        if ((val & 1) && !s->running) {
            s->booting = true;
            timer_mod(&s->timer, now + IPU_BOOT_NS);
        }
        break;
    case R_STOP0:
    case R_STOP1:
    case R_M6_STOP0:
    case R_M6_STOP1:
        if (val & 2) {
            timer_del(&s->timer);
            s->running = s->booting = s->busy = false;
        }
        break;
    }
}

static const MemoryRegionOps ipu_ops = {
    .read = ipu_read,
    .write = ipu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static void ipu_reset(DeviceState *dev)
{
    SstarI6eIpuState *s = SSTAR_I6E_IPU(dev);

    timer_del(&s->timer);
    memset(s->request, 0, sizeof(s->request));
    memset(s->reply, 0, sizeof(s->reply));
    s->status = 0;
    s->running = s->booting = s->busy = false;
    qemu_set_irq(s->irq, 0);
}

static void ipu_init(Object *obj)
{
    SstarI6eIpuState *s = SSTAR_I6E_IPU(obj);

    memory_region_init_io(&s->iomem, obj, &ipu_ops, s, TYPE_SSTAR_I6E_IPU,
                          IPU_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    timer_init_ns(&s->timer, QEMU_CLOCK_VIRTUAL, ipu_event, s);
}

static const VMStateDescription vmstate_ipu = {
    .name = TYPE_SSTAR_I6E_IPU,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_TIMER(timer, SstarI6eIpuState),
        VMSTATE_UINT32_ARRAY(request, SstarI6eIpuState, PKT_WORDS),
        VMSTATE_UINT32_ARRAY(reply, SstarI6eIpuState, PKT_WORDS),
        VMSTATE_UINT32(status, SstarI6eIpuState),
        VMSTATE_BOOL(running, SstarI6eIpuState),
        VMSTATE_BOOL(booting, SstarI6eIpuState),
        VMSTATE_BOOL(busy, SstarI6eIpuState),
        VMSTATE_END_OF_LIST()
    }
};

static void ipu_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->desc = "SigmaStar infinity6e/Mercury6 IPU mailbox";
    dc->vmsd = &vmstate_ipu;
    device_class_set_legacy_reset(dc, ipu_reset);
}

static const TypeInfo ipu_info = {
    .name = TYPE_SSTAR_I6E_IPU,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SstarI6eIpuState),
    .instance_init = ipu_init,
    .class_init = ipu_class_init,
};

#define TYPE_SSTAR_IFL_IPU "sstar-ifl-ipu"
OBJECT_DECLARE_SIMPLE_TYPE(SstarIflIpuState, SSTAR_IFL_IPU)

#define IFL_SIZE        0x1C00000
#define IFL_CORES       2
#define IFL_CORE(n)     (0x1000000 + (n) * 0x800000)
#define IFL_CTRL_STATE  0x4068          /* the other decoder's, from the core */
#define IFL_CCTRL_SIZE  0x1000
#define IFL_TRIGGER     0x24
#define IFL_STATE       0x68
#define IFL_IDLE        1
#define IFL_IRQ_STATUS  0x6C
#define IFL_IRQ_MASK    0x70
#define IFL_IRQ_CLEAR   0x74
#define IFL_JOB_DONE    (1u << 0)
#define IFL_END_DONE    (1u << 6)
#define IFL_END_TASK    0xD0

typedef struct IflIpuCore {
    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer timer;
    uint32_t regs[IFL_CCTRL_SIZE / 4];
} IflIpuCore;

struct SstarIflIpuState {
    SysBusDevice parent_obj;

    MemoryRegion space;
    IflIpuCore core[IFL_CORES];
    uint32_t job_us;
};

static void ifl_ipu_update(IflIpuCore *c)
{
    qemu_set_irq(c->irq, !!(c->regs[IFL_IRQ_STATUS / 4] &
                            ~c->regs[IFL_IRQ_MASK / 4]));
}

static void ifl_ipu_done(void *opaque)
{
    IflIpuCore *c = opaque;

    c->regs[IFL_IRQ_STATUS / 4] |= IFL_JOB_DONE;
    ifl_ipu_update(c);
}

static uint64_t ifl_ipu_read(void *opaque, hwaddr off, unsigned size)
{
    IflIpuCore *c = opaque;

    return off == IFL_STATE ? IFL_IDLE : c->regs[off / 4];
}

static void ifl_ipu_write(void *opaque, hwaddr off, uint64_t val,
                          unsigned size)
{
    IflIpuCore *c = opaque;

    switch (off) {
    case IFL_IRQ_STATUS:
        return;
    case IFL_IRQ_CLEAR:
        c->regs[IFL_IRQ_STATUS / 4] &= ~val;
        ifl_ipu_update(c);
        return;
    case IFL_TRIGGER:
        if (val & 1) {
            SstarIflIpuState *s = SSTAR_IFL_IPU(c->iomem.owner);

            timer_mod(&c->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                                 (int64_t)s->job_us * SCALE_US);
        }
        val &= ~1;
        break;
    case IFL_END_TASK:
        if (val & 1) {
            timer_del(&c->timer);
            c->regs[IFL_IRQ_STATUS / 4] |= IFL_END_DONE;
        }
        val &= ~1;
        break;
    }
    c->regs[off / 4] = val;
    ifl_ipu_update(c);
}

static const MemoryRegionOps ifl_ipu_ops = {
    .read = ifl_ipu_read,
    .write = ifl_ipu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static void ifl_ipu_reset(DeviceState *dev)
{
    SstarIflIpuState *s = SSTAR_IFL_IPU(dev);
    uint8_t *space = memory_region_get_ram_ptr(&s->space);
    int n;

    for (n = 0; n < IFL_CORES; n++) {
        IflIpuCore *c = &s->core[n];

        timer_del(&c->timer);
        memset(c->regs, 0, sizeof(c->regs));
        c->regs[IFL_IRQ_MASK / 4] = UINT32_MAX;
        qemu_set_irq(c->irq, 0);
        stl_le_p(space + IFL_CORE(n) + IFL_CTRL_STATE, IFL_IDLE);
    }
}

static void ifl_ipu_realize(DeviceState *dev, Error **errp)
{
    SstarIflIpuState *s = SSTAR_IFL_IPU(dev);
    int n;

    if (!memory_region_init_ram(&s->space, OBJECT(dev), "sstar-ifl-ipu",
                                IFL_SIZE, errp)) {
        return;
    }
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->space);
    for (n = 0; n < IFL_CORES; n++) {
        IflIpuCore *c = &s->core[n];

        memory_region_init_io(&c->iomem, OBJECT(dev), &ifl_ipu_ops, c,
                              "sstar-ifl-ipu-core", IFL_CCTRL_SIZE);
        memory_region_add_subregion(&s->space, IFL_CORE(n), &c->iomem);
        sysbus_init_irq(SYS_BUS_DEVICE(dev), &c->irq);
        timer_init_ns(&c->timer, QEMU_CLOCK_VIRTUAL, ifl_ipu_done, c);
    }
}

static const Property ifl_ipu_props[] = {
    DEFINE_PROP_UINT32("job-us", SstarIflIpuState, job_us, 5000),
};

static const VMStateDescription vmstate_ifl_core = {
    .name = "sstar-ifl-ipu-core",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_TIMER(timer, IflIpuCore),
        VMSTATE_UINT32_ARRAY(regs, IflIpuCore, IFL_CCTRL_SIZE / 4),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_ifl_ipu = {
    .name = TYPE_SSTAR_IFL_IPU,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT_ARRAY(core, SstarIflIpuState, IFL_CORES, 1,
                             vmstate_ifl_core, IflIpuCore),
        VMSTATE_END_OF_LIST()
    }
};

static void ifl_ipu_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->desc = "SigmaStar Ifliegen IPU registers";
    dc->realize = ifl_ipu_realize;
    dc->vmsd = &vmstate_ifl_ipu;
    device_class_set_props(dc, ifl_ipu_props);
    device_class_set_legacy_reset(dc, ifl_ipu_reset);
}

static const TypeInfo ifl_ipu_info = {
    .name = TYPE_SSTAR_IFL_IPU,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SstarIflIpuState),
    .class_init = ifl_ipu_class_init,
};

static void ipu_register_types(void)
{
    type_register_static(&ipu_info);
    type_register_static(&ifl_ipu_info);
}
type_init(ipu_register_types)
