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
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/irq.h"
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

static void ipu_register_types(void)
{
    type_register_static(&ipu_info);
}
type_init(ipu_register_types)
