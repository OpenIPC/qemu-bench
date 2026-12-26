/*
 * SigmaStar Ifado and infinity6c IPU: the job interface of the neural network
 * unit, and on infinity6c the job itself.
 *
 * Ifado shows the unit's space through a 512-byte page; infinity6c ("flat")
 * maps it whole at 0x19000000, with the same registers (Hal_Ipu_Trigger,
 * Hal_Ipu_GetIpuDoneIrqStat and MI_IPU_Mapping_Riu_ChipTop_IPU_Space in a
 * stock camera's mi_ipu.ko).
 *
 * The encoding of the unit's commands is not known, so a job does not run
 * them.  Hal_Ipu_SetIO gives the unit a table of addresses / 16 at 0x10600:
 * word 0 the model as loaded, word 4 on the inputs, then the outputs.  The
 * model starts with the graph its commands were compiled from, which ends
 * before the commands, and sstar-sim-net.c runs that.  An output is int16
 * elements without gaps.  A job whose graph it cannot run, and any job on
 * Ifado, ends with the outputs left as they were.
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
#include "qemu/units.h"
#include "block/thread-pool.h"
#include "exec/cpu-common.h"
#include "hw/irq.h"
#include "hw/misc/sstar-riu.h"
#include "hw/misc/sstar-sim-net.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "system/address-spaces.h"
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
#define R_SLOT(n)           (0x10600 + 4 * (n))
#define SLOT_MODEL          0
#define SLOT_IO             4
#define SLOTS               64
#define R_LOG_CLEAR         0x37001C
#define R_LOG_STATUS        0x370020
#define LOG_DONE            (1u << 2)

#define INT_DONE            (1u << 0)
#define INT_END_TASK        (1u << 6)

#define DRAM_BASE           0x20000000  /* the CPU's address of MIU 0 */
#define GRAPH_MAX           (32 * MiB)

/* A network and the bytes it was read from */
typedef struct IpuModel {
    uint8_t *graph;
    size_t len;
    SstarSimNet *net;           /* NULL if it cannot be run */
} IpuModel;

/*
 * A job on the worker thread, which has the model until it is back.  Its
 * outputs are written when the job ends: when the work is done and the job's
 * guest time is over.
 */
typedef struct IpuWork {
    SstarIfadoIpuState *s;      /* NULL once detached */
    IpuModel *model;
    bool done;
    uint8_t *in;
    hwaddr out[SLOTS];
} IpuWork;

struct SstarIfadoIpuState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *done;
    SstarRiuState *riu;
    uint32_t *mem;
    IpuModel *model;
    IpuWork *work;
    bool ended;                 /* the job's time is over, its work is not */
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

static void model_free(IpuModel *m)
{
    if (m) {
        sstar_sim_net_free(m->net);
        g_free(m->graph);
        g_free(m);
    }
}

static hwaddr ipu_slot(SstarIfadoIpuState *s, int n)
{
    return DRAM_BASE + ((hwaddr)*ipu_reg(s, R_SLOT(n)) << 4);
}

static bool ipu_dma(hwaddr addr, void *buf, size_t len, bool write)
{
    if (address_space_rw(&address_space_memory, addr, MEMTXATTRS_UNSPECIFIED,
                         buf, len, write) != MEMTX_OK) {
        qemu_log_mask(LOG_GUEST_ERROR, "sstar-ifado-ipu: no memory at 0x%"
                      HWADDR_PRIx "\n", addr);
        return false;
    }
    return true;
}

/* The model of the job in the registers: the last job's, if it is the same */
static bool ipu_load_model(SstarIfadoIpuState *s)
{
    hwaddr base = ipu_slot(s, SLOT_MODEL);
    hwaddr entry = DRAM_BASE + ((hwaddr)*ipu_reg(s, R_ENTRY) << 4);
    g_autofree uint8_t *graph = NULL;
    const char *why = NULL;
    uint8_t head[8];
    size_t len;

    if (entry <= base + sizeof(head) || entry - base > GRAPH_MAX ||
        !ipu_dma(base, head, sizeof(head), false) ||
        memcmp(head + 4, "SIM2", 4)) {
        qemu_log_mask(LOG_UNIMP, "sstar-ifado-ipu: a job without a graph\n");
        return false;
    }
    len = entry - base;
    graph = g_malloc(len);
    if (!ipu_dma(base, graph, len, false)) {
        return false;
    }
    if (!s->model || s->model->len != len ||
        memcmp(s->model->graph, graph, len)) {
        model_free(s->model);
        s->model = g_new0(IpuModel, 1);
        s->model->len = len;
        s->model->net = sstar_sim_net_new(graph, len, &why);
        s->model->graph = g_steal_pointer(&graph);
        if (!s->model->net) {
            qemu_log_mask(LOG_UNIMP,
                          "sstar-ifado-ipu: this network is not run: %s\n",
                          why);
        }
    }
    return s->model->net;
}

static void ipu_end(SstarIfadoIpuState *s);

static int ipu_work_run(void *opaque)
{
    IpuWork *w = opaque;

    sstar_sim_net_run(w->model->net, w->in);
    return 0;
}

static void ipu_work_free(IpuWork *w)
{
    g_free(w->in);
    g_free(w);
}

static void ipu_work_done(void *opaque, int ret)
{
    IpuWork *w = opaque;

    w->done = true;
    if (!w->s) {
        model_free(w->model);
        ipu_work_free(w);
    } else if (w->s->ended) {
        ipu_end(w->s);
    }
}

static void ipu_write_outputs(IpuWork *w)
{
    int i;

    for (i = 0; i < sstar_sim_net_outputs(w->model->net); i++) {
        const SstarSimTensor *t = sstar_sim_net_output(w->model->net, i);
        g_autofree uint16_t *buf = g_new(uint16_t, t->count);
        size_t k;

        for (k = 0; k < t->count; k++) {
            buf[k] = cpu_to_le16(t->data[k]);
        }
        ipu_dma(w->out[i], buf, t->count * sizeof(*buf), true);
    }
}

static void ipu_work_start(SstarIfadoIpuState *s)
{
    IpuWork *w;
    size_t len;
    int i;

    if (!ipu_load_model(s)) {
        return;
    }
    len = sstar_sim_net_input_bytes(s->model->net);
    w = g_new0(IpuWork, 1);
    w->in = g_malloc(len);
    if (!ipu_dma(ipu_slot(s, SLOT_IO), w->in, len, false)) {
        ipu_work_free(w);
        return;
    }
    for (i = 0; i < sstar_sim_net_outputs(s->model->net); i++) {
        w->out[i] = ipu_slot(s, SLOT_IO + 1 + i);
    }
    w->s = s;
    w->model = g_steal_pointer(&s->model);
    s->work = w;
    thread_pool_submit_aio(ipu_work_run, w, ipu_work_done, w);
}

/* The model back from work that is done; other work comes back to nothing */
static void ipu_work_drop(SstarIfadoIpuState *s)
{
    if (s->work && s->work->done) {
        s->model = s->work->model;
        ipu_work_free(s->work);
    } else if (s->work) {
        s->work->s = NULL;
    }
    s->work = NULL;
}

static void ipu_stop(SstarIfadoIpuState *s)
{
    timer_del(s->done);
    s->ended = false;
    ipu_work_drop(s);
}

static void ipu_end(SstarIfadoIpuState *s)
{
    s->ended = false;
    if (s->work) {
        ipu_write_outputs(s->work);
        ipu_work_drop(s);
    }
    *ipu_reg(s, R_CYCLES) = s->done_us * 600;
    *ipu_reg(s, R_CYCLES + 4) = 0;
    *ipu_reg(s, R_STATUS) |= INT_DONE;
    ipu_update(s);
}

static void ipu_done(void *opaque)
{
    SstarIfadoIpuState *s = opaque;

    if (s->work && !s->work->done) {
        s->ended = true;
    } else {
        ipu_end(s);
    }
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
        if ((val & 1) && s->work) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "sstar-ifado-ipu: fired while it runs a job\n");
        } else if (val & 1) {
            if (s->flat) {
                ipu_work_start(s);
            }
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
            ipu_stop(s);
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

    ipu_stop(s);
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
