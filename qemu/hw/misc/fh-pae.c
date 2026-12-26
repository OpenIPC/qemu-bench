/*
 * Fullhan FH8626V100 PAE H.264 encoder at 0xE7000000, as OpenIPC's 4.19
 * drivers/media/platform/fh8626/fh8626-pae-hw.c drives it: Main profile,
 * CABAC, one reference, a slice a picture.  There is no SDK or manual for
 * the part; that driver is the description.
 *
 * core (0xE7000000, 16 KiB)
 *   0x08 IRQ_STATUS   bit 0 the slice is done, 1 the output window is
 *                     full; write one to clear     0x0C IRQ_ENABLE (IRQ 4)
 *   0x18 CTRL         bit 16 resets the engine, which 0x20 acknowledges
 *   0x3000 TAE        0xB0 / 0xD0 the slice header FIFO: 0x01011000 on
 *                     0xD0 empties it, 2 x bits - 1 pushes that many bits
 *                     of 0xB0, the last ones; 0x10000000 starts the
 *                     picture.  0x110 the bits written.  0xA4 / 0xA8 the
 *                     output window, bytes into the ring and its size over
 *                     16, taken by 0x00100000 on 0xD0
 * working (0xE7010000) the QP and policy tables: storage
 * SRAM (0x10000000, the machine's) 0x7E00 the frame's parameters as the
 *                     driver lays them out: coded size (0x04 / 0x06), the
 *                     intra / inter QP (0x0C / 0x0D), the deblocking
 *                     (0x10-0x13), the slice type (0xC3: 2 I, 0 P), the
 *                     input planes (0x134 / 0x138), the reference ring
 *                     (0x140) and the output ring (0x14C, its size 0x15A),
 *                     addresses in 1 KiB units
 * The engine sits on a bus whose DMA addresses start at DDR ("dma-base",
 * 0xA0000000: the DT's pae-bus dma-ranges), hence the driver's 29 bits.
 *
 * A picture is the slice NAL's payload, after the 00 00 00 01 and NAL
 * header byte the driver puts in the ring's bytes 11-15: the header bits
 * the driver pushed, the slice data, emulation prevention bytes, written
 * from the start of the output window on (the ring's byte 16 when none was
 * given), and its length in bits at TAE 0x110.  The vendor's enc.ko puts
 * one picture behind the other in a ring its channels share, each at its
 * window (setBufferReg()).  A
 * picture that does not fit is written as far as it goes, and
 * the bits it needed are reported -- more than the ring holds, which the
 * driver takes as -ENOSPC and codes again at a higher QP -- with the
 * reference left as it was.  The
 * slice data is the shared encoder's (hantro-h264.c: I_16x16, P_Skip,
 * P_L0_16x16 with motion search, mb_qp_delta to fit).  The reference --
 * the deblocked reconstruction, as the decoder has it -- is kept here, by
 * the context's reference ring address, so contexts sharing the engine
 * each predict from their own; the engine's own reference, motion and
 * macroblock buffers in guest memory are not written.  CABAC state the
 * driver saves at SRAM 0x7A00 is left as it is: each slice starts from
 * cabac_init_idc 0, as its header says.
 *
 * A picture is read when it is started, coded by a thread of its own --
 * 1920x1080 takes a host tens of ms, which the guest would lose if its
 * write to START waited -- and its bytes and interrupt appear together,
 * ENCODE_NS later or once the thread is through.  With -icount and under
 * qtest the thread is waited for, so that runs repeat.  (An IF26C53 camera
 * reports 41 ms for 1920x1088 and 5 ms for 640x368.)
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "qemu/log.h"
#include "qemu/thread.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "exec/icount.h"
#include "system/qtest.h"
#include "system/runstate.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include "hantro-h264.h"

#define TYPE_FH_PAE "fh-pae"
OBJECT_DECLARE_SIMPLE_TYPE(FhPaeState, FH_PAE)

#define FH_PAE_SIZE         0x4000
#define FH_PAE_WORK_SIZE    0x20000

#define R_IRQ_STATUS        0x08
#define R_IRQ_ENABLE        0x0C
#define R_CTRL              0x18
#define R_RESET_DONE        0x20
#define R_TAE               0x3000
#define R_TAE_WIN           (R_TAE + 0xA4)
#define R_TAE_WIN_SIZE      (R_TAE + 0xA8)
#define R_TAE_FIFO          (R_TAE + 0xB0)
#define R_TAE_CMD           (R_TAE + 0xD0)
#define R_TAE_BITS          (R_TAE + 0x110)

#define CTRL_RESET          (1u << 16)
#define IRQ_SLICE           1u
#define CMD_HDR_RESET       0x01011000
#define CMD_WINDOW          0x00100000
#define CMD_START           0x10000000

#define PARAMS_ADDR         0x10007E00
#define PARAMS_SIZE         0x200
#define HDR_MAX             64
#define CONTEXTS            4
#define MAX_MB              (1920 / 16)
/* a picture takes this long to come out */
#define ENCODE_NS           (10 * SCALE_MS)
#define POLL_NS             (500 * SCALE_US)

typedef struct FhPaeRef {
    uint32_t key;               /* the context's reference ring */
    int mbw, mbh;
    uint8_t *y, *uv;            /* NV12 at stride mbw * 16 */
    uint64_t used;
} FhPaeRef;

/* a picture on its way: the thread's alone from its start until "done" */
typedef struct FhPaeJob {
    QemuThread thread;
    bool done;                  /* atomic */
    int mbw, mbh, qp;
    bool idr, has_ref;
    uint32_t key;
    H264Deblock db;
    uint8_t *in;                /* NV12 */
    uint8_t *ref_y, *ref_uv;    /* the context's, read only */
    uint8_t *y, *uv;            /* the reconstruction: its next reference */
    uint8_t hdr[HDR_MAX];
    size_t hdr_bytes, cap;
    uint32_t out;               /* the window's address */
    uint8_t *nal;
    size_t len;
    bool fits;
} FhPaeJob;

struct FhPaeState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    MemoryRegion work;
    qemu_irq irq;
    QEMUTimer *timer;

    uint32_t regs[FH_PAE_SIZE / 4];
    uint32_t status;
    uint8_t hdr[HDR_MAX];
    uint32_t hdr_bits;
    uint32_t win_at;            /* the output window, bytes into the ring */
    uint32_t win_size;          /* 0: none given */

    FhPaeJob *job;
    VMChangeStateEntry *vmstate;

    FhPaeRef ref[CONTEXTS];
    uint64_t pictures;
    uint32_t dma_base;
};

static uint32_t fh_pae_r(FhPaeState *s, hwaddr off)
{
    return s->regs[off >> 2];
}

static void fh_pae_update_irq(FhPaeState *s)
{
    qemu_set_irq(s->irq, !!(s->status & fh_pae_r(s, R_IRQ_ENABLE)));
}

static void fh_pae_push_bits(FhPaeState *s, uint32_t val, unsigned bits)
{
    unsigned i;

    for (i = 0; i < bits; i++) {
        unsigned bit = (val >> (bits - 1 - i)) & 1;

        if (s->hdr_bits >= HDR_MAX * 8) {
            qemu_log_mask(LOG_GUEST_ERROR, "fh-pae: slice header over %d "
                          "bytes\n", HDR_MAX);
            return;
        }
        if (bit) {
            s->hdr[s->hdr_bits / 8] |= 0x80 >> (s->hdr_bits % 8);
        } else {
            s->hdr[s->hdr_bits / 8] &= ~(0x80 >> (s->hdr_bits % 8));
        }
        s->hdr_bits++;
    }
}

/* the reference of the context whose ring is at key, if it is mbw x mbh */
static FhPaeRef *fh_pae_ref(FhPaeState *s, uint32_t key, int mbw, int mbh)
{
    int i;

    for (i = 0; i < CONTEXTS; i++) {
        FhPaeRef *r = &s->ref[i];

        if (r->y && r->key == key) {
            return r->mbw == mbw && r->mbh == mbh ? r : NULL;
        }
    }
    return NULL;
}

/* A picture the guest got is its context's reference: takes y and uv */
static void fh_pae_keep_ref(FhPaeState *s, uint32_t key, int mbw, int mbh,
                            uint8_t *y, uint8_t *uv)
{
    FhPaeRef *r = &s->ref[0];
    int i;

    for (i = 0; i < CONTEXTS; i++) {
        if (s->ref[i].y && s->ref[i].key == key) {
            r = &s->ref[i];
            break;
        }
        if (!s->ref[i].y || s->ref[i].used < r->used) {
            r = &s->ref[i];             /* free, or the longest unused */
        }
    }
    g_free(r->y);
    g_free(r->uv);
    *r = (FhPaeRef) { .key = key, .mbw = mbw, .mbh = mbh, .y = y, .uv = uv,
                      .used = ++s->pictures };
}

/* RBSP to NAL payload: 0x03 after two zeros that a byte <= 3 follows */
static size_t fh_pae_escape(const uint8_t *in, size_t n, uint8_t *out,
                            size_t cap)
{
    size_t i, o = 0;
    int zeros = 0;

    for (i = 0; i < n && o < cap; i++) {
        if (zeros == 2 && in[i] <= 3) {
            out[o++] = 3;
            zeros = 0;
            if (o >= cap) {
                break;
            }
        }
        out[o++] = in[i];
        zeros = in[i] ? 0 : zeros + 1;
    }
    return o;
}

static void *fh_pae_thread(void *opaque)
{
    FhPaeJob *j = opaque;
    int w = j->mbw * 16, h = j->mbh * 16;
    bool p = !j->idr && j->has_ref;
    /*
     * Room for the slice: the ring, but no more than a picture of I_PCM
     * macroblocks takes (384 bytes and a little each), whatever the
     * guest says the ring holds.  The header has its own room: a window
     * may be smaller than that, and such a picture does not fit.
     */
    size_t room = j->hdr_bytes +
                  MIN(j->cap, (size_t)j->mbw * j->mbh * 400 + 1024), n;
    g_autofree uint8_t *rbsp = g_malloc(room);
    H264Pic *pic = h264_pic_new(j->mbw, j->mbh, j->in, w,
                                j->in + (size_t)w * h, w, p ? j->ref_y : NULL,
                                p ? j->ref_uv : NULL, 0, false);

    memcpy(rbsp, j->hdr, j->hdr_bytes);
    n = h264_pic_slice_cabac(pic, !j->idr, 0, j->mbh, j->qp, 0,
                             rbsp + j->hdr_bytes, room - j->hdr_bytes, NULL);
    n += j->hdr_bytes;
    j->fits = n <= room;
    if (j->fits) {
        /* escaping at most adds a byte in three */
        j->nal = g_malloc(n * 3 / 2 + 16);
        j->len = fh_pae_escape(rbsp, n, j->nal, n * 3 / 2 + 16);
        j->fits = j->len <= j->cap;
    } else {
        j->nal = g_malloc(room);
        j->len = fh_pae_escape(rbsp, room, j->nal, room);
    }
    if (j->fits) {
        h264_pic_finish(pic, &j->db, j->y, j->uv);
    }
    h264_pic_free(pic);
    qatomic_store_release(&j->done, true);
    return NULL;
}

/* Wait for the thread; "keep": the picture and its length go to the guest */
static void fh_pae_collect(FhPaeState *s, bool keep)
{
    FhPaeJob *j = s->job;

    if (!j) {
        return;
    }
    s->job = NULL;
    qemu_thread_join(&j->thread);
    if (keep) {
        dma_memory_write(&address_space_memory, j->out, j->nal,
                         MIN(j->len, j->cap), MEMTXATTRS_UNSPECIFIED);
        s->regs[R_TAE_BITS >> 2] = j->len * 8;
        if (!j->fits) {
            qemu_log_mask(LOG_GUEST_ERROR, "fh-pae: the picture does not fit "
                          "its %zu bytes\n", j->cap);
            /* more than the ring: the driver's -ENOSPC */
            s->regs[R_TAE_BITS >> 2] = (MAX(j->len, j->cap) + 1) * 8;
        }
    }
    /*
     * Only a picture the guest got is predicted from: one lost to a reset
     * or too long for its window leaves the reference it had.
     */
    if (keep && j->fits) {
        fh_pae_keep_ref(s, j->key, j->mbw, j->mbh, j->y, j->uv);
    } else {
        g_free(j->y);
        g_free(j->uv);
    }
    g_free(j->in);
    g_free(j->nal);
    g_free(j);
}

static void fh_pae_encode(FhPaeState *s)
{
    uint8_t p[PARAMS_SIZE];
    int w, h, mbw, mbh, qp;
    bool idr;
    uint32_t y, uv, ring, ring_bytes, key;
    size_t at;
    FhPaeRef *r;
    FhPaeJob *j;

    if (s->job) {
        qemu_log_mask(LOG_GUEST_ERROR, "fh-pae: started while it runs\n");
        fh_pae_collect(s, true);
    }
    s->regs[R_TAE_BITS >> 2] = 0;
    dma_memory_read(&address_space_memory, PARAMS_ADDR, p, sizeof(p),
                    MEMTXATTRS_UNSPECIFIED);
    w = lduw_le_p(p + 0x04);
    h = lduw_le_p(p + 0x06);
    idr = p[0xC3] == 2;
    qp = idr ? p[0x0C] : p[0x0D];
    y = s->dma_base + (ldl_le_p(p + 0x134) << 10);
    uv = s->dma_base + (ldl_le_p(p + 0x138) << 10);
    key = ldl_le_p(p + 0x140);
    ring = s->dma_base + (ldl_le_p(p + 0x14C) << 10);
    ring_bytes = lduw_le_p(p + 0x15A) << 10;
    at = s->win_size ? s->win_at : 16;
    mbw = w / 16;
    mbh = h / 16;
    if (!mbw || !mbh || (w & 15) || (h & 15) || mbw > MAX_MB ||
        mbh > MAX_MB || qp > 51 || ring_bytes <= at || (s->hdr_bits & 7)) {
        qemu_log_mask(LOG_GUEST_ERROR, "fh-pae: %dx%d QP %d, ring of %u, "
                      "header of %u bits\n", w, h, qp, ring_bytes,
                      s->hdr_bits);
        return;
    }

    j = g_new0(FhPaeJob, 1);
    j->mbw = mbw;
    j->mbh = mbh;
    j->qp = qp;
    j->idr = idr;
    j->key = key;
    if (p[0x10]) {
        j->db.idc = p[0x11] & 3;
        j->db.alpha_off = 2 * (((int8_t)(p[0x12] << 4)) >> 4);
        j->db.beta_off = 2 * (((int8_t)(p[0x13] << 4)) >> 4);
    }
    j->hdr_bytes = s->hdr_bits / 8;
    memcpy(j->hdr, s->hdr, j->hdr_bytes);
    j->out = ring + at;
    j->cap = ring_bytes - at;
    if (s->win_size) {
        j->cap = MIN(j->cap, s->win_size);
    }
    j->in = g_malloc((size_t)w * h * 3 / 2);
    dma_memory_read(&address_space_memory, y, j->in, (size_t)w * h,
                    MEMTXATTRS_UNSPECIFIED);
    dma_memory_read(&address_space_memory, uv, j->in + (size_t)w * h,
                    (size_t)w * h / 2, MEMTXATTRS_UNSPECIFIED);
    r = idr ? NULL : fh_pae_ref(s, key, mbw, mbh);
    if (r) {
        j->has_ref = true;
        j->ref_y = r->y;
        j->ref_uv = r->uv;
    }
    j->y = g_malloc((size_t)w * h);
    j->uv = g_malloc((size_t)w * h / 2);
    s->job = j;
    qemu_thread_create(&j->thread, "fh-pae", fh_pae_thread, j,
                       QEMU_THREAD_JOINABLE);
}

static void fh_pae_done(void *opaque)
{
    FhPaeState *s = opaque;

    if (s->job && !qatomic_load_acquire(&s->job->done) &&
        !icount_enabled() && !qtest_enabled()) {
        timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + POLL_NS);
        return;
    }
    fh_pae_collect(s, true);
    s->status |= IRQ_SLICE;
    fh_pae_update_irq(s);
}

/* What is saved with the machine is all in its RAM and registers */
static void fh_pae_vm_state(void *opaque, bool running, RunState state)
{
    if (!running) {
        fh_pae_collect(opaque, true);
    }
}

static uint64_t fh_pae_read(void *opaque, hwaddr off, unsigned size)
{
    FhPaeState *s = opaque;

    if (off == R_IRQ_STATUS) {
        return s->status;
    }
    return s->regs[off >> 2];
}

static void fh_pae_write(void *opaque, hwaddr off, uint64_t val,
                         unsigned size)
{
    FhPaeState *s = opaque;

    switch (off) {
    case R_IRQ_STATUS:
        s->status &= ~val;
        fh_pae_update_irq(s);
        return;
    case R_RESET_DONE:
    case R_TAE_BITS:
        return;
    }
    s->regs[off >> 2] = val;
    switch (off) {
    case R_IRQ_ENABLE:
        fh_pae_update_irq(s);
        break;
    case R_CTRL:
        if (val & CTRL_RESET) {
            timer_del(s->timer);
            fh_pae_collect(s, false);
            s->status = 0;
            s->hdr_bits = 0;
            s->win_size = 0;
            s->regs[R_RESET_DONE >> 2] = 1;
            fh_pae_update_irq(s);
        }
        break;
    case R_TAE_CMD:
        if (val == CMD_HDR_RESET) {
            s->hdr_bits = 0;
            memset(s->hdr, 0, sizeof(s->hdr));
        } else if (val >= 1 && val <= 63 && (val & 1)) {
            fh_pae_push_bits(s, fh_pae_r(s, R_TAE_FIFO), (val + 1) / 2);
        } else if (val == CMD_WINDOW) {
            s->win_at = fh_pae_r(s, R_TAE_WIN);
            s->win_size = MIN(fh_pae_r(s, R_TAE_WIN_SIZE), 1u << 24) * 16;
        } else if (val == CMD_START) {
            fh_pae_encode(s);
            s->win_size = 0;
            timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      ENCODE_NS);
        }
        break;
    }
}

static const MemoryRegionOps fh_pae_ops = {
    .read = fh_pae_read,
    .write = fh_pae_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void fh_pae_reset(DeviceState *dev)
{
    FhPaeState *s = FH_PAE(dev);
    int i;

    fh_pae_collect(s, false);
    memset(s->regs, 0, sizeof(s->regs));
    s->status = 0;
    s->hdr_bits = 0;
    s->win_size = 0;
    for (i = 0; i < CONTEXTS; i++) {
        g_free(s->ref[i].y);
        g_free(s->ref[i].uv);
    }
    memset(s->ref, 0, sizeof(s->ref));
    timer_del(s->timer);
    fh_pae_update_irq(s);
}

static void fh_pae_init(Object *obj)
{
    FhPaeState *s = FH_PAE(obj);

    memory_region_init_io(&s->iomem, obj, &fh_pae_ops, s, TYPE_FH_PAE,
                          FH_PAE_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, fh_pae_done, s);
}

static void fh_pae_realize(DeviceState *dev, Error **errp)
{
    FhPaeState *s = FH_PAE(dev);

    if (!memory_region_init_ram(&s->work, OBJECT(dev), "fh-pae.working",
                                FH_PAE_WORK_SIZE, errp)) {
        return;
    }
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->work);
    s->vmstate = qemu_add_vm_change_state_handler(fh_pae_vm_state, s);
}

/*
 * The references are not migrated: after a migration the next P picture
 * of a context is coded intra, which every decoder takes.
 */
static int fh_pae_post_load(void *opaque, int version_id)
{
    fh_pae_update_irq(opaque);
    return 0;
}

static const VMStateDescription vmstate_fh_pae = {
    .name = TYPE_FH_PAE,
    .version_id = 2,
    .minimum_version_id = 1,
    .post_load = fh_pae_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, FhPaeState, FH_PAE_SIZE / 4),
        VMSTATE_UINT32(status, FhPaeState),
        VMSTATE_UINT8_ARRAY(hdr, FhPaeState, HDR_MAX),
        VMSTATE_UINT32(hdr_bits, FhPaeState),
        VMSTATE_TIMER_PTR(timer, FhPaeState),
        VMSTATE_UINT32_V(win_at, FhPaeState, 2),
        VMSTATE_UINT32_V(win_size, FhPaeState, 2),
        VMSTATE_END_OF_LIST()
    },
};

static const Property fh_pae_props[] = {
    DEFINE_PROP_UINT32("dma-base", FhPaeState, dma_base, 0xA0000000),
};

static void fh_pae_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_props(dc, fh_pae_props);
    device_class_set_legacy_reset(dc, fh_pae_reset);
    dc->realize = fh_pae_realize;
    dc->vmsd = &vmstate_fh_pae;
}

static const TypeInfo fh_pae_info = {
    .name          = TYPE_FH_PAE,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(FhPaeState),
    .instance_init = fh_pae_init,
    .class_init    = fh_pae_class_init,
};

static void fh_pae_register_types(void)
{
    type_register_static(&fh_pae_info);
}

type_init(fh_pae_register_types)
