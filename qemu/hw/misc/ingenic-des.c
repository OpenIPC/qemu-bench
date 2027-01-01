/*
 * Ingenic DES: the DES / triple-DES engine at 0x10061000 (T31, T40, T41),
 * as the SDKs' sample_des (jz-des.c) drives it:
 *
 *   0x00 DESCR1  bit 0 work; setting it empties the FIFOs and loads the
 *                CBC chain from the IV
 *   0x04 DESCR2  bit 4 little endian, 3 decrypt, 2 CBC (else ECB), 1
 *                triple DES (else single), 0 DMA
 *   0x08 DESSR   bit 0 the output FIFO is empty
 *   0x10..0x24   DESK1L/R .. DESK3L/R: the keys, L the high word
 *   0x28 DESIVL  0x2C DESIVR: the CBC initial vector
 *   0x30 DESDIN  input, a 32-bit word per write
 *   0x34 DESDOUT output, a 32-bit word per read
 *
 * Every second word written to DESDIN while working completes a 64-bit
 * block (L, then R), which is ciphered at once into the output FIFO (16
 * words).  The driver feeds short buffers word by word, polling DESSR
 * before each DESDOUT read, and longer ones (32 bytes and up) through
 * the PDMA: "drq-tx" (request type 0x2E) is high while working with DMA
 * set and the output FIFO has room for a block, "drq-rx" (0x2F) while
 * it holds a word.  Triple DES is encrypt-decrypt-encrypt with K1, K2,
 * K3.
 *
 * The byte order is the one the driver's round trip needs and nothing
 * pins down further: keys and IV are taken as written (L the high 32
 * bits of the 64), data words as written with bit 4 clear and byte-
 * swapped with it set -- so that a buffer's bytes, little-endian words
 * in memory, form the block in memory order.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "qemu/bswap.h"
#include "hw/irq.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include "soft-des.h"

#define TYPE_INGENIC_DES "ingenic-des"
OBJECT_DECLARE_SIMPLE_TYPE(IngenicDesState, INGENIC_DES)

#define R_CR1           0x00
#define R_CR2           0x04
#define R_SR            0x08
#define R_K1L           0x10
#define R_IVL           0x28
#define R_IVR           0x2C
#define R_DIN           0x30
#define R_DOUT          0x34
#define DES_REGS        0x38

#define CR1_WORK        (1u << 0)
#define CR2_LE          (1u << 4)
#define CR2_DEC         (1u << 3)
#define CR2_CBC         (1u << 2)
#define CR2_TDES        (1u << 1)
#define CR2_DMA         (1u << 0)

#define OUT_DEPTH       16

struct IngenicDesState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq drq_tx, drq_rx;

    uint32_t regs[DES_REGS / 4];
    uint32_t in[2], nin;
    uint32_t out[OUT_DEPTH], out_head, out_count;
    uint64_t chain;
};

/* ---- the engine ----------------------------------------------------------- */

static uint64_t des_key(IngenicDesState *s, int n)
{
    return ((uint64_t)s->regs[(R_K1L + 8 * n) / 4] << 32) |
           s->regs[(R_K1L + 8 * n + 4) / 4];
}

static uint64_t des_cipher(IngenicDesState *s, uint64_t b, bool dec)
{
    if (!(s->regs[R_CR2 / 4] & CR2_TDES)) {
        return des_one(b, des_key(s, 0), dec);
    }
    if (!dec) {
        b = des_one(b, des_key(s, 0), false);
        b = des_one(b, des_key(s, 1), true);
        return des_one(b, des_key(s, 2), false);
    }
    b = des_one(b, des_key(s, 2), true);
    b = des_one(b, des_key(s, 1), false);
    return des_one(b, des_key(s, 0), true);
}

static uint32_t des_order(IngenicDesState *s, uint32_t w)
{
    return (s->regs[R_CR2 / 4] & CR2_LE) ? bswap32(w) : w;
}

static void des_push(IngenicDesState *s, uint32_t w)
{
    if (s->out_count < OUT_DEPTH) {
        s->out[(s->out_head + s->out_count++) % OUT_DEPTH] = w;
    }
}

static void des_block(IngenicDesState *s)
{
    uint32_t cr2 = s->regs[R_CR2 / 4];
    bool dec = cr2 & CR2_DEC, cbc = cr2 & CR2_CBC;
    uint64_t b = ((uint64_t)des_order(s, s->in[0]) << 32) |
                 des_order(s, s->in[1]);
    uint64_t o;

    if (!dec) {
        o = des_cipher(s, cbc ? b ^ s->chain : b, false);
        s->chain = o;
    } else {
        o = des_cipher(s, b, true) ^ (cbc ? s->chain : 0);
        s->chain = b;
    }
    des_push(s, des_order(s, o >> 32));
    des_push(s, des_order(s, o));
}

static void des_update(IngenicDesState *s)
{
    bool dma = (s->regs[R_CR2 / 4] & CR2_DMA) &&
               (s->regs[R_CR1 / 4] & CR1_WORK);

    qemu_set_irq(s->drq_tx, dma && s->out_count <= OUT_DEPTH - 2);
    qemu_set_irq(s->drq_rx, dma && s->out_count);
}

static uint64_t ingenic_des_read(void *opaque, hwaddr off, unsigned size)
{
    IngenicDesState *s = opaque;
    uint32_t v;

    switch (off) {
    case R_SR:
        return !s->out_count;
    case R_DOUT:
        if (!s->out_count) {
            return 0;
        }
        v = s->out[s->out_head];
        s->out_head = (s->out_head + 1) % OUT_DEPTH;
        s->out_count--;
        des_update(s);
        return v;
    case R_DIN:
        return 0;
    }
    return off < DES_REGS ? s->regs[off / 4] : 0;
}

static void ingenic_des_write(void *opaque, hwaddr off, uint64_t val,
                              unsigned size)
{
    IngenicDesState *s = opaque;

    switch (off) {
    case R_CR1:
        if ((val & CR1_WORK) && !(s->regs[R_CR1 / 4] & CR1_WORK)) {
            s->nin = 0;                 /* the FIFOs empty, the chain loads */
            s->out_count = 0;
            s->out_head = 0;
            s->chain = ((uint64_t)s->regs[R_IVL / 4] << 32) |
                       s->regs[R_IVR / 4];
        }
        s->regs[R_CR1 / 4] = val;
        break;
    case R_DIN:
        if (!(s->regs[R_CR1 / 4] & CR1_WORK)) {
            break;
        }
        s->in[s->nin++] = val;
        if (s->nin == 2) {
            s->nin = 0;
            des_block(s);
        }
        break;
    case R_SR:
    case R_DOUT:
        break;
    default:
        if (off < DES_REGS) {
            s->regs[off / 4] = val;
        }
        break;
    }
    des_update(s);
}

static const MemoryRegionOps ingenic_des_ops = {
    .read = ingenic_des_read,
    .write = ingenic_des_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static void ingenic_des_reset(DeviceState *dev)
{
    IngenicDesState *s = INGENIC_DES(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->nin = s->out_head = s->out_count = 0;
    s->chain = 0;
    des_update(s);
}

static void ingenic_des_init(Object *obj)
{
    IngenicDesState *s = INGENIC_DES(obj);

    memory_region_init_io(&s->iomem, obj, &ingenic_des_ops, s,
                          TYPE_INGENIC_DES, 0x1000);
    /* the PDMA moves words from within a DESDIN / DESDOUT access */
    s->iomem.disable_reentrancy_guard = true;
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    qdev_init_gpio_out_named(DEVICE(obj), &s->drq_tx, "drq-tx", 1);
    qdev_init_gpio_out_named(DEVICE(obj), &s->drq_rx, "drq-rx", 1);
}

static const VMStateDescription vmstate_ingenic_des = {
    .name = TYPE_INGENIC_DES,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, IngenicDesState, DES_REGS / 4),
        VMSTATE_UINT32_ARRAY(in, IngenicDesState, 2),
        VMSTATE_UINT32(nin, IngenicDesState),
        VMSTATE_UINT32_ARRAY(out, IngenicDesState, OUT_DEPTH),
        VMSTATE_UINT32(out_head, IngenicDesState),
        VMSTATE_UINT32(out_count, IngenicDesState),
        VMSTATE_UINT64(chain, IngenicDesState),
        VMSTATE_END_OF_LIST()
    }
};

static void ingenic_des_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, ingenic_des_reset);
    dc->vmsd = &vmstate_ingenic_des;
}

static const TypeInfo ingenic_des_info = {
    .name = TYPE_INGENIC_DES,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(IngenicDesState),
    .instance_init = ingenic_des_init,
    .class_init = ingenic_des_class_init,
};

static void ingenic_des_register_types(void)
{
    type_register_static(&ingenic_des_info);
}

type_init(ingenic_des_register_types)
