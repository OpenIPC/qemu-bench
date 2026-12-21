/*
 * Goke GK710xS crypto block (AHB 0x90005000): DES / AES behind the kernel's
 * hw_crypto.ko (gk_crypto_loadkey, gk_crypto_ProcessData).  media.ko
 * decrypts the DSP firmware with it, eight bytes at a time, and spins on a
 * done word after each block: +0x18 in DES mode, +0x88 in AES mode.
 *
 * The cipher is not computed.  What the ARM loads into the DSP is never
 * run here (gk-dsp.c stands in for the firmware), so the output registers
 * give back what was written to them and the done words read 1: enough
 * for the load to finish instead of spinning for ever.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/sysbus.h"
#include "qemu/module.h"

#define TYPE_GK_CRYPTO "gk-crypto"
OBJECT_DECLARE_SIMPLE_TYPE(GkCryptoState, GK_CRYPTO)

#define GK_CRYPTO_SIZE  0x1000
#define REG_DES_DONE    0x18
#define REG_AES_DONE    0x88

struct GkCryptoState {
    SysBusDevice parent_obj;
    MemoryRegion mmio;
    uint32_t regs[GK_CRYPTO_SIZE / 4];
};

static uint64_t gk_crypto_read(void *opaque, hwaddr off, unsigned size)
{
    GkCryptoState *s = opaque;

    if (off == REG_DES_DONE || off == REG_AES_DONE) {
        return 1;
    }
    return s->regs[off / 4];
}

static void gk_crypto_write(void *opaque, hwaddr off, uint64_t val,
                            unsigned size)
{
    GkCryptoState *s = opaque;

    s->regs[off / 4] = val;
}

static const MemoryRegionOps gk_crypto_ops = {
    .read = gk_crypto_read,
    .write = gk_crypto_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    /* the HAL's byte and halfword accessors, as on every block */
    .valid.min_access_size = 1,
    .valid.max_access_size = 8,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static void gk_crypto_reset(DeviceState *dev)
{
    GkCryptoState *s = GK_CRYPTO(dev);

    memset(s->regs, 0, sizeof(s->regs));
}

static void gk_crypto_init(Object *obj)
{
    GkCryptoState *s = GK_CRYPTO(obj);

    memory_region_init_io(&s->mmio, obj, &gk_crypto_ops, s, TYPE_GK_CRYPTO,
                          GK_CRYPTO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
}

static void gk_crypto_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, gk_crypto_reset);
    dc->desc = "Goke GK710xS crypto block (done flags only)";
}

static const TypeInfo gk_crypto_info = {
    .name          = TYPE_GK_CRYPTO,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(GkCryptoState),
    .instance_init = gk_crypto_init,
    .class_init    = gk_crypto_class_init,
};

static void gk_crypto_register_types(void)
{
    type_register_static(&gk_crypto_info);
}

type_init(gk_crypto_register_types)
