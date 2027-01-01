/*
 * Goke GK710xS crypto block (AHB 0x90005000): DES / AES behind the kernel's
 * hw_crypto.ko (gk_crypto_loadkey, gk_crypto_ProcessData).  media.ko
 * decrypts the DSP firmware with it, eight bytes at a time, and spins on a
 * done word after each block: +0x18 in DES mode, +0x88 in AES mode.
 *
 * DES is computed (ECB, a block when its second input word is written), so
 * what the ARM inflates into DSP memory is the firmware, and gk-dsp can tell
 * whether it arrived.  A register pair holds a block or key as two
 * little-endian words, the first at the higher address.  Opcode 1 decrypts;
 * that 0 encrypts is assumed, nothing does it.  Nothing uses AES either: it
 * is always done, and its output is not computed.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/sysbus.h"
#include "crypto/cipher.h"
#include "qapi/error.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/module.h"

#define TYPE_GK_CRYPTO "gk-crypto"
OBJECT_DECLARE_SIMPLE_TYPE(GkCryptoState, GK_CRYPTO)

#define GK_CRYPTO_SIZE  0x1000
#define REG_DES_OPCODE  0x04
#define REG_DES_KEY1    0x08
#define REG_DES_KEY0    0x0C
#define REG_DES_IN1     0x10
#define REG_DES_IN0     0x14
#define REG_DES_DONE    0x18
#define REG_DES_OUT1    0x1C
#define REG_DES_OUT0    0x20
#define REG_AES_IN      0x84
#define REG_AES_DONE    0x88

struct GkCryptoState {
    SysBusDevice parent_obj;
    MemoryRegion mmio;
    uint32_t regs[GK_CRYPTO_SIZE / 4];
    QCryptoCipher *des;                 /* NULL: the key has changed */
};

static void gk_crypto_des(GkCryptoState *s)
{
    uint8_t key[8], in[8], out[8] = { 0 };
    Error *err = NULL;

    if (!s->des) {
        stl_le_p(key, s->regs[REG_DES_KEY0 / 4]);
        stl_le_p(key + 4, s->regs[REG_DES_KEY1 / 4]);
        s->des = qcrypto_cipher_new(QCRYPTO_CIPHER_ALGO_DES,
                                    QCRYPTO_CIPHER_MODE_ECB, key, sizeof(key),
                                    &err);
        if (!s->des) {
            qemu_log_mask(LOG_UNIMP, "gk-crypto: %s\n", error_get_pretty(err));
            error_free(err);
            return;
        }
    }
    stl_le_p(in, s->regs[REG_DES_IN0 / 4]);
    stl_le_p(in + 4, s->regs[REG_DES_IN1 / 4]);
    if (s->regs[REG_DES_OPCODE / 4] & 1) {
        qcrypto_cipher_decrypt(s->des, in, out, sizeof(in), NULL);
    } else {
        qcrypto_cipher_encrypt(s->des, in, out, sizeof(in), NULL);
    }
    s->regs[REG_DES_OUT0 / 4] = ldl_le_p(out);
    s->regs[REG_DES_OUT1 / 4] = ldl_le_p(out + 4);
}

static void gk_crypto_forget_key(GkCryptoState *s)
{
    g_clear_pointer(&s->des, qcrypto_cipher_free);
}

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
    switch (off) {
    case REG_DES_KEY0:
    case REG_DES_KEY1:
        gk_crypto_forget_key(s);
        break;
    case REG_DES_IN1:
        gk_crypto_des(s);
        break;
    case REG_AES_IN:
        qemu_log_mask(LOG_UNIMP, "gk-crypto: AES is not computed\n");
        break;
    }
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
    gk_crypto_forget_key(s);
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
    dc->desc = "Goke GK710xS crypto block (DES)";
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
