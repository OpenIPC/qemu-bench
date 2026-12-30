/*
 * Realtek RTS3903 cipher engine (0x18600000).
 *
 *   0x00-0x1c key, 0x20-0x2c IV, 0x30-0x3c the IV after a request, all
 *         big-endian words
 *   0x40 / 0x44  the input's table of { address, length } and its entries
 *   0x48 / 0x4c  the output's
 *   0x50  bit 0 start, bit 1 stop, bit 2 busy, bit 3 decrypt, 7:5 mode
 *         (ECB, CBC, CBC-CS1, CBC-CS2, CBC-CS3, CTR), 9:8 cipher (AES, DES,
 *         3DES), 11:10 AES key (128, 192, 256)
 *   0x54 / 0x58  interrupt enable; flags, write 1 to clear: bit 0 done
 *   0x5c  bit 0: the request went well
 *   0x60 / 0x64  blocks done; bytes to do
 *
 * AES is QEMU's own; DES and 3DES need its crypto backend (gnutls, nettle
 * or gcrypt) and fail the request without one.  Contract: the vendor
 * kernel's drivers/crypto/rlx_crypto.c, GPL.  It sets padding (bit 4) for
 * lengths that are not whole blocks in ECB and CBC, which is taken as zeros.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "crypto/aes.h"
#include "crypto/cipher.h"
#include "hw/irq.h"
#include "hw/sysbus.h"
#include "system/address-spaces.h"
#include "system/dma.h"

#define TYPE_RTS_CRYPTO "rts-crypto"
OBJECT_DECLARE_SIMPLE_TYPE(RtsCryptoState, RTS_CRYPTO)

#define CRYPTO_SIZE     0x1000
#define CRYPTO_REGS     0x70
#define R_KEY           0x00
#define R_IV_IN         0x20
#define R_IV_OUT        0x30
#define R_IN_TABLE      0x40
#define R_IN_NUM        0x44
#define R_OUT_TABLE     0x48
#define R_OUT_NUM       0x4c
#define R_CTL           0x50
#define   CTL_START     0x1
#define   CTL_STOP      0x2
#define   CTL_BUSY      0x4
#define   CTL_DECRYPT   0x8
#define R_INT_EN        0x54
#define R_INT_FLAG      0x58
#define   INT_DONE      0x1
#define R_STS           0x5c
#define R_BLOCKS        0x60
#define R_LENGTH        0x64

#define CRYPTO_MAX_LEN  (16 * MiB)
#define CRYPTO_MAX_ENTRIES 65536
#define CRYPTO_NS       (20 * SCALE_US)

enum { MODE_ECB, MODE_CBC, MODE_CS1, MODE_CS2, MODE_CS3, MODE_CTR };

struct RtsCryptoState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *timer;
    uint32_t regs[CRYPTO_REGS / 4];
};

typedef struct RtsCipher {
    AES_KEY ek, dk;
    QCryptoCipher *des;
    int bs;
} RtsCipher;

static void rts_crypto_update_irq(RtsCryptoState *s)
{
    qemu_set_irq(s->irq, s->regs[R_INT_FLAG / 4] & s->regs[R_INT_EN / 4]);
}

static void rts_cipher_block(RtsCipher *c, bool dec, const uint8_t *in,
                             uint8_t *out)
{
    if (c->des && dec) {
        qcrypto_cipher_decrypt(c->des, in, out, c->bs, NULL);
    } else if (c->des) {
        qcrypto_cipher_encrypt(c->des, in, out, c->bs, NULL);
    } else if (dec) {
        AES_decrypt(in, out, &c->dk);
    } else {
        AES_encrypt(in, out, &c->ek);
    }
}

static void rts_xor(uint8_t *d, const uint8_t *x, int n)
{
    while (n--) {
        d[n] ^= x[n];
    }
}

/* Whole blocks in place; @iv is left as the chaining value */
static void rts_crypto_cbc(RtsCipher *c, bool dec, uint8_t *iv, uint8_t *p,
                           size_t len)
{
    uint8_t t[16];

    for (; len; p += c->bs, len -= c->bs) {
        if (dec) {
            memcpy(t, p, c->bs);
            rts_cipher_block(c, true, t, p);
            rts_xor(p, iv, c->bs);
            memcpy(iv, t, c->bs);
        } else {
            rts_xor(p, iv, c->bs);
            memcpy(t, p, c->bs);
            rts_cipher_block(c, false, t, p);
            memcpy(iv, p, c->bs);
        }
    }
}

/*
 * NIST SP 800-38A's addendum.  CS1 keeps the shortened block before the
 * last full one, CS3 always swaps the two, CS2 only if one is short.
 */
static void rts_crypto_cts(RtsCipher *c, int mode, bool dec, uint8_t *iv,
                           uint8_t *p, size_t len)
{
    const int bs = c->bs;
    const int d = len % bs ?: bs;
    const bool swap = mode == MODE_CS3 || (mode == MODE_CS2 && d != bs);
    uint8_t part[16] = { 0 }, full[16], t[16];
    uint8_t *q = p + len - d - bs;

    if (len <= bs || (d == bs && !swap)) {
        rts_crypto_cbc(c, dec, iv, p, len - len % bs);
        return;
    }
    rts_crypto_cbc(c, dec, iv, p, q - p);
    if (!dec) {
        memcpy(t, q, bs);
        rts_xor(t, iv, bs);
        rts_cipher_block(c, false, t, part);        /* C(n-1), cut to d */
        memcpy(t, part, bs);
        rts_xor(t, q + bs, d);
        rts_cipher_block(c, false, t, full);
        memcpy(iv, full, bs);
        memcpy(swap ? q + bs : q, part, d);
        memcpy(swap ? q : q + d, full, bs);
        return;
    }
    memcpy(part, swap ? q + bs : q, d);
    memcpy(full, swap ? q : q + d, bs);
    rts_cipher_block(c, true, full, t);
    memcpy(part + d, t + d, bs - d);
    rts_xor(t, part, d);
    memcpy(q + bs, t, d);
    rts_cipher_block(c, true, part, q);
    rts_xor(q, iv, bs);
    memcpy(iv, full, bs);
}

static void rts_crypto_ctr(RtsCipher *c, uint8_t *iv, uint8_t *p, size_t len)
{
    uint8_t t[16];
    int i;

    while (len) {
        size_t n = MIN(len, c->bs);

        rts_cipher_block(c, false, iv, t);
        rts_xor(p, t, n);
        for (i = c->bs - 1; i >= 0; i--) {
            if (++iv[i]) {
                break;
            }
        }
        p += n;
        len -= n;
    }
}

/* @p to or from the buffers a table lists; false if they are too short */
static bool rts_crypto_copy(uint32_t table, uint32_t entries, uint8_t *p,
                            size_t len, bool to_guest)
{
    uint32_t e[2];
    size_t n;

    entries = MIN(entries, CRYPTO_MAX_ENTRIES);
    for (; len && entries; entries--, table += sizeof(e)) {
        if (dma_memory_read(&address_space_memory, table, e, sizeof(e),
                            MEMTXATTRS_UNSPECIFIED)) {
            return false;
        }
        n = MIN(len, le32_to_cpu(e[1]));
        if (dma_memory_rw(&address_space_memory, le32_to_cpu(e[0]), p, n,
                          to_guest ? DMA_DIRECTION_FROM_DEVICE :
                                     DMA_DIRECTION_TO_DEVICE,
                          MEMTXATTRS_UNSPECIFIED)) {
            return false;
        }
        p += n;
        len -= n;
    }
    return !len;
}

static bool rts_crypto_key(RtsCryptoState *s, RtsCipher *c)
{
    const uint32_t ctl = s->regs[R_CTL / 4];
    const int alg = extract32(ctl, 8, 2), bits = extract32(ctl, 10, 2);
    Error *err = NULL;
    uint8_t key[32];
    int i;

    for (i = 0; i < 8; i++) {
        stl_be_p(key + 4 * i, s->regs[R_KEY / 4 + i]);
    }
    if (alg == 0 && bits < 3) {
        c->bs = 16;
        AES_set_encrypt_key(key, 128 + 64 * bits, &c->ek);
        AES_set_decrypt_key(key, 128 + 64 * bits, &c->dk);
        return true;
    }
    if (alg == 0 || alg == 3) {
        qemu_log_mask(LOG_GUEST_ERROR, "rts-crypto: bad cipher in 0x%08x\n",
                      ctl);
        return false;
    }
    c->bs = 8;
    c->des = qcrypto_cipher_new(alg == 1 ? QCRYPTO_CIPHER_ALGO_DES :
                                           QCRYPTO_CIPHER_ALGO_3DES,
                                QCRYPTO_CIPHER_MODE_ECB, key,
                                alg == 1 ? 8 : 24, &err);
    if (!c->des) {
        qemu_log_mask(LOG_UNIMP, "rts-crypto: %s\n", error_get_pretty(err));
        error_free(err);
    }
    return c->des;
}

static bool rts_crypto_run(RtsCryptoState *s)
{
    const uint32_t ctl = s->regs[R_CTL / 4], len = s->regs[R_LENGTH / 4];
    const int mode = extract32(ctl, 5, 3);
    const bool dec = ctl & CTL_DECRYPT;
    g_autofree uint8_t *buf = NULL;
    RtsCipher c = { 0 };
    uint8_t iv[16];
    size_t whole, at;
    int i;

    if (!len || len > CRYPTO_MAX_LEN || mode > MODE_CTR) {
        qemu_log_mask(LOG_GUEST_ERROR, "rts-crypto: %u bytes, mode %d\n", len,
                      mode);
        return false;
    }
    if (!rts_crypto_key(s, &c)) {
        return false;
    }
    whole = mode <= MODE_CBC ? ROUND_UP(len, c.bs) : len;
    buf = g_malloc0(whole);
    for (i = 0; i < 4; i++) {
        stl_be_p(iv + 4 * i, s->regs[R_IV_IN / 4 + i]);
    }
    if (!rts_crypto_copy(s->regs[R_IN_TABLE / 4], s->regs[R_IN_NUM / 4], buf,
                         len, false)) {
        qcrypto_cipher_free(c.des);
        return false;
    }
    switch (mode) {
    case MODE_ECB:
        for (at = 0; at < whole; at += c.bs) {
            uint8_t t[16];

            memcpy(t, buf + at, c.bs);
            rts_cipher_block(&c, dec, t, buf + at);
        }
        break;
    case MODE_CBC:
        rts_crypto_cbc(&c, dec, iv, buf, whole);
        break;
    case MODE_CTR:
        rts_crypto_ctr(&c, iv, buf, len);
        break;
    default:
        rts_crypto_cts(&c, mode, dec, iv, buf, len);
        break;
    }
    qcrypto_cipher_free(c.des);
    for (i = 0; i < 4; i++) {
        s->regs[R_IV_OUT / 4 + i] = ldl_be_p(iv + 4 * i);
    }
    s->regs[R_BLOCKS / 4] = DIV_ROUND_UP(len, c.bs);
    /* the padding goes out where the table has room for it */
    return rts_crypto_copy(s->regs[R_OUT_TABLE / 4], s->regs[R_OUT_NUM / 4],
                           buf, whole, true) ||
           (whole != len && rts_crypto_copy(s->regs[R_OUT_TABLE / 4],
                                            s->regs[R_OUT_NUM / 4], buf, len,
                                            true));
}

static void rts_crypto_done(void *opaque)
{
    RtsCryptoState *s = opaque;

    s->regs[R_STS / 4] = rts_crypto_run(s);
    s->regs[R_CTL / 4] &= ~(CTL_START | CTL_BUSY);
    s->regs[R_INT_FLAG / 4] |= INT_DONE;
    rts_crypto_update_irq(s);
}

static uint64_t rts_crypto_read(void *opaque, hwaddr off, unsigned size)
{
    RtsCryptoState *s = opaque;

    return off < CRYPTO_REGS ? s->regs[off / 4] : 0;
}

static void rts_crypto_write(void *opaque, hwaddr off, uint64_t val,
                             unsigned size)
{
    RtsCryptoState *s = opaque;
    uint32_t *ctl = &s->regs[R_CTL / 4];

    if (off >= CRYPTO_REGS) {
        return;
    }
    switch (off) {
    case R_CTL:
        *ctl = (val & ~(CTL_START | CTL_STOP | CTL_BUSY)) | (*ctl & CTL_BUSY);
        if (val & CTL_STOP) {
            timer_del(s->timer);
            *ctl &= ~CTL_BUSY;
        } else if ((val & CTL_START) && !(*ctl & CTL_BUSY)) {
            *ctl |= CTL_BUSY;
            s->regs[R_STS / 4] = 0;
            timer_mod(s->timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + CRYPTO_NS);
        }
        return;
    case R_IV_OUT ... R_IV_OUT + 15:
    case R_STS:
    case R_BLOCKS:
        return;
    case R_INT_FLAG:
        s->regs[off / 4] &= ~val;
        break;
    default:
        s->regs[off / 4] = val;
        break;
    }
    rts_crypto_update_irq(s);
}

static const MemoryRegionOps rts_crypto_ops = {
    .read = rts_crypto_read,
    .write = rts_crypto_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void rts_crypto_reset(DeviceState *dev)
{
    RtsCryptoState *s = RTS_CRYPTO(dev);

    timer_del(s->timer);
    memset(s->regs, 0, sizeof(s->regs));
    rts_crypto_update_irq(s);
}

static void rts_crypto_init(Object *obj)
{
    RtsCryptoState *s = RTS_CRYPTO(obj);

    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, rts_crypto_done, s);
    memory_region_init_io(&s->iomem, obj, &rts_crypto_ops, s, TYPE_RTS_CRYPTO,
                          CRYPTO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static void rts_crypto_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Realtek RTS3903 cipher engine";
    device_class_set_legacy_reset(dc, rts_crypto_reset);
}

static const TypeInfo rts_crypto_info = {
    .name = TYPE_RTS_CRYPTO,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RtsCryptoState),
    .instance_init = rts_crypto_init,
    .class_init = rts_crypto_class_init,
};

static void rts_crypto_register(void)
{
    type_register_static(&rts_crypto_info);
}

type_init(rts_crypto_register)
