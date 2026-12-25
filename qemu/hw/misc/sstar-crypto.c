/*
 * SigmaStar / MStar SHA and RSA engines (RIU bank 0x1122, 0x1F224400).
 *
 * One bank holds three engines (the vendor boot/drivers/mstar/aesdma/hal/
 * halAESDMA.c: SHARNG_BASE_ADDR, RSA_BASE_ADDR and AESDMA_BASE_ADDR are
 * all 0x112200):
 *
 *   SHA   0x08 control: bit 0 fire, bit 6 clear, bit 7 reset, bit 9
 *         SHA-256 (else SHA-1), bit 11 no scatter-gather.  0x0A/0x0B the
 *         message's MIU address, 0x0C/0x0D its length in bytes, 0x0F
 *         status (bit 0 ready).  0x10-0x1F the digest, byte-reversed:
 *         the driver reads the 16 words out and reverses all 32 bytes.
 *   RSA   a RAM of 32-bit words behind an indirect port: 0x22 the word
 *         address (exponent E at 0x00, modulus N at 0x40, base A at 0x80,
 *         result Z at 0xC0), 0x23/0x24 a word's low and high halves to
 *         write, 0x25/0x26 to read, 0x21 its control (bit 1 write, bit 2
 *         address auto-increment).  Numbers are little-endian in words:
 *         word 0 is the least significant.  0x28 control (bit 0 reset,
 *         bit 1 hardware key, bit 2 public key, [13:8] the key length in
 *         words less one), 0x27 bit 0 starts Z = A^E mod N, 0x29 status
 *         (bit 0 busy, bit 1 done, bit 3 reset done).
 *         SHA control bit 14 (manual) hashes whole blocks without the
 *         padding, bit 13 starts from the state in 0x10-0x1F instead of
 *         the standard's; 0x2E/0x2F count the words hashed.
 *   AES   0x50 control: bit 0 start, bit 7 reset, bit 8 write the result.
 *         0x51 bit 8 enable, bit 9 decrypt, bit 12 CTR, bit 13 CBC (else
 *         ECB).  MIU addresses with bits 35:32 in 0x5A / 0x5B: source
 *         0x52/0x53, result 0x56/0x57 to its last byte 0x58/0x59; length
 *         0x54/0x55.  Key 0x60-0x67 and IV 0x68-0x6F, last byte first;
 *         0x77 bit 11 turns the key registers to the key's second half,
 *         [13:12] are its length.  0x79 picks a key from OTP, which reads
 *         as zeros here.  0x7F bit 0 done, 0x5E bit 7 its interrupt.
 *         0x79 bit 15 resets the engine, which then shows reset done in
 *         0x7F bit 4 (Ifliegen's hal_aesdma.c waits for it at probe).
 *   RNG   0x02 a random word, 0x03 bit 0 ready; writing that bit holds the
 *         generator in reset ("rng": the Ifado's halAESDMA.c).
 *
 * The Ifado (SSC375) boot chain checks its images with SHA-256 and a
 * 2048-bit public key through these (Dahua's DHBoot, MDrv_SHA_Run and
 * MDrv_RSA_Run); both complete at once.  The hardware key, in OTP, is
 * not modelled.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "qemu/bswap.h"
#include "qemu/guest-random.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "crypto/aes.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "hw/misc/sstar-riu.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include "qom/object.h"

#define TYPE_SSTAR_CRYPTO "sstar-crypto"
OBJECT_DECLARE_SIMPLE_TYPE(SstarCryptoState, SSTAR_CRYPTO)

#define RNG_DATA            0x02
#define RNG_STATUS          0x03
#define SHA_CTRL            0x08
#define SHA_ADDR_L          0x0A
#define SHA_ADDR_H          0x0B
#define SHA_LEN_L           0x0C
#define SHA_LEN_H           0x0D
#define SHA_STATUS          0x0F
#define SHA_OUT             0x10        /* 16 words */

#define SHA_WORDS_L         0x2E
#define SHA_WORDS_H         0x2F

#define RNG_STATUS_READY    (1u << 0)
#define SHA_CTRL_FIRE       (1u << 0)
#define SHA_CTRL_RST        (1u << 7)
#define SHA_CTRL_SHA256     (1u << 9)
#define SHA_CTRL_INIT_HASH  (1u << 13)
#define SHA_CTRL_MANUAL     (1u << 14)
#define SHA_LEN_MAX         (256 * MiB)    /* the largest DRAM */
#define SHA_STATUS_READY    (1u << 0)

#define RSA_IND32_START     0x20
#define RSA_IND32_CTRL      0x21
#define RSA_IND32_ADDR      0x22
#define RSA_IND32_WDATA_L   0x23
#define RSA_IND32_WDATA_H   0x24
#define RSA_IND32_RDATA_L   0x25
#define RSA_IND32_RDATA_H   0x26
#define RSA_EXP             0x27
#define RSA_CTRL            0x28
#define RSA_STATUS          0x29
#define AES_FILE            0x50
#define AES_MODE            0x51
#define AES_SRC             0x52
#define AES_LEN             0x54
#define AES_DST             0x56
#define AES_SRC_HI          0x5A
#define AES_DST_HI          0x5B
#define AES_INT             0x5E
#define AES_KEY_LAST        0x60
#define AES_IV_LAST         0x68
#define AES_KEY_CTRL        0x77
#define AES_CTRL            0x79
#define AES_STATUS          0x7F

#define AES_CTRL_SW_RST     (1u << 15)
#define AES_CTRL_OTP_KEY    0x04E0
#define AES_FILE_START      (1u << 0)
#define AES_FILE_RST        (1u << 7)
#define AES_FILE_OUT        (1u << 8)
#define AES_MODE_EN         (1u << 8)
#define AES_MODE_DECRYPT    (1u << 9)
#define AES_MODE_CTR        (1u << 12)
#define AES_MODE_CBC        (1u << 13)
#define AES_INT_EN          (1u << 7)
#define AES_KEY_CTRL_HIGH   (1u << 11)
#define AES_STATUS_DONE     (1u << 0)
#define AES_NS_PER_BLOCK    40
#define AES_STATUS_RST_DONE (1u << 4)

#define RSA_IND32_WRITE     (1u << 1)
#define RSA_IND32_AUTO_INC  (1u << 2)
#define RSA_EXP_START       (1u << 0)
#define RSA_CTRL_RST        (1u << 0)
#define RSA_CTRL_HW_KEY     (1u << 1)
#define RSA_STATUS_DONE     (1u << 1)
#define RSA_STATUS_RST_DONE (1u << 3)   /* Ifliegen hal_akcipher_reset */

#define RSA_RAM_WORDS       0x100
#define RSA_E               0x00
#define RSA_N               0x40
#define RSA_A               0x80
#define RSA_Z               0xC0
#define RSA_WORDS           64          /* 2048 bits */

#define SS_DRAM_BASE        0x20000000

struct SstarCryptoState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer aes_done;
    bool rng;
    uint16_t regs[0x80];
    uint32_t ram[RSA_RAM_WORDS];
    /* the halves of the current word moved so far: bit 0 low, bit 1 high */
    uint8_t wr_halves;
    uint8_t rd_halves;
    uint8_t aes_key_high[16];
};

/* Montgomery arithmetic on n-word little-endian numbers (as nvt-rsa.c) */

/* a >= b ? */
static bool bn_ge(const uint32_t *a, const uint32_t *b, int n)
{
    int i;

    for (i = n - 1; i >= 0; i--) {
        if (a[i] != b[i]) {
            return a[i] > b[i];
        }
    }
    return true;
}

/* a -= b, returning the borrow */
static uint32_t bn_sub(uint32_t *a, const uint32_t *b, int n)
{
    uint64_t borrow = 0;
    int i;

    for (i = 0; i < n; i++) {
        uint64_t d = (uint64_t)a[i] - b[i] - borrow;

        a[i] = d;
        borrow = (d >> 32) & 1;
    }
    return borrow;
}

/* r = a * b * 2^(-32n) mod m (CIOS); r < m when a * b < m * 2^(32n) */
static void bn_mont_mul(uint32_t *r, const uint32_t *a, const uint32_t *b,
                        const uint32_t *m, uint32_t m0inv, int n)
{
    uint32_t t[RSA_WORDS + 2] = { 0 };
    uint64_t c;
    uint32_t q;
    int i, j;

    for (i = 0; i < n; i++) {
        c = 0;
        for (j = 0; j < n; j++) {
            c += t[j] + (uint64_t)a[j] * b[i];
            t[j] = c;
            c >>= 32;
        }
        c += t[n];
        t[n] = c;
        t[n + 1] = c >> 32;

        q = t[0] * m0inv;
        c = (t[0] + (uint64_t)q * m[0]) >> 32;
        for (j = 1; j < n; j++) {
            c += t[j] + (uint64_t)q * m[j];
            t[j - 1] = c;
            c >>= 32;
        }
        c += t[n];
        t[n - 1] = c;
        t[n] = t[n + 1] + (c >> 32);
    }
    if (t[n] || bn_ge(t, m, n)) {
        bn_sub(t, m, n);
    }
    memcpy(r, t, n * sizeof(uint32_t));
}

/* r = b ^ e mod m, m odd */
static void bn_mod_exp(uint32_t *r, const uint32_t *b, const uint32_t *e,
                       const uint32_t *m, int n)
{
    uint32_t r2[RSA_WORDS] = { 0 }, x[RSA_WORDS], acc[RSA_WORDS];
    uint32_t one[RSA_WORDS] = { 1 }, m0inv = 1, top;
    int i, bits;

    /* -m^-1 mod 2^32, by Newton's iteration */
    for (i = 0; i < 5; i++) {
        m0inv *= 2 - m[0] * m0inv;
    }
    m0inv = -m0inv;

    /* R^2 mod m, R = 2^(32n): double 1 up 64n times */
    r2[0] = 1;
    for (i = 0; i < 64 * n; i++) {
        top = r2[n - 1] >> 31;
        for (bits = n - 1; bits > 0; bits--) {
            r2[bits] = (r2[bits] << 1) | (r2[bits - 1] >> 31);
        }
        r2[0] <<= 1;
        if (top || bn_ge(r2, m, n)) {
            bn_sub(r2, m, n);
        }
    }

    bn_mont_mul(x, b, r2, m, m0inv, n);         /* b R mod m */
    bn_mont_mul(acc, one, r2, m, m0inv, n);     /* R mod m */
    for (i = 32 * n - 1; i >= 0; i--) {
        bn_mont_mul(acc, acc, acc, m, m0inv, n);
        if ((e[i / 32] >> (i % 32)) & 1) {
            bn_mont_mul(acc, acc, x, m, m0inv, n);
        }
    }
    bn_mont_mul(r, acc, one, m, m0inv, n);
}

/* ---- SHA ------------------------------------------------------------ */

static void sha1_block(uint32_t *h, const uint8_t *p)
{
    uint32_t w[80], a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f, k, t;
    int i;

    for (i = 0; i < 80; i++) {
        w[i] = i < 16 ? ldl_be_p(p + 4 * i)
                      : rol32(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
        if (i < 20) {
            f = (b & c) | (~b & d);
            k = 0x5A827999;
        } else if (i < 40) {
            f = b ^ c ^ d;
            k = 0x6ED9EBA1;
        } else if (i < 60) {
            f = (b & c) | (b & d) | (c & d);
            k = 0x8F1BBCDC;
        } else {
            f = b ^ c ^ d;
            k = 0xCA62C1D6;
        }
        t = rol32(a, 5) + f + e + k + w[i];
        e = d;
        d = c;
        c = rol32(b, 30);
        b = a;
        a = t;
    }
    h[0] += a;
    h[1] += b;
    h[2] += c;
    h[3] += d;
    h[4] += e;
}

static void sha256_block(uint32_t *h, const uint8_t *p)
{
    static const uint32_t k[64] = {
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1,
        0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3,
        0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786,
        0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
        0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147,
        0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13,
        0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b,
        0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
        0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a,
        0x5b9cca4f, 0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208,
        0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
    };
    uint32_t w[64], v[8], t1, t2;
    int i;

    memcpy(v, h, sizeof(v));
    for (i = 0; i < 64; i++) {
        if (i < 16) {
            w[i] = ldl_be_p(p + 4 * i);
        } else {
            t1 = w[i - 15];
            t2 = w[i - 2];
            w[i] = w[i - 16] + w[i - 7] +
                   (ror32(t1, 7) ^ ror32(t1, 18) ^ (t1 >> 3)) +
                   (ror32(t2, 17) ^ ror32(t2, 19) ^ (t2 >> 10));
        }
        t1 = v[7] + (ror32(v[4], 6) ^ ror32(v[4], 11) ^ ror32(v[4], 25)) +
             ((v[4] & v[5]) ^ (~v[4] & v[6])) + k[i] + w[i];
        t2 = (ror32(v[0], 2) ^ ror32(v[0], 13) ^ ror32(v[0], 22)) +
             ((v[0] & v[1]) ^ (v[0] & v[2]) ^ (v[1] & v[2]));
        memmove(v + 1, v, 7 * sizeof(v[0]));
        v[4] += t1;
        v[0] = t1 + t2;
    }
    for (i = 0; i < 8; i++) {
        h[i] += v[i];
    }
}

static void sstar_sha_run(SstarCryptoState *s)
{
    static const uint32_t init1[8] = {
        0x67452301, 0xefcdab89, 0x98badcfe, 0x10325476, 0xc3d2e1f0,
    };
    static const uint32_t init256[8] = {
        0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
        0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19,
    };
    uint32_t addr = s->regs[SHA_ADDR_L] | (s->regs[SHA_ADDR_H] << 16);
    uint32_t len = s->regs[SHA_LEN_L] | (s->regs[SHA_LEN_H] << 16);
    uint32_t words = s->regs[SHA_WORDS_L] | (s->regs[SHA_WORDS_H] << 16);
    bool sha256 = s->regs[SHA_CTRL] & SHA_CTRL_SHA256;
    bool manual = s->regs[SHA_CTRL] & SHA_CTRL_MANUAL;
    void (*block)(uint32_t *, const uint8_t *) = sha256 ? sha256_block
                                                        : sha1_block;
    g_autofree uint8_t *buf = NULL;
    uint32_t h[8], off, total;
    int i;

    if (s->regs[SHA_CTRL] & SHA_CTRL_INIT_HASH) {
        for (i = 0; i < 8; i++) {
            h[i] = s->regs[SHA_OUT + 14 - 2 * i] |
                   (s->regs[SHA_OUT + 15 - 2 * i] << 16);
        }
    } else {
        memcpy(h, sha256 ? init256 : init1, sizeof(h));
        words = 0;
    }
    /* An MIU address (the driver masks the CPU address's top nibble) */
    if (addr < SS_DRAM_BASE) {
        addr += SS_DRAM_BASE;
    }
    /*
     * A source beyond DRAM, or one that does not read, gives a zero
     * digest (which no signature matches) rather than one of whatever
     * the buffer held.
     */
    if (len > SHA_LEN_MAX) {
        qemu_log_mask(LOG_GUEST_ERROR, "sstar-crypto: SHA length %u\n", len);
        memset(h, 0, sizeof(h));
        goto done;
    }
    total = manual ? len & ~63 : ROUND_UP(len + 9, 64);
    buf = g_malloc0(MAX(total, len) + 1);
    if (dma_memory_read(&address_space_memory, addr, buf, len,
                        MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
        qemu_log_mask(LOG_GUEST_ERROR, "sstar-crypto: SHA source 0x%08x+%u "
                      "unreadable\n", addr, len);
        memset(h, 0, sizeof(h));
        goto done;
    }
    if (!manual) {
        buf[len] = 0x80;
        stq_be_p(buf + total - 8, ((uint64_t)words * 4 + len) * 8);
    }
    for (off = 0; off < total; off += 64) {
        block(h, buf + off);
    }
    words += len / 4;
done:
    /* the last word first, as the driver reverses the 32 bytes it reads */
    for (i = 0; i < 8; i++) {
        s->regs[SHA_OUT + 14 - 2 * i] = h[i];
        s->regs[SHA_OUT + 15 - 2 * i] = h[i] >> 16;
    }
    s->regs[SHA_WORDS_L] = words;
    s->regs[SHA_WORDS_H] = words >> 16;
    s->regs[SHA_STATUS] |= SHA_STATUS_READY;
}

/* ---- AES ------------------------------------------------------------ */

static void sstar_aes_irq(SstarCryptoState *s)
{
    qemu_set_irq(s->irq, (s->regs[AES_STATUS] & AES_STATUS_DONE) &&
                         (s->regs[AES_INT] & AES_INT_EN));
}

static void sstar_aes_bytes(const uint16_t *last, uint8_t *out)
{
    int i;

    for (i = 0; i < 8; i++) {
        stw_be_p(out + 2 * i, last[7 - i]);
    }
}

static uint64_t sstar_aes_addr(SstarCryptoState *s, int lo, int hi)
{
    return s->regs[lo] | ((uint32_t)s->regs[lo + 1] << 16) |
           ((uint64_t)(s->regs[hi] & 0xF) << 32);
}

static void sstar_aes_finish(void *opaque)
{
    SstarCryptoState *s = opaque;
    uint32_t len = s->regs[AES_LEN] | (s->regs[AES_LEN + 1] << 16);
    uint64_t src = sstar_aes_addr(s, AES_SRC, AES_SRC_HI);
    uint64_t dst = sstar_aes_addr(s, AES_DST, AES_DST_HI);
    uint16_t mode = s->regs[AES_MODE];
    bool decrypt = mode & AES_MODE_DECRYPT;
    int bits = 128 + 64 * MIN((s->regs[AES_KEY_CTRL] >> 12) & 3, 2);
    uint8_t key[32], iv[16], out[16], *p;
    g_autofree uint8_t *buf = NULL;
    AES_KEY ks;
    int i;

    if (s->regs[AES_CTRL] & AES_CTRL_OTP_KEY) {
        qemu_log_mask(LOG_UNIMP, "sstar-crypto: AES with an OTP key\n");
        memset(key, 0, sizeof(key));
    } else {
        sstar_aes_bytes(&s->regs[AES_KEY_LAST], key);
        memcpy(key + 16, s->aes_key_high, 16);
    }
    sstar_aes_bytes(&s->regs[AES_IV_LAST], iv);
    if (decrypt && !(mode & AES_MODE_CTR)) {
        AES_set_decrypt_key(key, bits, &ks);
    } else {
        AES_set_encrypt_key(key, bits, &ks);
    }
    len = ROUND_UP(MIN(len, SHA_LEN_MAX), 16);
    buf = g_malloc(len + 1);
    if (!(mode & AES_MODE_EN) || sstar_miu_rw(src, buf, len, false)) {
        qemu_log_mask(LOG_GUEST_ERROR, "sstar-crypto: AES mode 0x%04x source "
                      "0x%" PRIx64 "+%u\n", mode, src, len);
        len = 0;
    }
    for (p = buf; p < buf + len; p += 16) {
        if (mode & AES_MODE_CTR) {
            AES_encrypt(iv, out, &ks);
            for (i = 0; i < 16; i++) {
                p[i] ^= out[i];
            }
            for (i = 15; i >= 0 && ++iv[i] == 0; i--) {
            }
        } else if (decrypt) {
            AES_decrypt(p, out, &ks);
            for (i = 0; i < 16; i++) {
                uint8_t in = p[i];

                p[i] = out[i] ^ (mode & AES_MODE_CBC ? iv[i] : 0);
                iv[i] = in;
            }
        } else {
            for (i = 0; i < 16; i++) {
                p[i] ^= mode & AES_MODE_CBC ? iv[i] : 0;
            }
            AES_encrypt(p, out, &ks);
            memcpy(p, out, 16);
            memcpy(iv, out, 16);
        }
    }
    if (len && (s->regs[AES_FILE] & AES_FILE_OUT) &&
        sstar_miu_rw(dst, buf, len, true)) {
        qemu_log_mask(LOG_GUEST_ERROR, "sstar-crypto: AES result 0x%" PRIx64
                      "+%u\n", dst, len);
    }
    s->regs[AES_STATUS] |= AES_STATUS_DONE;
    sstar_aes_irq(s);
}

static void sstar_aes_reset(SstarCryptoState *s)
{
    timer_del(&s->aes_done);
    s->regs[AES_STATUS] &= ~AES_STATUS_DONE;
    sstar_aes_irq(s);
}

static void sstar_aes_start(SstarCryptoState *s)
{
    uint32_t len = s->regs[AES_LEN] | (s->regs[AES_LEN + 1] << 16);

    sstar_aes_reset(s);
    timer_mod(&s->aes_done, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              (uint64_t)DIV_ROUND_UP(len, 16) * AES_NS_PER_BLOCK + 1000);
}

/* ---- RSA ------------------------------------------------------------ */

static void sstar_rsa_run(SstarCryptoState *s)
{
    int n = ((s->regs[RSA_CTRL] >> 8) & 0x3F) + 1;

    if (s->regs[RSA_CTRL] & RSA_CTRL_HW_KEY) {
        qemu_log_mask(LOG_UNIMP, "sstar-crypto: RSA with the OTP key\n");
    } else if (!(s->ram[RSA_N] & 1)) {
        qemu_log_mask(LOG_GUEST_ERROR, "sstar-crypto: RSA even modulus\n");
    } else {
        bn_mod_exp(&s->ram[RSA_Z], &s->ram[RSA_A], &s->ram[RSA_E],
                   &s->ram[RSA_N], n);
    }
    s->regs[RSA_STATUS] = RSA_STATUS_DONE;
}

static uint32_t *rsa_word(SstarCryptoState *s)
{
    return &s->ram[s->regs[RSA_IND32_ADDR] & (RSA_RAM_WORDS - 1)];
}

/* Both halves of a word moved: step to the next, if asked to. */
static void rsa_word_done(SstarCryptoState *s, uint8_t *halves, int half)
{
    *halves |= 1 << half;
    if (*halves == 3) {
        *halves = 0;
        if (s->regs[RSA_IND32_CTRL] & RSA_IND32_AUTO_INC) {
            s->regs[RSA_IND32_ADDR]++;
        }
    }
}

/* ---- MMIO ----------------------------------------------------------- */

static uint16_t sstar_crypto_reg_read(SstarCryptoState *s, int reg)
{
    uint16_t v;

    switch (reg) {
    case RSA_IND32_RDATA_L:
    case RSA_IND32_RDATA_H:
        v = *rsa_word(s) >> (reg == RSA_IND32_RDATA_H ? 16 : 0);
        rsa_word_done(s, &s->rd_halves, reg == RSA_IND32_RDATA_H);
        return v;
    case RNG_DATA:
        if (s->rng) {
            qemu_guest_getrandom_nofail(&v, sizeof(v));
            return v;
        }
        return s->regs[reg];
    case RNG_STATUS:
        if (s->rng) {
            return s->regs[reg] & RNG_STATUS_READY ? 0 : RNG_STATUS_READY;
        }
        return s->regs[reg];
    default:
        return s->regs[reg];
    }
}

static void sstar_crypto_reg_write(SstarCryptoState *s, int reg, uint16_t v)
{
    uint16_t old = s->regs[reg];
    uint32_t *w;

    if (reg >= AES_KEY_LAST && reg < AES_KEY_LAST + 8 &&
        (s->regs[AES_KEY_CTRL] & AES_KEY_CTRL_HIGH)) {
        stw_be_p(s->aes_key_high + 2 * (AES_KEY_LAST + 7 - reg), v);
        return;
    }
    s->regs[reg] = v;
    switch (reg) {
    case AES_FILE:
        if (v & AES_FILE_RST) {
            sstar_aes_reset(s);
        } else if ((v & AES_FILE_START) && !(old & AES_FILE_START)) {
            sstar_aes_start(s);
        }
        break;
    case AES_INT:
        sstar_aes_irq(s);
        break;
    case AES_STATUS:
        s->regs[reg] = old;
        break;
    case AES_CTRL:
        if (v & AES_CTRL_SW_RST) {
            s->regs[AES_STATUS] |= AES_STATUS_RST_DONE;
        }
        break;
    case SHA_CTRL:
        if (v & SHA_CTRL_RST) {
            s->regs[SHA_STATUS] = 0;
        }
        if ((v & SHA_CTRL_FIRE) && !(old & SHA_CTRL_FIRE)) {
            sstar_sha_run(s);
        }
        break;
    case RSA_IND32_ADDR:
        s->wr_halves = s->rd_halves = 0;
        break;
    case RSA_IND32_WDATA_L:
    case RSA_IND32_WDATA_H:
        if (s->regs[RSA_IND32_CTRL] & RSA_IND32_WRITE) {
            w = rsa_word(s);
            if (reg == RSA_IND32_WDATA_H) {
                *w = (*w & 0xFFFF) | (v << 16);
            } else {
                *w = (*w & 0xFFFF0000) | v;
            }
            rsa_word_done(s, &s->wr_halves, reg == RSA_IND32_WDATA_H);
        }
        break;
    case RSA_EXP:
        if (v & RSA_EXP_START) {
            sstar_rsa_run(s);
        }
        s->regs[reg] = 0;
        break;
    case RSA_CTRL:
        if (v & RSA_CTRL_RST) {
            s->regs[RSA_STATUS] = RSA_STATUS_RST_DONE;
            s->wr_halves = s->rd_halves = 0;
        }
        break;
    }
}

static uint64_t sstar_crypto_read(void *opaque, hwaddr off, unsigned size)
{
    SstarCryptoState *s = opaque;
    uint16_t v;

    if ((off & 3) >= 2) {
        return 0;
    }
    v = sstar_crypto_reg_read(s, (off >> 2) & 0x7F);
    if (off & 1) {
        return v >> 8;
    }
    return size == 1 ? (v & 0xFF) : v;
}

static void sstar_crypto_write(void *opaque, hwaddr off, uint64_t val,
                               unsigned size)
{
    SstarCryptoState *s = opaque;
    int reg = (off >> 2) & 0x7F;
    uint16_t v = val;

    if ((off & 3) >= 2) {
        return;
    }
    if (size == 1) {
        v = off & 1 ? (s->regs[reg] & 0x00FF) | ((val & 0xFF) << 8)
                    : (s->regs[reg] & 0xFF00) | (val & 0xFF);
    }
    sstar_crypto_reg_write(s, reg, v);
}

static const MemoryRegionOps sstar_crypto_ops = {
    .read = sstar_crypto_read,
    .write = sstar_crypto_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 1,
    .impl.max_access_size = 2,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static void sstar_crypto_reset(DeviceState *dev)
{
    SstarCryptoState *s = SSTAR_CRYPTO(dev);

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->ram, 0, sizeof(s->ram));
    memset(s->aes_key_high, 0, sizeof(s->aes_key_high));
    sstar_aes_reset(s);
    s->wr_halves = s->rd_halves = 0;
}

static void sstar_crypto_init(Object *obj)
{
    SstarCryptoState *s = SSTAR_CRYPTO(obj);

    memory_region_init_io(&s->iomem, obj, &sstar_crypto_ops, s,
                          TYPE_SSTAR_CRYPTO, 0x200);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    timer_init_ns(&s->aes_done, QEMU_CLOCK_VIRTUAL, sstar_aes_finish, s);
}

static const VMStateDescription vmstate_sstar_crypto = {
    .name = TYPE_SSTAR_CRYPTO,
    .version_id = 2,
    .minimum_version_id = 2,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_ARRAY(regs, SstarCryptoState, 0x80),
        VMSTATE_UINT32_ARRAY(ram, SstarCryptoState, RSA_RAM_WORDS),
        VMSTATE_UINT8(wr_halves, SstarCryptoState),
        VMSTATE_UINT8(rd_halves, SstarCryptoState),
        VMSTATE_UINT8_ARRAY(aes_key_high, SstarCryptoState, 16),
        VMSTATE_TIMER(aes_done, SstarCryptoState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property sstar_crypto_props[] = {
    DEFINE_PROP_BOOL("rng", SstarCryptoState, rng, false),
};

static void sstar_crypto_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    device_class_set_legacy_reset(dc, sstar_crypto_reset);
    device_class_set_props(dc, sstar_crypto_props);
    dc->vmsd = &vmstate_sstar_crypto;
}

static const TypeInfo sstar_crypto_info = {
    .name           = TYPE_SSTAR_CRYPTO,
    .parent         = TYPE_SYS_BUS_DEVICE,
    .instance_size  = sizeof(SstarCryptoState),
    .instance_init  = sstar_crypto_init,
    .class_init     = sstar_crypto_class_init,
};

static void sstar_crypto_register_types(void)
{
    type_register_static(&sstar_crypto_info);
}

type_init(sstar_crypto_register_types)
