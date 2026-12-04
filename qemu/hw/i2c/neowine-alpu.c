/*
 * NeoWine ALPU-M copy-protection chip, as the Hi3520 V100 DVR firmware
 * (SDVR611Z) drives it, so the vendor app boots in the emulator.
 *
 * An I2C slave (address 0x3D) on the board's bit-banged bus (the
 * hisi-gpio-i2c bridge handles the driver's ACK-agnostic framing).  The
 * vendor app dvr_serv authenticates against it once at start: a
 * symmetric challenge-response in which the app computes the expected
 * answer itself, with a key built into the firmware, and the chip must
 * return the same value.  Without a matching answer the app spins
 * forever ("ALPU ERROR", then every client loops "Cannot connect to AP
 * Server").  Because both the challenge and the expected answer come
 * from the firmware, the chip's behaviour is fully determined by the
 * firmware image -- nothing here is taken from a physical part.  The
 * algorithm (alpu_transform) is a transcription of the app's own verify
 * routine (dvr_serv sub_BFAC0), checked byte-exact against it under
 * qemu-user; the per-chip "serial" the app reads at register 0x76 and
 * folds into its key is supplied here as zero and used identically on
 * both sides, so the two always agree.  This models one obsolete
 * 2008-era part for emulation; it is not a key or a way to program real
 * silicon.
 *
 * Transactions (register = the first byte of a write):
 *   0x30  write {0x0f,0,0}          mode select; ignored
 *   0x76  read 8                    the chip serial (key tail); zero
 *   0x80  write 8, read 10          liveness: returns input XOR 1
 *   0x89  write 8 (challenge),
 *         read 10 (response)        the keyed hash of the challenge
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/i2c/i2c.h"
#include "migration/vmstate.h"

#define TYPE_NEOWINE_ALPU "neowine-alpu"
OBJECT_DECLARE_SIMPLE_TYPE(NeowineAlpuState, NEOWINE_ALPU)

struct NeowineAlpuState {
    I2CSlave parent_obj;

    bool got_reg;
    uint8_t reg;
    uint8_t data[16];           /* payload of the last write (e.g. challenge) */
    unsigned data_len;
    uint8_t resp[16];           /* bytes served on a read */
    unsigned resp_pos;
};

static const uint8_t alpu_key[8] = { 0xcf, 0x74, 0xe0, 0x07, 0, 0, 0, 0 };

/*
 * The app's verify transform (dvr_serv sub_BFAC0) over an 8-byte input.
 * cmd is the register/command byte; a1 selects which of the four key
 * words take effect (the app passes 15 = all).  The nonce and feedback
 * state the app can mix in are zero for the commands used here.
 */
static void alpu_transform(uint8_t cmd, uint8_t a1,
                           const uint8_t *in, uint8_t *out)
{
    const uint8_t nonce[2] = { 0, 0 };
    uint8_t fd[4] = { 0, 0, 0, 0 };
    uint8_t seed[32];
    bool v27, v28, v29, v30;
    int rounds, kk, mm, i;

    if (cmd == 0x80) {
        v30 = true; v29 = v28 = v27 = false;
    } else {
        v30 = false;
        v29 = cmd & 0x40;
        v28 = cmd & 0x10;
        v27 = cmd & 0x08;
    }
    rounds = 8 * (cmd & 7) + 8;

    if (!v28 || v30) {
        fd[0] = fd[1] = fd[2] = fd[3] = 0;
    }

    for (i = 0; i < 32; i++) {
        seed[i] = alpu_key[i & 7];
    }
    {
        static const uint8_t src[30] = {
            0, 1, 2, 3, 4, 5, 0, 1, 0, 1, 2, 3, 4, 5, 2, 3,
            4, 5, 0, 1, 0, 1, 2, 3, 4, 5, 0, 1, 0, 1,
        };
        const uint8_t mix[6] = { nonce[0], nonce[1], fd[0], fd[1], fd[2], fd[3] };
        for (i = 0; i < 30; i++) {
            seed[i + 2] ^= mix[src[i]];
        }
    }

    if (v29) {
        if ((uint8_t)~in[0] == nonce[0] && in[7] == nonce[1]) {
            for (i = 0; i < 8; i++) {
                out[i] = in[i];
            }
        } else {
            for (i = 0; i < 8; i++) {
                out[i] = 0;
            }
        }
    } else {
        for (i = 0; i < 8; i++) {
            out[i] = in[i];
        }
    }

    for (kk = 0; kk < 4; kk++) {
        uint8_t sr[8] = { 0 };
        uint8_t ld[8] = { 0 };
        for (mm = 0; mm < rounds; mm++) {
            uint8_t v31[32];
            uint8_t v26 = sr[0], v32;
            int j;

            for (j = 0; j < 7; j++) {
                sr[j] = (sr[j] << 3) | ((sr[j + 1] >> 5) & 7);
            }
            sr[7] = (sr[7] << 3) | (v26 >> 5);

            if (mm == 1) {
                for (j = 0; j < 8; j++) {
                    sr[j] = ld[j];
                }
            }
            if (mm == 0) {
                for (j = 0; j < 8; j++) {
                    ld[j] = seed[kk * 8 + j];
                }
            }
            v32 = sr[0] >> 6;

            for (j = 0; j < 4; j++) {
                v31[j + 24] = ~out[j + 4];
                v31[j + 28] = out[j];
                v31[j + 16] = out[j + 4] ^ sr[j];
                v31[j + 20] = out[j] ^ sr[j + 4];
            }
            v31[11] = (out[7] << 7) | ((out[4] >> 1) & 0x7f);
            for (j = 0; j < 3; j++) {
                v31[j + 8] = (out[j + 4] << 7) | ((out[j + 5] >> 1) & 0x7f);
            }
            v31[15] = (out[3] << 7) | ((out[0] >> 1) & 0x7f);
            for (j = 0; j < 3; j++) {
                v31[j + 12] = (out[j] << 7) | ((out[j + 1] >> 1) & 0x7f);
            }
            v31[0] = (out[7] << 7) | ((2 * out[2]) & 0x7e) | (out[3] >> 7);
            v31[1] = ((2 * out[3]) & 0xc0) | ((out[0] >> 2) & 0x3f);
            v31[2] = (out[0] << 6) | ((out[1] >> 2) & 0x20) |
                     ((2 * out[4]) & 0x1e) | (out[5] >> 7);
            v31[3] = ((2 * out[5]) & 0xf0) | ((4 * out[6]) & 0x0c) |
                     ((out[7] >> 6) & 3);
            v31[4] = ((4 * out[7]) & 0xf8) | ((out[1] >> 4) & 7);
            v31[5] = (16 * out[1]) | ((out[2] >> 4) & 0x0c) | ((out[5] >> 1) & 3);
            v31[6] = (out[5] << 7) | ((out[6] >> 1) & 0x7e) |
                     ((out[3] & 0x10) != 0);
            v31[7] = (16 * out[3]) | ((out[4] >> 4) & 0x0f);

            if (((a1 << kk) & 8) != 0) {
                int base = v32 == 0 ? 24 : v32 == 1 ? 16 : v32 == 2 ? 8 : 0;
                for (j = 0; j < 8; j++) {
                    out[j] = v31[base + j];
                }
            }
        }
    }

    if (v30) {
        for (i = 0; i < 8; i++) {
            out[i] = in[i] ^ 1;
        }
    }
}

/* A read starts: build the response from the register of the last write. */
static void alpu_prepare(NeowineAlpuState *s)
{
    memset(s->resp, 0, sizeof(s->resp));
    switch (s->reg) {
    case 0x76:                          /* chip serial -> app key tail */
        break;
    case 0x80:                          /* liveness: input XOR 1 */
    case 0x89:                          /* the keyed hash */
        alpu_transform(s->reg, 15, s->data, s->resp);
        break;
    default:
        break;
    }
    s->resp_pos = 0;
}

static int alpu_event(I2CSlave *i2c, enum i2c_event event)
{
    NeowineAlpuState *s = NEOWINE_ALPU(i2c);

    switch (event) {
    case I2C_START_SEND:
        s->got_reg = false;
        break;
    case I2C_START_RECV:
        alpu_prepare(s);
        break;
    default:
        break;
    }
    return 0;
}

static int alpu_send(I2CSlave *i2c, uint8_t data)
{
    NeowineAlpuState *s = NEOWINE_ALPU(i2c);

    if (!s->got_reg) {
        s->reg = data;
        s->got_reg = true;
        s->data_len = 0;
    } else if (s->data_len < sizeof(s->data)) {
        s->data[s->data_len++] = data;
    }
    return 0;
}

static uint8_t alpu_recv(I2CSlave *i2c)
{
    NeowineAlpuState *s = NEOWINE_ALPU(i2c);

    return s->resp_pos < sizeof(s->resp) ? s->resp[s->resp_pos++] : 0;
}

static void alpu_reset(DeviceState *dev)
{
    NeowineAlpuState *s = NEOWINE_ALPU(dev);

    s->got_reg = false;
    s->reg = 0;
    s->data_len = 0;
    s->resp_pos = 0;
    memset(s->data, 0, sizeof(s->data));
    memset(s->resp, 0, sizeof(s->resp));
}

static const VMStateDescription vmstate_neowine_alpu = {
    .name = TYPE_NEOWINE_ALPU,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, NeowineAlpuState),
        VMSTATE_BOOL(got_reg, NeowineAlpuState),
        VMSTATE_UINT8(reg, NeowineAlpuState),
        VMSTATE_UINT8_ARRAY(data, NeowineAlpuState, 16),
        VMSTATE_UINT32(data_len, NeowineAlpuState),
        VMSTATE_UINT8_ARRAY(resp, NeowineAlpuState, 16),
        VMSTATE_UINT32(resp_pos, NeowineAlpuState),
        VMSTATE_END_OF_LIST()
    }
};

static void alpu_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(klass);

    k->event = alpu_event;
    k->send = alpu_send;
    k->recv = alpu_recv;
    dc->vmsd = &vmstate_neowine_alpu;
    device_class_set_legacy_reset(dc, alpu_reset);
}

static const TypeInfo alpu_info = {
    .name          = TYPE_NEOWINE_ALPU,
    .parent        = TYPE_I2C_SLAVE,
    .instance_size = sizeof(NeowineAlpuState),
    .class_init    = alpu_class_init,
};

static void alpu_register_types(void)
{
    type_register_static(&alpu_info);
}

type_init(alpu_register_types)
