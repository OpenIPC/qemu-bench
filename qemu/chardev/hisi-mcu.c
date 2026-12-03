/*
 * The Hi3520 V100 DVR's board MCU, as a serial chardev peer.
 *
 * The DVR board carries a small 8051 microcontroller (PLCC32) on UART2
 * (57600 8N1).  The vendor McuServer polls it with single command bytes
 * and the MCU answers with framed messages; the reply that matters at
 * boot is the "profile", which tells the app the model (channel count,
 * resolution).  Without it the app falls back to a default profile that
 * does not match and exits ("Unknow Vio Mode").
 *
 * Reply frame (McuServer dvr/bin/McuServer, sub_BF58): a 0xFC 0xA0 0xAF
 * 0xD8 sync, a length byte, then that many bytes: a command byte and its
 * payload, no checksum.  Command 5 is the profile; its 16-byte payload is
 * matched against McuServer's table (sub_BCEC) to a model string, which
 * dvr_box then maps to the platform the app checks.  This chip answers
 * with McuServer's table key for "16CH-480A", a 16-channel unit (the four
 * NVP1104 decoders this board carries), which dvr_box maps to Hi3520_1.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "qemu/fifo8.h"
#include "chardev/char.h"
#include "qom/object.h"

#define TYPE_CHARDEV_HISI_MCU "chardev-hisi-mcu"

/* Profile request command byte the host sends (McuServer sub_BC9C). */
#define MCU_REQ_PROFILE 0x05

/*
 * The profile reply payload for "16CH-480A" (McuServer's table key for
 * that model).  dvr_box maps "16CH-480A" to the Hi3520_1 platform the app
 * needs for a 16-channel unit; the "-iCatch-ALPU" model names in the same
 * table map to no platform and leave the app at "Unknow Vio Mode".
 */
static const uint8_t mcu_profile_16ch[16] = {
    0xac, 0x5d, 0x71, 0xe2, 0xf2, 0xe6, 0x4b, 0xe0,
    0x9d, 0x8b, 0xda, 0xdc, 0xcc, 0x6a, 0x31, 0x01,
};

struct HisiMcuChardev {
    Chardev parent;
    Fifo8 outbuf;
};
typedef struct HisiMcuChardev HisiMcuChardev;

DECLARE_INSTANCE_CHECKER(HisiMcuChardev, HISI_MCU_CHARDEV,
                         TYPE_CHARDEV_HISI_MCU)

static void hisi_mcu_accept_input(Chardev *chr)
{
    HisiMcuChardev *m = HISI_MCU_CHARDEV(chr);
    uint32_t len, avail;

    len = qemu_chr_be_can_write(chr);
    avail = fifo8_num_used(&m->outbuf);
    while (len > 0 && avail > 0) {
        const uint8_t *buf;
        uint32_t size;

        buf = fifo8_pop_bufptr(&m->outbuf, MIN(len, avail), &size);
        qemu_chr_be_write(chr, buf, size);
        len = qemu_chr_be_can_write(chr);
        avail -= size;
    }
}

/*
 * Queue a reply frame: FC A0 AF D8, length, command, payload.  Only called
 * with the FIFO empty (one reply pending at most), so a frame always fits
 * and none is ever dropped.
 */
static void hisi_mcu_reply(HisiMcuChardev *m, uint8_t cmd,
                           const uint8_t *payload, uint8_t plen)
{
    uint8_t frame[6];

    assert(fifo8_num_free(&m->outbuf) >= sizeof(frame) + plen);
    frame[0] = 0xfc;
    frame[1] = 0xa0;
    frame[2] = 0xaf;
    frame[3] = 0xd8;
    frame[4] = plen + 1;                /* length counts the command byte */
    frame[5] = cmd;
    fifo8_push_all(&m->outbuf, frame, sizeof(frame));
    fifo8_push_all(&m->outbuf, payload, plen);
}

/* Bytes the host (McuServer) writes: single command bytes. */
static int hisi_mcu_chr_write(Chardev *chr, const uint8_t *buf, int len)
{
    HisiMcuChardev *m = HISI_MCU_CHARDEV(chr);
    int i;

    for (i = 0; i < len; i++) {
        /*
         * The host polls with single command bytes (1, 3, 5).  Answer
         * each with the profile frame: McuServer dispatches a reply by
         * its own command byte, so a profile reply to any poll sets the
         * model promptly and keeps McuServer from falling back to its
         * hardcoded default profile.
         */
        /*
         * Every reply is the same profile frame, so one still waiting for
         * the UART is enough: polls while it drains add nothing.
         */
        if ((buf[i] == 1 || buf[i] == 3 || buf[i] == MCU_REQ_PROFILE) &&
            fifo8_is_empty(&m->outbuf)) {
            hisi_mcu_reply(m, MCU_REQ_PROFILE,
                           mcu_profile_16ch, sizeof(mcu_profile_16ch));
        }
    }
    hisi_mcu_accept_input(chr);
    return len;
}

static void hisi_mcu_chr_open(Chardev *chr, ChardevBackend *backend,
                              bool *be_opened, Error **errp)
{
    HisiMcuChardev *m = HISI_MCU_CHARDEV(chr);

    *be_opened = true;
    fifo8_create(&m->outbuf, 256);
}

static void hisi_mcu_finalize(Object *obj)
{
    HisiMcuChardev *m = HISI_MCU_CHARDEV(obj);

    fifo8_destroy(&m->outbuf);
}

static void hisi_mcu_class_init(ObjectClass *oc, const void *data)
{
    ChardevClass *cc = CHARDEV_CLASS(oc);

    cc->open = hisi_mcu_chr_open;
    cc->chr_write = hisi_mcu_chr_write;
    cc->chr_accept_input = hisi_mcu_accept_input;
}

static const TypeInfo hisi_mcu_type_info = {
    .name = TYPE_CHARDEV_HISI_MCU,
    .parent = TYPE_CHARDEV,
    .instance_size = sizeof(HisiMcuChardev),
    .instance_finalize = hisi_mcu_finalize,
    .class_init = hisi_mcu_class_init,
};

static void register_types(void)
{
    type_register_static(&hisi_mcu_type_info);
}

type_init(register_types);
