/*
 * The Hi3520 V100 DVR's bit-banged I2C bus on GPIO0 (gpioi2c.ko:
 * SDA = pin 0, SCL = pin 1), as a bridge from the PL061's GPIO lines to
 * a normal QEMU I2C bus, so ordinary I2C slave models can sit on it.
 *
 * It is the bit-level decode of hw/i2c/bitbang_i2c.c with two changes
 * the board's chips need:
 *
 *   - It keeps clocking a read past the master's ACK/NACK instead of
 *     ending the transfer, because the vendor driver drives the ACK bit
 *     high after every byte it reads yet keeps going (the NeoWine ALPU
 *     copy-protection chip is read eight bytes at a time this way).
 *   - It ignores one rising SDA edge per read byte: the driver pulls SDA
 *     low between bytes, raises SCL for the byte's first bit and only
 *     then turns its SDA pin into an input to sample, and the PL061's
 *     pull-up reports that release as SDA rising while SCL is high.  That
 *     is not a STOP.  A STOP (SDA rising while SCL is high at any other
 *     time) still ends the transfer; the driver's own STOP, an SCL pulse
 *     and then SDA low, SCL high, SDA high, lands in a later SCL-high
 *     phase.  Its leading SCL pulse clocks one byte more out of the
 *     slave, which the driver discards.
 *
 * The slave's own open-drain level is driven back to the controller's
 * input; the controller supplies the pull-up that makes a released line
 * read high.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/irq.h"
#include "hw/i2c/i2c.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"

#define TYPE_HISI_GPIO_I2C "hisi-gpio-i2c"
OBJECT_DECLARE_SIMPLE_TYPE(HisiGpioI2CState, HISI_GPIO_I2C)

enum {
    STOPPED = 0,
    SENDING_BIT7, SENDING_BIT6, SENDING_BIT5, SENDING_BIT4,
    SENDING_BIT3, SENDING_BIT2, SENDING_BIT1, SENDING_BIT0,
    WAITING_FOR_ACK,
    RECEIVING_BIT7, RECEIVING_BIT6, RECEIVING_BIT5, RECEIVING_BIT4,
    RECEIVING_BIT3, RECEIVING_BIT2, RECEIVING_BIT1, RECEIVING_BIT0,
    SENDING_ACK, SENT_NACK,
};

#define SDA 0
#define SCL 1

struct HisiGpioI2CState {
    SysBusDevice parent_obj;
    I2CBus *bus;
    qemu_irq sda_out;

    int state;
    int last_data, last_clock;
    int device_out;
    int current_addr;
    uint8_t buffer;
    bool byte_start;        /* SCL high since a read byte's first clock */
};

static int gi2c_ret(HisiGpioI2CState *s, int level)
{
    s->device_out = level;
    return level;
}

static void gi2c_set(HisiGpioI2CState *s, int line, int level)
{
    int data;

    if (line == SDA) {
        if (level == s->last_data) {
            return;
        }
        s->last_data = level;
        if (s->last_clock == 0) {
            return;
        }
        if (level == 0) {               /* START (or repeated START) */
            if (s->current_addr >= 0) {
                i2c_end_transfer(s->bus);
            }
            s->state = SENDING_BIT7;
            s->current_addr = -1;
            gi2c_ret(s, 1);
        } else if (s->byte_start) {
            /* release-to-sample of a read byte's first bit: not a STOP */
        } else {                        /* STOP */
            if (s->current_addr >= 0) {
                i2c_end_transfer(s->bus);
            }
            s->current_addr = -1;
            s->state = STOPPED;
            gi2c_ret(s, 1);
        }
        return;
    }

    data = s->last_data;
    if (s->last_clock == level) {
        return;
    }
    s->last_clock = level;
    s->byte_start = false;
    if (level == 0) {
        gi2c_ret(s, 1);                 /* release at clock low */
        return;
    }
    switch (s->state) {
    case STOPPED:
    case SENT_NACK:
        gi2c_ret(s, 1);
        break;

    case SENDING_BIT7 ... SENDING_BIT0:
        s->buffer = (s->buffer << 1) | data;
        s->state++;
        gi2c_ret(s, 1);
        break;

    case WAITING_FOR_ACK:
        if (s->current_addr < 0) {
            s->current_addr = s->buffer;
            if (i2c_start_transfer(s->bus, s->buffer >> 1, s->buffer & 1)) {
                s->current_addr = -1;
                s->state = SENT_NACK;
                gi2c_ret(s, 1);
                break;
            }
        } else if (!(s->current_addr & 1)) {
            i2c_send(s->bus, s->buffer);
        }
        s->state = (s->current_addr & 1) ? RECEIVING_BIT7 : SENDING_BIT7;
        gi2c_ret(s, 0);                 /* ACK */
        break;

    case RECEIVING_BIT7:
        s->buffer = i2c_recv(s->bus);
        s->byte_start = true;
        /* fall through */
    case RECEIVING_BIT6 ... RECEIVING_BIT0:
        data = s->buffer >> 7;
        s->state++;
        s->buffer <<= 1;
        gi2c_ret(s, data);
        break;

    case SENDING_ACK:                   /* keep streaming past ACK/NACK */
        s->state = RECEIVING_BIT7;
        gi2c_ret(s, 1);
        break;
    }
}

static void gi2c_line(HisiGpioI2CState *s, int line, int level)
{
    gi2c_set(s, line, !!level);
    qemu_set_irq(s->sda_out, s->device_out);
}

static void gi2c_sda(void *opaque, int n, int level)
{
    gi2c_line(HISI_GPIO_I2C(opaque), SDA, level);
}

static void gi2c_scl(void *opaque, int n, int level)
{
    gi2c_line(HISI_GPIO_I2C(opaque), SCL, level);
}

static void gi2c_reset(DeviceState *dev)
{
    HisiGpioI2CState *s = HISI_GPIO_I2C(dev);

    s->state = STOPPED;
    s->last_data = 1;
    s->last_clock = 1;
    s->device_out = 1;
    s->current_addr = -1;
    s->buffer = 0;
    s->byte_start = false;
}

static void gi2c_realize(DeviceState *dev, Error **errp)
{
    HisiGpioI2CState *s = HISI_GPIO_I2C(dev);

    s->bus = i2c_init_bus(dev, "i2c");
    qdev_init_gpio_in_named(dev, gi2c_sda, "sda", 1);
    qdev_init_gpio_in_named(dev, gi2c_scl, "scl", 1);
    qdev_init_gpio_out_named(dev, &s->sda_out, "sda-out", 1);
}

static const VMStateDescription vmstate_hisi_gpio_i2c = {
    .name = TYPE_HISI_GPIO_I2C,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_INT32(state, HisiGpioI2CState),
        VMSTATE_INT32(last_data, HisiGpioI2CState),
        VMSTATE_INT32(last_clock, HisiGpioI2CState),
        VMSTATE_INT32(device_out, HisiGpioI2CState),
        VMSTATE_INT32(current_addr, HisiGpioI2CState),
        VMSTATE_UINT8(buffer, HisiGpioI2CState),
        VMSTATE_BOOL(byte_start, HisiGpioI2CState),
        VMSTATE_END_OF_LIST()
    }
};

static void gi2c_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = gi2c_realize;
    device_class_set_legacy_reset(dc, gi2c_reset);
    dc->vmsd = &vmstate_hisi_gpio_i2c;
}

static const TypeInfo gi2c_info = {
    .name          = TYPE_HISI_GPIO_I2C,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(HisiGpioI2CState),
    .class_init    = gi2c_class_init,
};

static void gi2c_register_types(void)
{
    type_register_static(&gi2c_info);
}

type_init(gi2c_register_types)
