/*
 * Maxim DS18B20 1-Wire thermometer on a GPIO line, as XmDs18b20.ko reads
 * it (OpenIPC/opennovatek drivers/na51103/docs/board-peripherals.md,
 * "DS18B20 temperature sensor"): one sensor, Skip ROM addressing.
 *
 * GPIO input "dq" is what the SoC drives onto the line (low, or released:
 * high through the board's pull-up); output "dq-drive" is the sensor's
 * part, low while it pulls the line down.  The sensor times the master's low pulses
 * on QEMU's virtual clock:
 *
 *   - low for 480 us or more, then released: a reset; the sensor answers
 *     with a presence pulse (low for up to 400 us);
 *   - a shorter low pulse is a time slot: in a write slot a low under 30 us
 *     is a 1, longer a 0; in a read slot the sensor sends a 0 by holding
 *     the line low from the falling edge until max(24 us, 3 x the master's
 *     pulse) after the master lets go -- the master samples a fixed time
 *     after that, and a guest slowed by its host is slow at both.
 *
 * A pulse the sensor holds ends early at the master's next falling edge,
 * so a long hold never spills into the next slot.  Commands: Read ROM
 * (0x33), Skip ROM (0xCC), Match ROM (0x55, any code), Convert T (0x44,
 * done at once: reads as 1), Read Scratchpad (0xBE), Write Scratchpad
 * (0x4E, TH TL config), Read Power Supply (0xB4: external).  The
 * scratchpad holds +85 degC until the first conversion, then
 * "millicelsius" (default 25000) at the configured resolution, with its
 * CRC-8 (x^8 + x^5 + x^4 + 1).
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_DS18B20 "ds18b20"
OBJECT_DECLARE_SIMPLE_TYPE(Ds18b20State, DS18B20)

#define OW_RESET_NS         (480 * 1000)
#define OW_WRITE0_NS        (30 * 1000)
#define OW_PRESENCE_NS      (400 * 1000)
#define OW_READ0_NS         (24 * 1000)

enum {
    OW_IDLE,            /* waiting for a reset */
    OW_ROM_CMD,         /* receiving the ROM command */
    OW_MATCH,           /* receiving the 8 bytes of a Match ROM */
    OW_FUNC_CMD,        /* receiving the function command */
    OW_WRITE_SCRATCH,   /* receiving TH, TL, config */
    OW_SEND,            /* sending tx[] */
    OW_BUSY,            /* read slots after Convert T: done, 1s */
};

struct Ds18b20State {
    SysBusDevice parent_obj;
    qemu_irq out;
    QEMUTimer *release;

    int32_t millicelsius;
    uint64_t rom;

    uint8_t scratch[9];
    bool master_low;
    bool pulling;
    bool read0;                 /* holding a read slot's 0 */
    int64_t fell_ns;
    uint8_t state;
    uint8_t byte, nbits, nbytes;
    uint8_t tx[9];
    uint8_t tx_len, tx_pos;
};

static uint8_t ds18b20_crc8(const uint8_t *p, int n)
{
    uint8_t crc = 0;
    int i, b;

    for (i = 0; i < n; i++) {
        crc ^= p[i];
        for (b = 0; b < 8; b++) {
            crc = crc & 1 ? (crc >> 1) ^ 0x8C : crc >> 1;
        }
    }
    return crc;
}

static void ds18b20_pull(Ds18b20State *s, bool low, int64_t ns)
{
    s->pulling = low;
    qemu_set_irq(s->out, !low);
    if (low) {
        timer_mod(s->release, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + ns);
    } else {
        timer_del(s->release);
    }
}

static void ds18b20_release(void *opaque)
{
    ds18b20_pull(opaque, false, 0);
}

static void ds18b20_scratch_crc(Ds18b20State *s)
{
    s->scratch[8] = ds18b20_crc8(s->scratch, 8);
}

static void ds18b20_convert(Ds18b20State *s)
{
    int bits = 9 + ((s->scratch[4] >> 5) & 3);
    int16_t raw = (int16_t)((int64_t)s->millicelsius * 16 / 1000);

    raw &= ~((1 << (12 - bits)) - 1);       /* undefined low bits: 0 */
    s->scratch[0] = raw & 0xFF;
    s->scratch[1] = (raw >> 8) & 0xFF;
    ds18b20_scratch_crc(s);
}

static void ds18b20_send(Ds18b20State *s, const uint8_t *p, int n)
{
    memcpy(s->tx, p, n);
    s->tx_len = n;
    s->tx_pos = 0;
    s->nbits = 0;
    s->state = OW_SEND;
}

/* a whole byte from the master */
static void ds18b20_byte(Ds18b20State *s, uint8_t b)
{
    uint8_t rom[8];
    int i;

    switch (s->state) {
    case OW_ROM_CMD:
        switch (b) {
        case 0xCC:
            s->state = OW_FUNC_CMD;
            break;
        case 0x55:
            s->state = OW_MATCH;
            s->nbytes = 0;
            break;
        case 0x33:
            for (i = 0; i < 8; i++) {
                rom[i] = s->rom >> (8 * i);
            }
            ds18b20_send(s, rom, 8);
            break;
        default:
            s->state = OW_IDLE;
            break;
        }
        break;
    case OW_MATCH:
        if (++s->nbytes == 8) {
            s->state = OW_FUNC_CMD;
        }
        break;
    case OW_FUNC_CMD:
        switch (b) {
        case 0x44:
            ds18b20_convert(s);
            s->state = OW_BUSY;
            break;
        case 0xBE:
            ds18b20_send(s, s->scratch, 9);
            break;
        case 0x4E:
            s->state = OW_WRITE_SCRATCH;
            s->nbytes = 0;
            break;
        case 0xB4:
            s->state = OW_BUSY;         /* external power: reads 1 */
            break;
        default:
            s->state = OW_IDLE;
            break;
        }
        break;
    case OW_WRITE_SCRATCH:
        s->scratch[2 + s->nbytes] = s->nbytes == 2 ? (b & 0x60) | 0x1F : b;
        if (++s->nbytes == 3) {
            ds18b20_scratch_crc(s);
            s->state = OW_IDLE;
        }
        break;
    }
}

static bool ds18b20_receiving(Ds18b20State *s)
{
    return s->state == OW_ROM_CMD || s->state == OW_MATCH ||
           s->state == OW_FUNC_CMD || s->state == OW_WRITE_SCRATCH;
}

static void ds18b20_fall(Ds18b20State *s)
{
    if (s->pulling) {
        ds18b20_pull(s, false, 0);      /* the master takes over the line */
    }
    if (s->state == OW_SEND) {
        int bit = (s->tx[s->tx_pos] >> s->nbits) & 1;

        if (!bit) {
            /* held until the master lets go, then see ds18b20_rise() */
            ds18b20_pull(s, true, OW_RESET_NS);
            s->read0 = true;
        }
        if (++s->nbits == 8) {
            s->nbits = 0;
            if (++s->tx_pos == s->tx_len) {
                s->state = OW_IDLE;
            }
        }
    }
}

static void ds18b20_rise(Ds18b20State *s, int64_t low_ns)
{
    if (s->read0) {
        /*
         * A read slot's 0: the master samples a fixed time after letting
         * go, as long again as its pulse took at least (a slow guest is
         * slow at both), so hold the line max(24 us, 3 x its pulse) more.
         */
        s->read0 = false;
        if (s->pulling) {
            timer_mod(s->release, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      MAX(OW_READ0_NS, 3 * low_ns));
        }
        return;
    }
    if (low_ns >= OW_RESET_NS) {
        s->state = OW_ROM_CMD;
        s->byte = 0;
        s->nbits = 0;
        ds18b20_pull(s, true, OW_PRESENCE_NS);
        return;
    }
    if (ds18b20_receiving(s)) {
        s->byte |= (low_ns < OW_WRITE0_NS) << s->nbits;
        if (++s->nbits == 8) {
            uint8_t b = s->byte;

            s->byte = 0;
            s->nbits = 0;
            ds18b20_byte(s, b);
        }
    }
}

static void ds18b20_dq(void *opaque, int n, int level)
{
    Ds18b20State *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (!level == s->master_low) {
        return;
    }
    s->master_low = !level;
    if (s->master_low) {
        s->fell_ns = now;
        ds18b20_fall(s);
    } else {
        ds18b20_rise(s, now - s->fell_ns);
    }
}

static void ds18b20_reset(DeviceState *dev)
{
    Ds18b20State *s = DS18B20(dev);

    s->scratch[0] = 0x50;               /* +85 degC */
    s->scratch[1] = 0x05;
    s->scratch[2] = 0x4B;               /* TH, TL */
    s->scratch[3] = 0x46;
    s->scratch[4] = 0x7F;               /* 12 bits */
    s->scratch[5] = 0xFF;
    s->scratch[6] = 0x0C;
    s->scratch[7] = 0x10;
    ds18b20_scratch_crc(s);
    s->state = OW_IDLE;
    s->master_low = false;
    s->read0 = false;
    s->byte = s->nbits = 0;
    ds18b20_pull(s, false, 0);
}

static void ds18b20_realize(DeviceState *dev, Error **errp)
{
    Ds18b20State *s = DS18B20(dev);
    uint8_t rom[8];
    int i;

    /* family 0x28, the serial number, its CRC */
    s->rom = (s->rom & 0x00FFFFFFFFFFFF00ULL) | 0x28;
    for (i = 0; i < 7; i++) {
        rom[i] = s->rom >> (8 * i);
    }
    s->rom |= (uint64_t)ds18b20_crc8(rom, 7) << 56;
}

static void ds18b20_init(Object *obj)
{
    Ds18b20State *s = DS18B20(obj);

    qdev_init_gpio_in_named(DEVICE(obj), ds18b20_dq, "dq", 1);
    qdev_init_gpio_out_named(DEVICE(obj), &s->out, "dq-drive", 1);
    s->release = timer_new_ns(QEMU_CLOCK_VIRTUAL, ds18b20_release, s);
}

static const Property ds18b20_properties[] = {
    DEFINE_PROP_INT32("millicelsius", Ds18b20State, millicelsius, 25000),
    DEFINE_PROP_UINT64("rom", Ds18b20State, rom, 0x0000000004B1C200ULL),
};

static const VMStateDescription ds18b20_vmstate = {
    .name = TYPE_DS18B20,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_TIMER_PTR(release, Ds18b20State),
        VMSTATE_UINT8_ARRAY(scratch, Ds18b20State, 9),
        VMSTATE_BOOL(master_low, Ds18b20State),
        VMSTATE_BOOL(pulling, Ds18b20State),
        VMSTATE_BOOL(read0, Ds18b20State),
        VMSTATE_INT64(fell_ns, Ds18b20State),
        VMSTATE_UINT8(state, Ds18b20State),
        VMSTATE_UINT8(byte, Ds18b20State),
        VMSTATE_UINT8(nbits, Ds18b20State),
        VMSTATE_UINT8(nbytes, Ds18b20State),
        VMSTATE_UINT8_ARRAY(tx, Ds18b20State, 9),
        VMSTATE_UINT8(tx_len, Ds18b20State),
        VMSTATE_UINT8(tx_pos, Ds18b20State),
        VMSTATE_END_OF_LIST()
    }
};

static void ds18b20_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = ds18b20_realize;
    dc->desc = "Maxim DS18B20 1-Wire thermometer";
    dc->vmsd = &ds18b20_vmstate;
    device_class_set_legacy_reset(dc, ds18b20_reset);
    device_class_set_props(dc, ds18b20_properties);
}

static const TypeInfo ds18b20_info = {
    .name = TYPE_DS18B20,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Ds18b20State),
    .instance_init = ds18b20_init,
    .class_init = ds18b20_class_init,
};

static void ds18b20_register_types(void)
{
    type_register_static(&ds18b20_info);
}

type_init(ds18b20_register_types)
